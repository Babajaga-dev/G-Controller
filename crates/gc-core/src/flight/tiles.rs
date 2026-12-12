//! Servizi di mappa, indirizzi, cache HTTP e coda delle richieste delle
//! tessere (task 8 del piano).
//!
//! Solo logica pura: niente rete, niente disco, niente orologio. Il motore
//! delle tessere (task 14) fa le richieste, scrive i file e passa il tempo:
//! `Instant` per la coda, secondi dell'epoca Unix (`now_s`) per i foglietti
//! della cache, che devono valere anche alla sessione dopo.
//!
//! Cache HTTP e basta (spec §8, deciso dal proprietario il 01/12/2026): una
//! tessera va su disco solo quanto le intestazioni della risposta lo
//! permettono, mai oltre; dove un'intestazione è ambigua o malformata vale la
//! lettura che conserva di meno. Le regole di Cache-Control sono quelle di
//! una cache privata (RFC 9111): la cache di G-Controller è di un solo
//! utente di Windows (spec §8.2). La chiave ArcGIS non passa mai di qui: la
//! aggiunge il motore solo alla richiesta (spec §9.2).

use std::collections::{HashMap, HashSet, VecDeque};
use std::time::{Duration, Instant};

use super::geo::{TileId, MAX_TILE_ZOOM, MIN_ZOOM};

/// I due livelli della mappa (spec §9.2). Consumatori: task 14 e 15.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Layer {
    /// OpenStreetMap.
    Streets,
    /// Esri World Imagery.
    Satellite,
}

/// Un servizio di tessere e i suoi termini (spec §8). Consumatori: task 14
/// (host, cartella) e 15 (attribuzione, collegamento, chiave).
#[derive(Debug)]
pub struct Provider {
    /// L'unico host a cui si parla, solo in HTTPS.
    pub host: &'static str,
    /// La sottocartella della cache.
    pub folder: &'static str,
    /// L'estensione dei file della cache.
    pub ext: &'static str,
    /// Il testo dell'attribuzione, sempre in vista sulla mappa.
    pub attribution: &'static str,
    /// La pagina che l'attribuzione apre.
    pub link: &'static str,
    /// Vero se il servizio vuole la chiave ArcGIS delle Impostazioni.
    pub needs_key: bool,
    /// Per quanto vale una tessera se la risposta non dice niente sulla cache; `None` = non va su disco.
    pub fallback_fresh_s: Option<u64>,
}

/// OpenStreetMap (spec §8.1): la politica d'uso chiede, a chi non sa
/// leggere le intestazioni, di tenere le tessere almeno 7 giorni.
static STREETS: Provider = Provider {
    host: "tile.openstreetmap.org",
    folder: "osm",
    ext: "png",
    attribution: "© OpenStreetMap contributors",
    link: "https://www.openstreetmap.org/copyright",
    needs_key: false,
    fallback_fresh_s: Some(604_800),
};

/// Esri World Imagery (spec §8.2): E204 §3.1.d.6 permette solo la cache
/// concessa dalle intestazioni HTTP, quindi senza intestazioni niente disco.
static SATELLITE: Provider = Provider {
    host: "ibasemaps-api.arcgis.com",
    folder: "esri",
    ext: "jpg",
    attribution: "Powered by Esri · Esri, Maxar, Earthstar Geographics, and the GIS User Community",
    link: "https://www.esri.com",
    needs_key: true,
    fallback_fresh_s: None,
};

/// Il servizio di un livello. Consumatori: task 14 e 15.
pub fn provider(layer: Layer) -> &'static Provider {
    match layer {
        Layer::Streets => &STREETS,
        Layer::Satellite => &SATELLITE,
    }
}

/// Il percorso della richiesta sull'host del servizio, **senza la chiave**
/// (la aggiunge solo il motore, alla richiesta). Esri vuole la riga prima
/// della colonna. Consumatore: task 14.
pub fn tile_path(layer: Layer, t: TileId) -> String {
    match layer {
        Layer::Streets => format!("/{}/{}/{}.png", t.z, t.x, t.y),
        Layer::Satellite => format!(
            "/arcgis/rest/services/World_Imagery/MapServer/tile/{}/{}/{}",
            t.z, t.y, t.x
        ),
    }
}

/// Il file della tessera, relativo alla cartella della cache, con «/»:
/// `<cartella>/<z>/<x>/<y>.<ext>`. Fatto solo di cifre e delle stringhe fisse
/// del servizio: non può uscire dalla cartella né contenere la chiave.
/// Consumatore: task 14.
pub fn cache_file(layer: Layer, t: TileId) -> String {
    let p = provider(layer);
    format!("{}/{}/{}/{}.{}", p.folder, t.z, t.x, t.y, p.ext)
}

/// Il foglietto di una tessera su disco (spec §9.7). Consumatore: task 14.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CacheMeta {
    /// Quando è arrivata (o è stata rivalidata), in secondi dell'epoca Unix.
    pub stored_s: u64,
    /// Per quanti secondi dall'arrivo si usa senza chiedere.
    pub fresh_s: u64,
    /// Per quanti secondi dopo `fresh_s` si usa se la rete non risponde.
    pub stale_if_error_s: u64,
    /// L'`ETag` per la richiesta condizionale, solo se ben formato.
    pub etag: Option<String>,
}

/// Le intestazioni della risposta che decidono la cache. Ogni campo è il
/// valore grezzo, con tutte le righe della stessa intestazione unite con
/// «, » (RFC 9110 §5.3): così un `no-store` in una seconda riga conta, e un
/// `Age`, un `ETag`, un `Expires` o un `Date` ripetuti diventano malformati.
/// Consumatore: task 14.
#[derive(Debug, Clone, Copy, Default)]
pub struct CacheHeaders<'a> {
    /// `Cache-Control`.
    pub cache_control: Option<&'a str>,
    /// `Age`.
    pub age: Option<&'a str>,
    /// `ETag`.
    pub etag: Option<&'a str>,
    /// `Expires`.
    pub expires: Option<&'a str>,
    /// `Date`.
    pub date: Option<&'a str>,
}

/// Il numero più grande che un tempo della cache può valere: RFC 9111
/// §1.2.2 chiede di leggere così ogni numero più grande o che trabocca.
const DELTA_MAX: u64 = 1 << 31;

/// Il foglietto di una risposta arrivata a `now_s`; `None` = non si scrive su
/// disco. Consumatore: task 14.
///
/// - `no-store`, anche con un valore → `None`.
/// - La durata, prima di `Age`: `no-cache` → 0; altrimenti `max-age=N` → N
///   (vince su `Expires`, RFC 9111 §5.3); altrimenti con `Expires` →
///   `Expires − Date`, o `Expires − now_s` senza `Date`; altrimenti 0 con un
///   `Cache-Control`, il ripiego del servizio senza (`None` per Esri). Il
///   ripiego vale quindi solo se mancano sia `Cache-Control` sia `Expires`.
///   `Expires` vale per tutti e due i servizi: è un'intestazione HTTP che
///   permette la cache (E204 §3.1.d.6, spec §8.2).
/// - Un `Expires` che serve e non si legge (`0`, `-1`, i due formati
///   obsoleti di RFC 9110 §5.6.7, che qui non si leggono, un fuso diverso da
///   `GMT`, una data impossibile o prima del 1970), non dopo `Date` (o
///   `now_s`), o con un `Date` che non si legge → `None`.
/// - L'età (RFC 9111 §4.2.3) è la maggiore fra `Age` e `now_s − Date` (un
///   `Date` nel futuro conta 0): una copia vecchia passata da una cache che
///   non aggiunge `Age` non dura oltre quanto il server le dava. Un `Date`
///   presente che non si legge → `None`, anche con `max-age`.
/// - Fresca per la durata meno l'età, mai sotto 0.
/// - `no-cache`, anche con un elenco di campi → fresca 0 ed errore 0.
/// - `stale-if-error=N` → N secondi dopo la scadenza, tolto quello che `Age`
///   ne ha già consumato; con `must-revalidate` o `no-cache` 0.
/// - `s-maxage`, `proxy-revalidate`, `public`, `private` e
///   `stale-while-revalidate` non cambiano niente: i primi due valgono solo
///   per le cache condivise, `public` e `private` permettono una cache privata
///   come questa senza darle una durata, e la mappa non mostra tessere
///   scadute mentre le rivalida.
/// - Un `Cache-Control` senza direttive, con la sintassi rotta, con un numero
///   che non è fatto di sole cifre o con `max-age` o `stale-if-error`
///   ripetuti, e un `Age` che non è fatto di sole cifre → `None`.
/// - Un numero oltre 2^31 vale 2^31.
/// - Un `ETag` malformato si scarta; la tessera si tiene lo stesso.
pub fn cache_meta(layer: Layer, h: &CacheHeaders, now_s: u64) -> Option<CacheMeta> {
    let age = age_of(h, now_s)?;
    let rules = match h.cache_control {
        Some(header) => Some(cache_control(header)?),
        None => None,
    };
    let lifetime = match rules {
        Some(r) if r.no_cache => 0,
        Some(CacheControl {
            max_age: Some(n), ..
        }) => n,
        _ => match (h.expires, rules) {
            (Some(expires), _) => expires_lifetime(expires, h.date, now_s)?,
            (None, Some(_)) => 0,
            (None, None) => provider(layer).fallback_fresh_s?,
        },
    };
    let stale = rules.map_or(0, |r| r.stale_if_error);
    Some(aged(lifetime, stale, age, now_s, h.etag.and_then(etag)))
}

/// Il foglietto per una durata e una finestra d'errore dette all'arrivo,
/// dopo che `Age` ne ha consumato una parte: prima la freschezza, poi la
/// finestra d'errore.
fn aged(lifetime: u64, stale: u64, age: u64, now_s: u64, etag: Option<&str>) -> CacheMeta {
    let fresh_s = lifetime.saturating_sub(age);
    let usable = lifetime.saturating_add(stale).saturating_sub(age);
    CacheMeta {
        stored_s: now_s,
        fresh_s,
        stale_if_error_s: usable.saturating_sub(fresh_s),
        etag: etag.map(str::to_owned),
    }
}

/// L'età della risposta a `now_s` (RFC 9111 §4.2.3): la maggiore fra `Age`
/// (0 se manca) e `now_s − Date` (0 se manca o se `Date` è nel futuro).
/// `None` se `Age` non è fatto di sole cifre o se `Date` non si legge.
fn age_of(h: &CacheHeaders, now_s: u64) -> Option<u64> {
    let header = match h.age {
        Some(a) => delta_seconds(a.trim_matches(is_ows))?,
        None => 0,
    };
    let apparent = match h.date {
        Some(d) => now_s.saturating_sub(http_date(d)?),
        None => 0,
    };
    Some(header.max(apparent))
}

/// La durata che `Expires` concede (RFC 9111 §4.2.1): fino a `Expires`
/// contando da `Date`, o da `now_s` se `Date` manca; al più 2^31. `None` se
/// una delle due date non si legge o se `Expires` non è dopo l'inizio.
fn expires_lifetime(expires: &str, date: Option<&str>, now_s: u64) -> Option<u64> {
    let end = http_date(expires)?;
    let start = match date {
        Some(d) => http_date(d)?,
        None => now_s,
    };
    end.checked_sub(start)
        .filter(|n| *n > 0)
        .map(|n| n.min(DELTA_MAX))
}

/// I nomi dei giorni a partire dal 1° gennaio 1970, che era giovedì.
const WEEKDAYS: [&[u8]; 7] = [b"Thu", b"Fri", b"Sat", b"Sun", b"Mon", b"Tue", b"Wed"];
const MONTHS: [&[u8]; 12] = [
    b"Jan", b"Feb", b"Mar", b"Apr", b"May", b"Jun", b"Jul", b"Aug", b"Sep", b"Oct", b"Nov", b"Dec",
];

/// Una data HTTP nel solo formato IMF-fixdate (RFC 9110 §5.6.7), per
/// esempio `Sun, 06 Nov 1994 08:49:37 GMT`, in secondi dell'epoca Unix.
/// Spazi attorno ammessi; maiuscole come nell'RFC. `None` per i due formati
/// obsoleti, per una data impossibile (31 febbraio, 29 febbraio fuori dagli
/// anni bisestili), per un giorno della settimana che non torna, per ore
/// oltre 23:59:59 e per date prima del 1970.
fn http_date(s: &str) -> Option<u64> {
    let b = s.trim_matches(is_ows).as_bytes();
    if b.len() != 29
        || b.get(3..5)? != b", "
        || b.get(7..8)? != b" "
        || b.get(11..12)? != b" "
        || b.get(16..17)? != b" "
        || b.get(19..20)? != b":"
        || b.get(22..23)? != b":"
        || b.get(25..29)? != b" GMT"
    {
        return None;
    }
    let day = digits(std::str::from_utf8(b.get(5..7)?).ok()?)?;
    let month = MONTHS.iter().position(|m| Some(*m) == b.get(8..11))? as u64 + 1;
    let year = digits(std::str::from_utf8(b.get(12..16)?).ok()?)?;
    let hour = digits(std::str::from_utf8(b.get(17..19)?).ok()?)?;
    let minute = digits(std::str::from_utf8(b.get(20..22)?).ok()?)?;
    let second = digits(std::str::from_utf8(b.get(23..25)?).ok()?)?;
    if hour > 23 || minute > 59 || second > 59 {
        return None;
    }
    let days = days_since_epoch(year, month, day)?;
    if WEEKDAYS.get(usize::try_from(days % 7).ok()?) != Some(&b.get(0..3)?) {
        return None;
    }
    Some(days * 86_400 + hour * 3_600 + minute * 60 + second)
}

fn is_leap(year: u64) -> bool {
    year.is_multiple_of(4) && (!year.is_multiple_of(100) || year.is_multiple_of(400))
}

fn days_in_month(year: u64, month: u64) -> u64 {
    match month {
        2 if is_leap(year) => 29,
        2 => 28,
        4 | 6 | 9 | 11 => 30,
        _ => 31,
    }
}

/// I giorni dal 1° gennaio 1970 a una data valida dal 1970 al 9999
/// (l'algoritmo dei giorni civili di H. Hinnant, con l'anno che parte da
/// marzo). `None` per una data che non esiste (mese fuori da 1-12, giorno
/// 0 o oltre la fine del mese, 29 febbraio fuori dai bisestili), prima del
/// 1970 o dopo il 9999; nessun traboccamento: il risultato sta sotto 3
/// milioni.
fn days_since_epoch(year: u64, month: u64, day: u64) -> Option<u64> {
    if !(1..=12).contains(&month)
        || !(1970..=9_999).contains(&year)
        || day == 0
        || day > days_in_month(year, month)
    {
        return None;
    }
    let y = if month <= 2 {
        year.checked_sub(1)?
    } else {
        year
    };
    let era = y / 400;
    let yoe = y % 400;
    let mp = (month + 9) % 12;
    let doy = ((153 * mp + 2) / 5 + day).checked_sub(1)?;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    (era * 146_097 + doe).checked_sub(719_468)
}

/// Vero se la risposta permette il disco ma il suo `Expires`, leggibile, non
/// è dopo `Date` (o dopo `now_s` senza `Date`): scaduta all'arrivo. Falso con
/// un `Cache-Control` che vieta il disco o non si legge, con `max-age` (che
/// vince su `Expires`), con `no-cache` e con una data che non si legge.
fn expired_on_arrival(h: &CacheHeaders, now_s: u64) -> bool {
    let rules_allow = match h.cache_control {
        Some(header) => cache_control(header).is_some_and(|r| r.max_age.is_none() && !r.no_cache),
        None => true,
    };
    let Some(end) = h.expires.and_then(http_date) else {
        return false;
    };
    let start = match h.date {
        Some(d) => match http_date(d) {
            Some(d) => d,
            None => return false,
        },
        None => now_s,
    };
    rules_allow && end <= start
}

/// Che cosa un `Cache-Control` dice a una cache privata.
#[derive(Debug, Clone, Copy)]
struct CacheControl {
    max_age: Option<u64>,
    no_cache: bool,
    /// Già 0 con `no-cache` o `must-revalidate`.
    stale_if_error: u64,
}

/// Le regole di un `Cache-Control`; `None` se vieta il disco o non si sa
/// leggere.
fn cache_control(header: &str) -> Option<CacheControl> {
    let list = directives(header)?;
    if list.is_empty() {
        return None;
    }
    let mut max_age = None;
    let mut stale_if_error = None;
    let mut no_cache = false;
    let mut must_revalidate = false;
    for (name, value) in &list {
        match name.as_str() {
            "no-store" => return None,
            "no-cache" => no_cache = true,
            "must-revalidate" => must_revalidate = true,
            "max-age" if max_age.is_none() => max_age = Some(delta_seconds(value.as_deref()?)?),
            "stale-if-error" if stale_if_error.is_none() => {
                stale_if_error = Some(delta_seconds(value.as_deref()?)?)
            }
            "max-age" | "stale-if-error" => return None,
            _ => {}
        }
    }
    let stale_if_error = if no_cache || must_revalidate {
        0
    } else {
        stale_if_error.unwrap_or(0)
    };
    Some(CacheControl {
        max_age,
        no_cache,
        stale_if_error,
    })
}

/// Le direttive di un `Cache-Control` (RFC 9111 §5.2, RFC 9110 §5.6): nome
/// in minuscolo e valore, token o stringa fra virgolette già sciolta.
/// Elementi vuoti ammessi; `None` alla prima cosa fuori dalla grammatica.
fn directives(header: &str) -> Option<Vec<(String, Option<String>)>> {
    let mut out = Vec::new();
    let mut rest = header.as_bytes();
    loop {
        rest = skip_ows(rest);
        match rest.split_first() {
            None => return Some(out),
            Some((b',', tail)) => {
                rest = tail;
                continue;
            }
            Some(_) => {}
        }
        let (name, tail) = token(rest)?;
        rest = tail;
        let value = match rest.split_first() {
            Some((b'=', tail)) => {
                let (value, tail) = match tail.first() {
                    Some(b'"') => quoted(tail)?,
                    _ => token(tail)?,
                };
                rest = tail;
                Some(value)
            }
            _ => None,
        };
        rest = skip_ows(rest);
        match rest.split_first() {
            None => {}
            Some((b',', tail)) => rest = tail,
            Some(_) => return None,
        }
        out.push((name.to_ascii_lowercase(), value));
    }
}

fn is_ows(c: char) -> bool {
    c == ' ' || c == '\t'
}

fn skip_ows(mut s: &[u8]) -> &[u8] {
    while let Some((b' ' | b'\t', tail)) = s.split_first() {
        s = tail;
    }
    s
}

/// Un token (RFC 9110 §5.6.2) in testa a `s`, e il resto; `None` se vuoto.
fn token(s: &[u8]) -> Option<(String, &[u8])> {
    let len = s.iter().take_while(|c| is_tchar(**c)).count();
    let (word, rest) = s.split_at_checked(len)?;
    if word.is_empty() {
        return None;
    }
    Some((String::from_utf8(word.to_vec()).ok()?, rest))
}

fn is_tchar(c: u8) -> bool {
    c.is_ascii_alphanumeric() || b"!#$%&'*+-.^_`|~".contains(&c)
}

/// Una stringa fra virgolette (RFC 9110 §5.6.4) in testa a `s`, sciolta, e
/// il resto; `None` se non si chiude o contiene caratteri di controllo.
fn quoted(s: &[u8]) -> Option<(String, &[u8])> {
    let (b'"', mut rest) = s.split_first()? else {
        return None;
    };
    let mut text = Vec::new();
    loop {
        let (c, tail) = rest.split_first()?;
        rest = tail;
        match *c {
            b'"' => return Some((String::from_utf8(text).ok()?, rest)),
            b'\\' => {
                let (e, tail) = rest.split_first()?;
                rest = tail;
                if !is_qtext(*e) && *e != b'"' && *e != b'\\' {
                    return None;
                }
                text.push(*e);
            }
            c if is_qtext(c) => text.push(c),
            _ => return None,
        }
    }
}

/// I caratteri ammessi in una stringa fra virgolette, tranne `"` e `\`.
fn is_qtext(c: u8) -> bool {
    c == b'\t' || c == b' ' || (c >= 0x21 && c != b'"' && c != b'\\' && c != 0x7f)
}

/// Un numero di secondi (RFC 9111 §1.2.2): solo cifre ASCII, almeno una;
/// oltre 2^31 vale 2^31.
fn delta_seconds(s: &str) -> Option<u64> {
    if s.is_empty() || !s.bytes().all(|c| c.is_ascii_digit()) {
        return None;
    }
    Some(s.bytes().fold(0u64, |n, c| {
        n.saturating_mul(10)
            .saturating_add(u64::from(c - b'0'))
            .min(DELTA_MAX)
    }))
}

/// Un `ETag` ben formato (RFC 9110 §8.8.3): `"…"` o `W/"…"`, dentro solo
/// caratteri ASCII visibili diversi da `"`. Niente spazi né a capo: il
/// foglietto resta una riga di quattro campi.
fn etag(s: &str) -> Option<&str> {
    let s = s.trim_matches(is_ows);
    let opaque = s.strip_prefix("W/").unwrap_or(s);
    let inner = opaque.strip_prefix('"')?.strip_suffix('"')?;
    inner
        .bytes()
        .all(|c| c == 0x21 || (0x23..=0x7e).contains(&c))
        .then_some(s)
}

impl CacheMeta {
    /// Età < `fresh_s`. Un `now_s` prima dell'arrivo (orologio tornato
    /// indietro) non è fresco. Consumatore: task 14.
    pub fn is_fresh(&self, now_s: u64) -> bool {
        now_s
            .checked_sub(self.stored_s)
            .is_some_and(|age| age < self.fresh_s)
    }

    /// Età < `fresh_s + stale_if_error_s`: si mostra solo se la rete non
    /// risponde. Consumatore: task 14.
    pub fn usable_on_error(&self, now_s: u64) -> bool {
        now_s
            .checked_sub(self.stored_s)
            .is_some_and(|age| age < self.fresh_s.saturating_add(self.stale_if_error_s))
    }

    /// Il foglietto dopo un 304 arrivato a `now_s`; `None` = file e
    /// foglietto si cancellano e la tessera si richiede. Consumatore: task 14.
    ///
    /// La regola, più stretta di RFC 9111 §4.3.4 apposta: **un 304 allunga
    /// la vita solo con il suo `max-age`; in ogni altro caso la tiene o
    /// l'accorcia; nel dubbio si riscarica.** Quindi:
    /// - un `Cache-Control` del 304 con `max-age` (e senza `no-store` né
    ///   `no-cache`) fa ripartire la vita da `now_s` esattamente come per un
    ///   200 ([`cache_meta`]): fresca per `max-age` meno l'età del 304, la
    ///   finestra d'errore solo dal suo `stale-if-error`. È quello che il
    ///   server dice in quella risposta, e così un server che ripete
    ///   `max-age` non riceve una richiesta condizionale a ogni uso;
    /// - altrimenti le nuove fini (freschezza e finestra d'errore) sono le
    ///   minori fra le fini assolute di prima e quelle che le intestazioni di
    ///   cache del 304 darebbero da `now_s`: un `Expires` più tardo non
    ///   allunga, `no-cache` dà fresca 0, un `Expires` leggibile e già
    ///   passato (non dopo `Date`, o non dopo `now_s` senza `Date`) dà fresca
    ///   0 ed errore 0 tenendo il file, e senza intestazioni di cache restano
    ///   le fini di prima;
    /// - `no-store`, o intestazioni che per [`cache_meta`] non vanno su disco
    ///   → `None`;
    /// - l'`ETag` del 304 dev'essere identico byte per byte a quello salvato
    ///   (stessa forma, debole o forte); diverso, malformato, o assente con
    ///   un `ETag` salvato → `None`; senza `ETag` da tutte e due le parti va
    ///   bene;
    /// - `now_s` prima di `stored_s` (orologio tornato indietro), o un `Age`,
    ///   un `Date` o un `Expires` che non si leggono → `None`.
    pub fn revalidated(&self, layer: Layer, h: &CacheHeaders, now_s: u64) -> Option<CacheMeta> {
        if now_s < self.stored_s {
            return None;
        }
        let same_etag = match (h.etag.map(|e| e.trim_matches(is_ows)), self.etag.as_deref()) {
            (None, None) => true,
            (Some(confirmed), Some(stored)) => confirmed == stored && etag(stored).is_some(),
            _ => false,
        };
        if !same_etag {
            return None;
        }
        if let Some(d) = h.date {
            http_date(d)?;
        }
        if let Some(e) = h.expires {
            http_date(e)?;
        }
        age_of(h, now_s)?;
        let restarts = match h.cache_control {
            Some(header) => {
                let rules = cache_control(header)?;
                rules.max_age.is_some() && !rules.no_cache
            }
            None => false,
        };
        if restarts {
            let mut meta = cache_meta(layer, h, now_s)?;
            meta.etag.clone_from(&self.etag);
            return Some(meta);
        }
        let old_fresh_end = self.stored_s.saturating_add(self.fresh_s);
        let old_usable_end = old_fresh_end.saturating_add(self.stale_if_error_s);
        let (fresh_end, usable_end) = if h.cache_control.is_some() || h.expires.is_some() {
            let (new_fresh_end, new_usable_end) = match cache_meta(layer, h, now_s) {
                Some(new) => {
                    let end = now_s.saturating_add(new.fresh_s);
                    (end, end.saturating_add(new.stale_if_error_s))
                }
                // Un `Expires` leggibile e già passato accorcia a 0, non
                // cancella: la volta dopo è un altro 304 leggero (m-12).
                None if expired_on_arrival(h, now_s) => (now_s, now_s),
                None => return None,
            };
            (
                old_fresh_end.min(new_fresh_end),
                old_usable_end.min(new_usable_end),
            )
        } else {
            (old_fresh_end, old_usable_end)
        };
        let fresh_s = fresh_end.saturating_sub(now_s);
        Some(CacheMeta {
            stored_s: now_s,
            fresh_s,
            stale_if_error_s: usable_end.saturating_sub(now_s).saturating_sub(fresh_s),
            etag: self.etag.clone(),
        })
    }

    /// La riga del foglietto: `<stored_s> <fresh_s> <stale_if_error_s> <etag>`,
    /// con `-` senza `ETag` (o con uno che non è ben formato). Consumatore:
    /// task 14.
    pub fn to_line(&self) -> String {
        let etag = self.etag.as_deref().and_then(exact_etag).unwrap_or("-");
        format!(
            "{} {} {} {}",
            self.stored_s, self.fresh_s, self.stale_if_error_s, etag
        )
    }

    /// Il foglietto da una riga di [`CacheMeta::to_line`], al più con un a
    /// capo in fondo. Qualunque altra cosa, o tempi oltre 2^31, è `None`: la
    /// tessera si cancella. Consumatore: task 14.
    pub fn from_line(s: &str) -> Option<CacheMeta> {
        let s = s
            .strip_suffix("\r\n")
            .or_else(|| s.strip_suffix('\n'))
            .unwrap_or(s);
        let mut fields = s.split(' ');
        let stored_s = digits(fields.next()?)?;
        let fresh_s = digits(fields.next()?).filter(|n| *n <= DELTA_MAX)?;
        let stale_if_error_s = digits(fields.next()?).filter(|n| *n <= DELTA_MAX)?;
        let etag = match fields.next()? {
            "-" => None,
            e => Some(exact_etag(e)?.to_owned()),
        };
        if fields.next().is_some() {
            return None;
        }
        Some(CacheMeta {
            stored_s,
            fresh_s,
            stale_if_error_s,
            etag,
        })
    }
}

/// Un `ETag` ben formato e senza spazi attorno.
fn exact_etag(s: &str) -> Option<&str> {
    etag(s).filter(|e| *e == s)
}

/// Un numero di sole cifre ASCII che sta in un `u64`.
fn digits(s: &str) -> Option<u64> {
    if s.is_empty() || !s.bytes().all(|c| c.is_ascii_digit()) {
        return None;
    }
    s.parse().ok()
}

/// Com'è andata una richiesta. Consumatore: task 14.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Outcome {
    /// È arrivata l'immagine.
    Ok,
    /// 304: la copia su disco vale ancora.
    NotModified,
    /// 404: la tessera non c'è.
    Missing,
    /// Il servizio rifiuta (per Esri: la chiave).
    Rejected(u16),
    /// Il servizio chiede di rallentare, ha un errore suo o risponde in un
    /// modo che non si usa.
    Busy(u16),
    /// Nessuna risposta.
    Network,
    /// Una risposta che non è una tessera valida.
    Invalid,
}

/// Lo stato HTTP letto secondo il servizio (spec §9.6). `is_image` dice se
/// il corpo è un'immagine. Consumatore: task 14.
pub fn outcome_of_status(layer: Layer, status: u16, is_image: bool) -> Outcome {
    match status {
        200 if is_image => Outcome::Ok,
        // Esri con una chiave che non va risponde 200 con un errore in JSON.
        200 => match layer {
            Layer::Satellite => Outcome::Rejected(200),
            Layer::Streets => Outcome::Invalid,
        },
        304 => Outcome::NotModified,
        404 => Outcome::Missing,
        401 | 403 | 498 | 499 => Outcome::Rejected(status),
        _ => Outcome::Busy(status),
    }
}

/// Lo stato di un servizio per l'etichetta della mappa (spec §9.6).
/// Consumatori: task 14 e 15.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum HostState {
    /// Il servizio risponde: nessuna attesa.
    Ok,
    /// Tre richieste di fila senza risposta; si esce con una risposta.
    Offline,
    /// Il servizio ha chiesto di rallentare o ha rifiutato: niente
    /// richieste fino a `until`.
    Paused {
        /// Lo stato HTTP che ha fermato il servizio.
        status: u16,
        /// La fine della pausa, solo per mostrarla: l'attesa vera è interna.
        until: Instant,
    },
    /// Esri ha rifiutato la chiave: niente richieste fino al cambio.
    KeyRejected {
        /// Lo stato HTTP del rifiuto (200 per un errore in JSON).
        status: u16,
    },
    /// Tessere non valide: niente richieste per 5 min.
    Invalid,
}

/// Richieste in volo al più, per tutti e due i servizi insieme (spec §9.7).
/// Consumatore: task 14.
pub const MAX_IN_FLIGHT: usize = 2;
/// Il tempo minimo fra due partenze verso lo stesso servizio: otto nuove
/// richieste al secondo (spec §9.7). Consumatore: task 14.
pub const MIN_START_GAP: Duration = Duration::from_millis(125);

/// Quante risposte mancate di fila mettono un servizio non in linea.
const OFFLINE_AFTER: u32 = 3;
/// Quanto resta non in linea prima della tessera di prova.
const OFFLINE_WAIT: Duration = Duration::from_secs(30);
/// Il primo ritardo di una tessera fallita; poi il doppio.
const FIRST_RETRY: Duration = Duration::from_secs(30);
/// Il ritardo più lungo.
const MAX_RETRY: Duration = Duration::from_secs(300);
/// La pausa dopo un 429.
const TOO_MANY_WAIT: Duration = Duration::from_secs(300);
/// La pausa dopo un rifiuto di OpenStreetMap.
const REFUSED_WAIT: Duration = Duration::from_secs(600);
/// La pausa dopo tessere non valide.
const INVALID_WAIT: Duration = Duration::from_secs(300);
/// Quante tessere mancanti (404) si ricordano al più; oltre esce la più
/// vecchia, che si potrà chiedere di nuovo.
const MISSING_MAX: usize = 4096;

/// Il ritardo dopo `failures` fallimenti di fila: 30 s, 60, 120, 240, 300…
fn retry_wait(failures: u32) -> Duration {
    let doublings = failures.saturating_sub(1).min(4);
    (FIRST_RETRY * (1 << doublings)).min(MAX_RETRY)
}

/// Un'attesa che comincia a `since`. Si confronta senza sommare istanti:
/// un `now` prima di `since` (tempo che torna indietro) tiene ancora fermi.
#[derive(Debug, Clone, Copy)]
struct Hold {
    since: Instant,
    wait: Duration,
}

impl Hold {
    fn holds(&self, now: Instant) -> bool {
        now.saturating_duration_since(self.since) < self.wait
    }

    /// La fine dell'attesa, solo per mostrarla; se l'istante traboccasse,
    /// l'inizio (l'attesa vera resta quella di `holds`).
    fn until(&self) -> Instant {
        self.since.checked_add(self.wait).unwrap_or(self.since)
    }
}

/// Lo stato di un servizio dentro la coda.
#[derive(Debug, Default)]
struct Host {
    last_start: Option<Instant>,
    network_failures: u32,
    /// Presente da `OFFLINE_AFTER` risposte mancate fino alla prima risposta.
    offline: Option<Hold>,
    busy_failures: u32,
    paused: Option<(u16, Hold)>,
    key_rejected: Option<u16>,
    invalid: Option<Hold>,
}

impl Host {
    /// Ferma il servizio, ma una pausa più corta non accorcia una più lunga.
    fn pause(&mut self, status: u16, hold: Hold, now: Instant) {
        let longer = match self.paused {
            Some((_, old)) if old.holds(now) => {
                hold.since.saturating_duration_since(old.since) + hold.wait >= old.wait
            }
            _ => true,
        };
        if longer {
            self.paused = Some((status, hold));
        }
    }
}

/// I ritardi di una tessera fallita.
#[derive(Debug, Clone, Copy)]
struct Retry {
    failures: u32,
    hold: Hold,
}

/// La coda delle richieste di tessere (spec §9.7): solo le tessere visibili,
/// al più [`MAX_IN_FLIGHT`] in volo, [`MIN_START_GAP`] fra due partenze verso
/// lo stesso servizio, ritardi e pause quando il servizio non risponde o
/// rifiuta. Il tempo lo passa chi chiama: nessuna attesa qui dentro.
/// Consumatore: task 14 (thread «gc-tiles»).
#[derive(Debug, Default)]
pub struct Scheduler {
    /// Il livello dell'ultima vista data a `want`.
    layer: Option<Layer>,
    /// Le tessere dell'ultima vista, valide e senza doppioni, nel suo ordine.
    visible: Vec<TileId>,
    /// Quelle che aspettano di partire, nell'ordine della vista.
    queue: Vec<TileId>,
    in_flight: Vec<(Layer, TileId)>,
    /// La tessera di prova di un servizio che la vista non sta usando
    /// (`Scheduler::want_probe`).
    probe: Option<(Layer, TileId)>,
    /// La tessera di prova che ha già avuto la sua risposta: non si richiede finché la
    /// prova non si toglie.
    probed: Option<(Layer, TileId)>,
    streets: Host,
    satellite: Host,
    retries: HashMap<(Layer, TileId), Retry>,
    /// Le tessere che il servizio non ha (404), per questa sessione e al
    /// più [`MISSING_MAX`].
    missing: HashSet<(Layer, TileId)>,
    /// Le stesse, dalla più vecchia, per il tetto di [`MISSING_MAX`].
    missing_order: VecDeque<(Layer, TileId)>,
}

impl Scheduler {
    /// Una coda vuota, con i due servizi in linea. Consumatore: task 14.
    pub fn new() -> Scheduler {
        Scheduler::default()
    }

    /// La vista di adesso: sostituisce tutta la coda, anche quella dell'altro
    /// livello. Restano in coda solo le tessere di `visible` che `have` non
    /// ha, che non sono in volo e che il servizio non ha già detto di non
    /// avere, nell'ordine dato. Le tessere fuori dagli zoom della mappa
    /// (3-19) o dal mondo non si chiedono mai. Consumatore: task 14.
    pub fn want(&mut self, layer: Layer, visible: &[TileId], have: &dyn Fn(TileId) -> bool) {
        let mut seen = HashSet::new();
        self.layer = Some(layer);
        self.visible = visible
            .iter()
            .copied()
            .filter(|t| in_world(*t) && seen.insert(*t))
            .collect();
        self.queue = self
            .visible
            .iter()
            .copied()
            .filter(|t| !have(*t) && self.may_ask(layer, *t))
            .collect();
    }

    /// La prossima richiesta da far partire adesso, se ce n'è una: niente con
    /// [`MAX_IN_FLIGHT`] richieste in volo, prima di [`MIN_START_GAP`]
    /// dall'ultima partenza verso il servizio, con il servizio fermo, o se
    /// ogni tessera in coda aspetta il suo ritardo. Un servizio non in linea
    /// dopo 30 s lascia partire una sola tessera di prova. Consumatore: task 14.
    pub fn next(&mut self, now: Instant) -> Option<(Layer, TileId)> {
        if self.in_flight.len() >= MAX_IN_FLIGHT {
            return None;
        }
        self.next_of_view(now).or_else(|| self.next_probe(now))
    }

    /// La prossima tessera della vista.
    fn next_of_view(&mut self, now: Instant) -> Option<(Layer, TileId)> {
        let layer = self.layer?;
        if self.stopped(layer, now) {
            return None;
        }
        let pos = self.queue.iter().position(|t| {
            self.retries
                .get(&(layer, *t))
                .is_none_or(|retry| !retry.hold.holds(now))
        })?;
        let t = self.queue.remove(pos);
        self.in_flight.push((layer, t));
        self.host_mut(layer).last_start = Some(now);
        Some((layer, t))
    }

    /// La tessera di prova, se il suo servizio può rispondere adesso.
    fn next_probe(&mut self, now: Instant) -> Option<(Layer, TileId)> {
        let (layer, t) = self.probe?;
        let retry_waits = self
            .retries
            .get(&(layer, t))
            .is_some_and(|retry| retry.hold.holds(now));
        if self.layer == Some(layer) || !self.may_ask(layer, t) || retry_waits {
            return None;
        }
        if self.stopped(layer, now) {
            return None;
        }
        self.in_flight.push((layer, t));
        self.host_mut(layer).last_start = Some(now);
        Some((layer, t))
    }

    /// Il servizio non lascia partire una richiesta adesso: ferma per la chiave, la
    /// pausa o le tessere non valide, in attesa della tessera di prova, o troppo vicino
    /// all'ultima partenza.
    fn stopped(&self, layer: Layer, now: Instant) -> bool {
        let probing = self.in_flight.iter().any(|(l, _)| *l == layer);
        let host = self.host(layer);
        host.key_rejected.is_some()
            || host.paused.is_some_and(|(_, hold)| hold.holds(now))
            || host.invalid.is_some_and(|hold| hold.holds(now))
            || host.offline.is_some_and(|hold| hold.holds(now) || probing)
            || host
                .last_start
                .is_some_and(|last| now.saturating_duration_since(last) < MIN_START_GAP)
    }

    /// Una tessera della vista chiesta a un servizio che la vista non usa, per sapere
    /// se risponde di nuovo (la mappa mostra Strade perché Esri non risponde, o resta
    /// su Satellite perché nemmeno Strade risponde): parte
    /// solo quando il servizio può rispondere (con la sua attesa finita, una sola alla
    /// volta) e solo dopo le tessere della vista; la prima risposta, di qualsiasi
    /// genere, la chiude (la stessa tessera non si richiede finché non si dà `None`) e
    /// `state` dice com'è il servizio. `None` la toglie; una per il servizio della
    /// vista non si chiede.
    pub fn want_probe(&mut self, probe: Option<(Layer, TileId)>) {
        if probe.is_none() {
            self.probed = None;
        }
        self.probe = probe.filter(|(_, t)| in_world(*t) && self.probed != probe);
    }

    /// La fine di una richiesta partita con [`Scheduler::next`]; una che non
    /// è in volo non cambia niente. Una tessera fallita torna in coda, dopo
    /// il suo ritardo, solo se è ancora nella vista. Consumatore: task 14.
    pub fn done(&mut self, layer: Layer, t: TileId, outcome: Outcome, now: Instant) {
        let Some(pos) = self.in_flight.iter().position(|f| *f == (layer, t)) else {
            return;
        };
        self.in_flight.remove(pos);
        // Un ritardo si dimentica 5 min dopo la sua fine: la tessera, se
        // fallisce ancora, riparte da 30 s.
        self.retries.retain(|_, retry| {
            now.saturating_duration_since(retry.hold.since) < retry.hold.wait + MAX_RETRY
        });
        if outcome != Outcome::Network && self.probe == Some((layer, t)) {
            self.probe = None;
            self.probed = Some((layer, t));
        }
        let host = self.host_mut(layer);
        if outcome == Outcome::Network {
            host.network_failures = host.network_failures.saturating_add(1);
            if host.network_failures >= OFFLINE_AFTER {
                host.offline = Some(Hold {
                    since: now,
                    wait: OFFLINE_WAIT,
                });
            }
        } else {
            // Il servizio ha risposto: la rete c'è.
            host.network_failures = 0;
            host.offline = None;
        }
        match outcome {
            Outcome::Ok | Outcome::NotModified => {
                host.busy_failures = 0;
                self.retries.remove(&(layer, t));
            }
            Outcome::Missing => {
                host.busy_failures = 0;
                self.retries.remove(&(layer, t));
                self.remember_missing(layer, t);
            }
            Outcome::Network => {
                self.delay(layer, t, now);
                self.requeue(layer, t);
            }
            Outcome::Busy(status) => {
                host.busy_failures = host.busy_failures.saturating_add(1);
                let wait = if status == 429 {
                    TOO_MANY_WAIT
                } else {
                    retry_wait(host.busy_failures)
                };
                host.pause(status, Hold { since: now, wait }, now);
                self.delay(layer, t, now);
                self.requeue(layer, t);
            }
            Outcome::Rejected(status) => {
                match layer {
                    Layer::Streets => host.pause(
                        status,
                        Hold {
                            since: now,
                            wait: REFUSED_WAIT,
                        },
                        now,
                    ),
                    Layer::Satellite => host.key_rejected = Some(status),
                }
                self.requeue(layer, t);
            }
            Outcome::Invalid => {
                host.invalid = Some(Hold {
                    since: now,
                    wait: INVALID_WAIT,
                });
                self.requeue(layer, t);
            }
        }
    }

    /// La chiave ArcGIS è cambiata o è stata tolta: Satellite non è più
    /// fermo per la chiave. Consumatore: task 14.
    pub fn key_changed(&mut self) {
        self.satellite.key_rejected = None;
    }

    /// Lo stato del servizio a `now`, dal più grave: chiave rifiutata,
    /// pausa, tessere non valide, non in linea. Consumatori: task 14 e 15.
    pub fn state(&self, layer: Layer, now: Instant) -> HostState {
        let host = self.host(layer);
        if let Some(status) = host.key_rejected {
            return HostState::KeyRejected { status };
        }
        if let Some((status, hold)) = host.paused.filter(|(_, hold)| hold.holds(now)) {
            return HostState::Paused {
                status,
                until: hold.until(),
            };
        }
        if host.invalid.is_some_and(|hold| hold.holds(now)) {
            return HostState::Invalid;
        }
        if host.offline.is_some() {
            return HostState::Offline;
        }
        HostState::Ok
    }

    fn host(&self, layer: Layer) -> &Host {
        match layer {
            Layer::Streets => &self.streets,
            Layer::Satellite => &self.satellite,
        }
    }

    fn host_mut(&mut self, layer: Layer) -> &mut Host {
        match layer {
            Layer::Streets => &mut self.streets,
            Layer::Satellite => &mut self.satellite,
        }
    }

    /// Ricorda una tessera mancante; oltre [`MISSING_MAX`] dimentica la più
    /// vecchia.
    fn remember_missing(&mut self, layer: Layer, t: TileId) {
        if self.missing.insert((layer, t)) {
            self.missing_order.push_back((layer, t));
        }
        while self.missing_order.len() > MISSING_MAX {
            if let Some(old) = self.missing_order.pop_front() {
                self.missing.remove(&old);
            }
        }
    }

    fn may_ask(&self, layer: Layer, t: TileId) -> bool {
        !self.in_flight.contains(&(layer, t)) && !self.missing.contains(&(layer, t))
    }

    /// Il ritardo della tessera dopo un fallimento in più.
    fn delay(&mut self, layer: Layer, t: TileId, now: Instant) {
        let failures = self
            .retries
            .get(&(layer, t))
            .map_or(1, |retry| retry.failures.saturating_add(1));
        self.retries.insert(
            (layer, t),
            Retry {
                failures,
                hold: Hold {
                    since: now,
                    wait: retry_wait(failures),
                },
            },
        );
    }

    /// Rimette in coda una tessera fallita, al suo posto nella vista, solo se
    /// la vista di adesso è del suo livello e la contiene.
    fn requeue(&mut self, layer: Layer, t: TileId) {
        if self.layer != Some(layer) || self.queue.contains(&t) || !self.may_ask(layer, t) {
            return;
        }
        let Some(rank) = self.visible.iter().position(|v| *v == t) else {
            return;
        };
        let at = self
            .queue
            .iter()
            .position(|q| self.visible.iter().position(|v| v == q) > Some(rank))
            .unwrap_or(self.queue.len());
        self.queue.insert(at, t);
    }
}

/// Vero per una tessera dentro i livelli che si chiedono alla rete (`MIN_ZOOM` …
/// `MAX_TILE_ZOOM`) e dentro il mondo.
fn in_world(t: TileId) -> bool {
    let side = 1u64 << t.z.min(63);
    (MIN_ZOOM..=MAX_TILE_ZOOM).contains(&t.z) && u64::from(t.x) < side && u64::from(t.y) < side
}

/// Il massimo della cache su disco (spec §9.7). Consumatore: task 14.
pub const DISK_MAX: u64 = 200 * 1024 * 1024;
/// Dove scende la cache quando supera [`DISK_MAX`]. Consumatore: task 14.
pub const DISK_KEEP: u64 = 160 * 1024 * 1024;

/// I file da togliere, dai più vecchi, perché il totale scenda a DISK_KEEP; vuoto se il totale è ≤ DISK_MAX.
/// Ogni voce è (file, byte, `stored_s`); a pari età va prima il nome minore.
/// Consumatore: task 14.
pub fn evictions(files: &[(String, u64 /* byte */, u64 /* stored_s */)]) -> Vec<String> {
    let mut total: u128 = files.iter().map(|(_, bytes, _)| u128::from(*bytes)).sum();
    if total <= u128::from(DISK_MAX) {
        return Vec::new();
    }
    let mut oldest: Vec<&(String, u64, u64)> = files.iter().collect();
    oldest.sort_by(|a, b| (a.2, &a.0).cmp(&(b.2, &b.0)));
    let mut out = Vec::new();
    for (name, bytes, _) in oldest {
        if total <= u128::from(DISK_KEEP) {
            break;
        }
        total -= u128::from(*bytes);
        out.push(name.clone());
    }
    out
}
#[cfg(test)]
mod tests {
    use super::*;

    const MB: u64 = 1024 * 1024;

    fn tile(z: u8, x: u32, y: u32) -> TileId {
        TileId { z, x, y }
    }

    fn row(n: u32, x0: u32) -> Vec<TileId> {
        (0..n).map(|i| tile(17, x0 + i, 46_923)).collect()
    }

    fn ms(n: u64) -> Duration {
        Duration::from_millis(n)
    }

    fn secs(n: u64) -> Duration {
        Duration::from_secs(n)
    }

    fn cc(cache_control: &str) -> CacheHeaders<'_> {
        CacheHeaders {
            cache_control: Some(cache_control),
            ..CacheHeaders::default()
        }
    }

    fn meta(layer: Layer, h: CacheHeaders) -> Option<(u64, u64)> {
        cache_meta(layer, &h, 1_000).map(|m| (m.fresh_s, m.stale_if_error_s))
    }

    fn nothing(_: TileId) -> bool {
        false
    }

    // ---- servizi, indirizzi, file ----

    #[test]
    fn paths() {
        let t = tile(17, 69_537, 46_923);
        assert_eq!(tile_path(Layer::Streets, t), "/17/69537/46923.png");
        assert_eq!(
            tile_path(Layer::Satellite, t),
            "/arcgis/rest/services/World_Imagery/MapServer/tile/17/46923/69537"
        );
        assert_eq!(cache_file(Layer::Streets, t), "osm/17/69537/46923.png");
        assert_eq!(cache_file(Layer::Satellite, t), "esri/17/69537/46923.jpg");
    }

    #[test]
    fn providers() {
        let osm = provider(Layer::Streets);
        assert_eq!(osm.host, "tile.openstreetmap.org");
        assert_eq!((osm.folder, osm.ext), ("osm", "png"));
        assert_eq!(osm.attribution, "© OpenStreetMap contributors");
        assert_eq!(osm.link, "https://www.openstreetmap.org/copyright");
        assert!(!osm.needs_key);
        assert_eq!(osm.fallback_fresh_s, Some(604_800));
        let esri = provider(Layer::Satellite);
        assert_eq!(esri.host, "ibasemaps-api.arcgis.com");
        assert_eq!((esri.folder, esri.ext), ("esri", "jpg"));
        assert_eq!(
            esri.attribution,
            "Powered by Esri · Esri, Maxar, Earthstar Geographics, and the GIS User Community"
        );
        assert_eq!(esri.link, "https://www.esri.com");
        assert!(esri.needs_key);
        assert_eq!(esri.fallback_fresh_s, None);
    }

    #[test]
    fn the_paths_carry_no_key() {
        for layer in [Layer::Streets, Layer::Satellite] {
            let t = tile(19, 524_287, 0);
            for s in [tile_path(layer, t), cache_file(layer, t)] {
                assert!(
                    !s.contains('?') && !s.contains('&') && !s.contains('='),
                    "{s}"
                );
                assert!(!s.to_ascii_lowercase().contains("token"), "{s}");
            }
        }
    }

    #[test]
    fn cache_files_never_leave_the_cache_folder() {
        let tiles = [
            tile(0, 0, 0),
            tile(u8::MAX, u32::MAX, u32::MAX),
            tile(19, 524_287, 524_287),
        ];
        for layer in [Layer::Streets, Layer::Satellite] {
            let p = provider(layer);
            for t in tiles {
                let f = cache_file(layer, t);
                let parts: Vec<&str> = f.split('/').collect();
                assert_eq!(parts.len(), 4, "{f}");
                assert_eq!(parts[0], p.folder);
                for dir in &parts[1..3] {
                    assert!(
                        !dir.is_empty() && dir.bytes().all(|c| c.is_ascii_digit()),
                        "{f}"
                    );
                }
                let (name, ext) = parts[3].split_once('.').unwrap();
                assert!(
                    !name.is_empty() && name.bytes().all(|c| c.is_ascii_digit()),
                    "{f}"
                );
                assert_eq!(ext, p.ext);
            }
        }
    }

    // ---- cache HTTP ----

    #[test]
    fn the_osm_headers_of_today() {
        let h = CacheHeaders {
            cache_control: Some(
                "max-age=92720, stale-while-revalidate=604800, stale-if-error=604800",
            ),
            age: Some("2131"),
            etag: Some("\"9a1b3c\""),
            expires: None,
            date: None,
        };
        assert_eq!(
            cache_meta(Layer::Streets, &h, 1_000),
            Some(CacheMeta {
                stored_s: 1_000,
                fresh_s: 90_589,
                stale_if_error_s: 604_800,
                etag: Some("\"9a1b3c\"".to_owned()),
            })
        );
    }

    #[test]
    fn no_store_is_never_stored() {
        for layer in [Layer::Streets, Layer::Satellite] {
            assert_eq!(meta(layer, cc("no-store")), None);
            assert_eq!(meta(layer, cc("max-age=600, no-store")), None);
            assert_eq!(meta(layer, cc("No-Store=\"x\", max-age=600")), None);
        }
    }

    #[test]
    fn esri_without_headers_is_never_stored() {
        assert_eq!(meta(Layer::Satellite, CacheHeaders::default()), None);
        let only_etag = CacheHeaders {
            etag: Some("\"e\""),
            ..CacheHeaders::default()
        };
        assert_eq!(meta(Layer::Satellite, only_etag), None);
    }

    #[test]
    fn esri_with_a_max_age_is_stored_for_that_long() {
        assert_eq!(
            meta(Layer::Satellite, cc("max-age=86400")),
            Some((86_400, 0))
        );
    }

    #[test]
    fn osm_without_headers_keeps_seven_days() {
        assert_eq!(
            meta(Layer::Streets, CacheHeaders::default()),
            Some((604_800, 0))
        );
        let aged = CacheHeaders {
            age: Some("800"),
            ..CacheHeaders::default()
        };
        assert_eq!(meta(Layer::Streets, aged), Some((604_000, 0)));
    }

    #[test]
    fn must_revalidate_forbids_stale_use() {
        assert_eq!(
            meta(Layer::Streets, cc("max-age=0, must-revalidate")),
            Some((0, 0))
        );
        assert_eq!(
            meta(
                Layer::Streets,
                cc("max-age=60, must-revalidate, stale-if-error=600")
            ),
            Some((60, 0))
        );
        assert_eq!(meta(Layer::Streets, cc("must-revalidate")), Some((0, 0)));
    }

    #[test]
    fn no_cache_means_revalidate_every_time() {
        assert_eq!(meta(Layer::Streets, cc("no-cache")), Some((0, 0)));
        assert_eq!(
            meta(
                Layer::Streets,
                cc("max-age=600, no-cache, stale-if-error=600")
            ),
            Some((0, 0))
        );
        assert_eq!(
            meta(Layer::Streets, cc("no-cache=\"Set-Cookie\", max-age=600")),
            Some((0, 0))
        );
    }

    #[test]
    fn a_header_without_a_lifetime_gets_no_fallback() {
        // Cache-Control c'è ma non dà una durata: niente ripiego dei 7 giorni.
        assert_eq!(meta(Layer::Streets, cc("public")), Some((0, 0)));
        assert_eq!(
            meta(Layer::Satellite, cc("public, stale-if-error=60")),
            Some((0, 60))
        );
    }

    #[test]
    fn shared_cache_directives_do_not_apply_to_us() {
        assert_eq!(
            meta(Layer::Streets, cc("s-maxage=999999, max-age=60")),
            Some((60, 0))
        );
        assert_eq!(meta(Layer::Streets, cc("s-maxage=999999")), Some((0, 0)));
        assert_eq!(
            meta(
                Layer::Streets,
                cc("proxy-revalidate, max-age=60, stale-if-error=9")
            ),
            Some((60, 9))
        );
        assert_eq!(
            meta(Layer::Satellite, cc("private, max-age=60")),
            Some((60, 0))
        );
        assert_eq!(
            meta(Layer::Satellite, cc("private=\"Set-Cookie\", max-age=60")),
            Some((60, 0))
        );
    }

    #[test]
    fn directives_are_case_insensitive_and_may_be_quoted() {
        assert_eq!(
            meta(Layer::Streets, cc("MAX-AGE=60,Stale-If-Error=\"30\"")),
            Some((60, 30))
        );
        assert_eq!(meta(Layer::Streets, cc(" , max-age=60 ,, ")), Some((60, 0)));
        assert_eq!(
            meta(Layer::Streets, cc("ext=\"a, b\\\" no-store\", max-age=60")),
            Some((60, 0))
        );
    }

    #[test]
    fn a_malformed_header_never_reaches_the_disk() {
        for bad in [
            "",
            " , ",
            "max-age",
            "max-age=",
            "max-age=-1",
            "max-age=+5",
            "max-age=1.5",
            "max-age=abc",
            "max-age=60 junk",
            "max-age = 60",
            "max-age=60; stale-if-error=5",
            "max-age=\"60",
            "max-age=\"6 0\"",
            "max-age=60, max-age=60",
            "max-age=60, max-age=10",
            "max-age=60, stale-if-error=1, stale-if-error=2",
            "max-age=60, \"quoted-name\"",
            "max-age=६०",
            "max-age=60, è",
        ] {
            assert_eq!(meta(Layer::Streets, cc(bad)), None, "{bad:?}");
            assert_eq!(meta(Layer::Satellite, cc(bad)), None, "{bad:?}");
        }
    }

    #[test]
    fn huge_numbers_are_capped_at_two_to_the_thirty_one() {
        assert_eq!(
            meta(
                Layer::Streets,
                cc("max-age=99999999999999999999999999, stale-if-error=4294967296")
            ),
            Some((2_147_483_648, 2_147_483_648))
        );
        let h = CacheHeaders {
            cache_control: Some("max-age=600"),
            age: Some("99999999999999999999999999"),
            etag: None,
            expires: None,
            date: None,
        };
        assert_eq!(meta(Layer::Streets, h), Some((0, 0)));
    }

    #[test]
    fn age_eats_freshness_then_the_error_window() {
        let at = |cache_control, age| CacheHeaders {
            cache_control: Some(cache_control),
            age: Some(age),
            etag: None,
            expires: None,
            date: None,
        };
        assert_eq!(
            meta(Layer::Streets, at("max-age=100, stale-if-error=50", "30")),
            Some((70, 50))
        );
        assert_eq!(
            meta(Layer::Streets, at("max-age=100, stale-if-error=50", "120")),
            Some((0, 30))
        );
        assert_eq!(
            meta(Layer::Streets, at("max-age=100, stale-if-error=50", "500")),
            Some((0, 0))
        );
        assert_eq!(
            meta(Layer::Streets, at("max-age=100", " 30\t")),
            Some((70, 0))
        );
    }

    #[test]
    fn a_malformed_age_never_reaches_the_disk() {
        for age in ["", "-5", "abc", "1, 2", "1.0", "+3"] {
            let h = CacheHeaders {
                cache_control: Some("max-age=600"),
                age: Some(age),
                etag: None,
                expires: None,
                date: None,
            };
            assert_eq!(meta(Layer::Streets, h), None, "{age:?}");
            let no_cc = CacheHeaders {
                age: Some(age),
                ..CacheHeaders::default()
            };
            assert_eq!(meta(Layer::Streets, no_cc), None, "{age:?}");
        }
    }

    #[test]
    fn only_a_well_formed_etag_is_kept() {
        let with = |etag| {
            let h = CacheHeaders {
                cache_control: Some("max-age=60"),
                age: None,
                etag: Some(etag),
                expires: None,
                date: None,
            };
            cache_meta(Layer::Streets, &h, 0).map(|m| m.etag)
        };
        assert_eq!(with("\"abc\""), Some(Some("\"abc\"".to_owned())));
        assert_eq!(with("W/\"abc\""), Some(Some("W/\"abc\"".to_owned())));
        assert_eq!(with("\"\""), Some(Some("\"\"".to_owned())));
        for bad in [
            "abc", "\"a b\"", "\"a\nb\"", "\"abc", "\"a\"b\"", "w/\"a\"", "\"è\"", "",
        ] {
            assert_eq!(with(bad), Some(None), "{bad:?}");
        }
    }

    #[test]
    fn freshness_edges() {
        let m = CacheMeta {
            stored_s: 1_000,
            fresh_s: 100,
            stale_if_error_s: 50,
            etag: None,
        };
        assert!(m.is_fresh(1_000));
        assert!(m.is_fresh(1_099));
        assert!(!m.is_fresh(1_100));
        assert!(m.usable_on_error(1_149));
        assert!(!m.usable_on_error(1_150));
        // Un orologio tornato indietro non allunga niente.
        assert!(!m.is_fresh(999));
        assert!(!m.usable_on_error(999));
        let forever = CacheMeta {
            stored_s: 0,
            fresh_s: u64::MAX,
            stale_if_error_s: u64::MAX,
            etag: None,
        };
        assert!(forever.usable_on_error(u64::MAX - 1));
    }

    #[test]
    fn meta_line_round_trips() {
        let with_etag = CacheMeta {
            stored_s: 1_764_633_600,
            fresh_s: 90_589,
            stale_if_error_s: 604_800,
            etag: Some("W/\"9a1b-3c\"".to_owned()),
        };
        assert_eq!(with_etag.to_line(), "1764633600 90589 604800 W/\"9a1b-3c\"");
        assert_eq!(
            CacheMeta::from_line(&with_etag.to_line()),
            Some(with_etag.clone())
        );
        assert_eq!(
            CacheMeta::from_line(&format!("{}\r\n", with_etag.to_line())),
            Some(with_etag)
        );
        let without = CacheMeta {
            stored_s: 0,
            fresh_s: 0,
            stale_if_error_s: 0,
            etag: None,
        };
        assert_eq!(without.to_line(), "0 0 0 -");
        assert_eq!(CacheMeta::from_line("0 0 0 -\n"), Some(without));
    }

    #[test]
    fn an_etag_that_would_break_the_line_is_not_written() {
        let m = CacheMeta {
            stored_s: 5,
            fresh_s: 6,
            stale_if_error_s: 7,
            etag: Some("\"a\"\n9 9 9 -".to_owned()),
        };
        assert_eq!(m.to_line(), "5 6 7 -");
    }

    #[test]
    fn a_broken_meta_line_is_none() {
        for bad in [
            "",
            "\n",
            "1 2 3",
            "1 2 3 - x",
            "1  2 3 -",
            " 1 2 3 -",
            "1 2 3 -\n\n",
            "a 2 3 -",
            "+1 2 3 -",
            "-1 2 3 -",
            "1 2 3 abc",
            "1 2 3 \"a\" ",
            "18446744073709551616 2 3 -",
            "1 2147483649 3 -",
            "1 2 2147483649 -",
            "1\t2 3 -",
        ] {
            assert_eq!(CacheMeta::from_line(bad), None, "{bad:?}");
        }
    }

    // ---- Expires, Date e 304 ----

    const DATE: &str = "Sun, 06 Nov 1994 08:49:37 GMT";
    const DATE_S: u64 = 784_111_777;
    const HOUR_LATER: &str = "Sun, 06 Nov 1994 09:49:37 GMT";

    fn dated<'a>(
        cache_control: Option<&'a str>,
        expires: &'a str,
        date: Option<&'a str>,
    ) -> CacheHeaders<'a> {
        CacheHeaders {
            cache_control,
            expires: Some(expires),
            date,
            ..CacheHeaders::default()
        }
    }

    #[test]
    fn http_dates_are_read_exactly() {
        assert_eq!(http_date(DATE), Some(DATE_S));
        assert_eq!(http_date(HOUR_LATER), Some(DATE_S + 3_600));
        assert_eq!(http_date("Thu, 01 Jan 1970 00:00:00 GMT"), Some(0));
        assert_eq!(
            http_date("Wed, 01 Mar 2000 00:00:00 GMT"),
            Some(951_868_800)
        );
        assert_eq!(http_date("Tue, 29 Feb 1972 00:00:00 GMT"), Some(68_169_600));
        assert_eq!(
            http_date("Tue, 29 Feb 2000 12:00:00 GMT"),
            Some(951_825_600)
        );
        assert_eq!(
            http_date("Fri, 31 Dec 9999 23:59:59 GMT"),
            Some(253_402_300_799)
        );
        assert_eq!(http_date(" Sun, 06 Nov 1994 08:49:37 GMT\t"), Some(DATE_S));
    }

    #[test]
    fn unreadable_http_dates_are_none() {
        for bad in [
            "",
            "0",
            "-1",
            "Sunday, 06-Nov-94 08:49:37 GMT",
            "Sun Nov  6 08:49:37 1994",
            "Sun, 06 Nov 1994 08:49:37 UTC",
            "Sun, 06 Nov 1994 08:49:37 +0000",
            "Sun, 6 Nov 1994 08:49:37 GMT",
            "Mon, 06 Nov 1994 08:49:37 GMT",
            "Sun, 06 nov 1994 08:49:37 GMT",
            "sun, 06 Nov 1994 08:49:37 GMT",
            "Thu, 29 Feb 2001 00:00:00 GMT",
            "Mon, 29 Feb 2100 00:00:00 GMT",
            "Mon, 31 Feb 2000 00:00:00 GMT",
            "Sat, 00 Jan 2000 00:00:00 GMT",
            "Wed, 31 Dec 1969 23:59:59 GMT",
            "Sun, 06 Nov 1994 24:00:00 GMT",
            "Sun, 06 Nov 1994 08:60:00 GMT",
            "Sun, 06 Nov 1994 08:49:60 GMT",
            "Sun, 06 Nov 1994 08:49:è GMT",
            "Sun, 06 Nov 1994 08:49:+7 GMT",
            "Sun, 06 Nov 199a 08:49:37 GMT",
            "Sun, 06 Nov 1994 08:49:37 GMTX",
            "Sun,  06 Nov 1994 08:49:37 GM",
            "Sun, 06 Nov 1994 08:49:37 GMT, Sun, 06 Nov 1994 08:49:37 GMT",
        ] {
            assert_eq!(http_date(bad), None, "{bad:?}");
        }
    }

    #[test]
    fn expires_without_cache_control_is_honoured() {
        for layer in [Layer::Streets, Layer::Satellite] {
            assert_eq!(
                meta(layer, dated(None, HOUR_LATER, Some(DATE))),
                Some((3_600, 0))
            );
            let aged = CacheHeaders {
                age: Some("600"),
                ..dated(None, HOUR_LATER, Some(DATE))
            };
            assert_eq!(meta(layer, aged), Some((3_000, 0)));
            // Senza Date si conta da adesso.
            let m = cache_meta(layer, &dated(None, HOUR_LATER, None), DATE_S + 600);
            assert_eq!(m.map(|m| (m.fresh_s, m.stale_if_error_s)), Some((3_000, 0)));
        }
        // Con un Cache-Control senza durata vale Expires, con la sua finestra d'errore.
        assert_eq!(
            meta(
                Layer::Streets,
                dated(Some("public, stale-if-error=60"), HOUR_LATER, Some(DATE))
            ),
            Some((3_600, 60))
        );
        assert_eq!(
            meta(
                Layer::Streets,
                dated(None, "Fri, 31 Dec 9999 23:59:59 GMT", Some(DATE))
            ),
            Some((2_147_483_648, 0))
        );
    }

    #[test]
    fn max_age_wins_over_expires() {
        assert_eq!(
            meta(
                Layer::Streets,
                dated(Some("max-age=60"), HOUR_LATER, Some(DATE))
            ),
            Some((60, 0))
        );
        assert_eq!(
            meta(Layer::Satellite, dated(Some("max-age=60"), "0", None)),
            Some((60, 0))
        );
        assert_eq!(
            meta(
                Layer::Streets,
                dated(Some("no-cache"), HOUR_LATER, Some(DATE))
            ),
            Some((0, 0))
        );
        assert_eq!(
            meta(
                Layer::Streets,
                dated(Some("max-age=60, no-store"), HOUR_LATER, Some(DATE))
            ),
            None
        );
    }

    #[test]
    fn an_unreadable_expires_is_never_stored() {
        for bad in [
            "",
            "0",
            "-1",
            "Sunday, 06-Nov-94 09:49:37 GMT",
            "Sun Nov  6 09:49:37 1994",
            "Sun, 06 Nov 1994 09:49:37 UTC",
        ] {
            for layer in [Layer::Streets, Layer::Satellite] {
                assert_eq!(meta(layer, dated(None, bad, Some(DATE))), None, "{bad:?}");
                assert_eq!(
                    meta(layer, dated(Some("public"), bad, Some(DATE))),
                    None,
                    "{bad:?}"
                );
            }
        }
        // Un Date che non si legge, quando serve, è lo stesso.
        assert_eq!(
            meta(Layer::Streets, dated(None, HOUR_LATER, Some("ieri"))),
            None
        );
    }

    #[test]
    fn a_past_expires_is_never_stored() {
        assert_eq!(meta(Layer::Streets, dated(None, DATE, Some(DATE))), None);
        assert_eq!(
            meta(Layer::Streets, dated(None, DATE, Some(HOUR_LATER))),
            None
        );
        let late = cache_meta(
            Layer::Streets,
            &dated(None, HOUR_LATER, None),
            DATE_S + 3_600,
        );
        assert_eq!(late, None);
    }

    fn stored() -> CacheMeta {
        CacheMeta {
            stored_s: 1_000,
            fresh_s: 100,
            stale_if_error_s: 50,
            etag: Some("\"a\"".to_owned()),
        }
    }

    fn at(
        stored_s: u64,
        fresh_s: u64,
        stale_if_error_s: u64,
        etag: Option<&str>,
    ) -> Option<CacheMeta> {
        Some(CacheMeta {
            stored_s,
            fresh_s,
            stale_if_error_s,
            etag: etag.map(str::to_owned),
        })
    }

    #[test]
    fn days_since_epoch_has_no_hidden_preconditions() {
        assert_eq!(days_since_epoch(1970, 1, 1), Some(0));
        assert_eq!(days_since_epoch(2000, 3, 1), Some(11_017));
        assert_eq!(days_since_epoch(1969, 12, 31), None);
        assert_eq!(days_since_epoch(0, 1, 1), None);
        assert_eq!(days_since_epoch(2000, 13, 1), None);
        assert_eq!(days_since_epoch(2000, 0, 1), None);
        assert_eq!(days_since_epoch(2000, 1, 0), None);
        assert_eq!(days_since_epoch(u64::MAX, 12, 31), None);
    }

    #[test]
    fn the_date_ages_a_response_without_age() {
        let now = DATE_S + 3_000;
        let with = |cache_control, age, date| {
            let h = CacheHeaders {
                cache_control,
                age,
                date,
                ..CacheHeaders::default()
            };
            cache_meta(Layer::Streets, &h, now).map(|m| (m.fresh_s, m.stale_if_error_s))
        };
        // Partita dal server 3000 s fa e passata da una cache che non aggiunge Age.
        assert_eq!(with(Some("max-age=3600"), None, Some(DATE)), Some((600, 0)));
        assert_eq!(with(None, None, Some(DATE)), Some((601_800, 0)));
        let expires = cache_meta(Layer::Streets, &dated(None, HOUR_LATER, Some(DATE)), now);
        assert_eq!(expires.map(|m| m.fresh_s), Some(600));
        // Vince l'età maggiore.
        assert_eq!(
            with(Some("max-age=3600"), Some("100"), Some(DATE)),
            Some((600, 0))
        );
        assert_eq!(
            with(Some("max-age=3600"), Some("3100"), Some(DATE)),
            Some((500, 0))
        );
        // Un Date nel futuro conta 0.
        let future = CacheHeaders {
            cache_control: Some("max-age=3600"),
            date: Some(HOUR_LATER),
            ..CacheHeaders::default()
        };
        assert_eq!(
            cache_meta(Layer::Streets, &future, DATE_S).map(|m| m.fresh_s),
            Some(3_600)
        );
        // Un Date illeggibile non si ignora, nemmeno con max-age.
        assert_eq!(with(Some("max-age=3600"), None, Some("ieri")), None);
        assert_eq!(with(None, None, Some("ieri")), None);
        // Nel 304 senza intestazioni di cache l'età non accorcia né allunga: restano le fini.
        let kept = CacheMeta {
            stored_s: DATE_S,
            fresh_s: 100,
            stale_if_error_s: 50,
            etag: None,
        };
        let dated_304 = CacheHeaders {
            date: Some(DATE),
            ..CacheHeaders::default()
        };
        assert_eq!(
            kept.revalidated(Layer::Streets, &dated_304, DATE_S + 40),
            at(DATE_S + 40, 60, 50, None)
        );
    }

    const A: Option<&str> = Some("\"a\"");

    /// Un 304 con l'`ETag` della tessera salvata.
    fn h304<'h>(cache_control: Option<&'h str>, expires: Option<&'h str>) -> CacheHeaders<'h> {
        CacheHeaders {
            cache_control,
            expires,
            etag: Some("\"a\""),
            ..CacheHeaders::default()
        }
    }

    fn renew(m: &CacheMeta, h: &CacheHeaders, now_s: u64) -> Option<(u64, u64)> {
        m.revalidated(Layer::Streets, h, now_s)
            .map(|r| (r.fresh_s, r.stale_if_error_s))
    }

    #[test]
    fn a_304_without_headers_never_extends_the_lifetime() {
        for layer in [Layer::Streets, Layer::Satellite] {
            let none = h304(None, None);
            // Restano le fini di prima: 1100 per la freschezza, 1150 per l'errore.
            assert_eq!(
                stored().revalidated(layer, &none, 1_000),
                at(1_000, 100, 50, A)
            );
            assert_eq!(
                stored().revalidated(layer, &none, 1_040),
                at(1_040, 60, 50, A)
            );
            assert_eq!(
                stored().revalidated(layer, &none, 1_120),
                at(1_120, 0, 30, A)
            );
            // Oltre tutto: niente, e mai il ripiego dei 7 giorni.
            assert_eq!(
                stored().revalidated(layer, &none, 5_000),
                at(5_000, 0, 0, A)
            );
            let aged = CacheHeaders {
                age: Some("20"),
                ..h304(None, None)
            };
            assert_eq!(
                stored().revalidated(layer, &aged, 1_040),
                at(1_040, 60, 50, A)
            );
            // Una durata che veniva da Expires (assoluta) non riparte.
            let from_expires = cache_meta(layer, &dated(None, HOUR_LATER, Some(DATE)), DATE_S);
            assert_eq!(from_expires, at(DATE_S, 3_600, 0, None));
            let bare = CacheHeaders::default();
            let once = from_expires.and_then(|m| m.revalidated(layer, &bare, DATE_S + 3_600));
            assert_eq!(once, at(DATE_S + 3_600, 0, 0, None));
            let twice = once.and_then(|m| m.revalidated(layer, &bare, DATE_S + 7_200));
            assert_eq!(twice, at(DATE_S + 7_200, 0, 0, None));
        }
    }

    #[test]
    fn a_304_with_a_shorter_max_age_shortens() {
        let m = stored();
        assert_eq!(
            renew(&m, &h304(Some("max-age=10"), None), 1_040),
            Some((10, 0))
        );
        assert_eq!(
            renew(
                &m,
                &h304(Some("max-age=10, stale-if-error=20"), None),
                1_040
            ),
            Some((10, 20))
        );
        assert_eq!(
            renew(
                &m,
                &h304(Some("max-age=10, stale-if-error=100"), None),
                1_040
            ),
            Some((10, 100))
        );
        assert_eq!(
            renew(&m, &h304(Some("no-cache"), None), 1_040),
            Some((0, 0))
        );
        assert_eq!(renew(&m, &h304(Some("public"), None), 1_040), Some((0, 0)));
        // Un Expires più vicino accorcia.
        let long = CacheMeta {
            stored_s: DATE_S,
            fresh_s: 600,
            stale_if_error_s: 0,
            etag: A.map(str::to_owned),
        };
        let sooner = CacheHeaders {
            date: Some(DATE),
            ..h304(None, Some("Sun, 06 Nov 1994 08:50:37 GMT"))
        };
        assert_eq!(renew(&long, &sooner, DATE_S + 10), Some((50, 0)));
    }

    #[test]
    fn a_repeated_max_age_restarts_the_life() {
        // La tessera salvata (fine 1100, errore 1150) è scaduta da un pezzo.
        let m = stored();
        let max_age = h304(Some("max-age=600"), None);
        assert_eq!(
            m.revalidated(Layer::Streets, &max_age, 5_000),
            at(5_000, 600, 0, A)
        );
        let aged = CacheHeaders {
            age: Some("100"),
            ..h304(Some("max-age=600"), None)
        };
        assert_eq!(
            m.revalidated(Layer::Satellite, &aged, 5_000),
            at(5_000, 500, 0, A)
        );
        // L'età da Date vale come per un 200.
        let since = CacheMeta {
            stored_s: DATE_S,
            ..stored()
        };
        let dated_304 = CacheHeaders {
            date: Some(DATE),
            ..h304(Some("max-age=600"), None)
        };
        assert_eq!(renew(&since, &dated_304, DATE_S + 4_000), Some((0, 0)));
        assert_eq!(renew(&since, &dated_304, DATE_S + 100), Some((500, 0)));
        // La finestra d'errore solo dal suo stale-if-error.
        assert_eq!(
            renew(
                &m,
                &h304(Some("max-age=86400, stale-if-error=600"), None),
                5_000
            ),
            Some((86_400, 600))
        );
        // Niente più richiesta condizionale a ogni uso: la tessera torna fresca.
        let renewed = m.revalidated(Layer::Streets, &max_age, 5_000);
        assert_eq!(renewed.as_ref().map(|r| r.is_fresh(5_599)), Some(true));
        assert_eq!(renewed.map(|r| r.is_fresh(5_600)), Some(false));
    }

    #[test]
    fn max_age_does_not_restart_without_the_same_etag_or_with_no_store() {
        let other = CacheHeaders {
            etag: Some("\"b\""),
            ..h304(Some("max-age=600"), None)
        };
        assert_eq!(renew(&stored(), &other, 5_000), None);
        let no_etag = CacheHeaders {
            etag: None,
            ..h304(Some("max-age=600"), None)
        };
        assert_eq!(renew(&stored(), &no_etag, 5_000), None);
        assert_eq!(
            renew(&stored(), &h304(Some("max-age=600, no-store"), None), 5_000),
            None
        );
        // Con no-cache non riparte: fresca 0, cioè si rivalida a ogni uso.
        assert_eq!(
            renew(&stored(), &h304(Some("max-age=600, no-cache"), None), 1_040),
            Some((0, 0))
        );
        assert_eq!(
            renew(&stored(), &h304(Some("max-age=600, no-cache"), None), 5_000),
            Some((0, 0))
        );
    }

    #[test]
    fn a_later_expires_does_not_extend() {
        let max_age_600 = CacheMeta {
            stored_s: DATE_S,
            fresh_s: 600,
            stale_if_error_s: 0,
            etag: A.map(str::to_owned),
        };
        let a_day_later = "Mon, 07 Nov 1994 08:49:37 GMT";
        let with_date = CacheHeaders {
            date: Some(DATE),
            ..h304(None, Some(a_day_later))
        };
        assert_eq!(
            renew(&max_age_600, &with_date, DATE_S + 100),
            Some((500, 0))
        );
        assert_eq!(
            renew(&max_age_600, &h304(None, Some(a_day_later)), DATE_S + 100),
            Some((500, 0))
        );
    }

    #[test]
    fn the_error_window_is_never_extended_without_max_age() {
        let m = stored();
        assert_eq!(
            renew(&m, &h304(Some("stale-if-error=1000"), None), 1_040),
            Some((0, 110))
        );
        assert_eq!(
            renew(&m, &h304(Some("public, stale-if-error=1000"), None), 5_000),
            Some((0, 0))
        );
        assert_eq!(renew(&m, &h304(None, None), 1_120), Some((0, 30)));
    }

    #[test]
    fn a_304_with_no_store_deletes() {
        for layer in [Layer::Streets, Layer::Satellite] {
            assert_eq!(
                stored().revalidated(layer, &h304(Some("no-store"), None), 1_040),
                None
            );
            assert_eq!(
                stored().revalidated(layer, &h304(Some("max-age=x"), None), 1_040),
                None
            );
            let bad_age = CacheHeaders {
                age: Some("-1"),
                ..h304(None, None)
            };
            assert_eq!(stored().revalidated(layer, &bad_age, 1_040), None);
            let past = CacheHeaders {
                date: Some(DATE),
                ..h304(None, Some(DATE))
            };
            // m-12: un `Expires` già passato accorcia a 0 e tiene il file.
            assert_eq!(
                stored().revalidated(layer, &past, 1_040),
                at(1_040, 0, 0, A)
            );
        }
    }

    #[test]
    fn a_304_with_a_past_expires_keeps_the_tile_at_zero() {
        const DAY_BEFORE: &str = "Sat, 05 Nov 1994 08:49:37 GMT";
        for layer in [Layer::Streets, Layer::Satellite] {
            for expires in [DATE, DAY_BEFORE] {
                let with_date = CacheHeaders {
                    date: Some(DATE),
                    ..h304(None, Some(expires))
                };
                assert_eq!(
                    stored().revalidated(layer, &with_date, 1_040),
                    at(1_040, 0, 0, A)
                );
                let no_store = CacheHeaders {
                    date: Some(DATE),
                    ..h304(Some("no-store"), Some(expires))
                };
                assert_eq!(stored().revalidated(layer, &no_store, 1_040), None);
                // Senza `Date`: `Expires` non dopo `now_s`.
                let now_s = DATE_S + 5;
                let without_date = h304(None, Some(expires));
                assert_eq!(
                    stored().revalidated(layer, &without_date, now_s),
                    at(now_s, 0, 0, A)
                );
                let no_store = h304(Some("no-store"), Some(expires));
                assert_eq!(stored().revalidated(layer, &no_store, now_s), None);
            }
            // Un `Expires` o un `Date` che non si leggono, o un altro `ETag`,
            // cancellano ancora.
            let unreadable = h304(None, Some("0"));
            assert_eq!(stored().revalidated(layer, &unreadable, 1_040), None);
            let bad_date = CacheHeaders {
                date: Some("ieri"),
                ..h304(None, Some(DATE))
            };
            assert_eq!(stored().revalidated(layer, &bad_date, 1_040), None);
            let other_etag = CacheHeaders {
                date: Some(DATE),
                etag: Some("\"b\""),
                ..h304(None, Some(DATE))
            };
            assert_eq!(stored().revalidated(layer, &other_etag, 1_040), None);
            // Un 200 con un `Expires` passato resta fuori dal disco.
            let ok = CacheHeaders {
                date: Some(DATE),
                ..h304(None, Some(DATE))
            };
            assert_eq!(cache_meta(layer, &ok, 1_040), None);
        }
    }

    #[test]
    fn a_304_with_another_etag_deletes() {
        let with_etag = |e| CacheHeaders {
            etag: Some(e),
            ..CacheHeaders::default()
        };
        let weak = CacheMeta {
            etag: Some("W/\"a\"".to_owned()),
            ..stored()
        };
        let bare = CacheMeta {
            etag: None,
            ..stored()
        };
        assert_eq!(renew(&stored(), &with_etag("\"b\""), 1_040), None);
        let both = CacheHeaders {
            etag: Some("\"b\""),
            ..h304(Some("max-age=10"), None)
        };
        assert_eq!(renew(&stored(), &both, 1_040), None);
        // Forte contro debole: non è la stessa forma.
        assert_eq!(renew(&stored(), &with_etag("W/\"a\""), 1_040), None);
        assert_eq!(renew(&weak, &with_etag("\"a\""), 1_040), None);
        assert_eq!(
            weak.revalidated(Layer::Streets, &with_etag("W/\"a\""), 1_040),
            at(1_040, 60, 50, Some("W/\"a\""))
        );
        // Un ETag salvato e nessuno nel 304.
        assert_eq!(renew(&stored(), &CacheHeaders::default(), 1_040), None);
        // Salvata senza ETag: un 304 con un ETag non conferma niente; senza, va bene.
        assert_eq!(renew(&bare, &with_etag("\"a\""), 1_040), None);
        assert_eq!(
            renew(&bare, &CacheHeaders::default(), 1_040),
            Some((60, 50))
        );
    }

    #[test]
    fn a_304_with_a_malformed_etag_deletes() {
        for bad in ["a", "\"a", "w/\"a\"", "\"a b\"", ""] {
            let h = CacheHeaders {
                etag: Some(bad),
                ..CacheHeaders::default()
            };
            assert_eq!(renew(&stored(), &h, 1_040), None, "{bad:?}");
            // Anche se è identico a un ETag salvato già rotto.
            let broken = CacheMeta {
                etag: Some(bad.to_owned()),
                ..stored()
            };
            assert_eq!(renew(&broken, &h, 1_040), None, "{bad:?}");
        }
    }

    #[test]
    fn a_304_after_the_clock_went_back_deletes() {
        assert_eq!(renew(&stored(), &h304(None, None), 999), None);
        assert_eq!(renew(&stored(), &h304(Some("max-age=10"), None), 0), None);
        assert_eq!(renew(&stored(), &h304(None, None), 1_000), Some((100, 50)));
    }

    #[test]
    fn a_304_with_an_unreadable_date_or_expires_deletes() {
        let bad_date = CacheHeaders {
            date: Some("ieri"),
            ..h304(Some("max-age=10"), None)
        };
        assert_eq!(renew(&stored(), &bad_date, 1_040), None);
        let bad_date_alone = CacheHeaders {
            date: Some("ieri"),
            ..h304(None, None)
        };
        assert_eq!(renew(&stored(), &bad_date_alone, 1_040), None);
        assert_eq!(
            renew(&stored(), &h304(Some("max-age=10"), Some("0")), 1_040),
            None
        );
        assert_eq!(renew(&stored(), &h304(None, Some("0")), 1_040), None);
    }

    // ---- risposte ----

    #[test]
    fn statuses() {
        use Layer::{Satellite, Streets};
        assert_eq!(outcome_of_status(Streets, 200, true), Outcome::Ok);
        assert_eq!(outcome_of_status(Satellite, 200, true), Outcome::Ok);
        assert_eq!(
            outcome_of_status(Satellite, 200, false),
            Outcome::Rejected(200)
        );
        assert_eq!(outcome_of_status(Streets, 200, false), Outcome::Invalid);
        for layer in [Streets, Satellite] {
            assert_eq!(outcome_of_status(layer, 304, false), Outcome::NotModified);
            assert_eq!(outcome_of_status(layer, 404, false), Outcome::Missing);
            for s in [401, 403, 498, 499] {
                assert_eq!(outcome_of_status(layer, s, false), Outcome::Rejected(s));
            }
            for s in [429, 500, 502, 503, 504, 599] {
                assert_eq!(outcome_of_status(layer, s, false), Outcome::Busy(s));
            }
            for s in [0, 100, 201, 204, 206, 301, 302, 400, 410, 418, 600, 999] {
                assert_eq!(outcome_of_status(layer, s, true), Outcome::Busy(s));
            }
        }
    }

    // ---- coda ----

    /// Fa partire tutto quello che parte fino a `until`, un passo ogni 125 ms,
    /// chiudendo subito ogni richiesta con `Ok`.
    fn drain(s: &mut Scheduler, from: Instant, until: Duration) -> Vec<TileId> {
        drain_pairs(s, from, until)
            .into_iter()
            .map(|(_, t)| t)
            .collect()
    }

    /// Come [`drain`], con il livello di ogni partenza.
    fn drain_pairs(s: &mut Scheduler, from: Instant, until: Duration) -> Vec<(Layer, TileId)> {
        let mut started = Vec::new();
        let mut at = Duration::ZERO;
        while at <= until {
            if let Some((layer, t)) = s.next(from + at) {
                started.push((layer, t));
                s.done(layer, t, Outcome::Ok, from + at);
            }
            at += MIN_START_GAP;
        }
        started
    }

    #[test]
    fn only_visible_tiles_are_wanted() {
        let t0 = Instant::now();
        let mut s = Scheduler::new();
        s.want(Layer::Streets, &row(30, 1_000), &nothing);
        let a = s.next(t0).unwrap();
        let b = s.next(t0 + MIN_START_GAP).unwrap();
        assert_eq!(
            (a.1, b.1),
            (tile(17, 1_000, 46_923), tile(17, 1_001, 46_923))
        );
        let nine = row(9, 5_000);
        let have = |t: TileId| t.x == 5_001 || t.x == 5_004;
        s.want(Layer::Streets, &nine, &have);
        s.done(a.0, a.1, Outcome::Ok, t0 + ms(300));
        s.done(b.0, b.1, Outcome::Ok, t0 + ms(300));
        let started = drain(&mut s, t0 + ms(300), secs(10));
        let expected: Vec<TileId> = nine.iter().copied().filter(|t| !have(*t)).collect();
        assert_eq!(started, expected);
    }

    #[test]
    fn a_tile_in_flight_is_not_queued_twice() {
        let t0 = Instant::now();
        let mut s = Scheduler::new();
        let tiles = row(3, 0);
        s.want(Layer::Streets, &tiles, &nothing);
        let (layer, first) = s.next(t0).unwrap();
        s.want(Layer::Streets, &tiles, &nothing);
        s.done(layer, first, Outcome::Ok, t0 + ms(10));
        assert_eq!(
            drain(&mut s, t0 + MIN_START_GAP, secs(5)),
            tiles[1..].to_vec()
        );
    }

    #[test]
    fn tiles_outside_the_zoom_range_or_the_world_are_never_asked() {
        let t0 = Instant::now();
        let mut s = Scheduler::new();
        let odd = [
            tile(2, 0, 0),
            tile(20, 0, 0),
            tile(3, 8, 0),
            tile(3, 0, 8),
            tile(3, 7, 7),
        ];
        s.want(Layer::Streets, &odd, &nothing);
        assert_eq!(drain(&mut s, t0, secs(5)), vec![tile(3, 7, 7)]);
    }

    #[test]
    fn a_new_want_drops_the_other_layer() {
        let t0 = Instant::now();
        let mut s = Scheduler::new();
        s.want(Layer::Streets, &row(5, 0), &nothing);
        s.want(Layer::Satellite, &row(2, 100), &nothing);
        let mut layers = Vec::new();
        let mut at = t0;
        while let Some((layer, t)) = s.next(at) {
            layers.push(layer);
            s.done(layer, t, Outcome::Ok, at);
            at += MIN_START_GAP;
        }
        assert_eq!(layers, vec![Layer::Satellite, Layer::Satellite]);
    }

    #[test]
    fn two_in_flight_and_a_gap_between_starts() {
        let t0 = Instant::now();
        let mut s = Scheduler::new();
        s.want(Layer::Streets, &row(5, 0), &nothing);
        let first = s.next(t0).unwrap();
        assert_eq!(s.next(t0), None);
        assert_eq!(s.next(t0 + ms(124)), None);
        let second = s.next(t0 + ms(125)).unwrap();
        assert_eq!(s.next(t0 + ms(250)), None);
        assert_eq!(s.next(t0 + secs(60)), None);
        s.done(first.0, first.1, Outcome::Ok, t0 + ms(300));
        assert_eq!(
            s.next(t0 + ms(300)).map(|(_, t)| t),
            Some(tile(17, 2, 46_923))
        );
        assert_eq!(s.next(t0 + ms(500)), None);
        s.done(second.0, second.1, Outcome::Ok, t0 + ms(500));
        assert_eq!(
            s.next(t0 + ms(500)).map(|(_, t)| t),
            Some(tile(17, 3, 46_923))
        );
        // Un istante che torna indietro non apre il varco.
        s.done(
            Layer::Streets,
            tile(17, 2, 46_923),
            Outcome::Ok,
            t0 + ms(500),
        );
        assert_eq!(s.next(t0 + ms(400)), None);
    }

    #[test]
    fn backoff_doubles_to_five_minutes() {
        let t0 = Instant::now();
        let mut s = Scheduler::new();
        let one = tile(17, 7, 7);
        s.want(Layer::Streets, &[one], &nothing);
        let mut now = t0;
        for wait in [30, 60, 120, 240, 300, 300] {
            assert_eq!(s.next(now), Some((Layer::Streets, one)), "dopo {wait} s");
            s.done(Layer::Streets, one, Outcome::Busy(503), now);
            assert_eq!(
                s.state(Layer::Streets, now),
                HostState::Paused {
                    status: 503,
                    until: now + secs(wait)
                }
            );
            assert_eq!(s.next(now + secs(wait) - ms(1)), None, "{wait} s");
            now += secs(wait);
        }
        assert_eq!(s.next(now), Some((Layer::Streets, one)));
        s.done(Layer::Streets, one, Outcome::Ok, now);
        assert_eq!(s.state(Layer::Streets, now), HostState::Ok);
    }

    #[test]
    fn a_failed_tile_waits_while_the_others_go_on() {
        let t0 = Instant::now();
        let mut s = Scheduler::new();
        let tiles = row(3, 0);
        s.want(Layer::Streets, &tiles, &nothing);
        let (layer, first) = s.next(t0).unwrap();
        s.done(layer, first, Outcome::Network, t0 + ms(10));
        assert_eq!(s.state(Layer::Streets, t0 + ms(10)), HostState::Ok);
        assert_eq!(
            drain(&mut s, t0 + MIN_START_GAP, secs(29)),
            tiles[1..].to_vec()
        );
        assert_eq!(drain(&mut s, t0 + ms(10) + secs(30), secs(1)), vec![first]);
    }

    #[test]
    fn three_network_failures_put_the_host_offline_for_thirty_seconds() {
        let t0 = Instant::now();
        let mut s = Scheduler::new();
        s.want(Layer::Streets, &row(6, 0), &nothing);
        let a = s.next(t0).unwrap();
        let b = s.next(t0 + ms(125)).unwrap();
        s.done(a.0, a.1, Outcome::Network, t0 + ms(200));
        s.done(b.0, b.1, Outcome::Network, t0 + ms(200));
        assert_eq!(s.state(Layer::Streets, t0 + ms(200)), HostState::Ok);
        let c = s.next(t0 + ms(250)).unwrap();
        let off = t0 + ms(300);
        s.done(c.0, c.1, Outcome::Network, off);
        assert_eq!(s.state(Layer::Streets, off), HostState::Offline);
        assert_eq!(s.next(off + secs(30) - ms(1)), None);
        assert_eq!(s.state(Layer::Satellite, off), HostState::Ok);
        // Dopo 30 s una sola tessera di prova.
        let probe = s.next(off + secs(30)).unwrap();
        assert_eq!(s.next(off + secs(31)), None);
        assert_eq!(s.state(Layer::Streets, off + secs(31)), HostState::Offline);
        // La prova fallisce: altri 30 s.
        let again = off + secs(32);
        s.done(probe.0, probe.1, Outcome::Network, again);
        assert_eq!(s.next(again + secs(30) - ms(1)), None);
        let probe = s.next(again + secs(30)).unwrap();
        // La prova riesce: il servizio torna in linea e la coda riparte.
        let back = again + secs(31);
        s.done(probe.0, probe.1, Outcome::Ok, back);
        assert_eq!(s.state(Layer::Streets, back), HostState::Ok);
        assert!(s.next(back).is_some());
        assert!(s.next(back + MIN_START_GAP).is_some());
    }

    #[test]
    fn any_answer_from_the_host_ends_offline() {
        let t0 = Instant::now();
        let mut s = Scheduler::new();
        s.want(Layer::Streets, &row(4, 0), &nothing);
        let mut now = t0;
        for _ in 0..3 {
            let (layer, t) = s.next(now).unwrap();
            s.done(layer, t, Outcome::Network, now);
            now += MIN_START_GAP;
        }
        assert_eq!(s.state(Layer::Streets, now), HostState::Offline);
        let probe = s.next(now + secs(30)).unwrap();
        s.done(probe.0, probe.1, Outcome::Missing, now + secs(30));
        assert_eq!(s.state(Layer::Streets, now + secs(30)), HostState::Ok);
    }

    #[test]
    fn too_many_requests_pause_five_minutes() {
        let t0 = Instant::now();
        let mut s = Scheduler::new();
        s.want(Layer::Streets, &row(3, 0), &nothing);
        let (layer, t) = s.next(t0).unwrap();
        s.done(layer, t, Outcome::Busy(429), t0 + secs(1));
        let until = t0 + secs(301);
        assert_eq!(
            s.state(Layer::Streets, t0 + secs(1)),
            HostState::Paused { status: 429, until }
        );
        assert_eq!(s.next(until - ms(1)), None);
        assert_eq!(s.state(Layer::Streets, until), HostState::Ok);
        assert!(s.next(until).is_some());
    }

    #[test]
    fn a_short_pause_never_cuts_a_longer_one() {
        let t0 = Instant::now();
        let mut s = Scheduler::new();
        s.want(Layer::Streets, &row(3, 0), &nothing);
        let a = s.next(t0).unwrap();
        let b = s.next(t0 + MIN_START_GAP).unwrap();
        s.done(a.0, a.1, Outcome::Busy(429), t0 + secs(1));
        s.done(b.0, b.1, Outcome::Busy(503), t0 + secs(2));
        assert_eq!(
            s.state(Layer::Streets, t0 + secs(2)),
            HostState::Paused {
                status: 429,
                until: t0 + secs(301)
            }
        );
    }

    #[test]
    fn an_osm_refusal_pauses_ten_minutes() {
        let t0 = Instant::now();
        let mut s = Scheduler::new();
        s.want(Layer::Streets, &row(3, 0), &nothing);
        let (layer, t) = s.next(t0).unwrap();
        s.done(layer, t, Outcome::Rejected(403), t0);
        let until = t0 + secs(600);
        assert_eq!(
            s.state(Layer::Streets, t0),
            HostState::Paused { status: 403, until }
        );
        assert_eq!(s.next(until - ms(1)), None);
        assert_eq!(s.next(until).map(|(_, t)| t), Some(tile(17, 0, 46_923)));
    }

    /// Mette Satellite non in linea con tre richieste senza risposta; restituisce
    /// l'istante dell'ultima, da cui parte l'attesa di 30 s.
    fn esri_offline(s: &mut Scheduler, t0: Instant) -> Instant {
        s.want(Layer::Satellite, &row(6, 0), &nothing);
        let mut now = t0;
        for _ in 0..2 {
            let (layer, t) = s.next(now).unwrap();
            s.done(layer, t, Outcome::Network, now);
            now += MIN_START_GAP;
        }
        let (layer, t) = s.next(now).unwrap();
        s.done(layer, t, Outcome::Network, now);
        assert_eq!(s.state(Layer::Satellite, now), HostState::Offline);
        now
    }

    #[test]
    fn a_probe_asks_an_offline_host_once_after_its_wait() {
        let t0 = Instant::now();
        let mut s = Scheduler::new();
        let off = esri_offline(&mut s, t0);
        // La mappa ora mostra Strade, senza tessere da chiedere; Esri si prova con
        // una tessera della vista.
        s.want(Layer::Streets, &[], &nothing);
        let probe = tile(10, 5, 5);
        s.want_probe(Some((Layer::Satellite, probe)));
        assert_eq!(s.next(off + secs(30) - ms(1)), None);
        assert_eq!(s.next(off + secs(30)), Some((Layer::Satellite, probe)));
        // Una sola prova alla volta.
        assert_eq!(s.next(off + secs(31)), None);
        // Una risposta qualsiasi riporta il servizio in linea e chiude la prova.
        s.done(Layer::Satellite, probe, Outcome::Ok, off + secs(32));
        assert_eq!(s.state(Layer::Satellite, off + secs(32)), HostState::Ok);
        assert_eq!(s.next(off + secs(33)), None);
        assert_eq!(s.next(off + secs(400)), None);
    }

    #[test]
    fn a_probe_without_an_answer_waits_and_tries_again() {
        let t0 = Instant::now();
        let mut s = Scheduler::new();
        let off = esri_offline(&mut s, t0);
        s.want(Layer::Streets, &[], &nothing);
        let probe = tile(10, 5, 5);
        s.want_probe(Some((Layer::Satellite, probe)));
        assert_eq!(s.next(off + secs(30)), Some((Layer::Satellite, probe)));
        let failed = off + secs(32);
        s.done(Layer::Satellite, probe, Outcome::Network, failed);
        assert_eq!(s.state(Layer::Satellite, failed), HostState::Offline);
        assert_eq!(s.next(failed + secs(29)), None);
        assert_eq!(s.next(failed + secs(30)), Some((Layer::Satellite, probe)));
    }

    #[test]
    fn a_probe_never_asks_a_rejected_key_and_never_follows_the_view() {
        let t0 = Instant::now();
        let mut s = Scheduler::new();
        s.want(Layer::Satellite, &row(3, 0), &nothing);
        let (layer, t) = s.next(t0).unwrap();
        s.done(layer, t, Outcome::Rejected(498), t0);
        s.want(Layer::Streets, &[], &nothing);
        s.want_probe(Some((Layer::Satellite, tile(10, 5, 5))));
        assert_eq!(s.next(t0 + secs(86_400)), None);
        // Una prova per il livello che la vista chiede già non è una prova.
        let mut s = Scheduler::new();
        s.want(Layer::Streets, &[], &nothing);
        s.want_probe(Some((Layer::Streets, tile(10, 5, 5))));
        assert_eq!(s.next(t0), None);
    }

    /// Chi chiede la prova a ogni quadro non fa partire una prova a ogni quadro: dopo
    /// la risposta la stessa tessera non si richiede finché la prova non si toglie.
    #[test]
    fn an_answered_probe_is_not_asked_again_until_it_is_taken_back() {
        let t0 = Instant::now();
        let mut s = Scheduler::new();
        let off = esri_offline(&mut s, t0);
        s.want(Layer::Streets, &[], &nothing);
        let probe = tile(10, 5, 5);
        s.want_probe(Some((Layer::Satellite, probe)));
        assert_eq!(s.next(off + secs(30)), Some((Layer::Satellite, probe)));
        s.done(Layer::Satellite, probe, Outcome::Ok, off + secs(31));
        for later in [32, 100, 1000] {
            s.want_probe(Some((Layer::Satellite, probe)));
            assert_eq!(s.next(off + secs(later)), None, "{later}");
        }
        // Tolta e data di nuovo (Esri è tornato a non rispondere): si chiede ancora.
        s.want_probe(None);
        s.want_probe(Some((Layer::Satellite, probe)));
        assert_eq!(s.next(off + secs(1001)), Some((Layer::Satellite, probe)));
    }

    /// La prova non toglie posto alla vista: con `MAX_IN_FLIGHT` richieste in volo non
    /// parte, e quando un posto si libera prima viene la tessera della vista.
    #[test]
    fn a_probe_waits_for_a_free_place_and_comes_after_the_view() {
        let t0 = Instant::now();
        let mut s = Scheduler::new();
        let off = esri_offline(&mut s, t0);
        let late = off + secs(30);
        s.want(Layer::Streets, &row(3, 0), &nothing);
        let first = s.next(late).unwrap();
        let second = s.next(late + MIN_START_GAP).unwrap();
        assert_eq!((first.0, second.0), (Layer::Streets, Layer::Streets));
        let probe = tile(10, 5, 5);
        s.want_probe(Some((Layer::Satellite, probe)));
        let step = late + MIN_START_GAP * 2;
        assert_eq!(s.next(step), None, "due richieste in volo: nessuna prova");
        s.done(first.0, first.1, Outcome::Ok, step);
        let third = s.next(step + MIN_START_GAP).unwrap();
        assert_eq!(third.0, Layer::Streets, "prima la vista, poi la prova");
        s.done(second.0, second.1, Outcome::Ok, step + MIN_START_GAP * 2);
        s.done(third.0, third.1, Outcome::Ok, step + MIN_START_GAP * 2);
        assert_eq!(
            s.next(step + MIN_START_GAP * 3),
            Some((Layer::Satellite, probe))
        );
    }

    /// Una prova in volo basta: un'altra tessera di prova non parte finché la prima non
    /// ha la sua risposta.
    #[test]
    fn a_probe_in_flight_is_the_only_one() {
        let t0 = Instant::now();
        let mut s = Scheduler::new();
        let off = esri_offline(&mut s, t0);
        s.want(Layer::Streets, &[], &nothing);
        let (a, b) = (tile(10, 5, 5), tile(10, 6, 5));
        s.want_probe(Some((Layer::Satellite, a)));
        assert_eq!(s.next(off + secs(30)), Some((Layer::Satellite, a)));
        s.want_probe(Some((Layer::Satellite, b)));
        assert_eq!(s.next(off + secs(60)), None, "la prova di prima è in volo");
    }

    /// Una prova a cui Esri risponde «troppe richieste» mette Esri in pausa e chiude la
    /// prova: nessun'altra richiesta per tutta la pausa.
    #[test]
    fn a_probe_answered_with_a_pause_closes_and_pauses() {
        let t0 = Instant::now();
        let mut s = Scheduler::new();
        let off = esri_offline(&mut s, t0);
        s.want(Layer::Streets, &[], &nothing);
        let probe = tile(10, 5, 5);
        s.want_probe(Some((Layer::Satellite, probe)));
        let asked = off + secs(30);
        assert_eq!(s.next(asked), Some((Layer::Satellite, probe)));
        s.done(Layer::Satellite, probe, Outcome::Busy(429), asked);
        let until = asked + secs(300);
        assert_eq!(
            s.state(Layer::Satellite, asked),
            HostState::Paused { status: 429, until }
        );
        s.want_probe(Some((Layer::Satellite, probe)));
        assert_eq!(s.next(until + secs(1)), None, "la prova ha avuto risposta");
    }

    /// La prova vale anche per Strade, quando la vista è di Satellite e Strade non
    /// risponde: stessa regola, una tessera dopo l'attesa.
    #[test]
    fn a_probe_can_ask_streets_while_the_view_is_satellite() {
        let t0 = Instant::now();
        let mut s = Scheduler::new();
        s.want(Layer::Streets, &row(6, 0), &nothing);
        let mut now = t0;
        for _ in 0..3 {
            let (layer, t) = s.next(now).unwrap();
            s.done(layer, t, Outcome::Network, now);
            now += MIN_START_GAP;
        }
        let off = now - MIN_START_GAP;
        assert_eq!(s.state(Layer::Streets, off), HostState::Offline);
        s.want(Layer::Satellite, &[], &nothing);
        let probe = tile(10, 5, 5);
        s.want_probe(Some((Layer::Streets, probe)));
        assert_eq!(s.next(off + secs(29)), None);
        assert_eq!(s.next(off + secs(30)), Some((Layer::Streets, probe)));
        s.done(Layer::Streets, probe, Outcome::Ok, off + secs(31));
        assert_eq!(s.state(Layer::Streets, off + secs(31)), HostState::Ok);
    }

    #[test]
    fn no_probe_means_no_request() {
        let t0 = Instant::now();
        let mut s = Scheduler::new();
        let off = esri_offline(&mut s, t0);
        s.want(Layer::Streets, &[], &nothing);
        s.want_probe(Some((Layer::Satellite, tile(10, 5, 5))));
        s.want_probe(None);
        assert_eq!(s.next(off + secs(60)), None);
    }

    #[test]
    fn a_rejected_key_stops_esri_until_the_key_changes() {
        let t0 = Instant::now();
        let mut s = Scheduler::new();
        s.want(Layer::Satellite, &row(3, 0), &nothing);
        let (layer, t) = s.next(t0).unwrap();
        assert_eq!(layer, Layer::Satellite);
        s.done(layer, t, Outcome::Rejected(498), t0);
        assert_eq!(
            s.state(Layer::Satellite, t0),
            HostState::KeyRejected { status: 498 }
        );
        assert_eq!(s.next(t0 + secs(86_400)), None);
        assert_eq!(
            s.state(Layer::Satellite, t0 + secs(86_400)),
            HostState::KeyRejected { status: 498 }
        );
        // Strade continua.
        assert_eq!(s.state(Layer::Streets, t0), HostState::Ok);
        s.want(Layer::Streets, &row(2, 50), &nothing);
        assert_eq!(drain(&mut s, t0 + secs(1), secs(1)), row(2, 50));
        // Con una chiave nuova Satellite riparte.
        s.want(Layer::Satellite, &row(3, 0), &nothing);
        assert_eq!(s.next(t0 + secs(3)), None);
        s.key_changed();
        assert_eq!(s.state(Layer::Satellite, t0 + secs(3)), HostState::Ok);
        assert_eq!(
            s.next(t0 + secs(3)),
            Some((Layer::Satellite, tile(17, 0, 46_923)))
        );
    }

    #[test]
    fn invalid_tiles_stop_the_host_five_minutes() {
        let t0 = Instant::now();
        let mut s = Scheduler::new();
        s.want(Layer::Streets, &row(3, 0), &nothing);
        let (layer, t) = s.next(t0).unwrap();
        s.done(layer, t, Outcome::Invalid, t0);
        assert_eq!(s.state(Layer::Streets, t0 + secs(299)), HostState::Invalid);
        assert_eq!(s.next(t0 + secs(300) - ms(1)), None);
        assert_eq!(s.state(Layer::Streets, t0 + secs(300)), HostState::Ok);
        assert!(s.next(t0 + secs(300)).is_some());
    }

    #[test]
    fn a_missing_tile_is_never_asked_again() {
        let t0 = Instant::now();
        let mut s = Scheduler::new();
        let tiles = row(2, 0);
        s.want(Layer::Streets, &tiles, &nothing);
        let (layer, t) = s.next(t0).unwrap();
        s.done(layer, t, Outcome::Missing, t0);
        s.want(Layer::Streets, &tiles, &nothing);
        assert_eq!(drain(&mut s, t0 + secs(1), secs(3_600)), vec![tiles[1]]);
        // Per l'altro livello la stessa tessera non è mancante.
        s.want(Layer::Satellite, &tiles, &nothing);
        assert_eq!(drain(&mut s, t0 + secs(4_000), secs(1)), tiles);
    }

    #[test]
    fn done_for_a_tile_not_in_flight_changes_nothing() {
        let t0 = Instant::now();
        let mut s = Scheduler::new();
        s.want(Layer::Streets, &row(2, 0), &nothing);
        s.done(
            Layer::Streets,
            tile(17, 0, 46_923),
            Outcome::Rejected(403),
            t0,
        );
        assert_eq!(s.state(Layer::Streets, t0), HostState::Ok);
        assert!(s.next(t0).is_some());
    }

    #[test]
    fn a_tile_failing_alone_doubles_its_own_delay() {
        let t0 = Instant::now();
        let mut s = Scheduler::new();
        let bad = tile(17, 0, 46_923);
        let good = tile(17, 1, 46_923);
        let mut starts = Vec::new();
        let mut at = Duration::ZERO;
        while at <= secs(211) {
            // Le risposte buone in mezzo tengono il servizio in linea.
            s.want(Layer::Streets, &[bad, good], &nothing);
            if let Some((layer, t)) = s.next(t0 + at) {
                let outcome = if t == bad {
                    starts.push(at);
                    Outcome::Network
                } else {
                    Outcome::Ok
                };
                s.done(layer, t, outcome, t0 + at);
            }
            assert_eq!(s.state(Layer::Streets, t0 + at), HostState::Ok);
            at += MIN_START_GAP;
        }
        assert_eq!(starts, vec![secs(0), secs(30), secs(90), secs(210)]);
    }

    #[test]
    fn a_delay_is_forgotten_five_minutes_after_it_ends() {
        let one = tile(17, 0, 46_923);
        for (again, wait) in [(329, 60), (330, 30)] {
            let t0 = Instant::now();
            let mut s = Scheduler::new();
            s.want(Layer::Streets, &[one], &nothing);
            assert!(s.next(t0).is_some());
            s.done(Layer::Streets, one, Outcome::Network, t0);
            let t1 = t0 + secs(again);
            assert_eq!(s.next(t1), Some((Layer::Streets, one)));
            s.done(Layer::Streets, one, Outcome::Network, t1);
            assert_eq!(s.next(t1 + secs(wait) - ms(1)), None, "{again}");
            assert_eq!(
                s.next(t1 + secs(wait)),
                Some((Layer::Streets, one)),
                "{again}"
            );
        }
    }

    #[test]
    fn a_failed_tile_out_of_view_or_of_the_other_layer_is_not_requeued() {
        let t0 = Instant::now();
        let mut s = Scheduler::new();
        let (a, b, c) = (
            tile(17, 0, 46_923),
            tile(17, 1, 46_923),
            tile(17, 2, 46_923),
        );
        s.want(Layer::Streets, &[a, b], &nothing);
        let first = s.next(t0).unwrap();
        assert_eq!(first, (Layer::Streets, a));
        s.want(Layer::Streets, &[c], &nothing);
        s.done(first.0, first.1, Outcome::Network, t0 + ms(10));
        assert_eq!(drain(&mut s, t0 + MIN_START_GAP, secs(600)), vec![c]);
        // Fallita mentre la vista è passata a Satellite: non torna fra le Strade.
        s.want(Layer::Streets, &[a], &nothing);
        let second = s.next(t0 + secs(700)).unwrap();
        assert_eq!(second, (Layer::Streets, a));
        s.want(Layer::Satellite, &[a], &nothing);
        s.done(second.0, second.1, Outcome::Network, t0 + secs(700));
        assert_eq!(
            drain_pairs(&mut s, t0 + secs(701), secs(600)),
            vec![(Layer::Satellite, a)]
        );
    }

    #[test]
    fn an_empty_want_stops_everything() {
        let t0 = Instant::now();
        let mut s = Scheduler::new();
        s.want(Layer::Streets, &row(5, 0), &nothing);
        let (layer, t) = s.next(t0).unwrap();
        s.want(Layer::Streets, &[], &nothing);
        s.done(layer, t, Outcome::Network, t0);
        assert!(drain(&mut s, t0 + MIN_START_GAP, secs(600)).is_empty());
    }

    #[test]
    fn the_in_flight_limit_is_shared_by_the_two_layers() {
        let t0 = Instant::now();
        let mut s = Scheduler::new();
        s.want(Layer::Streets, &row(2, 0), &nothing);
        let a = s.next(t0).unwrap();
        assert!(s.next(t0 + MIN_START_GAP).is_some());
        s.want(Layer::Satellite, &row(2, 0), &nothing);
        assert_eq!(s.next(t0 + secs(1)), None);
        s.done(a.0, a.1, Outcome::Ok, t0 + secs(1));
        assert_eq!(
            s.next(t0 + secs(1)),
            Some((Layer::Satellite, tile(17, 0, 46_923)))
        );
    }

    #[test]
    fn missing_tiles_are_bounded() {
        let t0 = Instant::now();
        let mut s = Scheduler::new();
        let mut now = t0;
        for x in 0..=MISSING_MAX as u32 {
            s.want(Layer::Streets, &[tile(17, x, 0)], &nothing);
            let (layer, t) = s.next(now).unwrap();
            s.done(layer, t, Outcome::Missing, now);
            now += MIN_START_GAP;
        }
        assert_eq!(s.missing.len(), MISSING_MAX);
        assert_eq!(s.missing_order.len(), MISSING_MAX);
        // La più vecchia è uscita e si può chiedere di nuovo; la seconda no.
        s.want(Layer::Streets, &[tile(17, 1, 0), tile(17, 0, 0)], &nothing);
        assert_eq!(drain(&mut s, now, secs(10)), vec![tile(17, 0, 0)]);
    }

    // ---- disco ----

    #[test]
    fn evictions_remove_the_oldest_down_to_160_mb() {
        let files = vec![
            ("a".to_owned(), 50 * MB, 5),
            ("b".to_owned(), 50 * MB, 1),
            ("c".to_owned(), 50 * MB, 4),
            ("d".to_owned(), 50 * MB, 2),
            ("e".to_owned(), 50 * MB, 3),
        ];
        assert_eq!(evictions(&files), vec!["b".to_owned(), "d".to_owned()]);
    }

    #[test]
    fn nothing_is_evicted_up_to_200_mb() {
        let files = vec![("a".to_owned(), 150 * MB, 1), ("b".to_owned(), 50 * MB, 2)];
        assert!(evictions(&files).is_empty());
        assert!(evictions(&[]).is_empty());
    }

    #[test]
    fn evictions_break_ties_by_name_and_never_overflow() {
        let files = vec![
            ("z".to_owned(), u64::MAX, 7),
            ("m".to_owned(), 10, 7),
            ("a".to_owned(), 10, 9),
        ];
        assert_eq!(evictions(&files), vec!["m".to_owned(), "z".to_owned()]);
    }
}
