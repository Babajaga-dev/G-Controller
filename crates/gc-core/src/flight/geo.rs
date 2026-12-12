//! Web Mercator, tessere visibili, distanze e barra di scala (task 2 del piano).
//!
//! Le formule sono quelle pubbliche, scritte dalla matematica e non copiate
//! da altri programmi:
//! - proiezione Web Mercator con tessere da 256 px (spec §9.1): x da λ, y da
//!   ln(tan φ + 1/cos φ), che è asinh(tan φ); φ limitata a ±`MAX_LAT`;
//! - metri per pixel: 156 543,03392 m = 2π × 6 378 137 m (semiasse maggiore
//!   WGS-84) / 256, per cos φ / 2^z;
//! - distanza: formula del semisenoverso sulla sfera di raggio medio IUGG
//!   6 371 008,8 m; rotta: rotta iniziale del cerchio massimo,
//!   atan2(sin Δλ cos φ₂, cos φ₁ sin φ₂ − sin φ₁ cos φ₂ cos Δλ).
//!
//! Un punto `LatLon` esiste solo sulla Terra (latitudine entro ±90°,
//! longitudine entro ±180°, numeri finiti): lo garantiscono i suoi
//! costruttori, quindi le funzioni che lo ricevono non hanno casi d'errore.
//! Dove il risultato non esiste (pixel che non sono numeri, rotta fra due
//! punti coincidenti, barra di scala senza scala) la risposta è `None`.
//!
//! Il mondo gira in x: una vista che scavalca l'antimeridiano, o più larga
//! del mondo, vede più copie. `placed_tiles` dà il posto di ogni tessera in
//! ogni copia, `world_shifts` gli spostamenti per drone, casa e traccia,
//! `unwrap_path` la traccia senza salti di giro; `visible_tiles` è solo la
//! lista da chiedere ai servizi.

use std::collections::HashSet;
use std::f64::consts::PI;

/// Un punto sulla Terra, in gradi. Si costruisce solo con `new` o `from_e7`,
/// che rifiutano i punti che non esistono.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LatLon {
    lat: f64,
    lon: f64,
}

impl LatLon {
    /// Il punto, se esiste: latitudine entro ±90°, longitudine entro ±180°,
    /// tutte e due finite. Consumatori: le prove dei task 5, 6 e 15, e
    /// `lat_lon` qui.
    pub fn new(lat: f64, lon: f64) -> Option<LatLon> {
        let on_earth = (-90.0..=90.0).contains(&lat) && (-180.0..=180.0).contains(&lon);
        on_earth.then_some(LatLon { lat, lon })
    }

    /// Dai gradi × 10⁷ di GLOBAL_POSITION_INT e HOME_POSITION; `None` fuori
    /// da ±90° / ±180° (un i32 arriva a ±214°). Consumatori: task 5 e 6.
    pub fn from_e7(lat_e7: i32, lon_e7: i32) -> Option<LatLon> {
        LatLon::new(f64::from(lat_e7) / 1e7, f64::from(lon_e7) / 1e7)
    }
}

/// Una tessera del livello `z`: colonna `x` e riga `y`, da 0 a 2^z − 1.
/// Consumatori: task 8 (coda delle richieste) e 14 (motore delle tessere).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct TileId {
    pub z: u8,
    pub x: u32,
    pub y: u32,
}

/// Il lato di una tessera, in pixel del mondo.
pub const TILE_PX: f64 = 256.0;
/// La latitudine del bordo della mappa: il mondo di Web Mercator è un
/// quadrato, e ±85,05112878° è dove y arriva a 0 e a 256 × 2^z.
pub const MAX_LAT: f64 = 85.051_128_78;
/// Lo zoom più largo della mappa (spec §9.1). Consumatore: task 15.
pub const MIN_ZOOM: u8 = 3;
/// L'ultimo livello di tessere chiesto alla rete: oltre non è garantito che il
/// fornitore ne abbia, e `placed_tiles` non ne dà.
pub const MAX_TILE_ZOOM: u8 = 19;
/// Lo zoom più stretto della vista: due livelli oltre l'ultimo di tessere, che a 20 e
/// 21 si ingrandiscono (×2 e ×4) senza chiedere altro alla rete.
pub const MAX_ZOOM: u8 = MAX_TILE_ZOOM + 2;
/// Lo zoom all'apertura della mappa (spec §9.1). Consumatore: task 15.
pub const START_ZOOM: u8 = 17;

/// Metri per pixel all'equatore a z 0: 2π × 6 378 137 m / 256 (spec §9.1).
const EQUATOR_M_PER_PX: f64 = 156_543.033_92;
/// Raggio medio della Terra (IUGG), per distanze e rotte.
const EARTH_RADIUS_M: f64 = 6_371_008.8;
/// Una vista più grande di così in un lato non è uno schermo: niente tessere
/// (a z 19 una vista enorme ne chiederebbe miliardi).
const MAX_VIEW_PX: f64 = 65_536.0;
/// Oltre questo numero di copie del mondo un oggetto non è sulla mappa
/// (una vista di 65 536 px ne tocca al più 257 a z 0).
const MAX_COPIES: f64 = 1024.0;
/// Quanto lontano dalla copia principale del mondo, in mondi, può stare un
/// estremo dello `span` di `world_shifts`. Oltre, i pixel diventano così
/// grandi che l'ulp supera la vista (a 1e20 px è 16 384 px) e lo spostamento
/// calcolato sarebbe falso; e un oggetto a più di 1024 mondi non è sulla
/// mappa (i consumatori danno x entro un mondo, più al più una traccia).
const MAX_SPAN_WORLDS: f64 = 1024.0;
/// Sotto questo seno della distanza angolare (circa 6 µm sulla Terra) due
/// punti coincidono o sono agli antipodi: la rotta non esiste.
const NO_DIRECTION: f64 = 1e-12;
/// Margine relativo per l'arrotondamento dei numeri a virgola mobile nella
/// barra di scala (20 m in 0,2 m/px × 100 px devono starci).
const ROUNDING: f64 = 1e-9;

/// Il lato del mondo in pixel a `zoom`: 256 × 2^z.
fn world_size(zoom: u8) -> f64 {
    TILE_PX * 2f64.powi(i32::from(zoom))
}

/// Il punto in pixel del mondo a `zoom` (origine in alto a sinistra, nord in
/// alto). Oltre ±`MAX_LAT` la latitudine si limita al bordo; lon 180° è il
/// bordo destro, che coincide con il sinistro.
pub fn world_px(p: LatLon, zoom: u8) -> (f64, f64) {
    let size = world_size(zoom);
    let phi = p.lat.clamp(-MAX_LAT, MAX_LAT).to_radians();
    let x = (p.lon + 180.0) / 360.0 * size;
    // ln(tan φ + 1/cos φ) della spec, scritto come asinh(tan φ).
    let y = (1.0 - phi.tan().asinh() / PI) / 2.0 * size;
    (x, y)
}

/// Il punto a pixel del mondo (`x`, `y`) a `zoom`, l'inverso di `world_px`.
/// La colonna gira (la longitudine torna in −180°…180°), la riga si ferma ai
/// bordi del mondo (latitudine entro ±`MAX_LAT`); `None` se un pixel non è
/// un numero finito. Consumatore: task 15 (centro lasciato trascinando,
/// zoom attorno al puntatore).
pub fn lat_lon(x: f64, y: f64, zoom: u8) -> Option<LatLon> {
    if !x.is_finite() || !y.is_finite() {
        return None;
    }
    let size = world_size(zoom);
    let lon = x.rem_euclid(size) / size * 360.0 - 180.0;
    let y = y.clamp(0.0, size);
    let lat = (PI * (1.0 - 2.0 * y / size)).sinh().atan().to_degrees();
    LatLon::new(lat, lon)
}

/// Metri a terra per pixel della mappa nel punto `at` a `zoom`. Ai poli vale
/// quella del bordo della mappa (`MAX_LAT`), dove la vista si ferma.
/// Consumatore: task 15 (barra di scala).
pub fn meters_per_px(at: LatLon, zoom: u8) -> f64 {
    EQUATOR_M_PER_PX * at.lat.clamp(-MAX_LAT, MAX_LAT).to_radians().cos()
        / 2f64.powi(i32::from(zoom))
}

/// La distanza a terra fra due punti, in metri, con la formula del
/// semisenoverso sulla sfera di raggio 6 371 008,8 m. Consumatori: task 5
/// (traccia) e 6 (distanza da casa).
pub fn distance_m(a: LatLon, b: LatLon) -> f64 {
    let (phi1, phi2) = (a.lat.to_radians(), b.lat.to_radians());
    let dphi = phi2 - phi1;
    let dlambda = (b.lon - a.lon).to_radians();
    let h = (dphi / 2.0).sin().powi(2) + phi1.cos() * phi2.cos() * (dlambda / 2.0).sin().powi(2);
    // L'arrotondamento può portare h appena fuori da 0…1.
    2.0 * EARTH_RADIUS_M * h.clamp(0.0, 1.0).sqrt().asin()
}

/// La rotta iniziale da `from` a `to` sul cerchio massimo, in gradi da 0 a
/// meno di 360, 0 = nord, 90 = est. `None` quando la rotta non esiste: punti
/// coincidenti o agli antipodi, oppure `from` su un polo. Consumatore: task 6
/// (direzione di casa).
pub fn bearing_deg(from: LatLon, to: LatLon) -> Option<f64> {
    if from.lat.abs() >= 90.0 {
        return None;
    }
    let (phi1, phi2) = (from.lat.to_radians(), to.lat.to_radians());
    let dlambda = (to.lon - from.lon).to_radians();
    let east = dlambda.sin() * phi2.cos();
    let north = phi1.cos() * phi2.sin() - phi1.sin() * phi2.cos() * dlambda.cos();
    // |(est, nord)| è il seno della distanza angolare fra i due punti.
    if east.hypot(north) < NO_DIRECTION {
        return None;
    }
    let deg = east.atan2(north).to_degrees().rem_euclid(360.0);
    // rem_euclid di un negativo minuscolo dà 360 per arrotondamento.
    Some(if deg >= 360.0 { 0.0 } else { deg })
}

/// Di quanto sta `to` da `from`, in metri verso nord e verso est (piano locale: il
/// riferimento NED attorno a `from`), da `distance_m` e `bearing_deg`. Due punti che
/// coincidono (meno di un millimetro) stanno a 0, 0; `None` solo se la rotta non esiste
/// pur essendo i punti distanti (da un polo o agli antipodi). Consumatore: la vista di
/// addestramento (la posizione del drone attorno alla piazzola, che è casa).
pub fn offset_m(from: LatLon, to: LatLon) -> Option<[f64; 2]> {
    let d = distance_m(from, to);
    if d < 1e-3 {
        return Some([0.0, 0.0]);
    }
    let b = bearing_deg(from, to)?.to_radians();
    Some([d * b.cos(), d * b.sin()])
}

/// Una tessera da disegnare e il suo posto: `origin` è l'angolo in alto a
/// sinistra in pixel del mondo, nello stesso riferimento di
/// `world_px(center, zoom)` della vista, cioè già spostato nella copia del
/// mondo in cui la vista la vede (x anche fuori da 0 … 256 × 2^z).
/// Consumatore: task 15 (disegno delle tessere).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PlacedTile {
    pub tile: TileId,
    pub origin: (f64, f64),
}

/// Tutti i posti di tessera che toccano una vista di `size` px centrata su
/// `center`, dalla tessera che contiene il centro alla più lontana.
///
/// Il giro del mondo è già fatto: una vista che scavalca l'antimeridiano ha
/// la colonna 0 a destra del bordo del mondo (origine x = 256 × 2^z), e una
/// vista più larga del mondo (a z 3 oltre 2048 px) ha la stessa tessera una
/// volta per ogni copia del mondo che tocca, ognuna con la sua origine. Chi
/// disegna mette ogni voce a `origin − world_px(center, zoom)` dal centro
/// della vista, senza altri conti. Le altre tessere seguono per distanza del
/// loro centro da quello della vista, con le parità risolte per riga e
/// colonna (l'ordine è sempre lo stesso). La riga si limita a 0 … 2^z − 1
/// (oltre non ci sono tessere); una vista che finisce esattamente sul bordo
/// di una tessera non la tocca. Lista vuota con un lato non positivo, non
/// finito o oltre 65 536 px, o con `zoom` oltre `MAX_TILE_ZOOM`. Consumatore:
/// task 15.
pub fn placed_tiles(center: LatLon, zoom: u8, size: (f64, f64)) -> Vec<PlacedTile> {
    let (w, h) = size;
    if zoom > MAX_TILE_ZOOM || !view_side_ok(w) || !view_side_ok(h) {
        return Vec::new();
    }
    let n: i64 = 1 << zoom;
    let world = world_size(zoom);
    let (cx, cy) = world_px(center, zoom);
    // Valori finiti e limitati (mondo e vista lo sono): le conversioni non
    // saturano.
    let first_col = ((cx - w / 2.0) / TILE_PX).floor() as i64;
    let last_col = ((cx + w / 2.0) / TILE_PX).ceil() as i64 - 1;
    let first_row = (((cy - h / 2.0) / TILE_PX).floor() as i64).max(0);
    let last_row = ((((cy + h / 2.0) / TILE_PX).ceil() as i64) - 1).min(n - 1);
    let center_tile = ((cx / TILE_PX).floor() as i64, (cy / TILE_PX).floor() as i64);

    // (non è la tessera del centro, distanza², riga, colonna senza giro)
    let mut found: Vec<(bool, f64, i64, i64)> = Vec::new();
    for row in first_row..=last_row {
        for col in first_col..=last_col {
            let dx = (col as f64 + 0.5) * TILE_PX - cx;
            let dy = (row as f64 + 0.5) * TILE_PX - cy;
            found.push(((col, row) != center_tile, dx * dx + dy * dy, row, col));
        }
    }
    found.sort_by(|a, b| {
        a.0.cmp(&b.0)
            .then(a.1.total_cmp(&b.1))
            .then(a.2.cmp(&b.2))
            .then(a.3.cmp(&b.3))
    });

    found
        .into_iter()
        .map(|(_, _, row, col)| {
            // Colonna in 0…2^z − 1 dopo il giro, riga già limitata: stanno in
            // u32 (2^19 al massimo).
            let tile = TileId {
                z: zoom,
                x: col.rem_euclid(n) as u32,
                y: row as u32,
            };
            let (ox, oy) = tile_origin_px(tile);
            let copy = col.div_euclid(n) as f64;
            PlacedTile {
                tile,
                origin: (ox + copy * world, oy),
            }
        })
        .collect()
}

/// Le tessere che toccano una vista di `size` px centrata su `center`, dalla più vicina al centro alla più lontana.
///
/// Sono le tessere di `placed_tiles`, nello stesso ordine, ognuna una volta
/// sola anche quando la vista la vede in più copie del mondo: è la lista da
/// chiedere ai servizi, non quella da disegnare (per il disegno,
/// `placed_tiles`). Stessi casi di lista vuota. Consumatori: task 14 e 15.
pub fn visible_tiles(center: LatLon, zoom: u8, size: (f64, f64)) -> Vec<TileId> {
    let mut seen = HashSet::new();
    placed_tiles(center, zoom, size)
        .into_iter()
        .map(|placed| placed.tile)
        .filter(|tile| seen.insert(*tile))
        .collect()
}

/// L'angolo in alto a sinistra della tessera nella copia principale del
/// mondo (x in 0 … 256 × 2^z), in pixel del mondo del suo livello. Il posto
/// nella vista, che può stare in un'altra copia, è quello di `PlacedTile`.
pub fn tile_origin_px(t: TileId) -> (f64, f64) {
    (f64::from(t.x) * TILE_PX, f64::from(t.y) * TILE_PX)
}

/// Gli spostamenti in x (k × 256 × 2^z, in pixel del mondo) con cui un
/// oggetto che occupa in x l'intervallo `span` tocca una vista larga
/// `view_width` px centrata su `center`, dal più piccolo.
///
/// `span` è in pixel del mondo, da `world_px` o da `unwrap_path`, con il
/// margine del simbolo già compreso. Con la vista vicino all'antimeridiano
/// l'oggetto dall'altra parte riceve ±256 × 2^z; con una vista più larga del
/// mondo uno spostamento per ogni copia in vista, e l'oggetto si disegna una
/// volta per spostamento. Vuota se l'oggetto non tocca la vista, con una
/// larghezza non positiva, non finita o oltre 65 536 px, con `span` non
/// finito o rovesciato, con un estremo di `span` a più di 1024 mondi dalla
/// copia principale (lì i conti non sono più affidabili), o se le copie
/// sarebbero più di 1024 (un oggetto largo centinaia di mondi non è sulla
/// mappa). Consumatore: task 15 (drone,
/// ultima posizione nota, casa, traccia).
pub fn world_shifts(center: LatLon, zoom: u8, view_width: f64, span: (f64, f64)) -> Vec<f64> {
    let (from, to) = span;
    let world = world_size(zoom);
    let reach = MAX_SPAN_WORLDS * world;
    let near_enough = |x: f64| x.is_finite() && x.abs() <= reach;
    if !view_side_ok(view_width) || !near_enough(from) || !near_enough(to) || from > to {
        return Vec::new();
    }
    let (cx, _) = world_px(center, zoom);
    let (left, right) = (cx - view_width / 2.0, cx + view_width / 2.0);
    // from + k × mondo ≤ right e to + k × mondo ≥ left.
    let first = ((left - to) / world).ceil();
    let last = ((right - from) / world).floor();
    if last - first >= MAX_COPIES {
        return Vec::new();
    }
    // Con gli estremi entro ±MAX_SPAN_WORLDS mondi e la vista entro 65 536 px
    // i due quozienti stanno entro ±(MAX_SPAN_WORLDS + 257): sono interi
    // piccoli, la conversione in i64 non perde niente, e l'arrotondamento
    // dei conti (errore relativo ~1e-16 su numeri di al più ~10³ mondi) può
    // cambiare solo un contatto esatto con il bordo della vista.
    (first as i64..=last as i64)
        .map(|k| k as f64 * world)
        .collect()
}

/// Un tratto di traccia in pixel del mondo a `zoom`, senza salti di giro.
///
/// Ogni punto si sposta di k × 256 × 2^z per stare a non più di mezzo mondo
/// in x dal precedente: il passaggio dell'antimeridiano resta un segmento
/// corto, non una linea attraverso tutto il mondo. Il primo punto resta in
/// 0 … 256 × 2^z. Consumatore: task 15 (traccia), con `world_shifts`
/// sull'intervallo in x del risultato.
pub fn unwrap_path(points: &[LatLon], zoom: u8) -> Vec<(f64, f64)> {
    let world = world_size(zoom);
    let mut out: Vec<(f64, f64)> = Vec::with_capacity(points.len());
    for p in points {
        let (x, y) = world_px(*p, zoom);
        let x = match out.last() {
            Some(&(prev, _)) => x + ((prev - x) / world).round() * world,
            None => x,
        };
        out.push((x, y));
    }
    out
}

/// Un lato di vista accettabile: positivo, finito, al più `MAX_VIEW_PX`.
fn view_side_ok(side: f64) -> bool {
    side > 0.0 && side <= MAX_VIEW_PX
}

/// La lunghezza tonda più lunga (1, 2 o 5 × 10^n m) che sta in `max_px`: (metri, px).
///
/// `None` se la scala o lo spazio non sono numeri positivi e finiti, o se
/// la lunghezza che ci starebbe non è rappresentabile. Consumatore: task 15.
pub fn scale_bar(m_per_px: f64, max_px: f64) -> Option<(f64, f64)> {
    let max_m = m_per_px * max_px;
    if !(m_per_px > 0.0 && max_px > 0.0 && max_m.is_finite() && max_m > 0.0) {
        return None;
    }
    // log10 può sbagliare di uno vicino alle potenze di 10: si provano anche
    // la decade sopra e quella sotto, dalla più lunga.
    let decade = max_m.log10().floor() as i32;
    for exp in [decade + 1, decade, decade - 1] {
        for mult in [5.0, 2.0, 1.0] {
            let m = mult * 10f64.powi(exp);
            if m > 0.0 && m <= max_m * (1.0 + ROUNDING) {
                return Some((m, m / m_per_px));
            }
        }
    }
    None
}

/// Il livello delle tessere per una vista a `zoom` con `ppp` pixel per punto: zoom + 1 da 1,5 in su, mai oltre `MAX_TILE_ZOOM`: la vista oltre quel livello ingrandisce le tessere di quello.
///
/// Un `ppp` che non è un numero conta come sotto 1,5. Consumatori: task 14
/// e 15 (spec §9.1: a scala di Windows 150 % o più le tessere del livello
/// dopo, disegnate a metà misura).
pub fn tile_zoom(zoom: u8, ppp: f32) -> u8 {
    let level = if ppp >= 1.5 {
        zoom.saturating_add(1)
    } else {
        zoom
    };
    level.min(MAX_TILE_ZOOM)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn p(lat: f64, lon: f64) -> LatLon {
        LatLon::new(lat, lon).expect("punto di prova valido")
    }

    fn near(a: f64, b: f64, tol: f64) -> bool {
        (a - b).abs() <= tol
    }

    /// `offset_m`: nord ed est di un punto, con i segni giusti nei quattro versi e
    /// zero per punti che coincidono; la rotta che non esiste (un polo) è `None`.
    #[test]
    fn offset_m_gives_north_and_east_in_metres() {
        let home = p(45.0, 9.0);
        // 1e-4 gradi di latitudine sono 11,1195 m; in longitudine a 45° sono 7,86 m.
        let [n, e] = offset_m(home, p(45.0001, 9.0)).expect("a nord");
        assert!(near(n, 11.1195, 0.01) && near(e, 0.0, 1e-6), "{n} {e}");
        let [n, e] = offset_m(home, p(44.9999, 9.0)).expect("a sud");
        assert!(near(n, -11.1195, 0.01) && near(e, 0.0, 1e-6), "{n} {e}");
        let [n, e] = offset_m(home, p(45.0, 9.0001)).expect("a est");
        assert!(near(n, 0.0, 0.01) && near(e, 7.862, 0.01), "{n} {e}");
        let [n, e] = offset_m(home, p(45.0, 8.9999)).expect("a ovest");
        assert!(near(n, 0.0, 0.01) && near(e, -7.862, 0.01), "{n} {e}");
        assert_eq!(offset_m(home, home), Some([0.0, 0.0]));
        assert_eq!(offset_m(p(90.0, 0.0), p(89.0, 10.0)), None);
    }

    // Riferimenti: le formule della spec §9.1 (Web Mercator, tessere da 256 px)
    // calcolate a mano; la tessera di Londra coincide con quella che dà la
    // pagina pubblica «Slippy map tilenames» del wiki di OpenStreetMap.

    #[test]
    fn the_origin_is_the_middle_of_the_world() {
        assert_eq!(world_px(p(0.0, 0.0), 0), (128.0, 128.0));
    }

    #[test]
    fn the_corner_is_the_top_left() {
        let (x, y) = world_px(p(85.051_128_78, -180.0), 0);
        assert!(near(x, 0.0, 1e-6) && near(y, 0.0, 1e-6), "{x} {y}");
    }

    #[test]
    fn the_poles_stop_at_the_edge_of_the_world() {
        // Oltre ±MAX_LAT la proiezione non esiste: la latitudine si limita.
        assert_eq!(world_px(p(90.0, 0.0), 0), world_px(p(MAX_LAT, 0.0), 0));
        let (_, y) = world_px(p(-90.0, 0.0), 0);
        assert!(near(y, 256.0, 1e-6), "{y}");
    }

    #[test]
    fn london_is_tile_511_340_at_zoom_10() {
        let (x, y) = world_px(p(51.5074, -0.1278), 10);
        assert_eq!(
            ((x / TILE_PX).floor(), (y / TILE_PX).floor()),
            (511.0, 340.0)
        );
    }

    #[test]
    fn there_and_back() {
        let start = p(45.4384, 10.9916);
        let (x, y) = world_px(start, 17);
        let back = lat_lon(x, y, 17).expect("pixel finiti");
        assert!(near(back.lat, start.lat, 1e-9), "{back:?}");
        assert!(near(back.lon, start.lon, 1e-9), "{back:?}");
    }

    #[test]
    fn pixels_outside_the_world_wrap_or_stop() {
        // Colonna: gira (−64 px a z 0 è 192 px, cioè lon 90°).
        let east = lat_lon(-64.0, 128.0, 0).expect("pixel finiti");
        assert!(near(east.lon, 90.0, 1e-12) && near(east.lat, 0.0, 1e-12));
        // Riga: si ferma al bordo, la latitudine non supera MAX_LAT.
        let top = lat_lon(0.0, -1000.0, 0).expect("pixel finiti");
        assert!(
            near(top.lat, MAX_LAT, 1e-8) && top.lat <= MAX_LAT,
            "{top:?}"
        );
        let bottom = lat_lon(0.0, 1e9, 0).expect("pixel finiti");
        assert!(near(bottom.lat, -MAX_LAT, 1e-8), "{bottom:?}");
    }

    #[test]
    fn pixels_that_are_not_numbers_have_no_point() {
        assert_eq!(lat_lon(f64::NAN, 0.0, 3), None);
        assert_eq!(lat_lon(0.0, f64::INFINITY, 3), None);
        assert_eq!(lat_lon(f64::NEG_INFINITY, 0.0, 3), None);
    }

    #[test]
    fn a_point_must_be_on_the_earth() {
        assert_eq!(LatLon::new(90.000_001, 0.0), None);
        assert_eq!(LatLon::new(0.0, -180.000_001), None);
        assert_eq!(LatLon::new(f64::NAN, 0.0), None);
        assert_eq!(LatLon::new(0.0, f64::INFINITY), None);
        assert!(LatLon::new(-90.0, 180.0).is_some());
        // In gradi × 10⁷, come in GLOBAL_POSITION_INT e HOME_POSITION.
        assert_eq!(
            LatLon::from_e7(454_384_000, 109_916_000),
            Some(p(45.4384, 10.9916))
        );
        assert!(LatLon::from_e7(900_000_000, -1_800_000_000).is_some());
        assert_eq!(LatLon::from_e7(900_000_001, 0), None);
        assert_eq!(LatLon::from_e7(0, 1_800_000_001), None);
        assert_eq!(LatLon::from_e7(i32::MIN, i32::MAX), None);
    }

    #[test]
    fn meters_per_pixel() {
        // 156 543,03392 = 2π × 6 378 137 m (semiasse WGS-84) / 256.
        assert!(near(meters_per_px(p(0.0, 0.0), 0), 156_543.033_92, 1e-9));
        // 156 543,03392 × cos 60° / 2¹⁰ = 76,437 03…
        assert!(near(meters_per_px(p(60.0, 10.0), 10), 76.437, 0.001));
        // Al polo vale quella del bordo della mappa, MAX_LAT.
        assert_eq!(
            meters_per_px(p(90.0, 0.0), 17),
            meters_per_px(p(MAX_LAT, 0.0), 17)
        );
    }

    #[test]
    fn one_degree_of_latitude() {
        // 6 371 008,8 m (raggio medio IUGG) × π / 180 = 111 195,08 m.
        let d = distance_m(p(45.0, 10.0), p(46.0, 10.0));
        // Con 6 371 000 m verrebbe 111 194,93 m: la tolleranza lo distingue.
        assert!(near(d, 111_195.08, 0.01), "{d}");
        assert_eq!(bearing_deg(p(45.0, 10.0), p(46.0, 10.0)), Some(0.0));
        // Verso est a pari latitudine la rotta iniziale del cerchio massimo
        // è atan2(sin 1° cos 45°, sin 45° cos 45° (1 − cos 1°)) = 89,6464°
        // (90° del brief entro 0,5°); una lossodromia o un conto piano
        // darebbero 90° esatti, che la tolleranza di 0,001° rifiuta.
        let east = bearing_deg(p(45.0, 10.0), p(45.0, 11.0)).expect("punti distinti");
        assert!(near(east, 90.0, 0.5), "{east}");
        assert!(near(east, 89.6464, 0.001), "{east}");
        let south = bearing_deg(p(46.0, 10.0), p(45.0, 10.0)).expect("punti distinti");
        assert!(near(south, 180.0, 1e-9), "{south}");
        let west = bearing_deg(p(45.0, 11.0), p(45.0, 10.0)).expect("punti distinti");
        assert!(near(west, 270.3536, 0.001), "{west}");
    }

    #[test]
    fn the_antimeridian_is_one_degree_wide() {
        // Lo stesso grado di `one_degree_of_latitude`, sull'equatore.
        let d = distance_m(p(0.0, 179.5), p(0.0, -179.5));
        assert!(near(d, 111_195.08, 0.01), "{d}");
        let b = bearing_deg(p(0.0, 179.5), p(0.0, -179.5)).expect("punti distinti");
        assert!(near(b, 90.0, 1e-9), "{b}");
        // ±180° sono lo stesso meridiano.
        assert!(distance_m(p(45.0, 180.0), p(45.0, -180.0)) < 1e-6);
    }

    #[test]
    fn a_bearing_needs_two_distinct_points_away_from_the_poles() {
        assert_eq!(bearing_deg(p(45.0, 10.0), p(45.0, 10.0)), None);
        assert_eq!(bearing_deg(p(45.0, 180.0), p(45.0, -180.0)), None);
        // Dal polo ogni direzione è sud (o nord): la rotta non esiste.
        assert_eq!(bearing_deg(p(90.0, 0.0), p(45.0, 10.0)), None);
        assert_eq!(bearing_deg(p(-90.0, 0.0), p(45.0, 10.0)), None);
        // Agli antipodi tutti i cerchi massimi vanno bene.
        assert_eq!(bearing_deg(p(0.0, 0.0), p(0.0, 180.0)), None);
        // Verso il polo la rotta c'è.
        assert_eq!(bearing_deg(p(45.0, 10.0), p(90.0, 0.0)), Some(0.0));
        // Due punti sullo stesso polo sono lo stesso punto.
        assert!(distance_m(p(90.0, 0.0), p(90.0, 120.0)) < 1e-6);
    }

    /// Il centro del mezzo di una tessera e quello di un suo angolo a z 17.
    fn tile_middle_and_corner() -> (LatLon, LatLon) {
        let (x, y) = world_px(p(45.4384, 10.9916), 17);
        let (col, row) = ((x / TILE_PX).floor(), (y / TILE_PX).floor());
        let middle = lat_lon((col + 0.5) * TILE_PX, (row + 0.5) * TILE_PX, 17).expect("finiti");
        let corner = lat_lon(col * TILE_PX, row * TILE_PX, 17).expect("finiti");
        (middle, corner)
    }

    #[test]
    fn visible_tiles_cover_the_view_and_nothing_more() {
        let (middle, corner) = tile_middle_and_corner();
        let tile_of = |at: LatLon| {
            let (x, y) = world_px(at, 17);
            TileId {
                z: 17,
                x: (x / TILE_PX).floor() as u32,
                y: (y / TILE_PX).floor() as u32,
            }
        };
        let center = tile_of(middle);

        let tiles = visible_tiles(middle, 17, (640.0, 640.0));
        assert_eq!(tiles.len(), 9);
        assert_eq!(tiles.first(), Some(&center));
        for t in &tiles {
            assert!(t.z == 17 && t.x.abs_diff(center.x) <= 1 && t.y.abs_diff(center.y) <= 1);
        }

        // L'angolo, ripassato per i gradi, può cadere di un soffio da una
        // parte o dall'altra del bordo: la prima è comunque la sua tessera.
        let tiles = visible_tiles(corner, 17, (640.0, 640.0));
        assert_eq!(tiles.len(), 16);
        assert_eq!(tiles.first(), Some(&tile_of(corner)));
        let mut unique = tiles.clone();
        unique.sort();
        unique.dedup();
        assert_eq!(unique.len(), 16);
    }

    #[test]
    fn visible_tiles_go_from_the_center_outwards() {
        let (middle, _) = tile_middle_and_corner();
        let tiles = visible_tiles(middle, 17, (640.0, 640.0));
        let (cx, cy) = world_px(middle, 17);
        let dist = |t: &TileId| {
            let (ox, oy) = tile_origin_px(*t);
            (ox + TILE_PX / 2.0 - cx).hypot(oy + TILE_PX / 2.0 - cy)
        };
        for pair in tiles.windows(2) {
            assert!(dist(&pair[0]) <= dist(&pair[1]) + 1e-6, "{pair:?}");
        }
    }

    #[test]
    fn columns_wrap_and_rows_stop() {
        // lon 179,9 a z 3: x = 2047,4 px; la vista va da 1727 a 2367 px,
        // colonne 6, 7, 8 → 0, 9 → 1; righe da 704 a 1344 px, cioè 2…5.
        let tiles = visible_tiles(p(0.0, 179.9), 3, (640.0, 640.0));
        assert_eq!(tiles.len(), 16);
        assert!(tiles.iter().any(|t| t.x == 0));
        assert!(
            tiles.iter().all(|t| [6, 7, 0, 1].contains(&t.x)),
            "{tiles:?}"
        );

        // lat 85 a z 3: y = 3,35 px; la vista va da −317 a 323 px: solo le
        // righe 0 e 1, nessuna riga «sopra» il mondo.
        let tiles = visible_tiles(p(85.0, 0.0), 3, (640.0, 640.0));
        assert!(tiles.iter().all(|t| t.y <= 1), "{tiles:?}");
        assert_eq!(tiles.len(), 8);
    }

    #[test]
    fn a_view_wider_than_the_world_has_each_tile_once() {
        assert_eq!(
            visible_tiles(p(0.0, 0.0), 0, (640.0, 640.0)),
            vec![TileId { z: 0, x: 0, y: 0 }]
        );
        let tiles = visible_tiles(p(10.0, 20.0), 1, (2000.0, 2000.0));
        assert_eq!(tiles.len(), 4);
    }

    #[test]
    fn a_view_out_of_range_has_no_tiles() {
        let c = p(45.0, 10.0);
        assert!(visible_tiles(c, 17, (0.0, 640.0)).is_empty());
        assert!(visible_tiles(c, 17, (640.0, -1.0)).is_empty());
        assert!(visible_tiles(c, 17, (f64::NAN, 640.0)).is_empty());
        assert!(visible_tiles(c, 17, (640.0, f64::INFINITY)).is_empty());
        assert!(visible_tiles(c, 17, (1e7, 640.0)).is_empty());
        assert!(visible_tiles(c, MAX_TILE_ZOOM + 1, (640.0, 640.0)).is_empty());
        assert_eq!(visible_tiles(c, MAX_TILE_ZOOM, (640.0, 640.0)).len(), 9);
    }

    #[test]
    fn tile_origin() {
        assert_eq!(
            tile_origin_px(TileId {
                z: 10,
                x: 511,
                y: 340
            }),
            (130_816.0, 87_040.0)
        );
    }

    /// Le x distinte delle origini, in ordine, e la verifica che le colonne
    /// si susseguano senza buchi coprendo da `left` a `right`.
    fn columns_cover(placed: &[PlacedTile], left: f64, right: f64) -> Vec<f64> {
        let mut xs: Vec<f64> = placed.iter().map(|t| t.origin.0).collect();
        xs.sort_by(f64::total_cmp);
        xs.dedup();
        for pair in xs.windows(2) {
            assert_eq!(pair[1] - pair[0], TILE_PX, "buco fra le colonne: {xs:?}");
        }
        let (first, last) = (xs[0], xs[xs.len() - 1]);
        assert!(first <= left && last + TILE_PX >= right, "{xs:?}");
        xs
    }

    #[test]
    fn the_antimeridian_has_no_gap() {
        // lon 179,9 a z 3: x = 2047,43 px, vista da 1727,4 a 2367,4 px. Le
        // colonne 0 e 1 stanno a destra del bordo del mondo (2048 px).
        let center = p(0.0, 179.9);
        let placed = placed_tiles(center, 3, (640.0, 640.0));
        assert_eq!(placed.len(), 16);
        for t in &placed {
            let expected = match t.tile.x {
                6 => 1536.0,
                7 => 1792.0,
                0 => 2048.0,
                1 => 2304.0,
                other => panic!("colonna fuori vista: {other}"),
            };
            assert_eq!(t.origin, (expected, f64::from(t.tile.y) * TILE_PX));
        }
        let (cx, _) = world_px(center, 3);
        assert_eq!(
            columns_cover(&placed, cx - 320.0, cx + 320.0),
            vec![1536.0, 1792.0, 2048.0, 2304.0]
        );
        // La lista da chiedere ai servizi è la stessa, nello stesso ordine.
        let tiles: Vec<TileId> = placed.iter().map(|t| t.tile).collect();
        assert_eq!(visible_tiles(center, 3, (640.0, 640.0)), tiles);
    }

    #[test]
    fn a_view_wider_than_the_world_draws_every_copy() {
        // A MIN_ZOOM il mondo è 2048 px; una vista di 5000 px centrata su
        // x = 1024 va da −1476 a 3524 px: colonne −6 … 13, righe 2 … 5.
        let center = p(0.0, 0.0);
        let placed = placed_tiles(center, MIN_ZOOM, (5000.0, 640.0));
        assert_eq!(placed.len(), 20 * 4);
        let xs = columns_cover(&placed, -1476.0, 3524.0);
        assert_eq!((xs[0], xs[xs.len() - 1]), (-1536.0, 3328.0));
        for t in &placed {
            // Ogni posto è la tessera spostata di un numero intero di mondi.
            let copies = (t.origin.0 - tile_origin_px(t.tile).0) / 2048.0;
            assert_eq!(copies, copies.round(), "{t:?}");
        }
        // Ai servizi si chiede ogni tessera una volta: 8 colonne × 4 righe.
        let tiles = visible_tiles(center, MIN_ZOOM, (5000.0, 640.0));
        assert_eq!(tiles.len(), 32);
        assert_eq!(tiles.first(), placed.first().map(|t| &t.tile));
    }

    #[test]
    fn world_shifts_bring_objects_across_the_antimeridian() {
        // Vista a lon 179,9, z 3: casa a lon −179,95 (x = 0,28 px) si
        // disegna un mondo più a destra.
        let center = p(0.0, 179.9);
        let (hx, _) = world_px(p(0.0, -179.95), 3);
        assert_eq!(
            world_shifts(center, 3, 640.0, (hx - 10.0, hx + 10.0)),
            vec![2048.0]
        );
        let (cx, _) = world_px(center, 3);
        assert_eq!(
            world_shifts(center, 3, 640.0, (cx - 10.0, cx + 10.0)),
            vec![0.0]
        );
        // Lon 0 è a 1000 px dalla vista in ogni copia: fuori.
        assert!(world_shifts(center, 3, 640.0, (1014.0, 1034.0)).is_empty());
    }

    #[test]
    fn world_shifts_repeat_objects_in_a_view_wider_than_the_world() {
        // Vista da −1476 a 3524 px, oggetto a 1014 … 1034 px: tre copie.
        assert_eq!(
            world_shifts(p(0.0, 0.0), MIN_ZOOM, 5000.0, (1014.0, 1034.0)),
            vec![-2048.0, 0.0, 2048.0]
        );
    }

    #[test]
    fn world_shifts_reject_bad_input() {
        let c = p(0.0, 0.0);
        assert!(world_shifts(c, 3, 0.0, (0.0, 1.0)).is_empty());
        assert!(world_shifts(c, 3, f64::NAN, (0.0, 1.0)).is_empty());
        assert!(world_shifts(c, 3, 1e7, (0.0, 1.0)).is_empty());
        assert!(world_shifts(c, 3, 640.0, (f64::NAN, 1.0)).is_empty());
        assert!(world_shifts(c, 3, 640.0, (0.0, f64::INFINITY)).is_empty());
        assert!(world_shifts(c, 3, 640.0, (5.0, 4.0)).is_empty());
        assert!(world_shifts(c, 3, 640.0, (-1e300, 1e300)).is_empty());
        // Lontani ma stretti: a 1e20 px l'ulp (16 384 px) supera la vista e
        // l'aritmetica darebbe [−1e20], uno spostamento fuori vista.
        assert!(world_shifts(c, 3, 640.0, (1e20, 1e20 + 20.0)).is_empty());
        assert!(world_shifts(c, 3, 640.0, (-1e300, -1e300)).is_empty());
        // Il limite: a 1024 mondi dalla copia principale l'oggetto c'è
        // ancora (lon 0 della copia −1024 sta a x = 1024 − 1024 × 2048 px),
        // appena oltre no.
        let far = 1024.0 - 1024.0 * 2048.0;
        assert_eq!(
            world_shifts(c, 3, 640.0, (far - 10.0, far + 10.0)),
            vec![1024.0 * 2048.0]
        );
        let beyond = far - 2048.0;
        assert!(world_shifts(c, 3, 640.0, (beyond - 10.0, beyond + 10.0)).is_empty());
    }

    #[test]
    fn a_path_across_the_antimeridian_stays_short() {
        // 0,2° di longitudine a z 3 sono 0,2 / 360 × 2048 = 1,1378 px.
        let step = 0.2 / 360.0 * 2048.0;
        let east = unwrap_path(&[p(0.0, 179.9), p(0.0, -179.9)], 3);
        assert_eq!(east[0], world_px(p(0.0, 179.9), 3));
        assert!(near(east[1].0 - east[0].0, step, 1e-9), "{east:?}");
        assert!(east[1].0 > 2048.0);
        let west = unwrap_path(&[p(0.0, -179.9), p(0.0, 179.9)], 3);
        assert!(near(west[1].0 - west[0].0, -step, 1e-9), "{west:?}");
        assert!(west[1].0 < 0.0);
        // Lontano dall'antimeridiano nessuno spostamento.
        let points = [p(45.0, 10.0), p(45.1, 10.2), p(44.9, 9.8)];
        let plain: Vec<(f64, f64)> = points.iter().map(|q| world_px(*q, 17)).collect();
        assert_eq!(unwrap_path(&points, 17), plain);
        assert!(unwrap_path(&[], 17).is_empty());
    }

    #[test]
    fn scale_bar_is_round() {
        // 84 m in 100 px: 50 m, 50 / 0,84 = 59,52 px.
        let (m, px) = scale_bar(0.84, 100.0).expect("valori validi");
        assert!(m == 50.0 && near(px, 59.5, 0.05), "{m} {px}");
        // 190 m: 100 m, 100 / 1,9 = 52,63 px.
        let (m, px) = scale_bar(1.9, 100.0).expect("valori validi");
        assert!(m == 100.0 && near(px, 52.6, 0.05), "{m} {px}");
        // 20 m giusti: 20 m, 100 px.
        let (m, px) = scale_bar(0.2, 100.0).expect("valori validi");
        assert!(m == 20.0 && near(px, 100.0, 1e-9), "{m} {px}");
        // 1 km giusto e mezzo metro.
        let (m, _) = scale_bar(10.0, 100.0).expect("valori validi");
        assert_eq!(m, 1000.0);
        let (m, _) = scale_bar(0.0099, 100.0).expect("valori validi");
        assert!(near(m, 0.5, 1e-12), "{m}");
    }

    #[test]
    fn a_scale_bar_needs_real_numbers() {
        assert_eq!(scale_bar(0.0, 100.0), None);
        assert_eq!(scale_bar(-1.0, 100.0), None);
        assert_eq!(scale_bar(1.0, 0.0), None);
        assert_eq!(scale_bar(f64::NAN, 100.0), None);
        assert_eq!(scale_bar(1.0, f64::INFINITY), None);
        assert_eq!(scale_bar(f64::MAX, 100.0), None);
    }

    #[test]
    fn tile_zoom_follows_the_scale() {
        assert_eq!(tile_zoom(17, 1.0), 17);
        assert_eq!(tile_zoom(17, 1.25), 17);
        assert_eq!(tile_zoom(17, 1.5), 18);
        assert_eq!(tile_zoom(19, 2.0), 19);
        assert_eq!(tile_zoom(17, f32::NAN), 17);
        assert_eq!(tile_zoom(u8::MAX, 2.0), MAX_TILE_ZOOM);
        // La vista stringe fino a 21, le tessere restano al 19, con ogni scala.
        for zoom in MAX_TILE_ZOOM..=MAX_ZOOM {
            for ppp in [1.0, 1.5, 2.0] {
                assert_eq!(tile_zoom(zoom, ppp), MAX_TILE_ZOOM, "{zoom} a {ppp}");
            }
        }
        assert_eq!((MAX_TILE_ZOOM, MAX_ZOOM), (19, 21));
    }

    /// Oltre l'ultimo livello di tessere non se ne chiede nessuna, e la barra di scala
    /// dice il vero ai due livelli in più: a 21 un pixel è 7,46 cm all'equatore, e 100 px
    /// di barra fanno 5 m.
    #[test]
    fn beyond_the_last_tile_level_nothing_is_asked_and_the_scale_is_true() {
        let c = p(45.0, 10.0);
        for zoom in MAX_TILE_ZOOM + 1..=MAX_ZOOM {
            assert!(visible_tiles(c, zoom, (640.0, 640.0)).is_empty(), "{zoom}");
        }
        let at = |zoom| meters_per_px(p(0.0, 0.0), zoom);
        assert!(near(at(21), 156_543.033_92 / 2f64.powi(21), 1e-9));
        assert!(near(at(20), 2.0 * at(21), 1e-9));
        let (m, px) = scale_bar(at(21), 100.0).expect("barra a 21");
        assert!(
            near(m, 5.0, 1e-9) && near(px, 5.0 / at(21), 1e-6),
            "{m} {px}"
        );
        let (m, _) = scale_bar(at(20), 100.0).expect("barra a 20");
        assert!(near(m, 10.0, 1e-9), "{m}");
    }
}
