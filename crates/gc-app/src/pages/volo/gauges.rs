//! Gli otto strumenti della schermata di volo, nella griglia 4 + 4 (piano del volo, task
//! 13; spec del volo §6, `DESIGN.md` «Griglia strumenti 4+4» e «Quadrante della quota»).
//!
//! Ogni cella è un pannello: in alto il quadrante, sotto il nome e la fonte del dato.
//! Quando un quadrante verrebbe più piccolo di `DIAL_MIN` tutti e otto passano alla
//! forma compatta a numeri (decisione del proprietario): nome, valore, seconda riga,
//! fonte. Solo dati veri: un valore che manca è «—» e il quadrante resta con le sue
//! tacche, senza lancetta; un valore oltre il fondo scala lascia la lancetta a fondo
//! corsa, con il numero vero e il segno del fondo corsa; senza le soglie lette dalla
//! scheda niente barre dei motori, tacca di Loiter o zone della batteria.
//!
//! Le scritte dentro un quadrante stanno su una targhetta del fondo del quadrante, come
//! le scritte stampate di uno strumento vero: dove il quadrante è piccolo la targhetta
//! copre il pezzo di scala che sta sotto, e i numeri della scala che non ci stanno
//! liberi non si scrivono (la tacca resta). La lancetta passa sopra le scritte.
//!
//! L'Orizzonte è lo strumento classico dell'assetto (la sfera cielo/terra con i colori
//! del tema dell'HUD): resta visibile qui anche quando lo sfondo dell'HUD è il video.

use std::sync::Arc;

use eframe::egui::text::LayoutJob;
use eframe::egui::{
    pos2, vec2, Align, Color32, CornerRadius, Galley, Painter, Pos2, Rect, Shape, Stroke,
    StrokeKind, TextFormat, Ui,
};
use gc_core::flight::gauges::{cardinal, dial_angle, motor_fraction, vario_angle, AltDial};
use gc_core::flight::layout::{
    gauge_cells, Box2, DIAL_MIN, GAP, GAUGES_MIN, GAUGE_COLS, GAUGE_COUNT, GAUGE_GAP,
};
use gc_core::flight::view::{Att, FlightData, FlightParams, Remaining};

use crate::drone::fill_polygon;
use crate::fmt::{num, with_unit, MISSING};
use crate::theme::{hud_tokens, Face, HudTokens, Tokens};

/// Quello che gli strumenti mostrano: i dati del volo (freschezza già applicata), le
/// soglie lette dalla scheda e la scala del quadrante della quota di questo quadro.
pub struct GaugesView<'a> {
    pub data: &'a FlightData,
    pub params: &'a FlightParams,
    pub alt: AltDial,
}

/// I nomi degli otto strumenti, nell'ordine della griglia (spec §6).
pub const NAMES: [&str; GAUGE_COUNT] = [
    "Orizzonte",
    "Comando motori",
    "Velocità al suolo",
    "Quota sopra casa",
    "Rotta",
    "Variometro",
    "Energia",
    "Corrente",
];

/// Da dove arriva il dato di ogni strumento, nello stesso ordine (spec §6).
pub const SOURCES: [&str; GAUGE_COUNT] = [
    "assetto EKF",
    "µs agli ESC, non giri",
    "stima EKF",
    "stima EKF, sopra casa",
    "prua EKF · magenta: casa",
    "stima EKF",
    "monitor di batteria",
    "monitor di batteria",
];

/// Le celle nell'ordine di `NAMES`.
const ATTITUDE: usize = 0;
const MOTORS: usize = 1;
const SPEED: usize = 2;
const ALT: usize = 3;
const HEADING: usize = 4;
const VARIO: usize = 5;
const ENERGY: usize = 6;
const CURRENT: usize = 7;

/// La velocità al suolo: 0-20 m/s, maggiori ogni 5 (`nice_step(20 / 6)`).
const SPEED_MAX: f64 = 20.0;
const SPEED_MAJOR: f64 = 5.0;
/// Il variometro: ±5 m/s (il limite di `vario_angle`), maggiori ogni 2 (`nice_step(10 / 6)`).
const VARIO_SPAN: f64 = 5.0;
const VARIO_MAJOR: f64 = 2.0;
/// L'energia: 9,6-12,6 V, maggiori ogni 0,5 (`nice_step(3 / 6)`).
const VOLT_MIN: f64 = 9.6;
const VOLT_MAX: f64 = 12.6;
const VOLT_MAJOR: f64 = 0.5;
/// La corrente: 0-40 A, maggiori ogni 10 (`nice_step(40 / 6)`). Una scala fissa, che basta
/// al quadricottero al banco e in volo tranquillo; oltre, la lancetta sta a fondo corsa con il
/// numero vero.
const AMP_MAX: f64 = 40.0;
const AMP_MAJOR: f64 = 10.0;
/// Le minori sono un quinto delle maggiori (spec §6, regole comuni).
const MINOR_PER_MAJOR: i64 = 5;

/// Margine della cella attorno al suo contenuto.
const CELL_PAD: f32 = 8.0;
/// Il quadrante non è mai più grande di così.
const DIAL_MAX: f32 = 176.0;
/// Spazio fra il quadrante e il nome.
const DIAL_GAP: f32 = 6.0;
/// Spazio fra due righe di testo impilate.
const ROW_GAP: f32 = 2.0;
/// La cornice del quadrante (`*-line-strong`) e i suoi angoli.
const FRAME: f32 = 3.0;
const FACE_RADIUS: u8 = 10;
/// Spazio fra la cornice e la corona delle tacche: ci sta il segno del fondo corsa.
const RING_PAD: f32 = 9.0;
/// Il mozzo della lancetta e lo spazio fra il mozzo e le scritte.
const HUB: f32 = 5.0;
const HUB_GAP: f32 = 3.0;
/// Spessori: lancetta (spec §6), zone della batteria, tacca di Loiter.
const NEEDLE_W: f32 = 3.0;
const ZONE_W: f32 = 4.0;
const LOITER_W: f32 = 2.0;
/// Lo spessore delle tacche maggiori (`DESIGN.md`).
const MAJOR_W: f32 = 1.8;
/// Il segno del fondo corsa e gli indici della rosa.
const MARK: f32 = 7.0;
/// La finestrella della quota (`DESIGN.md`): 72 × 26, angoli 4.
const WINDOW: [f32; 2] = [72.0, 26.0];
/// Le barre dei motori: larghezza e distanza dal testo.
const BAR_W: f32 = 4.0;
const BAR_GAP: f32 = 3.0;

/// L'Orizzonte: i gradi di beccheggio dal centro al bordo della sfera (la sfera mostra
/// ±30°, così le linee a ±10° e ±20° ci stanno con il beccheggio di un volo normale).
const PITCH_SPAN: f32 = 30.0;
/// Le linee della scala di beccheggio, in gradi, e la loro mezza lunghezza in raggi della
/// sfera: quelle a ±20° più lunghe di quelle a ±10°.
const LADDER: [(f32, f32); 4] = [(10.0, 0.22), (20.0, 0.34), (-10.0, 0.22), (-20.0, 0.34)];
/// Le tacche fisse del rollio sulla corona, in gradi dall'alto (da tutte e due le parti):
/// `true` le maggiori, a 30° e 60°. Lo zero è l'indice fisso in alto.
const ROLL_MARKS: [(f32, bool); 5] = [
    (10.0, false),
    (20.0, false),
    (30.0, true),
    (45.0, false),
    (60.0, true),
];
/// Gli spessori della linea dell'orizzonte, delle linee di beccheggio e del simbolo
/// dell'aereo (come nell'HUD: 2, 1,5 e 3,5 px), e quanto il contorno del simbolo è più largo.
const HORIZON_W: f32 = 2.0;
const LADDER_W: f32 = 1.5;
const AIRCRAFT_W: f32 = 3.5;
const AIRCRAFT_HALO: f32 = 2.4;
/// Il simbolo dell'aereo: dal centro, dove cominciano e finiscono le ali, in raggi della sfera.
const WING: (f32, f32) = (0.2, 0.62);

/// I quattro motori del Quad X nell'ordine delle uscite 1-4 (SERVO_OUTPUT_RAW): nome,
/// lettera della prova dei motori (in senso orario da avanti a destra), davanti, a destra.
const QUAD: [(&str, &str, bool, bool); 4] = [
    ("M1", "A", true, true),
    ("M2", "C", false, false),
    ("M3", "D", true, false),
    ("M4", "B", false, true),
];

/// Le parole della tensione sotto le soglie della scheda: lo stato non è mai il solo colore.
const VOLT_LOW: &str = "BASSA";
const VOLT_CRITICAL: &str = "CRITICA";

// ---------------------------------------------------------------- testi

/// Uno stile di testo di `DESIGN.md`.
#[derive(Clone, Copy)]
struct Style {
    face: Face,
    size: f32,
    caps: bool,
}

/// Etichetta (nomi, scritte interne): Semi Condensed 600, 11 px, maiuscolo, spaziata.
const CAPS: Style = Style {
    face: Face::Label,
    size: 11.0,
    caps: true,
};
/// Seconda riga, scritte interne in minuscolo e riga della percentuale nascosta: etichetta
/// 11 px.
const SMALL: Style = Style {
    face: Face::Label,
    size: 11.0,
    caps: false,
};
/// Il valore (`number-readout`, 15 px).
const READOUT: Style = Style {
    face: Face::NumStrong,
    size: 15.0,
    caps: false,
};
/// I numeri della scala e dei motori.
const NUMBER: Style = Style {
    face: Face::Num,
    size: 12.0,
    caps: false,
};
/// La fonte.
const SOURCE: Style = Style {
    face: Face::Body,
    size: 12.0,
    caps: false,
};
/// I numeri della scala dentro il quadrante.
const SCALE: Style = Style {
    face: Face::Num,
    size: 11.0,
    caps: false,
};

/// Un testo impaginato, centrato sul suo punto, a capo entro `wrap`.
fn layout(painter: &Painter, text: &str, style: Style, color: Color32, wrap: f32) -> Arc<Galley> {
    let text = if style.caps {
        text.to_uppercase()
    } else {
        text.to_string()
    };
    let spacing = if style.caps { 0.09 * style.size } else { 0.0 };
    let mut job = LayoutJob::single_section(
        text,
        TextFormat {
            font_id: style.face.font(style.size),
            color,
            extra_letter_spacing: spacing,
            ..Default::default()
        },
    );
    job.wrap.max_width = wrap.max(1.0);
    job.halign = Align::Center;
    painter.layout_job(job)
}

/// Il rettangolo di un testo centrato in `x` con il bordo alto in `top`.
fn placed(g: &Galley, x: f32, top: f32) -> Rect {
    g.rect.translate(vec2(x, top))
}

/// Disegna un testo centrato in `x` con il bordo alto in `top`; restituisce dove sta.
fn put(painter: &Painter, g: Arc<Galley>, x: f32, top: f32) -> Rect {
    let rect = placed(&g, x, top);
    painter.galley(pos2(x, top), g, Color32::PLACEHOLDER);
    rect
}

// ---------------------------------------------------------------- valori

/// La velocità al suolo, «N,N» (m/s).
fn speed_text(v: Option<f32>) -> String {
    num(v.map(f64::from), 1)
}

/// «m/s · N km/h».
fn speed_row(v: Option<f32>) -> String {
    format!("m/s · {} km/h", num(v.map(|v| f64::from(v) * 3.6), 0))
}

/// La quota sopra casa, «N,N» (m).
fn alt_text(v: Option<f32>) -> String {
    num(v.map(f64::from), 1)
}

/// «0 – fondo scala m».
fn range_row(dial: &AltDial) -> String {
    format!("0 – {} m", num(Some(dial.full_scale), 0))
}

/// La prua, «033°».
fn heading_text(v: Option<f32>) -> String {
    match v.filter(|v| v.is_finite()) {
        Some(h) => format!("{:03}°", (h.round() as i64).rem_euclid(360)),
        None => MISSING.to_string(),
    }
}

/// La velocità verticale con il segno, «+1,2» o «−1,2» (zero senza segno).
fn climb_text(v: Option<f32>) -> String {
    signed(v.map(f64::from), 1)
}

/// Un numero con il segno «+» davanti ai positivi (`num` mette già il «−»).
fn signed(v: Option<f64>, decimals: usize) -> String {
    let text = num(v, decimals);
    let zero = text.chars().all(|c| matches!(c, '0' | ','));
    if v.is_some_and(|v| v > 0.0) && !zero && text != MISSING {
        format!("+{text}")
    } else {
        text
    }
}

/// «NN,NN V».
fn volt_text(v: Option<f32>) -> String {
    with_unit(v.map(f64::from), 2, "V")
}

/// «carica NN %»: la percentuale solo quando la scheda la può dare giusta (spec §6.6);
/// con `BATT_CAPACITY` diverso da quella del profilo «% non mostrata», e il perché nella riga
/// sotto la fonte (`mismatch_text`). La corrente ha il suo strumento accanto (Corrente) e
/// qui non si ripete.
fn charge_row(remaining: Remaining) -> String {
    match remaining {
        Remaining::Percent(p) => format!("carica {p} %"),
        Remaining::CapacityMismatch { .. } => MISMATCH_ROW.to_string(),
        Remaining::Unknown => format!("carica {MISSING} %"),
    }
}

/// La corrente, «N,N» (A).
fn amp_text(v: Option<f32>) -> String {
    num(v.map(f64::from), 1)
}

/// Rollio e beccheggio in gradi, dall'assetto `drawn`, solo con `Att::Fresh`: la stessa
/// regola dell'HUD (`hud::backdrop`), mai una sfera ferma che finge un assetto.
fn attitude_deg(d: &FlightData) -> Option<(f32, f32)> {
    match d.attitude {
        Att::Fresh { drawn, .. } => {
            let (roll, pitch) = (drawn.roll.to_degrees(), drawn.pitch.to_degrees());
            (roll.is_finite() && pitch.is_finite()).then_some((roll, pitch))
        }
        Att::Stale { .. } | Att::Missing => None,
    }
}

/// «rollio +12°» e «beccheggio −3°»: le righe della forma compatta dell'Orizzonte.
fn attitude_rows(att: Option<(f32, f32)>) -> [String; 2] {
    let deg = |v: Option<f32>| {
        let text = signed(v.map(f64::from), 0);
        if text == MISSING {
            text
        } else {
            format!("{text}°")
        }
    };
    [
        format!("rollio {}", deg(att.map(|a| a.0))),
        format!("beccheggio {}", deg(att.map(|a| a.1))),
    ]
}

/// «NNNN mAh usati».
fn used_row(consumed: Option<f32>) -> String {
    format!("{} mAh usati", num(consumed.map(f64::from), 0))
}

/// La riga della carica quando la percentuale è nascosta (spec §6.6).
const MISMATCH_ROW: &str = "% non mostrata";

/// Il perché della percentuale nascosta, sotto la fonte (spec §6.6): in due righe anche
/// nelle celle strette della griglia 4 + 4, perché «% non mostrata» lo dice già la riga
/// della carica.
fn mismatch_text(board_mah: f32, profile_mah: f32) -> String {
    format!(
        "BATT_CAPACITY {} ≠ profilo {} mAh",
        num(Some(f64::from(board_mah)), 0),
        num(Some(f64::from(profile_mah)), 0)
    )
}

/// La riga della percentuale nascosta che si tiene da parte per decidere la forma:
/// capacità fino a cinque cifre (99 Ah). Una più lunga va a capo e rimpicciolisce solo
/// il quadrante dell'energia.
fn mismatch_reserve() -> String {
    mismatch_text(88_888.0, 88_888.0)
}

/// «M1 · A».
fn motor_name(i: usize) -> String {
    let (m, letter, _, _) = QUAD[i];
    format!("{m} · {letter}")
}

/// I µs di un motore.
fn motor_us(servo: Option<[u16; 4]>, i: usize) -> Option<u16> {
    servo.and_then(|s| s.get(i).copied())
}

/// Il comando di un motore in percentuale fra `MOT_PWM_MIN` e `MOT_PWM_MAX`, come la
/// sua barra: «53 %», «— %» senza i µs o senza l'intervallo letto.
fn motor_pct(servo: Option<[u16; 4]>, range: (Option<f32>, Option<f32>), i: usize) -> String {
    motor_us(servo, i)
        .and_then(|us| motor_fraction(us, range.0, range.1))
        .map_or_else(
            || format!("{MISSING} %"),
            |f| format!("{:.0} %", (f * 100.0).round()),
        )
}

/// «M1 1530 53 %»: la riga della forma compatta, nelle celle strette. I µs li dice la
/// fonte; la lettera della prova dei motori resta nel quadrante.
fn motor_row(servo: Option<[u16; 4]>, range: (Option<f32>, Option<f32>), i: usize) -> String {
    let us = motor_us(servo, i).map_or_else(|| MISSING.to_string(), |us| us.to_string());
    format!("{} {us} {}", QUAD[i].0, motor_pct(servo, range, i))
}

/// La tensione rispetto alle soglie della scheda (`BATT_*_VOLT`, valide solo lette e
/// sopra zero: 0 è «spenta»). Sotto la soglia, come il confronto del firmware.
#[derive(Debug, Clone, Copy, PartialEq)]
enum VoltLevel {
    Normal,
    Low,
    Critical,
}

fn volt_level(volt: Option<f32>, p: &FlightParams) -> VoltLevel {
    let Some(v) = volt.filter(|v| v.is_finite()) else {
        return VoltLevel::Normal;
    };
    if p.batt_crt_volt.is_some_and(|c| v < c) {
        VoltLevel::Critical
    } else if p.batt_low_volt.is_some_and(|l| v < l) {
        VoltLevel::Low
    } else {
        VoltLevel::Normal
    }
}

/// La parola e il colore di un livello della tensione.
fn volt_word(t: &Tokens, level: VoltLevel) -> Option<(&'static str, Color32)> {
    match level {
        VoltLevel::Normal => None,
        VoltLevel::Low => Some((VOLT_LOW, t.warn)),
        VoltLevel::Critical => Some((VOLT_CRITICAL, t.bad)),
    }
}

// ---------------------------------------------------------------- disposizione

fn rect_of(b: Box2) -> Rect {
    Rect::from_min_size(pos2(b.x, b.y), vec2(b.w, b.h))
}

fn box_of(r: Rect) -> Box2 {
    Box2 {
        x: r.min.x,
        y: r.min.y,
        w: r.width(),
        h: r.height(),
    }
}

/// Le righe sotto il quadrante di una cella: nome, fonte e, per l'energia, la riga
/// della percentuale nascosta (o quella tenuta da parte).
fn block_height(painter: &Painter, i: usize, wrap: f32, extra: Option<&str>) -> f32 {
    // Il colore non cambia le misure.
    let ink = Color32::PLACEHOLDER;
    let name = layout(painter, NAMES[i], CAPS, ink, wrap);
    let source = layout(painter, SOURCES[i], SOURCE, ink, wrap);
    let mut h = name.size().y + ROW_GAP + source.size().y;
    if let Some(extra) = extra {
        h += ROW_GAP + layout(painter, extra, SMALL, ink, wrap).size().y;
    }
    h
}

/// Le righe sotto il quadrante dell'energia, larghe `wrap`, con la riga della percentuale
/// nascosta tenuta da parte (`mismatch_reserve`).
fn reserve_height(painter: &Painter, wrap: f32) -> f32 {
    block_height(painter, ENERGY, wrap, Some(&mismatch_reserve()))
}

/// Dove stanno i quadranti: il lato comune, il bordo alto dei quadranti di ogni cella
/// e il lato del quadrante dell'energia (più piccolo quando sotto c'è la riga della
/// percentuale nascosta).
struct DialPlan {
    side: f32,
    tops: [f32; GAUGE_COUNT],
    energy_side: f32,
}

/// Il piano dei quadranti con la riga dell'energia `extra` sotto la fonte.
fn dial_plan(painter: &Painter, cells: &[Rect; GAUGE_COUNT], extra: Option<&str>) -> DialPlan {
    let inners = cells.map(|c| c.shrink(CELL_PAD));
    let common = inners
        .iter()
        .enumerate()
        .map(|(i, r)| block_height(painter, i, r.width(), None))
        .fold(0.0, f32::max);
    let side = inners
        .iter()
        .map(|r| r.width().min(r.height() - DIAL_GAP - common))
        .fold(DIAL_MAX, f32::min);
    // Quadrante e righe si centrano nella cella con il blocco più alto che una cella può avere,
    // quello dell'energia con la riga della percentuale nascosta tenuta da parte: i quadranti
    // restano allineati, la riga, quando c'è, ha il suo posto senza spostare niente, e dove
    // l'altezza non basta i quadranti stanno in alto.
    let energy = inners[ENERGY];
    let tallest = common.max(reserve_height(painter, energy.width()));
    let tops = inners.map(|r| r.top() + ((r.height() - side - DIAL_GAP - tallest) / 2.0).max(0.0));
    let energy_block = block_height(painter, ENERGY, energy.width(), extra);
    let energy_side = side
        .min(energy.bottom() - tops[ENERGY] - DIAL_GAP - energy_block)
        .max(0.0);
    DialPlan {
        side,
        tops,
        energy_side,
    }
}

/// `true` se i quadranti ci stanno: il lato è almeno `DIAL_MIN` in tutte le celle,
/// anche in quella dell'energia con la riga della percentuale nascosta per capacità
/// fino a cinque cifre. Altrimenti tutti e otto vanno nella forma compatta.
pub fn dials_fit(ui: &Ui, cells: &[Box2; GAUGE_COUNT]) -> bool {
    let cells = cells.map(rect_of);
    let plan = dial_plan(ui.painter(), &cells, Some(&mismatch_reserve()));
    plan.side >= DIAL_MIN && plan.energy_side >= DIAL_MIN
}

/// Il lato che i quadranti vogliono negli strumenti larghi `width` (task 36): quello che la
/// larghezza delle celle lascia con `GAP` fra loro (il passo dei divisori, quello degli
/// strumenti fino alla 0.2.8), al più `DIAL_MAX`. Con il passo di `GAUGE_GAP` le celle sono
/// un po' più larghe: lo spazio in più resta attorno al quadrante, che non cresce.
pub fn dial_side_want(width: f32) -> f32 {
    let n = GAUGE_COLS as f32;
    ((width - (n - 1.0) * GAP) / n - 2.0 * CELL_PAD).min(DIAL_MAX)
}

/// L'altezza degli strumenti larghi `width`, con `GAUGE_GAP` fra le celle, perché i quadranti
/// abbiano il lato `side` senza vuoto sopra e sotto: per cella il margine, il quadrante, lo
/// spazio, il nome e la fonte; almeno quanto serve perché il quadrante dell'energia, con la
/// riga della percentuale nascosta tenuta da parte, resti di `DIAL_MIN` (`dials_fit`). Senza
/// un lato (la forma compatta) la loro altezza minima (`GAUGES_MIN`). La pagina la dà a
/// `page_with_actions`, che lascia il resto all'HUD.
pub fn height_for(ui: &Ui, width: f32, side: Option<f32>) -> f32 {
    let Some(side) = side else {
        return GAUGES_MIN;
    };
    let n = GAUGE_COLS as f32;
    let inner = (width - (n - 1.0) * GAUGE_GAP) / n - 2.0 * CELL_PAD;
    let common = (0..NAMES.len())
        .map(|i| block_height(ui.painter(), i, inner, None))
        .fold(0.0, f32::max);
    let side = side.min(inner).min(DIAL_MAX);
    let column = (side + DIAL_GAP + common)
        .max(side.min(DIAL_MIN) + DIAL_GAP + reserve_height(ui.painter(), inner));
    let cell_h = 2.0 * CELL_PAD + column;
    2.0 * cell_h + GAUGE_GAP
}

/// Il lato dei quadranti negli strumenti `rect`, `None` se sono nella forma compatta (per
/// le prove della disposizione della pagina).
#[cfg(test)]
pub(crate) fn dial_side(ui: &Ui, rect: Rect) -> Option<f32> {
    let cells = gauge_cells(box_of(rect))?;
    dials_fit(ui, &cells).then(|| dial_plan(ui.painter(), &cells.map(rect_of), None).side)
}

/// Gli otto strumenti nel rettangolo `rect` (quello degli strumenti di `flight::layout`).
/// Se le celle non ci stanno (`gauge_cells` dà `None`) non disegna niente.
pub fn draw_gauges(ui: &mut Ui, rect: Rect, t: &Tokens, v: &GaugesView) {
    let Some(cells) = gauge_cells(box_of(rect)) else {
        return;
    };
    let dials = dials_fit(ui, &cells);
    let cells = cells.map(rect_of);
    let extra = match v.data.remaining {
        Remaining::CapacityMismatch {
            board_mah,
            profile_mah,
        } => Some(mismatch_text(board_mah, profile_mah)),
        Remaining::Percent(_) | Remaining::Unknown => None,
    };
    // La forma la decide la riga tenuta da parte; il quadrante dell'energia si
    // rimpicciolisce solo quando la riga c'è davvero.
    let plan = dials.then(|| dial_plan(ui.painter(), &cells, extra.as_deref()));
    for (i, cell) in cells.iter().enumerate() {
        let painter = ui.painter_at(*cell);
        painter.rect(
            *cell,
            CornerRadius::same(8),
            t.panel,
            Stroke::new(1.0, t.line),
            StrokeKind::Inside,
        );
        let extra = if i == ENERGY { extra.as_deref() } else { None };
        match &plan {
            Some(plan) => dial_cell(&painter, t, v, i, *cell, plan, extra),
            None => compact_cell(&painter, t, v, i, *cell, extra),
        }
    }
}

/// Una cella con il quadrante: il quadrante in alto al centro, sotto nome e fonte.
fn dial_cell(
    painter: &Painter,
    t: &Tokens,
    v: &GaugesView,
    i: usize,
    cell: Rect,
    plan: &DialPlan,
    extra: Option<&str>,
) {
    let inner = cell.shrink(CELL_PAD);
    let side = if i == ENERGY {
        plan.energy_side
    } else {
        plan.side
    };
    let sq = Rect::from_min_size(
        pos2(inner.center().x - side / 2.0, plan.tops[i]),
        vec2(side, side),
    );
    match i {
        ATTITUDE => horizon_face(painter, t, &hud_tokens(), v.data, sq),
        MOTORS => motors_face(painter, t, v, inner, sq),
        HEADING => rose(painter, t, v.data, sq),
        _ => scale_dial(painter, t, &scale_spec(painter, t, v, i, sq.width()), sq),
    }
    let x = inner.center().x;
    let mut y = sq.bottom() + DIAL_GAP;
    let name = layout(painter, NAMES[i], CAPS, t.tx2, inner.width());
    y = put(painter, name, x, y).bottom() + ROW_GAP;
    let source = layout(painter, SOURCES[i], SOURCE, t.tx3, inner.width());
    y = put(painter, source, x, y).bottom() + ROW_GAP;
    if let Some(extra) = extra {
        put(
            painter,
            layout(painter, extra, SMALL, t.tx2, inner.width()),
            x,
            y,
        );
    }
}

/// Una cella nella forma compatta: nome, valore, seconde righe, fonte (e la riga della
/// percentuale nascosta), impilati e centrati.
fn compact_cell(
    painter: &Painter,
    t: &Tokens,
    v: &GaugesView,
    i: usize,
    cell: Rect,
    extra: Option<&str>,
) {
    let inner = cell.shrink(CELL_PAD);
    let wrap = inner.width();
    let d = v.data;
    let mut rows = vec![layout(painter, NAMES[i], CAPS, t.tx2, wrap)];
    let value = |text: String, color: Color32| layout(painter, &text, READOUT, color, wrap);
    match i {
        ATTITUDE => {
            rows.extend(
                attitude_rows(attitude_deg(d)).map(|r| layout(painter, &r, NUMBER, t.tx, wrap)),
            );
        }
        MOTORS => {
            rows.extend((0..4).map(|m| {
                let range = (v.params.mot_pwm_min, v.params.mot_pwm_max);
                layout(painter, &motor_row(d.servo, range, m), NUMBER, t.tx, wrap)
            }));
        }
        SPEED => {
            rows.push(value(speed_text(d.ground_speed), t.tx));
            rows.push(layout(
                painter,
                &speed_row(d.ground_speed),
                SMALL,
                t.tx2,
                wrap,
            ));
        }
        ALT => {
            rows.push(value(alt_text(d.rel_alt), t.tx));
            rows.push(layout(painter, "m", SMALL, t.tx2, wrap));
        }
        HEADING => rows.push(value(heading_text(d.heading_deg), t.tx)),
        VARIO => {
            rows.push(value(climb_text(d.climb), t.tx));
            rows.push(layout(painter, "m/s", SMALL, t.tx2, wrap));
        }
        CURRENT => rows.push(value(with_unit(d.current_a.map(f64::from), 1, "A"), t.tx)),
        _ => {
            let word = volt_word(t, volt_level(d.volt, v.params));
            let color = word.map_or(t.tx, |(_, c)| c);
            rows.push(value(volt_text(d.volt), color));
            if let Some((word, color)) = word {
                rows.push(layout(painter, word, CAPS, color, wrap));
            }
            rows.push(layout(
                painter,
                &charge_row(d.remaining),
                SMALL,
                t.tx2,
                wrap,
            ));
            rows.push(layout(
                painter,
                &used_row(d.consumed_mah),
                SMALL,
                t.tx2,
                wrap,
            ));
        }
    }
    let values = rows.len();
    rows.push(layout(painter, SOURCES[i], SOURCE, t.tx3, wrap));
    if let Some(extra) = extra {
        rows.push(layout(painter, extra, SMALL, t.tx2, wrap));
    }
    let total = |rows: &[Arc<Galley>]| {
        rows.iter().map(|g| g.size().y).sum::<f32>() + ROW_GAP * (rows.len() - 1) as f32
    };
    // Una cella bassa (gli strumenti da 216 px) usa anche il suo margine. Da 216 px
    // (`GAUGES_MIN` del core) tutte le righe ci stanno, fonte compresa: la prova
    // `low_gauges_keep_every_text_inside_its_cell` lo controlla. Solo con un
    // rettangolo più basso di quello che la pagina disegna (mai in pagina) le righe
    // dopo i valori, dal fondo, restano fuori, perché nessun testo esca dalla cella.
    while total(&rows) > cell.height() && rows.len() > values {
        rows.pop();
    }
    let room = if total(&rows) > inner.height() {
        cell
    } else {
        inner
    };
    let mut y = room.center().y - total(&rows) / 2.0;
    for g in rows {
        y = put(painter, g, inner.center().x, y).bottom() + ROW_GAP;
    }
}

// ---------------------------------------------------------------- quadranti a scala

/// Come si passa da un valore all'angolo sullo schermo.
#[derive(Clone, Copy)]
enum Sweep {
    /// 270° da `min` a `max` (`dial_angle`).
    Arc,
    /// Zero a sinistra, ±`VARIO_SPAN` (`vario_angle`).
    Vario,
}

/// Una riga sotto il mozzo.
enum Row {
    Text(Arc<Galley>),
    /// Il valore nella finestrella della quota.
    Window(Arc<Galley>),
}

impl Row {
    fn height(&self) -> f32 {
        match self {
            Row::Text(g) => g.size().y,
            Row::Window(g) => g.size().y.max(WINDOW[1]),
        }
    }
}

/// Un quadrante con una scala numerica: velocità, quota, variometro, energia, corrente.
struct ScaleSpec {
    sweep: Sweep,
    min: f64,
    max: f64,
    major: f64,
    /// Cifre decimali e segno dei numeri della scala.
    decimals: usize,
    signed: bool,
    /// Il valore della lancetta: `None` è nessuna lancetta.
    value: Option<f64>,
    /// Le zone colorate della corona, da un valore all'altro.
    zones: Vec<(f64, f64, Color32)>,
    /// La tacca tratteggiata del massimo di Loiter.
    loiter: Option<f64>,
    /// Le scritte sopra il mozzo, dal basso in su.
    above: Vec<Arc<Galley>>,
    /// Le righe sotto il mozzo, dall'alto in giù.
    below: Vec<Row>,
}

impl ScaleSpec {
    fn angle(&self, v: f64) -> Option<f32> {
        match self.sweep {
            Sweep::Arc => dial_angle(v, self.min, self.max),
            Sweep::Vario => vario_angle(v),
        }
    }
}

/// Le tacche di una scala: i multipli di un quinto del passo maggiore, contati da 0,
/// dentro la scala (gli estremi sono i capi del quadrante, non tacche); `true` le maggiori.
fn ticks(min: f64, max: f64, major: f64) -> Vec<(f64, bool)> {
    let minor = major / MINOR_PER_MAJOR as f64;
    let first = (min / minor - 1e-6).ceil() as i64;
    let last = (max / minor + 1e-6).floor() as i64;
    (first..=last)
        .map(|k| (k as f64 * minor, k.rem_euclid(MINOR_PER_MAJOR) == 0))
        .collect()
}

/// Il quadrante di uno strumento a scala (`SPEED`, `ALT`, `VARIO`, `ENERGY`, `CURRENT`),
/// con le sue scritte impaginate larghe al più `wrap`.
fn scale_spec(painter: &Painter, t: &Tokens, v: &GaugesView, i: usize, wrap: f32) -> ScaleSpec {
    let d = v.data;
    let p = v.params;
    let small = |text: &str, color| layout(painter, text, SMALL, color, wrap);
    let value = |text: &str, color| layout(painter, text, READOUT, color, wrap);
    let base = |sweep, min, max, major, decimals, value: Option<f32>| ScaleSpec {
        sweep,
        min,
        max,
        major,
        decimals,
        signed: false,
        value: value.map(f64::from).filter(|v| !v.is_nan()),
        zones: Vec::new(),
        loiter: None,
        above: Vec::new(),
        below: Vec::new(),
    };
    match i {
        SPEED => {
            let mut s = base(Sweep::Arc, 0.0, SPEED_MAX, SPEED_MAJOR, 0, d.ground_speed);
            s.loiter = p.loiter_speed_ms.map(f64::from);
            if let Some(l) = s.loiter {
                s.above
                    .push(small(&format!("max Loiter {}", num(Some(l), 1)), t.tx2));
            }
            s.below
                .push(Row::Text(value(&speed_text(d.ground_speed), t.tx)));
            s.below
                .push(Row::Text(small(&speed_row(d.ground_speed), t.tx2)));
            s
        }
        ALT => {
            let mut s = base(Sweep::Arc, 0.0, v.alt.full_scale, v.alt.major, 0, d.rel_alt);
            s.above.push(small("scala automatica", t.tx2));
            s.below.push(Row::Window(value(&alt_text(d.rel_alt), t.tx)));
            s.below.push(Row::Text(small(&range_row(&v.alt), t.tx2)));
            s
        }
        VARIO => {
            let mut s = base(
                Sweep::Vario,
                -VARIO_SPAN,
                VARIO_SPAN,
                VARIO_MAJOR,
                0,
                d.climb,
            );
            s.signed = true;
            s.above.push(layout(painter, "SALE", CAPS, t.tx2, wrap));
            s.below.push(Row::Text(value(&climb_text(d.climb), t.tx)));
            s.below.push(Row::Text(small("m/s", t.tx2)));
            s.below
                .push(Row::Text(layout(painter, "SCENDE", CAPS, t.tx2, wrap)));
            s
        }
        CURRENT => {
            let mut s = base(Sweep::Arc, 0.0, AMP_MAX, AMP_MAJOR, 0, d.current_a);
            s.below.push(Row::Text(value(&amp_text(d.current_a), t.tx)));
            s.below.push(Row::Text(small("A", t.tx2)));
            s
        }
        _ => {
            let mut s = base(Sweep::Arc, VOLT_MIN, VOLT_MAX, VOLT_MAJOR, 1, d.volt);
            if let Some(low) = p.batt_low_volt.map(f64::from).filter(|l| *l > VOLT_MIN) {
                s.zones.push((VOLT_MIN, low.min(VOLT_MAX), t.warn));
            }
            if let Some(crt) = p.batt_crt_volt.map(f64::from).filter(|c| *c > VOLT_MIN) {
                s.zones.push((VOLT_MIN, crt.min(VOLT_MAX), t.bad));
            }
            let word = volt_word(t, volt_level(d.volt, p));
            s.above.push(small(&used_row(d.consumed_mah), t.tx2));
            if let Some((word, color)) = word {
                s.above.push(layout(painter, word, CAPS, color, wrap));
            }
            let color = word.map_or(t.tx, |(_, c)| c);
            s.below.push(Row::Text(value(&volt_text(d.volt), color)));
            s.below
                .push(Row::Text(small(&charge_row(d.remaining), t.tx2)));
            s
        }
    }
}

/// Il punto a `radius` dal centro, all'angolo `deg` sullo schermo (0° a destra, orario).
fn at(c: Pos2, radius: f32, deg: f32) -> Pos2 {
    let a = deg.to_radians();
    c + radius * vec2(a.cos(), a.sin())
}

/// Il fondo di un quadrante (`*-inset`, cornice 3 px `*-line-strong`), il centro e il
/// raggio della corona. Il centro sale quando le righe sotto il mozzo (`below`) non ci
/// starebbero nella metà bassa.
fn face(painter: &Painter, t: &Tokens, sq: Rect, below: f32) -> (Pos2, f32) {
    painter.rect(
        sq,
        CornerRadius::same(FACE_RADIUS),
        t.inset,
        Stroke::new(FRAME, t.line2),
        StrokeKind::Inside,
    );
    let half = sq.width() / 2.0;
    let room = half - FRAME - 1.0;
    let c = sq.center() - vec2(0.0, (below - room).max(0.0));
    let r = (half - FRAME - RING_PAD)
        .min(c.y - sq.top() - FRAME - RING_PAD)
        .max(1.0);
    (c, r)
}

/// Le lunghezze delle tacche maggiori e minori per una corona di raggio `r`.
fn tick_lengths(r: f32) -> (f32, f32) {
    let major = (0.13 * r).max(4.0);
    (major, 0.6 * major)
}

/// Un arco della corona fatto di segmenti, da `a0` a `a1` gradi.
fn arc(painter: &Painter, c: Pos2, radius: f32, a0: f32, a1: f32, stroke: Stroke) {
    let steps = ((a1 - a0).abs() / 6.0).ceil().max(1.0) as usize;
    let p = |k: usize| at(c, radius, a0 + (a1 - a0) * k as f32 / steps as f32);
    for k in 0..steps {
        painter.line_segment([p(k), p(k + 1)], stroke);
    }
}

/// Quanto il segno del fondo corsa può arretrare dal capo della scala, in gradi.
const MARK_BACK_MAX: f32 = 120.0;
/// Quanto il segno può andare oltre il capo, dove arretrando non trova posto: meno della metà
/// dei 36° fuori dalla scala del variometro, così non arriva all'altro capo.
const MARK_AHEAD_MAX: f32 = 16.0;

/// Il segno del fondo corsa: un triangolo pieno fuori dalla corona, con la punta verso
/// il capo `deg` della scala, che punta oltre la scala nel verso `dir` (+1 orario, −1
/// antiorario). Sta al capo; dove una scritta lo coprirebbe (un quadrante piccolo con
/// un valore largo) arretra lungo la corona, sempre fuori dalla corona, finché è libero, e se
/// arretrando non si libera va un poco oltre il capo.
fn stop_mark(
    painter: &Painter,
    t: &Tokens,
    c: Pos2,
    r: f32,
    (deg, dir): (f32, f32),
    texts: &[Rect],
) -> Rect {
    let mid = r + RING_PAD / 2.0 + 0.5;
    let half = MARK / 2.0;
    let step = (half / mid).to_degrees();
    let shape = |back: f32| {
        let end = deg - dir * back;
        [
            at(c, mid, end + dir * step * 0.6),
            at(c, mid - half, end - dir * step * 1.2),
            at(c, mid + half, end - dir * step * 1.2),
        ]
    };
    let free = |points: &[Pos2; 3]| {
        let rect = Rect::from_points(points);
        texts.iter().all(|t| !t.expand(1.0).intersects(rect))
    };
    let mut back = 0.0;
    let mut points = shape(back);
    while !free(&points) && back < MARK_BACK_MAX {
        back += 2.0;
        points = shape(back);
    }
    // Se arretrando non si libera (un quadrante piccolo con le righe del variometro che
    // scendono fino al capo), va oltre il capo, nel tratto della corona fuori dalla scala.
    let mut ahead = 0.0;
    while !free(&points) && ahead < MARK_AHEAD_MAX {
        ahead += 2.0;
        points = shape(-ahead);
    }
    fill_polygon(painter, points.to_vec(), t.tx);
    Rect::from_points(&points)
}

/// Il quadrante di uno strumento a scala con le sue scritte.
fn scale_dial(painter: &Painter, t: &Tokens, s: &ScaleSpec, sq: Rect) {
    let rows = s.below.len() as f32;
    let below = HUB
        + HUB_GAP
        + s.below.iter().map(Row::height).sum::<f32>()
        + ROW_GAP * (rows - 1.0).max(0.0);
    let (c, r) = face(painter, t, sq, below);
    let (major_len, minor_len) = tick_lengths(r);
    for &(from, to, color) in &s.zones {
        if let (Some(a0), Some(a1)) = (s.angle(from), s.angle(to)) {
            arc(
                painter,
                c,
                r - ZONE_W / 2.0,
                a0,
                a1,
                Stroke::new(ZONE_W, color),
            );
        }
    }
    let marks = ticks(s.min, s.max, s.major);
    for &(value, major) in &marks {
        if let Some(a) = s.angle(value) {
            let (len, stroke) = if major {
                (major_len, Stroke::new(MAJOR_W, t.tx2))
            } else {
                (minor_len, Stroke::new(1.0, t.tx3))
            };
            painter.line_segment([at(c, r, a), at(c, r - len, a)], stroke);
        }
    }
    // Oltre la scala nessuna tacca (la scritta col numero vero resta sopra il mozzo).
    if let Some(a) = s.loiter.filter(|&l| l <= s.max).and_then(|l| s.angle(l)) {
        let tick = [at(c, r, a), at(c, r - 2.2 * major_len, a)];
        painter.extend(Shape::dashed_line(
            &tick,
            Stroke::new(LOITER_W, t.acc),
            3.0,
            3.0,
        ));
    }

    // Dove vanno le scritte: sotto il mozzo dall'alto in giù, sopra dal basso in su.
    let mut obstacles = vec![Rect::from_center_size(c, vec2(2.0 * HUB, 2.0 * HUB))];
    let mut texts: Vec<(Arc<Galley>, f32, f32)> = Vec::new();
    let mut windows: Vec<Rect> = Vec::new();
    let mut y = c.y + HUB + HUB_GAP;
    for row in &s.below {
        match row {
            Row::Text(g) => {
                texts.push((g.clone(), c.x, y));
                y = placed(g, c.x, y).bottom() + ROW_GAP;
            }
            Row::Window(g) => {
                let size = vec2(WINDOW[0].max(g.size().x + 8.0), row.height());
                let win = Rect::from_min_size(pos2(c.x - size.x / 2.0, y), size);
                windows.push(win);
                texts.push((g.clone(), c.x, win.center().y - g.size().y / 2.0));
                y = win.bottom() + ROW_GAP;
            }
        }
    }
    let mut y = c.y - HUB - HUB_GAP;
    for g in &s.above {
        let top = y - g.size().y;
        texts.push((g.clone(), c.x, top));
        y = top - ROW_GAP;
    }
    obstacles.extend(windows.iter().copied());
    obstacles.extend(
        texts
            .iter()
            .map(|(g, x, top)| placed(g, *x, *top).expand(1.0)),
    );

    // Oltre la scala la lancetta sta a fondo corsa e il segno lo dice.
    let needle = s.value.and_then(|v| s.angle(v).map(|a| (v, a)));
    if let Some((v, _)) = needle {
        let end = if v > s.max {
            Some((s.max, 1.0))
        } else if v < s.min {
            Some((s.min, -1.0))
        } else {
            None
        };
        if let Some((a, dir)) = end.and_then(|(e, dir)| s.angle(e).map(|a| (a, dir))) {
            obstacles.push(stop_mark(painter, t, c, r, (a, dir), &obstacles));
        }
    }

    // I numeri della scala sulle maggiori: prima i due capi, poi gli altri.
    let majors: Vec<f64> = marks.iter().filter(|m| m.1).map(|m| m.0).collect();
    let mut order: Vec<f64> = Vec::with_capacity(majors.len());
    order.extend(majors.first().copied());
    order.extend(majors.last().copied().filter(|_| majors.len() > 1));
    order.extend(
        majors
            .iter()
            .copied()
            .skip(1)
            .take(majors.len().saturating_sub(2)),
    );
    let labels = order
        .into_iter()
        .filter_map(|value| {
            let text = if s.signed {
                signed(Some(value), s.decimals)
            } else {
                num(Some(value), s.decimals)
            };
            s.angle(value)
                .map(|a| (layout(painter, &text, SCALE, t.tx2, sq.width()), a))
        })
        .collect();
    let bounds = sq.shrink(FRAME);
    place_labels(
        painter,
        labels,
        c,
        r - major_len - 2.0,
        bounds,
        &mut obstacles,
    );

    for win in &windows {
        painter.rect(
            *win,
            CornerRadius::same(4),
            t.panel,
            Stroke::new(1.0, t.line2),
            StrokeKind::Inside,
        );
    }
    for (g, x, top) in texts {
        let rect = placed(&g, x, top);
        if !windows.iter().any(|w| w.contains_rect(rect)) {
            painter.rect_filled(rect.expand(1.0), CornerRadius::same(2), t.inset);
        }
        put(painter, g, x, top);
    }
    if let Some((_, a)) = needle {
        painter.line_segment(
            [c, at(c, r - 0.5 * major_len, a)],
            Stroke::new(NEEDLE_W, t.tx),
        );
        painter.circle_filled(c, HUB, t.tx);
    }
}

/// Mette i numeri della scala che non toccano niente: ogni numero, nell'ordine
/// `labels`, al suo angolo dentro le tacche, se non tocca gli `obstacles` né un
/// numero già messo e sta dentro `bounds`.
fn place_labels(
    painter: &Painter,
    labels: Vec<(Arc<Galley>, f32)>,
    c: Pos2,
    inner: f32,
    bounds: Rect,
    obstacles: &mut Vec<Rect>,
) {
    for (g, deg) in labels {
        let a = deg.to_radians();
        let size = g.size();
        // Il centro del numero sta a mezza misura (nella direzione del raggio) dentro le tacche.
        let reach = a.cos().abs() * size.x / 2.0 + a.sin().abs() * size.y / 2.0;
        let center = at(c, inner - reach, deg);
        let top = center.y - size.y / 2.0;
        let rect = placed(&g, center.x, top);
        let free = obstacles.iter().all(|o| !o.expand(1.0).intersects(rect));
        if free && bounds.contains_rect(rect) {
            obstacles.push(put(painter, g, center.x, top));
        }
    }
}

// ---------------------------------------------------------------- rosa

/// La rosa della rotta: gira con la prua, indice fisso in alto, il drone al centro,
/// l'indice magenta di casa. Senza prua la rosa sta con il nord in alto, senza indice,
/// senza drone e senza casa: nessun verso disegnato senza dato.
fn rose(painter: &Painter, t: &Tokens, d: &FlightData, sq: Rect) {
    let heading = d.heading_deg.filter(|h| h.is_finite());
    let value = layout(painter, &heading_text(heading), READOUT, t.tx, sq.width());
    let (c, r) = face(painter, t, sq, DRONE + HUB_GAP + value.size().y);
    let (major_len, minor_len) = tick_lengths(r);
    let turn = heading.unwrap_or(0.0);
    // Il rilevamento `b` (0 = nord) sullo schermo: in alto la prua.
    let screen = |b: f32| b - turn - 90.0;
    for k in 0..36 {
        let a = screen(k as f32 * 10.0);
        let (len, stroke) = if k % 3 == 0 {
            (major_len, Stroke::new(MAJOR_W, t.tx2))
        } else {
            (minor_len, Stroke::new(1.0, t.tx3))
        };
        painter.line_segment([at(c, r, a), at(c, r - len, a)], stroke);
    }
    let top = c.y + DRONE + HUB_GAP;
    let readout = placed(&value, c.x, top);
    let mut obstacles = vec![readout.expand(1.0)];
    if heading.is_some() {
        // Il drone al centro, con il muso in alto, e l'indice fisso sopra la rosa.
        let nose = [
            pos2(c.x, c.y - DRONE),
            pos2(c.x + 0.7 * DRONE, c.y + DRONE),
            pos2(c.x - 0.7 * DRONE, c.y + DRONE),
        ];
        fill_polygon(painter, nose.to_vec(), t.tx);
        obstacles.push(Rect::from_points(&nose));
        obstacles.push(index(painter, c, r, 270.0, t.tx));
        if let Some(home) = d.home_bearing_deg.filter(|b| b.is_finite()) {
            obstacles.push(index(painter, c, r, screen(home), t.tgt));
        }
    }
    // N, E, S, O e le decine (3 = 30°), prima i punti cardinali.
    let mut labels = Vec::with_capacity(12);
    for k in (0..12)
        .filter(|k| k % 3 == 0)
        .chain((0..12).filter(|k| k % 3 != 0))
    {
        let text = cardinal(k * 30).map_or_else(|| (k * 3).to_string(), str::to_string);
        let (style, color) = if k % 3 == 0 {
            (CAPS, t.tx)
        } else {
            (SCALE, t.tx2)
        };
        let g = layout(painter, &text, style, color, sq.width());
        labels.push((g, screen(k as f32 * 30.0)));
    }
    let bounds = sq.shrink(FRAME);
    place_labels(
        painter,
        labels,
        c,
        r - major_len - 2.0,
        bounds,
        &mut obstacles,
    );
    painter.rect_filled(readout.expand(1.0), CornerRadius::same(2), t.inset);
    put(painter, value, c.x, top);
}

/// La mezza altezza del drone al centro della rosa.
const DRONE: f32 = 7.0;

/// Un indice della rosa: un triangolo pieno fra la corona e la cornice, all'angolo
/// `deg`, che punta verso il centro.
fn index(painter: &Painter, c: Pos2, r: f32, deg: f32, color: Color32) -> Rect {
    let base = r + RING_PAD - 1.0;
    let half = (MARK / 2.0 / base).to_degrees();
    let tip = at(c, r + 0.5, deg);
    let a = at(c, base, deg - half);
    let b = at(c, base, deg + half);
    fill_polygon(painter, vec![tip, a, b], color);
    Rect::from_points(&[tip, a, b])
}

// ---------------------------------------------------------------- orizzonte

/// L'Orizzonte, lo strumento classico dell'assetto: dentro la corona la sfera cielo/terra
/// (`*-sky`, `*-ground`, gli stessi colori dello sfondo dell'HUD) che ruota col rollio e
/// trasla col beccheggio, con la linea dell'orizzonte e le linee a ±10° e ±20°; sulla
/// corona le tacche fisse del rollio (10, 20, 30, 45, 60° per parte) e l'indice fisso
/// dello zero in alto; sulla sfera l'indice del rollio, che punta il cielo; al centro il
/// simbolo fisso dell'aereo. Simboli con l'inchiostro dell'HUD (`HudTokens`), che si legge
/// sul cielo e sulla terra dei due temi. Senza un assetto fresco (`attitude_deg`) niente
/// sfera, niente indice e niente aereo: il quadrante con le sue tacche e «—».
fn horizon_face(painter: &Painter, t: &Tokens, hud: &HudTokens, d: &FlightData, sq: Rect) {
    let (c, r) = face(painter, t, sq, 0.0);
    // Le tacche fisse sulla corona, fra la sfera e la cornice, e l'indice dello zero.
    let (major_len, minor_len) = (RING_PAD - 2.0, (RING_PAD - 2.0) / 2.0);
    for (deg, major) in ROLL_MARKS {
        let (len, stroke) = if major {
            (major_len, Stroke::new(MAJOR_W, t.tx2))
        } else {
            (minor_len, Stroke::new(1.0, t.tx3))
        };
        for a in [270.0 - deg, 270.0 + deg] {
            painter.line_segment([at(c, r + 1.0, a), at(c, r + 1.0 + len, a)], stroke);
        }
    }
    index(painter, c, r, 270.0, t.tx);
    let Some((roll, pitch)) = attitude_deg(d) else {
        let value = layout(painter, MISSING, READOUT, t.tx, sq.width());
        let top = c.y - value.size().y / 2.0;
        put(painter, value, c.x, top);
        return;
    };
    // La sfera: il cielo pieno, poi il segmento della terra. La terra sono i punti `q` con
    // (q − c) · giù ≥ beccheggio × px/grado: col rollio a destra il capo destro
    // dell'orizzonte sale (come nell'HUD), col muso in su l'orizzonte scende.
    let px_per_deg = r / PITCH_SPAN;
    let rad = roll.to_radians();
    let along = vec2(rad.cos(), -rad.sin());
    let down = vec2(rad.sin(), rad.cos());
    let down_deg = 90.0 - roll;
    let offset = pitch * px_per_deg;
    painter.circle_filled(c, r, t.sky);
    if offset <= -r {
        painter.circle_filled(c, r, t.ground);
    } else if offset < r {
        // Il segmento della terra: l'arco di ±`half` gradi attorno a «giù», chiuso dalla corda.
        let half = (offset / r).acos().to_degrees();
        let steps = (2.0 * half / 5.0).ceil().max(2.0) as usize;
        let arc: Vec<Pos2> = (0..=steps)
            .map(|k| at(c, r, down_deg - half + 2.0 * half * k as f32 / steps as f32))
            .collect();
        let chord = [arc[0], arc[steps]];
        fill_polygon(painter, arc, t.ground);
        painter.line_segment(chord, Stroke::new(HORIZON_W, hud.ink));
    }
    // Le linee di beccheggio, parallele all'orizzonte, tagliate dentro la sfera.
    for (deg, reach) in LADDER {
        let e = (pitch - deg) * px_per_deg;
        if e.abs() >= r {
            continue;
        }
        let half = (reach * r).min((r * r - e * e).sqrt() - 2.0);
        if half > 2.0 {
            let m = c + down * e;
            painter.line_segment(
                [m - along * half, m + along * half],
                Stroke::new(LADDER_W, hud.ink),
            );
        }
    }
    // L'indice del rollio sulla sfera: punta il cielo, a 270° − rollio sullo schermo.
    let a = 270.0 - roll;
    let spread = (MARK / 2.0 / r).to_degrees();
    fill_polygon(
        painter,
        vec![
            at(c, r - 0.5, a),
            at(c, r - 0.5 - MARK, a - spread),
            at(c, r - 0.5 - MARK, a + spread),
        ],
        hud.ink,
    );
    // Il simbolo fisso dell'aereo: le due ali e il punto, con il contorno dell'HUD.
    let (from, to) = (WING.0 * r, WING.1 * r);
    let wings = [
        [c - vec2(to, 0.0), c - vec2(from, 0.0)],
        [c + vec2(from, 0.0), c + vec2(to, 0.0)],
    ];
    for w in wings {
        painter.line_segment(w, Stroke::new(AIRCRAFT_W + AIRCRAFT_HALO, hud.halo));
    }
    for w in wings {
        painter.line_segment(w, Stroke::new(AIRCRAFT_W, hud.ink));
    }
    painter.circle_filled(c, (AIRCRAFT_W + AIRCRAFT_HALO) / 2.0, hud.halo);
    painter.circle_filled(c, AIRCRAFT_W / 2.0, hud.ink);
}

// ---------------------------------------------------------------- motori

/// Il comando dei motori: i quattro motori in croce come sul Quad X, «AVANTI» in alto;
/// per ognuno nome e lettera, µs e percentuale, e la barra fra `MOT_PWM_MIN` e
/// `MOT_PWM_MAX`.
fn motors_face(painter: &Painter, t: &Tokens, v: &GaugesView, cell: Rect, sq: Rect) {
    let wrap = cell.width();
    let servo = v.data.servo;
    let range = (v.params.mot_pwm_min, v.params.mot_pwm_max);
    let names: Vec<_> = (0..4)
        .map(|m| layout(painter, &motor_name(m), SMALL, t.tx2, wrap))
        .collect();
    let values: Vec<_> = (0..4)
        .map(|m| {
            let us = motor_us(servo, m).map_or_else(|| MISSING.to_string(), |us| us.to_string());
            layout(painter, &us, NUMBER, t.tx, wrap)
        })
        .collect();
    let pcts: Vec<_> = (0..4)
        .map(|m| layout(painter, &motor_pct(servo, range, m), SMALL, t.tx2, wrap))
        .collect();
    let ahead = layout(painter, "AVANTI", CAPS, t.tx2, wrap);
    let block_w = names
        .iter()
        .chain(&values)
        .chain(&pcts)
        .map(|g| g.size().x)
        .fold(0.0, f32::max);
    let name_h = names.iter().map(|g| g.size().y).fold(0.0, f32::max);
    let value_h = values.iter().map(|g| g.size().y).fold(0.0, f32::max);
    let pct_h = pcts.iter().map(|g| g.size().y).fold(0.0, f32::max);
    let pad = FRAME + 3.0;
    // Il quadrante è quadrato quando ci sta; altrimenti si allarga nella cella quanto
    // serve perché «AVANTI» stia fra i due motori davanti. Dove neanche la cella basta
    // (le celle strette della griglia 4 + 4) «AVANTI» va su una riga sua, sopra i due
    // motori davanti.
    let need = 2.0 * (block_w + BAR_GAP + BAR_W + pad + 6.0) + ahead.size().x;
    let w = need.max(sq.width()).min(cell.width());
    let front_top = if need <= w {
        0.0
    } else {
        ahead.size().y + ROW_GAP
    };
    // La percentuale va sotto i µs quando i due motori di un lato ci stanno con lei;
    // nei quadranti più bassi la dice la barra.
    let with_pct = name_h + value_h + pct_h;
    let show_pct = front_top + 2.0 * with_pct + ROW_GAP <= sq.height() - 2.0 * pad;
    let block_h = if show_pct { with_pct } else { name_h + value_h };
    let face_rect = Rect::from_center_size(sq.center(), vec2(w, sq.height()));
    painter.rect(
        face_rect,
        CornerRadius::same(FACE_RADIUS),
        t.inset,
        Stroke::new(FRAME, t.line2),
        StrokeKind::Inside,
    );
    let inner = face_rect.shrink(pad);
    let c = face_rect.center();
    put(painter, ahead, c.x, inner.top());
    for (m, ((name, value), pct)) in names.into_iter().zip(values).zip(pcts).enumerate() {
        let (_, _, front, right) = QUAD[m];
        let (bar_x, text_x) = if right {
            (
                inner.right() - BAR_W,
                inner.right() - BAR_W - BAR_GAP - block_w,
            )
        } else {
            (inner.left(), inner.left() + BAR_W + BAR_GAP)
        };
        let y = if front {
            inner.top() + front_top
        } else {
            inner.bottom() - block_h
        };
        let block = Rect::from_min_size(pos2(text_x, y), vec2(block_w, block_h));
        // Il braccio del Quad X dal centro verso il motore, fino a 3 px dal blocco.
        let corner = pos2(
            if right { block.left() } else { block.right() },
            if front { block.bottom() } else { block.top() },
        );
        let arm = corner - c;
        if arm.length() > 3.0 {
            painter.line_segment(
                [c, corner - arm.normalized() * 3.0],
                Stroke::new(1.5, t.line2),
            );
        }
        put(painter, name, block.center().x, y);
        put(painter, value, block.center().x, y + name_h);
        if show_pct {
            put(painter, pct, block.center().x, y + name_h + value_h);
        }
        let fraction = motor_us(servo, m).and_then(|us| motor_fraction(us, range.0, range.1));
        if let Some(f) = fraction {
            let track = Rect::from_min_size(pos2(bar_x, y), vec2(BAR_W, block_h));
            painter.rect_filled(track, CornerRadius::same(1), t.line);
            let fill = Rect::from_min_max(
                pos2(track.left(), track.bottom() - f * track.height()),
                track.max,
            );
            painter.rect_filled(fill, CornerRadius::same(1), t.tx2);
        }
    }
}

#[cfg(test)]
mod tests {
    use std::time::Instant;

    use eframe::egui::epaint::{ClippedShape, ColorMode, PathShape, RectShape};
    use eframe::egui::{self, Context};
    use gc_core::flight::gauges::{nice_step, AltScale};
    use gc_core::flight::view::{flight_data, LinkPhase};
    use gc_core::link::LinkStats;
    use gc_core::vehicle::{Attitude, Vehicle};

    use super::*;
    use crate::testkit::{self, Shot, SCALES};
    use crate::theme::{tokens, ThemeKind};

    /// Il rettangolo degli strumenti con celle di `w` × `h`.
    fn gauges_for(w: f32, h: f32) -> Rect {
        let n = GAUGE_COLS as f32;
        Rect::from_min_size(
            pos2(10.0, 10.0),
            vec2(n * w + (n - 1.0) * GAUGE_GAP, 2.0 * h + GAUGE_GAP),
        )
    }

    /// Gli strumenti larghi quanto la colonna più stretta (celle 129 × 210 con i quadranti e
    /// 129 × 146 nella forma compatta).
    fn start() -> Rect {
        Rect::from_min_size(pos2(10.0, 10.0), vec2(540.0, 428.25))
    }
    fn smallest() -> Rect {
        Rect::from_min_size(pos2(10.0, 10.0), vec2(540.0, 300.0))
    }

    /// Nessun dato: la fotografia da non collegati.
    fn empty() -> FlightData {
        flight_data(
            &LinkStats::default(),
            &Vehicle::default(),
            &FlightParams::default(),
            None,
            Instant::now(),
        )
    }

    /// Collegati, ogni strumento con il suo valore.
    fn full() -> FlightData {
        let mut d = empty();
        d.link = LinkPhase::Connected;
        d.ground_speed = Some(5.2);
        d.rel_alt = Some(12.3);
        d.heading_deg = Some(33.0);
        d.home_bearing_deg = Some(120.0);
        d.climb = Some(1.2);
        d.volt = Some(11.84);
        d.current_a = Some(16.1);
        d.consumed_mah = Some(1234.0);
        d.remaining = Remaining::Percent(87);
        d.servo = Some([1525, 1530, 1510, 1520]);
        d.attitude = fresh(12.0, -3.0);
        d
    }

    /// Un assetto fresco con rollio e beccheggio in gradi.
    fn fresh(roll: f32, pitch: f32) -> Att {
        let a = Attitude {
            roll: roll.to_radians(),
            pitch: pitch.to_radians(),
            yaw: 0.6,
        };
        Att::Fresh {
            newest: a,
            drawn: a,
        }
    }

    /// I valori più larghi che gli strumenti possono dover scrivere, tutti oltre la scala.
    fn widest() -> FlightData {
        let mut d = full();
        d.ground_speed = Some(888.8);
        d.rel_alt = Some(-8888.8);
        d.heading_deg = Some(359.9);
        d.climb = Some(-88.8);
        d.volt = Some(88.88);
        d.current_a = Some(-888.8);
        d.consumed_mah = Some(88_888.0);
        d.remaining = Remaining::CapacityMismatch {
            board_mah: 88_888.0,
            profile_mah: 88_888.0,
        };
        d.servo = Some([u16::MAX; 4]);
        // «rollio −180°», «beccheggio −90°»: la sfera tutta terra.
        d.attitude = fresh(-179.6, -89.6);
        d
    }

    /// Le soglie lette dalla scheda.
    fn read() -> FlightParams {
        FlightParams {
            battery_read: true,
            batt_low_volt: Some(10.5),
            batt_crt_volt: Some(10.0),
            batt_capacity: Some(5000.0),
            fs_ekf_thresh: Some(0.8),
            loiter_speed_ms: Some(12.5),
            mot_pwm_min: Some(1000.0),
            mot_pwm_max: Some(2000.0),
        }
    }

    fn dial20() -> AltDial {
        AltScale::new().update(12.3)
    }

    /// Un disegno degli strumenti: le regole di testkit, le forme una per una e le celle.
    struct Drawing {
        shot: Shot,
        shapes: Vec<Shape>,
        cells: [Rect; GAUGE_COUNT],
    }

    fn flat(shape: &Shape, out: &mut Vec<Shape>) {
        match shape {
            Shape::Vec(v) => v.iter().for_each(|s| flat(s, out)),
            other => out.push(other.clone()),
        }
    }

    fn paint(ctx: &Context, kind: ThemeKind, rect: Rect, v: &GaugesView) -> Drawing {
        let t = tokens(kind);
        let ppp = testkit::ppp(ctx);
        let mut input = egui::RawInput {
            screen_rect: Some(Rect::from_min_size(Pos2::ZERO, vec2(1400.0, 1000.0))),
            ..Default::default()
        };
        input
            .viewports
            .entry(egui::ViewportId::ROOT)
            .or_default()
            .native_pixels_per_point = Some(ppp);
        let mut output = ctx.run_ui(input, |ui| draw_gauges(ui, rect, &t, v));
        output.textures_delta.clear();
        let found = testkit::shapes(&output.shapes);
        let mut shapes = Vec::new();
        for ClippedShape { shape, .. } in &output.shapes {
            flat(shape, &mut shapes);
        }
        let cells =
            gauge_cells(box_of(rect)).map_or([Rect::NOTHING; GAUGE_COUNT], |c| c.map(rect_of));
        Drawing {
            shot: Shot {
                texts: found.texts,
                frames: found.frames,
                lines: found.lines,
                icons: found.icons,
                open: found.open,
                area: rect,
                height: rect.height(),
            },
            shapes,
            cells,
        }
    }

    fn draw(rect: Rect, data: &FlightData, params: &FlightParams) -> Drawing {
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let v = GaugesView {
            data,
            params,
            alt: dial20(),
        };
        paint(&ctx, ThemeKind::Dark, rect, &v)
    }

    fn squeeze(s: &str) -> String {
        s.split_whitespace().collect()
    }

    /// Il riquadro di un indice, comunque ruotato, sta sotto; quello del drone sopra.
    const INDEX_AREA: f32 = 100.0;

    impl Drawing {
        /// I testi dentro la cella `i`.
        fn texts_in(&self, i: usize) -> Vec<&testkit::Drawn> {
            self.shot
                .texts
                .iter()
                .filter(|d| self.cells[i].contains_rect(d.rect))
                .collect()
        }

        fn has(&self, i: usize, what: &str) -> bool {
            self.texts_in(i)
                .iter()
                .any(|d| squeeze(&d.text) == squeeze(what))
        }

        fn find(&self, i: usize, what: &str) -> Rect {
            self.texts_in(i)
                .iter()
                .find(|d| squeeze(&d.text) == squeeze(what))
                .map(|d| d.rect)
                .unwrap_or_else(|| panic!("manca \"{what}\": {:?}", self.texts(i)))
        }

        fn texts(&self, i: usize) -> Vec<String> {
            self.texts_in(i).iter().map(|d| d.text.clone()).collect()
        }

        /// I segmenti larghi `width` nella cella `i`, di colore `color` se dato.
        fn segments(&self, i: usize, width: f32, color: Option<Color32>) -> Vec<[Pos2; 2]> {
            self.shapes
                .iter()
                .filter_map(|s| match s {
                    Shape::LineSegment { points, stroke }
                        if stroke.width == width
                            && color.is_none_or(|c| stroke.color == c)
                            && self.cells[i].contains(points[0]) =>
                    {
                        Some(*points)
                    }
                    _ => None,
                })
                .collect()
        }

        /// Le lancette della cella `i`: centro e angolo sullo schermo in [0, 360).
        fn needles(&self, i: usize) -> Vec<(Pos2, f32)> {
            self.segments(i, NEEDLE_W, None)
                .into_iter()
                .map(|[c, tip]| {
                    let d = tip - c;
                    (c, d.y.atan2(d.x).to_degrees().rem_euclid(360.0))
                })
                .collect()
        }

        /// I poligoni pieni del colore `fill` nella cella `i` (indici, drone, segni).
        fn polygons(&self, i: usize, fill: Color32) -> usize {
            self.shapes
                .iter()
                .filter(|s| match s {
                    Shape::Path(PathShape {
                        points, fill: f, ..
                    }) => *f == fill && points.iter().all(|p| self.cells[i].contains(*p)),
                    _ => false,
                })
                .count()
        }

        /// Il centro della rosa: il centro del drone, il triangolo pieno con il riquadro più grande di `INDEX_AREA`.
        fn rose_center(&self, t: &Tokens) -> Pos2 {
            self.fills(HEADING, t.tx)
                .iter()
                .map(|p| Rect::from_points(p))
                .find(|r| r.area() > INDEX_AREA)
                .map(|r| r.center())
                .unwrap_or_else(|| panic!("manca il drone"))
        }

        /// I vertici dei poligoni pieni del colore `fill` nella cella `i`.
        fn fills(&self, i: usize, fill: Color32) -> Vec<Vec<Pos2>> {
            self.shapes
                .iter()
                .filter_map(|s| match s {
                    Shape::Path(PathShape {
                        points, fill: f, ..
                    }) if *f == fill && points.iter().all(|p| self.cells[i].contains(*p)) => {
                        Some(points.clone())
                    }
                    _ => None,
                })
                .collect()
        }

        /// L'angolo sullo schermo, in [0, 360), di `p` visto da `c`.
        fn bearing(c: Pos2, p: Pos2) -> f32 {
            let d = p - c;
            d.y.atan2(d.x).to_degrees().rem_euclid(360.0)
        }

        /// L'angolo dell'indice (triangolo simmetrico attorno al raggio) del colore `fill`
        /// che non è il drone.
        fn index_angles(&self, t: &Tokens, fill: Color32) -> Vec<f32> {
            let c = self.rose_center(t);
            self.fills(HEADING, fill)
                .iter()
                .filter(|p| Rect::from_points(p).area() <= INDEX_AREA)
                .map(|p| {
                    let n = p.len() as f32;
                    let mid = p.iter().fold(egui::Vec2::ZERO, |a, q| a + q.to_vec2()) / n;
                    Self::bearing(c, mid.to_pos2())
                })
                .collect()
        }

        /// Le sfere dell'Orizzonte: i cerchi pieni del cielo (`*-sky`) nella sua cella.
        fn sky(&self, t: &Tokens) -> usize {
            self.circles(t.sky).len()
        }

        /// I cerchi pieni del colore `fill` nella cella dell'Orizzonte: centro e raggio.
        fn circles(&self, fill: Color32) -> Vec<(Pos2, f32)> {
            self.shapes
                .iter()
                .filter_map(|s| match s {
                    Shape::Circle(c)
                        if c.fill == fill && self.cells[ATTITUDE].contains(c.center) =>
                    {
                        Some((c.center, c.radius))
                    }
                    _ => None,
                })
                .collect()
        }

        /// La linea dell'orizzonte: il tratto largo `HORIZON_W` nell'Orizzonte, da sinistra a
        /// destra.
        fn horizon(&self) -> Option<[Pos2; 2]> {
            let ink = hud_tokens().ink;
            self.segments(ATTITUDE, HORIZON_W, Some(ink))
                .first()
                .map(|&[a, b]| if a.x <= b.x { [a, b] } else { [b, a] })
        }

        /// I rettangoli pieni del colore `fill` nella cella `i`.
        fn rects(&self, i: usize, fill: Color32) -> usize {
            self.shapes
                .iter()
                .filter(|s| match s {
                    Shape::Rect(RectShape { rect, fill: f, .. }) => {
                        *f == fill && self.cells[i].contains_rect(*rect)
                    }
                    _ => false,
                })
                .count()
        }
    }

    #[test]
    fn fixed_scales_take_the_nice_step() {
        assert_eq!(nice_step(SPEED_MAX / 6.0), Some(SPEED_MAJOR));
        assert_eq!(nice_step(2.0 * VARIO_SPAN / 6.0), Some(VARIO_MAJOR));
        assert_eq!(nice_step((VOLT_MAX - VOLT_MIN) / 6.0), Some(VOLT_MAJOR));
        assert_eq!(nice_step(AMP_MAX / 6.0), Some(AMP_MAJOR));
        // Il variometro arriva dove arriva `vario_angle`: oltre ±5 la lancetta non si muove.
        assert_eq!(vario_angle(VARIO_SPAN), vario_angle(VARIO_SPAN + 1.0));
        assert_ne!(vario_angle(VARIO_SPAN), vario_angle(VARIO_SPAN - 0.1));
        assert_eq!(vario_angle(-VARIO_SPAN), vario_angle(-VARIO_SPAN - 1.0));
    }

    #[test]
    fn ticks_sit_on_multiples_of_the_step() {
        let majors = |min, max, major| -> Vec<f64> {
            ticks(min, max, major)
                .into_iter()
                .filter(|t| t.1)
                .map(|t| t.0)
                .collect()
        };
        assert_eq!(
            majors(0.0, SPEED_MAX, SPEED_MAJOR),
            [0.0, 5.0, 10.0, 15.0, 20.0]
        );
        assert_eq!(
            majors(-VARIO_SPAN, VARIO_SPAN, VARIO_MAJOR),
            [-4.0, -2.0, 0.0, 2.0, 4.0]
        );
        let volts = majors(VOLT_MIN, VOLT_MAX, VOLT_MAJOR);
        let want = [10.0, 10.5, 11.0, 11.5, 12.0, 12.5];
        assert_eq!(volts.len(), want.len());
        assert!(
            volts.iter().zip(want).all(|(a, b)| (a - b).abs() < 1e-9),
            "{volts:?}"
        );
        // Minori ogni 0,4 m/s da −4,8 a +4,8 e ogni 0,1 V da 9,6 a 12,6: gli estremi
        // della scala sono tacche solo quando sono multipli del passo.
        let vario = ticks(-VARIO_SPAN, VARIO_SPAN, VARIO_MAJOR);
        assert_eq!(vario.len(), 25);
        assert!(vario.first().is_some_and(|t| (t.0 + 4.8).abs() < 1e-9));
        assert_eq!(ticks(VOLT_MIN, VOLT_MAX, VOLT_MAJOR).len(), 31);
        assert_eq!(ticks(0.0, SPEED_MAX, SPEED_MAJOR).len(), 21);
        // La corrente: maggiori a 0, 10, 20, 30, 40 A, minori ogni 2 A.
        assert_eq!(
            majors(0.0, AMP_MAX, AMP_MAJOR),
            [0.0, 10.0, 20.0, 30.0, 40.0]
        );
        assert_eq!(ticks(0.0, AMP_MAX, AMP_MAJOR).len(), 21);
    }

    #[test]
    fn values_are_written_like_the_spec() {
        assert_eq!(heading_text(Some(33.0)), "033°");
        assert_eq!(heading_text(Some(359.6)), "000°");
        assert_eq!(heading_text(None), "—");
        assert_eq!(climb_text(Some(1.2)), "+1,2");
        assert_eq!(climb_text(Some(-1.2)), "−1,2");
        assert_eq!(climb_text(Some(0.04)), "0,0");
        assert_eq!(climb_text(Some(-0.04)), "0,0");
        assert_eq!(climb_text(None), "—");
        assert_eq!(speed_row(Some(5.0)), "m/s · 18 km/h");
        assert_eq!(speed_row(None), "m/s · — km/h");
        assert_eq!(volt_text(Some(11.84)), "11,84 V");
        assert_eq!(charge_row(Remaining::Percent(87)), "carica 87 %");
        assert_eq!(charge_row(Remaining::Unknown), "carica — %");
        assert_eq!(amp_text(Some(16.14)), "16,1");
        assert_eq!(amp_text(None), "—");
        assert_eq!(
            attitude_rows(Some((12.4, -3.2))),
            ["rollio +12°", "beccheggio −3°"]
        );
        assert_eq!(attitude_rows(None), ["rollio —", "beccheggio —"]);
        let range = (Some(1000.0), Some(2000.0));
        assert_eq!(motor_row(Some([1530, 0, 0, 0]), range, 0), "M1 1530 53 %");
        assert_eq!(motor_row(None, range, 3), "M4 — — %");
        assert_eq!(
            motor_pct(Some([950; 4]), (Some(1000.0), Some(2000.0)), 0),
            "0 %"
        );
        assert_eq!(motor_pct(Some([1525; 4]), (None, Some(2000.0)), 0), "— %");
        assert_eq!(range_row(&dial20()), "0 – 20 m");
    }

    /// Senza un valore lo strumento resta con le sue tacche, senza lancetta (né barre,
    /// né drone e indici nella rosa, né sfera nell'Orizzonte), e dice «—»; gli altri
    /// restano come sono.
    #[test]
    fn no_data_means_no_needle() {
        let t = tokens(ThemeKind::Dark);
        let p = read();
        let all = draw(start(), &full(), &p);
        for i in [SPEED, ALT, VARIO, ENERGY, CURRENT] {
            assert_eq!(all.needles(i).len(), 1, "{}", NAMES[i]);
        }
        assert_eq!(all.sky(&t), 1);
        assert_eq!(all.rects(MOTORS, t.tx2), 4);
        assert!(all.polygons(HEADING, t.tx) >= 2);
        assert_eq!(all.polygons(HEADING, t.tgt), 1);

        let without = |i: usize| {
            let mut d = full();
            match i {
                MOTORS => d.servo = None,
                SPEED => d.ground_speed = None,
                ALT => d.rel_alt = None,
                HEADING => d.heading_deg = None,
                VARIO => d.climb = None,
                ENERGY => d.volt = None,
                CURRENT => d.current_a = None,
                _ => d.attitude = Att::Missing,
            }
            d
        };
        for (i, missing) in NAMES.iter().enumerate() {
            let g = draw(start(), &without(i), &p);
            for (j, name) in NAMES.iter().enumerate() {
                let needles = usize::from(![i, MOTORS, HEADING, ATTITUDE].contains(&j));
                assert_eq!(g.needles(j).len(), needles, "senza {missing}: {name}");
            }
            match i {
                MOTORS => {
                    assert_eq!(g.rects(MOTORS, t.tx2), 0);
                    assert_eq!(g.texts(MOTORS).iter().filter(|s| *s == "—").count(), 4);
                }
                HEADING => {
                    assert_eq!(g.polygons(HEADING, t.tx), 0);
                    assert_eq!(g.polygons(HEADING, t.tgt), 0);
                    assert!(g.has(HEADING, "—"));
                }
                ATTITUDE => {
                    assert_eq!(g.sky(&t), 0);
                    assert!(g.has(ATTITUDE, "—"));
                    // Solo l'indice fisso dello zero, nessun indice del rollio.
                    assert_eq!(g.polygons(ATTITUDE, hud_tokens().ink), 0);
                }
                _ => assert!(
                    g.texts(i).iter().any(|s| s.starts_with('—')),
                    "{:?}",
                    g.texts(i)
                ),
            }
            // Le tacche della scala restano.
            if i != MOTORS {
                assert!(!g.segments(i, MAJOR_W, Some(t.tx2)).is_empty());
            }
        }
        // Da non collegati, niente di niente, in tutte e due le forme.
        for rect in [start(), smallest()] {
            let g = draw(rect, &empty(), &p);
            assert_eq!(g.sky(&t), 0);
            for i in 0..GAUGE_COUNT {
                assert!(g.needles(i).is_empty());
                assert!(
                    g.texts(i).iter().any(|s| s.contains('—')),
                    "{:?}",
                    g.texts(i)
                );
            }
            assert_eq!(g.rects(MOTORS, t.tx2), 0);
        }
    }

    /// Senza le soglie lette niente zone, niente tacca di Loiter, niente barre; con
    /// `BATT_LOW_VOLT` 10,5 la zona ambra va da 9,6 a 10,5 V; `BATT_CRT_VOLT` 0 è spento.
    #[test]
    fn thresholds_come_from_the_board() {
        let t = tokens(ThemeKind::Dark);
        let none = draw(start(), &full(), &FlightParams::default());
        assert!(none.segments(ENERGY, ZONE_W, None).is_empty());
        assert!(none.segments(SPEED, LOITER_W, None).is_empty());
        assert!(!none.texts(SPEED).iter().any(|s| s.contains("Loiter")));
        assert_eq!(none.rects(MOTORS, t.tx2), 0);
        assert_eq!(none.rects(MOTORS, t.line), 0);
        // Numeri e lancette sì.
        assert!(none.has(MOTORS, "1525"));
        assert_eq!(none.needles(ENERGY).len(), 1);

        let mut p = FlightParams {
            battery_read: true,
            batt_low_volt: Some(10.5),
            batt_crt_volt: Some(0.0),
            ..FlightParams::default()
        };
        let g = draw(start(), &full(), &p);
        let (c, _) = g.needles(ENERGY)[0];
        let angles: Vec<f32> = g
            .segments(ENERGY, ZONE_W, Some(t.warn))
            .iter()
            .flatten()
            .map(|q| {
                let d = *q - c;
                d.y.atan2(d.x).to_degrees().rem_euclid(360.0)
            })
            .collect();
        let lo = angles.iter().copied().fold(f32::MAX, f32::min);
        let hi = angles.iter().copied().fold(f32::MIN, f32::max);
        let want = dial_angle(10.5, VOLT_MIN, VOLT_MAX).unwrap_or(0.0);
        assert!(
            (lo - 135.0).abs() < 0.01 && (hi - want).abs() < 0.01,
            "{lo} {hi}"
        );
        assert!(g.segments(ENERGY, ZONE_W, Some(t.bad)).is_empty());

        p.batt_crt_volt = Some(10.0);
        p.loiter_speed_ms = Some(12.5);
        let g = draw(start(), &full(), &p);
        assert!(!g.segments(ENERGY, ZONE_W, Some(t.bad)).is_empty());
        assert!(!g.segments(SPEED, LOITER_W, Some(t.acc)).is_empty());
        assert!(g.has(SPEED, "max Loiter 12,5"));
    }

    #[test]
    fn the_percentage_is_hidden_on_a_capacity_mismatch() {
        let mut d = full();
        d.remaining = Remaining::CapacityMismatch {
            board_mah: 3300.0,
            profile_mah: 5000.0,
        };
        for rect in [start(), smallest()] {
            let g = draw(rect, &d, &read());
            let line = "BATT_CAPACITY 3300 ≠ profilo 5000 mAh";
            let source = g.find(ENERGY, SOURCES[ENERGY]);
            assert!(
                g.find(ENERGY, line).top() >= source.bottom(),
                "sotto la fonte"
            );
            assert!(g.has(ENERGY, MISMATCH_ROW), "{:?}", g.texts(ENERGY));
        }
        let shown = draw(start(), &full(), &read());
        assert!(shown.has(ENERGY, "carica 87 %"));
        assert!(!shown
            .texts(ENERGY)
            .iter()
            .any(|s| s.contains("non mostrata") || s.contains("BATT_CAPACITY")));
    }

    #[test]
    fn motors_are_placed_like_the_quad_x() {
        let g = draw(start(), &full(), &read());
        let at = |i: usize| g.find(MOTORS, &motor_name(i)).center();
        let [m1, m2, m3, m4] = [at(0), at(1), at(2), at(3)];
        // M1 avanti a destra, M2 dietro a sinistra, M3 avanti a sinistra, M4 dietro a destra.
        assert!(m1.x > m3.x && m4.x > m2.x && m1.x > m2.x && m4.x > m3.x);
        assert!(m1.y < m4.y && m3.y < m2.y && m1.y < m2.y && m3.y < m4.y);
        assert_eq!(motor_name(0), "M1 · A");
        assert_eq!(motor_name(1), "M2 · C");
        assert_eq!(motor_name(2), "M3 · D");
        assert_eq!(motor_name(3), "M4 · B");
        // «AVANTI» in alto: nelle celle strette su una riga sua sopra i due motori davanti,
        // nelle larghe fra i due.
        let ahead = g.find(MOTORS, "AVANTI");
        let (r1, r3) = (g.find(MOTORS, "M1 · A"), g.find(MOTORS, "M3 · D"));
        assert!(ahead.bottom() <= r1.top() + 0.5 && ahead.bottom() <= r3.top() + 0.5);
        let wide = draw(gauges_for(273.0, 231.0), &full(), &read());
        let ahead = wide.find(MOTORS, "AVANTI");
        let (r1, r3) = (wide.find(MOTORS, "M1 · A"), wide.find(MOTORS, "M3 · D"));
        assert!(ahead.top() <= r1.top() + 0.5);
        assert!(ahead.left() > r3.right() && ahead.right() < r1.left());
        // Il valore di ogni motore sotto il suo nome.
        let value = g.find(MOTORS, "1525");
        assert!(value.top() >= g.find(MOTORS, "M1 · A").bottom() - 0.5);
        // E la percentuale sotto il valore.
        assert!(g.find(MOTORS, "52 %").top() >= value.bottom() - 0.5);
    }

    #[test]
    fn a_value_past_full_scale_keeps_its_number() {
        let t = tokens(ThemeKind::Dark);
        let mut d = full();
        d.ground_speed = Some(27.3);
        let g = draw(start(), &d, &read());
        let needles = g.needles(SPEED);
        assert_eq!(needles.len(), 1);
        assert!((needles[0].1 - (405.0 - 360.0)).abs() < 0.01, "{needles:?}");
        assert!(g.has(SPEED, "27,3"));
        // Il segno del fondo corsa.
        assert_eq!(g.polygons(SPEED, t.tx), 1);
        assert_eq!(draw(start(), &full(), &read()).polygons(SPEED, t.tx), 0);
        // Sotto lo zero e oltre i ±5 m/s lo stesso.
        d.rel_alt = Some(-3.0);
        d.climb = Some(-7.5);
        let g = draw(start(), &d, &read());
        assert_eq!(g.polygons(ALT, t.tx), 1);
        assert!(g.has(ALT, "−3,0"));
        assert_eq!(g.polygons(VARIO, t.tx), 1);
        assert!(g.has(VARIO, "−7,5"));
        // La corrente oltre i 40 A: a fondo corsa con il numero vero; sotto lo zero (una
        // corrente negativa) a fondo corsa dall'altra parte.
        for (amps, text, angle) in [(52.3, "52,3", 45.0), (-1.5, "−1,5", 135.0)] {
            let mut d = full();
            d.current_a = Some(amps);
            let g = draw(start(), &d, &read());
            let needles = g.needles(CURRENT);
            assert_eq!(needles.len(), 1);
            assert!((needles[0].1 - angle).abs() < 0.01, "{amps}: {needles:?}");
            assert!(g.has(CURRENT, text), "{:?}", g.texts(CURRENT));
            assert_eq!(
                g.polygons(CURRENT, t.tx),
                1,
                "{amps}: il segno del fondo corsa"
            );
            // Nella forma compatta il numero vero con l'unità.
            let g = draw(smallest(), &d, &read());
            assert!(
                g.has(CURRENT, &format!("{text} A")),
                "{:?}",
                g.texts(CURRENT)
            );
        }
        assert_eq!(draw(start(), &full(), &read()).polygons(CURRENT, t.tx), 0);
    }

    /// L'Orizzonte: la sfera ruota col rollio (il capo destro dell'orizzonte sale col
    /// rollio a destra, come nell'HUD) e trasla col beccheggio (col muso in su l'orizzonte
    /// scende di `PITCH_SPAN` gradi per raggio); l'indice del rollio punta il cielo. Con il
    /// beccheggio oltre la sfera tutta terra o tutto cielo, senza la linea; senza un
    /// assetto fresco niente sfera e «—», nelle due forme.
    #[test]
    fn the_horizon_follows_roll_and_pitch() {
        let t = tokens(ThemeKind::Dark);
        let hud = hud_tokens();
        let near = |a: f32, b: f32| ((a - b + 180.0).rem_euclid(360.0) - 180.0).abs();
        let with = |att: Att| {
            let mut d = full();
            d.attitude = att;
            draw(start(), &d, &read())
        };
        // Livellati: l'orizzonte passa per il centro, orizzontale.
        let g = with(fresh(0.0, 0.0));
        let spheres = g.circles(t.sky);
        let [(c, r)] = spheres[..] else {
            panic!("una sfera: {spheres:?}")
        };
        let [a, b] = g.horizon().expect("la linea dell'orizzonte");
        assert!(
            (a.y - c.y).abs() < 0.01 && (b.y - c.y).abs() < 0.01,
            "{a:?} {b:?}"
        );
        assert!((b.x - a.x - 2.0 * r).abs() < 0.5, "da bordo a bordo");
        // Rollio 20° a destra: la linea sale verso destra di 20°, l'indice a 250°.
        let g = with(fresh(20.0, 0.0));
        let [a, b] = g.horizon().expect("la linea dell'orizzonte");
        assert!(near(Drawing::bearing(a, b), 340.0) < 0.01, "{a:?} {b:?}");
        let pointer = g
            .fills(ATTITUDE, hud.ink)
            .into_iter()
            .map(|p| Drawing::bearing(c, Rect::from_points(&p).center()))
            .collect::<Vec<_>>();
        assert_eq!(pointer.len(), 1);
        assert!(near(pointer[0], 250.0) < 1.5, "{pointer:?}");
        // Muso in su di 10°: l'orizzonte scende di un terzo del raggio, la terra sotto.
        let g = with(fresh(0.0, 10.0));
        let [a, b] = g.horizon().expect("la linea dell'orizzonte");
        let drop = r * 10.0 / PITCH_SPAN;
        assert!((a.y - c.y - drop).abs() < 0.01 && (b.y - c.y - drop).abs() < 0.01);
        let ground = g.fills(ATTITUDE, t.ground);
        assert_eq!(ground.len(), 1);
        assert!(ground[0].iter().all(|p| p.y >= c.y + drop - 0.01));
        // Oltre la sfera: tutta terra (muso giù) o tutto cielo (muso su), senza la linea.
        let down = with(fresh(0.0, -60.0));
        assert_eq!(down.circles(t.ground).len(), 1);
        assert!(down.horizon().is_none());
        let up = with(fresh(0.0, 60.0));
        assert!(up.circles(t.ground).is_empty() && up.fills(ATTITUDE, t.ground).is_empty());
        assert!(up.horizon().is_none());
        // Un assetto vecchio non si disegna: niente sfera, «—»; nella forma compatta le due
        // righe con «—».
        let stale = Att::Stale {
            age: std::time::Duration::from_secs(2),
        };
        let g = with(stale);
        assert_eq!(g.sky(&t), 0);
        assert!(g.has(ATTITUDE, "—"), "{:?}", g.texts(ATTITUDE));
        let mut d = full();
        d.attitude = stale;
        let g = draw(smallest(), &d, &read());
        assert!(g.has(ATTITUDE, "rollio —") && g.has(ATTITUDE, "beccheggio —"));
        let g = draw(smallest(), &full(), &read());
        assert!(g.has(ATTITUDE, "rollio +12°") && g.has(ATTITUDE, "beccheggio −3°"));
    }

    /// Il verso: la prua in alto (indice fisso a 270°), il nord a `-prua` dall'alto, la
    /// casa al suo rilevamento. Una rosa specchiata o un variometro capovolto falliscono.
    #[test]
    fn directions_are_fixed() {
        let t = tokens(ThemeKind::Dark);
        let near = |a: f32, b: f32| ((a - b + 180.0).rem_euclid(360.0) - 180.0).abs();
        // (I triangoli hanno gli spigoli smussati: 1,5° di tolleranza.)
        // Prua 33°, casa 120°: la casa a destra (-3° sullo schermo), il nord a -123°.
        let g = draw(start(), &full(), &read());
        let c = g.rose_center(&t);
        let home = g.index_angles(&t, t.tgt);
        assert_eq!(home.len(), 1);
        assert!(near(home[0], 357.0) < 1.5, "{home:?}");
        assert!(g
            .index_angles(&t, t.tx)
            .iter()
            .any(|a| near(*a, 270.0) < 0.01));
        let north = Drawing::bearing(c, g.find(HEADING, "N").center());
        assert!(near(north, 237.0) < 8.0, "{north}");
        // Prua 90°: il nord a sinistra, la casa a 120 - 90 - 90 = -60° (in alto a destra).
        let mut d = full();
        d.heading_deg = Some(90.0);
        let g = draw(start(), &d, &read());
        let north = Drawing::bearing(g.rose_center(&t), g.find(HEADING, "N").center());
        assert!(near(north, 180.0) < 8.0, "{north}");
        assert!(near(g.index_angles(&t, t.tgt)[0], 300.0) < 1.5);
        // Variometro: il positivo sopra lo zero (180°), 162° per ogni ±5 m/s.
        for (climb, want) in [(2.0, 244.8), (-2.0, 115.2), (0.0, 180.0)] {
            let mut d = full();
            d.climb = Some(climb);
            let g = draw(start(), &d, &read());
            let n = g.needles(VARIO);
            assert_eq!(n.len(), 1);
            assert!(near(n[0].1, want) < 0.01, "{climb}: {n:?}");
        }
        // Velocità: 10 m/s è metà scala, in alto (270°).
        let mut d = full();
        d.ground_speed = Some(10.0);
        let n = draw(start(), &d, &read()).needles(SPEED);
        assert!(near(n[0].1, 270.0) < 0.01, "{n:?}");
    }

    /// Un massimo di Loiter oltre la scala non disegna la tacca, ma la scritta resta.
    #[test]
    fn a_loiter_speed_beyond_the_scale_has_no_tick() {
        let t = tokens(ThemeKind::Dark);
        let mut p = read();
        p.loiter_speed_ms = Some(25.0);
        let g = draw(start(), &full(), &p);
        assert!(g.segments(SPEED, LOITER_W, Some(t.acc)).is_empty());
        assert!(g.has(SPEED, "max Loiter 25,0"));
        p.loiter_speed_ms = Some(20.0);
        let g = draw(start(), &full(), &p);
        assert!(!g.segments(SPEED, LOITER_W, Some(t.acc)).is_empty());
    }

    #[test]
    fn the_alt_dial_is_always_auto_scale() {
        let t = tokens(ThemeKind::Dark);
        for (name, d) in [("vuoto", empty()), ("pieno", full()), ("largo", widest())] {
            let g = draw(start(), &d, &read());
            assert!(g.has(ALT, "scala automatica"), "{name}");
            assert!(
                !g.texts(ALT).iter().any(|s| s.contains("obiettivo")),
                "{name}"
            );
            let magenta = g.shapes.iter().any(|s| match s {
                Shape::Path(PathShape {
                    points,
                    fill,
                    stroke,
                    ..
                }) => {
                    (*fill == t.tgt || stroke.color == ColorMode::Solid(t.tgt))
                        && points.iter().any(|p| g.cells[ALT].contains(*p))
                }
                Shape::LineSegment { points, stroke } => {
                    stroke.color == t.tgt && g.cells[ALT].contains(points[0])
                }
                _ => false,
            });
            assert!(!magenta, "{name}: indice magenta nella quota");
        }
    }

    #[test]
    fn small_cells_switch_all_eight_to_the_compact_form() {
        let t = tokens(ThemeKind::Dark);
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let fits = |rect: Rect| {
            let mut out = None;
            let mut output = ctx.run_ui(Default::default(), |ui| {
                out = gauge_cells(box_of(rect)).map(|c| dials_fit(ui, &c));
            });
            output.textures_delta.clear();
            out
        };
        assert_eq!(fits(smallest()), Some(false));
        assert_eq!(fits(start()), Some(true));
        let g = draw(smallest(), &full(), &read());
        for (i, name) in NAMES.iter().enumerate() {
            assert!(g.needles(i).is_empty());
            assert_eq!(g.rects(i, t.inset), 0, "{name}: un quadrante");
        }
        for (i, value) in [
            (SPEED, "5,2"),
            (ALT, "12,3"),
            (HEADING, "033°"),
            (VARIO, "+1,2"),
            (ENERGY, "11,84 V"),
            (ENERGY, "carica 87 %"),
            (MOTORS, "M1 1525 52 %"),
            (ATTITUDE, "rollio +12°"),
            (CURRENT, "16,1 A"),
        ] {
            assert!(g.has(i, value), "{}: {:?}", NAMES[i], g.texts(i));
        }
    }

    /// Gli strumenti bassi (da 216 px, i più bassi che la pagina disegna, spec §2.4; la
    /// fascia dei messaggi, fissa, non li fa più bassi): nella forma
    /// compatta ogni testo resta intero dentro la sua cella, con i dati più larghi e
    /// senza dati.
    #[test]
    fn low_gauges_keep_every_text_inside_its_cell() {
        for h in [216.0, 220.0, 230.0, 299.0] {
            let rect = Rect::from_min_size(pos2(10.0, 10.0), vec2(540.0, h));
            for data in [empty(), full(), widest()] {
                let d = draw(rect, &data, &read());
                for text in &d.shot.texts {
                    let inside = d
                        .cells
                        .iter()
                        .any(|c| c.expand(0.5).contains_rect(text.rect));
                    assert!(
                        inside,
                        "{h}: «{}» fuori dalle celle {:?}",
                        text.text, text.rect
                    );
                }
                for name in NAMES {
                    assert!(
                        d.shot
                            .texts
                            .iter()
                            .any(|x| squeeze(&x.text) == squeeze(&name.to_uppercase())),
                        "{h}: manca {name}"
                    );
                }
                // La riga della fonte è un dato di provenienza: non sparisce in silenzio.
                for source in SOURCES {
                    assert!(
                        d.shot
                            .texts
                            .iter()
                            .any(|x| squeeze(&x.text) == squeeze(source)),
                        "{h}: manca la fonte «{source}»"
                    );
                }
            }
        }
    }

    #[test]
    fn draw_gauges_draws_nothing_when_the_cells_do_not_fit() {
        let rect = Rect::from_min_size(pos2(10.0, 10.0), vec2(539.0, 300.0));
        let g = draw(rect, &full(), &read());
        assert!(g.shapes.is_empty(), "{} forme", g.shapes.len());
        assert!(g.shot.texts.is_empty());
    }

    /// Una tensione sotto le soglie lo dice con una parola, non solo con il colore.
    #[test]
    fn a_low_voltage_says_so_in_words() {
        for rect in [start(), smallest()] {
            let mut d = full();
            d.volt = Some(10.2);
            assert!(draw(rect, &d, &read()).has(ENERGY, VOLT_LOW));
            d.volt = Some(9.9);
            let g = draw(rect, &d, &read());
            assert!(g.has(ENERGY, VOLT_CRITICAL) && !g.has(ENERGY, VOLT_LOW));
            assert!(!draw(rect, &full(), &read()).has(ENERGY, VOLT_LOW));
            // Senza le soglie lette nessun giudizio.
            let g = draw(rect, &d, &FlightParams::default());
            assert!(!g.has(ENERGY, VOLT_CRITICAL) && !g.has(ENERGY, VOLT_LOW));
        }
    }

    /// Le celle delle due finestre, quella del quadrante più piccolo e una larga, nei due
    /// temi e alle quattro scale, con dati pieni, senza dati, con i valori più larghi e
    /// con la tensione bassa: nessun testo accorciato, sovrapposto o sopra un'icona
    /// (`check_overlay`), ognuno dentro la sua cella.
    #[test]
    fn gauge_texts_never_touch() {
        let mut low = full();
        low.volt = Some(10.2);
        let datas = [
            ("pieni", full()),
            ("vuoti", empty()),
            ("larghi", widest()),
            ("bassa", low),
        ];
        let rects = [
            ("129×210", start(), true),
            ("129×146", smallest(), false),
            ("273×231", gauges_for(273.0, 231.0), true),
            ("129×193", gauges_for(129.0, 193.0), true),
        ];
        let p = read();
        for kind in [ThemeKind::Dark, ThemeKind::Light] {
            for &ppp in &SCALES {
                let ctx = testkit::context(kind, ppp);
                for (cells, rect, dials) in rects {
                    for (name, d) in &datas {
                        for alt in [dial20(), AltScale::new().update(400.0)] {
                            let case = format!("{kind:?}, scala {ppp}, celle {cells}, {name}");
                            let v = GaugesView {
                                data: d,
                                params: &p,
                                alt,
                            };
                            let g = paint(&ctx, kind, rect, &v);
                            testkit::check_overlay(&g.shot, &case);
                            for t in &g.shot.texts {
                                assert!(
                                    g.cells.iter().any(|c| c.expand(0.5).contains_rect(t.rect)),
                                    "{case}: \"{}\" fuori dalla sua cella",
                                    t.text
                                );
                            }
                            let faces = g.rects(SPEED, tokens(kind).inset) > 0;
                            assert_eq!(faces, dials, "{case}: forma");
                        }
                    }
                }
            }
        }
    }

    /// La spazzata della griglia 4 + 4: gli strumenti larghi quanto la colonna più stretta
    /// (540), quanto quella della finestra di partenza (760) e una larga, alti da 216 (il
    /// minimo) a 480 a passi di 8, così passano tutti i lati dei quadranti, dal primo sopra
    /// `DIAL_MIN` in su, e la forma compatta. Nei due temi, a scala 1 e 1,5, con i dati
    /// pieni, senza dati e con i più larghi: nessun testo accorciato o sovrapposto, ognuno
    /// dentro la sua cella, gli otto nomi e le otto fonti sempre presenti.
    #[test]
    fn the_four_by_two_grid_never_overlaps() {
        let p = read();
        let datas = [("pieni", full()), ("vuoti", empty()), ("larghi", widest())];
        let mut forms = [0; 2];
        for kind in [ThemeKind::Dark, ThemeKind::Light] {
            for ppp in [1.0, 1.5] {
                let ctx = testkit::context(kind, ppp);
                for w in [540.0, 760.0, 1100.0] {
                    for h in (216..=480).step_by(8) {
                        let rect = Rect::from_min_size(pos2(10.0, 10.0), vec2(w, h as f32));
                        for (name, d) in &datas {
                            let case = format!("{kind:?}, scala {ppp}, {w} × {h}, {name}");
                            let v = GaugesView {
                                data: d,
                                params: &p,
                                alt: dial20(),
                            };
                            let g = paint(&ctx, kind, rect, &v);
                            testkit::check_overlay(&g.shot, &case);
                            for t in &g.shot.texts {
                                assert!(
                                    g.cells.iter().any(|c| c.expand(0.5).contains_rect(t.rect)),
                                    "{case}: \"{}\" fuori dalla sua cella",
                                    t.text
                                );
                            }
                            for (i, name) in NAMES.iter().enumerate() {
                                assert!(
                                    g.has(i, &name.to_uppercase()) && g.has(i, SOURCES[i]),
                                    "{case}: {name} senza nome o fonte: {:?}",
                                    g.texts(i)
                                );
                            }
                            forms[usize::from(g.rects(SPEED, tokens(kind).inset) > 0)] += 1;
                        }
                    }
                }
            }
        }
        // La spazzata passa per tutte e due le forme.
        assert!(forms.iter().all(|&n| n > 0), "{forms:?}");
    }
}
