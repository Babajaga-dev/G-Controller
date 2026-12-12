//! Il Quad X dei motori visto dall'alto, muso in alto: per ogni motore l'elica
//! con la lettera e le frecce del verso atteso, e vicino l'etichetta
//! "A · OUT1 · CCW" con il numero del motore; l'uscita comandata (un'uscita di
//! SERVO_OUTPUT_RAW sopra `MOT_PWM_MIN`) in `acc` con i µs; la lettera che la
//! pagina chiede con l'anello magenta.
//!
//! Ogni scritta viene dalla mappa di `calc::motors::quad_map` e dai valori
//! passati: lettere, motori, uscite, versi e posizioni non sono mai scritti qui.
//! Una mappa rifiutata si dice in parole, senza drone; uscite vecchie, mancanti o
//! senza una soglia valida non danno mai un'uscita comandata. Il disegno non ha
//! memoria e non ha comandi: non avvia niente, le prove le avviano le pagine con
//! `QuadMap::start_outputs`.

use std::f32::consts::FRAC_PI_2;
use std::sync::Arc;
use std::time::Duration;

use eframe::egui::text::{LayoutJob, TextFormat};
use eframe::egui::{Color32, FontId, Galley, Painter, Pos2, Rect, Shape, Stroke, Vec2};
use gc_core::calc::motors::{Letter, MapError, MotorSlot, QuadMap, Spin};

use crate::drone::{fill_polygon, loop_line};
use crate::theme::{Face, Tokens};
use crate::widgets::{paint_icon, Icon};

/// Le uscite di SERVO_OUTPUT_RAW che G-Controller legge: `servo1_raw` …
/// `servo8_raw`. In MAVLink 2 il messaggio porta anche `servo9_raw` …
/// `servo16_raw` (estensioni), ma `vehicle.rs` ne tiene solo otto: un'uscita
/// oltre l'ottava qui è «non visibile dal vivo».
pub const RAW_OUTPUTS: usize = 8;

/// Oltre questa età le uscite di SERVO_OUTPUT_RAW non dicono più niente (scelta
/// della procedura): durante la prova il worker le chiede a 10 Hz (task 18), a
/// riposo arrivano a 5 Hz (`streams.rs`). ArduPilot però rallenta i flussi
/// (`GCS_MAVLINK::get_reschedule_interval_ms`, libraries/GCS_MAVLink/GCS_Common.cpp,
/// master, letto dalla revisione del task 13): somma `stream_slowdown_ms`, fino a
/// circa 2 s con una radio piena, e moltiplica l'intervallo per 4 durante l'invio
/// dei parametri, per altri 4 con la missione e con l'FTP. A 5 Hz durante lo
/// scarico dei parametri le uscite arrivano ogni 800 ms; con parametri e FTP
/// insieme ogni 3,2 s (a 10 Hz ogni 1,6 s). «Uscite non aggiornate» può quindi
/// comparire nell'uso normale, durante un trasferimento: è il messaggio vero e
/// sicuro, perché il disegno dice che non sa invece di dire «ferma». Mai uno
/// stato ricordato.
pub const OUTPUTS_MAX_AGE: Duration = Duration::from_secs(1);

/// Da questa età in su la frase non dice più i secondi: «da oltre 60 s».
const AGE_SHOWN_MAX: Duration = Duration::from_secs(60);

/// La misura più piccola in cui il disegno si fa: sotto, solo la frase
/// [`INSUFFICIENT`]. Anche sopra, uno stato con molte righe può chiedere più
/// altezza: la dice [`needed_height`], e per il caso peggiore di un modo
/// [`reserved_height`].
pub const MIN_SIZE: Vec2 = Vec2::new(260.0, 250.0);

/// La misura più piccola in cui la frase [`INSUFFICIENT`] sta intera, a capo:
/// sotto non si disegna niente ([`QuadOutcome::TooSmall`]). Una pagina non dà mai
/// al disegno meno di [`MIN_SIZE`]: questa misura c'è solo perché neanche la
/// frase venga mai tagliata.
pub const SENTENCE_MIN_SIZE: Vec2 = Vec2::new(160.0, 48.0);

/// Il muso, sopra il drone, con la freccia.
const NOSE: &str = "AVANTI";
/// La legenda: le frecce sono il verso del firmware, non una misura.
const LEGEND: &str =
    "Vista dall'alto. Frecce: verso atteso dal firmware, non misurato su questo drone.";
/// Che cosa vuol dire l'uscita comandata, nella prova motori.
const MEANING_TEST: &str =
    "Uscita comandata: valore di SERVO_OUTPUT_RAW sopra MOT_PWM_MIN, non giri misurati.";
/// Che cosa vogliono dire le uscite durante la calibrazione degli ESC.
const MEANING_ESC: &str = "Calibrazione degli ESC: le uscite sono i valori comandati di \
                           SERVO_OUTPUT_RAW, non giri misurati.";
/// Senza SERVO_OUTPUT_RAW nessuna uscita si dice comandata.
const OUTPUTS_MISSING: &str = "SERVO_OUTPUT_RAW non ricevuto: nessuna uscita si dice comandata.";
/// L'inizio della frase delle uscite vecchie: "Uscite non aggiornate da 2,4 s".
const STALE: &str = "Uscite non aggiornate da";
/// L'inizio della frase della soglia non valida.
const NO_THRESHOLD: &str = "Soglia non nota (MOT_PWM_MIN)";
/// L'uscita comandata nella prova motori: "Uscita comandata: 1100 µs".
const COMMANDED: &str = "Uscita comandata";
/// Durante la calibrazione degli ESC: a `MOT_PWM_MAX`, sopra, o sotto.
const AT_MAX: &str = "Uscita al massimo";
const ABOVE_MAX: &str = "Uscita sopra il massimo";
const ABOVE_MIN: &str = "Uscita sopra il minimo";
/// Sotto l'etichetta della lettera chiesta, quando le uscite non si sanno.
const UNKNOWN: &str = "Uscita non nota";
const ESC_NOTE: &str = "(calibrazione degli ESC)";
/// La lettera che la pagina chiede.
const ASKED: &str = "Richiesto";
/// Un motore su più uscite (l'etichetta le elenca).
const SEVERAL_OUTPUTS: &str = "Su più uscite";
/// Un'uscita oltre l'ottava.
const NOT_VISIBLE: &str = "non visibile dal vivo";
const NOT_VISIBLE_MANY: &str = "non visibili dal vivo";
/// Il titolo di una mappa rifiutata.
const REFUSED: &str = "Mappa dei motori non disegnata";
/// Quello che resta in un'area troppo piccola.
pub const INSUFFICIENT: &str = "Spazio insufficiente per il disegno dei motori.";

/// Caratteri: etichette in Barlow Semi Condensed 600 da 11,5 px (DESIGN.md),
/// "AVANTI" nel peso più forte, lettere sulle eliche, legenda, rifiuto.
const LABEL_SIZE: f32 = 11.5;
const NOSE_SIZE: f32 = 12.0;
const LETTER_SIZE: f32 = 13.0;
const LEGEND_SIZE: f32 = 12.0;
const TITLE_SIZE: f32 = 13.0;
const BODY_SIZE: f32 = 12.5;

/// Tratti: bracci, piastra, muso e frecce del verso a 1,6 px come il drone;
/// cerchio dell'elica più sottile; anello della lettera chiesta.
const LINE_WIDTH: f32 = 1.6;
const PROP_WIDTH: f32 = 1.2;
const RING_WIDTH: f32 = 2.5;
/// L'anello sta fuori dall'elica di tanto.
const RING_GAP: f32 = 4.0;

/// Il disegno in unità del braccio: ogni motore a 1 dal centro.
const PROP_RADIUS: f32 = 0.42;
const PLATE_HALF: f32 = 0.2;
/// La punta della freccia del muso, davanti al centro.
const NOSE_TIP: f32 = 1.0;
/// L'arco di ogni freccia del verso, in gradi; due frecce per elica.
const ARC_DEG: f32 = 70.0;
const ARC_STEPS: usize = 10;
/// La punta delle frecce del verso: una frazione del raggio, fra questi estremi.
const HEAD_MIN: f32 = 3.0;
const HEAD_MAX: f32 = 5.0;
/// Fra la lettera e quello che le sta intorno nell'elica.
const LETTER_AIR: f32 = 1.0;

/// Spazi: dal bordo dell'area, icona e distanza dal testo, fra le righe di
/// un'etichetta, fra due etichette affiancate o impilate, fra le fasce delle
/// etichette e il drone, fra una colonna di etichette e il drone, sotto
/// "AVANTI", sopra la legenda.
const MARGIN: f32 = 4.0;
const GLYPH: f32 = 12.0;
const GLYPH_GAP: f32 = 4.0;
const LINE_GAP: f32 = 1.0;
const BLOCK_GAP: f32 = 12.0;
const ROW_GAP: f32 = 4.0;
const BAND_GAP: f32 = 6.0;
const SIDE_GAP: f32 = 10.0;
const NOSE_GAP: f32 = 3.0;
const LEGEND_GAP: f32 = 6.0;
/// Fra il titolo del rifiuto e il motivo.
const TITLE_GAP: f32 = 6.0;
/// L'altezza più grande che [`needed_height`] prova.
const HEIGHT_CAP: f32 = 4000.0;

/// Le uscite di SERVO_OUTPUT_RAW con la loro età: la pagina la calcola
/// dall'istante in cui il messaggio è arrivato (task 24).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum LiveOutputs {
    /// Nessun SERVO_OUTPUT_RAW ricevuto.
    Missing,
    /// L'ultimo messaggio: uscite 1-8 in µs e da quanto è arrivato.
    Received {
        values: [u16; RAW_OUTPUTS],
        age: Duration,
    },
}

/// Che cosa stanno facendo le uscite, detto dalla pagina: cambia le parole.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OutputMode {
    /// Prova motori: "Uscita comandata: 1100 µs".
    MotorTest,
    /// Calibrazione degli ESC: "Uscita al massimo: 2000 µs (calibrazione degli ESC)".
    EscCalibration,
}

/// Quello che il Quad X mostra. Ogni scritta viene da qui: niente è presunto.
pub struct QuadScene<'a> {
    /// La mappa di `calc::motors::quad_map`. Rifiutata, il disegno dice il motivo
    /// in parole e non mostra nessun drone.
    pub map: &'a Result<QuadMap, MapError>,
    pub outputs: LiveOutputs,
    /// `MOT_PWM_MIN` e `MOT_PWM_MAX` come letti (`None` se non letti): la soglia
    /// viene da [`pwm_threshold`].
    pub pwm_min: Option<f32>,
    pub pwm_max: Option<f32>,
    pub mode: OutputMode,
    /// La lettera che la pagina sta chiedendo: anello magenta e "Richiesto".
    pub asked: Option<Letter>,
}

/// Perché `MOT_PWM_MIN` non fa da soglia.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ThresholdError {
    /// Questo parametro non è letto.
    Unread(&'static str),
    /// Letti, ma il firmware non li accetta.
    Invalid { min: f32, max: f32 },
}

/// La soglia dell'uscita comandata: `MOT_PWM_MIN`, solo se il firmware lo
/// accetta. `AP_MotorsMulticopter::check_mot_pwm_params` vuole
/// `_pwm_min >= 1` e `_pwm_min < _pwm_max`, altrimenti nega l'armamento con
/// "Check MOT_PWM_MIN and MOT_PWM_MAX"; `get_pwm_output_min()` restituisce
/// `_pwm_min` così com'è (libraries/AP_Motors/AP_MotorsMulticopter.cpp e .h,
/// master (4.8.0-dev), letti il 01/12/2026). A 0 non vale dunque «usa RC3_MIN»,
/// come nelle versioni vecchie: è un parametro non valido, e con soglia 0 ogni
/// uscita a riposo sembrerebbe comandata. Serve anche un intero (il parametro è
/// un `int16`) e `MOT_PWM_MAX` letto, per il confronto.
pub fn pwm_threshold(min: Option<f32>, max: Option<f32>) -> Result<u16, ThresholdError> {
    let min = min.ok_or(ThresholdError::Unread("MOT_PWM_MIN"))?;
    let max = max.ok_or(ThresholdError::Unread("MOT_PWM_MAX"))?;
    let whole = |v: f32| v.is_finite() && v.fract() == 0.0;
    if whole(min) && whole(max) && min >= 1.0 && min < max && max <= f32::from(u16::MAX) {
        // `min` è intero, fra 1 e `u16::MAX`: la conversione è esatta.
        Ok(min as u16)
    } else {
        Err(ThresholdError::Invalid { min, max })
    }
}

/// La riga d'avviso per una soglia non valida. Non ripete i valori letti (li
/// mostra la pagina dei parametri): così la frase ha sempre la stessa misura, e
/// l'altezza riservata ([`reserved_height`]) la contiene.
fn threshold_text(e: ThresholdError) -> String {
    match e {
        ThresholdError::Unread(name) => format!("{NO_THRESHOLD}: {name} non letto."),
        ThresholdError::Invalid { .. } => format!(
            "{NO_THRESHOLD}: il firmware vuole due interi con 1 ≤ MOT_PWM_MIN < MOT_PWM_MAX."
        ),
    }
}

/// La riga d'avviso delle uscite più vecchie di [`OUTPUTS_MAX_AGE`].
fn stale_text(age: Duration) -> String {
    format!(
        "{STALE} {} s (limite {} s, scelta della procedura): nessuna uscita si dice comandata.",
        age_text(age),
        OUTPUTS_MAX_AGE.as_secs()
    )
}

/// L'età delle uscite in decimi di secondo, arrotondata per eccesso: 1,001 s è
/// "1,1", mai "1,0", che sembrerebbe dentro il limite. Da [`AGE_SHOWN_MAX`] in su,
/// "oltre 60".
fn age_text(age: Duration) -> String {
    if age >= AGE_SHOWN_MAX {
        return format!("oltre {}", AGE_SHOWN_MAX.as_secs());
    }
    // In nanosecondi, come il confronto con il limite: un'età di 1,0004 s non
    // scende a «1,0».
    let tenths = age.as_nanos().div_ceil(100_000_000);
    format!("{},{}", tenths / 10, tenths % 10)
}

/// Che cosa dice SERVO_OUTPUT_RAW di una lettera.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LetterOutput {
    /// Un'uscita del motore sopra la soglia: i µs (la più alta fra quelle sopra).
    Commanded(u16),
    /// Le uscite lette del motore stanno alla soglia o sotto, oppure il motore
    /// non ha uscite (allora nessuna uscita lo fa girare).
    Idle,
    /// Nessuna uscita del motore è fra quelle lette ([`RAW_OUTPUTS`]): non si sa.
    NotVisible,
}

/// Il valore dell'uscita `n` (da 1), se G-Controller la legge.
fn raw(values: &[u16; RAW_OUTPUTS], n: u8) -> Option<u16> {
    usize::from(n)
        .checked_sub(1)
        .and_then(|i| values.get(i))
        .copied()
}

fn letter_output(slot: &MotorSlot, values: &[u16; RAW_OUTPUTS], threshold: u16) -> LetterOutput {
    let seen: Vec<u16> = slot
        .outputs
        .iter()
        .filter_map(|n| raw(values, *n))
        .collect();
    if let Some(us) = seen.iter().copied().filter(|us| *us > threshold).max() {
        LetterOutput::Commanded(us)
    } else if seen.is_empty() && !slot.outputs.is_empty() {
        LetterOutput::NotVisible
    } else {
        LetterOutput::Idle
    }
}

/// Per ogni lettera, nell'ordine della mappa, che cosa dicono le uscite: sopra
/// la soglia (`> threshold`, come vuole `Docs/Calibrazione_ESC.md`), ferme, o non
/// visibili dal vivo. La soglia viene da [`pwm_threshold`].
pub fn active_letters(
    map: &QuadMap,
    values: [u16; RAW_OUTPUTS],
    threshold: u16,
) -> Vec<(Letter, LetterOutput)> {
    map.slots
        .iter()
        .map(|s| (s.letter, letter_output(s, &values, threshold)))
        .collect()
}

/// Perché le uscite non si possono usare per dire che un motore è comandato.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Unusable {
    /// Nessun SERVO_OUTPUT_RAW ricevuto.
    Missing,
    /// L'ultimo messaggio è più vecchio di [`OUTPUTS_MAX_AGE`].
    Stale(Duration),
    /// La soglia (`MOT_PWM_MIN`, `MOT_PWM_MAX`) non è letta o non è valida.
    Threshold(ThresholdError),
}

/// Le uscite e la soglia, se si possono usare: l'unica regola di «uscita comandata» che
/// la vista dei motori (`readings`) e il disegno dell'elica che gira
/// (`scene3d::props_spinning`) condividono. Uscite mancanti o più vecchie di
/// [`OUTPUTS_MAX_AGE`] (`>`), soglia non letta o non valida: non si usano.
pub fn usable_outputs(
    outputs: LiveOutputs,
    pwm_min: Option<f32>,
    pwm_max: Option<f32>,
) -> Result<([u16; RAW_OUTPUTS], u16), Unusable> {
    let (values, age) = match outputs {
        LiveOutputs::Missing => return Err(Unusable::Missing),
        LiveOutputs::Received { values, age } => (values, age),
    };
    if age > OUTPUTS_MAX_AGE {
        return Err(Unusable::Stale(age));
    }
    let threshold = pwm_threshold(pwm_min, pwm_max).map_err(Unusable::Threshold)?;
    Ok((values, threshold))
}

/// Le uscite e la soglia, se si possono usare; altrimenti la frase che dice
/// perché nessuna uscita si dice comandata.
fn readings(scene: &QuadScene) -> Result<([u16; RAW_OUTPUTS], u16), String> {
    usable_outputs(scene.outputs, scene.pwm_min, scene.pwm_max).map_err(|why| match why {
        Unusable::Missing => OUTPUTS_MISSING.to_string(),
        Unusable::Stale(age) => stale_text(age),
        Unusable::Threshold(e) => threshold_text(e),
    })
}

/// Il segno davanti a una riga di testo.
#[derive(Debug, Clone, Copy)]
enum Glyph {
    Icon(Icon, Color32),
    /// Un anellino: la legenda dell'anello della lettera chiesta.
    Ring(Color32),
    /// Una freccia verso l'alto: il muso.
    Up(Color32),
}

/// Una riga di testo con il segno facoltativo davanti.
struct Line {
    glyph: Option<Glyph>,
    galley: Arc<Galley>,
}

impl Line {
    fn indent(&self) -> f32 {
        if self.glyph.is_some() {
            GLYPH + GLYPH_GAP
        } else {
            0.0
        }
    }

    fn size(&self) -> Vec2 {
        let text = self.galley.size();
        let glyph = if self.glyph.is_some() { GLYPH } else { 0.0 };
        Vec2::new(self.indent() + text.x, text.y.max(glyph))
    }

    /// Disegna la riga con l'angolo in alto a sinistra in `at`.
    fn paint(&self, painter: &Painter, at: Pos2) {
        let height = self.size().y;
        if let Some(glyph) = self.glyph {
            let rect = Rect::from_min_size(
                Pos2::new(at.x, at.y + (height - GLYPH) / 2.0),
                Vec2::splat(GLYPH),
            );
            let stroke = |color| Stroke::new(LINE_WIDTH, color);
            match glyph {
                Glyph::Icon(icon, color) => paint_icon(painter, rect, icon, color),
                Glyph::Ring(color) => {
                    painter.circle_stroke(rect.center(), GLYPH * 0.3, stroke(color));
                }
                Glyph::Up(color) => {
                    let (top, bottom) =
                        (rect.center_top() + Vec2::Y, rect.center_bottom() - Vec2::Y);
                    painter.line_segment([bottom, top], stroke(color));
                    painter.add(Shape::line(chevron(top, -Vec2::Y, 4.0), stroke(color)));
                }
            }
        }
        let text_y = at.y + (height - self.galley.size().y) / 2.0;
        // Ogni pezzo del testo ha già il suo colore: non ne serve uno di riserva.
        painter.galley(
            Pos2::new(at.x + self.indent(), text_y),
            self.galley.clone(),
            Color32::PLACEHOLDER,
        );
    }
}

/// L'etichetta di un motore: righe una sotto l'altra, allineate a sinistra.
struct Block {
    lines: Vec<Line>,
}

impl Block {
    fn size(&self) -> Vec2 {
        let width = self.lines.iter().map(|l| l.size().x).fold(0.0, f32::max);
        let height: f32 = self.lines.iter().map(|l| l.size().y).sum::<f32>()
            + LINE_GAP * self.lines.len().saturating_sub(1) as f32;
        Vec2::new(width, height)
    }

    fn paint(&self, painter: &Painter, at: Pos2) {
        let mut y = at.y;
        for line in &self.lines {
            line.paint(painter, Pos2::new(at.x, y));
            y += line.size().y + LINE_GAP;
        }
    }
}

/// Un testo composto da pezzi con il loro carattere e colore, che va a capo a
/// `wrap` punti.
fn compose(painter: &Painter, parts: &[(&str, FontId, Color32)], wrap: f32) -> Arc<Galley> {
    let mut job = LayoutJob::default();
    job.wrap.max_width = wrap;
    for (text, font, color) in parts {
        job.append(text, 0.0, TextFormat::simple(font.clone(), *color));
    }
    painter.layout_job(job)
}

/// Quello che il disegno sa di un motore oltre alla mappa.
struct MotorState {
    /// I µs, se un'uscita del motore è comandata sopra la soglia.
    commanded: Option<u16>,
    /// Le sue uscite oltre l'ottava, che G-Controller non legge.
    unseen: Vec<u8>,
    asked: bool,
    /// Le uscite non si possono usare (mancanti, vecchie, senza soglia): niente
    /// si sa di nessun motore.
    unknown: bool,
}

impl MotorState {
    fn of(
        slot: &MotorSlot,
        scene: &QuadScene,
        readings: Option<&([u16; RAW_OUTPUTS], u16)>,
    ) -> MotorState {
        let commanded = readings.and_then(|(values, threshold)| {
            match letter_output(slot, values, *threshold) {
                LetterOutput::Commanded(us) => Some(us),
                LetterOutput::Idle | LetterOutput::NotVisible => None,
            }
        });
        let unseen = slot
            .outputs
            .iter()
            .copied()
            .filter(|n| usize::from(*n) > RAW_OUTPUTS)
            .collect();
        MotorState {
            commanded,
            unseen,
            asked: scene.asked == Some(slot.letter),
            unknown: readings.is_none(),
        }
    }
}

/// Il motore non ha una e una sola uscita: nessuna prova parte
/// (`QuadMap::start_outputs`).
fn has_problem(slot: &MotorSlot) -> bool {
    slot.output().is_none()
}

/// Il colore dell'elica, della lettera e dell'etichetta di un motore: `warn` se
/// non ha una e una sola uscita, `acc` se è comandato, altrimenti il testo.
fn ink(slot: &MotorSlot, state: &MotorState, t: &Tokens) -> Color32 {
    if has_problem(slot) {
        t.warn
    } else if state.commanded.is_some() {
        t.acc
    } else {
        t.tx
    }
}

/// Le parole dell'uscita comandata: inizio, valore, nota.
fn commanded_words(
    mode: OutputMode,
    us: u16,
    pwm_max: Option<f32>,
) -> (&'static str, String, &'static str) {
    let value = format!("{us} µs");
    match mode {
        OutputMode::MotorTest => (COMMANDED, value, ""),
        OutputMode::EscCalibration => {
            // La soglia vale, quindi `MOT_PWM_MAX` è letto; senza, mai «al massimo».
            let head = match pwm_max {
                Some(max) if f32::from(us) == max => AT_MAX,
                Some(max) if f32::from(us) > max => ABOVE_MAX,
                _ => ABOVE_MIN,
            };
            (head, value, ESC_NOTE)
        }
    }
}

/// L'etichetta di un motore:
/// - "A · OUT1 · CCW" dalla mappa, con il triangolo se il motore è senza uscita
///   o su più uscite;
/// - "Motore 1", con "Richiesto" e l'anellino se la pagina chiede quella lettera;
/// - "Su più uscite";
/// - l'uscita comandata con l'impulso PWM: "Uscita comandata: 1100 µs";
/// - per la lettera chiesta, quando le uscite non si sanno, "Uscita non nota"
///   con il triangolo d'avviso: è l'elica che si guarda, e non deve sembrare ferma;
/// - "OUT16 non visibile dal vivo" per le uscite oltre l'ottava.
fn motor_block(
    painter: &Painter,
    slot: &MotorSlot,
    state: &MotorState,
    mode: OutputMode,
    pwm_max: Option<f32>,
    width: f32,
    t: &Tokens,
) -> Block {
    let label = Face::Label.font(LABEL_SIZE);
    let num = Face::Num.font(LABEL_SIZE);
    // Le righe sotto l'etichetta vanno a capo a `width`, icona compresa.
    let line = |glyph: Option<Glyph>, parts: &[(&str, FontId, Color32)]| {
        let indent = if glyph.is_some() {
            GLYPH + GLYPH_GAP
        } else {
            0.0
        };
        Line {
            glyph,
            galley: compose(painter, parts, width - indent),
        }
    };
    let color = ink(slot, state, t);
    // L'etichetta della mappa non va mai a capo: si legge come un nome.
    let mut lines = vec![Line {
        glyph: has_problem(slot).then_some(Glyph::Icon(Icon::Alert, t.warn)),
        galley: compose(
            painter,
            &[(&slot.label(), label.clone(), color)],
            f32::INFINITY,
        ),
    }];
    let motor = format!("Motore {}", slot.motor);
    let asked = format!(" · {ASKED}");
    let mut parts = vec![(motor.as_str(), label.clone(), t.tx2)];
    if state.asked {
        parts.push((asked.as_str(), label.clone(), t.tgt));
    }
    lines.push(line(state.asked.then_some(Glyph::Ring(t.tgt)), &parts));
    if slot.outputs.len() > 1 {
        lines.push(line(None, &[(SEVERAL_OUTPUTS, label.clone(), t.warn)]));
    }
    if let Some(us) = state.commanded {
        let (head, value, note) = commanded_words(mode, us, pwm_max);
        let head = format!("{head}: ");
        let note = if note.is_empty() {
            String::new()
        } else {
            format!(" {note}")
        };
        lines.push(line(
            Some(Glyph::Icon(Icon::Pulse, t.acc)),
            &[
                (head.as_str(), label.clone(), t.acc),
                (value.as_str(), num, t.acc),
                (note.as_str(), label.clone(), t.acc),
            ],
        ));
    }
    if state.asked && state.unknown {
        lines.push(line(
            Some(Glyph::Icon(Icon::Alert, t.warn)),
            &[(UNKNOWN, label.clone(), t.warn)],
        ));
    }
    if !state.unseen.is_empty() {
        let outs: Vec<String> = state.unseen.iter().map(|n| format!("OUT{n}")).collect();
        let words = if outs.len() == 1 {
            NOT_VISIBLE
        } else {
            NOT_VISIBLE_MANY
        };
        let text = format!("{} {words}", outs.join(", "));
        lines.push(line(
            Some(Glyph::Icon(Icon::Dash, t.tx2)),
            &[(text.as_str(), label, t.tx2)],
        ));
    }
    Block { lines }
}

/// La direzione del motore sullo schermo, muso in alto: l'angolo è in gradi dal
/// muso, positivo verso destra (`MotorSlot::angle_deg`).
fn direction(slot: &MotorSlot) -> Vec2 {
    let a = slot.angle_deg.to_radians();
    Vec2::new(a.sin(), -a.cos())
}

/// Quanto sporge dall'elica quello che le sta intorno: l'anello con il suo tratto
/// e il bordo sfumato.
fn ring_out() -> f32 {
    RING_GAP + RING_WIDTH / 2.0 + 0.5
}

/// La lunghezza della punta delle frecce del verso su un'elica di raggio `r`.
fn arrow_head(r: f32) -> f32 {
    (0.25 * r).clamp(HEAD_MIN, HEAD_MAX)
}

/// Le misure da cui dipende l'impaginazione: le etichette dei motori, le
/// direzioni, "AVANTI", avviso e legenda, il raggio minimo dell'elica. Le
/// impaginazioni sono monotone in queste misure: con etichette e legenda più
/// piccole (in larghezza e in altezza) un disegno che ci stava ci sta ancora.
struct Fit {
    sizes: Vec<Vec2>,
    dirs: Vec<Vec2>,
    nose: Vec2,
    /// Avviso e legenda insieme.
    legend_h: f32,
    /// Il raggio dell'elica sotto cui le lettere non ci stanno dentro.
    min_radius: f32,
}

/// Tutto quello che il disegno compone prima di impaginare, per una larghezza.
struct Prepared {
    blocks: Vec<Block>,
    nose: Line,
    /// L'avviso delle uscite non note, sopra la legenda.
    warning: Option<Line>,
    legend: Arc<Galley>,
    letters: Vec<Arc<Galley>>,
    states: Vec<MotorState>,
    fit: Fit,
}

/// Le righe di stato di un'etichetta vanno a capo a metà area: due etichette
/// stanno sempre affiancate in una fascia.
fn block_width(inner_width: f32) -> f32 {
    (inner_width - BLOCK_GAP) / 2.0
}

/// La legenda fissa del modo.
fn legend_galley(painter: &Painter, inner_width: f32, mode: OutputMode, t: &Tokens) -> Arc<Galley> {
    let note = format!(
        "{LEGEND} {}",
        match mode {
            OutputMode::MotorTest => MEANING_TEST,
            OutputMode::EscCalibration => MEANING_ESC,
        }
    );
    compose(
        painter,
        &[(note.as_str(), Face::Body.font(LEGEND_SIZE), t.tx2)],
        inner_width,
    )
}

/// Perché nessuna uscita si dice comandata: un avviso, con il triangolo e in
/// ambra, sopra la legenda fissa, dove l'occhio arriva prima.
/// I numeri dell'avviso (l'età "44,4", il limite, "60") sono nel carattere dei
/// numeri, come vuole DESIGN.md: in JetBrains Mono ogni cifra ha la stessa
/// larghezza, quindi la misura dell'avviso dipende solo da quante cifre ha, e
/// [`worst_fit`] la copre provando una forma per numero di cifre.
fn warning_line(painter: &Painter, inner_width: f32, why: &str, t: &Tokens) -> Line {
    let parts: Vec<(&str, FontId, Color32)> = numeric_runs(why)
        .into_iter()
        .map(|(text, number)| {
            let face = if number { Face::Num } else { Face::Semibold };
            (text, face.font(LEGEND_SIZE), t.warn)
        })
        .collect();
    Line {
        glyph: Some(Glyph::Icon(Icon::Alert, t.warn)),
        galley: compose(painter, &parts, inner_width - GLYPH - GLYPH_GAP),
    }
}

/// `text` diviso in pezzi, ognuno con `true` se è un numero: cifre, con la
/// virgola dei decimali fra due cifre.
fn numeric_runs(text: &str) -> Vec<(&str, bool)> {
    let chars: Vec<(usize, char)> = text.char_indices().collect();
    let is_number = |k: usize| {
        let c = chars[k].1;
        c.is_ascii_digit()
            || (c == ','
                && k > 0
                && chars[k - 1].1.is_ascii_digit()
                && chars.get(k + 1).is_some_and(|(_, n)| n.is_ascii_digit()))
    };
    let mut runs: Vec<(&str, bool)> = Vec::new();
    let mut start = 0;
    for k in 0..chars.len() {
        let here = is_number(k);
        let next = if k + 1 < chars.len() {
            Some(is_number(k + 1))
        } else {
            None
        };
        if next != Some(here) {
            let end = chars.get(k + 1).map_or(text.len(), |(i, _)| *i);
            runs.push((&text[start..end], here));
            start = end;
        }
    }
    runs
}

/// L'altezza di avviso e legenda insieme.
fn legend_height(legend: &Galley, warning: Option<&Line>) -> f32 {
    legend.size().y + warning.map_or(0.0, |w| w.size().y + LEGEND_GAP)
}

/// "AVANTI" con la freccia.
fn nose_line(painter: &Painter, t: &Tokens) -> Line {
    Line {
        glyph: Some(Glyph::Up(t.tx)),
        galley: compose(
            painter,
            &[(NOSE, Face::Chip.font(NOSE_SIZE), t.tx)],
            f32::INFINITY,
        ),
    }
}

/// La lettera di un motore sull'elica.
fn letter_galley(painter: &Painter, letter: Letter, color: Color32) -> Arc<Galley> {
    compose(
        painter,
        &[(letter.name(), Face::Chip.font(LETTER_SIZE), color)],
        f32::INFINITY,
    )
}

/// Il raggio dell'elica sotto cui le lettere non ci stanno: la lettera, centrata
/// sull'elica, resta dentro il cerchio e lontana dalle punte delle frecce che
/// entrano nell'elica. Il colore non cambia la misura.
fn min_radius(letters: &[Arc<Galley>]) -> f32 {
    let half = letters
        .iter()
        .map(|g| g.mesh_bounds.size().length() / 2.0)
        .fold(0.0, f32::max);
    half + 0.6 * HEAD_MAX + LINE_WIDTH / 2.0 + LETTER_AIR
}

fn prepare(
    painter: &Painter,
    inner_width: f32,
    map: &QuadMap,
    scene: &QuadScene,
    t: &Tokens,
) -> Prepared {
    let usable = readings(scene);
    let legend = legend_galley(painter, inner_width, scene.mode, t);
    let warning = usable
        .as_ref()
        .err()
        .map(|why| warning_line(painter, inner_width, why, t));
    let legend_h = legend_height(&legend, warning.as_ref());
    let states: Vec<MotorState> = map
        .slots
        .iter()
        .map(|s| MotorState::of(s, scene, usable.as_ref().ok()))
        .collect();
    let blocks: Vec<Block> = map
        .slots
        .iter()
        .zip(&states)
        .map(|(slot, state)| {
            motor_block(
                painter,
                slot,
                state,
                scene.mode,
                scene.pwm_max,
                block_width(inner_width),
                t,
            )
        })
        .collect();
    let letters: Vec<Arc<Galley>> = map
        .slots
        .iter()
        .zip(&states)
        .map(|(slot, state)| letter_galley(painter, slot.letter, ink(slot, state, t)))
        .collect();
    let nose = nose_line(painter, t);
    let fit = Fit {
        sizes: blocks.iter().map(Block::size).collect(),
        dirs: map.slots.iter().map(direction).collect(),
        nose: nose.size(),
        legend_h,
        min_radius: min_radius(&letters),
    };
    Prepared {
        blocks,
        nose,
        warning,
        legend,
        letters,
        states,
        fit,
    }
}

/// Le misure del caso peggiore di un modo, in una larghezza: per ogni motore la
/// misura più grande, in larghezza e in altezza separatamente, fra tutte le
/// etichette che può avere (chiesto o no; uscita ferma, non nota, o comandata
/// in ogni parola del modo e con i µs di 1-5 cifre); per avviso e legenda la più
/// alta fra quelle di ogni motivo. Siccome le impaginazioni sono monotone nelle
/// misure, ogni stato reale ci sta dove ci sta questo.
fn worst_fit(
    painter: &Painter,
    inner_width: f32,
    map: &QuadMap,
    mode: OutputMode,
    t: &Tokens,
) -> Fit {
    // Un valore per numero di cifre: in JetBrains Mono la larghezza dipende solo
    // da quante sono. Il più piccolo sopra una soglia (almeno 1) è 2.
    let values: [u16; 5] = [9, 99, 999, 9999, u16::MAX];
    let mut commanded: Vec<(u16, Option<f32>)> = Vec::new();
    for v in values {
        let v_max = f32::from(v);
        match mode {
            OutputMode::MotorTest => commanded.push((v, Some(v_max))),
            // «al massimo», «sopra il massimo», «sopra il minimo».
            OutputMode::EscCalibration => {
                commanded.extend([
                    (v, Some(v_max)),
                    (v, Some(v_max - 1.0)),
                    (v, Some(v_max + 1.0)),
                ]);
            }
        }
    }
    let sizes = map
        .slots
        .iter()
        .map(|slot| {
            let unseen: Vec<u8> = slot
                .outputs
                .iter()
                .copied()
                .filter(|n| usize::from(*n) > RAW_OUTPUTS)
                .collect();
            let mut size = Vec2::ZERO;
            for asked in [false, true] {
                let mut states: Vec<(MotorState, Option<f32>)> = commanded
                    .iter()
                    .map(|(us, max)| {
                        let state = MotorState {
                            commanded: Some(*us),
                            unseen: unseen.clone(),
                            asked,
                            unknown: false,
                        };
                        (state, *max)
                    })
                    .collect();
                for unknown in [false, true] {
                    let state = MotorState {
                        commanded: None,
                        unseen: unseen.clone(),
                        asked,
                        unknown,
                    };
                    states.push((state, None));
                }
                for (state, max) in &states {
                    let block = motor_block(
                        painter,
                        slot,
                        state,
                        mode,
                        *max,
                        block_width(inner_width),
                        t,
                    );
                    size = size.max(block.size());
                }
            }
            size
        })
        .collect();
    let legend = legend_galley(painter, inner_width, mode, t);
    // Ogni frase possibile, una per forma: l'età si scrive con le cifre di
    // JetBrains Mono (`warning_line`), quindi "d,d" (da 1,1 a 9,9) e "dd,d" (da
    // 10,0 a 60,0) hanno ognuna una larghezza sola; poi "oltre 60".
    let reasons = [
        OUTPUTS_MISSING.to_string(),
        stale_text(Duration::from_millis(9_900)),
        stale_text(AGE_SHOWN_MAX - Duration::from_millis(1)),
        stale_text(AGE_SHOWN_MAX),
        threshold_text(ThresholdError::Unread("MOT_PWM_MIN")),
        threshold_text(ThresholdError::Unread("MOT_PWM_MAX")),
        threshold_text(ThresholdError::Invalid { min: 0.0, max: 0.0 }),
    ];
    let legend_h = reasons
        .iter()
        .map(|why| legend_height(&legend, Some(&warning_line(painter, inner_width, why, t))))
        .fold(legend_height(&legend, None), f32::max);
    let letters: Vec<Arc<Galley>> = map
        .slots
        .iter()
        .map(|slot| letter_galley(painter, slot.letter, t.tx))
        .collect();
    Fit {
        sizes,
        dirs: map.slots.iter().map(direction).collect(),
        nose: nose_line(painter, t).size(),
        legend_h,
        min_radius: min_radius(&letters),
    }
}

/// Come sono disposte le etichette dei motori.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Arrangement {
    /// Davanti sopra, dietro sotto.
    Bands,
    /// Sinistra a sinistra, destra a destra.
    Sides,
}

/// Dove sta ogni cosa del drone nell'area.
struct Layout {
    /// Pixel per unità del braccio.
    scale: f32,
    centre: Pos2,
    /// Angolo in alto a sinistra di "AVANTI".
    nose: Pos2,
    /// Angolo in alto a sinistra dell'etichetta di ogni motore, in ordine di slot.
    blocks: Vec<Pos2>,
}

/// La mezza misura del drone in unità del braccio: eliche e muso.
fn extent(dirs: &[Vec2]) -> Vec2 {
    dirs.iter().fold(Vec2::new(0.0, NOSE_TIP), |e, d| {
        Vec2::new(
            e.x.max(d.x.abs() + PROP_RADIUS),
            e.y.max(d.y.abs() + PROP_RADIUS),
        )
    })
}

/// La scala più grande con cui il drone (anelli compresi) sta in `stage`.
fn fit_scale(stage: Vec2, ext: Vec2) -> f32 {
    ((stage.x / 2.0 - ring_out()) / ext.x)
        .min((stage.y / 2.0 - ring_out()) / ext.y)
        .max(0.0)
}

/// Le etichette di una fascia stanno in una riga se ci stanno con `BLOCK_GAP` fra
/// loro, altrimenti una per riga.
fn one_row(sizes: &[Vec2], width: f32) -> bool {
    let total: f32 =
        sizes.iter().map(|s| s.x).sum::<f32>() + BLOCK_GAP * sizes.len().saturating_sub(1) as f32;
    total <= width
}

fn band_height(sizes: &[Vec2], width: f32) -> f32 {
    if sizes.is_empty() {
        0.0
    } else if one_row(sizes, width) {
        sizes.iter().map(|s| s.y).fold(0.0, f32::max)
    } else {
        sizes.iter().map(|s| s.y).sum::<f32>() + ROW_GAP * (sizes.len() - 1) as f32
    }
}

/// Gli angoli in alto a sinistra delle etichette di una fascia, nell'ordine di
/// `items` (x del motore e misura, da sinistra a destra), fra `left` e `right` a
/// partire da `top`. Ogni etichetta si centra sul suo motore quanto lo permettono
/// il bordo e le vicine. In una riga sola le etichette si allineano sul lato
/// verso il drone (`toward_bottom` per la fascia di sopra).
fn place_band(
    items: &[(f32, Vec2)],
    left: f32,
    right: f32,
    top: f32,
    toward_bottom: bool,
) -> Vec<Pos2> {
    let sizes: Vec<Vec2> = items.iter().map(|(_, s)| *s).collect();
    let height = band_height(&sizes, right - left);
    if one_row(&sizes, right - left) {
        let mut out = Vec::with_capacity(items.len());
        let mut floor = left;
        for (i, (x, size)) in items.iter().enumerate() {
            // Quello che serve alle etichette a destra di questa.
            let after: f32 = items[i + 1..].iter().map(|(_, s)| s.x + BLOCK_GAP).sum();
            let ceiling = right - after - size.x;
            let min_x = (x - size.x / 2.0).clamp(floor, ceiling.max(floor));
            let y = if toward_bottom {
                top + height - size.y
            } else {
                top
            };
            out.push(Pos2::new(min_x, y));
            floor = min_x + size.x + BLOCK_GAP;
        }
        out
    } else {
        let mut y = top;
        items
            .iter()
            .map(|(x, size)| {
                let min_x = (x - size.x / 2.0).clamp(left, (right - size.x).max(left));
                let at = Pos2::new(min_x, y);
                y += size.y + ROW_GAP;
                at
            })
            .collect()
    }
}

/// Gli indici dei motori con `pick`, ordinati per `key`.
fn sorted(dirs: &[Vec2], pick: impl Fn(Vec2) -> bool, key: impl Fn(Vec2) -> f32) -> Vec<usize> {
    let mut out: Vec<usize> = (0..dirs.len()).filter(|i| pick(dirs[*i])).collect();
    out.sort_by(|a, b| key(dirs[*a]).total_cmp(&key(dirs[*b])));
    out
}

/// Impaginazione a fasce, per le aree strette: in alto le etichette dei motori
/// davanti, poi "AVANTI", il drone, le etichette dei motori dietro. L'altezza che
/// avanza va metà sopra e metà sotto. `None` se un'etichetta è più larga
/// dell'area.
fn bands_layout(inner: Rect, legend_top: f32, p: &Fit) -> Option<Layout> {
    if p.sizes.iter().any(|s| s.x > inner.width()) || p.nose.x > inner.width() {
        return None;
    }
    let dirs = &p.dirs;
    let front = sorted(dirs, |d| d.y < 0.0, |d| d.x);
    let rear = sorted(dirs, |d| d.y >= 0.0, |d| d.x);
    let band_sizes = |band: &[usize]| band.iter().map(|i| p.sizes[*i]).collect::<Vec<_>>();
    let top_h = band_height(&band_sizes(&front), inner.width());
    let bottom_h = band_height(&band_sizes(&rear), inner.width());
    let gap = |h: f32| if h > 0.0 { BAND_GAP } else { 0.0 };
    let nose = p.nose;

    let bottom = legend_top - LEGEND_GAP;
    let fixed = top_h + gap(top_h) + nose.y + NOSE_GAP + bottom_h + gap(bottom_h);
    let stage = Vec2::new(inner.width(), bottom - inner.top() - fixed);
    let ext = extent(dirs);
    let scale = fit_scale(stage, ext);
    let half_h = ext.y * scale + ring_out();
    let spare = (stage.y - 2.0 * half_h).max(0.0) / 2.0;

    let top = inner.top() + spare;
    let nose_top = top + top_h + gap(top_h);
    let centre = Pos2::new(inner.center().x, nose_top + nose.y + NOSE_GAP + half_h);
    let rear_top = centre.y + half_h + gap(bottom_h);

    let mut blocks = vec![Pos2::ZERO; dirs.len()];
    for (band, band_top, toward_bottom) in [(&front, top, true), (&rear, rear_top, false)] {
        let items: Vec<(f32, Vec2)> = band
            .iter()
            .map(|i| (centre.x + dirs[*i].x * scale, p.sizes[*i]))
            .collect();
        let placed = place_band(&items, inner.left(), inner.right(), band_top, toward_bottom);
        for (i, at) in band.iter().zip(placed) {
            blocks[*i] = at;
        }
    }
    Some(Layout {
        scale,
        centre,
        nose: Pos2::new(centre.x - nose.x / 2.0, nose_top),
        blocks,
    })
}

/// Impaginazione ai lati, per le aree larghe e basse: "AVANTI" e il drone al
/// centro, le etichette dei motori di sinistra in una colonna a sinistra e quelle
/// di destra a destra, ognuna all'altezza del suo motore quanto lo permettono le
/// vicine. `None` se le colonne non lasciano posto al drone o non ci stanno in
/// altezza.
fn sides_layout(inner: Rect, legend_top: f32, p: &Fit) -> Option<Layout> {
    let dirs = &p.dirs;
    let column = p.sizes.iter().map(|s| s.x).fold(0.0, f32::max);
    let nose = p.nose;
    let bottom = legend_top - LEGEND_GAP;
    let stage = Vec2::new(
        inner.width() - 2.0 * (column + SIDE_GAP),
        bottom - inner.top() - nose.y - NOSE_GAP,
    );
    if stage.x < nose.x || stage.y <= 0.0 {
        return None;
    }
    let ext = extent(dirs);
    let scale = fit_scale(stage, ext);
    let half = ext * scale + Vec2::splat(ring_out());
    let spare = (stage.y - 2.0 * half.y).max(0.0) / 2.0;
    let nose_top = inner.top() + spare;
    let centre = Pos2::new(inner.center().x, nose_top + nose.y + NOSE_GAP + half.y);

    let mut blocks = vec![Pos2::ZERO; dirs.len()];
    for left in [true, false] {
        let col = sorted(dirs, |d| (d.x < 0.0) == left, |d| d.y);
        let total: f32 = col.iter().map(|i| p.sizes[*i].y).sum::<f32>()
            + ROW_GAP * col.len().saturating_sub(1) as f32;
        if total > bottom - inner.top() {
            return None;
        }
        let mut floor = inner.top();
        for (k, i) in col.iter().enumerate() {
            let size = p.sizes[*i];
            let after: f32 = col[k + 1..].iter().map(|j| p.sizes[*j].y + ROW_GAP).sum();
            let ceiling = bottom - after - size.y;
            let motor_y = centre.y + dirs[*i].y * scale;
            let y = (motor_y - size.y / 2.0).clamp(floor, ceiling.max(floor));
            let x = if left {
                centre.x - half.x - SIDE_GAP - size.x
            } else {
                centre.x + half.x + SIDE_GAP
            };
            blocks[*i] = Pos2::new(x, y);
            floor = y + size.y + ROW_GAP;
        }
    }
    Some(Layout {
        scale,
        centre,
        nose: Pos2::new(centre.x - nose.x / 2.0, nose_top),
        blocks,
    })
}

/// L'impaginazione del disegno in `rect`: fra le fasce e i lati quella con il
/// drone più grande, purché le lettere ci stiano sulle eliche. `None` se l'area è
/// sotto [`MIN_SIZE`] o se nessuna impaginazione ci sta.
fn layout(rect: Rect, p: &Fit) -> Option<Layout> {
    choose(rect, p).map(|(_, l)| l)
}

/// [`layout`] con il nome dell'impaginazione scelta.
fn choose(rect: Rect, p: &Fit) -> Option<(Arrangement, Layout)> {
    if rect.width() < MIN_SIZE.x || rect.height() < MIN_SIZE.y {
        return None;
    }
    let inner = rect.shrink(MARGIN);
    let legend_top = inner.bottom() - p.legend_h;
    [
        (Arrangement::Bands, bands_layout(inner, legend_top, p)),
        (Arrangement::Sides, sides_layout(inner, legend_top, p)),
    ]
    .into_iter()
    .filter_map(|(kind, l)| l.map(|l| (kind, l)))
    .filter(|(_, l)| PROP_RADIUS * l.scale >= p.min_radius)
    .max_by(|a, b| a.1.scale.total_cmp(&b.1.scale))
}

/// Una freccia aperta: i due lati della punta in `tip`, verso `dir` (unitario),
/// lunghi `len`.
fn chevron(tip: Pos2, dir: Vec2, len: f32) -> Vec<Pos2> {
    let side = dir.rot90();
    vec![
        tip - dir * len + side * (0.6 * len),
        tip,
        tip - dir * len - side * (0.6 * len),
    ]
}

/// Le due frecce del verso sull'elica di centro `m` e raggio `r`, ai lati del
/// braccio (`out` è la direzione dal centro del drone al motore): un arco con la
/// punta nel verso in cui l'elica gira vista dall'alto. Sullo schermo, con la y
/// in basso, il verso antiorario fa scendere l'angolo.
fn spin_arrows(painter: &Painter, m: Pos2, r: f32, out: Vec2, spin: Spin, color: Color32) {
    let stroke = Stroke::new(LINE_WIDTH, color);
    let sign = match spin {
        Spin::Ccw => -1.0,
        Spin::Cw => 1.0,
    };
    let base = out.y.atan2(out.x);
    let half = ARC_DEG.to_radians() / 2.0;
    let head = arrow_head(r);
    for side in [-1.0, 1.0] {
        let mid = base + side * FRAC_PI_2;
        let from = mid - sign * half;
        let points: Vec<Pos2> = (0..=ARC_STEPS)
            .map(|i| {
                let a = from + sign * 2.0 * half * i as f32 / ARC_STEPS as f32;
                m + r * Vec2::angled(a)
            })
            .collect();
        let end = mid + sign * half;
        let tangent = sign * Vec2::angled(end + FRAC_PI_2);
        painter.add(Shape::line(points, stroke));
        painter.add(Shape::line(
            chevron(m + r * Vec2::angled(end), tangent, head),
            stroke,
        ));
    }
}

/// Il drone: piastra, bracci, freccia del muso, eliche con le frecce del verso,
/// lettere sulle eliche, anello della lettera chiesta.
fn draw_drone(painter: &Painter, lay: &Layout, map: &QuadMap, p: &Prepared, t: &Tokens) {
    let s = lay.scale;
    let c = lay.centre;
    let r = PROP_RADIUS * s;
    let plate = PLATE_HALF * s;
    let body = Stroke::new(LINE_WIDTH, t.tx);
    for (slot, state) in map.slots.iter().zip(&p.states) {
        if state.commanded.is_some() {
            painter.circle_filled(c + direction(slot) * s, r, t.acc.gamma_multiply(0.14));
        }
    }
    // Bracci dal bordo della piastra al bordo dell'elica.
    for (slot, state) in map.slots.iter().zip(&p.states) {
        let d = direction(slot);
        let from = c + d * (plate / d.x.abs().max(d.y.abs()));
        let to = c + d * (s - r);
        let color = if state.commanded.is_some() {
            t.acc
        } else {
            t.tx
        };
        painter.line_segment([from, to], Stroke::new(LINE_WIDTH, color));
    }
    let corners: Vec<Pos2> = [(1.0, -1.0), (1.0, 1.0), (-1.0, 1.0), (-1.0, -1.0)]
        .iter()
        .map(|(x, y)| c + Vec2::new(x * plate, y * plate))
        .collect();
    fill_polygon(painter, corners.clone(), t.panel);
    painter.add(loop_line(&corners, body));
    // La freccia del muso, dalla piastra fra le due eliche davanti.
    let tip = c - Vec2::new(0.0, NOSE_TIP * s);
    painter.line_segment([c - Vec2::new(0.0, plate), tip], body);
    let head = (0.12 * s).clamp(3.0, 8.0);
    painter.add(Shape::line(chevron(tip, -Vec2::Y, head), body));

    for ((slot, state), letter) in map.slots.iter().zip(&p.states).zip(&p.letters) {
        let d = direction(slot);
        let m = c + d * s;
        let color = ink(slot, state, t);
        let prop = if state.commanded.is_some() {
            t.acc
        } else {
            t.tx2
        };
        painter.circle_stroke(m, r, Stroke::new(PROP_WIDTH, prop));
        spin_arrows(painter, m, r, d, slot.spin, color);
        if state.asked {
            painter.circle_stroke(m, r + RING_GAP, Stroke::new(RING_WIDTH, t.tgt));
        }
        // La lettera centrata sull'elica: `layout` garantisce che ci stia.
        painter.galley(
            m - letter.mesh_bounds.center().to_vec2(),
            letter.clone(),
            color,
        );
    }
}

/// Il titolo e il motivo di una mappa rifiutata, a capo nella larghezza `width`.
fn refused_galleys(
    painter: &Painter,
    width: f32,
    err: &MapError,
    t: &Tokens,
) -> (Arc<Galley>, Arc<Galley>) {
    let title = compose(
        painter,
        &[(REFUSED, Face::Semibold.font(TITLE_SIZE), t.warn)],
        width - GLYPH - GLYPH_GAP,
    );
    let body = compose(
        painter,
        &[(
            format!("{err}.").as_str(),
            Face::Body.font(BODY_SIZE),
            t.tx2,
        )],
        width,
    );
    (title, body)
}

/// L'altezza del rifiuto, margini compresi.
fn refused_height(title: &Galley, body: &Galley) -> f32 {
    2.0 * MARGIN + title.size().y.max(GLYPH) + TITLE_GAP + body.size().y
}

/// Una mappa rifiutata: il triangolo con "Mappa dei motori non disegnata" e
/// sotto il motivo intero, a capo.
fn draw_refused(painter: &Painter, inner: Rect, title: Arc<Galley>, body: Arc<Galley>, t: &Tokens) {
    let title_h = title.size().y.max(GLYPH);
    paint_icon(
        painter,
        Rect::from_min_size(
            Pos2::new(inner.left(), inner.top() + (title_h - GLYPH) / 2.0),
            Vec2::splat(GLYPH),
        ),
        Icon::Alert,
        t.warn,
    );
    painter.galley(
        Pos2::new(
            inner.left() + GLYPH + GLYPH_GAP,
            inner.top() + (title_h - title.size().y) / 2.0,
        ),
        title,
        t.warn,
    );
    painter.galley(
        Pos2::new(inner.left(), inner.top() + title_h + TITLE_GAP),
        body,
        t.tx2,
    );
}

/// L'altezza che il disegno di **questa** `scene` chiede nella larghezza `width`,
/// perché niente sia tagliato e le lettere stiano sulle eliche: almeno
/// `MIN_SIZE.y`; infinita se in questa larghezza non ci sta a nessuna altezza
/// (sotto `MIN_SIZE.x`). Cambia con lo stato (un motore comandato aggiunge una
/// riga): per dare l'area la pagina usa [`reserved_height`], il caso peggiore del
/// suo modo, così il disegno non diventa mai [`INSUFFICIENT`] mentre un motore
/// gira. Per questo la chiamano solo le prove del disegno.
#[cfg(test)]
pub fn needed_height(painter: &Painter, width: f32, scene: &QuadScene, t: &Tokens) -> f32 {
    if width < MIN_SIZE.x {
        return f32::INFINITY;
    }
    let inner_width = width - 2.0 * MARGIN;
    let map = match scene.map {
        Ok(map) => map,
        Err(err) => {
            let (title, body) = refused_galleys(painter, inner_width, err, t);
            return refused_height(&title, &body).max(MIN_SIZE.y);
        }
    };
    height_for(width, &prepare(painter, inner_width, map, scene, t).fit)
}

/// L'altezza più piccola, da `MIN_SIZE.y`, in cui `fit` si impagina nella
/// larghezza `width`; infinita se non ci sta fino a `HEIGHT_CAP`.
fn height_for(width: f32, fit: &Fit) -> f32 {
    let fits = |h: f32| layout(Rect::from_min_size(Pos2::ZERO, Vec2::new(width, h)), fit).is_some();
    if !fits(HEIGHT_CAP) {
        return f32::INFINITY;
    }
    if fits(MIN_SIZE.y) {
        return MIN_SIZE.y;
    }
    // Più altezza non toglie mai posto al drone: si cerca il punto per bisezione,
    // fino al mezzo pixel, e si arrotonda per eccesso.
    let (mut low, mut high) = (MIN_SIZE.y, HEIGHT_CAP);
    while high - low > 0.5 {
        let mid = (low + high) / 2.0;
        if fits(mid) {
            high = mid;
        } else {
            low = mid;
        }
    }
    high.ceil()
}

/// L'altezza da riservare al disegno nella larghezza `width` per il modo
/// `mode`, prima che una prova possa partire: quella in cui si impagina il caso
/// peggiore del modo ([`worst_fit`]: ogni etichetta alla sua misura più grande,
/// l'avviso più alto). Con quest'altezza nessuno stato di quel modo dà
/// [`INSUFFICIENT`]: il disegno non può sparire perché un motore è diventato
/// comandato. Se la finestra non la dà, la pagina tiene spenti i comandi di
/// avvio (piano, task 24 e 25).
pub fn reserved_height(
    painter: &Painter,
    width: f32,
    map: &Result<QuadMap, MapError>,
    mode: OutputMode,
    t: &Tokens,
) -> f32 {
    if width < MIN_SIZE.x {
        return f32::INFINITY;
    }
    let inner_width = width - 2.0 * MARGIN;
    match map {
        Ok(map) => height_for(width, &worst_fit(painter, inner_width, map, mode, t)),
        Err(err) => {
            let (title, body) = refused_galleys(painter, inner_width, err, t);
            refused_height(&title, &body).max(MIN_SIZE.y)
        }
    }
}

/// Che cosa [`draw_quad`] ha disegnato.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum QuadOutcome {
    /// Il drone, o il motivo di una mappa rifiutata, interi.
    Drawn,
    /// Solo la frase [`INSUFFICIENT`]: l'area è sotto [`MIN_SIZE`] o sotto
    /// [`needed_height`].
    Insufficient,
    /// Niente: l'area è sotto [`SENTENCE_MIN_SIZE`] e neanche la frase ci sta
    /// intera.
    TooSmall,
}

/// Solo la frase [`INSUFFICIENT`], in alto a sinistra, a capo nell'area; niente
/// se non ci sta intera.
fn draw_insufficient(painter: &Painter, rect: Rect, t: &Tokens) -> QuadOutcome {
    if rect.width() < SENTENCE_MIN_SIZE.x || rect.height() < SENTENCE_MIN_SIZE.y {
        return QuadOutcome::TooSmall;
    }
    let inner = rect.shrink(MARGIN);
    let text = compose(
        painter,
        &[(INSUFFICIENT, Face::Body.font(BODY_SIZE), t.tx2)],
        inner.width(),
    );
    if text.size().x > inner.width() || text.size().y > inner.height() {
        return QuadOutcome::TooSmall;
    }
    painter.galley(inner.left_top(), text, t.tx2);
    QuadOutcome::Insufficient
}

/// L'impaginazione che `draw_quad` userebbe, per i test.
#[cfg(test)]
fn arrangement(
    painter: &Painter,
    rect: Rect,
    scene: &QuadScene,
    t: &Tokens,
) -> Option<Arrangement> {
    let map = scene.map.as_ref().ok()?;
    let p = prepare(painter, rect.width() - 2.0 * MARGIN, map, scene, t);
    choose(rect, &p.fit).map(|(kind, _)| kind)
}

/// Disegna il Quad X di `scene` nell'area `rect`, senza uscirne: il drone visto
/// dall'alto con il muso in alto e "AVANTI", le etichette dei motori, l'avviso
/// se le uscite non si sanno, la legenda in fondo. Con la mappa rifiutata, solo
/// il motivo. Se l'area è sotto [`MIN_SIZE`] o sotto [`needed_height`], solo
/// [`INSUFFICIENT`]; sotto [`SENTENCE_MIN_SIZE`], niente. Niente si disegna a
/// metà e niente si taglia; il risultato dice che cosa c'è.
pub fn draw_quad(painter: &Painter, rect: Rect, scene: &QuadScene, t: &Tokens) -> QuadOutcome {
    let painter = painter.with_clip_rect(rect);
    let inner = rect.shrink(MARGIN);
    if rect.width() < MIN_SIZE.x || rect.height() < MIN_SIZE.y {
        return draw_insufficient(&painter, rect, t);
    }
    let map = match scene.map {
        Ok(map) => map,
        Err(err) => {
            let (title, body) = refused_galleys(&painter, inner.width(), err, t);
            if refused_height(&title, &body) > rect.height() {
                return draw_insufficient(&painter, rect, t);
            }
            draw_refused(&painter, inner, title, body, t);
            return QuadOutcome::Drawn;
        }
    };
    let p = prepare(&painter, inner.width(), map, scene, t);
    let Some(lay) = layout(rect, &p.fit) else {
        return draw_insufficient(&painter, rect, t);
    };
    draw_drone(&painter, &lay, map, &p, t);
    p.nose.paint(&painter, lay.nose);
    for (block, at) in p.blocks.iter().zip(&lay.blocks) {
        block.paint(&painter, *at);
    }
    let mut y = inner.bottom() - p.fit.legend_h;
    if let Some(warning) = &p.warning {
        warning.paint(&painter, Pos2::new(inner.left(), y));
        y += warning.size().y + LEGEND_GAP;
    }
    painter.galley(Pos2::new(inner.left(), y), p.legend.clone(), t.tx2);
    QuadOutcome::Drawn
}

#[cfg(test)]
mod tests {
    use std::collections::HashMap;

    use eframe::egui::epaint::{ClippedShape, ColorMode, Primitive};
    use eframe::egui::{self, pos2, vec2, Pos2, RawInput, Shape};
    use gc_core::calc::motors::quad_map;
    use gc_core::sim::bench_params;

    use super::*;
    use crate::theme::{self, ThemeKind};

    type Params = HashMap<String, f32>;

    /// La scheda al banco del 01/12: Motor1-4 su OUT1-4, `MOT_PWM_MIN` 1000.
    fn bench() -> Params {
        bench_params().into_iter().collect()
    }

    /// La mappa dai parametri del banco con `changes` (`None` toglie il parametro).
    fn map_with(changes: &[(&str, Option<f32>)]) -> Result<QuadMap, MapError> {
        let mut p = bench();
        for (name, value) in changes {
            match value {
                Some(v) => p.insert((*name).to_string(), *v),
                None => p.remove(*name),
            };
        }
        quad_map(&p)
    }

    fn complete() -> QuadMap {
        quad_map(&bench()).expect("la mappa del banco è completa")
    }

    /// Le uscite 1-8 tutte a 1000 µs (il minimo), con `high` a 1100.
    fn outputs_with(high: &[u8]) -> [u16; RAW_OUTPUTS] {
        let mut out = [1000, 1000, 1000, 1000, 0, 0, 0, 0];
        for n in high {
            out[usize::from(*n) - 1] = 1100;
        }
        out
    }

    fn fresh(values: [u16; RAW_OUTPUTS]) -> LiveOutputs {
        LiveOutputs::Received {
            values,
            age: Duration::from_millis(100),
        }
    }

    use LetterOutput::{Commanded, Idle, NotVisible};

    #[test]
    fn active_is_above_pwm_min() {
        let map = complete();
        let out = [1100, 1000, 1000, 1000, 0, 0, 0, 0];
        let l = Letter::ALL;
        assert_eq!(
            active_letters(&map, out, 1000),
            [
                (l[0], Commanded(1100)),
                (l[1], Idle),
                (l[2], Idle),
                (l[3], Idle)
            ]
        );
        assert_eq!(
            active_letters(&map, outputs_with(&[4]), 1000)[1],
            (Letter::B, Commanded(1100))
        );
        // Al minimo esatto nessuna uscita è comandata.
        assert!(active_letters(&map, outputs_with(&[]), 1000)
            .iter()
            .all(|(_, o)| *o == Idle));
    }

    #[test]
    fn a_letter_is_commanded_idle_or_not_visible() {
        // Motor4 (B) anche su OUT8: comandata se una delle due sale, con la più alta.
        let map = map_with(&[("SERVO8_FUNCTION", Some(36.0))]).expect("mappa");
        let mut out = outputs_with(&[]);
        out[7] = 1250;
        assert_eq!(
            active_letters(&map, out, 1000)[1],
            (Letter::B, Commanded(1250))
        );
        // Senza uscita: mai comandata, e ferma (nessuna uscita la fa girare).
        let map = map_with(&[("SERVO4_FUNCTION", Some(0.0))]).expect("mappa");
        assert_eq!(
            active_letters(&map, outputs_with(&[1, 2, 3, 4]), 1000)[1],
            (Letter::B, Idle)
        );
        // Solo su OUT12, che G-Controller non legge: non visibile, mai «ferma».
        let map = map_with(&[
            ("SERVO4_FUNCTION", Some(0.0)),
            ("SERVO12_FUNCTION", Some(36.0)),
        ])
        .expect("mappa");
        assert_eq!(
            active_letters(&map, outputs_with(&[]), 1000)[1],
            (Letter::B, NotVisible)
        );
        // Su OUT4 e OUT16: OUT4 si legge, quindi ferma o comandata.
        let map = map_with(&[("SERVO16_FUNCTION", Some(36.0))]).expect("mappa");
        assert_eq!(
            active_letters(&map, outputs_with(&[]), 1000)[1],
            (Letter::B, Idle)
        );
    }

    #[test]
    fn the_threshold_is_mot_pwm_min_only_when_the_firmware_accepts_it() {
        assert_eq!(pwm_threshold(Some(1000.0), Some(2000.0)), Ok(1000));
        assert_eq!(pwm_threshold(Some(1.0), Some(2.0)), Ok(1));
        assert_eq!(
            pwm_threshold(None, Some(2000.0)),
            Err(ThresholdError::Unread("MOT_PWM_MIN"))
        );
        assert_eq!(
            pwm_threshold(Some(1000.0), None),
            Err(ThresholdError::Unread("MOT_PWM_MAX"))
        );
        for (min, max) in [
            (0.0, 2000.0),
            (2000.0, 2000.0),
            (2100.0, 2000.0),
            (1000.5, 2000.0),
        ] {
            assert_eq!(
                pwm_threshold(Some(min), Some(max)),
                Err(ThresholdError::Invalid { min, max }),
                "{min} {max}"
            );
        }
        let nan = pwm_threshold(Some(f32::NAN), Some(2000.0));
        assert!(matches!(nan, Err(ThresholdError::Invalid { .. })));
        // La frase vale per ogni rifiuto, anche un valore non intero o NaN.
        for (min, max) in [(0.0, 2000.0), (1000.5, 2000.0), (f32::NAN, 2000.0)] {
            assert_eq!(
                threshold_text(ThresholdError::Invalid { min, max }),
                "Soglia non nota (MOT_PWM_MIN): il firmware vuole due interi con \
                 1 ≤ MOT_PWM_MIN < MOT_PWM_MAX."
            );
        }
        assert_eq!(
            threshold_text(ThresholdError::Unread("MOT_PWM_MAX")),
            "Soglia non nota (MOT_PWM_MIN): MOT_PWM_MAX non letto."
        );
    }

    #[test]
    fn the_numbers_of_the_warning_are_found() {
        assert_eq!(
            numeric_runs("da 44,4 s (limite 1 s): b, c"),
            [
                ("da ", false),
                ("44,4", true),
                (" s (limite ", false),
                ("1", true),
                (" s): b, c", false)
            ]
        );
        assert_eq!(numeric_runs("oltre 60"), [("oltre ", false), ("60", true)]);
        assert_eq!(numeric_runs("niente"), [("niente", false)]);
        assert_eq!(numeric_runs(""), []);
    }

    /// Le parole dell'uscita comandata: nella prova motori sempre «Uscita
    /// comandata»; negli ESC «al massimo» solo a `MOT_PWM_MAX`, «sopra il massimo»
    /// oltre, «sopra il minimo» sotto o senza `MOT_PWM_MAX`.
    #[test]
    fn the_words_of_a_commanded_output() {
        let words = |mode, us, max| commanded_words(mode, us, max).0;
        for max in [None, Some(1000.0), Some(2000.0), Some(3000.0)] {
            assert_eq!(words(OutputMode::MotorTest, 2000, max), COMMANDED);
        }
        let esc = OutputMode::EscCalibration;
        assert_eq!(words(esc, 2000, Some(2000.0)), AT_MAX);
        assert_eq!(words(esc, 2001, Some(2000.0)), ABOVE_MAX);
        assert_eq!(words(esc, 1999, Some(2000.0)), ABOVE_MIN);
        assert_eq!(words(esc, 2000, None), ABOVE_MIN);
        assert_eq!(commanded_words(esc, 2000, Some(2000.0)).2, ESC_NOTE);
        assert_eq!(commanded_words(OutputMode::MotorTest, 2000, None).2, "");
    }

    #[test]
    fn the_age_is_rounded_up_to_the_tenth() {
        assert_eq!(age_text(Duration::from_millis(1001)), "1,1");
        // Un'età appena oltre il limite, in microsecondi, non dice mai «1,0».
        assert_eq!(age_text(Duration::from_micros(1_000_500)), "1,1");
        assert_eq!(age_text(Duration::from_nanos(1_000_000_001)), "1,1");
        assert_eq!(age_text(Duration::from_millis(1100)), "1,1");
        assert_eq!(age_text(Duration::from_millis(2400)), "2,4");
        assert_eq!(age_text(Duration::from_millis(59_901)), "60,0");
        assert_eq!(age_text(Duration::from_secs(60)), "oltre 60");
        assert_eq!(age_text(Duration::from_secs(3600)), "oltre 60");
    }

    // ---- Disegno con i caratteri veri ----

    /// Un caso da disegnare.
    struct Case {
        name: String,
        map: Result<QuadMap, MapError>,
        outputs: LiveOutputs,
        pwm_min: Option<f32>,
        pwm_max: Option<f32>,
        mode: OutputMode,
        asked: Option<Letter>,
    }

    impl Case {
        fn scene(&self) -> QuadScene<'_> {
            QuadScene {
                map: &self.map,
                outputs: self.outputs,
                pwm_min: self.pwm_min,
                pwm_max: self.pwm_max,
                mode: self.mode,
                asked: self.asked,
            }
        }

        /// Lo stesso caso nella calibrazione degli ESC.
        fn esc(self) -> Case {
            Case {
                name: format!("{} (ESC)", self.name),
                mode: OutputMode::EscCalibration,
                ..self
            }
        }
    }

    fn case(
        name: &str,
        map: Result<QuadMap, MapError>,
        outputs: LiveOutputs,
        pwm_min: Option<f32>,
        asked: Option<Letter>,
    ) -> Case {
        Case {
            name: name.to_string(),
            map,
            outputs,
            pwm_min,
            pwm_max: Some(2000.0),
            mode: OutputMode::MotorTest,
            asked,
        }
    }

    /// Le uscite vecchie di 2,4 s, con A comandata (che non deve dirsi).
    fn stale() -> LiveOutputs {
        LiveOutputs::Received {
            values: outputs_with(&[1]),
            age: Duration::from_millis(2400),
        }
    }

    /// Il rifiuto più lungo: con `SERVO_32_ENABLE` 1, 22 uscite non lette a coppie
    /// (1, 2, 4, 5 … 31, 32) fra quelle lette, che il messaggio non può raccogliere
    /// in intervalli.
    fn worst_refusal() -> Result<QuadMap, MapError> {
        let names: Vec<(String, Option<f32>)> = (1..=32u8)
            .map(|n| (format!("SERVO{n}_FUNCTION"), (n % 3 == 0).then_some(0.0)))
            .collect();
        let mut changes: Vec<(&str, Option<f32>)> =
            names.iter().map(|(n, v)| (n.as_str(), *v)).collect();
        changes.push(("SERVO_32_ENABLE", Some(1.0)));
        map_with(&changes)
    }

    /// Ogni stato del disegno.
    fn cases() -> Vec<Case> {
        let idle = fresh(outputs_with(&[]));
        let mut cases = vec![
            case("completa", Ok(complete()), idle, Some(1000.0), None),
            case(
                "senza dati",
                Ok(complete()),
                LiveOutputs::Missing,
                Some(1000.0),
                None,
            ),
            case(
                "senza uscita",
                map_with(&[("SERVO4_FUNCTION", Some(0.0))]),
                idle,
                Some(1000.0),
                Some(Letter::B),
            ),
            case(
                "due uscite",
                map_with(&[("SERVO16_FUNCTION", Some(36.0))]),
                fresh(outputs_with(&[4])),
                Some(1000.0),
                Some(Letter::B),
            ),
            case(
                "rifiutata",
                map_with(&[("SERVO5_FUNCTION", None)]),
                idle,
                Some(1000.0),
                None,
            ),
            case("rifiutata, la più lunga", worst_refusal(), idle, None, None),
            case(
                "MOT_PWM_MIN non letto",
                Ok(complete()),
                fresh(outputs_with(&[1])),
                None,
                None,
            ),
            case(
                "MOT_PWM_MIN 0",
                Ok(complete()),
                fresh(outputs_with(&[1])),
                Some(0.0),
                None,
            ),
            case(
                "uscite vecchie",
                Ok(complete()),
                stale(),
                Some(1000.0),
                Some(Letter::A),
            ),
            Case {
                pwm_max: None,
                ..case(
                    "MOT_PWM_MAX non letto",
                    Ok(complete()),
                    fresh(outputs_with(&[1])),
                    Some(1000.0),
                    Some(Letter::C),
                )
            },
            // I tre motivi delle uscite non note anche nella calibrazione degli ESC.
            case(
                "uscite vecchie",
                Ok(complete()),
                stale(),
                Some(1000.0),
                Some(Letter::D),
            )
            .esc(),
            case(
                "senza dati",
                Ok(complete()),
                LiveOutputs::Missing,
                Some(1000.0),
                Some(Letter::B),
            )
            .esc(),
            case(
                "MOT_PWM_MIN 0",
                Ok(complete()),
                fresh([2000, 2000, 2000, 2000, 0, 0, 0, 0]),
                Some(0.0),
                None,
            )
            .esc(),
            case(
                "tutte comandate",
                Ok(complete()),
                fresh(outputs_with(&[1, 2, 3, 4])),
                Some(1000.0),
                Some(Letter::A),
            ),
            case(
                "calibrazione",
                Ok(complete()),
                fresh([2000, 2000, 2000, 2000, 0, 0, 0, 0]),
                Some(1000.0),
                None,
            )
            .esc(),
        ];
        let map = complete();
        for slot in &map.slots {
            let out = slot.output().expect("un'uscita");
            cases.push(case(
                &format!("{} comandata", slot.letter.name()),
                Ok(map.clone()),
                fresh(outputs_with(&[out])),
                Some(1000.0),
                Some(slot.letter),
            ));
        }
        cases
    }

    /// Le aree del disegno: la colonna stretta (260 px) alta quanto chiede lo
    /// stato più lungo (la calibrazione degli ESC, circa 345 px), la colonna
    /// larga del piano, e le colonne principali delle pagine dei motori: a
    /// 1360×860 la principale da 636 px meno i margini del pannello (604 px),
    /// alta quanto resta sotto la mappa dei passi; a 1000×640 la colonna unica
    /// da 724 px (692 px) con l'altezza della finestra minima.
    const SIZES: [(f32, f32); 4] = [
        (260.0, 360.0),
        (600.0, 520.0),
        (604.0, 360.0),
        (692.0, 250.0),
    ];

    struct Drawn {
        text: String,
        rect: Rect,
        clip: Rect,
        elided: bool,
        /// Il colore del primo pezzo del testo.
        color: Color32,
    }

    /// Una forma disegnata, per il controllo dei testi: un rettangolo pieno,
    /// tratti, una superficie piena, un anello.
    enum Geom {
        Box(Rect),
        Segs(Vec<(Pos2, Pos2)>, f32),
        Poly(Vec<Pos2>),
        Ring(Pos2, f32, f32),
    }

    struct Scene {
        texts: Vec<Drawn>,
        shapes: Vec<Geom>,
        /// L'ingombro dei triangoli d'avviso (`Icon::Alert`: contorno chiuso di tre
        /// punti).
        triangles: Vec<Rect>,
        /// Le spezzate aperte, con il numero di punti, l'ingombro e il colore del
        /// tratto (l'impulso PWM è una spezzata aperta di sei punti).
        polylines: Vec<(usize, Rect, Color32)>,
    }

    fn path_segs(points: &[Pos2], closed: bool) -> Vec<(Pos2, Pos2)> {
        let mut segs: Vec<(Pos2, Pos2)> = points.windows(2).map(|w| (w[0], w[1])).collect();
        if closed && points.len() > 2 {
            segs.push((points[points.len() - 1], points[0]));
        }
        segs
    }

    fn collect(shape: &Shape, clip: Rect, out: &mut Scene) {
        match shape {
            Shape::Vec(shapes) => shapes.iter().for_each(|s| collect(s, clip, out)),
            Shape::Noop => {}
            Shape::Text(text) => {
                if !text.galley.text().trim().is_empty() {
                    out.texts.push(Drawn {
                        text: text.galley.text().to_string(),
                        rect: text.visual_bounding_rect(),
                        clip,
                        elided: text.galley.elided,
                        color: text
                            .galley
                            .job
                            .sections
                            .first()
                            .map_or(text.fallback_color, |s| s.format.color),
                    });
                }
            }
            Shape::LineSegment { points, stroke } => out
                .shapes
                .push(Geom::Segs(vec![(points[0], points[1])], stroke.width)),
            Shape::Path(p) => {
                if p.closed && p.points.len() == 3 && p.fill == Color32::TRANSPARENT {
                    out.triangles.push(Rect::from_points(&p.points));
                }
                if !p.closed {
                    if let ColorMode::Solid(color) = p.stroke.color {
                        out.polylines
                            .push((p.points.len(), Rect::from_points(&p.points), color));
                    }
                }
                if p.closed && p.fill != Color32::TRANSPARENT {
                    out.shapes.push(Geom::Poly(p.points.clone()));
                }
                if p.stroke.width > 0.0 {
                    out.shapes
                        .push(Geom::Segs(path_segs(&p.points, p.closed), p.stroke.width));
                }
            }
            Shape::Circle(c) if c.fill == Color32::TRANSPARENT => {
                out.shapes
                    .push(Geom::Ring(c.center, c.radius, c.stroke.width));
            }
            other => {
                let rect = other.visual_bounding_rect();
                if rect.is_finite() && rect.min.x <= rect.max.x && rect.min.y <= rect.max.y {
                    out.shapes.push(Geom::Box(rect));
                }
            }
        }
    }

    /// Vero se il segmento tocca il rettangolo.
    fn hits(r: Rect, (a, b): (Pos2, Pos2)) -> bool {
        if (a.x < r.min.x && b.x < r.min.x)
            || (a.x > r.max.x && b.x > r.max.x)
            || (a.y < r.min.y && b.y < r.min.y)
            || (a.y > r.max.y && b.y > r.max.y)
        {
            return false;
        }
        if r.contains(a) || r.contains(b) {
            return true;
        }
        let cross =
            |p: Pos2, q: Pos2, s: Pos2| (q.x - p.x) * (s.y - p.y) - (q.y - p.y) * (s.x - p.x);
        let corners = [
            r.left_top(),
            r.right_top(),
            r.right_bottom(),
            r.left_bottom(),
        ];
        (0..4).any(|i| {
            let (c, d) = (corners[i], corners[(i + 1) % 4]);
            let (d1, d2) = (cross(a, b, c), cross(a, b, d));
            let (d3, d4) = (cross(c, d, a), cross(c, d, b));
            d1 * d2 <= 0.0 && d3 * d4 <= 0.0 && !(d1 == 0.0 && d2 == 0.0)
        })
    }

    fn inside(poly: &[Pos2], p: Pos2) -> bool {
        let mut odd = false;
        let n = poly.len();
        for i in 0..n {
            let (a, b) = (poly[i], poly[(i + n - 1) % n]);
            if (a.y > p.y) != (b.y > p.y) && p.x < (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x {
                odd = !odd;
            }
        }
        odd
    }

    /// Il testo `r` tocca la forma `g`: per un rettangolo pieno vale "dentro o
    /// fuori del tutto"; per tratti, superfici e anelli la geometria vera.
    fn clashes(r: Rect, g: &Geom) -> bool {
        match g {
            Geom::Box(b) => !(b.expand(0.5).contains_rect(r) || !b.intersects(r)),
            Geom::Segs(segs, w) => {
                let probe = r.expand(w / 2.0);
                segs.iter().any(|s| hits(probe, *s))
            }
            Geom::Poly(points) => {
                inside(points, r.center()) || path_segs(points, true).iter().any(|s| hits(r, *s))
            }
            Geom::Ring(c, radius, w) => {
                let dx = (r.min.x - c.x).max(0.0).max(c.x - r.max.x);
                let dy = (r.min.y - c.y).max(0.0).max(c.y - r.max.y);
                let near = dx.hypot(dy);
                let far = [
                    r.left_top(),
                    r.right_top(),
                    r.left_bottom(),
                    r.right_bottom(),
                ]
                .iter()
                .map(|p| (*p - *c).length())
                .fold(0.0, f32::max);
                near <= radius + w / 2.0 && far >= radius - w / 2.0
            }
        }
    }

    /// Un contesto con i caratteri veri e il tema `kind`, a `scale` pixel per punto.
    fn context(kind: ThemeKind, scale: f32) -> egui::Context {
        let ctx = egui::Context::default();
        ctx.set_pixels_per_point(scale);
        theme::install_fonts(&ctx);
        theme::apply(&ctx, kind);
        ctx
    }

    /// Quello che un disegno ha dato: le forme, i pixel per punto e l'altezza che
    /// `needed_height` chiede per la larghezza dell'area.
    struct Painted {
        shapes: Vec<ClippedShape>,
        ppp: f32,
        needed: f32,
        /// `reserved_height` del modo della scena, per la larghezza dell'area.
        reserved: f32,
        outcome: QuadOutcome,
        arrangement: Option<Arrangement>,
    }

    /// Disegna `scene` in `rect` (due giri: il primo applica i caratteri).
    fn paint(ctx: &egui::Context, kind: ThemeKind, rect: Rect, scene: &QuadScene) -> Painted {
        let t = theme::tokens(kind);
        let mut last = None;
        for _ in 0..2 {
            let input = RawInput {
                screen_rect: Some(Rect::from_min_size(Pos2::ZERO, vec2(1600.0, 1200.0))),
                ..Default::default()
            };
            let mut found = None;
            let mut output = ctx.run_ui(input, |ui| {
                let p = ui.painter();
                let needed = needed_height(p, rect.width(), scene, &t);
                let reserved = reserved_height(p, rect.width(), scene.map, scene.mode, &t);
                let arrangement = arrangement(p, rect, scene, &t);
                let outcome = draw_quad(p, rect, scene, &t);
                found = Some((needed, reserved, outcome, arrangement));
            });
            output.textures_delta.clear();
            let (needed, reserved, outcome, arrangement) = found.expect("un giro");
            last = Some(Painted {
                shapes: output.shapes,
                ppp: output.pixels_per_point,
                needed,
                reserved,
                outcome,
                arrangement,
            });
        }
        last.expect("due giri")
    }

    fn scene_of(shapes: &[ClippedShape]) -> Scene {
        let mut out = Scene {
            texts: Vec::new(),
            shapes: Vec::new(),
            triangles: Vec::new(),
            polylines: Vec::new(),
        };
        for s in shapes {
            collect(&s.shape, s.clip_rect, &mut out);
        }
        out
    }

    /// L'area del disegno, lontana dall'origine.
    fn area(w: f32, h: f32) -> Rect {
        Rect::from_min_size(pos2(30.0, 40.0), vec2(w, h))
    }

    /// Nessun testo esce dall'area o dal ritaglio, nessuno è accorciato, nessuno
    /// si sovrappone a un altro o tocca una forma.
    fn assert_clean(scene: &Scene, rect: Rect, what: &str) {
        let bound = rect.expand(0.5);
        for d in &scene.texts {
            assert!(
                bound.contains_rect(d.rect),
                "{what}: \"{}\" esce dall'area ({:?} in {rect:?})",
                d.text,
                d.rect
            );
            assert!(
                d.clip.expand(0.5).contains_rect(d.rect),
                "{what}: \"{}\" tagliato",
                d.text
            );
            assert!(
                !d.elided && !d.text.contains('…'),
                "{what}: \"{}\" accorciato",
                d.text
            );
            let r = d.rect.shrink(0.5);
            for g in &scene.shapes {
                assert!(
                    !clashes(r, g),
                    "{what}: \"{}\" ({:?}) tocca una forma",
                    d.text,
                    d.rect
                );
            }
        }
        for (i, a) in scene.texts.iter().enumerate() {
            for b in &scene.texts[i + 1..] {
                assert!(
                    !a.rect.shrink(0.5).intersects(b.rect.shrink(0.5)),
                    "{what}: \"{}\" e \"{}\" sovrapposti",
                    a.text,
                    b.text
                );
            }
        }
    }

    fn find<'a>(scene: &'a Scene, text: &str, what: &str) -> &'a Drawn {
        let found: Vec<&Drawn> = scene.texts.iter().filter(|d| d.text == text).collect();
        assert_eq!(
            found.len(),
            1,
            "{what}: \"{text}\" disegnato {} volte",
            found.len()
        );
        found[0]
    }

    /// In un'area che non basta c'è solo la frase, senza nessun'altra forma.
    fn assert_only_insufficient(scene: &Scene, what: &str) {
        assert_eq!(scene.texts.len(), 1, "{what}: testi oltre la frase");
        assert_eq!(scene.texts[0].text, INSUFFICIENT, "{what}");
        assert!(scene.shapes.is_empty(), "{what}: un disegno a metà");
    }

    /// Dove sta ogni motore sullo schermo, scritto a mano per la mappa del banco
    /// (senza `angle_deg` né `direction()`): (a destra, davanti).
    fn hand_written(letter: Letter) -> (bool, bool) {
        match letter {
            Letter::A => (true, true),
            Letter::B => (true, false),
            Letter::C => (false, false),
            Letter::D => (false, true),
        }
    }

    /// Ogni etichetta sta accanto al suo braccio, in tutte e due le impaginazioni:
    /// - il centro dell'etichetta e la lettera sull'elica stanno dalla parte
    ///   scritta a mano rispetto al centro del drone (la x di "AVANTI");
    /// - la lettera sta nel suo quadrante (la y rispetto alla media delle lettere);
    /// - le etichette dei motori davanti stanno più in alto di quelle dei motori
    ///   dietro, D sopra C e A sopra B;
    /// - nella stessa fascia, l'etichetta del motore a sinistra sta a sinistra.
    fn assert_beside_own_arm(scene: &Scene, map: &QuadMap, nose: Rect, what: &str) {
        let label = |l: Letter| {
            let slot = &map.slots[l.index()];
            find(scene, &slot.label(), what).rect.center()
        };
        let letter = |l: Letter| find(scene, l.name(), what).rect.center();
        let cx = nose.center().x;
        let cy = Letter::ALL.iter().map(|l| letter(*l).y).sum::<f32>() / 4.0;
        for l in Letter::ALL {
            let (right, front) = hand_written(l);
            let (at, on_prop) = (label(l), letter(l));
            assert_eq!(
                at.x > cx,
                right,
                "{what}: etichetta di {} dal lato sbagliato",
                l.name()
            );
            assert_eq!(
                on_prop.x > cx,
                right,
                "{what}: lettera {} dal lato sbagliato",
                l.name()
            );
            assert_eq!(
                on_prop.y < cy,
                front,
                "{what}: lettera {} capovolta",
                l.name()
            );
        }
        let (a, b, c, d) = (
            label(Letter::A),
            label(Letter::B),
            label(Letter::C),
            label(Letter::D),
        );
        assert!(
            a.y.max(d.y) < b.y.min(c.y),
            "{what}: etichette davanti non sopra"
        );
        assert!(d.y < c.y && a.y < b.y, "{what}: ordine dall'alto");
        assert!(d.x < a.x && c.x < b.x, "{what}: ordine da sinistra");
    }

    /// Quello che ogni caso deve dire, in parole, con i dati che ha.
    fn assert_says(scene: &Scene, c: &Case, t: &Tokens, what: &str) {
        let has = |s: &str| scene.texts.iter().any(|d| d.text.contains(s));
        let map = match &c.map {
            Err(e) => {
                find(scene, &format!("{e}."), what);
                find(scene, REFUSED, what);
                assert!(!has(NOSE) && !has(" · "), "{what}: un drone senza mappa");
                return;
            }
            Ok(map) => map,
        };
        let scene_def = c.scene();
        let usable = readings(&scene_def);
        let meaning = match c.mode {
            OutputMode::MotorTest => MEANING_TEST,
            OutputMode::EscCalibration => MEANING_ESC,
        };
        find(scene, &format!("{LEGEND} {meaning}"), what);
        assert_eq!(
            has(OUTPUTS_MISSING),
            c.outputs == LiveOutputs::Missing,
            "{what}: senza uscite"
        );
        assert_eq!(
            has(STALE),
            matches!(c.outputs, LiveOutputs::Received { age, .. } if age > OUTPUTS_MAX_AGE),
            "{what}: uscite vecchie"
        );
        assert_eq!(
            has(NO_THRESHOLD),
            matches!(&usable, Err(w) if w.starts_with(NO_THRESHOLD)),
            "{what}"
        );
        // Le uscite non note: un avviso in ambra con il triangolo accanto, sopra la
        // legenda; mai nel caso fresco.
        let legend = find(scene, &format!("{LEGEND} {meaning}"), what).rect;
        match &usable {
            Err(why) => {
                let warning = find(scene, why, what);
                assert_eq!(warning.color, t.warn, "{what}: avviso non in ambra");
                assert!(
                    warning.rect.max.y <= legend.min.y,
                    "{what}: avviso sotto la legenda"
                );
                let r = warning.rect;
                assert!(
                    scene.triangles.iter().any(|tri| {
                        tri.max.x <= r.min.x + 0.5
                            && r.min.x - tri.max.x <= GLYPH_GAP + 2.0
                            && tri.min.y < r.max.y
                            && r.min.y < tri.max.y
                    }),
                    "{what}: avviso senza il triangolo"
                );
            }
            Ok(_) => assert!(
                !has(STALE) && !has(OUTPUTS_MISSING) && !has(NO_THRESHOLD),
                "{what}: avviso con le uscite note"
            ),
        }
        assert_eq!(
            has(UNKNOWN),
            usable.is_err() && c.asked.is_some(),
            "{what}: «{UNKNOWN}» sulla lettera chiesta"
        );
        let nose = find(scene, NOSE, what).rect;
        assert_beside_own_arm(scene, map, nose, what);
        let commanded: Vec<(Letter, u16)> = match &usable {
            Ok((values, threshold)) => active_letters(map, *values, *threshold)
                .into_iter()
                .filter_map(|(l, o)| match o {
                    Commanded(us) => Some((l, us)),
                    _ => None,
                })
                .collect(),
            Err(_) => Vec::new(),
        };
        let lines: Vec<&Drawn> = scene
            .texts
            .iter()
            .filter(|d| {
                d.text.starts_with(COMMANDED)
                    || d.text.starts_with(AT_MAX)
                    || d.text.starts_with(ABOVE_MAX)
                    || d.text.starts_with(ABOVE_MIN)
            })
            .collect();
        assert_eq!(lines.len(), commanded.len(), "{what}: uscite comandate");
        // Ogni riga comandata ha l'impulso PWM subito a sinistra, alla sua
        // altezza: una spezzata aperta di sei punti in `acc`, mai un triangolo
        // chiuso (che si confonderebbe con l'avviso).
        let beside = |r: Rect, glyph: Rect| {
            glyph.max.x <= r.min.x + 0.5
                && r.min.x - glyph.max.x <= GLYPH_GAP + 3.0
                && glyph.min.y < r.max.y
                && r.min.y < glyph.max.y
        };
        for line in &lines {
            assert!(
                scene.polylines.iter().any(|(n, glyph, color)| *n == 6
                    && *color == t.acc
                    && beside(line.rect, *glyph)),
                "{what}: «{}» senza l'impulso PWM",
                line.text
            );
            assert!(
                !scene.triangles.iter().any(|tri| beside(line.rect, *tri)),
                "{what}: «{}» con un triangolo",
                line.text
            );
        }
        assert!(!has("In prova"), "{what}: «In prova»");
        // Le lettere: tutte e quattro, sulle eliche.
        for slot in &map.slots {
            find(scene, slot.letter.name(), what);
        }
        for slot in &map.slots {
            let label = find(scene, &slot.label(), what).rect;
            assert!(
                nose.max.y <= find(scene, slot.letter.name(), what).rect.min.y,
                "{what}"
            );
            let motor = format!("Motore {}", slot.motor);
            let asked = format!("{motor} · {ASKED}");
            let want = if c.asked == Some(slot.letter) {
                &asked
            } else {
                &motor
            };
            find(scene, want, what);
            if let Some((_, us)) = commanded.iter().find(|(l, _)| *l == slot.letter) {
                let text = match c.mode {
                    OutputMode::MotorTest => format!("{COMMANDED}: {us} µs"),
                    OutputMode::EscCalibration => format!("{AT_MAX}: {us} µs {ESC_NOTE}"),
                };
                let below = |line: Rect| {
                    line.min.y >= label.max.y - 0.5
                        && line.min.y - label.max.y < 40.0
                        && line.min.x < label.max.x
                        && label.min.x < line.max.x
                };
                assert!(
                    scene.texts.iter().any(|d| d.text == text && below(d.rect)),
                    "{what}: «{text}» di {} lontano dalla sua etichetta",
                    slot.letter.name()
                );
            }
            if c.asked == Some(slot.letter) && usable.is_err() {
                let unknown = find(scene, UNKNOWN, what).rect;
                assert!(
                    unknown.min.y >= label.max.y - 0.5
                        && unknown.min.y - label.max.y < 60.0
                        && unknown.min.x < label.max.x
                        && label.min.x < unknown.max.x,
                    "{what}: «{UNKNOWN}» lontano dall'etichetta di {}",
                    slot.letter.name()
                );
            }
            if slot.outputs.len() > 1 {
                find(scene, SEVERAL_OUTPUTS, what);
            }
            for n in slot
                .outputs
                .iter()
                .filter(|n| usize::from(**n) > RAW_OUTPUTS)
            {
                find(scene, &format!("OUT{n} {NOT_VISIBLE}"), what);
            }
        }
        assert_eq!(has(ASKED), c.asked.is_some(), "{what}: lettera chiesta");
    }

    /// Le forme non di testo stanno nell'area: niente è tagliato dal ritaglio.
    fn assert_nothing_clipped(shapes: &[ClippedShape], rect: Rect, what: &str) {
        fn walk(shape: &Shape, rect: Rect, what: &str) {
            match shape {
                Shape::Vec(shapes) => shapes.iter().for_each(|s| walk(s, rect, what)),
                Shape::Noop | Shape::Text(_) => {}
                other => {
                    let b = other.visual_bounding_rect();
                    assert!(
                        rect.expand(1e-3).contains_rect(b),
                        "{what}: forma tagliata {b:?} in {rect:?}"
                    );
                }
            }
        }
        shapes.iter().for_each(|s| walk(&s.shape, rect, what));
    }

    /// Disegna ogni caso in ogni area, con i due temi e a ogni scala di
    /// `testkit::SCALES`. Dove l'area basta (`needed_height`) il disegno è
    /// pulito, completo e detto in parole; dove non basta c'è solo la frase.
    /// Ogni stato sta nell'altezza riservata al suo modo (`reserved_height`).
    /// Con `all_supported` ogni caso deve starci.
    fn check_all(sizes: &[(f32, f32)], all_supported: bool) {
        let cases = cases();
        for kind in [ThemeKind::Dark, ThemeKind::Light] {
            let t = theme::tokens(kind);
            for scale in crate::testkit::SCALES {
                let ctx = context(kind, scale);
                for c in &cases {
                    for (w, h) in sizes {
                        let rect = area(*w, *h);
                        let painted = paint(&ctx, kind, rect, &c.scene());
                        let what = format!(
                            "{} {w}×{h} {kind:?} ×{scale} (chiede {}, riserva {})",
                            c.name, painted.needed, painted.reserved
                        );
                        assert!(
                            painted.needed <= painted.reserved,
                            "{what}: oltre la riserva"
                        );
                        let scene = scene_of(&painted.shapes);
                        assert_clean(&scene, rect, &what);
                        assert_nothing_clipped(&painted.shapes, rect, &what);
                        if painted.needed <= *h {
                            assert_eq!(painted.outcome, QuadOutcome::Drawn, "{what}");
                            assert_says(&scene, c, &t, &what);
                        } else {
                            assert!(!all_supported, "{what}: l'area non basta");
                            assert_eq!(painted.outcome, QuadOutcome::Insufficient, "{what}");
                            assert_only_insufficient(&scene, &what);
                        }
                    }
                }
            }
        }
    }

    /// Le frasi più lunghe degli ESC con la riga «Su più uscite», alle larghezze
    /// delle pagine, nell'altezza riservata, a ogni scala di `testkit::SCALES`: il
    /// disegno è pulito.
    #[test]
    fn two_outputs_in_the_esc_words_draw_clean() {
        let c = case(
            "due uscite, A e B comandate",
            map_with(&[("SERVO16_FUNCTION", Some(36.0))]),
            fresh(outputs_with(&[1, 4])),
            Some(1000.0),
            None,
        )
        .esc();
        for kind in [ThemeKind::Dark, ThemeKind::Light] {
            for scale in crate::testkit::SCALES {
                let ctx = context(kind, scale);
                for width in [602.0, 680.0, 690.0] {
                    let reserved = paint(&ctx, kind, area(width, MIN_SIZE.y), &c.scene()).reserved;
                    let rect = area(width, reserved);
                    let painted = paint(&ctx, kind, rect, &c.scene());
                    let what = format!("{width}×{reserved} {kind:?} ×{scale}");
                    assert_eq!(painted.outcome, QuadOutcome::Drawn, "{what}");
                    assert_clean(&scene_of(&painted.shapes), rect, &what);
                }
            }
        }
    }

    #[test]
    fn every_state_is_drawn_clean_and_in_words() {
        check_all(&SIZES, true);
    }

    #[test]
    fn labels_do_not_overlap() {
        // Le quattro etichette con i µs, nella colonna stretta (260 px, all'altezza
        // che il disegno chiede: con le parole "Uscita comandata" non bastano più
        // 260 px) e in quella larga (600×520).
        let map = Ok(complete());
        let scene = QuadScene {
            map: &map,
            outputs: fresh(outputs_with(&[1, 2, 3, 4])),
            pwm_min: Some(1000.0),
            pwm_max: Some(2000.0),
            mode: OutputMode::MotorTest,
            asked: None,
        };
        let ctx = context(ThemeKind::Dark, 1.0);
        let narrow = paint(&ctx, ThemeKind::Dark, area(260.0, MIN_SIZE.y), &scene).needed;
        assert!(narrow.is_finite() && narrow <= 300.0, "{narrow}");
        for (w, h) in [(260.0, narrow), (600.0, 520.0)] {
            let rect = area(w, h);
            let drawn = scene_of(&paint(&ctx, ThemeKind::Dark, rect, &scene).shapes);
            assert_clean(&drawn, rect, &format!("{w}×{h}"));
            assert_eq!(
                drawn
                    .texts
                    .iter()
                    .filter(|d| d.text.ends_with(" µs"))
                    .count(),
                4
            );
        }
    }

    /// La posizione sullo schermo scritta a mano, senza le formule del disegno, in
    /// tutte e due le impaginazioni (260×360 dà le fasce, 692×250 i lati): con la
    /// mappa del banco A in alto a destra, B in basso a destra, C in basso a
    /// sinistra, D in alto a sinistra; le frecce delle eliche in alto a destra e in
    /// basso a sinistra girano in senso antiorario (prodotto vettoriale dei raggi
    /// negativo con la y in basso), le altre in senso orario; "AVANTI" sopra tutte
    /// e quattro le lettere; ogni etichetta accanto al suo braccio.
    #[test]
    fn the_screen_positions_are_the_ones_the_pilot_sees() {
        for (w, h, kind) in [
            (260.0, 360.0, Arrangement::Bands),
            (692.0, 250.0, Arrangement::Sides),
        ] {
            screen_positions(w, h, kind);
        }
    }

    fn screen_positions(w: f32, h: f32, kind: Arrangement) {
        let map = Ok(complete());
        let scene = QuadScene {
            map: &map,
            outputs: fresh(outputs_with(&[1])),
            pwm_min: Some(1000.0),
            pwm_max: Some(2000.0),
            mode: OutputMode::MotorTest,
            asked: Some(Letter::A),
        };
        let ctx = context(ThemeKind::Dark, 1.0);
        let painted = paint(&ctx, ThemeKind::Dark, area(w, h), &scene);
        assert_eq!(painted.arrangement, Some(kind), "{w}×{h}");
        let drawn = scene_of(&painted.shapes);
        let label =
            |l: Letter| find(&drawn, &complete().slots[l.index()].label(), "etichetta").rect;
        let nose_rect = find(&drawn, NOSE, "posizione").rect;
        match kind {
            // A fasce le etichette di A e D stanno sopra «AVANTI», quelle di B e C
            // sotto il drone.
            Arrangement::Bands => {
                for l in [Letter::A, Letter::D] {
                    assert!(
                        label(l).max.y <= nose_rect.min.y + 0.5,
                        "{} non sopra",
                        l.name()
                    );
                }
                for l in [Letter::B, Letter::C] {
                    assert!(label(l).min.y > nose_rect.max.y, "{} non sotto", l.name());
                }
            }
            // Ai lati l'etichetta di A e B sta a destra della loro lettera, quella
            // di C e D a sinistra.
            Arrangement::Sides => {
                let letter = |l: Letter| find(&drawn, l.name(), "lettera").rect;
                for l in [Letter::A, Letter::B] {
                    assert!(
                        label(l).min.x > letter(l).max.x,
                        "{} non a destra",
                        l.name()
                    );
                }
                for l in [Letter::C, Letter::D] {
                    assert!(
                        label(l).max.x < letter(l).min.x,
                        "{} non a sinistra",
                        l.name()
                    );
                }
            }
        }
        assert_beside_own_arm(&drawn, &complete(), nose_rect, &format!("{w}×{h}"));
        let at = |name: &str| find(&drawn, name, "posizione").rect.center();
        let (a, b, c, d) = (at("A"), at("B"), at("C"), at("D"));
        let nose = find(&drawn, NOSE, "posizione").rect;
        let centre = Pos2::new(nose.center().x, (a.y + b.y + c.y + d.y) / 4.0);
        assert!(
            a.x > centre.x && a.y < centre.y,
            "A non in alto a destra: {a:?}"
        );
        assert!(
            b.x > centre.x && b.y > centre.y,
            "B non in basso a destra: {b:?}"
        );
        assert!(
            c.x < centre.x && c.y > centre.y,
            "C non in basso a sinistra: {c:?}"
        );
        assert!(
            d.x < centre.x && d.y < centre.y,
            "D non in alto a sinistra: {d:?}"
        );
        for p in [a, b, c, d] {
            assert!(nose.max.y < p.y, "AVANTI non sopra {p:?}");
        }
        let arcs: Vec<Vec<Pos2>> = open_paths(&painted.shapes)
            .into_iter()
            .filter(|p| p.len() == ARC_STEPS + 1)
            .collect();
        assert_eq!(arcs.len(), 8);
        for arc in arcs {
            let m = [a, b, c, d]
                .into_iter()
                .min_by(|p, q| (*p - arc[0]).length().total_cmp(&(*q - arc[0]).length()))
                .expect("quattro eliche");
            let turn: f32 = arc
                .windows(2)
                .map(|w| {
                    let (u, v) = (w[0] - m, w[1] - m);
                    u.x * v.y - u.y * v.x
                })
                .sum();
            let top_right_or_bottom_left = (m.x > centre.x) == (m.y < centre.y);
            assert_eq!(
                turn < 0.0,
                top_right_or_bottom_left,
                "l'elica in {m:?} gira al contrario"
            );
        }
    }

    /// Le spezzate aperte disegnate, in ordine.
    fn open_paths(shapes: &[ClippedShape]) -> Vec<Vec<Pos2>> {
        fn walk(shape: &Shape, out: &mut Vec<Vec<Pos2>>) {
            match shape {
                Shape::Vec(shapes) => shapes.iter().for_each(|s| walk(s, out)),
                Shape::Path(p) if !p.closed => out.push(p.points.clone()),
                _ => {}
            }
        }
        let mut out = Vec::new();
        shapes.iter().for_each(|s| walk(&s.shape, &mut out));
        out
    }

    /// Le frecce del verso girano come dice la mappa e hanno la punta in fondo,
    /// a ogni misura.
    #[test]
    fn arrows_follow_the_map() {
        let map = complete();
        let result = Ok(map.clone());
        let scene = QuadScene {
            map: &result,
            outputs: fresh(outputs_with(&[1])),
            pwm_min: Some(1000.0),
            pwm_max: Some(2000.0),
            mode: OutputMode::MotorTest,
            asked: Some(Letter::A),
        };
        let ctx = context(ThemeKind::Light, 1.0);
        for (w, h) in SIZES {
            let painted = paint(&ctx, ThemeKind::Light, area(w, h), &scene);
            let drawn = scene_of(&painted.shapes);
            let centres: Vec<(Pos2, &MotorSlot)> = map
                .slots
                .iter()
                .map(|s| (find(&drawn, s.letter.name(), "lettera").rect.center(), s))
                .collect();
            let paths = open_paths(&painted.shapes);
            let arcs: Vec<&Vec<Pos2>> = paths.iter().filter(|p| p.len() == ARC_STEPS + 1).collect();
            assert_eq!(arcs.len(), 8, "{w}×{h}: due frecce per elica");
            for arc in arcs {
                let (m, slot) = centres
                    .iter()
                    .min_by(|a, b| (a.0 - arc[0]).length().total_cmp(&(b.0 - arc[0]).length()))
                    .copied()
                    .expect("quattro eliche");
                let turn: f32 = arc
                    .windows(2)
                    .map(|p| {
                        let (a, b) = (p[0] - m, p[1] - m);
                        a.x * b.y - a.y * b.x
                    })
                    .sum();
                let want = match slot.spin {
                    Spin::Ccw => -1.0,
                    Spin::Cw => 1.0,
                };
                assert!(
                    turn * want > 0.0,
                    "{w}×{h}: {} gira al contrario",
                    slot.letter.name()
                );
                let end = arc[arc.len() - 1];
                assert!(
                    paths
                        .iter()
                        .any(|p| p.len() == 3 && (p[1] - end).length() < 1e-3),
                    "{w}×{h}: la freccia di {} non ha la punta in fondo",
                    slot.letter.name()
                );
            }
        }
    }

    /// Alla misura minima il disegno c'è; appena sotto, in larghezza o in
    /// altezza, solo la frase.
    #[test]
    fn below_the_minimum_size_only_the_sentence() {
        let map = Ok(complete());
        let scene = QuadScene {
            map: &map,
            outputs: fresh(outputs_with(&[])),
            pwm_min: Some(1000.0),
            pwm_max: Some(2000.0),
            mode: OutputMode::MotorTest,
            asked: None,
        };
        let ctx = context(ThemeKind::Dark, 1.0);
        let full =
            scene_of(&paint(&ctx, ThemeKind::Dark, area(MIN_SIZE.x, MIN_SIZE.y), &scene).shapes);
        find(&full, NOSE, "minima");
        // Sotto la minima, fino alla misura della frase: solo la frase, intera.
        for (w, h) in [
            (MIN_SIZE.x - 1.0, MIN_SIZE.y),
            (MIN_SIZE.x, MIN_SIZE.y - 1.0),
            (200.0, 120.0),
            (SENTENCE_MIN_SIZE.x, SENTENCE_MIN_SIZE.y),
        ] {
            for scale in [1.0, 2.0] {
                let ctx = context(ThemeKind::Dark, scale);
                let rect = area(w, h);
                let painted = paint(&ctx, ThemeKind::Dark, rect, &scene);
                let drawn = scene_of(&painted.shapes);
                let what = format!("{w}×{h} ×{scale}");
                assert_eq!(painted.outcome, QuadOutcome::Insufficient, "{what}");
                assert_clean(&drawn, rect, &what);
                assert_only_insufficient(&drawn, &what);
            }
        }
        // Sotto la misura della frase: niente, e il risultato lo dice.
        for (w, h) in [
            (SENTENCE_MIN_SIZE.x - 1.0, SENTENCE_MIN_SIZE.y),
            (SENTENCE_MIN_SIZE.x, SENTENCE_MIN_SIZE.y - 1.0),
            (120.0, 10.0),
        ] {
            let painted = paint(&ctx, ThemeKind::Dark, area(w, h), &scene);
            assert_eq!(painted.outcome, QuadOutcome::TooSmall, "{w}×{h}");
            assert!(painted.shapes.is_empty(), "{w}×{h}: disegnato qualcosa");
        }
    }

    /// A ogni larghezza da 260 a 720 px (passi di 10) e alle due scale, l'altezza
    /// che ogni stato chiede sta dentro quella riservata al suo modo: la riserva
    /// non dipende dai valori presi a campione (la spazzata l'aveva trovato a
    /// 300 px, con «Uscita comandata: 1100 µs» su una riga più larga).
    #[test]
    fn the_reserve_covers_every_state_at_every_width() {
        let cases = cases();
        let t = theme::tokens(ThemeKind::Dark);
        for scale in [1.0, 2.0] {
            let ctx = context(ThemeKind::Dark, scale);
            for _ in 0..2 {
                let mut output = ctx.run_ui(RawInput::default(), |ui| {
                    let p = ui.painter();
                    for width in (260..=720).step_by(10).map(|w| w as f32) {
                        for c in &cases {
                            let scene = c.scene();
                            let needed = needed_height(p, width, &scene, &t);
                            let reserved = reserved_height(p, width, scene.map, scene.mode, &t);
                            assert!(
                                needed <= reserved && reserved.is_finite(),
                                "{} {width} ×{scale}: chiede {needed}, riserva {reserved}",
                                c.name
                            );
                        }
                    }
                });
                output.textures_delta.clear();
            }
        }
    }

    /// Le scene vere (non `MotorState`) che possono chiedere più altezza: le
    /// quattro uscite a 2, 99, 999, 9999 e 65535 µs, nei due modi e negli ESC con
    /// `MOT_PWM_MAX` sotto, uguale e sopra; le uscite vecchie di `ages`; senza
    /// SERVO_OUTPUT_RAW; i tre motivi della soglia. Ognuna con ogni lettera
    /// chiesta e con nessuna.
    fn reserve_scenes(
        ages: &[Duration],
    ) -> Vec<(LiveOutputs, Option<f32>, Option<f32>, OutputMode)> {
        let at = |us: u16| LiveOutputs::Received {
            values: [us, us, us, us, 0, 0, 0, 0],
            age: Duration::ZERO,
        };
        let mut out = Vec::new();
        for mode in [OutputMode::MotorTest, OutputMode::EscCalibration] {
            for us in [2u16, 99, 999, 9999, u16::MAX] {
                let v = f32::from(us);
                for max in [v - 1.0, v, v + 1.0] {
                    out.push((at(us), Some(1.0), Some(max), mode));
                }
            }
            for age in ages {
                let stale = LiveOutputs::Received {
                    values: [1100, 1100, 1100, 1100, 0, 0, 0, 0],
                    age: *age,
                };
                out.push((stale, Some(1000.0), Some(2000.0), mode));
            }
            out.push((LiveOutputs::Missing, Some(1000.0), Some(2000.0), mode));
            for (min, max) in [
                (None, Some(2000.0)),
                (Some(1000.0), None),
                (Some(0.0), Some(2000.0)),
            ] {
                out.push((at(1100), min, max, mode));
            }
        }
        out
    }

    /// Ogni scena di `reserve_scenes` chiede al più l'altezza riservata al suo
    /// modo, alle larghezze `widths`, a ×1 e ×2.
    fn check_reserve(widths: &[f32], ages: &[Duration]) {
        let map = Ok(complete());
        let scenes = reserve_scenes(ages);
        let t = theme::tokens(ThemeKind::Dark);
        for scale in [1.0, 2.0] {
            let ctx = context(ThemeKind::Dark, scale);
            for _ in 0..2 {
                let mut output = ctx.run_ui(RawInput::default(), |ui| {
                    let p = ui.painter();
                    for &width in widths {
                        let reserve = |mode| reserved_height(p, width, &map, mode, &t);
                        let reserved = [
                            reserve(OutputMode::MotorTest),
                            reserve(OutputMode::EscCalibration),
                        ];
                        for (outputs, pwm_min, pwm_max, mode) in &scenes {
                            for asked in std::iter::once(None).chain(Letter::ALL.map(Some)) {
                                let scene = QuadScene {
                                    map: &map,
                                    outputs: *outputs,
                                    pwm_min: *pwm_min,
                                    pwm_max: *pwm_max,
                                    mode: *mode,
                                    asked,
                                };
                                let r = reserved[usize::from(*mode == OutputMode::EscCalibration)];
                                let needed = needed_height(p, width, &scene, &t);
                                assert!(
                                    needed <= r,
                                    "{width} ×{scale} {mode:?} {outputs:?} {pwm_min:?} {pwm_max:?} \
                                     {asked:?}: chiede {needed}, riserva {r}"
                                );
                            }
                        }
                    }
                });
                output.textures_delta.clear();
            }
        }
    }

    /// La riserva copre le scene vere più larghe e più alte, alla larghezza
    /// minima, a quelle delle pagine e a qualche larghezza in mezzo; le età
    /// provate sono le più larghe per numero di cifre ("4,4", "44,4") più gli
    /// estremi. La spazzata le prova tutte, a ogni larghezza.
    #[test]
    fn the_reserve_covers_the_real_scenes() {
        let ages = [1_100u64, 4_400, 9_900, 44_400, 59_901, 61_000].map(Duration::from_millis);
        check_reserve(&[260.0, 300.0, 400.0, 600.0, 604.0, 692.0, 720.0], &ages);
    }

    #[test]
    #[ignore = "spazzata completa: la lancia il coordinatore all'unione"]
    fn sweep_the_reserve_covers_the_real_scenes() {
        let widths: Vec<f32> = (260..=720).step_by(10).map(|w| w as f32).collect();
        let ages: Vec<Duration> = (11..=600u64)
            .map(|tenths| Duration::from_millis(tenths * 100))
            .chain([Duration::from_secs(61)])
            .collect();
        check_reserve(&widths, &ages);
    }

    /// Le aree che la pagina dei motori dà al disegno, misurate sulla pagina vera
    /// il 03/12/2026 (task 25, al 100 e al 200 %), con le due schede in cima (il
    /// segmentato e il suo spazio, 48 px), la barra dello STOP in fondo alta quanto
    /// lo stato più alto e la barra di scorrimento sempre a schermo: a 1000×640 la
    /// colonna unica, 680 px, con almeno 282 px visibili sopra la barra; a
    /// 1360×860 la colonna principale, 602 px, con almeno 568 px visibili. A
    /// 1000×860 la larghezza è quella di 1000×640 con più altezza. Con l'avviso di
    /// cambio scheda del guscio sopra la pagina (70 px) restano 212 e 498 px: a
    /// 1000×640 la riserva non ci sta e gli avvii sono spenti con il motivo, come
    /// sotto la fascia del joypad (`pages::motori`, prova
    /// `under_the_shell_notice_the_drawing_fits_only_at_1360`). Se la riserva non
    /// ci sta più, si segue la strada del task 24, passo 5.
    const PAGE_AREAS: [(f32, f32); 2] = [(680.0, 282.0), (602.0, 568.0)];

    /// Nella finestra minima e in quella di avvio le prove possono partire in
    /// ogni stato: l'altezza riservata di ciascun modo sta nell'area della pagina,
    /// nei due temi, al 100 % e al 200 %.
    #[test]
    fn the_reserve_fits_the_page_areas() {
        let map = Ok(complete());
        for kind in [ThemeKind::Dark, ThemeKind::Light] {
            let t = theme::tokens(kind);
            for scale in [1.0, 2.0] {
                let ctx = context(kind, scale);
                for _ in 0..2 {
                    let mut output = ctx.run_ui(RawInput::default(), |ui| {
                        for mode in [OutputMode::MotorTest, OutputMode::EscCalibration] {
                            for (w, h) in PAGE_AREAS {
                                let reserved = reserved_height(ui.painter(), w, &map, mode, &t);
                                assert!(
                                    reserved <= h,
                                    "{mode:?} {w}×{h} {kind:?} ×{scale}: riserva {reserved}"
                                );
                            }
                        }
                    });
                    output.textures_delta.clear();
                }
            }
        }
    }

    /// Nell'altezza riservata a un modo, alle larghezze delle pagine e alla
    /// minima, ogni stato di quel modo si disegna intero: anche quando un motore
    /// diventa comandato, mai la frase.
    #[test]
    fn every_state_fits_the_reserved_height_of_its_mode() {
        let ctx = context(ThemeKind::Light, 1.0);
        for mode in [OutputMode::MotorTest, OutputMode::EscCalibration] {
            for width in [MIN_SIZE.x, 600.0, 602.0, 604.0, 690.0, 692.0] {
                for c in cases()
                    .into_iter()
                    .filter(|c| c.mode == mode && c.map.is_ok())
                {
                    // La riserva dipende dalla mappa (righe come «Su più uscite»).
                    let reserved =
                        paint(&ctx, ThemeKind::Light, area(width, MIN_SIZE.y), &c.scene()).reserved;
                    assert!(reserved.is_finite(), "{} {mode:?} {width}", c.name);
                    let rect = area(width, reserved);
                    let painted = paint(&ctx, ThemeKind::Light, rect, &c.scene());
                    let what = format!("{} {mode:?} {width}×{reserved}", c.name);
                    assert_eq!(painted.outcome, QuadOutcome::Drawn, "{what}");
                    assert_clean(&scene_of(&painted.shapes), rect, &what);
                }
            }
        }
    }

    /// Il rifiuto più lungo sta intero all'altezza che `needed_height` chiede,
    /// nella larghezza minima; un pixel sotto, solo la frase.
    #[test]
    fn the_longest_refusal_is_whole_at_the_height_it_asks() {
        let map = worst_refusal();
        let text = match &map {
            Err(e) => format!("{e}."),
            Ok(_) => panic!("la mappa doveva essere rifiutata"),
        };
        assert!(!text.contains('…') && !text.contains("da SERVO"), "{text}");
        let scene = QuadScene {
            map: &map,
            outputs: LiveOutputs::Missing,
            pwm_min: None,
            pwm_max: None,
            mode: OutputMode::MotorTest,
            asked: None,
        };
        for scale in [1.0, 2.0] {
            let ctx = context(ThemeKind::Light, scale);
            let probe = paint(&ctx, ThemeKind::Light, area(MIN_SIZE.x, MIN_SIZE.y), &scene);
            let needed = probe.needed;
            assert!(needed.is_finite() && needed >= MIN_SIZE.y, "{needed}");
            let rect = area(MIN_SIZE.x, needed);
            let drawn = scene_of(&paint(&ctx, ThemeKind::Light, rect, &scene).shapes);
            assert_clean(&drawn, rect, "rifiuto");
            find(&drawn, &text, "rifiuto");
            if needed > MIN_SIZE.y {
                let rect = area(MIN_SIZE.x, needed - 1.0);
                assert_only_insufficient(
                    &scene_of(&paint(&ctx, ThemeKind::Light, rect, &scene).shapes),
                    "rifiuto un pixel sotto",
                );
            }
        }
    }

    /// Quello che egui dipinge (riempimenti, tratti, testi) resta nell'area, al
    /// più largo quanto la sfumatura dell'antialias (un pixel fisico).
    fn check_mesh(sizes: &[(f32, f32)]) {
        let cases = cases();
        for scale in [1.0, 2.0] {
            let ctx = context(ThemeKind::Dark, scale);
            for c in &cases {
                for (w, h) in sizes {
                    let rect = area(*w, *h);
                    let painted = paint(&ctx, ThemeKind::Dark, rect, &c.scene());
                    let bound = rect.expand(1.0 / painted.ppp);
                    for prim in ctx.tessellate(painted.shapes, painted.ppp) {
                        if let Primitive::Mesh(mesh) = prim.primitive {
                            for v in &mesh.vertices {
                                assert!(
                                    v.pos.x.is_finite()
                                        && v.pos.y.is_finite()
                                        && bound.contains(v.pos),
                                    "{} {w}×{h} ×{scale}: vertice {:?} fuori da {bound:?}",
                                    c.name,
                                    v.pos
                                );
                            }
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn the_painted_mesh_stays_in_the_rect() {
        check_mesh(&SIZES);
    }

    /// Tutte le aree da 260 a 720 px di larghezza e da 250 a 560 di altezza.
    fn sweep_sizes() -> Vec<(f32, f32)> {
        let mut sizes = Vec::new();
        for w in (260..=720).step_by(20) {
            for h in (250..=560).step_by(30) {
                sizes.push((w as f32, h as f32));
            }
        }
        sizes
    }

    #[test]
    #[ignore = "spazzata completa: la lancia il coordinatore all'unione"]
    fn sweep_every_state_is_drawn_clean() {
        check_all(&sweep_sizes(), false);
    }

    #[test]
    #[ignore = "spazzata completa: la lancia il coordinatore all'unione"]
    fn sweep_the_painted_mesh_stays_in_the_rect() {
        check_mesh(&sweep_sizes());
    }
}
