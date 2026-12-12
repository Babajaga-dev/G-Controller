//! La rotazione guidata: la sfera con la maschera della bussola seguita
//! (`guide_compass`: la prima della sessione ancora in raccolta), accanto la guida dei movimenti (il figurino
//! con l'assetto vero e la freccia, la frase, le zone coperte e il ritmo), per
//! ogni bussola l'avanzamento della scheda, il suggerimento "verso dove" e la
//! barra del ritmo.
//!
//! L'avanzamento è quello della scheda (`completion_pct`, che conta i
//! campioni): la scheda chiude ogni passo a 300 campioni, non a sfera piena,
//! e con un buon giro si coprono circa 55 settori su 80. La sfera dice solo
//! dove puntare dopo.

use eframe::egui::{
    vec2, Align2, CornerRadius, Label, Pos2, Rect, RichText, Sense, Stroke, StrokeKind, Ui,
    UiBuilder,
};
use gc_core::calc::compass::{board_sentence, describe_dev_id};
use gc_core::calc::geodesic::{covered_count, hint_to, SECTIONS};
use gc_core::calc::mag_guide::{
    next_section, vertical, zone_covered, Board, Guide, MagGuide, NoGuide, Vertical, Zone,
};
use gc_core::calib::mag::{MagProgress, STALE_AFTER, START_DELAY_S};
use mavlink::dialects::ardupilotmega::MagCalStatus;

use super::{model_field, MagSnapshot, MODEL_SOURCE};
use crate::calib_ui::{body_panel, chip_line, text, TagKind};
use crate::drone::guide_figure::{draw_guide_figure, GuideArrow};
use crate::fmt::{num, MISSING};
use crate::sphere::{draw_sphere, SphereScene};
use crate::theme::{Face, Tokens};
use crate::widgets::{self, Icon};

/// La fascia del ritmo di rotazione, in °/s (scelta della procedura).
pub const PACE_MIN_DPS: f32 = 30.0;
pub const PACE_MAX_DPS: f32 = 90.0;
/// Il fondo scala della barra del ritmo, in °/s.
const PACE_SCALE_DPS: f32 = 150.0;

/// Il ritmo di rotazione rispetto alla fascia.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Pace {
    Slow,
    Good,
    Fast,
}

/// Il ritmo per una velocità angolare di `rate_dps` °/s: dentro la fascia
/// 30-90 (estremi compresi) è giusto.
pub fn pace(rate_dps: f32) -> Pace {
    if rate_dps < PACE_MIN_DPS {
        Pace::Slow
    } else if rate_dps > PACE_MAX_DPS {
        Pace::Fast
    } else {
        Pace::Good
    }
}

/// Il modulo delle velocità angolari di ATTITUDE (rad/s), in °/s.
pub fn rate_dps(rates: [f32; 3]) -> f32 {
    rates.iter().map(|r| r * r).sum::<f32>().sqrt().to_degrees()
}

/// La riga dell'avanzamento di una bussola: "settori coperti 47/80 · 63 % ·
/// tentativo 1".
pub fn progress_text(p: &MagProgress) -> String {
    format!(
        "settori coperti {}/{SECTIONS} · {} % · tentativo {}",
        covered_count(&p.completion_mask),
        p.completion_pct,
        p.attempt
    )
}

/// Il passo della scheda in parole.
fn status_words(status: MagCalStatus) -> String {
    match status {
        MagCalStatus::MAG_CAL_WAITING_TO_START => format!(
            "La scheda aspetta l'avvio ({} s dopo il comando, scelta della procedura)",
            num(Some(f64::from(START_DELAY_S)), 0)
        ),
        MagCalStatus::MAG_CAL_RUNNING_STEP_ONE => "Passo 1 di 2 della scheda".to_string(),
        MagCalStatus::MAG_CAL_RUNNING_STEP_TWO => "Passo 2 di 2 della scheda".to_string(),
        other => board_sentence(other).map_or_else(
            || MISSING.to_string(),
            |s| s.trim_end_matches('.').to_string(),
        ),
    }
}

/// Lato minimo della sfera (`sphere::draw_sphere`) e larghezza della guida
/// dei movimenti accanto.
const SPHERE_MIN: f32 = 300.0;
const SPHERE_MAX: f32 = 380.0;
pub(super) const GUIDE_W: f32 = 264.0;
pub(super) const GAP: f32 = 18.0;
/// Altezza della barra dei settori e di quella del ritmo.
const BAR_H: f32 = 10.0;
/// Sotto questo angolo il settore è già sotto il campo; sopra il suo
/// supplementare basta mezzo giro in qualunque verso (scelta della
/// procedura).
const NEAR_DEG: f64 = 10.0;

/// Il lato della sfera in un pannello largo `width`, e se la guida dei
/// movimenti le sta accanto (altrimenti va sotto). Il lato non scende sotto
/// 300 (`sphere::draw_sphere`) finché il pannello è largo almeno quanto.
pub fn sphere_edge(width: f32) -> (f32, bool) {
    if width >= SPHERE_MIN + GAP + GUIDE_W {
        ((width - GAP - GUIDE_W).clamp(SPHERE_MIN, SPHERE_MAX), true)
    } else {
        (width.min(SPHERE_MAX), false)
    }
}

/// La verità sull'avanzamento, detta una volta.
pub const TRUTH: &str = "La scheda chiude ogni passo a 300 campioni, non a sfera piena: \
                         l'avanzamento è il suo. La sfera dice solo dove puntare dopo.";

/// Il pannello della rotazione guidata: la sfera e accanto (o sotto, senza
/// posto) la guida dei movimenti `g`, poi le bussole.
pub fn running_panel(ui: &mut Ui, t: &Tokens, s: &MagSnapshot, g: &GuideView) {
    body_panel(ui, t, "Rotazione guidata", |ui| {
        let (edge, side) = sphere_edge(ui.available_width());
        let next = next_of(s, g);
        let scene = scene(s, next);
        if side {
            ui.horizontal_top(|ui| {
                ui.spacing_mut().item_spacing.x = GAP;
                sphere(ui, t, &scene, edge);
                guide_panel(ui, t, s, g);
            });
        } else {
            sphere(ui, t, &scene, edge);
            guide_panel(ui, t, s, g);
        }
        compasses(ui, t, s);
        hint_lines(ui, t, s, next);
        text(ui, t, TRUTH, false);
        pace_row(ui, t, s);
        if s.mag.stale {
            let line = if s.mag.progress.is_empty() {
                "Nessun MAG_CAL_PROGRESS dopo l'avvio: la scheda non ha avviato la calibrazione"
                    .to_string()
            } else {
                format!(
                    "MAG_CAL_PROGRESS non arriva da {} s: controlla il flusso EXTRA3",
                    STALE_AFTER.as_secs()
                )
            };
            chip_line(ui, t, (Icon::Alert, t.warn, "Attenzione"), &line);
        }
    });
}

/// La bussola che sfera, guida e suggerimento seguono: la prima della
/// maschera della sessione che la scheda sta ancora calibrando (passo 1 o 2),
/// così finita una bussola si guida la successiva; se nessuna raccoglie, la
/// prima della maschera (di solito la 0, quella del campo di RAW_IMU; con
/// `COMPASS_USE` a 0 la successiva). `None` senza maschera.
pub fn guide_compass(s: &MagSnapshot) -> Option<u8> {
    let in_mask = |id: &u8| s.mag.mask & (1 << id) != 0;
    (0..8u8)
        .filter(in_mask)
        .find(|id| s.mag.progress.get(id).is_some_and(|p| collecting(p.status)))
        .or_else(|| (0..8u8).find(in_mask))
}

/// La maschera dei settori della bussola che la sfera segue.
fn guide_mask(s: &MagSnapshot) -> Option<[u8; 10]> {
    guide_compass(s)
        .and_then(|id| s.mag.progress.get(&id))
        .map(|p| p.completion_mask)
}

/// Il settore che sfera e suggerimento indicano: lo scoperto della zona
/// scelta dalla guida più vicino al campo (`mag_guide::next_section`); senza
/// zona (assetto assente, zone tutte coperte) il mancante più vicino al campo.
fn next_of(s: &MagSnapshot, g: &GuideView) -> Option<usize> {
    let target = g.guide().and_then(|x| x.target);
    let field = s.field.map(|f| f.map(f64::from));
    guide_mask(s).and_then(|m| next_section(&m, target, field))
}

/// La scena della sfera: la maschera di `guide_compass` e il settore `next`.
fn scene(s: &MagSnapshot, next: Option<usize>) -> SphereScene {
    SphereScene {
        mask: guide_mask(s),
        attitude: s.attitude.map(|a| (a.roll, a.pitch, a.yaw)),
        field_body: s.field.map(|f| f.map(f64::from)),
        next,
    }
}

fn sphere(ui: &mut Ui, t: &Tokens, scene: &SphereScene, edge: f32) {
    let (rect, _) = ui.allocate_exact_size(vec2(edge, edge), Sense::hover());
    draw_sphere(ui.painter(), rect, scene, t);
}

/// Per ogni bussola della sessione: avanzamento della scheda in cifre grandi,
/// la barra dei settori e la riga dell'avanzamento.
fn compasses(ui: &mut Ui, t: &Tokens, s: &MagSnapshot) {
    let slots = s.slots();
    ui.spacing_mut().item_spacing.y = 6.0;
    for id in (0..8u8).filter(|id| s.mag.mask & (1 << id) != 0) {
        let name = slots.iter().find(|slot| slot.priority == id).map_or_else(
            || format!("Bussola {id}"),
            |slot| format!("Bussola {id}: {}", describe_dev_id(slot.dev_id)),
        );
        ui.add(
            Label::new(
                RichText::new(name)
                    .font(Face::Semibold.font(13.0))
                    .color(t.tx),
            )
            .wrap(),
        );
        let Some(p) = s.mag.progress.get(&id) else {
            text(ui, t, "In attesa di MAG_CAL_PROGRESS", false);
            continue;
        };
        ui.horizontal_wrapped(|ui| {
            ui.spacing_mut().item_spacing.x = 8.0;
            ui.label(
                RichText::new(format!("{} %", p.completion_pct))
                    .font(Face::NumStrong.font(20.0))
                    .color(t.tx),
            );
            ui.label(
                RichText::new("avanzamento della scheda")
                    .font(Face::Body.font(12.0))
                    .color(t.tx2),
            );
        });
        sectors_bar(ui, t, covered_count(&p.completion_mask));
        text(ui, t, &progress_text(p), false);
        text(ui, t, &status_words(p.status), false);
    }
}

/// La barra dei settori coperti su 80.
fn sectors_bar(ui: &mut Ui, t: &Tokens, covered: usize) {
    let width = ui.available_width().min(260.0);
    let (rect, _) = ui.allocate_exact_size(vec2(width, BAR_H), Sense::hover());
    let painter = ui.painter();
    painter.rect(
        rect,
        CornerRadius::same(3),
        t.inset,
        Stroke::new(1.0, t.line),
        StrokeKind::Inside,
    );
    let share = covered as f32 / SECTIONS as f32;
    let filled = Rect::from_min_size(rect.min, vec2(rect.width() * share.min(1.0), BAR_H));
    painter.rect_filled(filled, CornerRadius::same(3), t.acc);
}

/// Il suggerimento "verso dove" per il settore `next` della sfera, con
/// l'angolo che manca come riscontro.
fn hint_lines(ui: &mut Ui, t: &Tokens, s: &MagSnapshot, next: Option<usize>) {
    let mask = guide_mask(s);
    let field = s.field.map(|f| f.map(f64::from));
    let guide = guide_compass(s).map_or_else(|| MISSING.to_string(), |id| id.to_string());
    let line = match (mask, field) {
        (None, _) => format!("Suggerimento: in attesa di MAG_CAL_PROGRESS della bussola {guide}"),
        (Some(_), None) => {
            "Suggerimento: in attesa della lettura del campo magnetico (RAW_IMU)".to_string()
        }
        (Some(_), Some(f)) => match next.and_then(|n| hint_to(f, n)) {
            None => "Tutti i settori sono coperti: continua a girare finché la scheda non \
                     manda il rapporto"
                .to_string(),
            Some(h) if h.angle_deg < NEAR_DEG => format!(
                "{} · il settore è già sotto il campo: tienilo così, sta per coprirsi",
                h.text
            ),
            Some(h) if h.angle_deg > 180.0 - NEAR_DEG => format!(
                "{} · mancano circa {}°: gira il drone di mezzo giro, in qualunque verso",
                h.text,
                num(Some(h.angle_deg), 0)
            ),
            Some(h) => format!("{} · mancano circa {}°", h.text, num(Some(h.angle_deg), 0)),
        },
    };
    text(ui, t, &line, true);
    if let Some(line) = field_line(s) {
        text(ui, t, &line, false);
    }
    // Il campo di RAW_IMU è sempre quello della bussola 0 (ArduPilot master,
    // `GCS_MAVLINK::send_raw_imu`: `compass.get_field(0)`), anche quando la
    // sfera segue i settori di un'altra.
    let field_of = match guide_compass(s) {
        Some(id) if id != 0 => ", con il campo dalla bussola 0 (RAW_IMU)",
        _ => "",
    };
    text(
        ui,
        t,
        &format!(
            "Sfera, guida e suggerimento seguono la bussola {guide}{field_of}, calcolati \
             da G-Controller su ATTITUDE, RAW_IMU e MAG_CAL_PROGRESS: approssimati"
        ),
        false,
    );
}

/// La riga della linea del campo del modello, solo con il fix 3D e dentro il
/// modello; altrimenti la riga non c'è. Con l'inclinazione positiva la linea
/// scende verso nord, con quella negativa verso sud.
pub fn field_line(s: &MagSnapshot) -> Option<String> {
    let f = model_field(s)?.ok()?;
    let toward = if f.inclination_deg >= 0.0 {
        "nord"
    } else {
        "sud"
    };
    let zone = f
        .zone
        .text()
        .map_or_else(String::new, |z| format!(" · {z}"));
    Some(format!(
        "La linea del campo scende verso {toward} di {}° sotto l'orizzonte ({MODEL_SOURCE}){zone}",
        num(Some(f.inclination_deg.abs()), 1)
    ))
}

/// La velocità angolare di ATTITUDE in °/s; `None` senza o non finita.
fn rate_of(s: &MagSnapshot) -> Option<f32> {
    s.rates.map(rate_dps).filter(|r| r.is_finite())
}

/// La parola del ritmo con l'icona e il colore.
fn pace_look(t: &Tokens, rate: Option<f32>) -> (Icon, eframe::egui::Color32, &'static str) {
    match rate.map(pace) {
        Some(Pace::Slow) => (Icon::Alert, t.warn, "Lento"),
        Some(Pace::Good) => (Icon::Check, t.ok, "Giusto"),
        Some(Pace::Fast) => (Icon::Alert, t.warn, "Veloce"),
        None => (Icon::Dash, t.off, MISSING),
    }
}

/// La barra del ritmo: |velocità angolare| di ATTITUDE contro la fascia
/// 30-90 °/s; la parola sta nella guida dei movimenti.
fn pace_row(ui: &mut Ui, t: &Tokens, s: &MagSnapshot) {
    let rate = rate_of(s);
    let line = format!(
        "Ritmo di rotazione {} °/s · fascia {}–{} °/s ({}) · ATTITUDE",
        num(rate.map(f64::from), 0),
        num(Some(f64::from(PACE_MIN_DPS)), 0),
        num(Some(f64::from(PACE_MAX_DPS)), 0),
        TagKind::Choice.text()
    );
    ui.add(Label::new(RichText::new(line).font(Face::Body.font(13.0)).color(t.tx)).wrap());
    let width = ui.available_width().min(260.0);
    let (rect, _) = ui.allocate_exact_size(vec2(width, BAR_H), Sense::hover());
    let painter = ui.painter();
    painter.rect(
        rect,
        CornerRadius::same(3),
        t.inset,
        Stroke::new(1.0, t.line),
        StrokeKind::Inside,
    );
    let x = |dps: f32| rect.left() + rect.width() * (dps / PACE_SCALE_DPS).clamp(0.0, 1.0);
    let band = Rect::from_x_y_ranges(x(PACE_MIN_DPS)..=x(PACE_MAX_DPS), rect.y_range());
    painter.rect_filled(band, CornerRadius::ZERO, t.line2);
    if let Some(r) = rate {
        let at = x(r);
        let marker = Rect::from_x_y_ranges(at - 1.5..=at + 1.5, rect.y_range());
        painter.rect_filled(marker, CornerRadius::ZERO, t.acc);
    }
}

// ---- La guida dei movimenti (task 21b) ----

/// Le misure fisse della guida: il figurino, la frase (due righe), la nota
/// (due righe), le zone (intestazione e tre righe da due) e il ritmo. Niente
/// si sposta quando la frase cambia.
const FIGURE_H: f32 = 200.0;
const SENTENCE_H: f32 = 44.0;
const NOTE_H: f32 = 38.0;
const ZONES_HEAD_H: f32 = 20.0;
const ZONE_ROW_H: f32 = 22.0;
const PACE_H: f32 = widgets::CHIP_HEIGHT;
const PACE_WORD_W: f32 = 100.0;
const ROW_GAP: f32 = 8.0;
const ZONE_ICON: f32 = 16.0;
/// L'altezza della guida.
const GUIDE_H: f32 = FIGURE_H
    + ROW_GAP
    + SENTENCE_H
    + ROW_GAP
    + NOTE_H
    + ROW_GAP
    + ZONES_HEAD_H
    + 3.0 * ZONE_ROW_H
    + ROW_GAP
    + PACE_H;
/// Le zone nella griglia, a coppie opposte per riga.
const GRID: [Zone; 6] = [
    Zone::Level,
    Zone::Upside,
    Zone::NoseDown,
    Zone::NoseUp,
    Zone::RightDown,
    Zone::LeftDown,
];
/// Il carattere della frase e della nota.
const SENTENCE_SIZE: f32 = 15.0;
const NOTE_SIZE: f32 = 13.0;

/// Quello che la guida mostra in un giro, calcolato una volta dalla pagina,
/// che tiene la memoria della guida (`MagGuide`): la bussola di
/// `guide_compass`, il suo passo e la sua maschera, l'assetto, il verso del
/// campo misurato e la guida del core. Solo dati veri: senza assetto o senza
/// campo il core dice quale manca.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct GuideView {
    pub compass: Option<u8>,
    pub status: Option<MagCalStatus>,
    pub mask: Option<[u8; 10]>,
    /// Rollio e beccheggio di ATTITUDE, in radianti.
    pub attitude: Option<(f32, f32)>,
    /// Il verso del campo di RAW_IMU nel mondo, che sceglie le parole delle
    /// zone; `None` senza assetto o senza campo.
    pub vertical: Option<Vertical>,
    /// La guida del core, o perché manca, mentre la scheda raccoglie i
    /// campioni della bussola seguita; `None` negli altri passi.
    pub outcome: Option<Result<Guide, NoGuide>>,
}

impl GuideView {
    /// La guida, se c'è.
    pub fn guide(&self) -> Option<Guide> {
        self.outcome.and_then(Result::ok)
    }
}

/// La scheda sta raccogliendo i campioni (passo 1 o 2).
fn collecting(status: MagCalStatus) -> bool {
    matches!(
        status,
        MagCalStatus::MAG_CAL_RUNNING_STEP_ONE | MagCalStatus::MAG_CAL_RUNNING_STEP_TWO
    )
}

/// La scheda ha finito con la bussola: né in attesa né al lavoro.
fn finished(status: MagCalStatus) -> bool {
    !collecting(status)
        && !matches!(
            status,
            MagCalStatus::MAG_CAL_NOT_STARTED | MagCalStatus::MAG_CAL_WAITING_TO_START
        )
}

/// La guida di questo giro: la memoria `memory` va avanti solo mentre la
/// scheda raccoglie i campioni della bussola seguita; quando la scheda ha
/// finito la guida si ferma, qualunque zona resti. Il campo è quello di
/// RAW_IMU (bussola 0), che scade con il suo flusso.
pub fn guide_view(memory: &mut MagGuide, s: &MagSnapshot) -> GuideView {
    let compass = guide_compass(s);
    let progress = compass.and_then(|id| s.mag.progress.get(&id).map(|p| (id, p)));
    let status = progress.map(|(_, p)| p.status);
    let mask = progress.map(|(_, p)| p.completion_mask);
    let attitude = s.attitude.map(|a| (a.roll, a.pitch));
    let roll_pitch = attitude.map(|(r, p)| (f64::from(r), f64::from(p)));
    let field = s.field.map(|f| f.map(f64::from));
    let guide = match progress {
        Some((id, p)) if collecting(p.status) => {
            let board = Board {
                compass: id,
                step: if p.status == MagCalStatus::MAG_CAL_RUNNING_STEP_TWO {
                    2
                } else {
                    1
                },
                attempt: p.attempt,
                completion_pct: p.completion_pct,
                mask: p.completion_mask,
            };
            Some(memory.update(&board, roll_pitch, field))
        }
        _ => None,
    };
    GuideView {
        compass,
        status,
        mask,
        attitude,
        vertical: vertical(roll_pitch, field),
        outcome: guide,
    }
}

/// La frase della guida, in grande.
pub fn guide_sentence(g: &GuideView) -> String {
    if g.compass.is_none() {
        return format!("{MISSING} Nessuna bussola da seguire");
    }
    match g.status {
        None => "In attesa dei settori della scheda".to_string(),
        Some(st) if collecting(st) => match g.outcome {
            Some(Ok(x)) => x.sentence().to_string(),
            Some(Err(why)) => why.sentence().to_string(),
            None => MISSING.to_string(),
        },
        Some(st) if finished(st) => "Fatto: la scheda ha finito, puoi fermarti".to_string(),
        Some(_) => "Aspetta: la scheda non ha ancora cominciato".to_string(),
    }
}

/// La nota sotto la frase: quale bussola la guida segue e il passo della
/// scheda in parole.
pub fn guide_note(g: &GuideView) -> String {
    let Some(id) = g.compass else {
        return "Nessuna bussola nella maschera della sessione".to_string();
    };
    let step = match g.status {
        None => "MAG_CAL_PROGRESS non ancora arrivato",
        Some(MagCalStatus::MAG_CAL_RUNNING_STEP_ONE) => "passo 1 di 2 della scheda",
        Some(MagCalStatus::MAG_CAL_RUNNING_STEP_TWO) => {
            "passo 2 di 2: la scheda raccoglie di nuovo i campioni"
        }
        Some(st) if finished(st) => "la scheda ha finito: la guida si ferma",
        Some(_) => "la scheda aspetta l'avvio",
    };
    format!("Bussola {id} · {step}")
}

/// La riga delle zone: "Zone coperte 3 di 6", "—" senza maschera. Con la
/// scheda riuscita le zone mancanti non sono una mancanza: lo dice.
pub fn zones_line(g: &GuideView) -> String {
    let k = g
        .mask
        .map(|m| GRID.iter().filter(|z| zone_covered(&m, **z)).count() as f64);
    let enough = if g.status == Some(MagCalStatus::MAG_CAL_SUCCESS) {
        " · alla scheda è bastato"
    } else {
        ""
    };
    format!("Zone coperte {} di {}{enough}", num(k, 0), GRID.len())
}

/// La freccia del core per il figurino.
fn arrow_of(g: &Guide) -> Option<GuideArrow> {
    let to32 = |v: [f64; 3]| v.map(|x| x as f32);
    g.turn.map(|turn| GuideArrow {
        axis: to32(turn.axis),
        from: to32(turn.from),
        angle_deg: turn.angle_deg as f32,
    })
}

/// Un testo che va a capo dentro la sua casella `slot`, ritagliato lì: se
/// non ci stesse, le prove lo vedrebbero uscire dal suo ritaglio.
fn slot_text(
    ui: &Ui,
    slot: Rect,
    s: &str,
    (face, size): (Face, f32),
    color: eframe::egui::Color32,
) {
    let painter = ui.painter().with_clip_rect(slot.intersect(ui.clip_rect()));
    let galley = painter.layout(s.to_string(), face.font(size), color, slot.width());
    painter.galley(slot.min, galley, color);
}

/// La guida dei movimenti, di misura fissa `GUIDE_W` × `GUIDE_H`: il
/// figurino con l'assetto vero e la freccia, la frase, la nota con la
/// bussola e il passo, le zone coperte con la spunta e la parola, il ritmo.
fn guide_panel(ui: &mut Ui, t: &Tokens, s: &MagSnapshot, g: &GuideView) {
    let (rect, _) = ui.allocate_exact_size(vec2(GUIDE_W, GUIDE_H), Sense::hover());
    let row = |top: f32, h: f32| Rect::from_min_size(Pos2::new(rect.left(), top), vec2(GUIDE_W, h));
    let figure = row(rect.top(), FIGURE_H);
    let sentence = row(figure.bottom() + ROW_GAP, SENTENCE_H);
    let note = row(sentence.bottom() + ROW_GAP, NOTE_H);
    let head = row(note.bottom() + ROW_GAP, ZONES_HEAD_H);
    let grid = row(head.bottom(), 3.0 * ZONE_ROW_H);
    let pace_rect = row(grid.bottom() + ROW_GAP, PACE_H);

    let painter = ui.painter();
    painter.rect(
        figure,
        CornerRadius::same(6),
        t.inset,
        Stroke::new(1.0, t.line),
        StrokeKind::Inside,
    );
    match g.attitude {
        Some(att) => {
            let arrow = g.guide().as_ref().and_then(arrow_of);
            draw_guide_figure(painter, figure.shrink(1.0), att, arrow, t);
        }
        None => {
            painter.text(
                figure.center(),
                Align2::CENTER_CENTER,
                MISSING,
                Face::NumStrong.font(28.0),
                t.tx3,
            );
        }
    }
    slot_text(
        ui,
        sentence,
        &guide_sentence(g),
        (Face::Semibold, SENTENCE_SIZE),
        t.tx,
    );
    slot_text(ui, note, &guide_note(g), (Face::Body, NOTE_SIZE), t.tx2);
    slot_text(ui, head, &zones_line(g), (Face::Semibold, NOTE_SIZE), t.tx);
    let half = GUIDE_W / 2.0;
    for (i, z) in GRID.iter().enumerate() {
        let cell = Rect::from_min_size(
            Pos2::new(
                grid.left() + half * (i % 2) as f32,
                grid.top() + ZONE_ROW_H * (i / 2) as f32,
            ),
            vec2(half, ZONE_ROW_H),
        );
        let done = g.mask.is_some_and(|m| zone_covered(&m, *z));
        let (icon, color) = if done {
            (Icon::Check, t.ok)
        } else {
            (Icon::Dash, t.off)
        };
        let icon_rect = Rect::from_center_size(
            Pos2::new(cell.left() + ZONE_ICON / 2.0, cell.center().y),
            vec2(ZONE_ICON, ZONE_ICON),
        );
        widgets::paint_icon(ui.painter(), icon_rect, icon, color);
        let word = Rect::from_min_max(
            Pos2::new(icon_rect.right() + 6.0, cell.top() + 2.0),
            cell.max,
        );
        slot_text(ui, word, z.word(g.vertical), (Face::Body, NOTE_SIZE), t.tx);
    }
    let rate = rate_of(s);
    let look = pace_look(t, rate);
    let word = Rect::from_min_size(pace_rect.min, vec2(PACE_WORD_W, PACE_H));
    // Una figlia senza far avanzare il cursore: la guida ha già il suo posto.
    let mut cell = ui.new_child(UiBuilder::new().max_rect(word));
    widgets::chip(&mut cell, look.1, look.0, look.2);
    let number = Rect::from_min_max(
        Pos2::new(pace_rect.left() + PACE_WORD_W, pace_rect.top() + 3.0),
        pace_rect.max,
    );
    slot_text(
        ui,
        number,
        &format!("{} °/s", num(rate.map(f64::from), 0)),
        (Face::Num, NOTE_SIZE),
        t.tx,
    );
}
