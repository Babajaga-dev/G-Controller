//! Il disegno del verso della scheda: otto tessere, una per rotazione in piano di
//! `AHRS_ORIENTATION`. Ogni tessera è il drone di `drone.rs` visto dall'alto, con il
//! muso in alto (lo stesso disegnatore delle altre pagine, nessun figurino nuovo),
//! e sopra la freccia della scheda (verso J5) girata dell'angolo del valore.
//!
//! Il senso della rotazione (orario visto dall'alto, come l'imbardata) è quello di
//! ArduPilot, verificato sul sorgente: `Vector3::rotate` (`AP_Math/vector3.cpp`),
//! `ROTATION_YAW_90` fa x = −y, y = x, cioè porta la freccia (1, 0) della scheda in
//! (0, 1) del corpo, a destra; `_rotate_and_correct_accel`
//! (`AP_InertialSensor_Backend.cpp`) lo applica da scheda a corpo.

use std::sync::Arc;

use eframe::egui::{
    self, vec2, Color32, CornerRadius, CursorIcon, Galley, Painter, Pos2, Rect, Sense, Stroke,
    StrokeKind, Ui,
};

use crate::drone::{draw_drone, project, Att, Camera, DroneStyle};
use crate::theme::{Face, Tokens};

/// Dall'alto con il muso in alto: l'azimut che porta Y (destra del drone) a destra
/// dello schermo, e un'elevazione quasi verticale (con 90° esatti la destra dello
/// schermo non sarebbe definita).
const AZIMUTH_DEG: f32 = 180.0;
const ELEVATION_DEG: f32 = 89.0;
/// Mezza estensione del disegno in unità di `drone.rs`: le eliche arrivano a 1,07,
/// il segno del muso a 1,25, con la prospettiva leggera.
const HALF_SPAN: f32 = 1.35;
/// La freccia della scheda: lunghezza, quota (sopra la piastra: NED, Z cresce in
/// basso), lunghezza e apertura della punta.
const ARROW_LEN: f32 = 0.7;
const ARROW_Z: f32 = -0.12;
const HEAD_LEN: f32 = 0.2;
const HEAD_OPEN_DEG: f32 = 30.0;
/// Il segno del muso: la punta e le due ali.
const NOSE_X: f32 = 1.25;
const NOSE_BACK: f32 = 0.17;
const NOSE_SIDE: f32 = 0.14;
/// Spessore della figura e della freccia.
const FIGURE_WIDTH: f32 = 1.3;
const ARROW_WIDTH: f32 = 2.4;
/// Margine, distanza fra le tessere, larghezza minima e figura al più grande.
const PAD: f32 = 10.0;
const GAP: f32 = 10.0;
const MIN_TILE: f32 = 104.0;
const MAX_FIGURE: f32 = 120.0;

/// Una tessera: il valore di `AHRS_ORIENTATION`, l'angolo, il nome dei metadati e
/// che cosa dice di sé.
pub(super) struct Tile<'a> {
    pub value: f32,
    pub yaw_deg: f32,
    pub name: &'a str,
    /// È il valore letto dalla scheda (ciano).
    pub current: bool,
    /// È il consigliato dal profilo (bordo magenta).
    pub recommended: bool,
    /// Si può scegliere (valore letto in piano e diverso da questa tessera).
    pub enabled: bool,
}

impl Tile<'_> {
    /// La parola di stato della tessera, mai il solo colore.
    pub(super) fn state_word(&self) -> &'static str {
        match (self.current, self.recommended) {
            (true, true) => "letto · consigliato",
            (true, false) => "letto",
            (false, true) => "consigliato",
            (false, false) => "",
        }
    }
}

/// L'inquadratura dall'alto in `rect`: il centro è il centro della tessera.
pub(super) fn camera(rect: Rect) -> Camera {
    Camera {
        az: AZIMUTH_DEG.to_radians(),
        el: ELEVATION_DEG.to_radians(),
        center: rect.center(),
        scale: rect.width().min(rect.height()) / 2.0 / HALF_SPAN,
    }
}

/// La punta della freccia della scheda nel riferimento del drone (X avanti, Y a
/// destra), per un'imbardata di `yaw_deg` gradi in senso orario dall'alto.
pub(super) fn arrow_tip(yaw_deg: f32) -> [f32; 2] {
    let (s, c) = yaw_deg.to_radians().sin_cos();
    [ARROW_LEN * c, ARROW_LEN * s]
}

/// Il drone visto dall'alto con la freccia della scheda di `yaw_deg` in `rect`.
pub(super) fn draw_figure(
    painter: &Painter,
    rect: Rect,
    yaw_deg: f32,
    ink: Color32,
    arrow: Color32,
    nose: Color32,
    plate: Color32,
) {
    let painter = painter.with_clip_rect(rect);
    let cam = camera(rect);
    let style = DroneStyle {
        color: ink,
        width: FIGURE_WIDTH,
        dashed: false,
        axes: false,
        ground: false,
        grid: Color32::TRANSPARENT,
        minor: ink,
        plate,
    };
    draw_drone(&painter, Att::from_roll_pitch(0.0, 0.0), &cam, style);
    let at = |x: f32, y: f32| project([x, y, ARROW_Z], &cam);
    // Il segno del muso: due ali ai lati della punta. `drone.rs` disegna il suo
    // triangolo del muso solo nella figura guida (`figure::draw_nose`, privata del
    // modulo, con i colori della posa), che qui non serve: basta un segno minimo.
    let tip = at(NOSE_X, 0.0);
    for side in [-NOSE_SIDE, NOSE_SIDE] {
        let wing = at(NOSE_X - NOSE_BACK, side);
        painter.line_segment([tip, wing], Stroke::new(FIGURE_WIDTH + 0.5, nose));
    }
    // La freccia della scheda: asta dal centro e punta a due ali.
    let [x, y] = arrow_tip(yaw_deg);
    let stroke = Stroke::new(ARROW_WIDTH, arrow);
    let head = at(x, y);
    painter.line_segment([at(0.0, 0.0), head], stroke);
    let yaw = yaw_deg.to_radians();
    for open in [-HEAD_OPEN_DEG, HEAD_OPEN_DEG] {
        let back = yaw + (180.0 + open).to_radians();
        let wing = at(x + HEAD_LEN * back.cos(), y + HEAD_LEN * back.sin());
        painter.line_segment([head, wing], stroke);
    }
}

/// Quante tessere per riga: quattro se ci stanno alla larghezza minima, altrimenti
/// due (otto tessere fanno due righe da quattro o quattro da due, mai righe sbilenche).
fn columns(width: f32, count: usize) -> usize {
    let four = 4.0 * MIN_TILE + 3.0 * GAP;
    if count > 0 && count.is_multiple_of(4) && width >= four {
        4
    } else {
        2
    }
}

/// Titolo, nome e parola di stato di una tessera, già composti.
type Words = (Arc<Galley>, Arc<Galley>, Arc<Galley>);

/// Le otto tessere in una griglia larga quanto `ui`. Dà il valore della tessera
/// scelta con un clic. Le tessere non scegliibili non rispondono al puntatore.
pub(super) fn tiles(ui: &mut Ui, t: &Tokens, specs: &[Tile]) -> Option<f32> {
    let width = ui.available_width();
    let cols = columns(width, specs.len());
    let tile_w = (width - GAP * (cols - 1) as f32) / cols as f32;
    let inner = (tile_w - 2.0 * PAD).max(1.0);
    let figure = inner.min(MAX_FIGURE);
    let painter = ui.painter().clone();
    let words: Vec<Words> = specs
        .iter()
        .map(|s| {
            let ink = if s.enabled || s.current { t.tx } else { t.tx3 };
            (
                painter.layout_no_wrap(format!("{}°", s.yaw_deg), Face::Num.font(15.0), ink),
                painter.layout_no_wrap(s.name.to_string(), Face::Body.font(12.0), t.tx2),
                painter.layout(
                    s.state_word().to_string(),
                    Face::Body.font(11.5),
                    t.tx2,
                    inner,
                ),
            )
        })
        .collect();
    let tallest = |pick: fn(&Words) -> f32| words.iter().map(pick).fold(0.0, f32::max);
    let title_h = tallest(|w| w.0.size().y);
    let name_h = tallest(|w| w.1.size().y);
    let state_h = tallest(|w| w.2.size().y);
    let height = PAD + figure + 6.0 + title_h + name_h + 2.0 + state_h + PAD;
    let rows = specs.len().div_ceil(cols);
    let total = vec2(
        width,
        rows as f32 * height + rows.saturating_sub(1) as f32 * GAP,
    );
    // Il posto delle tessere si chiede prima di disegnarle: se si spostano (o
    // compaiono) sotto il puntatore, un clic cominciato da poco non vale.
    let place = Rect::from_min_size(ui.cursor().min, total);
    let guard = crate::app::spot_guard(ui, t, guard_key(), place);
    let (area, _) = ui.allocate_exact_size(total, Sense::hover());
    let mut clicked = None;
    for (i, (spec, (title, name, state))) in specs.iter().zip(words).enumerate() {
        let (row, col) = (i / cols, i % cols);
        let origin = area.min + vec2(col as f32 * (tile_w + GAP), row as f32 * (height + GAP));
        let rect = Rect::from_min_size(origin, vec2(tile_w, height));
        let sense = if spec.enabled && !spec.current {
            Sense::click()
        } else {
            Sense::hover()
        };
        let response = ui.interact(rect, ui.scope_id().with(("verso", i)), sense);
        let hot = response.hovered() && sense == Sense::click();
        if guard.take(ui.ctx(), response.clicked()) {
            clicked = Some(spec.value);
        }
        if hot {
            ui.ctx().set_cursor_icon(CursorIcon::PointingHand);
        }
        paint_tile(&painter, t, rect, spec, hot);
        let fig = Rect::from_min_size(
            Pos2::new(rect.center().x - figure / 2.0, rect.top() + PAD),
            vec2(figure, figure),
        );
        // La freccia ha sempre un tono diverso dalla figura, oltre allo spessore.
        let (ink, arrow) = if spec.current {
            (t.acc, t.tx)
        } else if spec.enabled {
            (t.tx2, t.tx)
        } else {
            (t.tx3, t.tx2)
        };
        draw_figure(&painter, fig, spec.yaw_deg, ink, arrow, t.tx3, t.panel);
        let mut y = fig.bottom() + 6.0;
        painter.galley(Pos2::new(rect.left() + PAD, y), title, t.tx);
        y += title_h;
        painter.galley(Pos2::new(rect.left() + PAD, y), name, t.tx2);
        y += name_h + 2.0;
        let state_color = if spec.current { t.acc } else { t.tgt };
        painter.galley(Pos2::new(rect.left() + PAD, y), state, state_color);
    }
    clicked
}

/// La chiave della guardia dei clic delle tessere.
fn guard_key() -> egui::Id {
    egui::Id::NULL.with("telaio-verso")
}

/// Il fondo e i bordi di una tessera: il bordo magenta è del consigliato, quello
/// ciano del valore letto (dentro l'altro se è anche il consigliato).
fn paint_tile(painter: &Painter, t: &Tokens, rect: Rect, spec: &Tile, hot: bool) {
    let radius = CornerRadius::same(8);
    let fill = if spec.current { t.acc_soft } else { t.panel };
    let line = if hot { t.line2 } else { t.line };
    painter.rect(
        rect,
        radius,
        fill,
        Stroke::new(1.0, line),
        StrokeKind::Inside,
    );
    if spec.recommended {
        painter.rect_stroke(rect, radius, Stroke::new(2.0, t.tgt), StrokeKind::Inside);
    }
    if spec.current {
        let (frame, radius) = if spec.recommended {
            (rect.shrink(3.0), CornerRadius::same(5))
        } else {
            (rect, radius)
        };
        painter.rect_stroke(frame, radius, Stroke::new(2.0, t.acc), StrokeKind::Inside);
    }
}
