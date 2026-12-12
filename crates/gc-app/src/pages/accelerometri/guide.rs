//! La posa in 3D: la posa da raggiungere piena, il fantasma dell'assetto vero
//! del drone tratteggiato intorno allo stesso centro, l'arco della rotazione
//! che manca, una frase e l'angolo. Tutto dalla guida del core
//! (`calc::pose_guide`), con la stessa soglia della conferma; senza assetto
//! niente fantasma. Posti fissi: il riquadro del disegno, una riga per la
//! frase alta quanto la frase più lunga, l'angolo in una cella di larghezza
//! fissa, la legenda. L'inquadratura non cambia con l'assetto.

use eframe::egui::{vec2, Align2, CornerRadius, Pos2, Rect, Sense, Shape, Stroke, StrokeKind, Ui};
use gc_core::calc::pose::{AccelPose, PoseVerdict, PROCEDURE};
use gc_core::calc::pose_guide::{pose_guide, GuideKey, PoseGuide};
use gc_core::calc::V3;
use gc_core::calib::accel::{AccelOutcome, AccelPhase, AccelView};

use super::stage::{live_orientation, target};
use super::AccelSnapshot;
use crate::drone::figure::{draw_guide, GuideScene, Turn};
use crate::drone::DASH;
use crate::fmt::{num, MISSING};
use crate::theme::{Face, Tokens};
use crate::widgets::{self, paint_icon, Icon};

/// Il titolo del pannello nella colonna di supporto.
pub const TITLE: &str = "Posa in 3D";
/// Le due voci della legenda.
pub const LEGEND_TARGET: &str = "posa da raggiungere";
pub const LEGEND_GHOST: &str = "il tuo drone adesso";
/// La riga fissa sotto la legenda: il fantasma è la misura di adesso, senza
/// filtri, e con il drone in mano trema.
pub const SETTLE: &str = "Il fantasma si assesta quando il drone è fermo";
/// Sotto questa differenza fra gli angoli delle due IMU non si dice quale è
/// la più lontana.
const IMU_DIFF_DEG: f64 = 1.0;
/// La frase a sessione riuscita.
pub const ALL_DONE: &str = "Sei posizioni fatte";
/// Oltre questo angolo dalla posa l'arco non si disegna (scelta della
/// procedura): vicino agli opposti la rotazione più breve non è definita e
/// basta la frase («Gira il drone sul fianco destro»).
pub const ARC_MAX_DEG: f64 = 150.0;
/// L'altezza del pannello nella colonna di supporto: riquadro, frase e legenda.
pub const PANEL_BLOCK: f32 = 320.0;
/// Il riquadro del disegno non scende sotto questa altezza.
const VIEW_MIN: f32 = 40.0;
/// L'icona prima della frase, la distanza dalla frase e dalla cella
/// dell'angolo, lo spazio fra le righe.
const ICON: f32 = 16.0;
const ICON_GAP: f32 = 6.0;
const CELL_GAP: f32 = 10.0;
const ROW_GAP: f32 = 8.0;
/// Il campione di linea della legenda e le distanze fra le voci.
const SWATCH: f32 = 22.0;
const SWATCH_GAP: f32 = 6.0;
const ENTRY_GAP: f32 = 16.0;
/// La cella dell'angolo si misura su questo testo, il più largo possibile.
const WIDEST_ANGLE: &str = "180,0°";

/// Che cosa si guida: una posa, o niente perché le sei sono fatte.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Goal {
    Pose(AccelPose),
    Done,
}

/// La posa da raggiungere: quella che la scheda chiede; prima dell'avvio (e
/// dopo una fine non riuscita, da cui si riparte) la prima della sessione, in
/// piano; a sessione riuscita nessuna.
pub fn goal(view: &AccelView) -> Goal {
    match view.phase {
        AccelPhase::Pose { pose, .. } => Goal::Pose(pose),
        AccelPhase::Finished(AccelOutcome::Success) => Goal::Done,
        _ => Goal::Pose(AccelPose::Level),
    }
}

/// L'accelerazione misurata (IMU 1, mG) per la guida verso `pose`: durante la
/// posa la media del verdetto, la stessa misura della conferma, solo con dati
/// freschi; fuori dalla posa l'ultimo RAW_IMU del veicolo, che lo toglie quando
/// scade. Niente senza collegamento.
pub fn measured(s: &AccelSnapshot, pose: AccelPose) -> Option<V3> {
    if !s.board.connected {
        return None;
    }
    match s.accel.phase {
        AccelPhase::Pose { .. } => s
            .accel
            .verdict
            .as_ref()
            .filter(|v| v.pose == pose && s.accel.imu_live[0])
            .and_then(|v| v.imu[0].mean_mg),
        _ => s.imu[0].map(|i| i.acc_g.map(|a| f64::from(a) * 1000.0)),
    }
}

/// L'IMU più lontana dalla posa, quando le due non vanno d'accordo.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Worst {
    /// Indice dell'IMU più lontana (0 o 1).
    pub imu: usize,
    /// L'angolo dell'altra IMU, in gradi.
    pub other_deg: f64,
}

/// Quello che la guida mostra, calcolato una volta per giro.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GuideData {
    pub goal: Goal,
    /// La misura da cui viene il fantasma (IMU 1).
    pub acc_mg: Option<V3>,
    /// La guida del core, sulla IMU più lontana dalla posa, la stessa che
    /// blocca la conferma; `None` a sessione riuscita.
    pub guide: Option<PoseGuide>,
    /// Le due IMU a angoli diversi oltre `IMU_DIFF_DEG`.
    pub worst: Option<Worst>,
}

/// Il verdetto della posa `pose` in corso, se c'è e vale per questa posa.
fn verdict_of(s: &AccelSnapshot, pose: AccelPose) -> Option<&PoseVerdict> {
    match s.accel.phase {
        AccelPhase::Pose { .. } => s.accel.verdict.as_ref().filter(|v| v.pose == pose),
        _ => None,
    }
}

/// La guida della pagina su `s`.
pub fn data(s: &AccelSnapshot) -> GuideData {
    let goal = goal(&s.accel);
    match goal {
        Goal::Pose(pose) => {
            let acc_mg = measured(s, pose);
            let mut worst = None;
            let mut guide_acc = acc_mg;
            let mut blocked = false;
            // Senza la IMU 1 non c'è fantasma e la guida dice che mancano i dati.
            if let Some(v) = verdict_of(s, pose).filter(|_| acc_mg.is_some()) {
                // La conferma vuole tutte e due le IMU dentro la soglia: la
                // spunta segue il suo verdetto e l'angolo è quello della IMU
                // più lontana.
                blocked = !v.imu.iter().all(|c| c.angle_ok);
                let far = (0..2)
                    .filter(|i| s.accel.imu_live[*i])
                    .filter_map(|i| Some((i, v.imu[i].mean_mg?, v.imu[i].angle_deg?)))
                    .max_by(|a, b| a.2.total_cmp(&b.2));
                if let Some((i, mean, deg)) = far {
                    guide_acc = Some(mean);
                    worst = v.imu[1 - i]
                        .angle_deg
                        .filter(|o| (deg - o).abs() > IMU_DIFF_DEG)
                        .map(|other_deg| Worst { imu: i, other_deg });
                }
            }
            let mut guide = pose_guide(guide_acc, pose, &PROCEDURE);
            if blocked && guide.key == GuideKey::InPosition {
                // Una IMU senza angolo blocca la conferma: mai la spunta.
                guide.key = GuideKey::NoAttitude;
            }
            GuideData {
                goal,
                acc_mg,
                guide: Some(guide),
                worst,
            }
        }
        Goal::Done => GuideData {
            goal,
            acc_mg: None,
            guide: None,
            worst: None,
        },
    }
}

impl GuideData {
    /// La frase della guida.
    pub fn sentence(&self) -> &'static str {
        self.guide.map_or(ALL_DONE, |g| g.key.sentence())
    }

    /// L'angolo che manca, «34,0°»; «—» senza assetto, vuoto a sessione
    /// riuscita.
    pub fn angle(&self) -> String {
        match self.guide {
            Some(g) => g
                .angle_deg
                .map_or_else(|| MISSING.to_string(), |a| format!("{}°", num(Some(a), 1))),
            None => String::new(),
        }
    }

    /// Quale IMU dà l'angolo, a parole, quando le due differiscono; vuoto
    /// altrimenti.
    pub fn imu_note(&self) -> String {
        self.worst.map_or_else(String::new, |w| {
            format!(
                "Angolo dell'IMU {}, la più lontana (IMU {}: {}°)",
                w.imu + 1,
                2 - w.imu,
                num(Some(w.other_deg), 1)
            )
        })
    }

    /// Il fantasma è disegnato.
    fn ghost_shown(&self) -> bool {
        self.scene().is_some_and(|s| s.ghost.is_some())
    }

    /// In posizione, o le sei fatte: la spunta.
    fn reached(&self) -> bool {
        self.guide.is_none_or(|g| g.key == GuideKey::InPosition)
    }

    /// Il disegno: la posa, il fantasma (l'orientamento che la pagina dà al drone
    /// dal vivo, solo dalla gravità) e l'arco, se non si è già in posizione.
    pub fn scene(&self) -> Option<GuideScene> {
        let (Goal::Pose(pose), Some(g)) = (self.goal, self.guide) else {
            return None;
        };
        let ghost = self.acc_mg.and_then(|a| live_orientation(pose, a));
        let turn = match (g.key, g.axis, g.angle_deg) {
            (GuideKey::InPosition | GuideKey::NoAttitude, _, _) => None,
            (_, Some(axis), Some(a)) if a <= ARC_MAX_DEG => Some(Turn {
                axis,
                angle: a.to_radians(),
            }),
            _ => None,
        };
        Some(GuideScene {
            target: target(pose),
            ghost,
            turn,
        })
    }
}

fn sentence_font() -> eframe::egui::FontId {
    Face::Semibold.font(14.0)
}

fn angle_font() -> eframe::egui::FontId {
    Face::Num.font(14.0)
}

fn legend_font() -> eframe::egui::FontId {
    Face::Body.font(12.0)
}

/// Le misure fisse del blocco largo `width` (la cella dell'angolo, misurata sul
/// valore più largo, sta a destra): la larghezza della frase, l'altezza della
/// riga della frase (quella della frase più alta, così la riga non cambia
/// altezza con la frase) e della legenda (una riga, o due se le voci non ci
/// stanno).
struct Measures {
    text_w: f32,
    row: f32,
    legend: f32,
    legend_rows: bool,
    /// Le due righe di note sotto la legenda, alte quanto il testo più
    /// lungo a capo: la riga fissa del fantasma e quella della IMU.
    settle: f32,
    note: f32,
}

fn measures(ui: &Ui, width: f32) -> Measures {
    let painter = ui.painter();
    let wide = |text: &str, font| {
        painter
            .layout_no_wrap(text.to_string(), font, eframe::egui::Color32::WHITE)
            .size()
    };
    let cell = wide(WIDEST_ANGLE, angle_font())
        .x
        .max(wide(MISSING, angle_font()).x)
        .ceil();
    let text_w = (width - ICON - ICON_GAP - CELL_GAP - cell).max(1.0);
    let row = GuideKey::all()
        .into_iter()
        .map(GuideKey::sentence)
        .chain([ALL_DONE])
        .map(|s| {
            painter
                .layout(
                    s.to_string(),
                    sentence_font(),
                    eframe::egui::Color32::WHITE,
                    text_w,
                )
                .size()
                .y
        })
        .fold(ICON.max(wide(WIDEST_ANGLE, angle_font()).y), f32::max);
    let wrapped = |text: &str| {
        painter
            .layout(
                text.to_string(),
                legend_font(),
                eframe::egui::Color32::WHITE,
                width,
            )
            .size()
            .y
    };
    let widest_note = GuideData {
        goal: Goal::Done,
        acc_mg: None,
        guide: None,
        worst: Some(Worst {
            imu: 1,
            other_deg: 180.0,
        }),
    }
    .imu_note();
    let entry = |text: &str| SWATCH + SWATCH_GAP + wide(text, legend_font()).x;
    let line = wide(LEGEND_TARGET, legend_font()).y;
    let one_row = entry(LEGEND_TARGET) + ENTRY_GAP + entry(LEGEND_GHOST) <= width;
    Measures {
        text_w,
        row,
        legend: if one_row { line } else { 2.0 * line + 4.0 },
        legend_rows: !one_row,
        settle: wrapped(SETTLE),
        note: wrapped(&widest_note),
    }
}

/// L'altezza più piccola del blocco largo `width`: frase, legenda e riquadro
/// minimo.
pub fn min_height(ui: &Ui, width: f32) -> f32 {
    let m = measures(ui, width);
    VIEW_MIN + m.row + m.legend + m.settle + m.note + 4.0 * ROW_GAP
}

/// Il blocco della guida, largo quanto lo spazio e alto `height` (non meno di
/// `min_height`): la frase con l'icona e l'angolo, la legenda e sotto il
/// riquadro del disegno.
pub fn guide_block(ui: &mut Ui, t: &Tokens, d: &GuideData, height: f32) {
    let width = ui.available_width();
    let m = measures(ui, width);
    let height = height.max(min_height(ui, width));
    let (rect, _) = ui.allocate_exact_size(vec2(width, height), Sense::hover());
    let painter = ui.painter();
    // In cima, agli stessi posti qualunque sia l'altezza del blocco: la riga
    // della frase (icona, frase, angolo) e la legenda. Sotto, il riquadro del
    // disegno prende quello che resta.
    let row = Rect::from_min_size(rect.min, vec2(width, m.row));
    let (icon, icon_color, text_color) = match d.guide.map(|g| g.key) {
        Some(GuideKey::NoAttitude) => (Some(Icon::Dash), t.tx3, t.tx2),
        _ if d.reached() => (Some(Icon::Check), t.ok, t.tx),
        _ => (None, t.tx, t.tx),
    };
    if let Some(icon) = icon {
        let at = Rect::from_min_size(row.min, vec2(ICON, ICON));
        paint_icon(painter, at, icon, icon_color);
    }
    let galley = painter.layout(
        d.sentence().to_string(),
        sentence_font(),
        text_color,
        m.text_w,
    );
    painter.galley(
        Pos2::new(row.left() + ICON + ICON_GAP, row.top()),
        galley,
        text_color,
    );
    let angle = d.angle();
    if !angle.is_empty() {
        painter.text(
            Pos2::new(row.right(), row.top()),
            Align2::RIGHT_TOP,
            angle,
            angle_font(),
            t.tx,
        );
    }
    legend(
        painter,
        t,
        Pos2::new(rect.left(), row.bottom() + ROW_GAP),
        &m,
    );
    // Le due righe di note, ognuna al suo posto (la seconda vuota se non serve).
    let settle_top = row.bottom() + ROW_GAP + m.legend + ROW_GAP;
    let note_top = settle_top + m.settle + ROW_GAP;
    let note_at = |y: f32, text: String, color| {
        let galley = painter.layout(text, legend_font(), color, width);
        painter.galley(Pos2::new(rect.left(), y), galley, color);
    };
    if d.ghost_shown() {
        note_at(settle_top, SETTLE.to_string(), t.tx3);
    }
    note_at(note_top, d.imu_note(), t.tx2);
    let top = note_top + m.note + ROW_GAP;
    let view = Rect::from_min_max(Pos2::new(rect.left(), top), rect.max);
    painter.rect(
        view,
        CornerRadius::same(6),
        t.inset,
        Stroke::new(1.0, t.line),
        StrokeKind::Inside,
    );
    match d.scene() {
        Some(scene) => draw_guide(painter, view.shrink(1.0), &scene, t),
        None => {
            let side = (view.height() * 0.4).min(48.0);
            let icon = Rect::from_center_size(view.center(), vec2(side, side));
            paint_icon(painter, icon, Icon::Check, t.ok);
        }
    }
}

/// La legenda: la linea piena della posa e quella tratteggiata del fantasma,
/// ognuna con le sue parole; in due righe se in una non ci stanno.
fn legend(painter: &eframe::egui::Painter, t: &Tokens, at: Pos2, m: &Measures) {
    let mut x = at.x;
    let mut y = at.y;
    for (i, (text, color, dashed)) in [(LEGEND_TARGET, t.tgt, false), (LEGEND_GHOST, t.acc, true)]
        .into_iter()
        .enumerate()
    {
        let galley = painter.layout_no_wrap(text.to_string(), legend_font(), t.tx2);
        let h = galley.size().y;
        if i == 1 {
            if m.legend_rows {
                x = at.x;
                y += h + 4.0;
            } else {
                x += ENTRY_GAP;
            }
        }
        let mid = y + h / 2.0;
        let line = [Pos2::new(x, mid), Pos2::new(x + SWATCH, mid)];
        let stroke = Stroke::new(2.0, color);
        if dashed {
            painter.extend(Shape::dashed_line(
                &line,
                stroke,
                DASH.0 / 2.0,
                DASH.1 / 2.0,
            ));
        } else {
            painter.line_segment(line, stroke);
        }
        x += SWATCH + SWATCH_GAP;
        let w = galley.size().x;
        painter.galley(Pos2::new(x, y), galley, t.tx2);
        x += w;
    }
}

/// Il pannello nella colonna di supporto, di misura fissa.
pub fn guide_panel(ui: &mut Ui, t: &Tokens, s: &AccelSnapshot) {
    let d = data(s);
    widgets::titled_panel(
        ui,
        t,
        TITLE,
        "",
        |_| {},
        |ui| {
            widgets::panel_body(ui, 16, |ui| guide_block(ui, t, &d, PANEL_BLOCK));
        },
    );
}
