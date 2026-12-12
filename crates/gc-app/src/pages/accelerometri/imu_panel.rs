//! "Le due IMU, dal vivo": per ogni IMU tre barre (−1,2…1,2 g, il valore atteso
//! della posa richiesta in magenta, l'ultimo campione come punto) e, durante una
//! posa, i controlli del verdetto con il loro limite; sotto, l'accordo fra le due
//! IMU.

use eframe::egui::{
    text::LayoutJob, vec2, Color32, CornerRadius, Label, Pos2, Rect, RichText, Sense, Stroke,
    StrokeKind, TextFormat, Ui, Vec2,
};
use gc_core::calc::pose::{AccelPose, ImuCheck, PoseVerdict, HOLD, PROCEDURE};
use gc_core::calib::accel::AccelPhase;

use super::conditions::IMU_NAMES;
use super::stage::requested;
use super::AccelSnapshot;
use crate::calib_ui::TagKind;
use crate::fmt::{num, MISSING};
use crate::theme::{Face, Tokens};
use crate::widgets::{self, Icon, CHIP_HEIGHT};

/// Il fondo scala delle barre, in g.
const BAR_RANGE: f32 = 1.2;
/// Altezza di una riga delle barre, del binario, della tacca dell'atteso e del
/// punto del valore (DESIGN.md, Drone vettoriale dal vivo).
const BAR_ROW: f32 = 24.0;
const TRACK: f32 = 10.0;
const TICK: Vec2 = Vec2::new(3.0, 20.0);
const DOT: f32 = 8.0;
/// Colonne della riga di una barra: nome dell'asse e valore.
const AXIS_COL: f32 = 64.0;
const VALUE_COL: f32 = 72.0;
const COL_GAP: f32 = 10.0;

/// Una riga di controllo: esito (`None` senza dato), nome, valore con il limite.
pub struct CheckRow {
    pub ok: Option<bool>,
    pub label: &'static str,
    pub value: String,
}

/// I controlli di un'IMU nel verdetto, ognuno con il suo limite.
pub fn imu_rows(c: &ImuCheck, pose: AccelPose, live: bool) -> Vec<CheckRow> {
    let tol = TagKind::Tolerance.text();
    let known = c.mean_mg.is_some();
    let limit = if pose == AccelPose::Level {
        PROCEDURE.level_deg
    } else {
        PROCEDURE.pose_deg
    };
    let deg = |v: Option<f64>, d| format!("{}°", num(v, d));
    let hold_s = HOLD.as_secs_f64();
    vec![
        CheckRow {
            // Il worker sa sempre se un campione è arrivato da poco: mai ignoto.
            ok: Some(live),
            label: "dati freschi",
            value: format!(
                "{} · ultimo campione entro {} ms · {tol}",
                if live { "sì" } else { "no" },
                PROCEDURE.max_gap_ms
            ),
        },
        CheckRow {
            ok: known.then_some(c.angle_ok),
            label: "angolo dalla posa",
            value: format!(
                "{} · limite {} · {tol}",
                deg(c.angle_deg, 1),
                deg(Some(limit), 0)
            ),
        },
        CheckRow {
            ok: known.then_some(c.still_ok),
            label: "immobile",
            value: format!(
                "da {} s su {} s · dispersione {} mG, limite {} mG · buco più lungo {}, \
                 limite {} ms · {tol}",
                num(known.then_some(c.still_ms as f64 / 1000.0), 1),
                num(Some(hold_s), 1),
                num(c.spread_mg, 0),
                num(Some(PROCEDURE.still_mg), 0),
                c.gap_ms
                    .map_or_else(|| MISSING.to_string(), |g| format!("{g} ms")),
                PROCEDURE.max_gap_ms
            ),
        },
        CheckRow {
            ok: c.gyro_rad_s.map(|g| g < PROCEDURE.gyro_rad_s),
            label: "giroscopio",
            value: format!(
                "{} °/s · limite {} °/s · {tol}",
                num(c.gyro_rad_s.map(f64::to_degrees), 1),
                num(Some(PROCEDURE.gyro_rad_s.to_degrees()), 1)
            ),
        },
        CheckRow {
            ok: known.then_some(c.separation_ok),
            label: "separazione dalle pose confermate",
            value: match c.separation_deg {
                Some(s) => format!(
                    "{} · minimo {} · {tol}",
                    deg(Some(s), 1),
                    deg(Some(PROCEDURE.separation_deg), 0)
                ),
                None if known && c.separation_ok => "nessuna posa confermata".to_string(),
                None => MISSING.to_string(),
            },
        },
    ]
}

/// Il controllo comune alle due IMU: i flussi vanno di pari passo.
pub fn streams_row(v: &PoseVerdict) -> CheckRow {
    CheckRow {
        ok: v.streams_gap_ms.map(|_| v.streams_ok),
        label: "flussi delle due IMU allineati",
        value: format!(
            "{} · limite {} ms · {}",
            v.streams_gap_ms
                .map_or_else(|| MISSING.to_string(), |g| format!("{g} ms")),
            PROCEDURE.max_gap_ms,
            TagKind::Tolerance.text()
        ),
    }
}

/// L'avviso del disaccordo fra le due IMU, oltre 10°: si segnala, non blocca.
pub fn disagreement(v: &PoseVerdict) -> Option<String> {
    v.disagree.then(|| {
        format!(
            "Le due IMU non sono d'accordo: {}°",
            num(v.disagreement_deg, 1)
        )
    })
}

/// La pastiglia di un'IMU: pronta quando ogni suo controllo passa.
fn imu_look(t: &Tokens, c: Option<&ImuCheck>, live: bool) -> (Icon, Color32, &'static str) {
    match c {
        None => (Icon::Dash, t.off, "—"),
        Some(c) if c.mean_mg.is_none() => (Icon::Cross, t.bad, "Nessun dato"),
        Some(c) if live && c.angle_ok && c.still_ok && c.separation_ok => {
            (Icon::Check, t.ok, "Pronta")
        }
        Some(_) => (Icon::Half, t.warn, "Non ancora"),
    }
}

/// Il campione dell'IMU `i` da disegnare nelle barre. Mentre la scheda calibra
/// i giroscopi (avvio delle sei pose, livello, giroscopi) non manda le IMU:
/// il campione di prima, finché il veicolo non lo fa scadere, non è attuale, e
/// le barre dicono «—». Fuori da lì un campione scaduto è già `None`.
pub(super) fn shown_sample(s: &AccelSnapshot, i: usize) -> Option<[f32; 3]> {
    let gyros = matches!(
        s.accel.phase,
        AccelPhase::Starting { .. } | AccelPhase::Level { .. } | AccelPhase::Gyro { .. }
    );
    s.imu[i].filter(|_| !gyros).map(|m| m.acc_g)
}

/// Il pannello delle due IMU dal vivo.
pub fn imu_panel(ui: &mut Ui, t: &Tokens, s: &AccelSnapshot) {
    let pose = requested(&s.accel);
    let verdict = s.accel.verdict.as_ref().filter(|v| Some(v.pose) == pose);
    widgets::titled_panel(
        ui,
        t,
        "Le due IMU, dal vivo",
        "g, assi del drone",
        |_| {},
        |ui| {
            let chip_col = ["Pronta", "Non ancora", "Nessun dato", "—", "Ok", "No"]
                .iter()
                .map(|w| widgets::chip_width(ui, w))
                .fold(0.0, f32::max);
            for (i, (name, message)) in IMU_NAMES.iter().enumerate() {
                rule(ui, t);
                widgets::panel_body(ui, 10, |ui| {
                    ui.spacing_mut().item_spacing.y = 4.0;
                    ui.add_space(10.0);
                    let check = verdict.map(|v| &v.imu[i]);
                    let live = s.accel.imu_live[i];
                    ui.horizontal_top(|ui| {
                        ui.spacing_mut().item_spacing.x = 10.0;
                        let (icon, color, word) = imu_look(t, check, live);
                        let (cell, _) =
                            ui.allocate_exact_size(vec2(chip_col, CHIP_HEIGHT), Sense::hover());
                        widgets::paint_chip(
                            ui,
                            ui.painter(),
                            cell.left_center(),
                            color,
                            icon,
                            word,
                        );
                        let mut job = LayoutJob::default();
                        job.wrap.max_width = ui.available_width();
                        job.append(
                            &format!("{name} · {message}"),
                            0.0,
                            TextFormat::simple(Face::Semibold.font(13.0), t.tx),
                        );
                        job.append(
                            if i == 0 {
                                " · freccia piena"
                            } else {
                                " · freccia tratteggiata"
                            },
                            0.0,
                            TextFormat::simple(Face::Body.font(12.0), t.tx2),
                        );
                        ui.add(Label::new(job).wrap());
                    });
                    let sample = shown_sample(s, i);
                    let expected = pose.map(|p| p.expected_mg().map(|e| (e / 1000.0) as f32));
                    for axis in 0..3 {
                        bar(
                            ui,
                            t,
                            axis,
                            sample.map(|a| a[axis]),
                            expected.map(|e| e[axis]),
                        );
                    }
                    if let (Some(check), Some(pose)) = (check, pose) {
                        ui.add_space(4.0);
                        for row in imu_rows(check, pose, live) {
                            check_row(ui, t, chip_col, &row);
                        }
                    }
                });
            }
            if let Some(v) = verdict {
                rule(ui, t);
                widgets::panel_body(ui, 10, |ui| {
                    ui.add_space(8.0);
                    check_row(ui, t, chip_col, &streams_row(v));
                    if let Some(text) = disagreement(v) {
                        ui.add_space(4.0);
                        ui.horizontal_top(|ui| {
                            ui.spacing_mut().item_spacing.x = 10.0;
                            let (cell, _) =
                                ui.allocate_exact_size(vec2(chip_col, CHIP_HEIGHT), Sense::hover());
                            widgets::paint_chip(
                                ui,
                                ui.painter(),
                                cell.left_center(),
                                t.warn,
                                Icon::Alert,
                                "Avviso",
                            );
                            let mut job = LayoutJob::default();
                            job.wrap.max_width = ui.available_width();
                            job.append(
                                &text,
                                0.0,
                                TextFormat::simple(Face::Semibold.font(13.0), t.tx),
                            );
                            job.append(
                                &format!(
                                    " · segnalato oltre {}°, {}; non blocca la conferma",
                                    num(Some(PROCEDURE.disagreement_deg), 0),
                                    TagKind::Tolerance.text()
                                ),
                                0.0,
                                TextFormat::simple(Face::Body.font(12.0), t.tx2),
                            );
                            ui.add(Label::new(job).wrap());
                        });
                    }
                });
            }
            rule(ui, t);
            widgets::panel_body(ui, 12, |ui| {
                ui.add_space(10.0);
                legend(ui, t);
            });
        },
    );
}

/// Un filetto a tutta larghezza fra due parti del pannello.
fn rule(ui: &mut Ui, t: &Tokens) {
    let (rect, _) = ui.allocate_exact_size(vec2(ui.available_width(), 1.0), Sense::hover());
    ui.painter().rect_filled(rect, CornerRadius::ZERO, t.line);
}

/// Una riga di controllo: la pastiglia nella colonna fissa, il nome e sotto il
/// valore, che va a capo invece di tagliare.
fn check_row(ui: &mut Ui, t: &Tokens, chip_col: f32, row: &CheckRow) {
    ui.horizontal_top(|ui| {
        ui.spacing_mut().item_spacing.x = 10.0;
        let (icon, color, word) = match row.ok {
            Some(true) => (Icon::Check, t.ok, "Ok"),
            Some(false) => (Icon::Cross, t.bad, "No"),
            None => (Icon::Dash, t.off, "—"),
        };
        let (cell, _) = ui.allocate_exact_size(vec2(chip_col, CHIP_HEIGHT), Sense::hover());
        widgets::paint_chip(ui, ui.painter(), cell.left_center(), color, icon, word);
        ui.vertical(|ui| {
            ui.spacing_mut().item_spacing.y = 1.0;
            ui.add(
                Label::new(
                    RichText::new(row.label)
                        .font(Face::Semibold.font(12.5))
                        .color(t.tx),
                )
                .wrap(),
            );
            ui.add(
                Label::new(
                    RichText::new(&row.value)
                        .font(Face::Num.font(12.0))
                        .color(t.tx2),
                )
                .wrap(),
            );
        });
    });
}

/// La riga di una barra: l'asse, il binario con lo zero, l'atteso e il punto del
/// valore, e il valore in g.
fn bar(ui: &mut Ui, t: &Tokens, axis: usize, value: Option<f32>, expected: Option<f32>) {
    let width = ui.available_width();
    let (rect, _) = ui.allocate_exact_size(vec2(width, BAR_ROW), Sense::hover());
    let painter = ui.painter();
    let (name, color) = match axis {
        0 => ("X avanti", t.tx),
        1 => ("Y", t.tx2),
        _ => ("Z", t.tx2),
    };
    painter.text(
        Pos2::new(rect.left(), rect.center().y),
        eframe::egui::Align2::LEFT_CENTER,
        name,
        Face::Label.font(12.0),
        color,
    );
    painter.text(
        Pos2::new(rect.right(), rect.center().y),
        eframe::egui::Align2::RIGHT_CENTER,
        value.map_or_else(
            || MISSING.to_string(),
            |v| format!("{} g", num(Some(f64::from(v)), 2)),
        ),
        Face::Num.font(12.5),
        t.tx,
    );
    let track = Rect::from_min_max(
        Pos2::new(rect.left() + AXIS_COL, rect.center().y - TRACK / 2.0),
        Pos2::new(
            rect.right() - VALUE_COL - COL_GAP,
            rect.center().y + TRACK / 2.0,
        ),
    );
    painter.rect(
        track,
        CornerRadius::same(5),
        t.inset,
        Stroke::new(1.0, t.line),
        StrokeKind::Inside,
    );
    let x = |g: f32| {
        let f = (g.clamp(-BAR_RANGE, BAR_RANGE) + BAR_RANGE) / (2.0 * BAR_RANGE);
        track.left() + f * track.width()
    };
    painter.vline(x(0.0), track.y_range(), Stroke::new(1.0, t.tx3));
    if let Some(e) = expected {
        painter.rect_filled(
            Rect::from_center_size(Pos2::new(x(e), track.center().y), TICK),
            CornerRadius::same(1),
            t.tgt,
        );
    }
    if let Some(v) = value.filter(|v| v.is_finite()) {
        painter.circle_filled(Pos2::new(x(v), track.center().y), DOT / 2.0, t.tx);
    }
}

/// La legenda della tacca magenta.
fn legend(ui: &mut Ui, t: &Tokens) {
    ui.horizontal_top(|ui| {
        ui.spacing_mut().item_spacing.x = 8.0;
        let (rect, _) = ui.allocate_exact_size(vec2(3.0, 14.0), Sense::hover());
        ui.painter().rect_filled(rect, CornerRadius::same(1), t.tgt);
        ui.add(
            Label::new(
                RichText::new("valore atteso nella posa richiesta · il punto è l'ultimo campione")
                    .font(Face::Body.font(12.0))
                    .color(t.tx2),
            )
            .wrap(),
        );
    });
}

#[cfg(test)]
mod tests {
    use super::super::stage::tests::{check, verdict};
    use super::*;

    #[test]
    fn rows_carry_limits_and_unknown_stays_unknown() {
        let c = check(3.2, 15.0, 1400);
        let rows = imu_rows(&c, AccelPose::RightDown, true);
        assert!(rows.iter().all(|r| r.ok == Some(true)));
        let angle = &rows[1];
        assert_eq!(angle.label, "angolo dalla posa");
        assert_eq!(
            angle.value,
            "3,2° · limite 15° · tolleranza della procedura"
        );
        assert_eq!(rows[4].value, "nessuna posa confermata");
        // In piano il limite è 5°.
        let rows = imu_rows(&c, AccelPose::Level, true);
        assert_eq!(rows[1].ok, Some(true));
        assert!(rows[1].value.contains("limite 5°"));
        // Nessun dato: ogni esito è ignoto, nessuno è "Ok".
        let none = ImuCheck {
            mean_mg: None,
            angle_deg: None,
            spread_mg: None,
            gyro_rad_s: None,
            still_ms: 0,
            gap_ms: None,
            separation_deg: None,
            angle_ok: false,
            still_ok: false,
            separation_ok: true,
        };
        let rows = imu_rows(&none, AccelPose::Back, false);
        // La freschezza si sa sempre; il resto, senza dati, no.
        assert_eq!(rows[0].ok, Some(false));
        assert!(rows[1..].iter().all(|r| r.ok.is_none()), "nessun esito");
        assert!(rows[1].value.starts_with("—"));
        // L'immobilità dice anche il buco più lungo, che può renderla falsa.
        let mut gap = check(1.0, 15.0, 1400);
        gap.gap_ms = Some(620);
        gap.still_ok = false;
        let rows = imu_rows(&gap, AccelPose::NoseDown, true);
        assert_eq!(rows[2].ok, Some(false));
        assert!(
            rows[2].value.contains("buco più lungo 620 ms"),
            "{}",
            rows[2].value
        );
        assert!(
            rows[3].value.starts_with("0,6 °/s · limite 5,7 °/s"),
            "{}",
            rows[3].value
        );
    }

    #[test]
    fn disagreement_over_10_degrees_is_flagged() {
        let mut v = verdict(AccelPose::NoseUp, 2.0, 1400);
        assert_eq!(disagreement(&v), None);
        v.disagreement_deg = Some(11.2);
        v.disagree = true;
        assert_eq!(
            disagreement(&v).as_deref(),
            Some("Le due IMU non sono d'accordo: 11,2°")
        );
        assert_eq!(streams_row(&v).ok, Some(true));
        assert!(streams_row(&v).value.starts_with("20 ms · limite 500 ms"));
    }
}
