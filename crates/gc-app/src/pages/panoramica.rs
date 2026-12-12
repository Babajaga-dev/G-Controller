//! La Panoramica: "Pronto al volo?" con i nove pezzi della configurazione, il drone
//! dal vivo, i sensori a bordo e i messaggi PreArm della scheda. Ogni valore viene
//! da MAVLink o dai controlli del profilo; quello che manca si mostra come "—".

use std::collections::BTreeMap;
use std::sync::Arc;
use std::time::{Duration, SystemTime};

use eframe::egui::{
    Align, Align2, Button, Color32, CornerRadius, Frame, Galley, Layout, Margin, Pos2, Rect,
    RichText, ScrollArea, Sense, Stroke, StrokeKind, Ui, UiBuilder, Vec2,
};
use gc_core::checks::{PieceReport, PieceStatus};
use gc_core::link::{Command, Shared};
use gc_core::profile::{PieceSpec, Profile, SensorSpec};
use gc_core::vehicle::{Attitude, Gps, SensorHealth, SensorState, StatusText, Vehicle};

use super::sensors::{
    baro_role, fix_and_satellites, norm, role_look, shared_bit, Satellites, Snapshot,
};
use super::{Page, PageCx};
use crate::drone::{draw_drone, fit_camera, label_sizes, Att, DroneStyle};
use crate::fmt::{clock, num, with_unit, MISSING};
use crate::theme::{Face, Tokens};
use crate::widgets::ShowSettled;
use crate::widgets::{self, Icon, StatusLook, CHIP_HEIGHT, PANEL_GAP, PANEL_PAD};

/// Larghezza minima della lista "Pronto al volo?" e della colonna a destra.
const LIST_MIN: f32 = 560.0;
const SIDE_MIN: f32 = 420.0;
/// Proporzione 1,12 : 1 della bozza tra la lista e la colonna a destra.
const LIST_SHARE: f32 = 1.12 / 2.12;
/// Larghezza della colonna di destra di una riga della lista (pastiglia o pulsante).
const ACTION_WIDTH: f32 = 160.0;
/// Dove comincia il testo di una riga della lista: dopo il numero.
const TEXT_OFFSET: f32 = 52.0;
const DRONE_BOX_HEIGHT: f32 = 290.0;
/// La fascia delle cifre in cima al riquadro del drone, sopra il disegno.
const READOUT_STRIP: f32 = 50.0;
const ROW_HEIGHT: f32 = 33.0;
/// Spazio tra i segmenti della barra di avanzamento.
const BAR_GAP: f32 = 3.0;
/// Le righe dense (sensori, messaggi): icona di stato, poi le colonne.
const ICON_COL: f32 = 18.0;
const COL_GAP: f32 = 10.0;
const TIME_COL: f32 = 70.0;
/// Dove comincia il testo di una riga densa: dopo l'icona.
const TEXT_AFTER_ICON: f32 = PANEL_PAD + ICON_COL + COL_GAP;
const BUTTON_HEIGHT: f32 = 32.0;

pub struct Panoramica;

/// Quanto resta attuale un motivo PreArm. ArduPilot ripete circa ogni 30 s i motivi
/// ancora validi: un motivo non ripetuto da più di 45 s (un giro e mezzo, così un
/// messaggio perso non lo fa sparire) non si mostra più come attuale. È una scelta
/// del programma, e la pagina lo scrive accanto ai messaggi.
pub(crate) const PREARM_WINDOW: Duration = Duration::from_secs(45);

/// Quello che serve della scheda, copiato fuori dal lock; esiste solo con il
/// collegamento attivo, così non si mostrano i dati vecchi dell'ultima sessione.
struct Live {
    attitude: Option<Attitude>,
    /// Frequenza misurata dei messaggi ATTITUDE.
    attitude_hz: Option<f32>,
    prearm_ok: Option<bool>,
    /// I motivi PreArm attuali (`current_prearm`).
    prearm: Vec<StatusText>,
    /// L'interruzione dopo cui i testi contano (`Vehicle::current_from`: una
    /// lunga, o una ripresa corta non ancora riconfermata) è finita negli ultimi
    /// `PREARM_WINDOW`: i motivi di prima non contano (`Vehicle::prearm_messages`),
    /// e la frase senza motivi lo dice.
    returned: bool,
    sensors: Snapshot,
}

/// La frase quando non c'è un motivo attuale da mostrare: vera alla lettera anche
/// dopo un'interruzione che rende incerti i motivi di prima.
fn no_reason(returned: bool) -> &'static str {
    if returned {
        "Nessun motivo ricevuto dopo l'ultima interruzione degli heartbeat"
    } else {
        "Nessun motivo ricevuto negli ultimi 45 s"
    }
}

/// I motivi PreArm da mostrare a `now`: nessuno quando la scheda dice che il
/// controllo è superato (i testi vecchi non valgono più), altrimenti quelli ripetuti
/// negli ultimi `PREARM_WINDOW`.
pub(crate) fn current_prearm(v: &Vehicle, now: SystemTime) -> Vec<StatusText> {
    if v.prearm_ok() == Some(true) {
        return Vec::new();
    }
    v.prearm_messages(now, PREARM_WINDOW)
        .into_iter()
        .cloned()
        .collect()
}

fn read_live(cx: &PageCx, now: SystemTime) -> Option<Live> {
    cx.gcs.read(|s| live_from(s, cx.profile, now))
}

/// Quello che la pagina copia dallo stato condiviso a `now`: niente senza il
/// collegamento attivo.
fn live_from(s: &Shared, profile: &Profile, now: SystemTime) -> Option<Live> {
    let sensors = Snapshot::read(s, profile)?;
    let v = &s.vehicle;
    Some(Live {
        attitude: v.attitude,
        attitude_hz: s.link.rate_by_msg.get("ATTITUDE").copied(),
        prearm_ok: v.prearm_ok(),
        prearm: current_prearm(v, now),
        returned: v.current_since_within(now, PREARM_WINDOW).is_some(),
        sensors,
    })
}

/// Quello che la pagina mostra, già letto.
struct View<'a> {
    t: &'a Tokens,
    profile: &'a Profile,
    pieces: Option<&'a [PieceReport]>,
    live: Option<&'a Live>,
}

/// Quello che si è premuto nella pagina.
#[derive(Debug, PartialEq)]
enum Action {
    /// Aprire la pagina con questo id.
    Open(String),
    /// Rileggere i parametri dalla scheda.
    Reread,
}

impl Page for Panoramica {
    fn id(&self) -> &'static str {
        "panoramica"
    }

    fn title(&self) -> &'static str {
        "Panoramica"
    }

    fn ui(&mut self, ui: &mut Ui, cx: &mut PageCx) {
        let live = read_live(cx, cx.wall);
        let view = View {
            t: cx.tokens,
            profile: cx.profile,
            pieces: cx.pieces,
            live: live.as_ref(),
        };
        let action = ScrollArea::vertical()
            .auto_shrink([false, false])
            .show_settled(ui, |ui| body(ui, &view))
            .inner;
        match action {
            Some(Action::Open(id)) => cx.goto = Some(id),
            Some(Action::Reread) => cx.gcs.send(Command::RequestParams),
            None => {}
        }
    }
}

/// La pagina, senza la parte che scorre.
fn body(ui: &mut Ui, view: &View) -> Option<Action> {
    ui.spacing_mut().item_spacing.y = PANEL_GAP;
    let width = ui.available_width();
    let mut action = None;
    if width >= LIST_MIN + PANEL_GAP + SIDE_MIN {
        let list = ((width - PANEL_GAP) * LIST_SHARE).max(LIST_MIN);
        ui.horizontal_top(|ui| {
            ui.spacing_mut().item_spacing.x = PANEL_GAP;
            ui.vertical(|ui| {
                ui.set_width(list);
                action = readiness(ui, view);
            });
            ui.vertical(|ui| {
                ui.set_width(ui.available_width());
                ui.spacing_mut().item_spacing.y = PANEL_GAP;
                if live_drone(ui, view.t, view.live) {
                    action = Some(Action::Open("stato".to_string()));
                }
                sensors(ui, view);
            });
        });
    } else {
        // Finestra stretta: le due colonne si impilano.
        action = readiness(ui, view);
        if live_drone(ui, view.t, view.live) {
            action = Some(Action::Open("stato".to_string()));
        }
        sensors(ui, view);
    }
    messages(ui, view.t, view.live);
    action
}

/// Disegna in un'area già riservata, senza spostare il cursore del genitore (uno
/// `scope_builder` lo riporterebbe in alto, sopra la riga appena allocata).
fn detached<R>(ui: &mut Ui, builder: UiBuilder, add: impl FnOnce(&mut Ui) -> R) -> R {
    add(&mut ui.new_child(builder))
}

/// Una riga a tutta larghezza, alta `height`, con il filetto sopra.
fn row(ui: &mut Ui, t: &Tokens, height: f32, fill: Option<Color32>) -> Rect {
    let (rect, _) = ui.allocate_exact_size(Vec2::new(ui.available_width(), height), Sense::hover());
    if let Some(fill) = fill {
        ui.painter().rect_filled(rect, 0.0, fill);
    }
    ui.painter()
        .hline(rect.x_range(), rect.top(), Stroke::new(1.0, t.line));
    rect
}

/// Testo a capo su più righe.
fn wrapped(ui: &Ui, text: &str, face: Face, size: f32, color: Color32, width: f32) -> Arc<Galley> {
    ui.painter()
        .layout(text.to_string(), face.font(size), color, width.max(1.0))
}

/// Larghezza naturale di un testo su una riga.
fn text_width(ui: &Ui, text: &str, face: Face, size: f32) -> f32 {
    ui.painter()
        .layout_no_wrap(text.to_string(), face.font(size), Color32::WHITE)
        .size()
        .x
}

/// Disegna un'icona di stato da 14 px, centrata sulla riga.
fn row_icon(ui: &Ui, rect: Rect, icon: Icon, color: Color32) {
    let at = Pos2::new(rect.left() + PANEL_PAD, rect.center().y - 7.0);
    widgets::paint_icon(
        ui.painter(),
        Rect::from_min_size(at, Vec2::splat(14.0)),
        icon,
        color,
    );
}

/// Il primo pezzo da fare: quello dopo l'ultimo fatto che non aspetta il primo volo.
/// Un pezzo non letto o in dubbio non è mai "da fare": non se ne sa abbastanza.
fn next_piece(reports: &[PieceReport]) -> Option<&str> {
    reports
        .iter()
        .find(|r| {
            !matches!(
                r.status,
                PieceStatus::Done
                    | PieceStatus::AfterFlight
                    | PieceStatus::Unknown
                    | PieceStatus::InDoubt
            )
        })
        .map(|r| r.id.as_str())
}

/// L'azione principale della lista, una sola: con un pezzo non letto o con un valore
/// incerto (`PieceReport::reread`) si rileggono i parametri (solo uno scaricamento
/// nuovo dà il verdetto); altrimenti si completa il primo pezzo da fare. Un pezzo in
/// dubbio solo per una scrittura aperta non chiede di rileggere: si chiude da sé.
#[derive(Debug, PartialEq)]
enum Next<'a> {
    Piece(&'a str),
    Reread,
    Nothing,
}

fn next_action(reports: &[PieceReport]) -> Next<'_> {
    if reports.iter().any(|r| r.reread) {
        return Next::Reread;
    }
    next_piece(reports).map_or(Next::Nothing, Next::Piece)
}

/// Quanti pezzi hanno lo stato `status`.
fn counted(reports: &[PieceReport], status: PieceStatus) -> usize {
    reports.iter().filter(|r| r.status == status).count()
}

/// Quanti pezzi non si sono potuti leggere.
fn unread(reports: &[PieceReport]) -> usize {
    counted(reports, PieceStatus::Unknown)
}

/// Quanti pezzi sono in dubbio per un valore incerto: rileggere li rende noti.
fn uncertain(reports: &[PieceReport]) -> usize {
    reports
        .iter()
        .filter(|r| r.status == PieceStatus::InDoubt && r.reread)
        .count()
}

/// La nota della lista: "N di 9 fatti", i non letti e quelli in dubbio quando ce
/// ne sono, e l'ordine.
fn readiness_note(reports: Option<&[PieceReport]>, total: usize) -> String {
    let done = reports.map(|r| counted(r, PieceStatus::Done));
    let mut note = format!("{} di {total} fatti", num(done.map(|d| d as f64), 0));
    match reports.map(unread) {
        Some(1) => note += " · 1 non letto",
        Some(k) if k > 1 => note += &format!(" · {k} non letti"),
        _ => {}
    }
    if let Some(k) = reports.map(|r| counted(r, PieceStatus::InDoubt)) {
        if k > 0 {
            note += &format!(" · {k} in dubbio");
        }
    }
    note + " · nell'ordine in cui si fanno"
}

fn readiness(ui: &mut Ui, view: &View) -> Option<Action> {
    let t = view.t;
    let reports = view.pieces;
    let note = readiness_note(reports, view.profile.pieces.len());
    let next = reports.map_or(Next::Nothing, next_action);
    let mut action = None;
    widgets::titled_panel(
        ui,
        t,
        "Pronto al volo?",
        &note,
        |ui| arm_chip(ui, t, view.live),
        |ui| {
            progress_bar(ui, t, &view.profile.pieces, reports);
            let counts = reports.map_or((0, 0), |r| (unread(r), uncertain(r)));
            if next == Next::Reread && reread_row(ui, t, counts) {
                action = Some(Action::Reread);
            }
            for spec in &view.profile.pieces {
                let report = reports.and_then(|r| r.iter().find(|p| p.id == spec.id));
                let is_next = next == Next::Piece(spec.id.as_str());
                if piece_row(ui, t, spec, report, is_next) {
                    action = Some(Action::Open(spec.id.clone()));
                }
            }
        },
    );
    action
}

/// "Non armabile" dal controllo pre-volo della scheda; senza il dato, un trattino.
fn arm_chip(ui: &mut Ui, t: &Tokens, live: Option<&Live>) {
    match live.and_then(|l| l.prearm_ok) {
        Some(false) => widgets::chip(ui, t.warn, Icon::Lock, "Non armabile"),
        Some(true) => widgets::chip(ui, t.ok, Icon::Check, "Armabile"),
        None => widgets::chip(ui, t.off, Icon::Dash, &format!("Armabile: {MISSING}")),
    };
}

/// Come si disegna un segmento della barra di avanzamento.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Segment {
    Filled(Color32),
    /// Nessun dato (pezzo non letto o in dubbio, o nessun controllo ancora): solo
    /// il contorno, diverso dal "da fare" pieno.
    Empty,
}

fn segment(t: &Tokens, status: Option<PieceStatus>) -> Segment {
    match status {
        Some(PieceStatus::Done) => Segment::Filled(t.ok),
        Some(PieceStatus::Partial) => Segment::Filled(t.warn.lerp_to_gamma(t.line, 0.45)),
        Some(PieceStatus::Todo | PieceStatus::Blocked | PieceStatus::AfterFlight) => {
            Segment::Filled(t.line)
        }
        Some(PieceStatus::Unknown | PieceStatus::InDoubt) | None => Segment::Empty,
    }
}

/// Nove segmenti: verde fatto, ambra parziale, filetto pieno da fare, solo il
/// contorno senza dato.
fn progress_bar(ui: &mut Ui, t: &Tokens, pieces: &[PieceSpec], reports: Option<&[PieceReport]>) {
    let (rect, _) = ui.allocate_exact_size(
        Vec2::new(ui.available_width() - 2.0 * PANEL_PAD, 5.0),
        Sense::hover(),
    );
    let rect = rect.translate(Vec2::new(PANEL_PAD, 0.0));
    let segment_w = (rect.width() - BAR_GAP * (pieces.len() as f32 - 1.0)) / pieces.len() as f32;
    for (i, spec) in pieces.iter().enumerate() {
        let status = reports
            .and_then(|r| r.iter().find(|p| p.id == spec.id))
            .map(|p| p.status);
        let left = rect.left() + i as f32 * (segment_w + BAR_GAP);
        let bar = Rect::from_min_size(Pos2::new(left, rect.top()), Vec2::new(segment_w, 5.0));
        match segment(t, status) {
            Segment::Filled(color) => {
                ui.painter().rect_filled(bar, CornerRadius::same(2), color);
            }
            Segment::Empty => {
                ui.painter().rect_stroke(
                    bar,
                    CornerRadius::same(2),
                    Stroke::new(1.0, t.line),
                    StrokeKind::Inside,
                );
            }
        }
    }
    ui.add_space(8.0);
}

/// Quanto è largo il testo di una riga della lista: tutto meno numero e colonna di destra.
fn list_text_width(width: f32) -> f32 {
    width - PANEL_PAD - TEXT_OFFSET - PANEL_PAD - ACTION_WIDTH - 12.0
}

/// La riga che chiede di rileggere i parametri, prima dei pezzi: `true` se è stato
/// premuto il pulsante.
fn reread_row(ui: &mut Ui, t: &Tokens, (unread, uncertain): (usize, usize)) -> bool {
    let text = reread_text(unread, uncertain);
    let body = wrapped(
        ui,
        &text,
        Face::Body,
        12.5,
        t.tx,
        list_text_width(ui.available_width()),
    );
    let height = (20.0 + body.size().y).max(20.0 + BUTTON_HEIGHT);
    let rect = row(ui, t, height, Some(t.acc_soft));
    row_icon(ui, rect, Icon::Alert, t.warn);
    let at = Pos2::new(
        rect.left() + PANEL_PAD + TEXT_OFFSET,
        rect.center().y - body.size().y / 2.0,
    );
    ui.painter().galley(at, body, t.tx);
    action_button(ui, t, rect, REREAD)
}

/// La frase della riga che fa rileggere i parametri: quanti pezzi non letti e quanti
/// con un valore incerto, e perché senza una lettura nuova non c'è un verdetto.
fn reread_text(unread: usize, uncertain: usize) -> String {
    let unread_part = match unread {
        0 => None,
        1 => Some("1 pezzo non letto".to_string()),
        n => Some(format!("{n} pezzi non letti")),
    };
    let uncertain_part = match uncertain {
        0 => None,
        1 => Some("1 con un valore incerto".to_string()),
        n => Some(format!("{n} con un valore incerto")),
    };
    let why = match (unread > 0, uncertain > 0) {
        (true, true) => {
            "alcuni parametri non sono arrivati dalla scheda e alcuni valori sono \
             incerti, e senza una lettura nuova non c'è un verdetto"
        }
        (false, true) => {
            "il valore della scheda può essere una copia in ritardo, e solo una lettura \
             nuova dà un verdetto"
        }
        _ => "alcuni parametri non sono arrivati dalla scheda, e senza quelli non c'è un verdetto",
    };
    let pieces: Vec<String> = unread_part.into_iter().chain(uncertain_part).collect();
    let lead = if unread == 0 && uncertain == 1 {
        "1 pezzo con un valore incerto".to_string()
    } else if unread == 0 {
        format!("{uncertain} pezzi con un valore incerto")
    } else {
        pieces.join(", ")
    };
    format!("{lead}: {why}. Rileggili.")
}

/// La parola del pulsante che rilegge i parametri.
const REREAD: &str = "Rileggi i parametri";

/// La colonna di destra di una riga della lista, alta `height`.
fn action_column(rect: Rect, height: f32) -> Rect {
    Rect::from_center_size(
        Pos2::new(
            rect.right() - PANEL_PAD - ACTION_WIDTH / 2.0,
            rect.center().y,
        ),
        Vec2::new(ACTION_WIDTH, height),
    )
}

/// Il pulsante principale nella colonna di destra di una riga della lista.
fn action_button(ui: &mut Ui, t: &Tokens, rect: Rect, label: &str) -> bool {
    detached(
        ui,
        UiBuilder::new()
            .max_rect(action_column(rect, BUTTON_HEIGHT))
            .layout(Layout::right_to_left(Align::Center)),
        |ui| {
            let label = RichText::new(label)
                .font(Face::Semibold.font(13.0))
                .color(t.acc_ink);
            let button = Button::new(label)
                .fill(t.acc)
                .stroke(Stroke::NONE)
                .min_size(Vec2::new(0.0, BUTTON_HEIGHT));
            ui.add(button).clicked()
        },
    )
}

/// Una riga della lista; `true` se è stato premuto il pulsante della riga da fare.
/// Quella riga ha il pulsante principale al posto della pastiglia di stato.
fn piece_row(
    ui: &mut Ui,
    t: &Tokens,
    spec: &PieceSpec,
    report: Option<&PieceReport>,
    is_next: bool,
) -> bool {
    let (look, detail) = match report {
        Some(r) => (
            widgets::status_look(t, r.status),
            format!("{} · piano {}", r.detail, r.plan_ref),
        ),
        None => (
            StatusLook {
                icon: Icon::Dash,
                color: t.off,
                word: "Non letto",
            },
            format!(
                "Si legge con la scheda collegata e i parametri scaricati · piano {}",
                spec.plan_ref
            ),
        ),
    };
    let text_width = list_text_width(ui.available_width());
    let title = wrapped(ui, &spec.title, Face::Semibold, 14.5, t.tx, text_width);
    let body = wrapped(ui, &detail, Face::Body, 12.5, t.tx2, text_width);
    let action_height = if is_next { BUTTON_HEIGHT } else { CHIP_HEIGHT };
    let height = (20.0 + title.size().y + 2.0 + body.size().y).max(20.0 + action_height);
    let fill = is_next.then_some(t.acc_soft);
    let rect = row(ui, t, height, fill);
    let text_x = rect.left() + PANEL_PAD + TEXT_OFFSET;
    let top = rect.top() + 10.0;
    ui.painter().text(
        Pos2::new(rect.left() + PANEL_PAD, top + title.size().y / 2.0),
        Align2::LEFT_CENTER,
        spec.number.to_string(),
        Face::Num.font(12.0),
        t.tx3,
    );
    let body_at = Pos2::new(text_x, top + title.size().y + 2.0);
    ui.painter().galley(Pos2::new(text_x, top), title, t.tx);
    ui.painter().galley(body_at, body, t.tx2);
    if is_next {
        return action_button(ui, t, rect, "Completa ora");
    }
    detached(
        ui,
        UiBuilder::new()
            .max_rect(action_column(rect, action_height))
            .layout(Layout::right_to_left(Align::Center)),
        |ui| widgets::chip(ui, look.color, look.icon, look.word),
    );
    false
}

/// La nota del pannello del drone: la frequenza misurata dei messaggi ATTITUDE.
fn attitude_note(hz: Option<f32>) -> String {
    format!(
        "assetto dalla scheda · {} Hz",
        num(hz.map(|h| f64::from(h.round())), 0)
    )
}

/// Il disegno del drone con l'assetto della scheda, rotta compresa; sopra, la fascia con le cifre
/// di rollio, beccheggio e rotta. `true` se si è premuto "Sensori".
fn live_drone(ui: &mut Ui, t: &Tokens, live: Option<&Live>) -> bool {
    let attitude = live.and_then(|l| l.attitude);
    let note = attitude_note(live.and_then(|l| l.attitude_hz));
    let mut open = false;
    widgets::titled_panel(
        ui,
        t,
        "Il drone, dal vivo",
        &note,
        |ui| {
            let label = RichText::new("Sensori").font(Face::Semibold.font(12.5));
            open = ui
                .add(Button::new(label).min_size(Vec2::new(0.0, 28.0)))
                .clicked();
        },
        |ui| {
            Frame::new()
                .inner_margin(Margin {
                    left: 12,
                    right: 12,
                    top: 0,
                    bottom: 12,
                })
                .show(ui, |ui| {
                    let (rect, _) = ui.allocate_exact_size(
                        Vec2::new(ui.available_width(), DRONE_BOX_HEIGHT),
                        Sense::hover(),
                    );
                    let strip =
                        Rect::from_min_size(rect.min, Vec2::new(rect.width(), READOUT_STRIP));
                    let area = Rect::from_min_max(strip.left_bottom(), rect.max);
                    let painter = ui.painter().with_clip_rect(rect);
                    painter.rect_filled(rect, CornerRadius::same(6), t.inset);
                    painter.hline(rect.x_range(), strip.bottom(), Stroke::new(1.0, t.line));
                    painter.rect_stroke(
                        rect,
                        CornerRadius::same(6),
                        Stroke::new(1.0, t.line),
                        StrokeKind::Inside,
                    );
                    readouts(ui, t, strip, attitude);
                    match attitude {
                        Some(a) => {
                            let cam = fit_camera(area, &label_sizes(&painter));
                            let clipped = painter.with_clip_rect(area);
                            let style = DroneStyle::live(t);
                            draw_drone(
                                &clipped,
                                Att::from_euler(a.roll, a.pitch, a.yaw),
                                &cam,
                                style,
                            );
                        }
                        None => {
                            painter.text(
                                area.center(),
                                Align2::CENTER_CENTER,
                                "Nessun assetto dalla scheda",
                                Face::Body.font(13.0),
                                t.tx3,
                            );
                        }
                    }
                });
        },
    );
    open
}

/// Rotta in gradi interi da 0 a 359, dall'angolo di imbardata in radianti.
fn heading_deg(yaw: f32) -> f64 {
    f64::from(yaw.to_degrees()).rem_euclid(360.0).round() % 360.0
}

/// Rollio, beccheggio e rotta in gradi, nella fascia sopra il disegno.
fn readouts(ui: &mut Ui, t: &Tokens, strip: Rect, attitude: Option<Attitude>) {
    let degrees = |radians: f32| f64::from(radians.to_degrees());
    let values = [
        (
            "Rollio",
            attitude.map(|a| format!("{}°", num(Some(degrees(a.roll)), 1))),
        ),
        (
            "Beccheggio",
            attitude.map(|a| format!("{}°", num(Some(degrees(a.pitch)), 1))),
        ),
        (
            "Rotta",
            attitude.map(|a| format!("{}°", num(Some(heading_deg(a.yaw)), 0))),
        ),
    ];
    let inner = strip.shrink2(Vec2::new(12.0, 8.0));
    // Ogni colonna tiene il posto del suo valore più largo (un angolo negativo a tre
    // cifre), così le etichette accanto non si spostano a ogni cambio di cifre.
    let widest = ui
        .painter()
        .layout_no_wrap("-188,8°".to_string(), Face::Num.font(17.0), t.tx)
        .size()
        .x;
    detached(ui, UiBuilder::new().max_rect(inner), |ui| {
        ui.horizontal_top(|ui| {
            ui.spacing_mut().item_spacing = Vec2::new(16.0, 0.0);
            for (label, value) in values {
                ui.vertical(|ui| {
                    ui.set_min_width(widest);
                    ui.spacing_mut().item_spacing.y = 0.0;
                    ui.label(widgets::caps_label(t, label));
                    let text = value.unwrap_or_else(|| MISSING.to_string());
                    ui.label(RichText::new(text).font(Face::Num.font(17.0)).color(t.tx));
                });
            }
        });
    });
}

/// Quello che si mostra di un sensore: la sua salute, la misura più recente e, se
/// il verdetto vale per più sensori, da dove viene.
struct SensorLine {
    look: StatusLook,
    value: String,
    /// Perché il bit vale per più sensori (`shared_bit`).
    shared: Option<&'static str>,
    /// Per un barometro: il suo ruolo da `BARO_PRIMARY` letto ("—" se non letto).
    role: Option<StatusLook>,
}

fn sensor_line(t: &Tokens, spec: &SensorSpec, index: usize, live: Option<&Live>) -> SensorLine {
    let health = live.and_then(|l| l.sensors.health_at(index));
    let state = health.map_or(SensorState::Unknown, |h| h.state);
    let shared = shared_bit(&spec.key, health);
    let value = match (spec.key.as_str(), live) {
        ("imu0", Some(l)) => with_unit(l.sensors.imu[0].map(|i| norm(&i.acc_g)), 2, "g"),
        ("imu1", Some(l)) => with_unit(l.sensors.imu[1].map(|i| norm(&i.acc_g)), 2, "g"),
        ("baro0", Some(l)) => {
            with_unit(l.sensors.baro[0].map(|b| f64::from(b.press_hpa)), 2, "hPa")
        }
        ("baro1", Some(l)) => {
            with_unit(l.sensors.baro[1].map(|b| f64::from(b.press_hpa)), 2, "hPa")
        }
        ("mag0", Some(l)) => with_unit(l.sensors.mag_mgauss.map(|m| norm(&m)), 0, "mG"),
        ("gps0", Some(l)) => l.sensors.gps.map_or_else(|| MISSING.to_string(), gps_value),
        _ => MISSING.to_string(),
    };
    let primary = live.and_then(|l| l.sensors.baro_primary);
    let role = spec
        .key
        .starts_with("baro")
        .then(|| role_look(t, baro_role(&spec.source, primary)));
    SensorLine {
        look: widgets::sensor_look(t, state),
        value,
        shared,
        role,
    }
}

/// "3D · 12 sat · HDOP 0,9", con la forma corta dei satelliti (vedi `Satellites::Short`).
fn gps_value(gps: Gps) -> String {
    let hdop = num(gps.hdop.map(f64::from), 1);
    format!(
        "{} · HDOP {hdop}",
        fix_and_satellites(gps, Satellites::Short)
    )
}

/// Quanti controlli distinti ci sono dietro i sensori: due sensori con lo stesso
/// bit di SYS_STATUS sono un controllo solo. Restituisce quanti sono sani, quanti
/// sono stati giudicati (sani o no) e quanti sono assenti o disattivati. I sensori
/// di cui non si sa ancora niente non contano.
fn health_counts(health: &[Option<SensorHealth>]) -> (usize, usize, usize) {
    let mut checks: BTreeMap<u32, SensorState> = BTreeMap::new();
    for h in health.iter().flatten() {
        checks.insert(h.bits, h.state);
    }
    let count = |f: fn(&SensorState) -> bool| checks.values().filter(|s| f(s)).count();
    let healthy = count(|s| *s == SensorState::Healthy);
    let judged = healthy + count(|s| *s == SensorState::Unhealthy);
    let inactive = count(|s| matches!(s, SensorState::NotPresent | SensorState::Disabled));
    (healthy, judged, inactive)
}

/// La nota del pannello dei sensori: quanti controlli sono sani e, se ce ne sono,
/// quanti sono assenti o disattivati (al singolare per uno).
fn sensors_note(live: Option<&Live>) -> String {
    let Some(l) = live else {
        return MISSING.to_string();
    };
    let (healthy, judged, inactive) = health_counts(&l.sensors.health);
    // Nessun verdetto (SYS_STATUS non arrivato o scaduto): non è un conto.
    let mut note = if judged == 0 {
        "controlli non noti".to_string()
    } else {
        format!("{healthy} di {judged} controlli sani")
    };
    match inactive {
        0 => {}
        1 => note += " · 1 assente o disattivato",
        n => note += &format!(" · {n} assenti o disattivati"),
    }
    note
}

fn sensors(ui: &mut Ui, view: &View) {
    let t = view.t;
    let specs = &view.profile.sensors;
    let lines: Vec<SensorLine> = specs
        .iter()
        .enumerate()
        .map(|(i, spec)| sensor_line(t, spec, i, view.live))
        .collect();
    let note = sensors_note(view.live);
    // Colonne a larghezza fissa, dalla parola e dal nome più larghi: nessuna si taglia.
    let name_width = specs
        .iter()
        .map(|s| text_width(ui, &s.label, Face::Semibold, 13.0))
        .fold(0.0, f32::max);
    let word_width = widgets::widest_sensor_word(ui, Face::Semibold, 12.0);
    widgets::titled_panel(
        ui,
        t,
        "Sensori a bordo",
        &note,
        |_| {},
        |ui| {
            for (spec, line) in specs.iter().zip(&lines) {
                sensor_row(ui, t, spec, line, [name_width, word_width]);
            }
        },
    );
}

/// La nota di un sensore: il chip e, se il verdetto vale per più sensori, il perché.
fn sensor_note(spec: &SensorSpec, line: &SensorLine) -> String {
    match line.shared {
        Some(shared) => format!("{} · bit {shared}", spec.chip),
        None => spec.chip.clone(),
    }
}

/// Dove stanno nota e valore di una riga dei sensori.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum SensorFit {
    /// Tutto sulla prima riga: nota dopo la parola, valore a destra.
    OneRow,
    /// Il valore sulla prima riga, la nota sotto il nome, a capo se serve.
    NoteBelow,
    /// Sotto il nome la nota e poi il valore: la prima riga non ha posto per il valore.
    BothBelow,
}

/// La regola della riga: la nota va sotto quando non ci sta intera tra la parola e
/// il valore; il valore va sotto quando non ci sta neanche da solo. Nessun testo si
/// accorcia.
fn sensor_fit(room: f32, note: f32, value: f32) -> SensorFit {
    if note + COL_GAP + value <= room {
        SensorFit::OneRow
    } else if value <= room {
        SensorFit::NoteBelow
    } else {
        SensorFit::BothBelow
    }
}

/// Lo spazio tra la pastiglia del ruolo e la nota.
const ROLE_GAP: f32 = 6.0;

/// Una riga: icona, nome, parola di stato (colonne fisse), nota col tipo di chip
/// (preceduta, per un barometro, dalla pastiglia del ruolo) e, a destra, il valore.
/// Quando nota e valore non ci stanno sulla prima riga vanno sotto il nome secondo
/// `sensor_fit`, e la riga cresce.
fn sensor_row(
    ui: &mut Ui,
    t: &Tokens,
    spec: &SensorSpec,
    line: &SensorLine,
    [name_width, word_width]: [f32; 2],
) {
    let width = ui.available_width();
    let name_x = TEXT_AFTER_ICON;
    let word_x = name_x + name_width + COL_GAP;
    let note_x = word_x + word_width + COL_GAP;
    let right = width - PANEL_PAD;
    let below = (right - name_x).max(1.0);
    let role_w = line
        .role
        .as_ref()
        .map_or(0.0, |r| widgets::chip_width(ui, r.word) + ROLE_GAP);
    let note = sensor_note(spec, line);
    let note_w = role_w + text_width(ui, &note, Face::Body, 12.0);
    let value_w = text_width(ui, &line.value, Face::Num, 12.0);
    let fit = sensor_fit(right - note_x, note_w, value_w);
    let note_g = wrapped(
        ui,
        &note,
        Face::Body,
        12.0,
        t.tx2,
        (below - role_w).max(1.0),
    );
    let value_g = wrapped(ui, &line.value, Face::Num, 12.0, t.tx, below);
    // Le righe sotto il nome: prima la nota (con la pastiglia), poi il valore.
    let note_h = note_g.size().y.max(if line.role.is_some() {
        CHIP_HEIGHT
    } else {
        0.0
    });
    let mut below_h = 0.0;
    if fit != SensorFit::OneRow {
        below_h += note_h + EXTRA_GAP;
    }
    if fit == SensorFit::BothBelow {
        below_h += value_g.size().y + EXTRA_GAP;
    }
    let height = if fit == SensorFit::OneRow {
        ROW_HEIGHT
    } else {
        EXTRA_TOP + below_h + EXTRA_BOTTOM
    };
    let rect = row(ui, t, height.max(ROW_HEIGHT), None);
    let first = Rect::from_min_size(rect.min, Vec2::new(rect.width(), ROW_HEIGHT));
    let look = &line.look;
    row_icon(ui, first, look.icon, look.color);
    let x = |dx: f32| rect.left() + dx;
    ui.painter().text(
        Pos2::new(x(name_x), first.center().y),
        Align2::LEFT_CENTER,
        &spec.label,
        Face::Semibold.font(13.0),
        t.tx,
    );
    ui.painter().text(
        Pos2::new(x(word_x), first.center().y),
        Align2::LEFT_CENTER,
        look.word,
        Face::Semibold.font(12.0),
        look.color,
    );
    // La nota con la sua pastiglia, con il centro verticale in `mid`.
    let note_at = |ui: &Ui, left: f32, mid: f32| {
        if let Some(role) = &line.role {
            widgets::paint_chip(
                ui,
                ui.painter(),
                Pos2::new(left, mid),
                role.color,
                role.icon,
                role.word,
            );
        }
        let at = Pos2::new(left + role_w, mid - note_g.size().y / 2.0);
        ui.painter().galley(at, note_g.clone(), t.tx2);
    };
    let centered = |g: &Arc<Galley>| first.center().y - g.size().y / 2.0;
    if fit != SensorFit::BothBelow {
        let at = Pos2::new(x(right) - value_g.size().x, centered(&value_g));
        ui.painter().galley(at, value_g.clone(), t.tx);
    }
    if fit == SensorFit::OneRow {
        note_at(ui, x(note_x), first.center().y);
        return;
    }
    let mut y = rect.top() + EXTRA_TOP;
    note_at(ui, x(name_x), y + note_h / 2.0);
    y += note_h + EXTRA_GAP;
    if fit == SensorFit::BothBelow {
        let at = Pos2::new(x(right) - value_g.size().x, y);
        ui.painter().galley(at, value_g, t.tx);
    }
}

/// Le righe sotto il nome di un sensore: dove comincia la prima, lo spazio tra
/// l'una e l'altra e quello sotto l'ultima.
const EXTRA_TOP: f32 = 26.0;
const EXTRA_GAP: f32 = 2.0;
const EXTRA_BOTTOM: f32 = 6.0;

/// La nota dei messaggi: che cosa sono e quali si mostrano.
const MESSAGES_NOTE: &str = "perché non si può armare · motivi ripetuti negli ultimi 45 s \
                             e non resi incerti da un silenzio della scheda (scelta del \
                             programma)";

/// I messaggi PreArm della scheda: perché non si può armare.
fn messages(ui: &mut Ui, t: &Tokens, live: Option<&Live>) {
    widgets::titled_panel(
        ui,
        t,
        "Cosa dice la scheda",
        MESSAGES_NOTE,
        |_| {},
        |ui| {
            let Some(live) = live else {
                quiet_row(ui, t, Icon::Dash, t.off, MISSING);
                return;
            };
            if live.prearm_ok == Some(true) {
                quiet_row(ui, t, Icon::Check, t.ok, "Controllo PreArm superato");
            } else if live.prearm.is_empty() {
                // La scheda ripete i suoi messaggi solo di tanto in tanto: senza testi non
                // si può dire che vada tutto bene.
                let text = no_reason(live.returned);
                quiet_row(ui, t, Icon::Dash, t.off, text);
            }
            for message in &live.prearm {
                let text_x = TEXT_AFTER_ICON + TIME_COL + COL_GAP;
                let width = ui.available_width() - text_x - PANEL_PAD;
                let galley = wrapped(ui, &message.text, Face::Body, 13.0, t.tx, width);
                let rect = row(ui, t, (galley.size().y + 14.0).max(ROW_HEIGHT), None);
                row_icon(ui, rect, Icon::Alert, t.warn);
                ui.painter().text(
                    Pos2::new(rect.left() + TEXT_AFTER_ICON, rect.center().y),
                    Align2::LEFT_CENTER,
                    clock(message.at),
                    Face::Num.font(12.0),
                    t.tx2,
                );
                let at = Pos2::new(
                    rect.left() + text_x,
                    rect.center().y - galley.size().y / 2.0,
                );
                ui.painter().galley(at, galley, t.tx);
            }
        },
    );
}

/// Una riga con un'icona e una frase sola, per quando non c'è nulla da elencare.
fn quiet_row(ui: &mut Ui, t: &Tokens, icon: Icon, color: Color32, text: &str) {
    let rect = row(ui, t, ROW_HEIGHT, None);
    row_icon(ui, rect, icon, color);
    ui.painter().text(
        Pos2::new(rect.left() + TEXT_AFTER_ICON, rect.center().y),
        Align2::LEFT_CENTER,
        text,
        Face::Body.font(13.0),
        t.tx2,
    );
}

#[cfg(test)]
mod tests {
    use std::collections::HashMap;

    use eframe::egui::style::ScrollStyle;
    use gc_core::calc::motors::EscRecord;
    use gc_core::calib::esc_register::RegisterError;
    use gc_core::checks::{evaluate, Doubt, EscRegisterFact, ParamLookup, PilotFacts};

    use crate::pages::{
        ESC_BOARD_NO_UID as BOARD_NO_UID, ESC_NO_APPDATA as NO_APPDATA,
        ESC_SIM_REGISTER as SIM_REGISTER,
    };
    use gc_core::vehicle::{Baro, Imu};
    use mavlink::dialects::ardupilotmega::{MavParamType, MavSysStatusSensor};

    use super::*;
    use crate::testkit::{self, SCALES, SIZES};
    use crate::theme::{tokens, ThemeKind};

    fn report(id: &str, status: PieceStatus) -> PieceReport {
        PieceReport {
            id: id.to_string(),
            number: 1,
            title: id.to_string(),
            plan_ref: "0".to_string(),
            status,
            detail: String::new(),
            reread: status == PieceStatus::Unknown,
        }
    }

    #[test]
    fn next_piece_skips_done_after_flight_and_unread() {
        use PieceStatus::*;
        let reports = [
            report("a", Done),
            report("b", AfterFlight),
            report("c", Partial),
            report("d", Todo),
        ];
        assert_eq!(next_piece(&reports), Some("c"));
        assert_eq!(next_piece(&reports[..2]), None);
        assert_eq!(next_piece(&[report("x", Blocked)]), Some("x"));
        assert_eq!(
            next_piece(&[report("u", Unknown), report("t", Todo)]),
            Some("t")
        );
        assert_eq!(next_piece(&[]), None);
    }

    #[test]
    fn an_unread_piece_makes_the_action_a_reread() {
        use PieceStatus::*;
        let all_read = [report("a", Done), report("b", Todo)];
        assert_eq!(next_action(&all_read), Next::Piece("b"));
        assert_eq!(next_action(&[report("a", Done)]), Next::Nothing);
        // Un pezzo non letto, anche dopo quello da fare: si rileggono i parametri e
        // nessun pezzo ha il pulsante principale.
        let one_unread = [report("a", Done), report("b", Todo), report("c", Unknown)];
        assert_eq!(next_action(&one_unread), Next::Reread);
        assert_eq!(unread(&one_unread), 1);
        // Un pezzo in dubbio per un valore incerto: si rilegge, e il pulsante
        // principale non salta su un pezzo dopo di lui.
        let mut doubt = report("c", InDoubt);
        doubt.reread = true;
        let uncertain_only = [report("a", Done), doubt.clone(), report("d", Todo)];
        assert_eq!(next_action(&uncertain_only), Next::Reread);
        assert_eq!(uncertain(&uncertain_only), 1);
        // In dubbio solo per una scrittura aperta: niente riga, si chiude da sé.
        let writing_only = [report("a", Done), report("c", InDoubt), report("d", Todo)];
        assert_eq!(next_action(&writing_only), Next::Piece("d"));
        assert_eq!(uncertain(&writing_only), 0);
    }

    #[test]
    fn the_list_note_counts_done_and_unread() {
        use PieceStatus::*;
        assert_eq!(
            readiness_note(None, 9),
            "— di 9 fatti · nell'ordine in cui si fanno"
        );
        let none_unread = [report("a", Done), report("b", Todo)];
        assert_eq!(
            readiness_note(Some(&none_unread), 9),
            "1 di 9 fatti · nell'ordine in cui si fanno"
        );
        let one = [report("a", Done), report("b", Unknown)];
        assert_eq!(
            readiness_note(Some(&one), 9),
            "1 di 9 fatti · 1 non letto · nell'ordine in cui si fanno"
        );
        let two = [report("a", Unknown), report("b", Unknown)];
        assert_eq!(
            readiness_note(Some(&two), 9),
            "0 di 9 fatti · 2 non letti · nell'ordine in cui si fanno"
        );
    }

    #[test]
    fn an_unread_piece_is_drawn_as_no_data_not_as_to_do() {
        let t = tokens(ThemeKind::Dark);
        assert_eq!(segment(&t, Some(PieceStatus::Unknown)), Segment::Empty);
        assert_eq!(segment(&t, None), Segment::Empty);
        for status in [
            PieceStatus::Todo,
            PieceStatus::Blocked,
            PieceStatus::AfterFlight,
        ] {
            assert_eq!(
                segment(&t, Some(status)),
                Segment::Filled(t.line),
                "{status:?}"
            );
        }
        assert_eq!(segment(&t, Some(PieceStatus::Done)), Segment::Filled(t.ok));
    }

    #[test]
    fn attitude_note_shows_the_measured_rate_or_a_dash() {
        assert_eq!(attitude_note(Some(9.6)), "assetto dalla scheda · 10 Hz");
        assert_eq!(attitude_note(Some(4.0)), "assetto dalla scheda · 4 Hz");
        assert_eq!(attitude_note(None), "assetto dalla scheda · — Hz");
    }

    #[test]
    fn heading_is_whole_degrees_from_0_to_359() {
        assert_eq!(heading_deg(0.0), 0.0);
        assert_eq!(heading_deg(-std::f32::consts::FRAC_PI_2), 270.0);
        assert_eq!(heading_deg(359.8f32.to_radians()), 0.0);
    }

    fn health(state: SensorState, shared: bool, bits: u32) -> Option<SensorHealth> {
        Some(SensorHealth {
            state,
            shared,
            bits,
        })
    }

    #[test]
    fn shared_bits_count_once() {
        use SensorState::*;
        // Due IMU e due barometri con un bit comune: cinque righe con verdetto ma tre
        // controlli (IMU, barometri, bussola), due sani; il GPS è disattivato e un
        // sensore ancora ignoto non conta.
        let rows = [
            health(Healthy, true, 3),
            health(Healthy, true, 3),
            health(Unhealthy, true, 8),
            health(Unhealthy, true, 8),
            health(Healthy, false, 4),
            health(Disabled, false, 32),
            health(Unknown, false, 16),
            None,
        ];
        assert_eq!(health_counts(&rows), (2, 3, 1));
    }

    fn live_with(health: Vec<Option<SensorHealth>>) -> Live {
        Live {
            attitude: None,
            attitude_hz: None,
            prearm_ok: None,
            prearm: Vec::new(),
            returned: false,
            sensors: Snapshot {
                health,
                ..Snapshot::default()
            },
        }
    }

    #[test]
    fn the_sensors_note_has_the_right_plural() {
        use SensorState::*;
        assert_eq!(sensors_note(None), "—");
        let one = live_with(vec![health(Healthy, false, 1), health(Disabled, false, 2)]);
        assert_eq!(
            sensors_note(Some(&one)),
            "1 di 1 controlli sani · 1 assente o disattivato"
        );
        let two = live_with(vec![
            health(Healthy, false, 1),
            health(NotPresent, false, 2),
            health(Disabled, false, 4),
        ]);
        assert_eq!(
            sensors_note(Some(&two)),
            "1 di 1 controlli sani · 2 assenti o disattivati"
        );
        let none = live_with(vec![health(Healthy, false, 1)]);
        assert_eq!(sensors_note(Some(&none)), "1 di 1 controlli sani");
        // Nessun verdetto: non è un conto.
        let unknown = live_with(vec![health(Unknown, false, 1), health(Unknown, false, 2)]);
        assert_eq!(sensors_note(Some(&unknown)), "controlli non noti");
        let unknown_and_off =
            live_with(vec![health(Unknown, false, 1), health(Disabled, false, 2)]);
        assert_eq!(
            sensors_note(Some(&unknown_and_off)),
            "controlli non noti · 1 assente o disattivato"
        );
    }

    #[test]
    fn a_sensor_row_moves_note_and_value_below_only_when_they_do_not_fit() {
        // Spazio 200: nota 120 + 10 + valore 70 ci stanno esatti.
        assert_eq!(sensor_fit(200.0, 120.0, 70.0), SensorFit::OneRow);
        assert_eq!(sensor_fit(200.0, 120.5, 70.0), SensorFit::NoteBelow);
        assert_eq!(sensor_fit(200.0, 300.0, 200.0), SensorFit::NoteBelow);
        assert_eq!(sensor_fit(200.0, 10.0, 200.5), SensorFit::BothBelow);
    }

    fn text(secs_before: u64, now: SystemTime, line: &str) -> StatusText {
        let at = now - Duration::from_secs(secs_before);
        StatusText {
            at,
            first_at: at,
            count: 1,
            severity: 4,
            text: line.to_string(),
            arrived: std::time::Instant::now(),
            board_ms: None,
        }
    }

    #[test]
    fn only_prearm_reasons_repeated_in_the_last_45_s_are_current() {
        let now = SystemTime::UNIX_EPOCH + Duration::from_secs(100_000);
        let mut v = Vehicle::default();
        v.texts.push_back(text(46, now, "PreArm: Vecchio di 46 s"));
        v.texts.push_back(text(45, now, "PreArm: Di 45 s giusti"));
        v.texts.push_back(text(44, now, "PreArm: Di 44 s"));
        v.texts.push_back(text(1, now, "Non è un PreArm"));
        let shown: Vec<String> = current_prearm(&v, now)
            .into_iter()
            .map(|t| t.text)
            .collect();
        assert_eq!(shown, ["PreArm: Di 45 s giusti", "PreArm: Di 44 s"]);
        // Un istante dopo, quello di 45 s esce.
        let later = now + Duration::from_millis(1);
        let shown: Vec<String> = current_prearm(&v, later)
            .into_iter()
            .map(|t| t.text)
            .collect();
        assert_eq!(shown, ["PreArm: Di 44 s"]);
        // Controllo superato: nessun motivo, anche recente.
        let bit = MavSysStatusSensor::MAV_SYS_STATUS_PREARM_CHECK.bits();
        v.sensors.present = bit;
        v.sensors.enabled = bit;
        v.sensors.healthy = bit;
        assert!(current_prearm(&v, now).is_empty());
    }

    /// La nota del pannello dei motivi dice la regola vera in ogni cammino, ed è
    /// disegnata intera alla finestra minima.
    #[test]
    fn the_reasons_note_is_drawn_whole_at_the_minimum_window() {
        assert_eq!(
            MESSAGES_NOTE,
            "perché non si può armare · motivi ripetuti negli ultimi 45 s e non resi \
             incerti da un silenzio della scheda (scelta del programma)"
        );
        let profile = Profile::embedded();
        let t = tokens(ThemeKind::Dark);
        let live = widest_live(&profile, SensorState::Unhealthy, true, Some(1.0));
        let pieces = piece_cases(&profile);
        let view = View {
            t: &t,
            profile: &profile,
            pieces: Some(&pieces[0]),
            live: Some(&live),
        };
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let shot = testkit::draw(&ctx, SIZES[0], ScrollStyle::solid(), |ui| {
            body(ui, &view);
        });
        testkit::check(&shot, "1000×640, nota dei motivi");
        let squeeze = |s: &str| s.split_whitespace().collect::<String>();
        assert!(
            shot.texts
                .iter()
                .any(|d| squeeze(&d.text) == squeeze(MESSAGES_NOTE)),
            "la nota dei motivi non è disegnata intera"
        );
    }

    #[test]
    fn without_reasons_the_sentence_says_why_after_a_return() {
        assert_eq!(no_reason(false), "Nessun motivo ricevuto negli ultimi 45 s");
        assert_eq!(
            no_reason(true),
            "Nessun motivo ricevuto dopo l'ultima interruzione degli heartbeat"
        );
        // Un motivo di 10 s fa, prima di un ritorno di 5 s fa: non è attuale, e la
        // frase non può dire "negli ultimi 45 s".
        let now = SystemTime::UNIX_EPOCH + Duration::from_secs(100_000);
        let mut v = Vehicle::default();
        let mut reason = text(10, now, "PreArm: Prima del silenzio");
        let origin = std::time::Instant::now();
        reason.arrived = origin;
        v.texts.push_back(reason);
        v.gaps.push_back(gc_core::vehicle::LinkGap {
            lost_at: now - Duration::from_secs(8),
            lost_seen: origin + Duration::from_secs(2),
            back_at: now - Duration::from_secs(5),
            back_seen: origin + Duration::from_secs(5),
            kind: gc_core::vehicle::GapKind::Long,
            confirmed: false,
        });
        // Quello che la pagina copia: nessun motivo attuale, e il perché.
        let profile = Profile::embedded();
        let mut s = gc_core::link::Shared::default();
        s.link.state = gc_core::link::LinkState::Connected;
        s.vehicle = v;
        let live = live_from(&s, &profile, now);
        assert!(live
            .as_ref()
            .is_some_and(|l| l.prearm.is_empty() && l.returned));
        // 46 s dopo il ritorno la regola dell'interruzione non serve più a spiegarlo.
        let later = now + Duration::from_secs(41);
        let live = live_from(&s, &profile, later);
        assert!(live.as_ref().is_some_and(|l| !l.returned));
        // Senza collegamento attivo, niente.
        s.link.state = gc_core::link::LinkState::Lost;
        assert!(live_from(&s, &profile, now).is_none());
    }

    // --- Disposizione: nessun testo accorciato o sovrapposto. -----------------------

    /// I parametri della scheda di riferimento, tutti o senza alcuni.
    fn baseline(skip: &[&str]) -> HashMap<String, f32> {
        gc_core::sim::baseline_params()
            .into_iter()
            .filter(|(name, _)| !skip.contains(&name.as_str()))
            .collect()
    }

    /// Una lettura incompleta: i nomi che mancano sono "non letti".
    struct Unread(HashMap<String, f32>);

    impl ParamLookup for Unread {
        fn value(&self, name: &str) -> Option<f32> {
            self.0.value(name)
        }
        fn kind(&self, name: &str) -> Option<MavParamType> {
            self.0.kind(name)
        }
        fn all_read(&self) -> bool {
            false
        }
    }

    /// I testi veri più lunghi dei pezzi: la scheda di riferimento, una scheda a cui
    /// mancano gli offset e gli estremi dei canali, una lettura a cui mancano gli
    /// stessi; e ogni stato su ogni riga, per le pastiglie.
    fn piece_cases(profile: &Profile) -> Vec<Vec<PieceReport>> {
        let gone = [
            "INS_ACCOFFS_X",
            "INS_ACC2OFFS_X",
            "COMPASS_OFS_X",
            "RC1_MIN",
            "RC2_MAX",
            "RC3_MIN",
            "RC4_MAX",
            "BATT_CAPACITY",
            "FS_THR_ENABLE",
            "INS_HNTCH_ENABLE",
            "FRAME_CLASS",
        ];
        let pilot = PilotFacts::default();
        let mut cases = vec![
            evaluate(
                profile,
                &baseline(&[]),
                &pilot,
                EscRegisterFact::Latest(None),
            ),
            evaluate(
                profile,
                &baseline(&gone),
                &pilot,
                EscRegisterFact::Latest(None),
            ),
            evaluate(
                profile,
                &Unread(baseline(&gone)),
                &pilot,
                EscRegisterFact::Latest(None),
            ),
            evaluate(
                profile,
                &HashMap::new(),
                &pilot,
                EscRegisterFact::Latest(None),
            ),
        ];
        // Il pezzo degli ESC in ogni caso del registro: calibrati, da rifare con
        // un cambio di parametro, registro rifiutato (il motivo più lungo), le
        // calibrazioni passate non lette (la frase più lunga).
        let params = baseline(&[]);
        let value = |name: &str| params.get(name).copied().unwrap_or_default();
        let record = EscRecord {
            mot_pwm_type: value("MOT_PWM_TYPE"),
            rc_speed: value("RC_SPEED"),
            mot_pwm_min: value("MOT_PWM_MIN"),
            mot_pwm_max: value("MOT_PWM_MAX"),
            date: "2026-12-02".to_string(),
            board: Some("0123456789abcdef".to_string()),
        };
        let old = EscRecord {
            mot_pwm_type: record.mot_pwm_type + 1.0,
            rc_speed: record.rc_speed + 100.0,
            ..record.clone()
        };
        let refused = RegisterError::Io(NO_APPDATA.to_string());
        for esc in [
            EscRegisterFact::Latest(Some(&record)),
            EscRegisterFact::Latest(Some(&old)),
            EscRegisterFact::Refused(&refused),
            EscRegisterFact::NotRead(BOARD_NO_UID),
            EscRegisterFact::NotRead(SIM_REGISTER),
        ] {
            cases.push(evaluate(profile, &params, &pilot, esc));
        }
        // I pezzi 8 e 9 sulla scheda del banco; e il notch acceso nei due modi in
        // cui il dettaglio è più lungo: con tutti i difetti del giudizio, e con
        // i suoi parametri che mancano (il giudizio è provato in `gc-core`,
        // `tests/checks.rs`).
        let bench =
            || -> HashMap<String, f32> { gc_core::sim::bench_params().into_iter().collect() };
        cases.push(evaluate(
            profile,
            &bench(),
            &pilot,
            EscRegisterFact::Latest(None),
        ));
        let mut faulty = bench();
        for (name, v) in [
            ("INS_HNTCH_ENABLE", 1.0),
            ("INS_HNTCH_MODE", 0.0),
            ("INS_HNTCH_FREQ", 80.0),
            ("INS_HNTCH_BW", 40.0),
            ("INS_HNTCH_REF", 0.0),
            ("INS_HNTCH_OPTS", 0.0),
        ] {
            faulty.insert(name.into(), v);
        }
        cases.push(evaluate(
            profile,
            &faulty,
            &pilot,
            EscRegisterFact::Latest(None),
        ));
        let mut absent = bench();
        absent.insert("INS_HNTCH_ENABLE".into(), 1.0);
        cases.push(evaluate(
            profile,
            &absent,
            &pilot,
            EscRegisterFact::Latest(None),
        ));
        let statuses = [
            PieceStatus::Done,
            PieceStatus::Partial,
            PieceStatus::Todo,
            PieceStatus::Blocked,
            PieceStatus::AfterFlight,
            PieceStatus::Unknown,
            PieceStatus::InDoubt,
        ];
        let mut every = cases[2].clone();
        for (i, r) in every.iter_mut().enumerate() {
            r.status = statuses[i % statuses.len()];
        }
        cases.push(every);
        // Nessun pezzo non letto: la riga del prossimo pezzo ha il pulsante.
        let mut todo = cases[1].clone();
        for r in &mut todo {
            if r.status == PieceStatus::Unknown {
                r.status = PieceStatus::Todo;
            }
        }
        cases.push(todo);
        // Il dettaglio più lungo del joypad: cancello superato, una differenza fuori dal
        // cancello e nessun joypad scelto.
        let mut joypad = baseline(&[]);
        if let Some(spec) = profile.pieces.iter().find(|s| s.id == "joypad") {
            for name in &spec.params {
                if let Some(rec) = profile.recommended_for(name) {
                    joypad.insert(name.clone(), rec.value);
                }
            }
        }
        joypad.insert("PILOT_SPD_UP".into(), 2.5);
        let longest = evaluate(profile, &joypad, &pilot, EscRegisterFact::Latest(None));
        let detail = longest.iter().find(|r| r.id == "joypad").map(|r| &r.detail);
        assert_eq!(
            detail.map(String::as_str),
            Some(
                "Da completare: PILOT_SPD_UP 2,5 (consigliato 1,5); Nessun joypad scelto: la \
                 prova al banco si fa con il joypad"
            )
        );
        cases.push(longest);
        cases
    }

    /// I testi PreArm veri di ArduCopter, uno di 50 caratteri e uno lungo.
    const PREARM: [&str; 3] = [
        "PreArm: 3D Accel calibration needed",
        "PreArm: Compass offsets too high, check the motors",
        "PreArm: Battery 1 below minimum arming voltage, check the battery and the \
         BATT_ARM_VOLT parameter before arming again",
    ];

    /// La scheda con i valori più larghi che le righe possono mostrare.
    fn widest_live(
        profile: &Profile,
        state: SensorState,
        attitude: bool,
        baro_primary: Option<f32>,
    ) -> Live {
        let now = SystemTime::now();
        let imu = Imu {
            at_ms: 1,
            acc_g: [-32.768, -32.768, -32.768],
            gyro_dps: [0.0; 3],
            temp_c: Some(-40.0),
        };
        let baro = Baro {
            at_ms: 1,
            press_hpa: 1013.25,
            temp_c: -40.0,
        };
        Live {
            attitude: attitude.then_some(Attitude {
                roll: -3.0,
                pitch: -1.5,
                yaw: 6.0,
            }),
            attitude_hz: Some(400.0),
            prearm_ok: Some(false),
            prearm: PREARM.iter().map(|t| text(3, now, t)).collect(),
            returned: false,
            sensors: Snapshot {
                health: profile
                    .sensors
                    .iter()
                    .map(|s| {
                        let shared = s.key.starts_with("imu") || s.key.starts_with("baro");
                        health(state, shared, 1)
                    })
                    .collect(),
                imu: [Some(imu), Some(imu)],
                baro: [Some(baro), Some(baro)],
                mag_mgauss: Some([-32768.0, -32768.0, -32768.0]),
                gps: Some(Gps {
                    fix: 5,
                    sats: Some(99),
                    hdop: Some(655.34),
                }),
                baro_primary,
            },
        }
    }

    /// Una lettura completa in cui alcuni valori sono in dubbio: per `doubt` il nome
    /// non ha valore, come per `ParamStore`.
    struct Doubted {
        values: HashMap<String, f32>,
        doubts: Vec<(&'static str, Doubt)>,
    }

    impl ParamLookup for Doubted {
        fn value(&self, name: &str) -> Option<f32> {
            self.values
                .value(name)
                .filter(|_| self.doubt(name).is_none())
        }
        fn kind(&self, name: &str) -> Option<MavParamType> {
            self.values
                .kind(name)
                .filter(|_| self.doubt(name).is_none())
        }
        fn all_read(&self) -> bool {
            true
        }
        fn doubt(&self, name: &str) -> Option<Doubt> {
            self.doubts
                .iter()
                .find(|(n, _)| *n == name)
                .map(|(_, d)| *d)
        }
    }

    /// La scheda di riferimento senza INS_ACC2OFFS_X (assente su questo firmware),
    /// con una scrittura aperta di INS_ACCOFFS_X e di FS_THR_ENABLE e i valori
    /// incerti degli offset della bussola e di BATT_CAPACITY.
    fn doubted_reports(profile: &Profile) -> Vec<PieceReport> {
        let mut values = baseline(&[]);
        values.remove("INS_ACC2OFFS_X");
        let lookup = Doubted {
            values,
            doubts: vec![
                ("INS_ACCOFFS_X", Doubt::Writing),
                ("FS_THR_ENABLE", Doubt::Writing),
                ("COMPASS_OFS_X", Doubt::Uncertain),
                ("COMPASS_OFS_Y", Doubt::Uncertain),
                ("BATT_CAPACITY", Doubt::Uncertain),
            ],
        };
        evaluate(
            profile,
            &lookup,
            &PilotFacts::default(),
            EscRegisterFact::Latest(None),
        )
    }

    /// Tre stati veri e distinti: non letto, in dubbio, assente su questo firmware.
    /// Un pezzo in dubbio ha la sua pastiglia (icona e parola, non il colore da solo)
    /// e il suo motivo, mai "Non letto"; un dubbio non cambia gli altri pezzi. Alle
    /// due finestre, nei due temi, senza testi tagliati o sovrapposti.
    #[test]
    fn a_piece_in_doubt_says_so_at_both_sizes_and_themes() {
        let profile = Profile::embedded();
        let reports = doubted_reports(&profile);
        let status = |id: &str| reports.iter().find(|r| r.id == id).map(|r| r.status);
        // FS_THR_ENABLE lo legge anche il cancello del joypad: in dubbio anche quello.
        for id in ["accel", "bussola", "joypad", "batteria", "failsafe"] {
            assert_eq!(status(id), Some(PieceStatus::InDoubt), "{id}");
        }
        // Il telaio non ha dubbi: il suo verdetto resta quello di sempre.
        let clean = baseline(&[]);
        let plain = evaluate(
            &profile,
            &clean,
            &PilotFacts::default(),
            EscRegisterFact::Latest(None),
        );
        let plain_status = plain.iter().find(|r| r.id == "telaio").map(|r| r.status);
        assert_eq!(status("telaio"), plain_status);
        // Valori incerti (bussola, batteria): si rileggono, e la riga lo dice.
        assert_eq!(next_action(&reports), Next::Reread);
        let note = readiness_note(Some(&reports), profile.pieces.len());
        assert!(note.contains("5 in dubbio"), "{note}");
        assert!(!note.contains("non lett"), "{note}");
        for kind in [ThemeKind::Dark, ThemeKind::Light] {
            let t = tokens(kind);
            let ctx = testkit::context(kind, 1.0);
            let live = widest_live(&profile, SensorState::Unknown, false, None);
            let view = View {
                t: &t,
                profile: &profile,
                pieces: Some(&reports),
                live: Some(&live),
            };
            for size in SIZES {
                let case = testkit::case(size, kind, 1.0, "pezzi in dubbio");
                let shot = testkit::draw(&ctx, size, ScrollStyle::solid(), |ui| {
                    body(ui, &view);
                });
                testkit::check(&shot, &case);
                let has = |s: &str| shot.texts.iter().any(|d| d.text.contains(s));
                // Le pastiglie scrivono la parola in maiuscolo.
                assert!(has("IN DUBBIO"), "{case:?}: pastiglia");
                assert!(!has("NON LETTO"), "{case:?}: un dubbio detto non letto");
                assert!(!has("Non letto"), "{case:?}: un dubbio detto non letto");
                assert!(
                    has("Scrittura in corso: INS_ACCOFFS_X (aspetta la risposta della scheda)"),
                    "{case:?}: scrittura"
                );
                assert!(
                    has("Valori incerti sulla scheda: COMPASS_OFS_X, COMPASS_OFS_Y (rileggi i"),
                    "{case:?}: valori incerti"
                );
                assert!(has("BATT_CAPACITY valore incerto"), "{case:?}: batteria");
                assert!(has("5 in dubbio"), "{case:?}: nota");
                assert!(has(REREAD), "{case:?}: manca \"{REREAD}\"");
                assert!(
                    has("2 pezzi con un valore incerto: il valore della scheda può"),
                    "{case:?}: la riga della rilettura"
                );
                assert!(!has("Completa ora"), "{case:?}: pulsante su un pezzo");
            }
            // La frase più lunga della riga: un pezzo non letto e due con un
            // valore incerto.
            let mut mixed = reports.clone();
            if let Some(r) = mixed.iter_mut().find(|r| r.id == "telaio") {
                r.status = PieceStatus::Unknown;
                r.detail = "Non letto dalla scheda: FRAME_CLASS".to_string();
                r.reread = true;
            }
            let view = View {
                t: &t,
                profile: &profile,
                pieces: Some(&mixed),
                live: Some(&live),
            };
            for size in SIZES {
                let case = testkit::case(size, kind, 1.0, "non letto e incerti");
                let shot = testkit::draw(&ctx, size, ScrollStyle::solid(), |ui| {
                    body(ui, &view);
                });
                testkit::check(&shot, &case);
                let has = |s: &str| shot.texts.iter().any(|d| d.text.contains(s));
                assert!(has(&reread_text(1, 2)), "{case:?}: la riga della rilettura");
            }
        }
    }

    /// Le frasi della riga che fa rileggere i parametri, per ogni combinazione.
    #[test]
    fn the_reread_row_says_how_many_and_why() {
        let unread = "alcuni parametri non sono arrivati dalla scheda, e senza quelli non c'è \
                      un verdetto. Rileggili.";
        let uncertain = "il valore della scheda può essere una copia in ritardo, e solo una \
                         lettura nuova dà un verdetto. Rileggili.";
        assert_eq!(reread_text(1, 0), format!("1 pezzo non letto: {unread}"));
        assert_eq!(reread_text(2, 0), format!("2 pezzi non letti: {unread}"));
        assert_eq!(
            reread_text(0, 1),
            format!("1 pezzo con un valore incerto: {uncertain}")
        );
        assert_eq!(
            reread_text(0, 2),
            format!("2 pezzi con un valore incerto: {uncertain}")
        );
        assert_eq!(
            reread_text(1, 1),
            "1 pezzo non letto, 1 con un valore incerto: alcuni parametri non sono arrivati \
             dalla scheda e alcuni valori sono incerti, e senza una lettura nuova non c'è un \
             verdetto. Rileggili."
        );
    }

    /// Ogni caso alla finestra e alla scala date: pezzi, sensori, messaggi, avvisi.
    fn sweep(kind: ThemeKind, scales: &[f32]) {
        let profile = Profile::embedded();
        let t = tokens(kind);
        let pieces = piece_cases(&profile);
        let lives = [
            widest_live(&profile, SensorState::Unhealthy, true, Some(1.0)),
            widest_live(&profile, SensorState::NotPresent, false, Some(0.0)),
            widest_live(&profile, SensorState::Unknown, false, None),
        ];
        for &ppp in scales {
            let ctx = testkit::context(kind, ppp);
            for size in SIZES {
                let draw = |what: &str, view: &View| {
                    let case = testkit::case(size, kind, ppp, what);
                    let shot = testkit::draw(&ctx, size, ScrollStyle::solid(), |ui| {
                        body(ui, view);
                    });
                    testkit::check(&shot, &case);
                    shot
                };
                draw(
                    "scollegato",
                    &View {
                        t: &t,
                        profile: &profile,
                        pieces: None,
                        live: None,
                    },
                );
                for (n, reports) in pieces.iter().enumerate() {
                    let live = &lives[n % lives.len()];
                    let what = format!("pezzi {n}");
                    let view = View {
                        t: &t,
                        profile: &profile,
                        pieces: Some(reports),
                        live: Some(live),
                    };
                    let shot = draw(&what, &view);
                    // Le parole che la regola chiede si vedono intere.
                    let has = |s: &str| shot.texts.iter().any(|d| d.text.contains(s));
                    if reports.iter().any(|r| r.status == PieceStatus::Unknown) {
                        assert!(has(REREAD), "{what}: manca \"{REREAD}\"");
                        assert!(!has("Completa ora"), "{what}: pulsante su un pezzo");
                    }
                    // Il ruolo dei barometri, letto da BARO_PRIMARY: tutti e due quando
                    // il parametro c'è, nessuno quando manca.
                    let known = live.sensors.baro_primary.is_some();
                    assert_eq!(has("PRIMARIO"), known, "{what}: ruolo primario");
                    assert_eq!(has("SECONDARIO"), known, "{what}: ruolo secondario");
                    // E ognuno sulla riga del suo barometro (BARO_PRIMARY 1 = BMP581).
                    let (bmp, ms) = if live.sensors.baro_primary == Some(1.0) {
                        ("PRIMARIO", "SECONDARIO")
                    } else if live.sensors.baro_primary == Some(0.0) {
                        ("SECONDARIO", "PRIMARIO")
                    } else {
                        ("—", "—")
                    };
                    assert_eq!(row_role(&shot, "Barometro 2"), bmp, "{what}: BMP581");
                    assert_eq!(row_role(&shot, "Barometro 1"), ms, "{what}: MS5611");
                }
                // Nessun motivo attuale, appena dopo un ritorno e senza: ogni frase
                // intera.
                for returned in [true, false] {
                    let mut live = widest_live(&profile, SensorState::Unhealthy, true, None);
                    live.prearm.clear();
                    live.returned = returned;
                    let view = View {
                        t: &t,
                        profile: &profile,
                        pieces: Some(&pieces[0]),
                        live: Some(&live),
                    };
                    let what = format!("nessun motivo, ritorno {returned}");
                    let shot = draw(&what, &view);
                    let phrase = no_reason(returned);
                    assert!(
                        shot.texts.iter().any(|d| d.text == phrase),
                        "{what}: manca \"{phrase}\""
                    );
                }
            }
        }
    }

    /// La riga di un sensore con nota e valore sotto il nome (`SensorFit::BothBelow`)
    /// c'è solo per finestre di circa 1270-1320 px, quando la colonna di destra è
    /// stretta e il valore del GPS è lungo: si cerca la larghezza e la si controlla
    /// disegnata, con le altre vicine, a ogni scala.
    #[test]
    fn a_sensor_row_with_note_and_value_below_is_drawn_whole() {
        let profile = Profile::embedded();
        let t = tokens(ThemeKind::Dark);
        let live = widest_live(&profile, SensorState::NotPresent, false, Some(1.0));
        let view = View {
            t: &t,
            profile: &profile,
            pieces: None,
            live: Some(&live),
        };
        for ppp in crate::testkit::SCALES {
            let ctx = testkit::context(ThemeKind::Dark, ppp);
            let mut below = 0;
            for w in (1240..=1360).step_by(4) {
                let size = eframe::egui::vec2(w as f32, 860.0);
                let case = testkit::case(size, ThemeKind::Dark, ppp, "GPS sotto il nome");
                let shot = testkit::draw(&ctx, size, ScrollStyle::solid(), |ui| {
                    body(ui, &view);
                });
                testkit::check(&shot, &case);
                let find = |text: &str| shot.texts.iter().find(|d| d.text == text).map(|d| d.rect);
                let (Some(name), Some(value)) = (find("GPS"), find(&live_gps_value(&live))) else {
                    panic!("{case}: riga del GPS");
                };
                if value.top() > name.bottom() {
                    below += 1;
                }
            }
            assert!(
                below > 0,
                "scala {ppp}: il valore del GPS non va mai sotto il nome"
            );
        }
    }

    fn live_gps_value(live: &Live) -> String {
        gps_value(live.sensors.gps.expect("GPS"))
    }

    /// La pastiglia del ruolo nella riga del sensore `label`: la prima pastiglia di
    /// ruolo dall'altezza del nome in giù (sulla stessa riga o subito sotto).
    fn row_role(shot: &testkit::Shot, label: &str) -> String {
        let name = shot
            .texts
            .iter()
            .find(|d| d.text == label)
            .unwrap_or_else(|| panic!("manca la riga {label}"))
            .rect;
        shot.texts
            .iter()
            .filter(|d| ["PRIMARIO", "SECONDARIO", "—"].contains(&d.text.as_str()))
            .filter(|d| d.rect.left() > name.left() - 1.0 && d.rect.top() >= name.top() - 6.0)
            .min_by(|a, b| a.rect.top().total_cmp(&b.rect.top()))
            .map(|d| d.text.clone())
            .unwrap_or_else(|| panic!("nessuna pastiglia di ruolo per {label}"))
    }

    /// Il sottoinsieme che gira sempre: un tema, scale 1 e 2, le due finestre.
    #[test]
    fn the_overview_never_cuts_or_overlaps_text() {
        sweep(ThemeKind::Dark, &[1.0, 2.0]);
    }

    // Le prove intere (due temi, quattro scale) sono lente: le fa girare il
    // coordinatore all'unione dei rami, con `cargo test -- --ignored`.
    #[test]
    #[ignore = "lenta: la fa girare il coordinatore all'unione"]
    fn the_overview_never_cuts_or_overlaps_text_dark_every_scale() {
        sweep(ThemeKind::Dark, &SCALES);
    }

    #[test]
    #[ignore = "lenta: la fa girare il coordinatore all'unione"]
    fn the_overview_never_cuts_or_overlaps_text_light_every_scale() {
        sweep(ThemeKind::Light, &SCALES);
    }

    /// Un solo giudizio, due viste: per i cinque pezzi di configurazione sulla
    /// scheda del banco la pastiglia in testa alla pagina (`piece_header`, da
    /// `cx.pieces`) e la riga della Panoramica dicono la stessa parola di stato e
    /// lo stesso dettaglio, interi, in ogni tema e a ogni finestra.
    #[test]
    fn piece_page_and_overview_agree() {
        let profile = Profile::embedded();
        let bench: HashMap<String, f32> = gc_core::sim::bench_params().into_iter().collect();
        let reports = evaluate(
            &profile,
            &bench,
            &PilotFacts::default(),
            EscRegisterFact::Latest(None),
        );
        let gcs = gc_core::link::Gcs::start(Box::new(|| {}));
        let window = eframe::Frame::_new_kittest();
        let pilot = crate::banner::tests::stepped_pilot().0;
        let pilot_status = pilot.status();
        for kind in [ThemeKind::Dark, ThemeKind::Light] {
            let t = tokens(kind);
            let ctx = testkit::context(kind, 1.0);
            for size in SIZES {
                let overview = testkit::draw(&ctx, size, ScrollStyle::solid(), |ui| {
                    body(
                        ui,
                        &View {
                            t: &t,
                            profile: &profile,
                            pieces: Some(&reports),
                            live: None,
                        },
                    );
                });
                for id in ["telaio", "batteria", "failsafe", "iniziali", "notch"] {
                    let report = reports.iter().find(|r| r.id == id).expect("pezzo");
                    let mut map_key = crate::keystore::MapKey::user();
                    let page = testkit::draw(&ctx, size, ScrollStyle::solid(), |ui| {
                        let cx = PageCx {
                            board_video: None,
                            gcs: &gcs,
                            profile: &profile,
                            tokens: &t,
                            meta: gc_core::params::meta::MetaDb::embedded(),
                            pieces: Some(&reports),
                            sim: None,
                            window: &window,
                            goto: None,
                            map_key: &mut map_key,
                            esc: &mut crate::pages::EscStore::load(None),
                            rail_settled: true,
                            pilot: &pilot,
                            pilot_status: &pilot_status,
                            vehicle: None,
                            fake_pad: None,
                            handoff: None,
                            now: std::time::Instant::now(),
                            wall: std::time::SystemTime::now(),
                        };
                        crate::config_ui::piece_header(ui, &cx, id);
                    });
                    let word = widgets::status_look(&t, report.status).word.to_uppercase();
                    let row = format!("{} · piano {}", report.detail, report.plan_ref);
                    for (view, shot, line) in [
                        ("pagina", &page, report.detail.as_str()),
                        ("Panoramica", &overview, row.as_str()),
                    ] {
                        let case = testkit::case(size, kind, 1.0, &format!("{id}, {view}"));
                        let detail = shot.texts.iter().find(|d| d.text == line);
                        assert!(detail.is_some(), "{case}: dettaglio «{line}» non intero");
                        // Sulla Panoramica la parola sta sulla riga del pezzo, non in
                        // un altro che dice lo stesso: il suo centro cade fra il
                        // titolo e il fondo del dettaglio. La pagina ha una sola
                        // pastiglia.
                        let title = profile.pieces.iter().find(|p| p.id == id);
                        let title =
                            title.and_then(|p| shot.texts.iter().find(|d| d.text == p.title));
                        let on_row = |y: f32| match (view, title, detail) {
                            ("Panoramica", Some(t), Some(d)) => {
                                y >= t.rect.top() && y <= d.rect.bottom()
                            }
                            ("Panoramica", ..) => false,
                            _ => true,
                        };
                        assert!(
                            shot.texts
                                .iter()
                                .any(|d| d.text == word && on_row(d.rect.center().y)),
                            "{case}: manca la parola «{word}» sulla riga del pezzo"
                        );
                    }
                }
            }
        }
    }

    /// La pastiglia più larga e il pulsante "Rileggi i parametri" stanno nella colonna
    /// di destra di una riga.
    #[test]
    fn every_status_chip_and_the_reread_button_fit_the_action_column() {
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let t = tokens(ThemeKind::Dark);
        for _ in 0..2 {
            let mut output = ctx.run_ui(Default::default(), |ui| {
                for status in [
                    PieceStatus::Done,
                    PieceStatus::Partial,
                    PieceStatus::Todo,
                    PieceStatus::Blocked,
                    PieceStatus::AfterFlight,
                    PieceStatus::Unknown,
                    PieceStatus::InDoubt,
                ] {
                    let word = widgets::status_look(&t, status).word;
                    assert!(widgets::chip_width(ui, word) <= ACTION_WIDTH, "{word}");
                }
                let label = RichText::new(REREAD).font(Face::Semibold.font(13.0));
                let w = ui.add(Button::new(label)).rect.width();
                assert!(w <= ACTION_WIDTH, "{w}");
            });
            output.textures_delta.clear();
        }
    }
}
