//! Messaggi: la storia dei STATUSTEXT della scheda seguita, il più recente in alto.
//! Una riga per testo e gravità (gc-core conta le ripetizioni sulla stessa riga):
//! l'ora dell'ultimo arrivo, la gravità con icona e parola, il testo intero, che va
//! a capo e fa crescere la riga, e sotto "×N" e l'ora del primo arrivo quando
//! servono. Un'interruzione degli heartbeat dopo la quale è tornata (o sembra
//! tornata) la stessa scheda è una riga sua, fra i testi di prima e quelli di dopo,
//! che dice solo quello che si è visto: "Nessun heartbeat dalle … alle …". Dopo un
//! silenzio vero (non solo heartbeat mancanti), finché l'identità della scheda non
//! è riconfermata (`LinkStats::identity_confirmed` e l'interruzione non ancora
//! confermata), sotto quella riga una fascia dice che i messaggi di prima possono
//! essere di un'altra scheda. Due schede senza UID e con lo stesso SYSID non si
//! distinguono: per il core sono la stessa, e la fascia non compare.
//!
//! La storia si mostra collegati, con il collegamento perso e, dopo una riapertura
//! del TCP, in attesa della scheda finché gc-core tiene i testi: con una fascia
//! ambra fuori dall'area che scorre, sempre in vista. Negli altri stati
//! (scollegato, in apertura, errore) la pagina dice che non c'è niente da
//! mostrare.

use std::sync::Arc;
use std::time::SystemTime;

use eframe::egui::{
    vec2, Button, Color32, Galley, Pos2, Rect, RichText, ScrollArea, Sense, Stroke, Ui, Vec2,
};
use gc_core::link::{Command, LinkState, Shared};
use gc_core::vehicle::{GapKind, LinkGap, StatusText, MAX_TEXTS};

use super::{Page, PageCx};
use crate::fmt::{clock, stamp, STAMP_WIDEST};
use crate::theme::{Face, Tokens};
use crate::widgets::ShowSettled;
use crate::widgets::{self, Icon, CHIP_HEIGHT, PANEL_GAP, PANEL_PAD};

/// Spazio sopra e sotto il contenuto di una riga, e tra le colonne.
const ROW_PAD: f32 = 6.0;
const COL_GAP: f32 = 12.0;
/// Spazio tra il testo e la riga di "×N" sotto.
const META_GAP: f32 = 2.0;
/// L'ora più larga di oggi, per la colonna dell'ora quando nessuna riga ha la data.
const CLOCK_WIDEST: &str = "88:88:88";
/// La frase senza testi e senza una scheda.
const OFFLINE: &str = "Nessuna scheda collegata: nessun messaggio da mostrare";
/// L'inizio della nota del pannello con il collegamento perso o in attesa.
const SO_FAR: &str = "Messaggi ricevuti finora";
/// La fascia sotto l'ultimo silenzio vero finché l'identità non è riconfermata.
const UNCONFIRMED: &str = "Scheda non ancora riconfermata: i messaggi qui sotto sono di \
                           prima dell'interruzione e possono essere di un'altra scheda";

/// Il pulsante che toglie la storia, e il suo motivo quando è spento.
pub(crate) const CLEAR: &str = "Cancella";
const NOTHING_TO_CLEAR: &str = "Niente da cancellare";

/// Il titolo del pannello della storia: una scritta fissa della pagina.
pub(crate) const HISTORY_TITLE: &str = "Cosa ha detto la scheda";

pub struct Messaggi;

/// Una riga della storia, dal più recente.
#[derive(Debug, Clone, PartialEq)]
enum Item {
    Text(StatusText),
    Gap(LinkGap),
    /// Sotto l'ultimo silenzio vero: l'identità della scheda non è ancora
    /// riconfermata.
    Unconfirmed,
}

/// La fascia sopra la storia quando la scheda non è collegata, con l'ora di sistema
/// presa all'ultimo heartbeat, se c'è stato.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Band {
    /// Collegamento perso.
    Lost(Option<SystemTime>),
    /// Collegamento riaperto (TCP), in attesa della scheda (`WaitingForVehicle`),
    /// con i testi di prima ancora tenuti.
    Waiting(Option<SystemTime>),
}

/// Quello che la pagina mostra.
#[derive(Debug, Clone, PartialEq)]
enum History {
    /// Niente da mostrare: scollegato, in apertura, errore, in attesa senza testi.
    Offline,
    /// La storia: le righe dal più recente, la fascia se la scheda non è collegata,
    /// e `now`, l'ora di sistema con cui si decide se un'ora porta la data.
    Board {
        items: Vec<Item>,
        band: Option<Band>,
        now: SystemTime,
    },
}

impl History {
    fn texts(&self) -> usize {
        match self {
            History::Offline => 0,
            History::Board { items, .. } => {
                items.iter().filter(|i| matches!(i, Item::Text(_))).count()
            }
        }
    }
}

/// Quello che la pagina mostra, dallo stato condiviso, a `now`. La storia si mostra
/// collegati, persi e in attesa della scheda dopo una riapertura del TCP con i testi
/// tenuti (gc-core li toglie quando la scheda si rivela un'altra o ripartita); negli
/// altri stati (scollegato, in apertura, errore) mai, anche se per un attimo la
/// copia dei testi è ancora quella di prima. gc-core tiene testi e interruzioni in
/// ordine d'arrivo (un testo ripetuto passa in fondo): rovesciati, il più recente è
/// il primo, e ogni interruzione va sopra i testi arrivati prima del ritorno. La
/// fascia `Unconfirmed` va subito sotto l'interruzione più recente con un silenzio
/// vero (non `HeartbeatsOnly`) non ancora confermata, quando l'identità non è
/// riconfermata; mai in attesa dopo la riapertura, dove la fascia sopra dice già
/// che tutti i messaggi sono di prima.
fn history(s: &Shared, now: SystemTime) -> History {
    let last = s.link.last_heartbeat_at;
    let band = match s.link.state {
        LinkState::Connected => None,
        LinkState::Lost => Some(Band::Lost(last)),
        LinkState::WaitingForVehicle if !s.vehicle.texts.is_empty() => Some(Band::Waiting(last)),
        _ => return History::Offline,
    };
    let waiting = matches!(band, Some(Band::Waiting(_)));
    let marked_at = s
        .vehicle
        .gaps
        .iter()
        .rev()
        .find(|g| g.kind != GapKind::HeartbeatsOnly)
        .filter(|g| !g.confirmed && !s.link.identity_confirmed && !waiting)
        .copied();
    let mut gaps = s.vehicle.gaps.iter().rev().peekable();
    let mut items = Vec::with_capacity(s.vehicle.texts.len() + s.vehicle.gaps.len() + 1);
    for text in s.vehicle.texts.iter().rev() {
        while let Some(gap) = gaps.next_if(|g| g.back_seen > text.arrived) {
            items.push(Item::Gap(*gap));
            if marked_at == Some(*gap) {
                items.push(Item::Unconfirmed);
            }
        }
        items.push(Item::Text(text.clone()));
    }
    History::Board { items, band, now }
}

/// I testi delle righe dei messaggi di scheda che la pagina mostra adesso, gli stessi
/// di `history`: sono valori (si spostano quando la lista cresce), non etichette.
#[cfg(test)]
pub(crate) fn board_texts(s: &Shared, now: SystemTime) -> Vec<String> {
    match history(s, now) {
        History::Offline => Vec::new(),
        History::Board { items, .. } => items
            .into_iter()
            .filter_map(|item| match item {
                Item::Text(text) => Some(text.text),
                Item::Gap(_) | Item::Unconfirmed => None,
            })
            .collect(),
    }
}

/// La riga sotto il testo: "×N" quando è arrivato più volte e l'ora del primo
/// arrivo quando non è l'istante dell'ultimo.
fn repeat_note(text: &StatusText, now: SystemTime) -> Option<String> {
    let mut parts = Vec::new();
    if text.count > 1 {
        parts.push(format!("×{}", text.count));
    }
    if text.first_at != text.at {
        parts.push(format!("la prima volta alle {}", stamp(text.first_at, now)));
    }
    (!parts.is_empty()).then(|| parts.join(" · "))
}

/// La frase di un'interruzione: fra le due ore non è arrivato nessun heartbeat (per
/// costruzione, in ogni cammino: silenzio di tutti i messaggi o solo heartbeat
/// mancanti). Non dice chi è tornato: lo dice la fascia `UNCONFIRMED` finché non si
/// sa.
fn gap_text(gap: &LinkGap, now: SystemTime) -> String {
    format!(
        "Nessun heartbeat dalle {} alle {}",
        stamp(gap.lost_at, now),
        stamp(gap.back_at, now)
    )
}

/// La fascia sopra la storia, con l'ora dell'ultimo heartbeat se si sa.
fn band_text(band: Band, now: SystemTime) -> String {
    let last = |at: Option<SystemTime>| {
        at.map(|at| format!(" · ultimo heartbeat alle {}", stamp(at, now)))
            .unwrap_or_default()
    };
    match band {
        Band::Lost(at) => format!("Collegamento perso{}", last(at)),
        Band::Waiting(at) => format!(
            "In attesa della scheda dopo la riapertura del collegamento{} · i messaggi \
             qui sotto sono di prima della riapertura",
            last(at)
        ),
    }
}

/// La nota del pannello: che cosa sono i messaggi e quanti ce ne sono.
fn panel_note(history: &History) -> String {
    let History::Board { band, .. } = history else {
        return "i messaggi STATUSTEXT di una scheda, quando è collegata".to_string();
    };
    let n = history.texts();
    let count = if n == 1 {
        "1 testo".to_string()
    } else {
        format!("{n} testi")
    };
    let what = format!(
        "{count} · STATUSTEXT, il più recente in alto · un testo ripetuto resta una riga \
         sola · al massimo {MAX_TEXTS}, poi esce il più vecchio"
    );
    if band.is_some() {
        format!("{SO_FAR} · {what}")
    } else {
        what
    }
}

impl Page for Messaggi {
    fn id(&self) -> &'static str {
        "messaggi"
    }

    fn title(&self) -> &'static str {
        "Messaggi"
    }

    fn ui(&mut self, ui: &mut Ui, cx: &mut PageCx) {
        let now = cx.wall;
        let history = cx.gcs.read(|s| history(s, now));
        if scrolled(ui, cx.tokens, &history) {
            cx.gcs.send(Command::ClearTexts);
        }
    }
}

/// La pagina: la fascia, fuori dall'area che scorre e sempre in vista, poi la
/// storia nell'area che scorre, con la barra di scorrimento visibile al suo posto.
/// Vero quando si è premuto «Cancella».
fn scrolled(ui: &mut Ui, t: &Tokens, history: &History) -> bool {
    band(ui, t, history);
    ScrollArea::vertical()
        .auto_shrink([false, false])
        .show_settled(ui, |ui| list(ui, t, history))
        .inner
}

/// La fascia sopra la storia, quando la scheda non è collegata, con lo spazio sotto.
fn band(ui: &mut Ui, t: &Tokens, history: &History) {
    if let History::Board {
        band: Some(band),
        now,
        ..
    } = history
    {
        widgets::notice(ui, t, t.warn, Icon::Alert, &band_text(*band, *now), false);
        ui.add_space(PANEL_GAP);
    }
}

/// Il pannello della storia, senza la parte che scorre, con «Cancella» nell'intestazione:
/// spento, con il motivo nel tooltip, quando non c'è niente da cancellare. Vero quando è
/// premuto.
fn list(ui: &mut Ui, t: &Tokens, history: &History) -> bool {
    let mut clear = false;
    let filled = matches!(history, History::Board { items, .. } if !items.is_empty());
    widgets::titled_panel(
        ui,
        t,
        HISTORY_TITLE,
        &panel_note(history),
        |ui| {
            let label = RichText::new(CLEAR).font(Face::Semibold.font(12.5));
            let button = Button::new(label).min_size(vec2(0.0, 28.0));
            let response = ui.add_enabled(filled, button);
            clear = response.clicked();
            if !filled {
                widgets::tip(response, NOTHING_TO_CLEAR);
            }
        },
        |ui| match history {
            History::Offline => quiet_row(ui, t, OFFLINE),
            History::Board { items, .. } if items.is_empty() => {
                quiet_row(ui, t, widgets::NO_MESSAGES)
            }
            History::Board { items, now, .. } => {
                let columns = Columns::measure(ui, items, *now);
                for item in items {
                    match item {
                        Item::Text(text) => message_row(ui, t, &columns, text, *now),
                        Item::Gap(gap) => {
                            let text = gap_text(gap, *now);
                            note_row(ui, t, &columns, &text, t.tx2, false);
                        }
                        Item::Unconfirmed => note_row(ui, t, &columns, UNCONFIRMED, t.tx, true),
                    }
                }
            }
        },
    );
    clear
}

/// Le colonne di una riga, dal bordo sinistro del pannello.
struct Columns {
    /// Dove comincia la pastiglia della gravità e dove il testo.
    chip_x: f32,
    text_x: f32,
}

impl Columns {
    /// La colonna dell'ora è larga quanto l'ora con la data se almeno una riga la
    /// porta, altrimenti quanto l'ora sola; quella della pastiglia quanto la parola
    /// più larga.
    fn measure(ui: &Ui, items: &[Item], now: SystemTime) -> Columns {
        let dated = items.iter().any(|i| match i {
            Item::Text(t) => stamp(t.at, now) != clock(t.at),
            Item::Gap(_) | Item::Unconfirmed => false,
        });
        let widest = if dated { STAMP_WIDEST } else { CLOCK_WIDEST };
        let clock_w = ui
            .painter()
            .layout_no_wrap(widest.to_string(), Face::Num.font(12.0), Color32::WHITE)
            .size()
            .x;
        let chip_w = widgets::SEVERITIES
            .iter()
            .map(|s| widgets::chip_width(ui, widgets::severity_word(*s)))
            .fold(0.0, f32::max);
        let chip_x = PANEL_PAD + clock_w + COL_GAP;
        Columns {
            chip_x,
            text_x: chip_x + chip_w + COL_GAP,
        }
    }
}

/// Un testo a capo nella larghezza `width`, mai accorciato.
fn wrapped(ui: &Ui, text: &str, face: Face, size: f32, color: Color32, width: f32) -> Arc<Galley> {
    ui.painter()
        .layout(text.to_string(), face.font(size), color, width.max(1.0))
}

/// Lo spazio di una riga a tutta larghezza, alta `height`, con il filetto sopra.
fn row(ui: &mut Ui, t: &Tokens, height: f32) -> Rect {
    let (rect, _) = ui.allocate_exact_size(Vec2::new(ui.available_width(), height), Sense::hover());
    ui.painter()
        .hline(rect.x_range(), rect.top(), Stroke::new(1.0, t.line));
    rect
}

/// L'altezza di una riga di testo in body 13 px.
fn line_height(ui: &Ui) -> f32 {
    ui.painter()
        .layout_no_wrap("Ag".to_string(), Face::Body.font(13.0), Color32::WHITE)
        .size()
        .y
}

/// Un messaggio: ora, gravità e testo nella banda alta quanto la pastiglia; il
/// testo va a capo sotto, e sotto ancora "×N" e la prima volta.
fn message_row(ui: &mut Ui, t: &Tokens, columns: &Columns, text: &StatusText, now: SystemTime) {
    let width = ui.available_width() - columns.text_x - PANEL_PAD;
    let body = wrapped(ui, &text.text, Face::Body, 13.0, t.tx, width);
    let note = repeat_note(text, now).map(|n| wrapped(ui, &n, Face::Num, 12.0, t.tx3, width));
    // La prima riga del testo sta al centro della banda della pastiglia.
    let text_top = ROW_PAD + (CHIP_HEIGHT - line_height(ui)) / 2.0;
    let mut bottom = text_top + body.size().y;
    if let Some(note) = &note {
        bottom += META_GAP + note.size().y;
    }
    let height = (bottom + ROW_PAD).max(2.0 * ROW_PAD + CHIP_HEIGHT);
    let rect = row(ui, t, height);
    let band = rect.top() + ROW_PAD + CHIP_HEIGHT / 2.0;
    let time = ui
        .painter()
        .layout_no_wrap(stamp(text.at, now), Face::Num.font(12.0), t.tx2);
    let time_at = Pos2::new(rect.left() + PANEL_PAD, band - time.size().y / 2.0);
    ui.painter().galley(time_at, time, t.tx2);
    let look = widgets::severity_look(t, text.severity);
    widgets::paint_chip(
        ui,
        ui.painter(),
        Pos2::new(rect.left() + columns.chip_x, band),
        look.color,
        look.icon,
        look.word,
    );
    let x = rect.left() + columns.text_x;
    let body_h = body.size().y;
    ui.painter()
        .galley(Pos2::new(x, rect.top() + text_top), body, t.tx);
    if let Some(note) = note {
        let at = Pos2::new(x, rect.top() + text_top + body_h + META_GAP);
        ui.painter().galley(at, note, t.tx3);
    }
}

/// Una riga di avviso nella storia: il triangolo ambra nella colonna della
/// pastiglia e la frase, che va a capo, nella colonna del testo. Un silenzio in
/// testo 2; con `marked` (l'identità non riconfermata) il testo pieno su un fondo
/// ambra al 10 %.
fn note_row(ui: &mut Ui, t: &Tokens, columns: &Columns, text: &str, color: Color32, marked: bool) {
    let width = ui.available_width() - columns.text_x - PANEL_PAD;
    let body = wrapped(ui, text, Face::Body, 13.0, color, width);
    let text_top = ROW_PAD + (CHIP_HEIGHT - line_height(ui)) / 2.0;
    let height = (text_top + body.size().y + ROW_PAD).max(2.0 * ROW_PAD + CHIP_HEIGHT);
    let rect = row(ui, t, height);
    if marked {
        ui.painter()
            .rect_filled(rect, 0.0, t.warn.gamma_multiply(0.10));
    }
    let band = rect.top() + ROW_PAD + CHIP_HEIGHT / 2.0;
    let icon = Rect::from_center_size(
        Pos2::new(rect.left() + columns.chip_x + 7.0, band),
        vec2(14.0, 14.0),
    );
    widgets::paint_icon(ui.painter(), icon, Icon::Alert, t.warn);
    let at = Pos2::new(rect.left() + columns.text_x, rect.top() + text_top);
    ui.painter().galley(at, body, color);
}

/// La riga di uno stato vuoto: il trattino e la frase che dice perché.
fn quiet_row(ui: &mut Ui, t: &Tokens, text: &str) {
    let width = ui.available_width() - 2.0 * PANEL_PAD - 14.0 - COL_GAP;
    let galley = wrapped(ui, text, Face::Body, 13.0, t.tx2, width);
    let height = (galley.size().y + 2.0 * ROW_PAD).max(2.0 * ROW_PAD + CHIP_HEIGHT);
    let rect = row(ui, t, height);
    let icon = Rect::from_center_size(
        Pos2::new(rect.left() + PANEL_PAD + 7.0, rect.center().y),
        vec2(14.0, 14.0),
    );
    widgets::paint_icon(ui.painter(), icon, Icon::Dash, t.off);
    let at = Pos2::new(
        icon.right() + COL_GAP,
        rect.center().y - galley.size().y / 2.0,
    );
    ui.painter().galley(at, galley, t.tx2);
}

#[cfg(test)]
mod tests {
    use std::sync::OnceLock;
    use std::time::{Duration, Instant};

    use chrono::{Local, TimeZone};
    use eframe::egui::style::ScrollStyle;
    use eframe::egui::{self, pos2, CentralPanel, Frame, Margin, Panel};
    use gc_core::link::LinkStats;
    use gc_core::transport::LinkError;

    use super::*;
    use crate::app::RAIL_WIDTH;
    use crate::shell::{BAR_HEIGHT, FOOTER_HEIGHT};
    use crate::testkit::{self, SCALES, SIZES};
    use crate::theme::{tokens, ThemeKind};

    /// Le 10:00 del 30/11 in ora locale: le ore dei testi sono secondi da qui.
    fn base() -> SystemTime {
        Local
            .with_ymd_and_hms(2026, 11, 30, 10, 0, 0)
            .earliest()
            .map(SystemTime::from)
            .unwrap_or(SystemTime::UNIX_EPOCH)
    }

    /// L'ora di sistema `s` secondi dopo `base` (prima, se negativo).
    fn wall(s: i64) -> SystemTime {
        let d = Duration::from_secs(s.unsigned_abs());
        if s >= 0 {
            base() + d
        } else {
            base() - d
        }
    }

    /// L'istante monotono `s` secondi dopo `base`, con l'origine abbastanza indietro
    /// per i secondi negativi.
    fn seen(s: i64) -> Instant {
        static ORIGIN: OnceLock<Instant> = OnceLock::new();
        let origin = *ORIGIN.get_or_init(Instant::now);
        origin + Duration::from_secs((s + 200_000).unsigned_abs())
    }

    /// "Adesso" per le prove: lo stesso giorno di `base`.
    fn now() -> SystemTime {
        wall(4_100)
    }

    fn message(severity: u8, text: &str, first: i64, last: i64, count: u32) -> StatusText {
        StatusText {
            at: wall(last),
            first_at: wall(first),
            count,
            severity,
            text: text.to_string(),
            arrived: seen(last),
            board_ms: None,
        }
    }

    /// Un silenzio vero dopo `Lost`, non ancora confermato.
    fn gap(lost: i64, back: i64) -> LinkGap {
        gap_of(GapKind::Long, lost, back)
    }

    fn gap_of(kind: GapKind, lost: i64, back: i64) -> LinkGap {
        LinkGap {
            lost_at: wall(lost),
            lost_seen: seen(lost),
            back_at: wall(back),
            back_seen: seen(back),
            kind,
            confirmed: false,
        }
    }

    /// L'ora di sistema dell'ultimo heartbeat nelle prove.
    fn last_beat() -> SystemTime {
        wall(4_093)
    }

    /// Lo stato condiviso come lo tiene gc-core: i testi in ordine d'arrivo,
    /// l'identità confermata, l'ultimo heartbeat a `last_beat`.
    fn shared(state: LinkState, mut texts: Vec<StatusText>, gaps: Vec<LinkGap>) -> Shared {
        texts.sort_by_key(|t| t.arrived);
        let mut s = Shared::default();
        s.link = LinkStats {
            state,
            heartbeat_age: Some(Duration::from_secs(7)),
            identity_confirmed: true,
            last_heartbeat_at: Some(last_beat()),
            ..LinkStats::default()
        };
        s.vehicle.texts = texts.into();
        s.vehicle.gaps = gaps.into();
        s
    }

    /// Come `shared`, con l'identità non ancora riconfermata.
    fn unconfirmed(state: LinkState, texts: Vec<StatusText>, gaps: Vec<LinkGap>) -> Shared {
        let mut s = shared(state, texts, gaps);
        s.link.identity_confirmed = false;
        s
    }
    /// I testi più lunghi che la scheda manda davvero, uno per gravità, uno con una
    /// gravità oltre MAVLink, un testo di 50 caratteri senza spazi (un pezzo intero
    /// di STATUSTEXT), uno di quattro pezzi, uno di tre pezzi senza spazi, uno di
    /// ieri sera e uno arrivato la prima volta ieri.
    fn realistic() -> Vec<StatusText> {
        let no_spaces = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwx";
        assert_eq!(no_spaces.len(), 50);
        let long = "PreArm: Compass calibrated requires reboot; PreArm: Accels inconsistent \
                    by 0,92 m/s/s; PreArm: Gyros inconsistent by 6 deg/s; PreArm: GPS and \
                    AHRS differ by 12,4 m; PreArm: Check mag field (xy diff:612>500)";
        vec![
            message(6, "Barometer 1 calibration complete", -50_000, -50_000, 1),
            message(4, "GPS 1: detected u-blox", -40_000, 30, 4),
            message(
                0,
                "PreArm: Compass calibrated requires reboot",
                0,
                3_600,
                120,
            ),
            message(1, "EKF3 IMU0 forced reset, mag anomaly detected", 10, 10, 1),
            message(
                2,
                "Crash: Disarming: AngErr=31>30, Accel=0.4<3.0",
                20,
                20,
                3,
            ),
            message(3, no_spaces, 35, 36, 2),
            message(4, long, 40, 4_000, u32::MAX),
            message(5, "Frame: QUAD/X", 50, 50, 1),
            message(6, "ArduCopter V4.6.2 (6b7d2ecc) SeaController", 60, 60, 1),
            message(7, "Debug: scheduler slip 1234 us on task 17", 70, 75, 9),
            message(8, "Un testo con una gravità che MAVLink non ha", 80, 80, 1),
            message(6, &no_spaces.repeat(3), 90, 90, 1),
        ]
    }

    /// Il silenzio fra i testi di `realistic`.
    fn realistic_gap() -> Vec<LinkGap> {
        vec![gap(3_500, 3_550)]
    }

    /// Due silenzi fra i testi di `realistic`: il primo ieri, con le ore datate.
    fn two_gaps() -> Vec<LinkGap> {
        vec![gap(-49_000, -45_000), gap(3_500, 3_550)]
    }
    /// Duecento righe, quante gc-core ne tiene, con i testi lunghi, tutte di oggi.
    fn two_hundred() -> Vec<StatusText> {
        let base = realistic();
        (0..MAX_TEXTS)
            .map(|i| {
                let mut m = base[i % base.len()].clone();
                m.text = format!("{} #{i}", m.text);
                let s = 100 + 10 * i as i64;
                (m.first_at, m.at, m.arrived) = (wall(s), wall(s), seen(s));
                m
            })
            .collect()
    }

    fn texts_of(h: &History) -> Vec<&StatusText> {
        match h {
            History::Offline => Vec::new(),
            History::Board { items, .. } => items
                .iter()
                .filter_map(|i| match i {
                    Item::Text(t) => Some(t),
                    Item::Gap(_) | Item::Unconfirmed => None,
                })
                .collect(),
        }
    }

    #[test]
    fn the_history_shows_whenever_the_core_holds_texts_and_the_newest_first() {
        let failed = LinkState::Failed(LinkError::Other("porta occupata".into()));
        let unlinked = [
            LinkState::Disconnected,
            LinkState::Connecting,
            LinkState::WaitingForVehicle,
            failed,
        ];
        // Senza testi e senza una scheda: niente da mostrare.
        for state in &unlinked {
            let s = shared(state.clone(), Vec::new(), Vec::new());
            assert_eq!(history(&s, now()), History::Offline, "{state:?}");
        }
        // Scollegato, in apertura, errore: niente, anche se la copia dei testi è
        // ancora quella di prima (il worker non ha ancora pubblicato il reset).
        for state in unlinked
            .iter()
            .filter(|s| **s != LinkState::WaitingForVehicle)
        {
            let s = shared(state.clone(), realistic(), realistic_gap());
            assert_eq!(history(&s, now()), History::Offline, "{state:?}");
        }
        for (state, band) in [
            (LinkState::Connected, None),
            (LinkState::Lost, Some(Band::Lost(Some(last_beat())))),
            // Riaperto il TCP, in attesa: i testi tenuti si mostrano con la fascia.
            (
                LinkState::WaitingForVehicle,
                Some(Band::Waiting(Some(last_beat()))),
            ),
        ] {
            let s = shared(state.clone(), realistic(), realistic_gap());
            let h = history(&s, now());
            let History::Board { items, band: b, .. } = &h else {
                panic!("{state:?}: nessuna storia");
            };
            assert_eq!(*b, band, "{state:?}");
            // Dal più recente all'arrivo: gli istanti d'arrivo scendono.
            let texts = texts_of(&h);
            assert_eq!(texts.len(), realistic().len());
            assert!(texts.windows(2).all(|w| w[0].arrived > w[1].arrived));
            assert_eq!(texts[0].text, realistic()[6].text, "{state:?}");
            // Il silenzio sta fra i testi arrivati dopo il ritorno e quelli di prima;
            // con l'identità confermata, nessuna fascia.
            let at = items.iter().position(|i| matches!(i, Item::Gap(_)));
            assert_eq!(at, Some(2), "{state:?}");
            let Item::Text(before) = &items[3] else {
                panic!("dopo il silenzio un testo");
            };
            assert!(before.arrived < seen(3_550));
            assert!(!items.contains(&Item::Unconfirmed), "{state:?}");
        }
        // Senza un heartbeat mai arrivato: l'ora non si sa.
        let mut s = shared(LinkState::Lost, Vec::new(), Vec::new());
        s.link.last_heartbeat_at = None;
        let History::Board { band, .. } = history(&s, now()) else {
            panic!("perso: la storia (vuota) resta");
        };
        assert_eq!(band, Some(Band::Lost(None)));
        // Un silenzio dopo l'ultimo testo (nessun testo dopo il ritorno): in cima.
        let s = shared(
            LinkState::Connected,
            vec![message(6, "a", 0, 0, 1)],
            vec![gap(10, 20)],
        );
        let History::Board { items, .. } = history(&s, now()) else {
            panic!("collegato");
        };
        assert!(matches!(items[..], [Item::Gap(_), Item::Text(_)]));
    }

    #[test]
    fn before_the_identity_is_reconfirmed_the_old_texts_are_marked() {
        // Due silenzi, identità non riconfermata: la fascia una volta sola, subito
        // sotto il silenzio più recente, sopra tutti i testi di prima.
        let s = unconfirmed(LinkState::Connected, realistic(), two_gaps());
        let History::Board { items, .. } = history(&s, now()) else {
            panic!("collegato");
        };
        let marks: Vec<usize> = items
            .iter()
            .enumerate()
            .filter(|(_, i)| **i == Item::Unconfirmed)
            .map(|(n, _)| n)
            .collect();
        assert_eq!(marks, [3]);
        assert_eq!(items[2], Item::Gap(two_gaps()[1]));
        for item in &items[4..] {
            if let Item::Text(t) = item {
                assert!(t.arrived < seen(3_550));
            }
        }
        // Riconfermata: niente fascia.
        let s = shared(LinkState::Connected, realistic(), two_gaps());
        let History::Board { items, .. } = history(&s, now()) else {
            panic!("collegato");
        };
        assert!(!items.contains(&Item::Unconfirmed));
        // Nessun silenzio (il primo collegamento, prima della versione): niente da
        // segnare.
        let s = unconfirmed(LinkState::Connected, realistic(), Vec::new());
        let History::Board { items, .. } = history(&s, now()) else {
            panic!("collegato");
        };
        assert!(!items.contains(&Item::Unconfirmed));
        // In attesa dopo la riapertura: la fascia sopra dice già che sono tutti di
        // prima, niente riga sotto un silenzio vecchio.
        let s = unconfirmed(LinkState::WaitingForVehicle, realistic(), two_gaps());
        let History::Board { items, .. } = history(&s, now()) else {
            panic!("in attesa");
        };
        assert!(!items.contains(&Item::Unconfirmed));
        // Persi: la riga resta, sotto il silenzio non confermato.
        let s = unconfirmed(LinkState::Lost, realistic(), two_gaps());
        let History::Board { items, .. } = history(&s, now()) else {
            panic!("perso");
        };
        assert_eq!(items[3], Item::Unconfirmed);
        // L'ultima interruzione è di soli heartbeat: la riga va sotto il silenzio
        // vero di prima, non sotto quella (senza un silenzio la scheda non cambia).
        let gaps = vec![
            gap(-49_000, -45_000),
            gap_of(GapKind::HeartbeatsOnly, 3_500, 3_550),
        ];
        let s = unconfirmed(LinkState::Connected, realistic(), gaps.clone());
        let History::Board { items, .. } = history(&s, now()) else {
            panic!("collegato");
        };
        let at = items.iter().position(|i| *i == Item::Unconfirmed);
        let before = at.and_then(|n| n.checked_sub(1)).map(|n| items[n].clone());
        assert_eq!(before, Some(Item::Gap(gaps[0])));
        // Un silenzio già confermato (la versione è tornata uguale, poi un'altra
        // interruzione di soli heartbeat ha tolto la conferma): niente riga.
        let mut confirmed = gaps;
        confirmed[0].confirmed = true;
        let s = unconfirmed(LinkState::Connected, realistic(), confirmed);
        let History::Board { items, .. } = history(&s, now()) else {
            panic!("collegato");
        };
        assert!(!items.contains(&Item::Unconfirmed));
    }
    #[test]
    fn repeats_say_how_many_times_and_since_when() {
        let now = now();
        // Arrivato una volta: niente sotto il testo.
        assert_eq!(repeat_note(&message(6, "a", 5, 5, 1), now), None);
        // Più volte allo stesso istante: solo il conto.
        assert_eq!(
            repeat_note(&message(6, "a", 5, 5, 3), now).as_deref(),
            Some("×3")
        );
        // Più volte nello stesso secondo: anche la prima volta, perché gli istanti
        // sono diversi.
        let mut same_second = message(6, "a", 5, 5, 2);
        same_second.at += Duration::from_millis(300);
        let first = clock(wall(5));
        assert_eq!(
            repeat_note(&same_second, now),
            Some(format!("×2 · la prima volta alle {first}"))
        );
        // A 24 h esatte: stessa ora, ma con la data.
        assert_eq!(
            repeat_note(&message(6, "a", -86_400, 0, 2), now),
            Some(format!("×2 · la prima volta alle 29/11 {}", clock(wall(0))))
        );
    }

    #[test]
    fn times_of_another_day_carry_the_date() {
        let now = now();
        // Attraverso la mezzanotte: ieri alle 23:58:12, oggi alle 00:02:00.
        let yesterday = wall(-(10 * 3600) - 108);
        let today = wall(-(10 * 3600) + 120);
        let g = LinkGap {
            lost_at: yesterday,
            back_at: today,
            ..gap(0, 1)
        };
        assert_eq!(
            gap_text(&g, now),
            "Nessun heartbeat dalle 29/11 23:58:12 alle 00:02:00"
        );
        // La stessa frase per ogni tipo: dice solo quello che si è visto.
        for kind in [GapKind::HeartbeatsOnly, GapKind::Short] {
            let g = LinkGap { kind, ..g };
            assert_eq!(
                gap_text(&g, now),
                "Nessun heartbeat dalle 29/11 23:58:12 alle 00:02:00"
            );
        }
        assert_eq!(
            band_text(Band::Lost(Some(yesterday)), now),
            "Collegamento perso · ultimo heartbeat alle 29/11 23:58:12"
        );
        assert_eq!(band_text(Band::Lost(None), now), "Collegamento perso");
        assert_eq!(
            band_text(Band::Waiting(Some(today)), now),
            "In attesa della scheda dopo la riapertura del collegamento · ultimo heartbeat \
             alle 00:02:00 · i messaggi qui sotto sono di prima della riapertura"
        );
    }

    #[test]
    fn the_note_counts_the_texts_and_is_true_without_a_board() {
        let offline = panel_note(&History::Offline);
        assert_eq!(
            offline,
            "i messaggi STATUSTEXT di una scheda, quando è collegata"
        );
        let one = shared(
            LinkState::Connected,
            vec![message(6, "a", 0, 0, 1)],
            Vec::new(),
        );
        let one = panel_note(&history(&one, now()));
        assert!(one.starts_with("1 testo · "), "{one}");
        for state in [LinkState::Lost, LinkState::WaitingForVehicle] {
            let all = shared(state, two_hundred(), Vec::new());
            let all = panel_note(&history(&all, now()));
            assert!(
                all.starts_with(&format!("{SO_FAR} · 200 testi · ")),
                "{all}"
            );
            assert!(all.contains(&format!("al massimo {MAX_TEXTS}")), "{all}");
        }
    }

    /// Il testo senza gli a capo: un messaggio che va a capo è un disegno solo, con le
    /// righe una dopo l'altra.
    fn joined(text: &str) -> String {
        text.split_whitespace().collect()
    }

    /// La pagina come la disegna `scrolled`, senza l'area che scorre: la fascia, poi
    /// il pannello.
    fn page(ui: &mut Ui, t: &Tokens, h: &History) {
        band(ui, t, h);
        list(ui, t, h);
    }

    /// Ogni stato della pagina alle due finestre, con le regole di `testkit::check`;
    /// in più ogni messaggio si vede intero, nell'ordine della storia (il più recente
    /// sopra), con la pastiglia della sua gravità sulla sua riga; i silenzi (anche con
    /// la data), la fascia dell'identità non riconfermata, la fascia del collegamento
    /// perso o in attesa (anche con la data) e gli stati vuoti lo dicono a parole.
    fn sweep(kind: ThemeKind, scales: &[f32]) {
        let t = tokens(kind);
        let mut dated = shared(LinkState::Lost, realistic(), two_gaps());
        dated.link.last_heartbeat_at = Some(wall(-46_000));
        let states = [
            shared(LinkState::Disconnected, Vec::new(), Vec::new()),
            shared(LinkState::Connected, Vec::new(), Vec::new()),
            shared(LinkState::Lost, Vec::new(), Vec::new()),
            shared(LinkState::Connected, realistic(), realistic_gap()),
            unconfirmed(LinkState::Connected, realistic(), two_gaps()),
            dated,
            unconfirmed(LinkState::WaitingForVehicle, realistic(), two_gaps()),
            shared(LinkState::Connected, two_hundred(), vec![gap(1_000, 1_005)]),
            unconfirmed(LinkState::Lost, two_hundred(), vec![gap(1_000, 1_005)]),
        ];
        for &ppp in scales {
            let ctx = testkit::context(kind, ppp);
            for size in SIZES {
                for (n, s) in states.iter().enumerate() {
                    let h = history(s, now());
                    let case = testkit::case(size, kind, ppp, &format!("storia {n}"));
                    let shot =
                        testkit::draw(&ctx, size, ScrollStyle::solid(), |ui| page(ui, &t, &h));
                    testkit::check(&shot, &case);
                    let drawn: Vec<String> = shot.texts.iter().map(|d| joined(&d.text)).collect();
                    let rect = |text: &str| {
                        let wanted = joined(text);
                        let i = drawn.iter().position(|d| *d == wanted);
                        let i = i.unwrap_or_else(|| panic!("{case}: manca \"{text}\" intero"));
                        shot.texts[i].rect
                    };
                    let History::Board { items, band, now } = &h else {
                        rect(OFFLINE);
                        assert!(!drawn.contains(&joined(widgets::NO_MESSAGES)), "{case}");
                        continue;
                    };
                    let mut last_top = match band {
                        Some(b) => rect(&band_text(*b, *now)).bottom(),
                        None => {
                            let any = drawn.iter().any(|d| {
                                d.starts_with("Collegamentoperso") || d.starts_with("Inattesa")
                            });
                            assert!(!any, "{case}: una fascia senza motivo");
                            f32::NEG_INFINITY
                        }
                    };
                    if items.is_empty() {
                        rect(widgets::NO_MESSAGES);
                        continue;
                    }
                    for item in items {
                        let r = match item {
                            Item::Gap(g) => rect(&gap_text(g, *now)),
                            Item::Unconfirmed => rect(UNCONFIRMED),
                            Item::Text(m) => {
                                let r = rect(&m.text);
                                // La pastiglia della sua gravità, sulla prima riga del
                                // testo e a sinistra.
                                let word = widgets::severity_word(m.severity).to_uppercase();
                                let chip = shot.texts.iter().any(|d| {
                                    d.text == word
                                        && d.rect.right() < r.left()
                                        && d.rect.center().y > r.top()
                                        && d.rect.center().y < r.top() + 20.0
                                });
                                assert!(chip, "{case}: \"{}\" senza {word}", m.text);
                                // La sua nota, subito sotto il testo (più righe
                                // possono avere la stessa).
                                if let Some(note) = repeat_note(m, *now) {
                                    let wanted = joined(&note);
                                    let below = shot.texts.iter().any(|d| {
                                        joined(&d.text) == wanted
                                            && (d.rect.top() - r.bottom()).abs() <= META_GAP + 0.5
                                            && (d.rect.left() - r.left()).abs() < 0.5
                                    });
                                    assert!(below, "{case}: \"{note}\" non sotto \"{}\"", m.text);
                                }
                                r
                            }
                        };
                        assert!(r.top() > last_top, "{case}: ordine");
                        last_top = r.top();
                    }
                }
            }
        }
    }

    /// Il sottoinsieme che gira sempre: i due temi a scala 1, lo scuro anche a 2.
    #[test]
    fn the_messages_page_never_cuts_or_overlaps_text() {
        sweep(ThemeKind::Dark, &[1.0, 2.0]);
        sweep(ThemeKind::Light, &[1.0]);
    }

    // Le prove intere (due temi, quattro scale) sono lente: le fa girare il
    // coordinatore all'unione dei rami, con `cargo test -- --ignored`.
    #[test]
    #[ignore = "lenta: la fa girare il coordinatore all'unione"]
    fn the_messages_page_never_cuts_or_overlaps_text_dark_every_scale() {
        sweep(ThemeKind::Dark, &SCALES);
    }

    #[test]
    #[ignore = "lenta: la fa girare il coordinatore all'unione"]
    fn the_messages_page_never_cuts_or_overlaps_text_light_every_scale() {
        sweep(ThemeKind::Light, &SCALES);
    }

    /// I rettangoli pieni che si vedono (riempimento non trasparente) di una forma,
    /// con il loro colore.
    fn painted(shape: &egui::Shape, out: &mut Vec<(Rect, Color32)>) {
        match shape {
            egui::Shape::Vec(shapes) => {
                for s in shapes {
                    painted(s, out);
                }
            }
            egui::Shape::Rect(r) if r.fill.a() > 0 => out.push((r.rect, r.fill)),
            _ => {}
        }
    }

    /// Lo schermo vero a `size`, scala 1: binario, barra, piè di pagina e l'area di
    /// lavoro con i suoi margini, dove `page` disegna. Il terzo disegno, fermo, e
    /// l'area di lavoro.
    fn real_screen(
        ctx: &egui::Context,
        size: Vec2,
        mut page: impl FnMut(&mut Ui),
    ) -> (egui::FullOutput, Rect) {
        let mut input = egui::RawInput {
            screen_rect: Some(Rect::from_min_size(pos2(0.0, 0.0), size)),
            ..Default::default()
        };
        input
            .viewports
            .entry(egui::ViewportId::ROOT)
            .or_default()
            .native_pixels_per_point = Some(1.0);
        let mut area = Rect::NOTHING;
        let mut draw = || {
            let mut output = ctx.run_ui(input.clone(), |ui| {
                crate::app::rail_panel(RAIL_WIDTH).show(ui, |_| {});
                Panel::top("bar").exact_size(BAR_HEIGHT).show(ui, |_| {});
                Panel::bottom("footer")
                    .exact_size(FOOTER_HEIGHT)
                    .show(ui, |_| {});
                let frame = Frame::new().inner_margin(Margin {
                    left: 22,
                    right: 22,
                    top: 20,
                    bottom: 20,
                });
                CentralPanel::default().frame(frame).show(ui, |ui| {
                    area = ui.max_rect();
                    page(ui);
                });
            });
            output.textures_delta.clear();
            output
        };
        draw();
        draw();
        let output = draw();
        (output, area)
    }

    /// La riga dell'identità non riconfermata ha davvero il fondo ambra al 10 %, che
    /// contiene la sua frase: alla finestra minima, nel tema chiaro, a scala 1.
    #[test]
    fn the_identity_row_has_its_amber_background() {
        let kind = ThemeKind::Light;
        let t = tokens(kind);
        let ctx = testkit::context(kind, 1.0);
        let h = history(
            &unconfirmed(LinkState::Connected, realistic(), two_gaps()),
            now(),
        );
        let (output, _) = real_screen(&ctx, SIZES[0], |ui| {
            scrolled(ui, &t, &h);
        });
        let found = testkit::shapes(&output.shapes);
        let text = found
            .texts
            .iter()
            .find(|d| d.text.split_whitespace().collect::<String>() == joined(UNCONFIRMED))
            .map(|d| d.rect);
        let Some(text) = text else {
            panic!("manca la frase dell'identità");
        };
        let mut fills = Vec::new();
        for clipped in &output.shapes {
            painted(&clipped.shape, &mut fills);
        }
        let amber = t.warn.gamma_multiply(0.10);
        assert!(
            fills
                .iter()
                .any(|(r, c)| *c == amber && r.expand(0.5).contains_rect(text)),
            "nessun fondo ambra sotto {text:?}"
        );
    }

    /// Nella finestra vera (non nel disegno alto 20 000 punti delle altre prove) la
    /// pagina scorre: con 200 righe la lista è ritagliata all'area di lavoro, la
    /// riga più vecchia è fuori vista e la barra di scorrimento si vede, accanto al
    /// pannello. Collegati nello scuro, persi nello scuro e nel chiaro, in attesa
    /// dopo la riapertura (la fascia più lunga) nello scuro: la fascia sta sopra
    /// l'area che scorre, intera e fuori dal suo ritaglio, quindi sempre in vista.
    #[test]
    fn two_hundred_rows_scroll_inside_the_real_window() {
        let bar = ScrollStyle::solid().allocated_width();
        for (state, kind) in [
            (LinkState::Connected, ThemeKind::Dark),
            (LinkState::Lost, ThemeKind::Dark),
            (LinkState::Lost, ThemeKind::Light),
            (LinkState::WaitingForVehicle, ThemeKind::Dark),
        ] {
            let t = tokens(kind);
            let ctx = testkit::context(kind, 1.0);
            let h = history(&shared(state.clone(), two_hundred(), Vec::new()), now());
            let texts = texts_of(&h);
            let (newest, oldest) = (texts[0].text.clone(), texts[texts.len() - 1].text.clone());
            for size in SIZES {
                let (output, area) = real_screen(&ctx, size, |ui| {
                    scrolled(ui, &t, &h);
                });
                let found = testkit::shapes(&output.shapes);
                let case = format!("{}×{}, {kind:?}, {state:?}", size.x, size.y);
                let find = |text: &str| {
                    found
                        .texts
                        .iter()
                        .find(|d| joined(&d.text) == joined(text))
                        .unwrap_or_else(|| panic!("{case}: manca \"{text}\""))
                };
                // La riga più recente si vede, dentro l'area di lavoro.
                let first = find(&newest);
                assert!(first.clip.expand(0.5).contains_rect(first.rect), "{case}");
                assert!(
                    first.clip.bottom() <= area.bottom() + 0.5,
                    "{case}: {:?}",
                    first.clip
                );
                // La più vecchia è sotto il ritaglio: la lista scorre, non sfora.
                let last = find(&oldest);
                assert!(
                    last.rect.top() > last.clip.bottom(),
                    "{case}: {:?}",
                    last.rect
                );
                // La fascia: intera, nel suo ritaglio, e sopra quello della lista.
                if let History::Board {
                    band: Some(b), now, ..
                } = &h
                {
                    let shown = find(&band_text(*b, *now));
                    assert!(shown.clip.expand(0.5).contains_rect(shown.rect), "{case}");
                    assert!(
                        shown.rect.bottom() <= first.clip.top() + 0.5,
                        "{case}: la fascia è dentro l'area che scorre"
                    );
                }
                // La barra: un rettangolo pieno e non trasparente (una barra che appare
                // solo al passaggio del mouse si disegna trasparente), stretto, a destra
                // dell'area e più corto di lei.
                let mut seen = Vec::new();
                for clipped in &output.shapes {
                    painted(&clipped.shape, &mut seen);
                }
                let handle = seen.iter().any(|(r, _)| {
                    r.left() >= area.right() - bar - 0.5
                        && r.right() <= area.right() + 0.5
                        && r.height() > 4.0
                        && r.height() < area.height() / 2.0
                });
                assert!(handle, "{case}: nessuna barra di scorrimento visibile");
            }
        }
    }
}
