//! Pezzi comuni delle pagine di calibrazione (accelerometri, bussola, ESC e
//! motori): impaginazione, condizioni per partire, pulsanti con il motivo quando
//! sono spenti, casella delle eliche, mappa dei passi, pastiglia "serve davvero?",
//! messaggi di ArduPilot, riquadro del veicolo finto, tasti e STOP.

use std::collections::{HashMap, VecDeque};
use std::time::{Duration, Instant, SystemTime};

use eframe::egui::{
    self, text::LayoutJob, vec2, Button, CornerRadius, Event, FontId, Label, Pos2, Rect, RichText,
    Sense, Stroke, StrokeKind, TextFormat, Ui, Vec2,
};
use gc_core::calib::mag::MagPhase;
use gc_core::calib::{CalError, CalRequest, Flow, Interlock, RebootTrack, CAL_HEARTBEAT_FRESH};
use gc_core::checks::{Doubt, ParamLookup, PieceStatus};
use gc_core::link::{Command, Gcs, LinkState, Shared};
use gc_core::vehicle::StatusText;
use mavlink::dialects::ardupilotmega::MavParamType;

use crate::banner::{self, ClickGuard};
use crate::fmt::{clock, num, MISSING};
use crate::theme::{Face, Tokens};
use crate::widgets::{self, Icon, PANEL_GAP};

/// La colonna di supporto delle calibrazioni (DESIGN.md, Layout).
pub const SIDE_WIDTH: f32 = 430.0;
/// Sotto questa larghezza la colonna principale non affianca quella di supporto.
pub const MAIN_MIN: f32 = 480.0;
/// Altezza dei pulsanti e dello STOP.
pub const BUTTON_HEIGHT: f32 = 32.0;
pub const STOP_HEIGHT: f32 = 48.0;

/// Come si dispone una pagina di calibrazione nell'area di lavoro.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum CalLayout {
    /// Colonna principale larga `main` e, a destra, quella di supporto.
    Side { main: f32 },
    /// Una sola colonna che scorre: prima il principale, poi il supporto.
    Stacked,
}

/// Due colonne (la principale e quella da `SIDE_WIDTH`, a `PANEL_GAP` fra loro)
/// solo se la principale resta almeno `MAIN_MIN`; altrimenti una colonna sola.
pub fn cal_layout(work_width: f32) -> CalLayout {
    let main = work_width - SIDE_WIDTH - PANEL_GAP;
    if main >= MAIN_MIN {
        CalLayout::Side { main }
    } else {
        CalLayout::Stacked
    }
}

/// Una condizione per partire: esito (`None` finché manca il dato), nome, valore
/// letto, da dove arriva e, se la soglia è di G-Controller, la sua etichetta.
pub struct Condition {
    pub ok: Option<bool>,
    pub label: String,
    pub value: String,
    pub source: &'static str,
    pub note: Option<&'static str>,
    /// Un consiglio, non un blocco: falsa, la riga è ambra con «Consiglio» e
    /// l'icona dell'avviso, e il pulsante resta acceso (`first_blocker` non la
    /// guarda). Per le condizioni che rendono il risultato meno buono ma non
    /// sbagliato né pericoloso.
    pub advice: bool,
}

/// La parola della pastiglia di un consiglio non seguito.
pub const ADVICE: &str = "Consiglio";

/// Icona, colore e parola dell'esito di una condizione: mai il solo colore.
fn condition_look(t: &Tokens, row: &Condition) -> (Icon, egui::Color32, &'static str) {
    match row.ok {
        Some(true) => (Icon::Check, t.ok, "Ok"),
        Some(false) if row.advice => (Icon::Alert, t.warn, ADVICE),
        Some(false) => (Icon::Cross, t.bad, "No"),
        None => (Icon::Dash, t.off, "—"),
    }
}

/// Il pannello delle condizioni: per ogni riga la pastiglia dell'esito, il nome e,
/// sotto, il valore con la sua fonte e l'eventuale etichetta della soglia. Le
/// righe vanno a capo invece di tagliare.
pub fn conditions_panel(ui: &mut Ui, t: &Tokens, title: &str, rows: &[Condition]) {
    widgets::titled_panel(ui, t, title, "", |_| {}, |ui| condition_rows(ui, t, rows));
}

/// Le righe delle condizioni, senza il pannello attorno: per chi le mette dentro
/// un pannello suo (con i margini di `widgets::panel_body`).
pub fn condition_rows(ui: &mut Ui, t: &Tokens, rows: &[Condition]) {
    let chip_column = ["Ok", "No", "—", ADVICE]
        .iter()
        .map(|w| widgets::chip_width(ui, w))
        .fold(0.0, f32::max);
    for (i, row) in rows.iter().enumerate() {
        if i > 0 {
            rule(ui, t);
        }
        widgets::panel_body(ui, 0, |ui| {
            ui.add_space(8.0);
            ui.horizontal_top(|ui| {
                ui.spacing_mut().item_spacing.x = 12.0;
                let (icon, color, word) = condition_look(t, row);
                // La colonna ha la stessa larghezza in ogni riga: i nomi partono
                // tutti dalla stessa x, qualunque sia la parola della pastiglia.
                let (cell, _) =
                    ui.allocate_exact_size(vec2(chip_column, widgets::CHIP_HEIGHT), Sense::hover());
                widgets::paint_chip(ui, ui.painter(), cell.left_center(), color, icon, word);
                ui.vertical(|ui| {
                    ui.spacing_mut().item_spacing.y = 2.0;
                    ui.add(
                        Label::new(
                            RichText::new(&row.label)
                                .font(Face::Semibold.font(13.0))
                                .color(t.tx),
                        )
                        .wrap(),
                    );
                    ui.add(Label::new(value_line(t, row, ui.available_width())).wrap());
                });
            });
            ui.add_space(8.0);
        });
    }
}

/// "valore · fonte · etichetta della soglia", con il valore in cifre.
fn value_line(t: &Tokens, row: &Condition, width: f32) -> LayoutJob {
    let mut job = LayoutJob::default();
    job.wrap.max_width = width;
    job.append(
        &row.value,
        0.0,
        TextFormat::simple(Face::Num.font(12.5), t.tx),
    );
    let mut rest = format!(" · {}", row.source);
    if let Some(note) = row.note {
        rest.push_str(&format!(" · {note}"));
    }
    job.append(&rest, 0.0, TextFormat::simple(Face::Body.font(12.0), t.tx2));
    job
}

/// Un filetto a tutta larghezza fra due righe di un pannello.
pub fn rule(ui: &mut Ui, t: &Tokens) {
    let (rect, _) = ui.allocate_exact_size(vec2(ui.available_width(), 1.0), Sense::hover());
    ui.painter().rect_filled(rect, CornerRadius::ZERO, t.line);
}

/// Il nome della condizione che tiene spento il pulsante: la prima falsa e, se
/// nessuna è falsa, la prima ancora senza dato. I consigli non bloccano mai.
pub fn first_blocker(rows: &[Condition]) -> Option<&str> {
    let blocking = || rows.iter().filter(|r| !r.advice);
    blocking()
        .find(|r| r.ok == Some(false))
        .or_else(|| blocking().find(|r| r.ok.is_none()))
        .map(|r| r.label.as_str())
}

/// Vero se un consiglio non è seguito (una riga di consiglio falsa).
pub fn advice_unmet(rows: &[Condition]) -> bool {
    rows.iter().any(|r| r.advice && r.ok == Some(false))
}

/// Un pulsante da 32 px, principale (pieno `*-set`) o secondario. Con `blocked` è
/// spento e il motivo sta accanto, o sotto se accanto non ci sta. `true` se premuto.
pub fn action_button(
    ui: &mut Ui,
    t: &Tokens,
    label: &str,
    icon: Option<Icon>,
    primary: bool,
    blocked: Option<&str>,
) -> bool {
    button_row(
        ui,
        t,
        label,
        icon,
        primary,
        Off::because(blocked),
        |_, _, clicked| (clicked, false),
    )
    .1
}

/// Il pulsante che fa girare i motori (prova motori, ESC): principale come
/// [`action_button`], con il motivo quando è spento, ma risponde solo al clic
/// del puntatore. Invio o la barra spaziatrice non lo premono (nella pagina dei
/// motori un tasto è lo STOP), il fuoco da tastiera non gli resta e il secondo
/// clic di un doppio clic non conta: niente fa partire un motore per sbaglio.
pub fn start_button(
    ui: &mut Ui,
    t: &Tokens,
    label: &str,
    icon: Option<Icon>,
    blocked: Option<&str>,
) -> bool {
    let response = start_response(ui, t, label, icon, blocked);
    response.clicked_by(egui::PointerButton::Primary)
        && !response.double_clicked_by(egui::PointerButton::Primary)
}

/// Il pulsante di [`start_button`], senza fuoco da tastiera, con la sua
/// risposta: per chi aggiunge una guardia al suo posto (la calibrazione degli
/// ESC, `app::button_guard`).
pub fn start_response(
    ui: &mut Ui,
    t: &Tokens,
    label: &str,
    icon: Option<Icon>,
    blocked: Option<&str>,
) -> egui::Response {
    let (response, _) = button_row(
        ui,
        t,
        label,
        icon,
        true,
        Off::because(blocked),
        |_, _, _| (false, false),
    );
    unfocus(&response);
    response
}

/// Toglie il fuoco da tastiera a un controllo che l'ha preso (con Tab): nella
/// pagina dei motori nessun controllo lo tiene, così un tasto è solo lo STOP.
pub fn unfocus(response: &egui::Response) {
    if response.has_focus() {
        response.surrender_focus();
    }
}

/// Come `action_button`, con la guardia `guard` (`banner::ClickGuard`) sulla chiave
/// `key`: il clic vale solo se la guardia lo prende. Le parole di un clic scartato
/// (`banner::REFUSED`) stanno nella riga del pulsante, o sotto, su una riga, se accanto
/// non ci stanno.
pub fn guarded_button(
    ui: &mut Ui,
    t: &Tokens,
    (guard, key): (&mut ClickGuard, &str),
    label: &str,
    icon: Option<Icon>,
    primary: bool,
    blocked: Option<&str>,
) -> bool {
    let enabled = blocked.is_none();
    button_row(
        ui,
        t,
        label,
        icon,
        primary,
        Off::because(blocked),
        |ui, rect, clicked| {
            let taken = guard.take(ui, key, rect, enabled, clicked);
            (taken, guard.says_refused(ui, key))
        },
    )
    .1
}

/// Come `guarded_button`, per più pulsanti che hanno lo stesso motivo per essere
/// spenti: con `off` il pulsante è spento e senza parole accanto, il motivo lo
/// scrive una volta sola chi li disegna. Le parole di un clic scartato restano.
pub fn guarded_button_off(
    ui: &mut Ui,
    t: &Tokens,
    (guard, key): (&mut ClickGuard, &str),
    label: &str,
    off: bool,
) -> bool {
    let off = if off { Off::Silent } else { Off::No };
    button_row(ui, t, label, None, false, off, |ui, rect, clicked| {
        let taken = guard.take(ui, key, rect, matches!(off, Off::No), clicked);
        (taken, guard.says_refused(ui, key))
    })
    .1
}

/// Se il pulsante è spento e come: acceso, spento senza parole accanto (il motivo lo
/// scrive chi li disegna) o spento con il motivo accanto.
#[derive(Clone, Copy)]
enum Off<'a> {
    No,
    Silent,
    Because(&'a str),
}

impl<'a> Off<'a> {
    /// Acceso senza motivo, spento con il motivo.
    fn because(blocked: Option<&'a str>) -> Off<'a> {
        blocked.map_or(Off::No, Off::Because)
    }
}

/// Quello che sta accanto al pulsante: il motivo del pulsante spento, o le parole di un
/// clic scartato.
enum Beside {
    Reason(String),
    Refused,
}

/// Il pulsante e quello che gli sta accanto. `judge` riceve il posto del pulsante e il
/// clic, e dice se il clic vale e se un clic è stato appena scartato.
fn button_row(
    ui: &mut Ui,
    t: &Tokens,
    label: &str,
    icon: Option<Icon>,
    primary: bool,
    off: Off<'_>,
    judge: impl FnOnce(&Ui, egui::Rect, bool) -> (bool, bool),
) -> (egui::Response, bool) {
    let ink = if primary { t.acc_ink } else { t.tx };
    let text = RichText::new(label)
        .font(Face::Semibold.font(13.0))
        .color(ink);
    let button = match icon {
        Some(icon) => Button::new((widgets::icon_atom(icon, ink), text)),
        None => Button::new(text),
    };
    let button = if primary {
        button.fill(t.acc).stroke(Stroke::NONE)
    } else {
        button
    };
    let button = button.min_size(vec2(0.0, BUTTON_HEIGHT));
    let blocked = match off {
        Off::Because(why) => Some(why),
        Off::No | Off::Silent => None,
    };
    let mut below = None;
    let (response, taken) = ui
        .horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = 10.0;
            let response = ui.add_enabled(matches!(off, Off::No), button);
            let (taken, refused) = judge(ui, response.rect, pressed(ui, &response));
            let beside = match blocked {
                Some(why) => Some(Beside::Reason(why.to_string())),
                None => refused.then_some(Beside::Refused),
            };
            if let Some(beside) = beside {
                let width = match &beside {
                    Beside::Reason(why) => {
                        ui.painter()
                            .layout_no_wrap(why.clone(), Face::Body.font(12.5), t.tx2)
                            .size()
                            .x
                    }
                    Beside::Refused => banner::refused_words_width(ui, t, REFUSED_GAP),
                };
                // Lo spazio fra il pulsante e quello che gli sta accanto si aggiunge
                // quando lo si mette: qui non è ancora tolto da quello che resta.
                if width + ui.spacing().item_spacing.x <= ui.available_width() {
                    draw_beside(ui, t, &beside, false);
                } else {
                    below = Some(beside);
                }
            }
            (response, taken)
        })
        .inner;
    if let Some(beside) = below {
        draw_beside(ui, t, &beside, true);
    }
    (response, taken)
}

/// Lo spazio fra l'icona e le parole di un clic scartato.
const REFUSED_GAP: f32 = 4.0;

/// Il motivo (che sotto il pulsante va a capo) o le parole di un clic scartato (su una
/// riga sola, con l'icona).
fn draw_beside(ui: &mut Ui, t: &Tokens, beside: &Beside, below: bool) {
    match beside {
        Beside::Reason(why) => {
            let label = Label::new(reason_text(t, why));
            ui.add(if below { label.wrap() } else { label });
        }
        Beside::Refused => {
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = REFUSED_GAP;
                banner::refused_words(ui, t);
            });
        }
    }
}

/// Premuto in questo giro: con il puntatore, o con Invio o barra spaziatrice a
/// pulsante con il fuoco, ma mai per la ripetizione di un tasto tenuto giù (egui
/// darebbe un clic a ogni ripetizione).
fn pressed(ui: &Ui, response: &egui::Response) -> bool {
    let repeat = ui.input(|i| {
        i.events.iter().any(|e| {
            matches!(
                e,
                Event::Key {
                    key: egui::Key::Enter | egui::Key::Space,
                    pressed: true,
                    repeat: true,
                    ..
                }
            )
        })
    });
    response.clicked_by(egui::PointerButton::Primary) || (response.clicked() && !repeat)
}

/// Una casella che cambia a un clic o alla prima pressione di Invio o della barra
/// spaziatrice, mai alle ripetizioni di un tasto tenuto giù (scatterebbe avanti e
/// indietro). `Some(nuovo valore)` quando cambia.
pub fn checkbox(
    ui: &mut Ui,
    enabled: bool,
    value: bool,
    text: impl Into<egui::WidgetText>,
) -> Option<bool> {
    let mut v = value;
    let response = ui.add_enabled(enabled, egui::Checkbox::new(&mut v, text));
    (v != value && pressed(ui, &response)).then_some(v)
}

fn reason_text(t: &Tokens, why: &str) -> RichText {
    RichText::new(why).font(Face::Body.font(12.5)).color(t.tx2)
}

/// Il motivo scritto accanto alla casella delle eliche spenta.
const PROPS_OFFLINE: &str = "Serve la scheda collegata";

/// La nota sotto la casella delle eliche: la conferma è dell'operatore e il
/// worker la ritira a un riavvio della scheda o a una caduta del collegamento.
const PROPS_NOTE: &str = "Osservazione dell'operatore: vale qui fino a un riavvio della scheda o \
                          a una caduta del collegamento";

/// La casella "Ho tolto le eliche": manda la conferma (o il suo ritiro) al worker,
/// che la tiene solo a collegamento attivo e fino a un riavvio della scheda.
/// `confirmed` è quella pubblicata in
/// `Shared::calib`. Senza collegamento la casella è spenta e accanto lo dice; sotto,
/// la nota che la dichiara un'osservazione dell'operatore. In una finestra di una
/// pagina, `guard` è la sua guardia (`app::window_guard`).
pub fn props_switch(
    ui: &mut Ui,
    t: &Tokens,
    gcs: &Gcs,
    confirmed: bool,
    guard: Option<crate::app::WindowGuard>,
) {
    let connected = gcs.read(|s| s.link.state == LinkState::Connected);
    let text = RichText::new("Ho tolto le eliche")
        .font(Face::Semibold.font(13.0))
        .color(t.tx);
    let changed = ui
        .horizontal_wrapped(|ui| {
            let changed = checkbox(ui, connected, confirmed, text);
            if !connected {
                ui.label(reason_text(t, PROPS_OFFLINE));
            }
            changed
        })
        .inner;
    let changed = changed.filter(|_| guard.is_none_or(|g| g.take(ui.ctx(), true)));
    if let Some(on) = changed {
        gcs.send(Command::Calib(CalRequest::PropsRemoved(on)));
    }
    ui.add(
        Label::new(
            RichText::new(PROPS_NOTE)
                .font(Face::Body.font(12.0))
                .color(t.tx2),
        )
        .wrap(),
    );
}

/// Di chi è una soglia o una risposta mostrata a schermo.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TagKind {
    /// Una soglia scelta da G-Controller per giudicare un valore.
    Tolerance,
    /// Un numero della procedura (tempi, gas, passi) scelto da G-Controller.
    Choice,
    /// Una risposta dell'utente (suoni, verso dei motori, livella).
    Operator,
}

impl TagKind {
    pub fn text(self) -> &'static str {
        match self {
            TagKind::Tolerance => "tolleranza della procedura",
            TagKind::Choice => "scelta della procedura",
            TagKind::Operator => "osservazione dell'operatore",
        }
    }
}

/// L'etichetta di una soglia o di una risposta, in caption testo 2.
pub fn procedure_tag(ui: &mut Ui, t: &Tokens, kind: TagKind) {
    ui.label(
        RichText::new(kind.text())
            .font(Face::Body.font(12.0))
            .color(t.tx2),
    );
}

/// Margine di una tessera della mappa dei passi e distanza fra le tessere.
const STEP_PAD: f32 = 10.0;
const STEP_GAP: f32 = 8.0;
/// Le parole di stato di una tessera: "In corso" è l'unica parola per il passo
/// attuale in tutte le pagine di calibrazione.
const STEP_DONE: &str = "Fatto";
const STEP_CURRENT: &str = "In corso";
const STEP_TODO: &str = "Da fare";
/// L'icona della tessera fatta e la distanza fra l'icona e la parola.
const STEP_ICON: f32 = 14.0;
const STEP_ICON_GAP: f32 = 5.0;

fn step_title_font() -> FontId {
    Face::Semibold.font(12.5)
}

fn step_state_font() -> FontId {
    Face::Body.font(11.5)
}

/// La larghezza interna che una tessera deve avere perché nessun testo si spezzi a
/// metà parola: la parola più lunga dei titoli (con il numero davanti, "1 ·") e le
/// tre parole di stato intere, "Fatto" con la sua icona.
fn step_min_inner(ui: &Ui, steps: &[&str]) -> f32 {
    let width = |text: &str, font: FontId| {
        ui.painter()
            .layout_no_wrap(text.to_string(), font, egui::Color32::WHITE)
            .size()
            .x
    };
    let words = steps
        .iter()
        .enumerate()
        .flat_map(|(i, s)| {
            let mut words: Vec<String> = s.split_whitespace().map(str::to_string).collect();
            words.push(format!("{} ·", i + 1));
            words
        })
        .map(|w| width(&w, step_title_font()))
        .fold(0.0, f32::max);
    let states = [
        width(STEP_DONE, step_state_font()) + STEP_ICON + STEP_ICON_GAP,
        width(STEP_CURRENT, step_state_font()),
        width(STEP_TODO, step_state_font()),
    ]
    .into_iter()
    .fold(0.0, f32::max);
    words.max(states)
}

/// La mappa fissa dei passi: "Passo k di N" e una tessera per passo (fatto con la
/// spunta verde, in corso con bordo `*-set` e fondo `*-set-soft`, da fare con la
/// parola in testo 3). Il totale non cambia mai. Se le tessere non stanno in una
/// riga senza spezzare una parola, resta il testo "Passo k di N · nome del passo".
pub fn step_map(ui: &mut Ui, t: &Tokens, steps: &[&str], current: usize, done: &[bool]) {
    let total = steps.len();
    let header = format!("Passo {} di {total}", (current + 1).min(total));
    let width = ui.available_width();
    let cell = (width - STEP_GAP * total.saturating_sub(1) as f32) / total.max(1) as f32;
    let inner = cell - 2.0 * STEP_PAD;
    if total == 0 || inner < step_min_inner(ui, steps) {
        let name = steps.get(current).copied().unwrap_or("");
        let mut job = LayoutJob::default();
        job.wrap.max_width = width;
        job.append(
            &header,
            0.0,
            TextFormat::simple(Face::Semibold.font(13.0), t.tx),
        );
        job.append(
            &format!(" · {name}"),
            0.0,
            TextFormat::simple(Face::Body.font(13.0), t.acc),
        );
        ui.add(Label::new(job).wrap());
        return;
    }
    ui.label(
        RichText::new(&header)
            .font(Face::Semibold.font(13.0))
            .color(t.tx),
    );
    ui.add_space(6.0);
    let titles: Vec<_> = steps
        .iter()
        .enumerate()
        .map(|(i, s)| {
            let color = if i == current { t.acc } else { t.tx };
            ui.painter()
                .layout(format!("{} · {s}", i + 1), step_title_font(), color, inner)
        })
        .collect();
    let states: Vec<_> = (0..total)
        .map(|i| {
            let (icon, color, word) = if done.get(i).copied().unwrap_or(false) {
                (Some(Icon::Check), t.ok, STEP_DONE)
            } else if i == current {
                (None, t.acc, STEP_CURRENT)
            } else {
                (None, t.tx3, STEP_TODO)
            };
            let galley = ui
                .painter()
                .layout_no_wrap(word.to_string(), step_state_font(), color);
            (icon, color, galley)
        })
        .collect();
    let title_h = titles.iter().map(|g| g.size().y).fold(0.0, f32::max);
    let state_h = states
        .iter()
        .map(|(_, _, g)| g.size().y)
        .fold(STEP_ICON, f32::max);
    let height = STEP_PAD + title_h + 4.0 + state_h + STEP_PAD;
    let (rect, _) = ui.allocate_exact_size(vec2(width, height), Sense::hover());
    let painter = ui.painter();
    for (i, (title, (icon, color, state))) in titles.into_iter().zip(states).enumerate() {
        let left = rect.left() + i as f32 * (cell + STEP_GAP);
        let tile = Rect::from_min_size(Pos2::new(left, rect.top()), vec2(cell, height));
        let (fill, stroke) = if i == current {
            (t.acc_soft, t.acc)
        } else {
            (t.panel, t.line)
        };
        painter.rect(
            tile,
            CornerRadius::same(8),
            fill,
            Stroke::new(1.0, stroke),
            StrokeKind::Inside,
        );
        let text_at = tile.min + vec2(STEP_PAD, STEP_PAD);
        painter.galley(text_at, title, t.tx);
        let row_top = text_at.y + title_h + 4.0;
        let mut x = text_at.x;
        if let Some(icon) = icon {
            widgets::paint_icon(
                painter,
                Rect::from_min_size(
                    Pos2::new(x, row_top + (state_h - STEP_ICON) / 2.0),
                    Vec2::splat(STEP_ICON),
                ),
                icon,
                color,
            );
            x += STEP_ICON + STEP_ICON_GAP;
        }
        let y = row_top + (state_h - state.size().y) / 2.0;
        painter.galley(Pos2::new(x, y), state, color);
    }
}

/// Serve davvero calibrare? Dai PreArm della scheda e dallo stato del pezzo.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Need {
    /// Un PreArm della scheda la chiede.
    Mandatory,
    /// La calibrazione è fatta e la scheda chiede solo il riavvio ("… calibrated
    /// requires reboot").
    Reboot,
    /// Il pezzo è da fare o da completare.
    Recommended,
    Done,
    /// Senza parametri scaricati, o con il pezzo bloccato o rimandato.
    Unknown,
}

/// La frase dei PreArm che chiedono solo il riavvio della scheda e i PreArm
/// che chiedono la calibrazione degli accelerometri: i testi del firmware
/// stanno in un elenco solo, `gc_core::calib::firmware`.
pub use gc_core::calib::firmware::{ACCEL_TRIGGERS, REQUIRES_REBOOT};

/// "Obbligatoria" se un PreArm contiene una delle frasi `triggers` che non è una
/// richiesta di riavvio; "Serve il riavvio" se le sole frasi presenti chiedono il
/// riavvio; poi lo stato del pezzo decide fra consigliata, fatta e non nota.
pub fn need(prearm: &[&str], triggers: &[&str], status: Option<PieceStatus>) -> Need {
    let found = |reboot: bool| {
        prearm.iter().any(|text| {
            triggers
                .iter()
                .any(|t| t.contains(REQUIRES_REBOOT) == reboot && text.contains(t))
        })
    };
    if found(false) {
        return Need::Mandatory;
    }
    if found(true) {
        return Need::Reboot;
    }
    match status {
        Some(PieceStatus::Todo | PieceStatus::Partial) => Need::Recommended,
        Some(PieceStatus::Done) => Need::Done,
        // Un pezzo non letto (`Unknown`: un suo parametro non è arrivato) o in
        // dubbio (`InDoubt`: un suo valore non è noto adesso) non dà un verdetto,
        // come un pezzo senza stato.
        Some(
            PieceStatus::Blocked
            | PieceStatus::AfterFlight
            | PieceStatus::Unknown
            | PieceStatus::InDoubt,
        )
        | None => Need::Unknown,
    }
}

/// La parola dello stato "serve il riavvio".
pub const NEED_REBOOT: &str = "Serve il riavvio";

/// La pastiglia di `need`: rossa con la croce, ambra con la freccia circolare
/// per il riavvio, ambra con il mezzo cerchio, verde con la spunta, grigia con
/// il trattino.
pub fn need_chip(ui: &mut Ui, t: &Tokens, n: Need) {
    let (icon, color, word) = match n {
        Need::Mandatory => (Icon::Cross, t.bad, "Obbligatoria"),
        Need::Reboot => (Icon::Restart, t.warn, NEED_REBOOT),
        Need::Recommended => (Icon::Half, t.warn, "Consigliata"),
        Need::Done => (Icon::Check, t.ok, "Fatta"),
        Need::Unknown => (Icon::Dash, t.off, "—"),
    };
    widgets::chip(ui, color, icon, word);
}

/// I PreArm della scheda che chiedono la calibrazione della bussola.
pub const MAG_TRIGGERS: &[&str] = &[
    "Compass not calibrated",
    "Compass calibrated requires reboot",
    "Compass offsets too high",
    "Check mag field",
];

/// I messaggi arrivati da `since` in poi (l'inizio della procedura), dal più vecchio.
pub fn session_texts(texts: &VecDeque<StatusText>, since: SystemTime) -> Vec<&StatusText> {
    texts.iter().filter(|m| m.at >= since).collect()
}

/// La nota del pannello dei messaggi: breve, perché stia intera anche nella colonna
/// di supporto da 430 px.
const MESSAGES_NOTE: &str = "dall'inizio della procedura";

/// Il pannello "Messaggi di ArduPilot": ora e testo così come arriva.
pub fn messages_panel(ui: &mut Ui, t: &Tokens, texts: &[&StatusText]) {
    widgets::titled_panel(
        ui,
        t,
        "Messaggi di ArduPilot",
        MESSAGES_NOTE,
        |_| {},
        |ui| {
            if texts.is_empty() {
                widgets::panel_body(ui, 14, |ui| {
                    ui.add(
                        Label::new(
                            RichText::new("Nessun messaggio dall'inizio della procedura")
                                .font(Face::Body.font(13.0))
                                .color(t.tx2),
                        )
                        .wrap(),
                    );
                });
                return;
            }
            for message in texts {
                rule(ui, t);
                widgets::panel_body(ui, 0, |ui| {
                    ui.add_space(7.0);
                    ui.horizontal_top(|ui| {
                        ui.spacing_mut().item_spacing.x = 10.0;
                        ui.label(
                            RichText::new(clock(message.at))
                                .font(Face::Num.font(12.0))
                                .color(t.tx3),
                        );
                        ui.add(
                            Label::new(
                                RichText::new(&message.text)
                                    .font(Face::Body.font(13.0))
                                    .color(t.tx),
                            )
                            .wrap(),
                        );
                    });
                    ui.add_space(7.0);
                });
            }
        },
    );
}

/// I due finti che si comandano da un riquadro: il veicolo e il joypad.
pub const SIM_VEHICLE: &str = "Veicolo finto";
pub const SIM_PAD: &str = "Joypad finto";
/// La coda del titolo del riquadro e l'opzione, scritta nel carattere dei numeri: in
/// Barlow i due trattini si fondono e si leggono "—", che qui vuol dire "dato
/// mancante".
const SIM_TAIL: &str = " · solo con ";
const SIM_FLAG: &str = "--sim";

/// Il riquadro dei comandi del finto `what` (`SIM_VEHICLE`, `SIM_PAD`), che c'è
/// solo con `--sim`.
pub fn sim_panel(ui: &mut Ui, t: &Tokens, what: &str, add: impl FnOnce(&mut Ui)) {
    widgets::panel(ui, t, |ui| {
        widgets::panel_body(ui, 10, |ui| {
            ui.add_space(14.0);
            let mut job = LayoutJob::default();
            job.wrap.max_width = ui.available_width();
            job.append(
                &format!("{what}{SIM_TAIL}"),
                0.0,
                TextFormat::simple(Face::Semibold.font(15.5), t.tx),
            );
            job.append(
                SIM_FLAG,
                0.0,
                TextFormat::simple(Face::NumStrong.font(14.0), t.tx),
            );
            ui.add(Label::new(job).wrap());
        });
        widgets::panel_body(ui, 14, add);
    });
}

/// Il primo tasto premuto in questo giro. egui non conta i modificatori (Maiusc,
/// Ctrl, Alt) come tasti: da soli non arrivano qui.
pub fn pressed_key(ctx: &egui::Context) -> Option<egui::Key> {
    ctx.input(|i| {
        i.events.iter().find_map(|e| match e {
            Event::Key {
                key,
                pressed: true,
                repeat: false,
                ..
            } => Some(*key),
            _ => None,
        })
    })
}

/// Lo STOP: alto 48 px, a tutta larghezza, mai spento. Rosso pieno con il testo
/// bianco solo con `live` (un motore comandato, che è uno stato); neutro altrimenti.
/// Il fuoco da tastiera non gli resta (nella pagina dei motori ogni tasto è già lo
/// STOP). `true` nel giro della pressione, non del clic: il bottone del puntatore
/// che scende sopra lo STOP basta, così una pressione lunga, una mano che trema o
/// un rilascio fuori l'hanno già fermato (il clic di egui vuole il rilascio entro
/// 0,8 s e 6 punti). Una pressione e un rilascio nello stesso giro contano anche
/// loro, una volta. Una pressione cominciata altrove e trascinata sopra lo STOP
/// lo fa partire quando il puntatore entra, una volta per pressione: lo STOP
/// non aspetta un bottone che scende sopra di lui.
pub fn stop_button(ui: &mut Ui, t: &Tokens, live: bool) -> bool {
    let ink = if live { t.bad_ink } else { t.tx };
    let text = RichText::new("STOP").font(Face::Bold.font(16.0)).color(ink);
    let button = Button::new((widgets::icon_atom(Icon::Stop, ink), text))
        .min_size(vec2(ui.available_width(), STOP_HEIGHT))
        .sense(Sense::click_and_drag());
    // Il bordo rosso largo quanto quello neutro: il testo non si sposta di un
    // punto quando lo STOP diventa rosso.
    let border = ui.visuals().widgets.inactive.bg_stroke.width;
    let button = if live {
        button.fill(t.bad).stroke(Stroke::new(border, t.bad))
    } else {
        button
    };
    let response = ui.add(button);
    unfocus(&response);
    let (pressed, down, released) = ui.input(|i| {
        (
            i.pointer.any_pressed(),
            i.pointer.any_down(),
            i.pointer.any_released(),
        )
    });
    let on_press = pressed && (response.is_pointer_button_down_on() || response.clicked());
    // Il puntatore sopra lo STOP nel giro prima, e lo STOP già partito in
    // questa pressione: nella memoria di egui, con l'id del pulsante.
    let id = response.id.with("ingresso con il bottone giù");
    let (was_inside, fired) = ui.data(|d| d.get_temp::<(bool, bool)>(id).unwrap_or_default());
    let inside = ui.rect_contains_pointer(response.rect);
    let entered = down && inside && !was_inside && !fired && !pressed;
    let stop = on_press || entered;
    let fired = (fired || stop) && down && !released;
    ui.data_mut(|d| d.insert_temp(id, (inside, fired)));
    stop
}

/// Il motivo di un comando fermato perché l'identità della scheda non è
/// dimostrata, con quello che l'operatore può fare.
pub const IDENTITY_WAIT: &str =
    "Identità della scheda da confermare: aspetta la sua risposta o ricollegati";

/// Lo stato della scheda da cui dipendono le condizioni comuni a tutte le
/// calibrazioni (le stesse che il worker controlla, `calib::start_gate`). I
/// valori della scheda ci sono solo a collegamento `Connected`: altrimenti
/// sono ignoti, non vecchi.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct BoardState {
    pub connected: bool,
    /// L'identità della scheda è dimostrata (`LinkStats::identity_confirmed`),
    /// solo a collegamento `Connected`.
    pub identity_confirmed: bool,
    pub heartbeat_age: Option<Duration>,
    /// Dall'ultimo HEARTBEAT; `None` senza collegamento o senza heartbeat.
    pub armed: Option<bool>,
    /// C'è una scrittura dei parametri aperta.
    pub writes_open: Option<bool>,
    pub props_removed: bool,
    /// Il blocco reciproco con il joypad (`calib::Interlock`), lo stesso che il
    /// runtime del pilota dice dall'altra parte: qui conta il flusso del joypad,
    /// la stessa fonte del rifiuto `CalError::PilotStream` del worker. Il worker
    /// resta l'autorità: se la pagina e il worker non sono d'accordo, la pagina
    /// mostra il suo rifiuto.
    pub interlock: Interlock,
    /// Un rapporto della bussola aspetta «Accetta» o «Scarta»
    /// (`MagPhase::Reported`): il worker rifiuta gli avvii delle altre
    /// calibrazioni (`CalError::Busy(Flow::MagReport)`).
    pub mag_report: bool,
}

impl BoardState {
    pub fn read(s: &Shared) -> BoardState {
        let connected = s.link.state == LinkState::Connected;
        let heartbeat_age = s.link.heartbeat_age.filter(|_| connected);
        BoardState {
            connected,
            identity_confirmed: connected && s.link.identity_confirmed,
            heartbeat_age,
            armed: heartbeat_age.map(|_| s.vehicle.armed),
            writes_open: connected.then(|| s.params.pending().next().is_some()),
            props_removed: s.calib.props_removed,
            interlock: Interlock::of(&s.calib, &s.manual),
            mag_report: s.calib.mag.phase == MagPhase::Reported,
        }
    }

    pub fn link_row(&self) -> Condition {
        let (ok, value) = match (self.connected, self.heartbeat_age) {
            (false, _) => (Some(false), "scheda non collegata".to_string()),
            (true, None) => (None, MISSING.to_string()),
            (true, Some(age)) => (
                Some(age <= CAL_HEARTBEAT_FRESH),
                format!("ultimo heartbeat {} s fa", num(Some(age.as_secs_f64()), 1)),
            ),
        };
        Condition {
            ok,
            label: format!(
                "Collegamento con la scheda, heartbeat entro {} s",
                CAL_HEARTBEAT_FRESH.as_secs()
            ),
            value,
            source: "HEARTBEAT",
            note: Some(TagKind::Choice.text()),
            advice: false,
        }
    }

    /// L'identità della scheda dimostrata: dopo un silenzio, un riavvio o un
    /// collegamento nuovo la scheda va riconosciuta (AUTOPILOT_VERSION) prima
    /// che una calibrazione o un riavvio le arrivino. Senza collegamento non si
    /// sa.
    pub fn identity_row(&self) -> Condition {
        let (ok, value) = match (self.connected, self.identity_confirmed) {
            (false, _) => (None, MISSING.to_string()),
            (true, true) => (Some(true), "confermata".to_string()),
            (true, false) => (Some(false), IDENTITY_WAIT.to_string()),
        };
        Condition {
            ok,
            label: "Identità della scheda confermata".to_string(),
            value,
            source: "AUTOPILOT_VERSION",
            note: None,
            advice: false,
        }
    }

    pub fn armed_row(&self) -> Condition {
        Condition {
            ok: self.armed.map(|a| !a),
            label: "Drone disarmato".to_string(),
            value: match self.armed {
                Some(true) => "Armato",
                Some(false) => "Disarmato",
                None => MISSING,
            }
            .to_string(),
            source: "HEARTBEAT, base_mode",
            note: None,
            advice: false,
        }
    }

    /// Il joypad fermo: mentre comanda la scheda nessuna calibrazione e
    /// nessun riavvio cominciano (`CalError::PilotStream`).
    pub fn pilot_row(&self) -> Condition {
        Condition {
            ok: Some(self.interlock.calibration_blocker().is_none()),
            label: "Joypad fermo".to_string(),
            value: self
                .interlock
                .calibration_blocker()
                .unwrap_or("fermo")
                .to_string(),
            source: "MANUAL_CONTROL inviati",
            note: None,
            advice: false,
        }
    }

    /// Nessun rapporto della bussola in attesa: finché aspetta la decisione
    /// le altre calibrazioni non cominciano.
    pub fn mag_report_row(&self) -> Condition {
        Condition {
            ok: Some(!self.mag_report),
            label: "Nessun rapporto della bussola in attesa".to_string(),
            value: if self.mag_report {
                "un rapporto aspetta la tua scelta nella pagina Bussola"
            } else {
                "nessuno"
            }
            .to_string(),
            source: "pagina Bussola",
            note: None,
            advice: false,
        }
    }

    pub fn writes_row(&self) -> Condition {
        Condition {
            ok: self.writes_open.map(|w| !w),
            label: "Nessuna scrittura dei parametri aperta".to_string(),
            value: match self.writes_open {
                Some(true) => "una scrittura aspetta la conferma della scheda",
                Some(false) => "nessuna",
                None => MISSING,
            }
            .to_string(),
            source: "pagina Parametri",
            note: None,
            advice: false,
        }
    }

    pub fn props_row(&self) -> Condition {
        Condition {
            ok: Some(self.props_removed),
            label: "Eliche tolte".to_string(),
            value: if self.props_removed {
                "confermato"
            } else {
                "non confermato"
            }
            .to_string(),
            source: "casella «Ho tolto le eliche»",
            note: Some(TagKind::Operator.text()),
            advice: false,
        }
    }

    /// Le condizioni del riavvio della FC: le stesse che il worker controlla
    /// (`calib::start_gate`), identità della scheda ed eliche tolte comprese.
    pub fn reboot_rows(&self) -> Vec<Condition> {
        vec![
            self.link_row(),
            self.identity_row(),
            self.armed_row(),
            self.pilot_row(),
            self.writes_row(),
            self.props_row(),
        ]
    }
}

/// La prima procedura delle calibrazioni in corso che non è della pagina
/// (`own`): accelerometri, livello, giroscopi, bussola, il rapporto della
/// bussola che aspetta la decisione, la prova dei motori. Il worker rifiuta
/// l'avvio (`CalError::Busy`).
pub fn other_flow(s: &Shared, own: &[Flow]) -> Option<Flow> {
    [
        s.calib.accel.phase.flow(),
        s.calib.mag.phase.flow(),
        s.calib.motors.busy(),
    ]
    .into_iter()
    .flatten()
    .find(|f| !own.contains(f))
}

/// Nessun'altra procedura delle calibrazioni in corso (`other_flow`): il
/// worker rifiuta l'avvio (`CalError::Busy`).
pub fn other_flow_row(other: Option<Flow>) -> Condition {
    Condition {
        ok: Some(other.is_none()),
        label: "Nessun'altra procedura in corso".to_string(),
        value: other.map_or_else(
            || "nessuna".to_string(),
            |f| format!("{} in corso", f.label()),
        ),
        source: "G-Controller",
        note: None,
        advice: false,
    }
}

/// La copia dei soli parametri che una pagina legge, con i loro dubbi e con
/// «tutti letti»: la pagina la prende a ogni giro dal `ParamStore` (a
/// collegamento vivo), senza copiare l'elenco intero.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct ParamCopy {
    known: HashMap<String, (f32, MavParamType)>,
    doubt: HashMap<String, Doubt>,
    all_read: bool,
}

impl ParamCopy {
    /// La copia dei parametri `names` di `p`.
    pub fn of(p: &dyn ParamLookup, names: impl IntoIterator<Item = String>) -> ParamCopy {
        let mut copy = ParamCopy {
            all_read: p.all_read(),
            ..ParamCopy::default()
        };
        for name in names {
            if let Some(d) = p.doubt(&name) {
                copy.doubt.insert(name, d);
            } else if let Some(known) = p.value(&name).zip(p.kind(&name)) {
                copy.known.insert(name, known);
            }
        }
        copy
    }
}

impl ParamLookup for ParamCopy {
    fn value(&self, name: &str) -> Option<f32> {
        self.known.get(name).map(|k| k.0)
    }

    fn kind(&self, name: &str) -> Option<MavParamType> {
        self.known.get(name).map(|k| k.1)
    }

    fn all_read(&self) -> bool {
        self.all_read
    }

    fn doubt(&self, name: &str) -> Option<Doubt> {
        self.doubt.get(name).copied()
    }
}

/// "Serve davvero?" con la pastiglia della calibrazione.
pub fn need_header(ui: &mut Ui, t: &Tokens, n: Need) {
    ui.horizontal_wrapped(|ui| {
        ui.spacing_mut().item_spacing.x = 10.0;
        ui.label(
            RichText::new("Serve davvero?")
                .font(Face::Semibold.font(13.0))
                .color(t.tx2),
        );
        need_chip(ui, t, n);
        ui.label(
            RichText::new("dai PreArm della scheda e dallo stato del pezzo")
                .font(Face::Body.font(12.0))
                .color(t.tx2),
        );
    });
}

/// La riga del rifiuto sotto i pulsanti, con il testo di `CalError`.
pub fn refusal_line(ui: &mut Ui, t: &Tokens, refusal: Option<&CalError>) {
    let Some(error) = refusal else { return };
    ui.horizontal_top(|ui| {
        ui.spacing_mut().item_spacing.x = 10.0;
        widgets::chip(ui, t.bad, Icon::Cross, "Rifiutato");
        ui.add(
            Label::new(
                RichText::new(error.to_string())
                    .font(Face::Body.font(13.0))
                    .color(t.tx),
            )
            .wrap(),
        );
    });
}

/// Un testo che va a capo, nel corpo di un pannello.
pub fn text(ui: &mut Ui, t: &Tokens, s: &str, strong: bool) {
    let (face, size, color) = if strong {
        (Face::Semibold, 14.5, t.tx)
    } else {
        (Face::Body, 13.0, t.tx2)
    };
    ui.add(Label::new(RichText::new(s).font(face.font(size)).color(color)).wrap());
}

/// Una pastiglia di stato con il suo testo accanto.
pub fn chip_line(ui: &mut Ui, t: &Tokens, look: (Icon, egui::Color32, &str), s: &str) {
    ui.horizontal_top(|ui| {
        ui.spacing_mut().item_spacing.x = 10.0;
        widgets::chip(ui, look.1, look.0, look.2);
        ui.add(Label::new(RichText::new(s).font(Face::Semibold.font(14.0)).color(t.tx)).wrap());
    });
}

/// Un pannello con titolo e corpo con margine.
pub fn body_panel(ui: &mut Ui, t: &Tokens, title: &str, body: impl FnOnce(&mut Ui)) {
    widgets::titled_panel(
        ui,
        t,
        title,
        "",
        |_| {},
        |ui| {
            widgets::panel_body(ui, 16, |ui| {
                ui.spacing_mut().item_spacing.y = 10.0;
                body(ui);
            });
        },
    );
}

/// Il motivo per cui un pulsante con queste condizioni è spento.
pub fn blocked_by(rows: &[Condition]) -> Option<String> {
    first_blocker(rows).map(|label| format!("Manca: {label}"))
}

/// Lo stato del riavvio chiesto da G-Controller.
pub fn reboot_state(r: &RebootTrack) -> Option<&'static str> {
    match (r.sent_at, r.back) {
        (Some(_), false) => Some("Riavvio mandato: aspetto che la scheda torni"),
        (Some(_), true) => Some("La scheda è tornata dopo il riavvio"),
        (None, _) => None,
    }
}

/// Che cosa dice l'orologio della scheda del riavvio mandato da G-Controller.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Boot {
    /// Un avvio nuovo dopo il comando è provato.
    Proven,
    /// Nessun orologio della scheda di dopo il comando, ancora.
    Unknown,
    /// L'orologio della scheda arrivato dopo il comando è più vecchio del
    /// tempo passato dal comando: la scheda non è ripartita.
    NotRebooted {
        board_ms: u64,
        since_command_ms: u64,
    },
}

/// Se il riavvio mandato a `sent_at` è provato dall'orologio della scheda
/// (`Vehicle::board_clock`, il `time_boot_ms` con il suo arrivo).
/// `RebootTrack::back` da solo non lo prova: lo segna anche un ritorno dopo
/// un silenzio del collegamento, e dopo un silenzio il worker non può
/// riconoscere un riavvio (l'orologio della scheda si segue da capo). Un
/// `time_boot_ms` arrivato dopo il comando e minore del tempo passato dal
/// comando a quell'arrivo vuol dire un avvio cominciato dopo il comando.
pub fn boot_after(sent_at: Option<Instant>, board_clock: Option<(u64, Instant)>) -> Boot {
    let Some(sent) = sent_at else {
        return Boot::Unknown;
    };
    match board_clock {
        Some((board_ms, at)) => match at.checked_duration_since(sent) {
            Some(d) => {
                let since_command_ms = u64::try_from(d.as_millis()).unwrap_or(u64::MAX);
                if board_ms < since_command_ms {
                    Boot::Proven
                } else {
                    Boot::NotRebooted {
                        board_ms,
                        since_command_ms,
                    }
                }
            }
            // L'orologio è di prima del comando: non dice niente.
            None => Boot::Unknown,
        },
        None => Boot::Unknown,
    }
}

/// Il nome del pulsante del riavvio.
pub const REBOOT: &str = "Riavvia la FC";

/// L'avviso del riavvio con un rapporto della bussola in attesa.
pub const REBOOT_LOSES_REPORT: &str =
    "Il rapporto della bussola in attesa va perso con il riavvio.";

/// "Riavvia la FC" con le condizioni di `board`: con `with_props` la casella
/// delle eliche se non è confermata (sulla pagina ce n'è una sola alla volta),
/// e il pulsante spento con il motivo finché una manca. Con un rapporto della
/// bussola in attesa il pulsante resta acceso, ma una riga con l'icona del
/// consiglio dice prima del clic che il riavvio lo scarta. In una finestra,
/// `guard` è la sua guardia (`app::window_guard`): un clic scartato non conta.
/// `true` se premuto.
pub fn reboot_button(
    ui: &mut Ui,
    t: &Tokens,
    gcs: &Gcs,
    board: &BoardState,
    with_props: bool,
    guard: Option<crate::app::WindowGuard>,
) -> bool {
    if with_props && !board.props_removed {
        props_switch(ui, t, gcs, board.props_removed, guard);
    }
    let block = blocked_by(&board.reboot_rows());
    let pressed = action_button(ui, t, REBOOT, Some(Icon::Restart), true, block.as_deref());
    if board.mag_report {
        chip_line(ui, t, (Icon::Alert, t.warn, ADVICE), REBOOT_LOSES_REPORT);
    }
    guard.map_or(pressed, |g| g.take(ui.ctx(), pressed))
}

/// Un blocco di pulsanti di una pagina (`body`) con la guardia dei clic del suo
/// posto (`app::spot_guard`, chiave `key`, la stessa a ogni giro): comparso o
/// spostato sotto il puntatore, un clic cominciato prima di `banner::CLICK_GUARD`
/// non vale. Il posto è l'angolo di adesso con l'altezza del giro prima (tutto lo
/// spazio che resta, la prima volta: più guardia, non meno).
pub fn guarded_block<R>(
    ui: &mut Ui,
    t: &Tokens,
    key: egui::Id,
    body: impl FnOnce(&mut Ui, crate::app::WindowGuard) -> R,
) -> R {
    let height_key = key.with("altezza");
    let height = ui
        .ctx()
        .data(|d| d.get_temp::<f32>(height_key))
        .unwrap_or_else(|| ui.available_height().max(1.0));
    let place = Rect::from_min_size(ui.cursor().min, vec2(ui.available_width(), height));
    let guard = crate::app::spot_guard(ui, t, key, place);
    let inner = ui.vertical(|ui| body(ui, guard));
    let h = inner.response.rect.height();
    ui.ctx().data_mut(|d| d.insert_temp(height_key, h));
    inner.inner
}

/// `reboot_button` in un pannello di una pagina, con la guardia dei clic del suo
/// posto (`guarded_block`, chiave `key`). `true` se premuto e preso.
pub fn guarded_reboot(
    ui: &mut Ui,
    t: &Tokens,
    gcs: &Gcs,
    board: &BoardState,
    with_props: bool,
    key: egui::Id,
) -> bool {
    guarded_block(ui, t, key, |ui, guard| {
        reboot_button(ui, t, gcs, board, with_props, Some(guard))
    })
}

#[cfg(test)]
mod tests {
    use std::time::Duration;

    use gc_core::calc::accel_check::AccelPrearm;

    use eframe::egui::{
        epaint::ClippedShape, pos2, Modifiers, PointerButton, RawInput, Shape, UiBuilder,
    };

    use super::*;
    use crate::theme::{self, tokens, ThemeKind};

    #[test]
    fn layout_splits_only_with_room() {
        // Finestra di 1360 px: area di lavoro 1084 px.
        assert_eq!(cal_layout(1084.0), CalLayout::Side { main: 636.0 });
        assert_eq!(cal_layout(928.0), CalLayout::Side { main: 480.0 });
        assert_eq!(cal_layout(927.9), CalLayout::Stacked);
        // Finestra di 1000 px: area di lavoro 724 px.
        assert_eq!(cal_layout(724.0), CalLayout::Stacked);
    }

    #[test]
    fn need_follows_prearm_then_status() {
        use PieceStatus::*;
        let prearm = ["PreArm: 3D Accel calibration needed"];
        assert_eq!(need(&prearm, ACCEL_TRIGGERS, Some(Todo)), Need::Mandatory);
        // Il PreArm della scheda vince anche su un pezzo fatto o non noto.
        assert_eq!(need(&prearm, ACCEL_TRIGGERS, Some(Done)), Need::Mandatory);
        assert_eq!(need(&prearm, ACCEL_TRIGGERS, None), Need::Mandatory);
        // Un PreArm che non è della sua calibrazione non conta.
        assert_eq!(need(&prearm, MAG_TRIGGERS, Some(Done)), Need::Done);
        assert_eq!(need(&[], ACCEL_TRIGGERS, Some(Partial)), Need::Recommended);
        assert_eq!(need(&[], ACCEL_TRIGGERS, Some(Todo)), Need::Recommended);
        assert_eq!(need(&[], ACCEL_TRIGGERS, Some(Done)), Need::Done);
        assert_eq!(need(&[], ACCEL_TRIGGERS, None), Need::Unknown);
        assert_eq!(need(&[], ACCEL_TRIGGERS, Some(Blocked)), Need::Unknown);
        assert_eq!(need(&[], ACCEL_TRIGGERS, Some(AfterFlight)), Need::Unknown);
        // Un pezzo non letto o in dubbio non dà un verdetto.
        assert_eq!(need(&[], ACCEL_TRIGGERS, Some(Unknown)), Need::Unknown);
        assert_eq!(need(&[], ACCEL_TRIGGERS, Some(InDoubt)), Need::Unknown);
        // Solo il riavvio: uno stato a sé, non "Obbligatoria".
        let reboot = ["PreArm: Accels calibrated requires reboot"];
        assert_eq!(need(&reboot, ACCEL_TRIGGERS, Some(Done)), Need::Reboot);
        assert_eq!(need(&reboot, ACCEL_TRIGGERS, None), Need::Reboot);
        // Una calibrazione che manca vince sul riavvio.
        let both = [prearm[0], reboot[0]];
        assert_eq!(need(&both, ACCEL_TRIGGERS, Some(Done)), Need::Mandatory);
        assert_eq!(
            need(
                &["PreArm: Compass calibrated requires reboot"],
                MAG_TRIGGERS,
                None
            ),
            Need::Reboot
        );
    }

    /// I testi degli accelerometri vengono dall'unico elenco di `gc-core`, e
    /// `need` li riconosce con la stessa regola di `AccelPrearm`.
    #[test]
    fn accel_triggers_come_from_the_core_list() {
        for p in AccelPrearm::ALL {
            assert!(ACCEL_TRIGGERS.contains(&p.firmware_text()), "{p:?}");
            let text = format!("PreArm: {}", p.firmware_text());
            assert_eq!(AccelPrearm::from_statustext(&text), Some(p));
            assert_ne!(
                need(&[text.as_str()], ACCEL_TRIGGERS, Some(PieceStatus::Done)),
                Need::Done,
                "{p:?}"
            );
        }
        let others: Vec<&str> = ACCEL_TRIGGERS
            .iter()
            .copied()
            .filter(|t| AccelPrearm::from_statustext(t).is_none())
            .collect();
        assert_eq!(others, ["Gyros not calibrated", "Gyros inconsistent"]);
    }

    /// I pezzi del titolo del riquadro del veicolo finto, ognuno con il suo
    /// carattere, come li ha composti egui.
    fn sim_title_faces(kind: ThemeKind, width: f32) -> Vec<(String, FontId)> {
        let ctx = egui::Context::default();
        theme::install_fonts(&ctx);
        theme::apply(&ctx, kind);
        let t = tokens(kind);
        let mut found = Vec::new();
        for _ in 0..2 {
            let mut output = ctx.run_ui(input(Vec::new()), |ui| {
                ui.scope_builder(UiBuilder::new().max_rect(column(width)), |ui| {
                    sim_panel(ui, &t, SIM_VEHICLE, |_| {});
                });
            });
            output.textures_delta.clear();
            found.clear();
            fn walk(shape: &Shape, out: &mut Vec<(String, FontId)>) {
                match shape {
                    Shape::Vec(s) => s.iter().for_each(|s| walk(s, out)),
                    Shape::Text(text) if text.galley.text().ends_with(SIM_FLAG) => {
                        let job = &text.galley.job;
                        for section in &job.sections {
                            out.push((
                                job.text[section.byte_range.start.0..section.byte_range.end.0]
                                    .to_string(),
                                section.format.font_id.clone(),
                            ));
                        }
                    }
                    _ => {}
                }
            }
            for s in &output.shapes {
                walk(&s.shape, &mut found);
            }
        }
        found
    }

    #[test]
    fn the_sim_title_keeps_the_flag_in_mono() {
        for kind in THEMES {
            for width in WIDTHS {
                let texts = draw(kind, width, |ui, t| {
                    sim_panel(ui, t, SIM_VEHICLE, |ui| {
                        ui.label("comando");
                    })
                });
                assert_clean(&texts, width, "veicolo finto");
                find(&texts, &format!("{SIM_VEHICLE}{SIM_TAIL}{SIM_FLAG}"));
                // L'opzione è scritta nel carattere dei numeri, il titolo no.
                let faces = sim_title_faces(kind, width);
                assert_eq!(
                    faces,
                    [
                        (
                            format!("{SIM_VEHICLE}{SIM_TAIL}"),
                            Face::Semibold.font(15.5)
                        ),
                        (SIM_FLAG.to_string(), Face::NumStrong.font(14.0)),
                    ]
                );
                let texts = draw(kind, width, |ui, t| need_chip(ui, t, Need::Reboot));
                assert_clean(&texts, width, "serve il riavvio");
                find(&texts, &NEED_REBOOT.to_uppercase());
            }
        }
    }

    fn row(ok: Option<bool>, label: &str) -> Condition {
        Condition {
            ok,
            label: label.to_string(),
            value: "—".to_string(),
            source: "prova",
            note: None,
            advice: false,
        }
    }

    /// «Riavvia la FC» aspetta il joypad fermo come il worker (`start_gate`):
    /// con il flusso attivo la riga è falsa e il pulsante è spento con il
    /// motivo. Il rapporto della bussola che aspetta non lo blocca (il worker
    /// lascia partire il riavvio, che chiude la sessione senza salvare), e
    /// `BoardState::read` lo prende dalla fase della sessione.
    #[test]
    fn the_reboot_waits_for_the_joypad_not_for_the_compass_report() {
        let ready = BoardState {
            connected: true,
            identity_confirmed: true,
            heartbeat_age: Some(Duration::from_millis(400)),
            armed: Some(false),
            writes_open: Some(false),
            props_removed: true,
            ..BoardState::default()
        };
        assert_eq!(blocked_by(&ready.reboot_rows()), None);
        let pad = BoardState {
            interlock: gc_core::calib::Interlock {
                pilot_stream: true,
                calib_busy: false,
            },
            ..ready
        };
        let rows = pad.reboot_rows();
        assert!(rows
            .iter()
            .any(|r| r.label == "Joypad fermo" && r.ok == Some(false)));
        assert_eq!(blocked_by(&rows).as_deref(), Some("Manca: Joypad fermo"));
        let report = BoardState {
            mag_report: true,
            ..ready
        };
        assert_eq!(blocked_by(&report.reboot_rows()), None);
        assert_eq!(report.mag_report_row().ok, Some(false));
        assert_eq!(ready.mag_report_row().ok, Some(true));
        let mut s = Shared::default();
        assert!(!BoardState::read(&s).mag_report);
        s.calib.mag.phase = MagPhase::Reported;
        assert!(BoardState::read(&s).mag_report);
        s.calib.mag.phase = MagPhase::Running;
        assert!(!BoardState::read(&s).mag_report);
    }

    /// Il joypad che comanda la scheda: la riga «Joypad fermo» dice il motivo del
    /// blocco reciproco (`calib::Interlock`), lo stesso tipo e la stessa frase che il
    /// runtime del pilota usa dall'altra parte; con le eliche confermate tolte la
    /// riga resta verde (il blocco è del joypad, non delle calibrazioni).
    #[test]
    fn the_pilot_row_says_the_interlock_reason() {
        let mut s = Shared::default();
        s.manual.last_sent = Some(std::time::Instant::now());
        let board = BoardState::read(&s);
        assert_eq!(board.interlock, Interlock::of(&s.calib, &s.manual));
        let row = board.pilot_row();
        assert_eq!(row.ok, Some(false));
        assert_eq!(row.value, gc_core::calib::PILOT_STREAM_WHY);
        s.manual.last_sent = None;
        s.calib.props_removed = true;
        let board = BoardState::read(&s);
        assert!(board.interlock.calib_busy);
        assert_eq!(board.pilot_row().ok, Some(true));
    }

    /// La riga che dice che il riavvio scarta il rapporto della bussola c'è solo
    /// quando un rapporto aspetta, e il pulsante resta acceso.
    #[test]
    fn the_reboot_says_it_drops_a_waiting_compass_report() {
        let gcs = Gcs::start(Box::new(|| {}));
        let ready = BoardState {
            connected: true,
            identity_confirmed: true,
            heartbeat_age: Some(Duration::from_millis(400)),
            armed: Some(false),
            writes_open: Some(false),
            props_removed: true,
            ..BoardState::default()
        };
        let waiting = BoardState {
            mag_report: true,
            ..ready
        };
        for (board, said) in [(ready, false), (waiting, true)] {
            let scene = draw(ThemeKind::Dark, 600.0, |ui, t| {
                reboot_button(ui, t, &gcs, &board, true, None)
            });
            let has = |s: &str| scene.texts.iter().any(|d| d.text.contains(s));
            assert_eq!(has(REBOOT_LOSES_REPORT), said);
            let word = scene
                .texts
                .iter()
                .any(|d| d.text.to_lowercase() == ADVICE.to_lowercase());
            assert_eq!(word, said);
            assert!(has(REBOOT));
            assert!(!has("Manca:"));
        }
    }

    #[test]
    fn first_blocker_names_the_first_false_row() {
        let rows = [
            row(Some(true), "uno"),
            row(None, "due"),
            row(Some(false), "tre"),
            row(Some(false), "quattro"),
        ];
        assert_eq!(first_blocker(&rows), Some("tre"));
        // Senza nessuna riga falsa blocca la prima ancora ignota.
        let rows = [row(Some(true), "uno"), row(None, "due"), row(None, "tre")];
        assert_eq!(first_blocker(&rows), Some("due"));
        let rows = [row(Some(true), "uno"), row(Some(true), "due")];
        assert_eq!(first_blocker(&rows), None);
        assert!(!advice_unmet(&rows));
    }

    /// Un consiglio falso o ignoto non spegne il pulsante, ma si dice; una
    /// condizione vera dopo di lui blocca come sempre.
    #[test]
    fn advice_never_blocks() {
        let advice = |ok, label| Condition {
            advice: true,
            ..row(ok, label)
        };
        let rows = [
            row(Some(true), "uno"),
            advice(Some(false), "temperatura"),
            advice(None, "altra temperatura"),
        ];
        assert_eq!(first_blocker(&rows), None);
        assert!(advice_unmet(&rows));
        let rows = [advice(Some(false), "temperatura"), row(None, "disarmo")];
        assert_eq!(first_blocker(&rows), Some("disarmo"));
        let rows = [advice(None, "temperatura"), advice(Some(true), "altra")];
        assert!(!advice_unmet(&rows));
        let t = crate::theme::tokens(ThemeKind::Dark);
        let (icon, color, word) = condition_look(&t, &advice(Some(false), "x"));
        assert_eq!((icon, color, word), (Icon::Alert, t.warn, ADVICE));
        let (icon, _, word) = condition_look(&t, &row(Some(false), "x"));
        assert_eq!((icon, word), (Icon::Cross, "No"));
    }

    #[test]
    fn session_texts_keep_only_the_procedure_messages() {
        let t0 = SystemTime::UNIX_EPOCH + Duration::from_secs(1000);
        let text = |s: u64, m: &str| StatusText {
            at: t0 + Duration::from_secs(s),
            first_at: t0 + Duration::from_secs(s),
            count: 1,
            arrived: std::time::Instant::now(),
            board_ms: None,
            severity: 6,
            text: m.to_string(),
        };
        let texts: VecDeque<StatusText> = [text(0, "prima"), text(5, "inizio"), text(9, "dopo")]
            .into_iter()
            .collect();
        let since = t0 + Duration::from_secs(5);
        let kept: Vec<&str> = session_texts(&texts, since)
            .iter()
            .map(|m| m.text.as_str())
            .collect();
        assert_eq!(kept, ["inizio", "dopo"]);
        assert!(session_texts(&texts, t0 + Duration::from_secs(10)).is_empty());
    }

    fn key(key: egui::Key, pressed: bool, repeat: bool) -> Event {
        Event::Key {
            key,
            physical_key: None,
            pressed,
            repeat,
            modifiers: Modifiers::NONE,
        }
    }

    /// Il tasto che `pressed_key` vede nell'ultimo di questi giri, ognuno con i suoi
    /// eventi.
    fn key_in(frames: Vec<Vec<Event>>) -> Option<egui::Key> {
        let ctx = egui::Context::default();
        let mut seen = None;
        for events in frames {
            let input = RawInput {
                events,
                ..Default::default()
            };
            let mut output = ctx.run_ui(input, |ui| seen = pressed_key(ui.ctx()));
            output.textures_delta.clear();
        }
        seen
    }

    #[test]
    fn pressed_key_is_the_first_new_press() {
        use egui::Key::*;
        assert_eq!(key_in(vec![vec![]]), None);
        assert_eq!(
            key_in(vec![vec![key(Space, true, false), key(A, true, false)]]),
            Some(Space)
        );
        // Un rilascio non è una pressione.
        assert_eq!(key_in(vec![vec![key(A, false, false)]]), None);
        assert_eq!(
            key_in(vec![vec![key(A, false, false), key(Escape, true, false)]]),
            Some(Escape)
        );
        // Un tasto tenuto giù: la ripetizione del sistema nel giro dopo non conta (egui
        // la riconosce dal tasto già premuto).
        let held = vec![vec![key(A, true, false)], vec![key(A, true, false)]];
        assert_eq!(key_in(held), None);
    }

    /// Le larghezze delle colonne: supporto (430), principale (480 e 636), una sola
    /// colonna (724).
    const WIDTHS: [f32; 4] = [430.0, 480.0, 636.0, 724.0];
    const THEMES: [ThemeKind; 2] = [ThemeKind::Dark, ThemeKind::Light];

    /// Un testo disegnato: origine, ingombro dei glifi, ritaglio, righe e se è
    /// accorciato.
    struct Drawn {
        text: String,
        pos: Pos2,
        rect: Rect,
        clip: Rect,
        rows: usize,
        elided: bool,
    }

    /// Quello che un giro ha disegnato: i testi e l'ingombro di ogni altra forma
    /// (cornici dei pulsanti, fondi delle pastiglie, tessere, icone, filetti).
    struct Scene {
        texts: Vec<Drawn>,
        boxes: Vec<Rect>,
    }

    impl std::ops::Deref for Scene {
        type Target = [Drawn];
        fn deref(&self) -> &[Drawn] {
            &self.texts
        }
    }

    fn collect(shape: &Shape, clip: Rect, out: &mut Scene) {
        match shape {
            Shape::Vec(shapes) => shapes.iter().for_each(|s| collect(s, clip, out)),
            Shape::Noop => {}
            Shape::Text(text) => {
                if !text.galley.text().trim().is_empty() {
                    out.texts.push(Drawn {
                        text: text.galley.text().to_string(),
                        pos: text.pos,
                        rect: text.visual_bounding_rect(),
                        clip,
                        rows: text.galley.rows.len(),
                        elided: text.galley.elided,
                    });
                }
            }
            other => {
                let rect = other.visual_bounding_rect();
                if rect.is_finite() && rect.min.x <= rect.max.x && rect.min.y <= rect.max.y {
                    out.boxes.push(rect);
                }
            }
        }
    }

    fn drawn(shapes: &[ClippedShape]) -> Scene {
        let mut out = Scene {
            texts: Vec::new(),
            boxes: Vec::new(),
        };
        for s in shapes {
            collect(&s.shape, s.clip_rect, &mut out);
        }
        out
    }

    /// La colonna in cui si disegna nei test.
    fn column(width: f32) -> Rect {
        Rect::from_min_size(pos2(20.0, 20.0), vec2(width, 3000.0))
    }

    fn input(events: Vec<Event>) -> RawInput {
        RawInput {
            screen_rect: Some(Rect::from_min_size(Pos2::ZERO, vec2(1600.0, 3200.0))),
            events,
            ..Default::default()
        }
    }

    /// Disegna `add` in una colonna larga `width` con il tema `kind`, con i caratteri
    /// veri, per i giri dati dagli `events` (un giro in più all'inizio applica i
    /// caratteri). Restituisce i testi dell'ultimo giro e quello che `add` ha dato in
    /// ogni giro.
    fn render<R>(
        kind: ThemeKind,
        width: f32,
        frames: Vec<Vec<Event>>,
        mut add: impl FnMut(&mut Ui, &Tokens) -> R,
    ) -> (Scene, Vec<R>) {
        let ctx = egui::Context::default();
        theme::install_fonts(&ctx);
        theme::apply(&ctx, kind);
        let t = tokens(kind);
        let mut results = Vec::new();
        let mut last = drawn(&[]);
        for events in std::iter::once(Vec::new()).chain(frames) {
            let mut output = ctx.run_ui(input(events), |ui| {
                let r = ui
                    .scope_builder(UiBuilder::new().max_rect(column(width)), |ui| add(ui, &t))
                    .inner;
                results.push(r);
            });
            output.textures_delta.clear();
            last = drawn(&output.shapes);
        }
        results.remove(0);
        (last, results)
    }

    fn draw<R>(kind: ThemeKind, width: f32, add: impl FnMut(&mut Ui, &Tokens) -> R) -> Scene {
        render(kind, width, vec![Vec::new()], add).0
    }

    /// Nessun testo esce dalla colonna o dal suo ritaglio, nessuno è accorciato,
    /// nessuno si sovrappone a un altro, e ogni testo sta dentro una forma (una
    /// cornice, una tessera, una pastiglia) o fuori del tutto: mai a cavallo, mai
    /// sotto un'icona o un fondo.
    fn assert_clean(scene: &Scene, width: f32, what: &str) {
        let texts = &scene.texts;
        let area = column(width).expand(0.5);
        for d in texts {
            assert!(
                area.min.x <= d.rect.min.x && d.rect.max.x <= area.max.x,
                "{what} {width}: \"{}\" esce dalla colonna ({:?})",
                d.text,
                d.rect
            );
            assert!(
                d.clip.expand(0.5).contains_rect(d.rect),
                "{what} {width}: \"{}\" tagliato",
                d.text
            );
            assert!(!d.elided, "{what} {width}: \"{}\" accorciato", d.text);
        }
        for d in texts {
            for b in &scene.boxes {
                let inside = b.expand(0.5).contains_rect(d.rect);
                let apart = !b.intersects(d.rect.shrink(0.5));
                assert!(
                    inside || apart,
                    "{what} {width}: \"{}\" ({:?}) a cavallo di una forma ({b:?})",
                    d.text,
                    d.rect
                );
            }
        }
        for (i, a) in texts.iter().enumerate() {
            for b in &texts[i + 1..] {
                assert!(
                    !a.rect.shrink(0.5).intersects(b.rect.shrink(0.5)),
                    "{what} {width}: \"{}\" e \"{}\" sovrapposti",
                    a.text,
                    b.text
                );
            }
        }
    }

    fn find<'a>(texts: &'a [Drawn], text: &str) -> &'a Drawn {
        texts
            .iter()
            .find(|d| d.text == text)
            .unwrap_or_else(|| panic!("\"{text}\" non disegnato"))
    }

    fn click(at: Pos2, pressed: bool) -> Event {
        Event::PointerButton {
            pos: at,
            button: PointerButton::Primary,
            pressed,
            modifiers: Modifiers::NONE,
        }
    }

    /// I giri di un clic in `at`: il puntatore arriva, preme, rilascia.
    fn click_frames(at: Pos2) -> Vec<Vec<Event>> {
        vec![
            vec![Event::PointerMoved(at)],
            vec![click(at, true)],
            vec![click(at, false)],
            Vec::new(),
        ]
    }

    const SHORT_WHY: &str = "Collega la scheda";
    /// Un nome di condizione di media lunghezza: accanto al pulsante a 636 e
    /// 724 px, sotto a 430 px.
    const MID_WHY: &str =
        "Drone disarmato, fermo e appoggiato a terra su una superficie piana e stabile";
    /// Più largo della colonna più larga (724 px) anche senza il pulsante accanto.
    const LONG_WHY: &str = "Ruota il drone finché la bussola non ha coperto tutti i settori \
                            della sfera, poi aspetta che la scheda finisca il calcolo e \
                            mandi il rapporto con la sua stima degli offset";

    #[test]
    fn a_blocked_button_cannot_be_pressed_and_says_why() {
        for kind in THEMES {
            for width in WIDTHS {
                for (blocked, primary) in [(None, true), (Some(SHORT_WHY), true), (None, false)]
                    .into_iter()
                    .chain([(Some(SHORT_WHY), false)])
                {
                    let add = |ui: &mut Ui, t: &Tokens| {
                        action_button(ui, t, "Avvia", Some(Icon::Upload), primary, blocked)
                    };
                    let at = find(&draw(kind, width, add), "Avvia").rect.center();
                    let (_, pressed) = render(kind, width, click_frames(at), add);
                    // Il clic arriva: acceso il pulsante risponde, spento no.
                    assert_eq!(
                        pressed.iter().any(|p| *p),
                        blocked.is_none(),
                        "{kind:?} {width} {blocked:?}"
                    );
                }
            }
        }
    }

    /// Un pulsante con il fuoco (portato con Tab): Invio tenuto giù lo preme una
    /// volta sola, le ripetizioni del tasto non contano.
    #[test]
    fn a_held_key_presses_a_focused_button_once() {
        let k = |key: egui::Key, pressed: bool, repeat: bool| Event::Key {
            key,
            physical_key: None,
            pressed,
            repeat,
            modifiers: Modifiers::NONE,
        };
        for key in [egui::Key::Enter, egui::Key::Space] {
            let frames = vec![
                vec![k(egui::Key::Tab, true, false)],
                vec![k(egui::Key::Tab, false, false)],
                vec![k(key, true, false)],
                vec![k(key, true, true)],
                vec![k(key, true, true)],
                vec![k(key, true, true)],
                vec![k(key, false, false)],
            ];
            let (_, pressed) = render(ThemeKind::Dark, 480.0, frames, |ui, t| {
                action_button(ui, t, "Avvia", None, true, None)
            });
            let count = pressed.iter().filter(|p| **p).count();
            assert_eq!(count, 1, "{key:?}: {pressed:?}");
        }
    }

    /// Il pulsante che fa girare i motori risponde solo al clic del puntatore:
    /// mai a Invio o alla barra spaziatrice con il fuoco, e il secondo clic di
    /// un doppio clic non conta.
    #[test]
    fn a_start_button_answers_only_a_single_pointer_click() {
        let k = |key: egui::Key, pressed: bool| Event::Key {
            key,
            physical_key: None,
            pressed,
            repeat: false,
            modifiers: Modifiers::NONE,
        };
        let add = |ui: &mut Ui, t: &Tokens| start_button(ui, t, "Avvia", None, None);
        for key in [egui::Key::Enter, egui::Key::Space] {
            let frames = vec![
                vec![k(egui::Key::Tab, true)],
                vec![k(egui::Key::Tab, false)],
                vec![k(key, true)],
                vec![k(key, false)],
                Vec::new(),
            ];
            let (_, pressed) = render(ThemeKind::Dark, 480.0, frames, add);
            assert!(pressed.iter().all(|p| !p), "{key:?}: {pressed:?}");
        }
        let at = find(&draw(ThemeKind::Dark, 480.0, add), "Avvia")
            .rect
            .center();
        let frames = vec![
            vec![Event::PointerMoved(at)],
            vec![click(at, true)],
            vec![click(at, false)],
            vec![click(at, true)],
            vec![click(at, false)],
            Vec::new(),
        ];
        let (_, pressed) = render(ThemeKind::Dark, 480.0, frames, add);
        assert_eq!(pressed.iter().filter(|p| **p).count(), 1, "{pressed:?}");
    }

    /// Una casella con il fuoco: Invio o la barra spaziatrice tenuti giù la
    /// cambiano una volta sola, non avanti e indietro a ogni ripetizione.
    #[test]
    fn a_held_key_toggles_a_focused_checkbox_once() {
        let k = |key: egui::Key, pressed: bool, repeat: bool| Event::Key {
            key,
            physical_key: None,
            pressed,
            repeat,
            modifiers: Modifiers::NONE,
        };
        for key in [egui::Key::Enter, egui::Key::Space] {
            let frames = vec![
                vec![k(egui::Key::Tab, true, false)],
                vec![k(egui::Key::Tab, false, false)],
                vec![k(key, true, false)],
                vec![k(key, true, true)],
                vec![k(key, true, true)],
                vec![k(key, true, true)],
                vec![k(key, false, false)],
            ];
            let mut value = false;
            let (_, changes) = render(ThemeKind::Dark, 480.0, frames, |ui, _| {
                let changed = checkbox(ui, true, value, "Conferma da sola");
                if let Some(v) = changed {
                    value = v;
                }
                changed
            });
            let toggles: Vec<bool> = changes.into_iter().flatten().collect();
            assert_eq!(toggles, vec![true], "{key:?}");
            assert!(value, "{key:?}");
        }
    }

    #[test]
    fn the_reason_goes_below_only_when_it_does_not_fit_beside() {
        for kind in THEMES {
            for width in WIDTHS {
                let texts = draw(kind, width, |ui, t| {
                    action_button(ui, t, "Avvia", None, true, Some(SHORT_WHY))
                });
                assert_clean(&texts, width, "motivo breve");
                let (button, why) = (find(&texts, "Avvia"), find(&texts, SHORT_WHY));
                assert!(why.rect.min.x > button.rect.max.x, "{width}: accanto");
                assert!((why.rect.center().y - button.rect.center().y).abs() < 3.0);

                let texts = draw(kind, width, |ui, t| {
                    action_button(ui, t, "Avvia", None, true, Some(LONG_WHY))
                });
                assert_clean(&texts, width, "motivo lungo");
                let (button, why) = (find(&texts, "Avvia"), find(&texts, LONG_WHY));
                assert!(why.rect.min.y > button.rect.max.y, "{width}: sotto");

                // A metà strada: dipende dalla larghezza, con e senza icona.
                for icon in [None, Some(Icon::Upload)] {
                    let texts = draw(kind, width, |ui, t| {
                        action_button(ui, t, "Avvia", icon, true, Some(MID_WHY))
                    });
                    assert_clean(&texts, width, "motivo medio");
                    let (button, why) = (find(&texts, "Avvia"), find(&texts, MID_WHY));
                    let below = why.rect.min.y > button.rect.max.y;
                    let beside = why.rect.min.x > button.rect.max.x
                        && (why.rect.center().y - button.rect.center().y).abs() < 3.0;
                    assert!(below != beside, "{width} {icon:?}: o accanto o sotto");
                    match width {
                        430.0 => assert!(below, "{icon:?}: a 430 px va sotto"),
                        636.0 | 724.0 => assert!(beside, "{width} {icon:?}: sta accanto"),
                        _ => {}
                    }
                }
            }
        }
    }

    #[test]
    fn stop_is_48_px_full_width_and_always_pressable() {
        for kind in THEMES {
            for width in WIDTHS {
                for live in [false, true] {
                    let add = |ui: &mut Ui, t: &Tokens| {
                        let out = ui.scope(|ui| stop_button(ui, t, live));
                        (out.response.rect, out.inner)
                    };
                    let (texts, sizes) = render(kind, width, vec![Vec::new()], add);
                    let rect = sizes[0].0;
                    assert_eq!(rect.height(), STOP_HEIGHT, "{kind:?} {width} {live}");
                    assert_eq!(rect.width(), width, "{kind:?} {width} {live}");
                    assert_clean(&texts, width, "STOP");
                    let at = find(&texts, "STOP").rect.center();
                    let (_, pressed) = render(kind, width, click_frames(at), add);
                    assert!(pressed.iter().any(|(_, p)| *p), "{kind:?} {width} {live}");
                }
            }
        }
    }

    const POSES: [&str; 6] = [
        "In piano",
        "Fianco sinistro giù",
        "Fianco destro giù",
        "Muso giù",
        "Muso su",
        "A pancia in su",
    ];

    #[test]
    fn the_step_map_falls_back_to_text_when_a_word_does_not_fit() {
        let nine = [
            "Collegamento",
            "Livello",
            "Accelerometri",
            "Riavvio",
            "Verifica",
            "Bussola",
            "Rotazione",
            "Riavvio",
            "Verifica",
        ];
        for kind in THEMES {
            let texts = draw(kind, 430.0, |ui, t| {
                step_map(ui, t, &nine, 1, &[true]);
            });
            assert_clean(&texts, 430.0, "mappa in testo");
            assert_eq!(texts.len(), 1, "solo il testo");
            assert_eq!(texts[0].text, "Passo 2 di 9 · Livello");
        }
    }

    #[test]
    fn the_step_tiles_hold_their_texts() {
        for kind in THEMES {
            for width in WIDTHS {
                for steps in [&POSES[..3], &POSES[..]] {
                    let done = [true, false, false, false, false, false];
                    let texts = draw(kind, width, |ui, t| step_map(ui, t, steps, 1, &done));
                    assert_clean(&texts, width, "tessere");
                    let total = steps.len();
                    // Dove il modo è noto lo si fissa: le tre pose stanno in tessere a
                    // ogni larghezza, le sei da 636 px; a 430 px le sei no ("sinistro"
                    // non sta in 45 px).
                    let expected = match (total, width) {
                        (3, _) | (6, 636.0) | (6, 724.0) => Some(true),
                        (6, 430.0) => Some(false),
                        _ => None,
                    };
                    let tiles = texts.len() > 1;
                    if let Some(expected) = expected {
                        assert_eq!(tiles, expected, "{total} passi a {width} px");
                    }
                    if !tiles {
                        assert!(texts[0].text.starts_with(&format!("Passo 2 di {total} · ")));
                        continue;
                    }
                    let header = find(&texts, &format!("Passo 2 di {total}"));
                    let cell = (width - STEP_GAP * (total - 1) as f32) / total as f32;
                    for d in texts.iter().filter(|d| d.text != header.text) {
                        let i = ((d.pos.x - column(width).left()) / (cell + STEP_GAP)) as usize;
                        let left = column(width).left() + i as f32 * (cell + STEP_GAP);
                        assert!(
                            d.rect.min.x >= left + STEP_PAD - 0.5
                                && d.rect.max.x <= left + cell - STEP_PAD + 0.5,
                            "{width}: \"{}\" esce dalla tessera {i}",
                            d.text
                        );
                    }
                    for word in [STEP_DONE, STEP_CURRENT, STEP_TODO] {
                        find(&texts, word);
                    }
                }
            }
        }
    }

    fn conditions() -> Vec<Condition> {
        vec![
            Condition {
                ok: Some(true),
                label: "Collegamento con la scheda attivo".to_string(),
                value: "heartbeat 0,4 s".to_string(),
                source: "HEARTBEAT",
                note: None,
                advice: false,
            },
            Condition {
                ok: Some(false),
                label: "Drone disarmato e appoggiato a terra su una superficie piana".to_string(),
                value: "Armato".to_string(),
                source: "HEARTBEAT, base_mode",
                note: None,
                advice: false,
            },
            Condition {
                ok: None,
                label: "Frequenza delle due IMU sufficiente per la calibrazione".to_string(),
                value: "—".to_string(),
                source: "RAW_IMU e SCALED_IMU2",
                note: Some("tolleranza della procedura"),
                advice: false,
            },
            Condition {
                ok: Some(false),
                label: "Temperatura dell'IMU 1 ferma: meno di 0,5 °C/min su 1 min".to_string(),
                value: "consigliato aspettare · da 27,4 a 29,9 °C in 1 min 00 s · 2,50 °C/min · 301 campioni".to_string(),
                source: "RAW_IMU, temperatura",
                note: Some("scelta della procedura"),
                advice: true,
            },
        ]
    }

    #[test]
    fn conditions_stay_inside_and_share_one_column() {
        let rows = conditions();
        for kind in THEMES {
            for width in WIDTHS {
                let texts = draw(kind, width, |ui, t| {
                    conditions_panel(ui, t, "Prima di partire", &rows)
                });
                assert_clean(&texts, width, "condizioni");
                let x: Vec<f32> = rows.iter().map(|r| find(&texts, &r.label).pos.x).collect();
                assert!(
                    x.iter().all(|x0| (x0 - x[0]).abs() < 0.01),
                    "{kind:?} {width}: nomi non allineati {x:?}"
                );
            }
        }
    }

    #[test]
    fn messages_stay_inside_with_a_long_unbroken_text() {
        let at = SystemTime::UNIX_EPOCH + Duration::from_secs(3600);
        let unbroken = "W".repeat(50);
        let messages = [
            StatusText {
                at,
                first_at: at,
                count: 1,
                arrived: std::time::Instant::now(),
                board_ms: None,
                severity: 6,
                text: "Place vehicle on its LEFT side and press any key".to_string(),
            },
            StatusText {
                at,
                first_at: at,
                count: 1,
                arrived: std::time::Instant::now(),
                board_ms: None,
                severity: 6,
                text: unbroken.clone(),
            },
        ];
        let refs: Vec<&StatusText> = messages.iter().collect();
        for kind in THEMES {
            for width in WIDTHS {
                let texts = draw(kind, width, |ui, t| messages_panel(ui, t, &refs));
                assert_clean(&texts, width, "messaggi");
                // La nota dell'intestazione sta intera anche a 430 px.
                find(&texts, MESSAGES_NOTE);
                // Più largo della riga a 430 e 480 px: va a capo dentro la parola
                // invece di uscire (l'uscita la escluderebbe già `assert_clean`).
                let long = find(&texts, &unbroken);
                if width <= 480.0 {
                    assert!(long.rows > 1, "{width}: {} righe", long.rows);
                }
                let texts = draw(kind, width, |ui, t| messages_panel(ui, t, &[]));
                assert_clean(&texts, width, "nessun messaggio");
            }
        }
    }

    #[test]
    fn the_props_switch_says_why_it_is_off() {
        let gcs = Gcs::start(Box::new(|| {}));
        for kind in THEMES {
            for width in WIDTHS {
                let texts = draw(kind, width, |ui, t| props_switch(ui, t, &gcs, false, None));
                assert_clean(&texts, width, "eliche");
                find(&texts, PROPS_OFFLINE);
                find(&texts, "Ho tolto le eliche");
                // La nota sta intera nella colonna; a 430 px va a capo invece di
                // uscire o essere accorciata (lo escluderebbe già `assert_clean`).
                let note = find(&texts, PROPS_NOTE);
                if width <= 430.0 {
                    assert!(note.rows > 1, "{kind:?} {width}: {} righe", note.rows);
                }
            }
        }
    }
}
