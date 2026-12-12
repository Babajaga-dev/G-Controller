//! La tabella dei parametri: Nome / Valore / Unità / Consigliato / Stato / Cosa fa.
//! Si disegnano solo le righe visibili; il valore si cambia nella riga con il
//! controllo di `controls`.

use std::borrow::Cow;
use std::sync::Arc;

use eframe::egui::style::ScrollStyle;
use eframe::egui::{
    pos2, vec2, Color32, CornerRadius, Galley, Pos2, Rect, ScrollArea, Sense, Stroke, Ui,
};
use gc_core::params::meta::ParamMeta;
use gc_core::params::{same_value, Param};
use gc_core::profile::{Profile, Recommended};
use gc_core::text::it_num;

use super::controls;
use super::edits::{locked, protected, range_warning, Draft};
use super::fit;
use super::writes::RowResult;
use crate::fields;
use crate::fmt::MISSING;
use crate::table::{head_galley, Verdict, HEAD_HEIGHT};
use crate::theme::{Face, Tokens};
use crate::widgets::ShowSettled;
use crate::widgets::{self, Icon, StatusLook, PANEL_PAD};

pub const ROW: f32 = 40.0;
/// Le righe dei messaggi sotto una riga cominciano così sopra il fondo della riga;
/// sotto l'ultima restano `LINES_PAD` punti oltre a questi.
const LINES_UP: f32 = 3.0;
const LINES_PAD: f32 = 5.0;
/// Margine del testo ai lati di una colonna.
pub const PAD: f32 = 12.0;
/// Lo spazio tra il valore della scheda barrato e il controllo.
const WAS_GAP: f32 = 6.0;
/// Il triangolo davanti all'avviso sotto la riga e lo spazio dopo.
const WARN_ICON: f32 = 13.0;
const WARN_GAP: f32 = 5.0;
/// Il nome di un parametro ha al più 16 caratteri (`param_id` di MAVLink) e si
/// scrive in un carattere a larghezza fissa: la colonna Nome li tiene tutti.
const NAME_CHARS: usize = 16;
/// Le unità più larghe del file dei metadati incorporato: la colonna Unità le tiene
/// intere (la prova `the_columns_hold_the_widest_real_contents` misura tutte le
/// unità del file).
pub const WIDEST_UNITS: [&str; 3] = ["kg/m/m/m", "mGauss/A", "deg/s/s/s"];
/// Il numero più largo tra i 1000 parametri letti dalla scheda il 18/11/2026: il
/// posto del valore della scheda barrato accanto a una modifica. Un numero più
/// largo va intero nella riga sotto ("Sulla scheda …").
pub const WIDEST_BOARD_NUMBER: &str = "−0,00177383";
/// "Cosa fa" compare con almeno questo spazio per il testo e solo se il nome di
/// ogni parametro della scheda ci sta in `WHAT_ROWS` righe, a capo tra parole.
const WHAT_MIN: f32 = 160.0;
const WHAT_ROWS: usize = 2;
/// Il consigliato con l'etichetta della lista va a capo in al più due righe;
/// altrimenti la tabella mostra il numero e il dettaglio l'etichetta.
const REC_ROWS: usize = 2;

pub(super) const NAME_FONT: (Face, f32) = (Face::NumStrong, 12.5);
pub(super) const UNIT_FONT: (Face, f32) = (Face::Body, 13.0);
pub(super) const REC_FONT: (Face, f32) = (Face::Num, 12.5);
pub(super) const WHAT_FONT: (Face, f32) = (Face::Body, 13.0);
pub(super) const WAS_FONT: (Face, f32) = (Face::Num, 11.5);
pub(super) const LINE_FONT: (Face, f32) = (Face::Body, 12.5);

fn font((face, size): (Face, f32)) -> eframe::egui::FontId {
    face.font(size)
}

/// Come si presenta una riga nella colonna Stato.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mark {
    /// In coda o mandata, in attesa dell'esito.
    Writing,
    /// Il valore scritto nel campo non si può usare.
    Invalid,
    /// L'ultima scrittura non è andata.
    Failed,
    /// Modificata e non ancora scritta.
    ToWrite,
    /// Protetto per nome (`edits::protected`, `FORMAT_VERSION`): non si scrive da qui.
    Protected,
    /// Di sola lettura nei metadati: non si modifica da qui.
    ReadOnly,
    /// Volatile nei metadati: non si modifica da qui.
    Volatile,
    /// Uguale al consigliato del profilo.
    Ok,
    /// Diversa dal consigliato del profilo.
    Differs,
}

const MARKS: [Mark; 9] = [
    Mark::Writing,
    Mark::Invalid,
    Mark::Failed,
    Mark::ToWrite,
    Mark::Protected,
    Mark::ReadOnly,
    Mark::Volatile,
    Mark::Ok,
    Mark::Differs,
];

impl Mark {
    /// La pastiglia, con l'aspetto comune a tutte le tabelle (`crate::table::Verdict`);
    /// sola lettura e volatile sono grigie con il lucchetto (Bloccato).
    pub fn look(self, t: &Tokens) -> StatusLook {
        let verdict = match self {
            Mark::Writing => Verdict::Set("In scrittura"),
            Mark::Invalid => Verdict::Bad("Non valido"),
            Mark::Failed => Verdict::Bad("Non scritto"),
            Mark::ToWrite => Verdict::Set("Da scrivere"),
            Mark::Protected => return locked_look(t, "Protetto"),
            Mark::ReadOnly => return locked_look(t, "Sola lettura"),
            Mark::Volatile => return locked_look(t, "Volatile"),
            Mark::Ok => Verdict::Ok,
            Mark::Differs => Verdict::Warn("Diverso"),
        };
        verdict.look(t)
    }
}

/// Grigio con il lucchetto: un parametro che non si modifica da qui.
fn locked_look(t: &Tokens, word: &'static str) -> StatusLook {
    StatusLook {
        icon: Icon::Lock,
        color: t.off,
        word,
    }
}

/// Il valore `v` non è tra quelli della lista dei metadati (se il parametro ne ha una).
/// Il confronto è esatto sull'f32: un valore vicino a una voce non è quella voce.
pub fn off_list(meta: Option<&ParamMeta>, v: f32) -> bool {
    meta.is_some_and(|m| !m.values.is_empty() && !m.values.iter().any(|(k, _)| *k as f32 == v))
}

/// La nota di un valore che non è nella lista dei metadati: si mostra il numero.
pub fn off_list_note(v: f32) -> String {
    format!("{} · non in elenco", it_num(v))
}

/// Quello che serve per disegnare una riga.
pub struct RowView<'a> {
    pub p: &'a Param,
    pub meta: Option<&'a ParamMeta>,
    pub rec: Option<&'a Recommended>,
    pub edit: Option<f32>,
    pub draft: Option<&'a Draft>,
    pub writing: bool,
    pub result: Option<&'a RowResult>,
    pub selected: bool,
}

impl RowView<'_> {
    /// Il valore che la scheda avrà dopo la scrittura.
    pub fn value(&self) -> f32 {
        self.edit.unwrap_or(self.p.value)
    }

    /// Le pastiglie della colonna Stato, una sotto l'altra: quella di `mark` e, per
    /// un parametro bloccato, anche le altre che valgono. Un parametro di sola lettura
    /// e volatile ha le due parole; uno bloccato che è diverso dal consigliato ha
    /// anche "Diverso", come lo contano il filtro e i gruppi.
    pub fn marks(&self) -> Vec<Mark> {
        let Some(first) = self.mark() else {
            return Vec::new();
        };
        let mut out = vec![first];
        if !matches!(first, Mark::Protected | Mark::ReadOnly | Mark::Volatile) {
            return out;
        }
        if first == Mark::ReadOnly && self.meta.is_some_and(|m| m.volatile) {
            out.push(Mark::Volatile);
        }
        if self.verdict() == Some(Mark::Differs) {
            out.push(Mark::Differs);
        }
        out
    }

    /// Uguale o diverso dal consigliato del profilo; `None` senza consigliato.
    fn verdict(&self) -> Option<Mark> {
        self.rec.map(|r| {
            if same_value(r.value, self.p.value, self.p.kind) {
                Mark::Ok
            } else {
                Mark::Differs
            }
        })
    }

    pub fn mark(&self) -> Option<Mark> {
        if self.writing {
            Some(Mark::Writing)
        } else if self.draft.is_some() {
            Some(Mark::Invalid)
        } else if matches!(self.result, Some(RowResult::Failed(_))) {
            Some(Mark::Failed)
        } else if self.edit.is_some() {
            Some(Mark::ToWrite)
        } else if protected(&self.p.name) {
            Some(Mark::Protected)
        } else if self.meta.is_some_and(|m| m.read_only) {
            Some(Mark::ReadOnly)
        } else if self.meta.is_some_and(|m| m.volatile) {
            Some(Mark::Volatile)
        } else {
            self.verdict()
        }
    }

    /// Il motivo della riga e il suo tono: il valore non valido o una scrittura non
    /// andata (errore, rosso), un valore della scheda incerto (avviso, ambra: la
    /// scheda non ha detto che la scrittura è fallita) o una rilettura in ritardo
    /// (informazione, testo 2).
    pub fn reason(&self) -> Option<(&str, Level)> {
        if let Some(draft) = self.draft {
            return Some((draft.error.as_str(), Level::Bad));
        }
        match self.result {
            Some(RowResult::Failed(text)) => Some((text.as_str(), Level::Bad)),
            Some(RowResult::Uncertain(text)) => Some((text.as_str(), Level::Warn)),
            Some(RowResult::Late(text)) => Some((text.as_str(), Level::Info)),
            None => None,
        }
    }

    /// L'avviso della modifica fuori dall'intervallo dei metadati, se c'è.
    pub fn warning(&self) -> Option<String> {
        self.edit.and_then(|v| range_warning(v, self.meta))
    }

    /// Il parametro non si modifica da qui (`edits::locked`).
    pub fn locked(&self) -> bool {
        locked(&self.p.name, self.meta)
    }

    /// Il testo sotto la riga della tabella: il motivo, poi l'avviso dell'intervallo
    /// o, senza, la nota di un valore che non è nella lista dei metadati. Il
    /// dettaglio mostra la nota sui suoi valori.
    pub fn message(&self) -> Option<(Cow<'_, str>, Level)> {
        match self.reason() {
            Some((text, level)) => Some((Cow::Borrowed(text), level)),
            None => match self.warning() {
                Some(warning) => Some((Cow::Owned(warning), Level::Warn)),
                None => off_list(self.meta, self.value())
                    .then(|| (Cow::Owned(off_list_note(self.value())), Level::Info)),
            },
        }
    }

    /// La riga è rossa: un valore non valido o una scrittura non andata.
    fn red(&self) -> bool {
        self.message().is_some_and(|(_, level)| level == Level::Bad)
    }
}

/// Il tono del testo sotto una riga: informazione in testo 2, avviso in ambra con il
/// triangolo, errore in rosso.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Level {
    Info,
    Warn,
    Bad,
}

impl Level {
    fn color(self, t: &Tokens) -> Color32 {
        match self {
            Level::Info => t.tx2,
            Level::Warn => t.warn,
            Level::Bad => t.bad,
        }
    }
}

/// Un valore come lo scrive la tabella: con l'etichetta dei metadati se il parametro
/// ha una lista di valori ("2 · RTL"), altrimenti il numero.
pub fn choice_text(v: f32, meta: Option<&ParamMeta>) -> String {
    let label = meta.and_then(|m| {
        m.values
            .iter()
            .find(|(k, _)| *k as f32 == v)
            .map(|(_, label)| label)
    });
    match label {
        Some(label) => format!("{} · {label}", it_num(v)),
        None => it_num(v),
    }
}

/// Quello che l'utente ha fatto nella tabella.
#[derive(Debug, Clone, PartialEq)]
pub enum Action {
    Select(String),
    /// Il testo scritto nel campo, da leggere quando il campo lascia il fuoco.
    Commit {
        name: String,
        text: String,
    },
    /// Un valore scelto dal menu o tra i valori suggeriti.
    Choose {
        name: String,
        value: f32,
    },
}

/// Le righe da mostrare: i parametri, come costruire la vista di una riga, la
/// frase al posto delle righe quando non ce ne sono, le larghezze delle colonne e
/// i nomi ("Cosa fa") di tutti i parametri della scheda.
pub struct Rows<'a, 'f> {
    pub list: &'f [&'a Param],
    pub make: &'f dyn Fn(&'a Param) -> RowView<'a>,
    pub empty: &'f str,
    pub widths: Widths,
    pub whats: &'f [String],
}

/// Le larghezze delle colonne fisse, misurate dai contenuti veri più larghi:
/// - Nome: 16 caratteri a larghezza fissa (il nome più lungo che MAVLink porta);
/// - Valore: il controllo più largo e, a sinistra, il numero più largo letto
///   dalla scheda (`WIDEST_BOARD_NUMBER`), barrato;
/// - Unità: l'unità più larga dei metadati (`WIDEST_UNITS`);
/// - Consigliato: il numero consigliato più largo del profilo (l'etichetta della
///   lista sta accanto quando c'è posto, in al più due righe);
/// - Stato: la pastiglia più larga.
///
/// Ogni colonna è larga almeno quanto la sua intestazione.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Widths {
    pub name: f32,
    /// Il posto del valore della scheda barrato.
    pub was: f32,
    pub value: f32,
    pub unit: f32,
    pub rec: f32,
    pub state: f32,
}

impl Widths {
    pub fn measure(ui: &Ui, t: &Tokens, profile: &Profile) -> Widths {
        let painter = ui.painter();
        let width = |text: &str, f: (Face, f32)| {
            fit::whole(painter, text, font(f), Color32::PLACEHOLDER)
                .size()
                .x
        };
        let head = |text: &str| head_galley(ui, t, text).size().x;
        let name = width(&"W".repeat(NAME_CHARS), NAME_FONT).max(head("Nome"));
        let was = width(WIDEST_BOARD_NUMBER, WAS_FONT);
        let value = (was + WAS_GAP + controls::MAX_W).max(head("Valore"));
        let unit = WIDEST_UNITS
            .iter()
            .map(|u| width(u, UNIT_FONT))
            .fold(head("Unità"), f32::max);
        let rec = profile
            .recommended
            .iter()
            .map(|r| width(&it_num(r.value), REC_FONT))
            .fold(head("Consigliato"), f32::max);
        let state = MARKS
            .iter()
            .map(|m| widgets::chip_width(ui, m.look(t).word))
            .fold(head("Stato"), f32::max);
        Widths {
            name: PANEL_PAD + name + PAD,
            was,
            value: PAD + value + PAD,
            unit: PAD + unit + PAD,
            rec: PAD + rec + PAD,
            state: PAD + state + PAD,
        }
    }

    /// Le colonne fisse insieme.
    fn fixed(&self) -> f32 {
        self.name + self.value + self.unit + self.rec + self.state
    }
}

/// La larghezza sotto la quale le colonne non ci stanno più, barra di scorrimento
/// compresa.
pub fn min_width(widths: &Widths) -> f32 {
    widths.fixed() + ScrollStyle::solid().allocated_width()
}

/// Dove stanno le colonne, in x dal bordo sinistro della tabella.
#[derive(Debug, Clone, Copy)]
struct Columns {
    value: f32,
    unit: f32,
    rec: f32,
    state: f32,
    what: Option<f32>,
    width: f32,
    widths: Widths,
}

impl Columns {
    /// Le colonne in una tabella larga `width`: "Cosa fa" con quello che avanza se
    /// ha almeno `WHAT_MIN` per il testo e se `fits` dice che a quella larghezza
    /// ci stanno tutti i nomi; altrimenti quello che avanza va al consigliato.
    fn new(width: f32, widths: Widths, fits: impl Fn(f32) -> bool) -> Columns {
        let rest = (width - widths.fixed()).max(0.0);
        let text = rest - 2.0 * PAD;
        let what = text >= WHAT_MIN && fits(text);
        let rec_w = if what { widths.rec } else { widths.rec + rest };
        let value = widths.name;
        let unit = value + widths.value;
        let rec = unit + widths.unit;
        let state = rec + rec_w;
        Columns {
            value,
            unit,
            rec,
            state,
            what: what.then_some(state + widths.state),
            width,
            widths,
        }
    }

    /// Dove comincia il testo della colonna che parte da `x` e quanto è largo,
    /// fino all'inizio della colonna `next`.
    fn text(x: f32, next: f32) -> (f32, f32) {
        (x + PAD, (next - x - 2.0 * PAD).max(0.0))
    }
}

/// Tutti i nomi `whats` stanno in `WHAT_ROWS` righe larghe `width`, a capo tra
/// parole. Un nome che sta su una riga non si compone a capo.
fn whats_fit(ui: &Ui, whats: &[String], width: f32) -> bool {
    // I nomi non cambiano: la risposta cambia solo con la larghezza o la scala dello
    // schermo, e si tiene nella memoria di egui per non ricomporli tutti a ogni disegno.
    let key = (
        width.to_bits(),
        ui.ctx().pixels_per_point().to_bits(),
        whats.len(),
    );
    let id = eframe::egui::Id::NULL.with("param-whats-fit");
    if let Some((k, fits)) = ui.data(|d| d.get_temp::<((u32, u32, usize), bool)>(id)) {
        if k == key {
            return fits;
        }
    }
    let fits = whats_fit_now(ui, whats, width);
    ui.data_mut(|d| d.insert_temp(id, (key, fits)));
    fits
}

/// `whats_fit` senza la memoria: compone ogni nome.
fn whats_fit_now(ui: &Ui, whats: &[String], width: f32) -> bool {
    let painter = ui.painter();
    whats.iter().all(|w| {
        let one = fit::whole(painter, w, font(WHAT_FONT), Color32::PLACEHOLDER);
        one.size().x <= width
            || fit::wrapped(
                painter,
                w,
                font(WHAT_FONT),
                Color32::PLACEHOLDER,
                width,
                WHAT_ROWS,
            )
            .is_some()
    })
}

/// Quello che le righe raccolgono mentre si disegnano: il campo in cui l'utente
/// scrive, se il suo campo è stato visto con il fuoco, le azioni.
pub struct Input<'e> {
    pub editing: &'e mut Option<(String, String)>,
    pub focus_seen: bool,
    pub actions: Vec<Action>,
}

/// Una riga di testo sotto la riga della tabella, già composta a capo tra parole.
struct Line {
    galley: Arc<Galley>,
    level: Level,
}

/// Le righe sotto la riga di `view`, larga `width`:
/// - il motivo, l'avviso dell'intervallo o la nota "non in elenco" (`message`);
/// - il valore della scheda, quando non ci sta barrato accanto al controllo (o il
///   campo prende tutta la colonna).
///
/// Ognuna va a capo tra parole su quante righe servono e la riga della tabella
/// cresce.
fn lines(ui: &Ui, t: &Tokens, view: &RowView, cols: &Columns, width: f32) -> Vec<Line> {
    let painter = ui.painter();
    let mut texts: Vec<(Cow<str>, Level)> = view.message().into_iter().collect();
    if changed(view) && !was_beside(ui, view, cols) {
        texts.push((
            Cow::Owned(format!("Sulla scheda {}", it_num(view.p.value))),
            Level::Info,
        ));
    }
    texts
        .into_iter()
        .map(|(text, level)| {
            let lead = if level == Level::Warn {
                WARN_ICON + WARN_GAP
            } else {
                0.0
            };
            let galley = fit::paragraph(
                painter,
                &text,
                font(LINE_FONT),
                level.color(t),
                width - lead,
            );
            Line { galley, level }
        })
        .collect()
}

/// La riga ha una modifica o un valore non valido: il valore della scheda si
/// mostra barrato.
fn changed(view: &RowView) -> bool {
    view.edit.is_some() || view.draft.is_some()
}

/// Il valore della scheda sta intero nel suo posto accanto al controllo, e il
/// controllo lascia quel posto (`controls::needs_room`).
fn was_beside(ui: &Ui, view: &RowView, cols: &Columns) -> bool {
    let was = fit::whole(
        ui.painter(),
        &it_num(view.p.value),
        font(WAS_FONT),
        Color32::PLACEHOLDER,
    );
    was.size().x <= cols.widths.was + 0.5 && !controls::needs_room(ui, view)
}

/// La larghezza delle righe sotto una riga larga `width`.
fn lines_width(width: f32) -> f32 {
    width - PANEL_PAD - PAD
}

/// Lo stacco tra due pastiglie della colonna Stato, una sotto l'altra.
const CHIP_GAP: f32 = 4.0;

/// L'altezza della parte alta della riga (nome, controllo, pastiglie): 40 px, più
/// una pastiglia e il suo stacco per ognuna oltre la prima.
fn top_height(view: &RowView) -> f32 {
    let extra = view.marks().len().saturating_sub(1) as f32;
    ROW + extra * (widgets::CHIP_HEIGHT + CHIP_GAP)
}

/// L'altezza di una riga con le sue righe di testo sotto.
fn row_height(view: &RowView, lines: &[Line]) -> f32 {
    let top = top_height(view);
    if lines.is_empty() {
        top
    } else {
        top - LINES_UP + lines.iter().map(|l| l.galley.size().y).sum::<f32>() + LINES_PAD
    }
}

/// La tabella, alta `height` con la sua intestazione. `editing` è il campo in cui
/// l'utente sta scrivendo, con il suo testo.
pub fn table(
    ui: &mut Ui,
    t: &Tokens,
    rows: Rows,
    editing: &mut Option<(String, String)>,
    height: f32,
) -> Vec<Action> {
    let mut input = Input {
        editing,
        focus_seen: false,
        actions: Vec::new(),
    };
    let (head, _) = ui.allocate_exact_size(vec2(ui.available_width(), HEAD_HEIGHT), Sense::hover());
    // La barra di scorrimento ha il suo posto (`theme::apply`): le colonne si misurano
    // dentro.
    let bar = ui.spacing().scroll.allocated_width();
    let cols = Columns::new(head.width() - bar, rows.widths, |w| {
        whats_fit(ui, rows.whats, w)
    });
    header(ui, t, head, cols);
    // Il corpo prende quello che resta, anche meno di una riga: chi chiama decide
    // l'altezza, e la barra di scrittura sotto non deve uscire dal suo posto.
    let body = (height - HEAD_HEIGHT).max(0.0);
    let views: Vec<RowView> = rows.list.iter().map(|p| (rows.make)(p)).collect();
    let width = lines_width(cols.width);
    let heights: Vec<f32> = views
        .iter()
        .map(|v| row_height(v, &lines(ui, t, v, &cols, width)))
        .collect();
    ScrollArea::vertical()
        .id_salt("param-table")
        .auto_shrink([false, false])
        .min_scrolled_height(body)
        .max_height(body)
        .show_viewport_settled(ui, |ui, viewport| {
            let total: f32 = heights.iter().sum();
            ui.set_height(total.max(body));
            if views.is_empty() {
                let area = Rect::from_min_size(ui.max_rect().min, vec2(cols.width, ROW * 2.0));
                let galley = fit::paragraph(
                    ui.painter(),
                    rows.empty,
                    Face::Body.font(13.0),
                    t.tx2,
                    cols.width - 2.0 * PANEL_PAD,
                );
                let at = area.center() - galley.size() / 2.0;
                ui.painter().galley(at, galley, t.tx2);
                return;
            }
            let origin = ui.max_rect().min;
            let mut y = 0.0;
            for (view, h) in views.iter().zip(&heights) {
                if y + h >= viewport.min.y && y <= viewport.max.y {
                    let rect = Rect::from_min_size(origin + vec2(0.0, y), vec2(cols.width, *h));
                    row(ui, t, view, rect, cols, &mut input);
                }
                y += h;
            }
        });
    // Il campo ha perso il fuoco senza dirlo (la riga è uscita dalla vista): vale
    // come se l'utente avesse finito di scrivere.
    if !input.focus_seen {
        if let Some((name, text)) = input.editing.take() {
            input.actions.push(Action::Commit { name, text });
        }
    }
    input.actions
}

fn header(ui: &Ui, t: &Tokens, rect: Rect, cols: Columns) {
    let painter = ui.painter_at(rect);
    let y = rect.center().y;
    let x = |c: f32| rect.left() + c;
    let mut heads: Vec<(&str, f32, bool)> = vec![
        ("Nome", x(0.0) + PANEL_PAD, false),
        ("Valore", x(cols.unit) - PAD, true),
        ("Unità", x(cols.unit) + PAD, false),
        ("Consigliato", x(cols.rec) + PAD, false),
        ("Stato", x(cols.state) + PAD, false),
    ];
    if let Some(what) = cols.what {
        heads.push(("Cosa fa", x(what) + PAD, false));
    }
    for (text, at, right) in heads {
        let galley = head_galley(ui, t, text);
        let left = if right { at - galley.size().x } else { at };
        painter.galley(pos2(left, y - galley.size().y / 2.0), galley, t.tx3);
    }
    painter.hline(
        rect.x_range(),
        rect.bottom() - 0.5,
        Stroke::new(1.0, t.line),
    );
}

/// Un testo già composto e dove va.
struct Cell {
    galley: Arc<Galley>,
    at: Pos2,
}

impl Cell {
    /// Il testo con il suo bordo sinistro in `x`, a metà altezza su `center_y`.
    fn centered(galley: Arc<Galley>, x: f32, center_y: f32) -> Cell {
        let at = pos2(x, center_y - galley.size().y / 2.0);
        Cell { galley, at }
    }

    fn rect(&self) -> Rect {
        Rect::from_min_size(self.at, self.galley.size())
    }
}

fn row(ui: &mut Ui, t: &Tokens, view: &RowView, rect: Rect, cols: Columns, input: &mut Input) {
    let name = view.p.name.as_str();
    let top = Rect::from_min_size(rect.min, vec2(rect.width(), top_height(view)));
    let cy = top.center().y;
    let x = |c: f32| rect.left() + c;
    let painter = ui.painter();

    // Testi delle colonne, composti prima di disegnare.
    let name_cell = Cell::centered(
        fit::whole(painter, name, font(NAME_FONT), t.tx),
        x(PANEL_PAD),
        cy,
    );
    let (ux, _) = Columns::text(x(cols.unit), x(cols.rec));
    let unit = view
        .meta
        .and_then(|m| m.units.as_deref())
        .unwrap_or(MISSING);
    let unit_cell = Cell::centered(fit::whole(painter, unit, font(UNIT_FONT), t.tx2), ux, cy);
    let (rx, rw) = Columns::text(x(cols.rec), x(cols.state));
    let rec_cell = match view.rec {
        Some(r) => {
            let differs = !same_value(r.value, view.value(), view.p.kind);
            let color = if differs { t.tgt } else { t.tx2 };
            // Numero ed etichetta della lista, se ci stanno in due righe; se no il
            // numero, intero: l'etichetta è nel dettaglio.
            let full = choice_text(r.value, view.meta);
            let galley = fit::wrapped(painter, &full, font(REC_FONT), color, rw, REC_ROWS)
                .unwrap_or_else(|| fit::whole(painter, &it_num(r.value), font(REC_FONT), color));
            Cell::centered(galley, rx, cy)
        }
        None => Cell::centered(fit::whole(painter, MISSING, font(REC_FONT), t.tx2), rx, cy),
    };
    let what_cell = cols.what.map(|what| {
        let (wx, ww) = Columns::text(x(what), x(cols.width));
        let text = view
            .meta
            .map(|m| m.display_name.as_str())
            .filter(|s| !s.is_empty())
            .unwrap_or(MISSING);
        let galley = fit::paragraph(painter, text, font(WHAT_FONT), t.tx2, ww);
        Cell::centered(galley, wx, cy)
    });
    let lines = lines(ui, t, view, &cols, lines_width(rect.width()));

    // Il controllo a destra della colonna Valore, il valore della scheda barrato a
    // sinistra quando c'è una modifica e ci sta intero; se no è nelle righe sotto.
    let control = controls::Control::for_row(view);
    // Un numero più largo del campo: il campo prende tutta la colonna Valore. Un campo
    // solo lascia libero il posto del pulsante dei valori suggeriti, così il suo numero
    // finisce alla stessa x di quello di un campo con il pulsante.
    let (control_w, trail) = if controls::needs_room(ui, view) {
        (cols.widths.value - 2.0 * PAD, 0.0)
    } else if control == controls::Control::Field {
        (control.width(), controls::PRESETS_SLOT)
    } else {
        (control.width(), 0.0)
    };
    let control_rect = Rect::from_min_size(
        pos2(
            x(cols.unit) - PAD - trail - control_w,
            cy - fields::FIELD_H / 2.0,
        ),
        vec2(control_w, fields::FIELD_H),
    );
    let was_cell = (changed(view) && was_beside(ui, view, &cols)).then(|| {
        let galley = fit::whole(painter, &it_num(view.p.value), font(WAS_FONT), t.tx3);
        let left = control_rect.left() - WAS_GAP - galley.size().x;
        Cell::centered(galley, left, cy)
    });

    // La riga si sceglie con un clic fuori dal controllo.
    let response = ui.interact(
        rect,
        ui.scope_id().with(("param-row", name)),
        Sense::click(),
    );
    let painter = ui.painter_at(rect);
    if view.red() {
        painter.rect_filled(rect, CornerRadius::ZERO, t.bad.gamma_multiply(0.08));
    }
    if view.selected {
        painter.rect_filled(rect, CornerRadius::ZERO, t.acc_soft);
    } else if response.hovered() {
        painter.rect_filled(rect, CornerRadius::ZERO, t.acc.gamma_multiply(0.06));
    }
    for cell in [Some(&name_cell), Some(&unit_cell), Some(&rec_cell)]
        .into_iter()
        .chain([what_cell.as_ref(), was_cell.as_ref()])
        .flatten()
    {
        painter.galley(cell.at, cell.galley.clone(), t.tx);
    }
    let mut y = top.bottom() - LINES_UP;
    for line in &lines {
        let mut left = x(PANEL_PAD);
        if line.level == Level::Warn {
            // Il triangolo a metà della prima riga del testo.
            let first = line
                .galley
                .rows
                .first()
                .map_or(line.galley.size().y, |r| r.height());
            let icon = Rect::from_center_size(
                pos2(left + WARN_ICON / 2.0, y + first / 2.0),
                vec2(WARN_ICON, WARN_ICON),
            );
            widgets::paint_icon(&painter, icon, Icon::Alert, t.warn);
            left += WARN_ICON + WARN_GAP;
        }
        painter.galley(pos2(left, y), line.galley.clone(), t.tx);
        y += line.galley.size().y;
    }
    if let Some(was) = &was_cell {
        // Il valore della scheda barrato, come nelle bozze.
        let r = was.rect();
        painter.hline(r.x_range(), r.center().y, Stroke::new(1.0, t.tx3));
    }
    // Le pastiglie una sotto l'altra, centrate sulla parte alta della riga.
    let marks = view.marks();
    let step = widgets::CHIP_HEIGHT + CHIP_GAP;
    let first = cy - (marks.len().saturating_sub(1) as f32) * step / 2.0;
    for (i, mark) in marks.into_iter().enumerate() {
        let look = mark.look(t);
        widgets::paint_chip(
            ui,
            &painter,
            pos2(x(cols.state) + PAD, first + i as f32 * step),
            look.color,
            look.icon,
            look.word,
        );
    }
    painter.hline(
        rect.x_range(),
        rect.bottom() - 0.5,
        Stroke::new(1.0, t.line),
    );

    controls::draw(ui, t, view, control, control_rect, input);

    if response.clicked() {
        input.actions.push(Action::Select(name.to_string()));
    }
    // Al passaggio del mouse sul nome, o su "Cosa fa", la descrizione dei metadati:
    // un aiuto in più, la stessa che il dettaglio mostra per intero.
    if let (Some(pointer), Some(meta)) = (response.hover_pos(), view.meta) {
        let on_name = pointer.x < x(cols.value) && pointer.y < top.bottom();
        let on_what = cols
            .what
            .is_some_and(|what| pointer.x >= x(what) && pointer.y < top.bottom());
        if (on_name || on_what) && !meta.description.is_empty() {
            let mut tip = name.to_string();
            if !meta.display_name.is_empty() {
                tip += &format!("\n{}", meta.display_name);
            }
            tip += &format!("\n\n{}", meta.description);
            widgets::tip_at_pointer(response, tip);
        }
    }
}

#[cfg(test)]
mod tests {
    use mavlink::dialects::ardupilotmega::MavParamType;

    use super::*;

    fn presets() -> ParamMeta {
        ParamMeta {
            values: vec![
                (0.05, "Very Crisp".to_string()),
                (0.15, "Medium".to_string()),
            ],
            ..ParamMeta::default()
        }
    }

    #[test]
    fn a_value_outside_the_list_is_shown_as_itself_with_a_note() {
        let meta = presets();
        assert!(off_list(Some(&meta), 0.0));
        assert!(!off_list(Some(&meta), 0.15));
        assert!(!off_list(None, 0.0));
        assert!(!off_list(Some(&ParamMeta::default()), 0.0));
        assert_eq!(choice_text(0.0, Some(&meta)), "0");
        assert_eq!(choice_text(0.15, Some(&meta)), "0,15 · Medium");
        // Il confronto è esatto: l'f32 accanto a 0,15 non è la voce "Medium".
        let near = f32::from_bits(0.15_f32.to_bits() + 1);
        assert!(off_list(Some(&meta), near));
        assert!(!choice_text(near, Some(&meta)).contains("Medium"));
        let p = Param {
            name: "ACRO_RP_RATE_TC".to_string(),
            value: 0.0,
            kind: MavParamType::MAV_PARAM_TYPE_REAL32,
            index: 0,
        };
        let row = RowView {
            p: &p,
            meta: Some(&meta),
            rec: None,
            edit: None,
            draft: None,
            writing: false,
            result: None,
            selected: false,
        };
        let (text, level) = row.message().unwrap();
        assert_eq!(text, "0 · non in elenco");
        assert_eq!(level, Level::Info);
        // La nota non è un motivo: il dettaglio la mostra già sui suoi valori.
        assert!(row.reason().is_none());
        // Un valore della lista non ha la nota; un esito la precede.
        let listed = RowView {
            edit: Some(0.15),
            ..row
        };
        assert!(listed.message().is_none());
        let failed = RowResult::Failed("Nessuna risposta dalla scheda".to_string());
        let with_result = RowView {
            result: Some(&failed),
            ..listed
        };
        assert_eq!(
            with_result.message().unwrap(),
            (Cow::Borrowed("Nessuna risposta dalla scheda"), Level::Bad)
        );
        assert_eq!(
            with_result.reason(),
            Some(("Nessuna risposta dalla scheda", Level::Bad))
        );
        // Un valore incerto è un avviso in ambra, non una riga rossa.
        let uncertain = RowResult::Uncertain("Valore incerto".to_string());
        let with_doubt = RowView {
            result: Some(&uncertain),
            ..listed
        };
        assert_eq!(
            with_doubt.message().unwrap(),
            (Cow::Borrowed("Valore incerto"), Level::Warn)
        );
        assert_ne!(with_doubt.mark(), Some(Mark::Failed));
    }

    #[test]
    fn an_edit_outside_the_metadata_range_has_an_amber_warning_under_the_row() {
        let meta = ParamMeta {
            range: Some((50.0, 490.0)),
            ..ParamMeta::default()
        };
        let p = Param {
            name: "RC_SPEED".to_string(),
            value: 490.0,
            kind: MavParamType::MAV_PARAM_TYPE_INT16,
            index: 0,
        };
        let row = RowView {
            p: &p,
            meta: Some(&meta),
            rec: None,
            edit: Some(1600.0),
            draft: None,
            writing: false,
            result: None,
            selected: false,
        };
        let (text, level) = row.message().unwrap();
        assert_eq!(
            text,
            "Fuori dall'intervallo dei metadati, da 50 a 490: si può scrivere"
        );
        assert_eq!(level, Level::Warn);
        assert!(!row.red());
        // Un esito non andato viene prima dell'avviso.
        let failed = RowResult::Failed("Nessuna risposta dalla scheda".to_string());
        let with_result = RowView {
            result: Some(&failed),
            ..row
        };
        assert_eq!(with_result.message().unwrap().1, Level::Bad);
        // Il valore della scheda fuori dall'intervallo, senza modifica, non ha avviso.
        let outside = Param {
            value: 1600.0,
            ..p.clone()
        };
        let board = RowView {
            p: &outside,
            edit: None,
            result: None,
            ..with_result
        };
        assert!(board.message().is_none());
    }

    #[test]
    fn the_status_chip_uses_the_shared_table_look_and_a_lock_for_locked_rows() {
        let t = crate::theme::tokens(crate::theme::ThemeKind::Dark);
        let same = |m: Mark, v: Verdict| {
            let (a, b) = (m.look(&t), v.look(&t));
            assert_eq!(
                (a.icon, a.color, a.word),
                (b.icon, b.color, b.word),
                "{m:?}"
            );
        };
        same(Mark::ToWrite, Verdict::Set("Da scrivere"));
        same(Mark::Differs, Verdict::Warn("Diverso"));
        same(Mark::Failed, Verdict::Bad("Non scritto"));
        for (m, word) in [
            (Mark::Protected, "Protetto"),
            (Mark::ReadOnly, "Sola lettura"),
            (Mark::Volatile, "Volatile"),
        ] {
            let look = m.look(&t);
            assert_eq!(
                (look.icon, look.color, look.word),
                (Icon::Lock, t.off, word)
            );
        }
        // Il segno di una riga di sola lettura o volatile viene dai metadati.
        let meta = gc_core::params::meta::MetaDb::embedded();
        let p = Param {
            name: "STAT_BOOTCNT".to_string(),
            value: 3.0,
            kind: MavParamType::MAV_PARAM_TYPE_INT16,
            index: 0,
        };
        let row = |name: &str| RowView {
            p: &p,
            meta: meta.get(name),
            rec: None,
            edit: None,
            draft: None,
            writing: false,
            result: None,
            selected: false,
        };
        assert_eq!(row("STAT_BOOTCNT").mark(), Some(Mark::ReadOnly));
        assert_eq!(row("BARO1_GND_PRESS").mark(), Some(Mark::ReadOnly));
        assert_eq!(row("BARO_FIELD_ELV").mark(), Some(Mark::Volatile));
        assert_eq!(row("BATT_CAPACITY").mark(), None);
        // FORMAT_VERSION è protetto per nome: i metadati non lo bloccano.
        let format = Param {
            name: "FORMAT_VERSION".to_string(),
            value: 120.0,
            ..p.clone()
        };
        let row = RowView {
            p: &format,
            meta: meta.get("FORMAT_VERSION"),
            ..row("FORMAT_VERSION")
        };
        assert!(row.locked());
        assert_eq!(row.mark(), Some(Mark::Protected));
    }

    #[test]
    fn the_what_fit_is_kept_per_width_and_matches_a_fresh_layout() {
        let ctx = eframe::egui::Context::default();
        crate::theme::install_fonts(&ctx);
        let whats = gc_core::params::meta::MetaDb::embedded().display_names();
        // Il primo passo applica i caratteri, il secondo misura.
        for _ in 0..2 {
            let mut output = ctx.run_ui(Default::default(), |ui| {
                for width in [200.0, 600.0, 200.0, 900.0, 600.0] {
                    assert_eq!(
                        whats_fit(ui, whats, width),
                        whats_fit_now(ui, whats, width),
                        "{width}"
                    );
                }
            });
            output.textures_delta.clear();
        }
    }

    #[test]
    fn a_locked_row_keeps_every_word_that_applies() {
        let meta = gc_core::params::meta::MetaDb::embedded();
        let profile = gc_core::profile::Profile::embedded();
        let rec = profile.recommended.first().expect("un consigliato");
        let p = Param {
            name: "X".to_string(),
            value: rec.value + 1.0,
            kind: MavParamType::MAV_PARAM_TYPE_REAL32,
            index: 0,
        };
        let row = |name: &str, rec| RowView {
            p: &p,
            meta: meta.get(name),
            rec,
            edit: None,
            draft: None,
            writing: false,
            result: None,
            selected: false,
        };
        // Di sola lettura e volatile: le due parole.
        assert_eq!(
            row("BARO1_GND_PRESS", None).marks(),
            [Mark::ReadOnly, Mark::Volatile]
        );
        // Bloccato e diverso dal consigliato: anche "Diverso", come nel filtro.
        assert_eq!(
            row("STAT_BOOTCNT", Some(rec)).marks(),
            [Mark::ReadOnly, Mark::Differs]
        );
        assert_eq!(
            row("BARO_FIELD_ELV", Some(rec)).marks(),
            [Mark::Volatile, Mark::Differs]
        );
        // Uguale al consigliato: solo il lucchetto. Un parametro normale: una sola.
        let same = Param {
            value: rec.value,
            ..p.clone()
        };
        let equal = RowView {
            p: &same,
            ..row("STAT_BOOTCNT", Some(rec))
        };
        assert_eq!(equal.marks(), [Mark::ReadOnly]);
        assert_eq!(row("BATT_CAPACITY", Some(rec)).marks(), [Mark::Differs]);
        // La riga cresce di una pastiglia per ognuna oltre la prima.
        assert_eq!(top_height(&row("STAT_BOOTCNT", None)), ROW);
        assert_eq!(
            top_height(&row("BARO1_GND_PRESS", Some(rec))),
            ROW + 2.0 * (widgets::CHIP_HEIGHT + CHIP_GAP)
        );
    }
}
