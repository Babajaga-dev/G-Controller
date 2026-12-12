//! Pezzi di interfaccia comuni: icone a linea, pannello e pastiglia di stato, voce
//! di navigazione (larga e stretta), pill, selettore a segmenti, etichette in
//! maiuscolo.

use std::sync::Arc;

use eframe::egui::{
    self,
    text::{LayoutJob, TextFormat},
    vec2, Align, Align2, Color32, CornerRadius, FontId, Frame, Galley, Layout, Margin, Painter,
    Pos2, Rect, Response, RichText, Sense, Shape, Stroke, StrokeKind, TextStyle, TextWrapMode, Ui,
    UiBuilder, Vec2, WidgetText,
};
use gc_core::checks::PieceStatus;
use gc_core::vehicle::SensorState;

use crate::theme::{Face, Tokens};

/// Icone a linea su una griglia di 24 unità, come nelle bozze.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Icon {
    Overview,
    Chip,
    Params,
    Check,
    Cross,
    Half,
    Dash,
    Alert,
    Lock,
    Battery,
    Gps,
    /// Interruttore a leva, come quello dei modi sul radiocomando: il modo di volo,
    /// quando la pill non ha posto per la parola.
    Mode,
    Moon,
    Sun,
    Search,
    File,
    /// Freccia verso l'alto su un vassoio: scrivere sulla scheda, salvare.
    Upload,
    /// Freccia verso il basso su un vassoio: caricare da un file.
    Download,
    /// Quadrato pieno: fermare i motori (STOP).
    Stop,
    /// Un impulso PWM (onda quadra): un'uscita comandata. Dice «segnale», non
    /// «gira»: un'uscita comandata non è un motore che gira.
    Pulse,
    /// Freccia circolare: rifare un passo o riavviare.
    Restart,
    /// Cerchio con il centro: il sensore che il firmware usa (barometro primario).
    Primary,
    /// Cerchio vuoto: l'altro sensore dello stesso tipo (barometro secondario).
    Secondary,
    /// Fumetto con due righe: i messaggi della scheda.
    Messages,
    /// Cerchio con la "i": un messaggio che informa, senza un problema.
    Info,
    /// Ingranaggio: le impostazioni del programma.
    Settings,
    /// Occhio: mostra il testo nascosto di un campo.
    Eye,
    /// Occhio barrato: nasconde di nuovo il testo di un campo.
    EyeOff,
    /// Il quadricottero visto dall'alto: la schermata di volo.
    Flight,
    /// L'orologio: in attesa (del drone, dopo l'apertura del collegamento).
    Clock,
    /// La casetta: il punto di casa.
    Home,
    /// La telecamera: il video dell'HUD.
    Video,
    /// Due fogli uno sopra l'altro: i livelli della mappa.
    Layers,
    /// Più: ingrandire.
    Plus,
    /// Meno: rimpicciolire.
    Minus,
    /// Mirino con il centro: centrare la mappa sul drone.
    Center,
}

/// Il contorno dell'occhio di `Eye` ed `EyeOff`.
const EYE: &[(f32, f32)] = &[
    (2.0, 12.0),
    (7.0, 7.0),
    (12.0, 5.5),
    (17.0, 7.0),
    (22.0, 12.0),
    (17.0, 17.0),
    (12.0, 18.5),
    (7.0, 17.0),
];

/// Un tratto di un'icona, in coordinate della griglia da 24.
enum Part {
    Line(&'static [(f32, f32)]),
    Closed(&'static [(f32, f32)]),
    Circle(f32, f32, f32),
    /// Angoli in gradi, con l'asse y verso il basso.
    Arc(f32, f32, f32, f32, f32),
    HalfDisc(f32, f32, f32),
    /// Poligono convesso pieno.
    Filled(&'static [(f32, f32)]),
}

impl Icon {
    fn parts(self) -> Vec<Part> {
        use Part::*;
        match self {
            Icon::Overview => vec![Line(&[
                (4.0, 12.0),
                (7.0, 12.0),
                (9.0, 6.0),
                (13.0, 18.0),
                (15.0, 12.0),
                (20.0, 12.0),
            ])],
            Icon::Chip => vec![
                Closed(&[(6.0, 6.0), (18.0, 6.0), (18.0, 18.0), (6.0, 18.0)]),
                Line(&[(9.0, 3.0), (9.0, 6.0)]),
                Line(&[(12.0, 3.0), (12.0, 6.0)]),
                Line(&[(15.0, 3.0), (15.0, 6.0)]),
                Line(&[(9.0, 18.0), (9.0, 21.0)]),
                Line(&[(12.0, 18.0), (12.0, 21.0)]),
                Line(&[(15.0, 18.0), (15.0, 21.0)]),
                Line(&[(3.0, 9.0), (6.0, 9.0)]),
                Line(&[(3.0, 12.0), (6.0, 12.0)]),
                Line(&[(3.0, 15.0), (6.0, 15.0)]),
                Line(&[(18.0, 9.0), (21.0, 9.0)]),
                Line(&[(18.0, 12.0), (21.0, 12.0)]),
                Line(&[(18.0, 15.0), (21.0, 15.0)]),
            ],
            Icon::Params => vec![
                Line(&[(4.0, 6.0), (14.0, 6.0)]),
                Line(&[(18.0, 6.0), (20.0, 6.0)]),
                Line(&[(4.0, 12.0), (8.0, 12.0)]),
                Line(&[(12.0, 12.0), (20.0, 12.0)]),
                Line(&[(4.0, 18.0), (16.0, 18.0)]),
                Circle(16.0, 6.0, 2.0),
                Circle(10.0, 12.0, 2.0),
                Circle(18.0, 18.0, 2.0),
            ],
            Icon::Check => vec![Line(&[(5.0, 12.5), (9.5, 17.0), (19.0, 7.0)])],
            Icon::Cross => vec![
                Line(&[(6.0, 6.0), (18.0, 18.0)]),
                Line(&[(18.0, 6.0), (6.0, 18.0)]),
            ],
            Icon::Half => vec![Circle(12.0, 12.0, 8.0), HalfDisc(12.0, 12.0, 8.0)],
            Icon::Dash => vec![Line(&[(6.0, 12.0), (18.0, 12.0)])],
            Icon::Alert => vec![
                Closed(&[(12.0, 3.0), (22.0, 21.0), (2.0, 21.0)]),
                Line(&[(12.0, 10.0), (12.0, 15.0)]),
                Line(&[(12.0, 18.0), (12.0, 18.2)]),
            ],
            Icon::Lock => vec![
                Closed(&[(5.0, 11.0), (19.0, 11.0), (19.0, 21.0), (5.0, 21.0)]),
                Line(&[(8.0, 11.0), (8.0, 8.0)]),
                Arc(12.0, 8.0, 4.0, 180.0, 360.0),
                Line(&[(16.0, 8.0), (16.0, 11.0)]),
            ],
            Icon::Battery => vec![
                Closed(&[(3.0, 7.0), (19.0, 7.0), (19.0, 17.0), (3.0, 17.0)]),
                Line(&[(21.0, 10.0), (21.0, 14.0)]),
                Line(&[(7.0, 10.0), (7.0, 14.0)]),
                Line(&[(11.0, 10.0), (11.0, 14.0)]),
            ],
            Icon::Gps => vec![
                Circle(12.0, 12.0, 3.0),
                Circle(12.0, 12.0, 8.0),
                Line(&[(12.0, 1.0), (12.0, 4.0)]),
                Line(&[(12.0, 20.0), (12.0, 23.0)]),
                Line(&[(1.0, 12.0), (4.0, 12.0)]),
                Line(&[(20.0, 12.0), (23.0, 12.0)]),
            ],
            Icon::Mode => vec![
                Closed(&[(5.0, 14.0), (19.0, 14.0), (19.0, 21.0), (5.0, 21.0)]),
                Line(&[(12.0, 14.0), (16.0, 6.0)]),
                Circle(16.8, 4.6, 2.2),
            ],
            Icon::Moon => vec![
                Arc(12.0, 12.0, 8.4, 253.0, 377.0),
                Arc(16.0, 8.0, 7.6, 58.4, 211.6),
            ],
            Icon::Sun => vec![
                Circle(12.0, 12.0, 4.0),
                Line(&[(12.0, 2.0), (12.0, 4.0)]),
                Line(&[(12.0, 20.0), (12.0, 22.0)]),
                Line(&[(2.0, 12.0), (4.0, 12.0)]),
                Line(&[(20.0, 12.0), (22.0, 12.0)]),
                Line(&[(5.0, 5.0), (6.5, 6.5)]),
                Line(&[(17.5, 17.5), (19.0, 19.0)]),
                Line(&[(5.0, 19.0), (6.5, 17.5)]),
                Line(&[(17.5, 6.5), (19.0, 5.0)]),
            ],
            Icon::Search => vec![Circle(11.0, 11.0, 6.0), Line(&[(20.0, 20.0), (15.5, 15.5)])],
            Icon::File => vec![
                Closed(&[
                    (6.0, 3.0),
                    (14.0, 3.0),
                    (18.0, 7.0),
                    (18.0, 21.0),
                    (6.0, 21.0),
                ]),
                Line(&[(14.0, 3.0), (14.0, 7.0), (18.0, 7.0)]),
                Line(&[(9.0, 13.0), (15.0, 13.0)]),
                Line(&[(9.0, 17.0), (15.0, 17.0)]),
            ],
            Icon::Upload => vec![
                Line(&[(12.0, 16.0), (12.0, 4.0)]),
                Line(&[(7.0, 9.0), (12.0, 4.0), (17.0, 9.0)]),
                Line(&[(5.0, 20.0), (19.0, 20.0)]),
            ],
            Icon::Primary => vec![Circle(12.0, 12.0, 8.0), Circle(12.0, 12.0, 3.0)],
            Icon::Secondary => vec![Circle(12.0, 12.0, 8.0)],
            Icon::Download => vec![
                Line(&[(12.0, 4.0), (12.0, 16.0)]),
                Line(&[(7.0, 11.0), (12.0, 16.0), (17.0, 11.0)]),
                Line(&[(5.0, 20.0), (19.0, 20.0)]),
            ],
            Icon::Stop => vec![Filled(&[
                (6.0, 6.0),
                (18.0, 6.0),
                (18.0, 18.0),
                (6.0, 18.0),
            ])],
            // Una spezzata aperta: basso, salita, alto, discesa, basso.
            Icon::Pulse => vec![Line(&[
                (3.0, 17.0),
                (8.0, 17.0),
                (8.0, 7.0),
                (16.0, 7.0),
                (16.0, 17.0),
                (21.0, 17.0),
            ])],
            // Arco da destra in senso orario fino in alto a destra; la punta sta
            // alla fine dell'arco (300°) e guarda nel verso della rotazione.
            Icon::Restart => vec![
                Arc(12.0, 12.0, 7.0, 0.0, 300.0),
                Line(&[(13.5, 1.3), (15.5, 5.9), (10.5, 6.5)]),
            ],
            Icon::Messages => vec![
                Closed(&[
                    (4.0, 5.0),
                    (20.0, 5.0),
                    (20.0, 16.0),
                    (11.0, 16.0),
                    (7.0, 20.0),
                    (7.0, 16.0),
                    (4.0, 16.0),
                ]),
                Line(&[(8.0, 9.0), (16.0, 9.0)]),
                Line(&[(8.0, 12.5), (13.0, 12.5)]),
            ],
            Icon::Info => vec![
                Circle(12.0, 12.0, 9.0),
                Line(&[(12.0, 11.0), (12.0, 16.5)]),
                Line(&[(12.0, 7.6), (12.0, 7.8)]),
            ],
            Icon::Settings => vec![
                Circle(12.0, 12.0, 3.0),
                Circle(12.0, 12.0, 7.0),
                Line(&[(12.0, 2.0), (12.0, 5.0)]),
                Line(&[(12.0, 19.0), (12.0, 22.0)]),
                Line(&[(2.0, 12.0), (5.0, 12.0)]),
                Line(&[(19.0, 12.0), (22.0, 12.0)]),
                Line(&[(4.9, 4.9), (7.0, 7.0)]),
                Line(&[(17.0, 17.0), (19.1, 19.1)]),
                Line(&[(4.9, 19.1), (7.0, 17.0)]),
                Line(&[(17.0, 7.0), (19.1, 4.9)]),
            ],
            Icon::Eye => vec![Closed(EYE), Circle(12.0, 12.0, 3.0)],
            Icon::EyeOff => vec![
                Closed(EYE),
                Circle(12.0, 12.0, 3.0),
                Line(&[(4.0, 4.0), (20.0, 20.0)]),
            ],
            Icon::Flight => vec![
                Circle(5.0, 5.0, 3.0),
                Circle(19.0, 5.0, 3.0),
                Circle(5.0, 19.0, 3.0),
                Circle(19.0, 19.0, 3.0),
                Line(&[(7.2, 7.2), (16.8, 16.8)]),
                Line(&[(16.8, 7.2), (7.2, 16.8)]),
                Closed(&[(9.5, 9.5), (14.5, 9.5), (14.5, 14.5), (9.5, 14.5)]),
            ],
            Icon::Clock => vec![
                Circle(12.0, 12.0, 9.0),
                Line(&[(12.0, 7.0), (12.0, 12.0), (15.5, 14.5)]),
            ],
            Icon::Home => vec![
                Closed(&[
                    (4.0, 11.0),
                    (12.0, 4.0),
                    (20.0, 11.0),
                    (20.0, 20.0),
                    (4.0, 20.0),
                ]),
                Line(&[(10.0, 20.0), (10.0, 15.0), (14.0, 15.0), (14.0, 20.0)]),
            ],
            Icon::Video => vec![
                Closed(&[(3.0, 6.0), (16.0, 6.0), (16.0, 18.0), (3.0, 18.0)]),
                Line(&[(16.0, 10.0), (21.0, 7.0), (21.0, 17.0), (16.0, 14.0)]),
            ],
            Icon::Layers => vec![
                Closed(&[(12.0, 4.0), (21.0, 9.0), (12.0, 14.0), (3.0, 9.0)]),
                Line(&[(3.0, 13.5), (12.0, 18.5), (21.0, 13.5)]),
            ],
            Icon::Plus => vec![
                Line(&[(12.0, 5.0), (12.0, 19.0)]),
                Line(&[(5.0, 12.0), (19.0, 12.0)]),
            ],
            Icon::Minus => vec![Line(&[(5.0, 12.0), (19.0, 12.0)])],
            Icon::Center => vec![
                Circle(12.0, 12.0, 7.0),
                Circle(12.0, 12.0, 1.5),
                Line(&[(12.0, 2.0), (12.0, 8.0)]),
                Line(&[(12.0, 16.0), (12.0, 22.0)]),
                Line(&[(2.0, 12.0), (8.0, 12.0)]),
                Line(&[(16.0, 12.0), (22.0, 12.0)]),
            ],
        }
    }
}

fn arc_points(cx: f32, cy: f32, r: f32, from: f32, to: f32) -> Vec<(f32, f32)> {
    let steps = ((to - from).abs() / 12.0).ceil().max(1.0) as usize;
    (0..=steps)
        .map(|i| {
            let a = (from + (to - from) * i as f32 / steps as f32).to_radians();
            (cx + r * a.cos(), cy + r * a.sin())
        })
        .collect()
}

/// Disegna l'icona dentro `rect` (quadrato).
pub fn paint_icon(painter: &Painter, rect: Rect, icon: Icon, color: Color32) {
    let scale = rect.width() / 24.0;
    let stroke = Stroke::new((1.6 * scale).max(1.2), color);
    let map = |&(x, y): &(f32, f32)| rect.min + Vec2::new(x * scale, y * scale);
    for part in icon.parts() {
        match part {
            Part::Line(points) => {
                painter.add(Shape::line(points.iter().map(map).collect(), stroke));
            }
            Part::Closed(points) => {
                painter.add(Shape::closed_line(points.iter().map(map).collect(), stroke));
            }
            Part::Circle(cx, cy, r) => {
                painter.circle_stroke(map(&(cx, cy)), r * scale, stroke);
            }
            Part::Arc(cx, cy, r, from, to) => {
                let points = arc_points(cx, cy, r, from, to);
                painter.add(Shape::line(points.iter().map(map).collect(), stroke));
            }
            Part::HalfDisc(cx, cy, r) => {
                let points = arc_points(cx, cy, r, -90.0, 90.0);
                painter.add(Shape::convex_polygon(
                    points.iter().map(map).collect(),
                    color,
                    Stroke::NONE,
                ));
            }
            Part::Filled(points) => {
                painter.add(Shape::convex_polygon(
                    points.iter().map(map).collect(),
                    color,
                    Stroke::NONE,
                ));
            }
        }
    }
}

/// L'icona da 14 px dentro un pulsante, sempre in `color` (anche spento: il colore lo
/// dà chi chiama, di solito quello del testo).
pub fn icon_atom(icon: Icon, color: Color32) -> egui::Atom<'static> {
    egui::Atom::paint(Vec2::splat(14.0), move |ui: &Ui, args| {
        paint_icon(ui.painter(), args.rect, icon, color);
    })
}

/// Un'icona come widget (non cliccabile).
pub fn icon(ui: &mut Ui, icon: Icon, size: f32, color: Color32) -> Response {
    let (rect, response) = ui.allocate_exact_size(Vec2::splat(size), Sense::hover());
    paint_icon(ui.painter(), rect, icon, color);
    response
}

/// Spazio tra i pannelli e tra le colonne (DESIGN.md, Layout).
pub const PANEL_GAP: f32 = 18.0;
/// Margine interno dei pannelli, ai lati, in punti interi (DESIGN.md, Cards / Containers).
const PANEL_MARGIN: i8 = 16;
/// Lo stesso margine come misura, per chi disegna a mano dentro un pannello.
pub const PANEL_PAD: f32 = PANEL_MARGIN as f32;
/// Altezza di una pastiglia di stato (DESIGN.md, Chips).
pub const CHIP_HEIGHT: f32 = 22.0;
const CHIP_ICON: f32 = 14.0;
/// Margine della pastiglia ai lati e distanza tra l'icona e la parola.
const CHIP_PAD: f32 = 8.0;
const CHIP_SPACE: f32 = 5.0;

/// Come un pezzo della configurazione o un sensore si presenta: icona, colore e parola.
pub struct StatusLook {
    pub icon: Icon,
    pub color: Color32,
    pub word: &'static str,
}

pub fn status_look(t: &Tokens, s: PieceStatus) -> StatusLook {
    let (icon, color, word) = match s {
        PieceStatus::Done => (Icon::Check, t.ok, "Fatto"),
        PieceStatus::Partial => (Icon::Half, t.warn, "Da completare"),
        PieceStatus::Todo => (Icon::Cross, t.bad, "Da fare"),
        PieceStatus::Blocked => (Icon::Dash, t.off, "Bloccato"),
        PieceStatus::AfterFlight => (Icon::Dash, t.off, "Dopo il primo volo"),
        PieceStatus::Unknown => (Icon::Dash, t.off, "Non letto"),
        PieceStatus::InDoubt => (Icon::Alert, t.warn, "In dubbio"),
    };
    StatusLook { icon, color, word }
}

/// La frase per una scheda collegata che non ha ancora mandato testi: piè di pagina
/// e pagina Messaggi.
pub const NO_MESSAGES: &str = "Nessun messaggio dalla scheda";

/// Tutte le gravità che `severity_look` distingue (le otto di MAVLink e una oltre),
/// per dimensionare una colonna dalla parola più larga.
pub const SEVERITIES: [u8; 9] = [0, 1, 2, 3, 4, 5, 6, 7, 8];

/// La parola di una gravità di STATUSTEXT (`MAV_SEVERITY`, da 0 a 7); l'unico posto
/// dove è scritta. Un numero oltre il 7 non è di MAVLink: si dice che non si conosce.
pub fn severity_word(severity: u8) -> &'static str {
    match severity {
        0 => "Emergenza",
        1 => "Allarme",
        2 => "Critico",
        3 => "Errore",
        4 => "Avviso",
        5 => "Nota",
        6 => "Informazione",
        7 => "Debug",
        _ => "Sconosciuta",
    }
}

/// Come si presenta una gravità di STATUSTEXT: da 0 a 3 in rosso e 4 in ambra, con
/// il triangolo (`alert`: il piè di pagina mostra l'icona solo per queste); dalla 5
/// alla 7 neutre in testo 2, con la "i"; una sconosciuta con il trattino in testo 3.
pub struct SeverityLook {
    pub icon: Icon,
    pub color: Color32,
    pub word: &'static str,
    pub alert: bool,
}

pub fn severity_look(t: &Tokens, severity: u8) -> SeverityLook {
    let (icon, color, alert) = match severity {
        0..=3 => (Icon::Alert, t.bad, true),
        4 => (Icon::Alert, t.warn, true),
        5..=7 => (Icon::Info, t.tx2, false),
        _ => (Icon::Dash, t.tx3, false),
    };
    SeverityLook {
        icon,
        color,
        word: severity_word(severity),
        alert,
    }
}

/// Tutti gli stati di salute di un sensore, per dimensionare le colonne dalla parola
/// più larga. Il test `every_sensor_state_is_listed` non compila se `SensorState`
/// ottiene una variante che qui manca.
pub const SENSOR_STATES: [SensorState; 5] = [
    SensorState::Healthy,
    SensorState::Unhealthy,
    SensorState::Disabled,
    SensorState::NotPresent,
    SensorState::Unknown,
];

/// La parola di un sensore in un certo stato; l'unico posto dove è scritta.
pub fn sensor_word(state: SensorState) -> &'static str {
    match state {
        SensorState::Healthy => "Sano",
        SensorState::Unhealthy => "Non sano",
        SensorState::Disabled => "Disattivato",
        SensorState::NotPresent => "Non presente",
        SensorState::Unknown => "Non noto",
    }
}

/// Come si presenta la salute di un sensore: sano in verde, non sano in rosso,
/// spento, assente o ancora ignoto in grigio neutro.
pub fn sensor_look(t: &Tokens, state: SensorState) -> StatusLook {
    let (icon, color) = match state {
        SensorState::Healthy => (Icon::Check, t.ok),
        SensorState::Unhealthy => (Icon::Cross, t.bad),
        SensorState::Disabled | SensorState::NotPresent | SensorState::Unknown => {
            (Icon::Dash, t.off)
        }
    };
    StatusLook {
        icon,
        color,
        word: sensor_word(state),
    }
}

/// La larghezza della più larga tra le parole di stato di un sensore, scritte con
/// `face` a `size`: una colonna di questa larghezza non taglia nessuna parola.
pub fn widest_sensor_word(ui: &Ui, face: Face, size: f32) -> f32 {
    SENSOR_STATES
        .iter()
        .map(|state| {
            let word = sensor_word(*state).to_string();
            let galley = ui
                .painter()
                .layout_no_wrap(word, face.font(size), Color32::WHITE);
            galley.size().x
        })
        .fold(0.0, f32::max)
}

/// Pannello: fondo `panel`, filetto da 1 px, angoli da 8 px, senza margine interno;
/// le righe stanno a tutta larghezza e si separano con filetti.
pub fn panel<R>(ui: &mut Ui, t: &Tokens, add: impl FnOnce(&mut Ui) -> R) -> R {
    Frame::new()
        .fill(t.panel)
        .stroke(Stroke::new(1.0, t.line))
        .corner_radius(CornerRadius::same(8))
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.spacing_mut().item_spacing.y = 0.0;
            add(ui)
        })
        .inner
}

/// Spazio tra il titolo e la nota di un'intestazione sulla stessa riga.
const HEADER_GAP: f32 = 10.0;

/// Intestazione di un pannello: titolo, nota in testo 2 e, a destra, quello che
/// aggiunge `right`. Prima la parte a destra, poi titolo e nota nello spazio che
/// resta, così la nota non finisce mai sotto i controlli. Nessun testo si accorcia:
/// se la nota non ci sta intera accanto al titolo va sotto il titolo e, se serve, a
/// capo (anche il titolo va a capo, se da solo non ci sta).
pub fn panel_header(ui: &mut Ui, t: &Tokens, title: &str, note: &str, right: impl FnOnce(&mut Ui)) {
    Frame::new()
        .inner_margin(Margin {
            left: PANEL_MARGIN,
            right: PANEL_MARGIN,
            top: 14,
            bottom: 10,
        })
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = HEADER_GAP;
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    right(ui);
                    ui.with_layout(Layout::left_to_right(Align::Center), |ui| {
                        let title_text = RichText::new(title)
                            .font(Face::Semibold.font(15.5))
                            .color(t.tx);
                        let note_text =
                            RichText::new(note).font(Face::Body.font(12.5)).color(t.tx2);
                        let width = |text: &str, font: FontId| {
                            ui.painter()
                                .layout_no_wrap(text.to_string(), font, Color32::WHITE)
                                .size()
                                .x
                        };
                        let one_row = width(title, Face::Semibold.font(15.5))
                            + HEADER_GAP
                            + width(note, Face::Body.font(12.5));
                        if note.is_empty() || one_row <= ui.available_width() {
                            ui.add(egui::Label::new(title_text).extend());
                            if !note.is_empty() {
                                ui.add(egui::Label::new(note_text).extend());
                            }
                        } else {
                            ui.vertical(|ui| {
                                ui.spacing_mut().item_spacing.y = 2.0;
                                ui.add(egui::Label::new(title_text).wrap());
                                ui.add(egui::Label::new(note_text).wrap());
                            });
                        }
                    });
                });
            });
        });
}

/// Un avviso a tutta larghezza: icona e testo nel tono `tone` (con la parola, mai il
/// solo colore), il testo che va a capo e, con `closable`, il pulsante "Chiudi" a
/// destra. Restituisce `true` quando si preme "Chiudi".
pub fn notice(
    ui: &mut Ui,
    t: &Tokens,
    tone: Color32,
    glyph: Icon,
    text: &str,
    closable: bool,
) -> bool {
    notice_with(ui, t, tone, glyph, text, closable.then_some("Chiudi"))
}

/// Come `notice`, con il pulsante a destra che dice `action` (se c'è).
/// Restituisce `true` quando lo si preme.
pub fn notice_with(
    ui: &mut Ui,
    t: &Tokens,
    tone: Color32,
    glyph: Icon,
    text: &str,
    action: Option<&str>,
) -> bool {
    let mut closed = false;
    Frame::new()
        .fill(tone.gamma_multiply(0.10))
        .stroke(Stroke::new(1.0, tone.gamma_multiply(0.5)))
        .corner_radius(CornerRadius::same(6))
        .inner_margin(Margin::symmetric(12, 8))
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = 8.0;
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    if let Some(action) = action {
                        let label = RichText::new(action).font(Face::Semibold.font(12.5));
                        closed = ui
                            .add(egui::Button::new(label).min_size(vec2(0.0, 28.0)))
                            .clicked();
                    }
                    ui.with_layout(Layout::left_to_right(Align::Center), |ui| {
                        icon(ui, glyph, 14.0, tone);
                        let body = RichText::new(text).font(Face::Body.font(13.0)).color(t.tx);
                        ui.add(egui::Label::new(body).wrap());
                    });
                });
            });
        });
    closed
}

/// Un pannello con la sua intestazione (titolo, nota, parte a destra) e, sotto,
/// quello che disegna `body`.
pub fn titled_panel<R>(
    ui: &mut Ui,
    t: &Tokens,
    title: &str,
    note: &str,
    right: impl FnOnce(&mut Ui),
    body: impl FnOnce(&mut Ui) -> R,
) -> R {
    panel(ui, t, |ui| {
        panel_header(ui, t, title, note, right);
        body(ui)
    })
}

/// Contenuto di un pannello con lo stesso margine dell'intestazione ai due lati e
/// `bottom` sotto.
pub fn panel_body(ui: &mut Ui, bottom: i8, body: impl FnOnce(&mut Ui)) {
    Frame::new()
        .inner_margin(Margin {
            left: PANEL_MARGIN,
            right: PANEL_MARGIN,
            top: 0,
            bottom,
        })
        .show(ui, body);
}

/// La parola di una pastiglia, in maiuscolo e già composta.
fn chip_text(ui: &Ui, word: &str, color: Color32) -> Arc<Galley> {
    WidgetText::from(spaced(&word.to_uppercase(), Face::Chip, 11.0, 0.07, color)).into_galley(
        ui,
        Some(TextWrapMode::Extend),
        f32::INFINITY,
        TextStyle::Body,
    )
}

/// Spazio di una pastiglia oltre alla parola: margini, icona e distanza.
const CHIP_EXTRA: f32 = 2.0 * CHIP_PAD + CHIP_ICON + CHIP_SPACE;

/// Larghezza di una pastiglia con questa parola.
pub fn chip_width(ui: &Ui, word: &str) -> f32 {
    chip_text(ui, word, Color32::WHITE).size().x + CHIP_EXTRA
}

/// Disegna una pastiglia con il bordo sinistro in `left_center` (a metà altezza):
/// icona e parola nel `color` della legenda, su un fondo dello stesso colore al 14 %.
pub fn paint_chip(
    ui: &Ui,
    painter: &Painter,
    left_center: Pos2,
    color: Color32,
    glyph: Icon,
    word: &str,
) {
    paint_laid_out_chip(
        painter,
        left_center,
        color,
        glyph,
        chip_text(ui, word, color),
    );
}

/// La pastiglia con la parola già composta (si compone una volta sola per disegno).
fn paint_laid_out_chip(
    painter: &Painter,
    left_center: Pos2,
    color: Color32,
    glyph: Icon,
    text: Arc<Galley>,
) {
    let rect = Rect::from_min_size(
        left_center - vec2(0.0, CHIP_HEIGHT / 2.0),
        vec2(text.size().x + CHIP_EXTRA, CHIP_HEIGHT),
    );
    painter.rect_filled(rect, CornerRadius::same(4), color.gamma_multiply(0.14));
    let icon_rect = Rect::from_center_size(
        Pos2::new(rect.left() + CHIP_PAD + CHIP_ICON / 2.0, rect.center().y),
        Vec2::splat(CHIP_ICON),
    );
    paint_icon(painter, icon_rect, glyph, color);
    painter.galley(
        Pos2::new(
            icon_rect.right() + CHIP_SPACE,
            rect.center().y - text.size().y / 2.0,
        ),
        text,
        color,
    );
}

/// Pastiglia di stato da 22 px come widget.
pub fn chip(ui: &mut Ui, color: Color32, glyph: Icon, word: &str) -> Response {
    let text = chip_text(ui, word, color);
    let (rect, response) = ui.allocate_exact_size(
        vec2(text.size().x + CHIP_EXTRA, CHIP_HEIGHT),
        Sense::hover(),
    );
    paint_laid_out_chip(ui.painter(), rect.left_center(), color, glyph, text);
    response
}

/// Nome di una grandezza o di un gruppo: maiuscolo, Barlow Semi Condensed, testo 3.
pub fn caps_label(t: &Tokens, text: &str) -> RichText {
    spaced(&text.to_uppercase(), Face::Label, 11.5, 0.09, t.tx3)
}

/// Testo con la spaziatura tra le lettere di DESIGN.md, in em.
pub fn spaced(text: &str, face: Face, size: f32, em: f32, color: Color32) -> RichText {
    RichText::new(text)
        .font(face.font(size))
        .color(color)
        .extra_letter_spacing(em * size)
}

/// Una riga di testo sola, tagliata (con i puntini) alla larghezza `width`.
pub fn one_line(
    painter: &Painter,
    text: &str,
    face: Face,
    size: f32,
    color: Color32,
    width: f32,
) -> Arc<Galley> {
    let mut job = LayoutJob::simple(text.to_string(), face.font(size), color, width.max(1.0));
    job.wrap.max_rows = 1;
    job.wrap.break_anywhere = true;
    painter.layout_job(job)
}

/// Cosa mostra una voce della barra laterale.
pub struct NavItem<'a> {
    pub title: &'a str,
    pub icon: Option<Icon>,
    pub number: Option<u8>,
    /// Icona di stato a destra.
    pub status: Option<(Icon, Color32)>,
    pub selected: bool,
}

/// L'altezza di una voce di navigazione.
pub const NAV_ROW: f32 = 34.0;

/// Voce di navigazione da 34 px a tutta larghezza.
pub fn nav_item(ui: &mut Ui, t: &Tokens, item: &NavItem) -> Response {
    let (rect, response) =
        ui.allocate_exact_size(Vec2::new(ui.available_width(), NAV_ROW), Sense::click());
    let painter = ui.painter();
    // Selezionata: fondo soft; al passaggio del mouse: solo il bordo `acc`.
    if item.selected {
        painter.rect_filled(rect, CornerRadius::same(5), t.acc_soft);
    } else if response.hovered() {
        painter.rect_stroke(
            rect,
            CornerRadius::same(5),
            Stroke::new(1.0, t.acc),
            StrokeKind::Inside,
        );
    }
    let (color, face) = if item.selected {
        (t.acc, Face::Semibold)
    } else {
        (t.tx2, Face::Body)
    };
    let mut x = rect.left() + 8.0;
    if let Some(icon) = item.icon {
        paint_icon(
            painter,
            Rect::from_min_size(Pos2::new(x, rect.center().y - 9.0), Vec2::splat(18.0)),
            icon,
            color,
        );
        x += 28.0;
    }
    if let Some(number) = item.number {
        painter.text(
            Pos2::new(x, rect.center().y),
            Align2::LEFT_CENTER,
            number.to_string(),
            Face::Num.font(12.0),
            t.tx3,
        );
        x += 30.0;
    }
    let right = rect.right() - 8.0 - if item.status.is_some() { 22.0 } else { 0.0 };
    let galley = one_line(painter, item.title, face, 14.0, color, (right - x).max(0.0));
    painter.galley(
        Pos2::new(x, rect.center().y - galley.size().y / 2.0),
        galley,
        color,
    );
    if let Some((icon, color)) = item.status {
        paint_icon(
            painter,
            Rect::from_min_size(
                Pos2::new(rect.right() - 8.0 - 14.0, rect.center().y - 7.0),
                Vec2::splat(14.0),
            ),
            icon,
            color,
        );
    }
    response
}

/// La misura di una voce del binario stretto.
pub const NAV_ICON: Vec2 = vec2(44.0, NAV_ROW);

/// Una voce del binario stretto: 44 × 34, l'icona da 18 px al centro. Il nome non ha un
/// tooltip suo: chi disegna il binario lo affida a `rail_tip` con la risposta che
/// questa funzione restituisce. Scelta: fondo `*-set-soft` e icona `*-set`; al passaggio
/// del mouse il bordo `*-set`, come le voci larghe.
pub fn nav_icon(ui: &mut Ui, t: &Tokens, icon: Icon, selected: bool) -> Response {
    let (rect, response) = ui.allocate_exact_size(NAV_ICON, Sense::click());
    let painter = ui.painter();
    if selected {
        painter.rect_filled(rect, CornerRadius::same(5), t.acc_soft);
    } else if response.hovered() {
        painter.rect_stroke(
            rect,
            CornerRadius::same(5),
            Stroke::new(1.0, t.acc),
            StrokeKind::Inside,
        );
    }
    let color = if selected { t.acc } else { t.tx2 };
    paint_icon(
        painter,
        Rect::from_center_size(rect.center(), Vec2::splat(18.0)),
        icon,
        color,
    );
    response
}

/// Pill da 30 px con bordo filetto (modo, batteria, GPS, armamento).
pub fn pill<R>(
    ui: &mut Ui,
    t: &Tokens,
    fill: Option<Color32>,
    add: impl FnOnce(&mut Ui) -> R,
) -> R {
    let fill = fill.unwrap_or(t.panel);
    let stroke = if fill == t.panel { t.line } else { fill };
    Frame::new()
        .fill(fill)
        .stroke(Stroke::new(1.0, stroke))
        .corner_radius(CornerRadius::same(6))
        .inner_margin(Margin::symmetric(11, 0))
        .show(ui, |ui| {
            ui.set_height(28.0);
            ui.spacing_mut().item_spacing.x = 7.0;
            ui.horizontal_centered(add).inner
        })
        .inner
}

/// Selettore a segmenti (tema, protocollo): restituisce l'indice scelto, se cambia.
/// Con `labels` falso ogni segmento mostra solo l'icona (le opzioni ne hanno una) e il
/// nome compare al passaggio del mouse: serve quando manca lo spazio.
pub fn segmented(
    ui: &mut Ui,
    t: &Tokens,
    options: &[(Option<Icon>, &str)],
    selected: usize,
    labels: bool,
) -> Option<usize> {
    segmented_with_off(ui, t, options, selected, labels, None)
}

/// Come `segmented`, con il segmento `off` spento: in testo 3, non si sceglie e non
/// risponde al passaggio del mouse (il livello Satellite della mappa senza chiave). Il
/// motivo lo scrive chi chiama, accanto: lo stato non lo dice solo il colore.
pub fn segmented_with_off(
    ui: &mut Ui,
    t: &Tokens,
    options: &[(Option<Icon>, &str)],
    selected: usize,
    labels: bool,
    off: Option<usize>,
) -> Option<usize> {
    let mut chosen = None;
    Frame::new()
        .stroke(Stroke::new(1.0, t.line))
        .corner_radius(CornerRadius::same(6))
        .show(ui, |ui| {
            ui.spacing_mut().item_spacing.x = 0.0;
            ui.set_height(28.0);
            // Una riga alta quanto i segmenti fin dall'inizio: `ui.horizontal` parte
            // dall'altezza dei controlli e, dentro una riga, centrerebbe quella,
            // lasciando 4 px in più sopra i segmenti.
            let row = vec2(ui.available_width(), 28.0);
            ui.allocate_ui_with_layout(row, Layout::left_to_right(Align::Center), |ui| {
                for (i, (icon, label)) in options.iter().enumerate() {
                    let on = i == selected;
                    let dead = off == Some(i);
                    let color = match (on, dead) {
                        (_, true) => t.tx3,
                        (true, false) => t.acc,
                        (false, false) => t.tx2,
                    };
                    let galley = segment_galley(ui, label, on, labels, color);
                    let size = Vec2::new(galley.size().x + segment_extra(*icon, labels), 28.0);
                    let sense = if dead { Sense::hover() } else { Sense::click() };
                    let (rect, response) = ui.allocate_exact_size(size, sense);
                    let response = if labels {
                        response
                    } else {
                        tip(response, *label)
                    };
                    if on {
                        ui.painter()
                            .rect_filled(rect, CornerRadius::same(5), t.acc_soft);
                    } else if response.hovered() && !dead {
                        ui.painter().rect_stroke(
                            rect,
                            CornerRadius::same(5),
                            Stroke::new(1.0, t.acc),
                            StrokeKind::Inside,
                        );
                    }
                    let mut x = rect.left() + 10.0;
                    if let Some(icon) = icon {
                        paint_icon(
                            ui.painter(),
                            Rect::from_min_size(
                                Pos2::new(x, rect.center().y - 7.0),
                                Vec2::splat(14.0),
                            ),
                            *icon,
                            color,
                        );
                        x += 20.0;
                    }
                    ui.painter().galley(
                        Pos2::new(x, rect.center().y - galley.size().y / 2.0),
                        galley,
                        color,
                    );
                    if response.clicked() && !on && !dead {
                        chosen = Some(i);
                    }
                }
            });
        });
    chosen
}

/// L'altezza di `segmented`: i segmenti da 28 px e il filetto.
pub const SEGMENTED_H: f32 = 30.0;

/// La larghezza di `segmented` con le stesse voci, filetto compreso: serve a chi deve
/// andare a capo prima di disegnarlo.
pub fn segmented_width(
    ui: &Ui,
    options: &[(Option<Icon>, &str)],
    selected: usize,
    labels: bool,
) -> f32 {
    let items: f32 = options
        .iter()
        .enumerate()
        .map(|(i, (icon, label))| {
            let galley = segment_galley(ui, label, i == selected, labels, Color32::PLACEHOLDER);
            galley.size().x + segment_extra(*icon, labels)
        })
        .sum();
    items + 2.0
}

/// Il testo di un segmento: in semigrassetto quello scelto, vuoto senza `labels`.
fn segment_galley(ui: &Ui, label: &str, on: bool, labels: bool, color: Color32) -> Arc<Galley> {
    let face = if on { Face::Semibold } else { Face::Body };
    let text = if labels { label } else { "" };
    ui.painter()
        .layout_no_wrap(text.to_string(), face.font(12.5), color)
}

/// Lo spazio di un segmento oltre al testo: i margini e l'icona.
fn segment_extra(icon: Option<Icon>, labels: bool) -> f32 {
    let icon_w = match icon {
        Some(_) if labels => 20.0,
        Some(_) => 14.0,
        None => 0.0,
    };
    icon_w + 20.0
}

/// Filtro da 28 px, tutto tondo, con il conteggio in numero testo 3 (DESIGN.md,
/// Navigation): attivo con bordo, testo e fondo `*-set`; al passaggio del mouse il
/// bordo diventa `*-set`.
pub fn filter(ui: &mut Ui, t: &Tokens, label: &str, count: usize, active: bool) -> Response {
    let (color, face) = if active {
        (t.acc, Face::Semibold)
    } else {
        (t.tx2, Face::Body)
    };
    let painter = ui.painter();
    let text = painter.layout_no_wrap(label.to_string(), face.font(12.5), color);
    let number = painter.layout_no_wrap(count.to_string(), Face::Num.font(11.5), t.tx3);
    let size = Vec2::new(filter_room(text.size().x, number.size().x), FILTER_H);
    let (rect, response) = ui.allocate_exact_size(size, Sense::click());
    let (fill, stroke) = if active {
        (t.acc_soft, t.acc)
    } else if response.hovered() {
        (t.panel, t.acc)
    } else {
        (t.panel, t.line)
    };
    let painter = ui.painter();
    painter.rect(
        rect,
        CornerRadius::same(14),
        fill,
        Stroke::new(1.0, stroke),
        StrokeKind::Inside,
    );
    let text_at = Pos2::new(
        rect.left() + FILTER_PAD,
        rect.center().y - text.size().y / 2.0,
    );
    let number_at = Pos2::new(
        text_at.x + text.size().x + FILTER_GAP,
        rect.center().y - number.size().y / 2.0,
    );
    painter.galley(text_at, text, color);
    painter.galley(number_at, number, t.tx3);
    response
}

/// Margine di un filtro ai lati e distanza tra il nome e il conteggio.
const FILTER_PAD: f32 = 10.0;
/// L'altezza di un filtro.
pub const FILTER_H: f32 = 28.0;

/// La larghezza di un filtro con un testo largo `text` e un conteggio largo `number`.
fn filter_room(text: f32, number: f32) -> f32 {
    FILTER_PAD + text + FILTER_GAP + number + FILTER_PAD
}

/// La larghezza di `filter` con gli stessi argomenti, senza disegnarlo.
pub fn filter_width(ui: &Ui, label: &str, count: usize, active: bool) -> f32 {
    let face = if active { Face::Semibold } else { Face::Body };
    let painter = ui.painter();
    let text = painter.layout_no_wrap(label.to_string(), face.font(12.5), Color32::WHITE);
    let number = painter.layout_no_wrap(count.to_string(), Face::Num.font(11.5), Color32::WHITE);
    filter_room(text.size().x, number.size().x)
}
const FILTER_GAP: f32 = 6.0;

/// Cerchio pieno da 8 px (punto dato, come il battito del collegamento).
pub fn dot(ui: &mut Ui, color: Color32) {
    let (rect, _) = ui.allocate_exact_size(Vec2::splat(8.0), Sense::hover());
    ui.painter().circle_filled(rect.center(), 4.0, color);
}

/// Un numero dal vivo con le sue parole: `prefix` e `suffix` stanno fermi, il numero
/// tiene il posto del suo valore più largo (`widest`) ed è allineato a destra in quel
/// posto. Così 99 e 100 msg/s, 9,9 e 10,0 % o 9 e 10 satelliti non spostano né le
/// parole accanto né quello che segue, e la larghezza della barra non cambia.
pub fn number_field(
    ui: &mut Ui,
    [prefix, number, widest, suffix]: [&str; 4],
    font: FontId,
    color: Color32,
) -> Response {
    let painter = ui.painter();
    let layout = |text: String| painter.layout_no_wrap(text, font.clone(), color);
    let before = (!prefix.is_empty()).then(|| layout(format!("{prefix} ")));
    let after = (!suffix.is_empty()).then(|| layout(format!(" {suffix}")));
    let value = layout(number.to_string());
    let cell = layout(widest.to_string()).size().x.max(value.size().x);
    let width = |g: &Option<Arc<Galley>>| g.as_ref().map_or(0.0, |g| g.size().x);
    let height = value.size().y;
    let size = vec2(width(&before) + cell + width(&after), height);
    let (rect, response) = ui.allocate_exact_size(size, Sense::hover());
    let painter = ui.painter();
    let mut x = rect.left();
    if let Some(g) = before {
        x += g.size().x;
        painter.galley(Pos2::new(rect.left(), rect.top()), g, color);
    }
    x += cell;
    painter.galley(Pos2::new(x - value.size().x, rect.top()), value, color);
    if let Some(g) = after {
        painter.galley(Pos2::new(x, rect.top()), g, color);
    }
    response
}

/// Una riga «nome: valore» in un testo solo: il nome in testo 2, uno spazio e il valore
/// nel carattere `face` (i numeri in `Face::Num`, le frasi in `Face::Body`), sulla stessa
/// linea di base e a capo insieme quando non ci stanno.
pub fn label_value(ui: &mut Ui, t: &Tokens, name: &str, (value, face): (&str, Face)) {
    let mut job = LayoutJob::default();
    let name_format = TextFormat::simple(Face::Body.font(13.0), t.tx2);
    job.append(&format!("{name}: "), 0.0, name_format);
    job.append(value, 0.0, TextFormat::simple(face.font(13.0), t.tx));
    ui.add(egui::Label::new(job).wrap());
}

/// La misura di quello che `add` disegna, fatto in una parte invisibile larga `width`:
/// serve a scegliere la forma di un gruppo prima di disegnarlo davvero, nello stesso
/// passo, senza dipendere da quello che è stato misurato nel disegno precedente.
pub fn measure(ui: &mut Ui, salt: &str, width: f32, add: impl FnOnce(&mut Ui)) -> Vec2 {
    let rect = Rect::from_min_size(ui.max_rect().min, vec2(width, ui.max_rect().height()));
    let mut child = ui.new_child(
        UiBuilder::new()
            .id_salt(("misura", salt))
            .max_rect(rect)
            .layout(Layout::left_to_right(Align::TOP))
            .invisible(),
    );
    add(&mut child);
    child.min_rect().size()
}

/// Barra con un gruppo a sinistra e uno a destra, tutti e due da sinistra a destra.
/// Il gruppo di destra sta contro il bordo con la larghezza misurata nel disegno
/// precedente (al primo disegno è invisibile); a sinistra resta lo spazio che avanza.
/// Quando la larghezza cambia (un altro stato, valori più lunghi) il disegno si scarta
/// e si rifà, così non si vede mai il gruppo di destra fuori posto.
pub fn bar(
    ui: &mut Ui,
    id: &str,
    gap: f32,
    left: impl FnOnce(&mut Ui),
    right: impl FnOnce(&mut Ui),
) {
    let id = ui.scope_id().with(id);
    let full = ui.available_rect_before_wrap();
    let known: Option<f32> = ui.ctx().data(|d| d.get_temp(id));
    let width = known.unwrap_or(full.width());
    let right_rect = Rect::from_min_max(Pos2::new(full.right() - width, full.top()), full.max);
    let mut builder = UiBuilder::new()
        .max_rect(right_rect)
        .layout(Layout::left_to_right(Align::Center));
    if known.is_none() {
        builder = builder.invisible();
    }
    let mut right_ui = ui.new_child(builder);
    right(&mut right_ui);
    let used = right_ui.min_rect().width();
    if known.is_none_or(|w| (w - used).abs() > 0.5) {
        ui.ctx().data_mut(|d| d.insert_temp(id, used));
        // Con la larghezza vecchia il gruppo di destra è fuori posto: quando cresce
        // esce dal bordo, quando cala lascia a sinistra uno spazio che lui stesso
        // occupa (il contesto "Collegamento perso" finiva sotto le pill). Questo
        // disegno non si mostra: egui rifà subito il passo con la larghezza giusta.
        ui.ctx()
            .request_discard("larghezza del gruppo di destra della barra");
        // Se egui ha già fatto tutti i passi che si concede, il disegno dopo rimette a posto.
        if !ui.ctx().will_discard() {
            ui.ctx().request_repaint();
        }
    }
    let left_rect = Rect::from_min_max(
        full.min,
        Pos2::new(full.right() - used - gap, full.bottom()),
    );
    let mut left_ui = ui.new_child(
        UiBuilder::new()
            .max_rect(left_rect)
            .layout(Layout::left_to_right(Align::Center)),
    );
    left(&mut left_ui);
}

/// La larghezza del testo nel tooltip del binario: abbastanza larga perché il testo più
/// lungo (lo stato di un pezzo) stia in poche righe, abbastanza stretta perché il
/// riquadro, a destra del binario largo (232 punti), stia nella finestra più piccola
/// (1000 punti).
pub const RAIL_TIP_WIDTH: f32 = 300.0;

/// Dove si apre il tooltip di un elemento.
#[derive(Clone, Copy)]
enum Place {
    /// Sotto l'elemento, allineato a lui (con la fascia d'allarme a schermo, un elemento
    /// più in alto del suo fondo apre il tooltip sotto la fascia).
    Below,
    /// Sotto il puntatore.
    Pointer,
    /// A destra del bordo `edge` (il binario), largo sempre `RAIL_TIP_WIDTH`.
    Beside(f32),
}

/// Un tooltip chiesto in questo giro.
#[derive(Clone)]
struct Wanted {
    response: Response,
    text: WidgetText,
    place: Place,
}

/// I tooltip chiesti nel giro `pass` (`Context::cumulative_pass_nr`): un giro scartato
/// e rifatto riparte da capo.
#[derive(Clone, Default)]
struct Collected {
    pass: u64,
    wanted: Vec<Wanted>,
}

/// La descrizione per i lettori di schermo che dava `Response::on_hover_text`: il testo
/// del tooltip come descrizione dell'elemento e, se non ha un nome (un pulsante a sola
/// icona), anche come nome.
fn describe_for_accessibility(response: &Response, text: &str) {
    let ctx = &response.ctx;
    if ctx.has_accesskit_node(response.id) {
        ctx.accesskit_node_builder(response.id, |node| {
            if node.description().is_none() {
                node.set_description(text);
            }
            if node.role() != egui::accesskit::Role::Label
                && node.labelled_by().is_empty()
                && node.label().is_none_or(str::is_empty)
            {
                node.set_label(text);
            }
        });
    }
}

fn collect(response: &Response, text: WidgetText, place: Place) {
    describe_for_accessibility(response, text.text());
    let ctx = &response.ctx;
    let pass = ctx.cumulative_pass_nr();
    let wanted = Wanted {
        response: response.clone(),
        text,
        place,
    };
    ctx.data_mut(|d| {
        let all = d.get_temp_mut_or_default::<Collected>(egui::Id::NULL.with("tooltip-unico"));
        if all.pass != pass {
            all.pass = pass;
            all.wanted.clear();
        }
        all.wanted.push(wanted);
    });
}

/// Il tooltip `text` di `response`, al posto di `Response::on_hover_text` (con la sua
/// descrizione per i lettori di schermo): nessun elemento ha un tooltip suo, tutti
/// passano da qui e `show_tips` ne mostra uno solo. Un tooltip per elemento lasciava,
/// passando fra due elementi che si toccano, un giro senza tooltip (egui chiude quello
/// del primo e per un giro tiene chiuso quello del secondo, che ha visto aperto l'altro
/// nel giro prima) e un giro di sola misura per ogni tooltip nuovo: un riquadro che
/// sparisce per un quadro e ricompare è un lampo. Il tooltip si mostra anche su un
/// elemento spento (a differenza di `on_hover_text`, che taceva): è il motivo del
/// pulsante spento. Con più richieste sullo stesso elemento vale la prima.
pub fn tip(response: Response, text: impl Into<WidgetText>) -> Response {
    collect(&response, text.into(), Place::Below);
    response
}

/// Come `tip`, con il riquadro sotto il puntatore (una riga di una tabella, dove
/// l'elemento è largo quanto la riga).
pub fn tip_at_pointer(response: Response, text: impl Into<WidgetText>) -> Response {
    collect(&response, text.into(), Place::Pointer);
    response
}

/// Il tooltip `text` di una voce del binario, a destra del bordo `edge` (il bordo destro
/// del binario) e non sotto la voce, dove copriva la voce successiva.
pub fn rail_tip(response: &Response, edge: f32, text: impl Into<WidgetText>) {
    collect(response, text.into(), Place::Beside(edge));
}

/// Mostra il tooltip dell'elemento che egui vuole mostrare adesso, se c'è: si chiama una
/// volta a fine disegno (`GcApp::ui`), dopo che tutti gli elementi hanno chiesto il
/// loro (`tip`, `rail_tip`). Il tooltip è uno, con un identificatore e uno strato
/// stabili: passando da un elemento all'altro cambia testo e posto senza chiudersi. Il
/// ritardo e il tempo di grazia sono quelli di egui (`Tooltip::should_show_tooltip`). Il
/// riquadro del binario ha sempre la stessa larghezza (`RAIL_TIP_WIDTH`) e lo stesso
/// bordo sinistro, anche per le voci corte dello stretto: cambiano solo il testo (che va
/// a capo) e, con le righe, l'altezza. Il posto è quello di egui (sotto l'elemento,
/// allineato a lui; se non ci sta, sopra o di lato, la prima posizione che ci sta); con
/// la fascia d'allarme a schermo, l'elemento più in alto del suo fondo (la barra in
/// alto, il binario accanto alla fascia) apre il tooltip da lì. Le richieste del giro
/// si tolgono qui: non restano nei dati del contesto.
pub fn show_tips(ctx: &egui::Context) {
    let pass = ctx.cumulative_pass_nr();
    let Some(all) =
        ctx.data_mut(|d| d.remove_temp::<Collected>(egui::Id::NULL.with("tooltip-unico")))
    else {
        return;
    };
    if all.pass != pass {
        return;
    }
    let Some(Wanted {
        response,
        text,
        place,
    }) = all
        .wanted
        .into_iter()
        .find(|w| egui::Tooltip::should_show_tooltip(&w.response, false))
    else {
        return;
    };
    let id = egui::Id::NULL.with("tooltip-unico-riquadro");
    let rect = response.rect;
    let band = crate::app::band_bottom(ctx);
    let layer = egui::LayerId::new(egui::Order::Tooltip, id);
    let anchor = match (place, band) {
        (Place::Below, Some(bottom)) if rect.top() < bottom => Rect::from_min_max(
            egui::pos2(rect.left(), bottom),
            egui::pos2(rect.right(), bottom),
        ),
        (Place::Beside(edge), _) => {
            let top = band.map_or(rect.top(), |b| rect.top().max(b));
            Rect::from_min_max(
                egui::pos2(edge, top),
                egui::pos2(edge, rect.bottom().max(top)),
            )
        }
        _ => rect,
    };
    let mut tooltip = egui::Tooltip::always_open(ctx.clone(), layer, id, anchor);
    match place {
        Place::Below if anchor != rect => {
            tooltip.popup = tooltip
                .popup
                .align(egui::RectAlign::BOTTOM_START)
                .align_alternatives(&[egui::RectAlign::BOTTOM_END]);
        }
        Place::Below => {}
        Place::Pointer => tooltip = tooltip.at_pointer(),
        Place::Beside(_) => {
            tooltip.popup = tooltip
                .popup
                .align(egui::RectAlign::RIGHT_START)
                .align_alternatives(&[egui::RectAlign::RIGHT_END]);
        }
    }
    let shown = tooltip.show(|ui| {
        match place {
            Place::Beside(_) => ui.set_width(RAIL_TIP_WIDTH),
            _ => ui.set_max_width(ui.spacing().tooltip_width),
        }
        ui.add(egui::Label::new(text));
    });
    // Con un solo riquadro per tutti, egui sceglie il posto con la misura del giro
    // prima, che era quella di un altro testo: quando la misura cambia il giro si rifà
    // subito, con la misura giusta, e quello sbagliato non si mostra.
    if let Some(shown) = shown {
        redo_if_tip_resized(ctx, shown.response.rect.size());
    }
}

/// Rifà il giro se la misura del riquadro del tooltip non è quella del giro prima: una
/// passata in più per ogni cambio di misura. Un tooltip con un testo che cambia di
/// misura a ogni giro ne farebbe due a giro; oggi nessuno ne ha (i testi cambiano con lo
/// stato, non a ogni giro), e chi ne aggiunge uno deve tenerne la misura fissa.
fn redo_if_tip_resized(ctx: &egui::Context, size: Vec2) {
    let key = egui::Id::NULL.with("misura-del-tooltip");
    let before: Option<Vec2> = ctx.data(|d| d.get_temp(key));
    if before.is_none_or(|b| (b - size).abs().max_elem() > 0.1) {
        ctx.data_mut(|d| d.insert_temp(key, size));
        ctx.request_discard("misura del tooltip");
        if !ctx.will_discard() {
            ctx.request_repaint();
        }
    }
}

/// Un giro disegnato con una misura del giro prima non si mostra: quando `size`, la
/// misura di adesso di quello che `id` chiama, è cambiata, egui rifà subito il giro
/// con la misura nuova (un pannello o un riquadro che si allunga uscirebbe dal fondo
/// per un giro intero, che resta sullo schermo fino al ridisegno dopo: lo
/// sfarfallio). `why` è il motivo per gli strumenti di egui.
pub fn redo_if_resized(ctx: &egui::Context, id: egui::Id, size: f32, why: &'static str) {
    let before: Option<f32> = ctx.data(|d| d.get_temp(id));
    if before.is_none_or(|b| (b - size).abs() > 0.1) {
        ctx.data_mut(|d| d.insert_temp(id, size));
        ctx.request_discard(why);
        // Se egui ha già fatto tutti i passi che si concede, il giro dopo rimette a posto.
        if !ctx.will_discard() {
            ctx.request_repaint();
        }
    }
}

/// `ScrollArea` che non sfarfalla quando la barra di scorrimento compare o sparisce. egui
/// decide la barra con la misura del giro prima e la fa entrare in un'animazione: per
/// qualche giro il contenuto è largo un'altra cosa e va a capo altrove (la colonna vuota
/// della barra, i testi che saltano). Qui la barra la decide G-Controller, dal giro prima:
/// quando cambia, la sua animazione arriva subito alla fine e il giro si rifà
/// (`request_discard`), così si vede solo il disegno giusto. Una barra accesa si spegne solo
/// quando il contenuto ci sta con `BAR_SLACK` di margine: un contenuto che con la barra ci
/// sta e senza (più largo, a capo altrove) non ci starebbe più non la accende e la spegne a
/// ogni giro.
pub trait ShowSettled {
    fn show_settled<R>(
        self,
        ui: &mut Ui,
        add: impl FnOnce(&mut Ui) -> R,
    ) -> egui::scroll_area::ScrollAreaOutput<R>;
    fn show_viewport_settled<R>(
        self,
        ui: &mut Ui,
        add: impl FnOnce(&mut Ui, Rect) -> R,
    ) -> egui::scroll_area::ScrollAreaOutput<R>;
}

/// Il margine con cui il contenuto deve starci perché una barra accesa si spenga.
const BAR_SLACK: f32 = 64.0;

impl ShowSettled for egui::ScrollArea {
    fn show_settled<R>(
        self,
        ui: &mut Ui,
        add: impl FnOnce(&mut Ui) -> R,
    ) -> egui::scroll_area::ScrollAreaOutput<R> {
        let (area, key, on) = decided(self, ui);
        let out = area.show(ui, add);
        settle_bar(ui.ctx(), key, on, &out);
        out
    }

    fn show_viewport_settled<R>(
        self,
        ui: &mut Ui,
        add: impl FnOnce(&mut Ui, Rect) -> R,
    ) -> egui::scroll_area::ScrollAreaOutput<R> {
        let (area, key, on) = decided(self, ui);
        let out = area.show_viewport(ui, add);
        settle_bar(ui.ctx(), key, on, &out);
        out
    }
}

/// L'area con la barra decisa al giro prima (spenta la prima volta), la chiave della
/// decisione e la decisione.
fn decided(area: egui::ScrollArea, ui: &Ui) -> (egui::ScrollArea, egui::Id, bool) {
    use egui::scroll_area::ScrollBarVisibility;
    let key = ui.next_auto_id().with("barra-decisa");
    let on = ui.ctx().data(|d| d.get_temp::<bool>(key)).unwrap_or(false);
    let shown = if on {
        ScrollBarVisibility::AlwaysVisible
    } else {
        ScrollBarVisibility::AlwaysHidden
    };
    (area.scroll_bar_visibility(shown), key, on)
}

/// La barra del giro dopo: accesa se il contenuto non ci sta, spenta se ci sta con
/// `BAR_SLACK` di margine. Quando cambia, la sua animazione (la chiave di egui,
/// `id.with("v")`) va subito alla fine e il giro si rifà.
fn settle_bar<R>(
    ctx: &egui::Context,
    key: egui::Id,
    on: bool,
    out: &egui::scroll_area::ScrollAreaOutput<R>,
) {
    let (content, room) = (out.content_size.y, out.inner_rect.height());
    let wanted = if on {
        content > room - BAR_SLACK
    } else {
        content > room.ceil()
    };
    if wanted != on {
        ctx.data_mut(|d| d.insert_temp(key, wanted));
        ctx.animate_bool_with_time(out.id.with("v"), wanted, 0.0);
        ctx.request_discard("barra di scorrimento");
        if !ctx.will_discard() {
            ctx.request_repaint();
        }
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    use crate::theme::{tokens, ThemeKind};

    /// Tutte le icone. La `match` di `icon_index` non compila se ne arriva una nuova
    /// che qui manca.
    const ICONS: [Icon; 36] = [
        Icon::Overview,
        Icon::Chip,
        Icon::Params,
        Icon::Check,
        Icon::Cross,
        Icon::Half,
        Icon::Dash,
        Icon::Alert,
        Icon::Lock,
        Icon::Battery,
        Icon::Gps,
        Icon::Mode,
        Icon::Moon,
        Icon::Sun,
        Icon::Search,
        Icon::File,
        Icon::Upload,
        Icon::Download,
        Icon::Primary,
        Icon::Secondary,
        Icon::Messages,
        Icon::Info,
        Icon::Settings,
        Icon::Eye,
        Icon::EyeOff,
        Icon::Flight,
        Icon::Home,
        Icon::Video,
        Icon::Layers,
        Icon::Plus,
        Icon::Minus,
        Icon::Center,
        Icon::Clock,
        Icon::Stop,
        Icon::Pulse,
        Icon::Restart,
    ];

    fn icon_index(icon: Icon) -> usize {
        match icon {
            Icon::Overview => 0,
            Icon::Chip => 1,
            Icon::Params => 2,
            Icon::Check => 3,
            Icon::Cross => 4,
            Icon::Half => 5,
            Icon::Dash => 6,
            Icon::Alert => 7,
            Icon::Lock => 8,
            Icon::Battery => 9,
            Icon::Gps => 10,
            Icon::Mode => 11,
            Icon::Moon => 12,
            Icon::Sun => 13,
            Icon::Search => 14,
            Icon::File => 15,
            Icon::Upload => 16,
            Icon::Download => 17,
            Icon::Primary => 18,
            Icon::Secondary => 19,
            Icon::Messages => 20,
            Icon::Info => 21,
            Icon::Settings => 22,
            Icon::Eye => 23,
            Icon::EyeOff => 24,
            Icon::Flight => 25,
            Icon::Home => 26,
            Icon::Video => 27,
            Icon::Layers => 28,
            Icon::Plus => 29,
            Icon::Minus => 30,
            Icon::Center => 31,
            Icon::Clock => 32,
            Icon::Stop => 33,
            Icon::Pulse => 34,
            Icon::Restart => 35,
        }
    }

    /// Ogni icona, tratto compreso, sta dentro il suo quadrato, alle misure in cui si
    /// usa (14 e 18 px) e a quella della griglia; e le icone sono tutte diverse.
    #[test]
    fn every_icon_draws_inside_its_box() {
        let mut seen: Vec<usize> = ICONS.iter().map(|i| icon_index(*i)).collect();
        seen.sort_unstable();
        seen.dedup();
        assert_eq!(seen.len(), ICONS.len());
        let ctx = egui::Context::default();
        for size in [14.0, 18.0, 24.0] {
            let mut drawings = Vec::new();
            for icon in ICONS {
                let rect = Rect::from_min_size(Pos2::new(100.0, 100.0), Vec2::splat(size));
                let mut output = ctx.run_ui(Default::default(), |ui| {
                    paint_icon(ui.painter(), rect, icon, Color32::WHITE);
                });
                output.textures_delta.clear();
                let mut bounds = Rect::NOTHING;
                for clipped in &output.shapes {
                    bounds = bounds.union(clipped.shape.visual_bounding_rect());
                }
                assert!(bounds.is_positive(), "{icon:?} non disegna niente");
                // A 14 px il tratto minimo (1,2 px) è più largo di quello della
                // griglia: le linee che arrivano a 1 unità dal bordo (le tacche del
                // GPS) lo passano di 0,02 px. Un quarto di pixel di tolleranza.
                assert!(
                    rect.expand(0.25).contains_rect(bounds),
                    "{icon:?} a {size} px esce dal quadrato: {bounds:?}"
                );
                drawings.push(format!("{:?}", output.shapes));
            }
            let mut unique = drawings.clone();
            unique.sort();
            unique.dedup();
            assert_eq!(unique.len(), drawings.len(), "due icone uguali a {size} px");
        }
    }

    #[test]
    fn every_severity_has_its_word_and_tone() {
        let t = tokens(ThemeKind::Dark);
        let words: Vec<&str> = (0..=7).map(severity_word).collect();
        assert_eq!(
            words,
            [
                "Emergenza",
                "Allarme",
                "Critico",
                "Errore",
                "Avviso",
                "Nota",
                "Informazione",
                "Debug"
            ]
        );
        let look = |s| {
            let l = severity_look(&t, s);
            (l.icon, l.color, l.alert)
        };
        for s in 0..=3 {
            assert_eq!(look(s), (Icon::Alert, t.bad, true), "{s}");
        }
        assert_eq!(look(4), (Icon::Alert, t.warn, true));
        for s in 5..=7 {
            assert_eq!(look(s), (Icon::Info, t.tx2, false), "{s}");
        }
        // Oltre il 7 non è MAVLink: nessun tono di stato, una parola che lo dice.
        assert_eq!(look(8), (Icon::Dash, t.tx3, false));
        assert_eq!(severity_word(8), "Sconosciuta");
        assert_eq!(severity_word(u8::MAX), "Sconosciuta");
        // La colonna si misura su ogni parola diversa: le otto e la sconosciuta.
        let mut seen: Vec<&str> = SEVERITIES.iter().map(|s| severity_word(*s)).collect();
        seen.sort_unstable();
        seen.dedup();
        assert_eq!(seen.len(), 9);
    }

    #[test]
    fn sensor_look_gives_every_state_an_icon_and_a_word() {
        for kind in [ThemeKind::Dark, ThemeKind::Light] {
            let t = tokens(kind);
            let look = |s| sensor_look(&t, s);
            let healthy = look(SensorState::Healthy);
            assert_eq!(
                (healthy.icon, healthy.color, healthy.word),
                (Icon::Check, t.ok, "Sano")
            );
            // Un sensore che non sta bene è un guasto: rosso, con la croce, come nella Stato.
            let unhealthy = look(SensorState::Unhealthy);
            assert_eq!(
                (unhealthy.icon, unhealthy.color, unhealthy.word),
                (Icon::Cross, t.bad, "Non sano")
            );
            for (state, word) in [
                (SensorState::Disabled, "Disattivato"),
                (SensorState::NotPresent, "Non presente"),
                (SensorState::Unknown, "Non noto"),
            ] {
                let neutral = look(state);
                assert_eq!(
                    (neutral.icon, neutral.color, neutral.word),
                    (Icon::Dash, t.off, word)
                );
            }
        }
    }

    /// Un numero per ogni variante: la `match` esaustiva non compila se ne arriva una nuova.
    fn index(state: SensorState) -> usize {
        match state {
            SensorState::Healthy => 0,
            SensorState::Unhealthy => 1,
            SensorState::Disabled => 2,
            SensorState::NotPresent => 3,
            SensorState::Unknown => 4,
        }
    }

    #[test]
    fn every_sensor_state_is_listed() {
        let mut seen: Vec<usize> = SENSOR_STATES.iter().map(|s| index(*s)).collect();
        seen.sort_unstable();
        assert_eq!(seen, [0, 1, 2, 3, 4]);
    }

    #[test]
    fn the_word_column_fits_the_widest_sensor_word() {
        let ctx = egui::Context::default();
        crate::theme::install_fonts(&ctx);
        // Il primo passo applica i caratteri, il secondo misura.
        for _ in 0..2 {
            let mut output = ctx.run_ui(Default::default(), |ui| {
                let widest = widest_sensor_word(ui, Face::Semibold, 12.0);
                for state in SENSOR_STATES {
                    let word = sensor_word(state).to_string();
                    let galley = ui.painter().layout_no_wrap(
                        word,
                        Face::Semibold.font(12.0),
                        Color32::WHITE,
                    );
                    assert!(galley.size().x <= widest, "{state:?}");
                }
                let longest = ui.painter().layout_no_wrap(
                    "Non presente".to_string(),
                    Face::Semibold.font(12.0),
                    Color32::WHITE,
                );
                assert_eq!(widest, longest.size().x);
            });
            output.textures_delta.clear();
        }
    }

    #[test]
    fn a_chip_is_22_px_tall_and_as_wide_as_its_word() {
        let ctx = egui::Context::default();
        crate::theme::install_fonts(&ctx);
        let t = tokens(ThemeKind::Dark);
        let mut sizes = Vec::new();
        // Il primo passo applica i caratteri, il secondo misura.
        for _ in 0..2 {
            let mut output = ctx.run_ui(Default::default(), |ui| {
                let short = chip(ui, t.ok, Icon::Check, "Ok");
                let long = chip(ui, t.off, Icon::Dash, "Dopo il primo volo");
                assert_eq!(short.rect.width(), chip_width(ui, "Ok"));
                sizes = vec![short.rect.size(), long.rect.size()];
            });
            output.textures_delta.clear();
        }
        assert_eq!(sizes[0].y, CHIP_HEIGHT);
        assert_eq!(sizes[1].y, CHIP_HEIGHT);
        assert_eq!(CHIP_HEIGHT, 22.0);
        assert!(sizes[1].x > sizes[0].x);
    }

    #[test]
    fn the_segmented_width_is_known_before_drawing_it() {
        let ctx = egui::Context::default();
        crate::theme::install_fonts(&ctx);
        let t = tokens(ThemeKind::Dark);
        let options = [(None, "Nella selezione"), (Some(Icon::Sun), "In tutti")];
        // Dentro una riga, come nella barra in alto e nei filtri: lì l'altezza non
        // deve crescere. Il primo passo applica i caratteri, il secondo misura.
        for _ in 0..2 {
            let mut output = ctx.run_ui(Default::default(), |ui| {
                for (selected, labels) in [(0, true), (1, true), (0, false)] {
                    let expected = segmented_width(ui, &options, selected, labels);
                    let drawn = ui
                        .horizontal(|ui| segmented(ui, &t, &options, selected, labels))
                        .response
                        .rect;
                    assert_eq!(drawn.width(), expected, "{selected} {labels}");
                    assert_eq!(drawn.height(), SEGMENTED_H);
                }
            });
            output.textures_delta.clear();
        }
    }

    /// Il banco dei tooltip: un contesto egui senza l'applicazione, con un orologio finto
    /// (un giro dura 1/60 s) e uno schermo di `size`.
    struct Bench {
        ctx: egui::Context,
        time: f64,
        size: Vec2,
        at: Option<Option<Pos2>>,
    }

    impl Bench {
        fn new(size: Vec2, delay: f32) -> Self {
            let ctx = egui::Context::default();
            crate::theme::install_fonts(&ctx);
            crate::theme::apply(&ctx, ThemeKind::Dark);
            ctx.all_styles_mut(|s| s.interaction.tooltip_delay = delay);
            Self {
                ctx,
                time: 0.0,
                size,
                at: None,
            }
        }

        /// Un giro con il puntatore in `at` (o fuori dalla finestra): `build` disegna gli
        /// elementi e chiede i loro tooltip.
        fn frame(&mut self, at: Option<Pos2>, build: &mut dyn FnMut(&mut Ui)) -> egui::FullOutput {
            self.time += 1.0 / 60.0;
            let mut input = egui::RawInput {
                screen_rect: Some(Rect::from_min_size(Pos2::ZERO, self.size)),
                time: Some(self.time),
                predicted_dt: 1.0 / 60.0,
                ..Default::default()
            };
            // Un evento solo quando il puntatore si muove, come un puntatore fermo vero.
            if self.at != Some(at) {
                self.at = Some(at);
                input.events.push(match at {
                    Some(p) => egui::Event::PointerMoved(p),
                    None => egui::Event::PointerGone,
                });
            }
            let mut out = self.ctx.run_ui(input, |ui| {
                build(ui);
                show_tips(ui.ctx());
            });
            out.textures_delta.clear();
            out
        }

        /// Giri senza movimento per `secs` secondi.
        fn wait(&mut self, at: Option<Pos2>, secs: f64, build: &mut dyn FnMut(&mut Ui)) {
            let until = self.time + secs;
            while self.time < until {
                self.frame(at, build);
            }
        }
    }

    /// Le forme di un disegno: i testi (con il loro posto) e i rettangoli.
    fn drawn(out: &egui::FullOutput) -> (Vec<(String, Rect)>, Vec<Rect>) {
        fn walk(shape: &egui::Shape, texts: &mut Vec<(String, Rect)>, rects: &mut Vec<Rect>) {
            match shape {
                egui::Shape::Vec(v) => v.iter().for_each(|s| walk(s, texts, rects)),
                egui::Shape::Text(t) => texts.push((
                    t.galley.text().to_string(),
                    t.galley.rect.translate(t.pos.to_vec2()),
                )),
                egui::Shape::Rect(_) => rects.push(shape.visual_bounding_rect()),
                _ => {}
            }
        }
        let (mut texts, mut rects) = (Vec::new(), Vec::new());
        for c in &out.shapes {
            walk(&c.shape, &mut texts, &mut rects);
        }
        (texts, rects)
    }

    fn has(out: &egui::FullOutput, text: &str) -> bool {
        drawn(out).0.iter().any(|(t, _)| t == text)
    }

    /// Il riquadro del tooltip con il testo `text`: il rettangolo più piccolo che lo
    /// contiene.
    fn tip_box(out: &egui::FullOutput, text: &str) -> Option<Rect> {
        let (texts, rects) = drawn(out);
        let written = texts.iter().find(|(t, _)| t == text)?.1;
        rects
            .into_iter()
            .filter(|r| r.contains_rect(written))
            .min_by(|a, b| a.area().total_cmp(&b.area()))
    }

    /// Un elemento di `rect` che ha il tooltip `text`.
    fn element(ui: &mut Ui, name: &str, rect: Rect, text: &str) -> Response {
        let response = ui.interact(rect, egui::Id::NULL.with(name), Sense::hover());
        tip(response, text.to_string())
    }

    const SMALL: Vec2 = vec2(1000.0, 640.0);

    /// Due elementi che si toccano, ognuno con il suo tooltip: il puntatore sta fermo
    /// sul primo (il tooltip si apre) e passa al secondo: a ogni giro del passaggio c'è
    /// il tooltip del secondo, mai un giro senza tooltip (un riquadro che sparisce per
    /// un giro e ricompare è un lampo).
    #[test]
    fn touching_elements_pass_the_tooltip_without_a_gap() {
        let mut bench = Bench::new(vec2(400.0, 300.0), 0.0);
        let mut build = |ui: &mut Ui| {
            element(
                ui,
                "a",
                Rect::from_min_size(Pos2::ZERO, vec2(60.0, 30.0)),
                "Primo",
            );
            element(
                ui,
                "b",
                Rect::from_min_size(egui::pos2(60.0, 0.0), vec2(60.0, 30.0)),
                "Secondo, più lungo",
            );
        };
        bench.frame(None, &mut build);
        for _ in 0..6 {
            bench.frame(Some(egui::pos2(30.0, 15.0)), &mut build);
        }
        assert!(
            has(
                &bench.frame(Some(egui::pos2(30.0, 15.0)), &mut build),
                "Primo"
            ),
            "il primo tooltip non si apre"
        );
        for n in 0..6 {
            let out = bench.frame(Some(egui::pos2(90.0, 15.0)), &mut build);
            assert!(
                has(&out, "Secondo, più lungo"),
                "giro {n} dopo il passaggio senza il tooltip del secondo"
            );
        }
    }

    /// Il ritardo è quello di egui: col puntatore fermo il tooltip non c'è prima della
    /// soglia e c'è dopo.
    #[test]
    fn the_tooltip_waits_for_the_delay() {
        let mut bench = Bench::new(vec2(400.0, 300.0), 0.5);
        let at = Some(egui::pos2(30.0, 15.0));
        let mut build = |ui: &mut Ui| {
            element(
                ui,
                "a",
                Rect::from_min_size(Pos2::ZERO, vec2(60.0, 30.0)),
                "Primo",
            );
        };
        bench.frame(None, &mut build);
        bench.frame(at, &mut build);
        bench.wait(at, 0.3, &mut build);
        assert!(
            !has(&bench.frame(at, &mut build), "Primo"),
            "prima della soglia"
        );
        bench.wait(at, 0.4, &mut build);
        assert!(has(&bench.frame(at, &mut build), "Primo"), "dopo la soglia");
    }

    /// Su un elemento spento il tooltip è il motivo, e si vede.
    #[test]
    fn a_disabled_element_still_says_why() {
        let mut bench = Bench::new(vec2(400.0, 300.0), 0.0);
        let at = Some(egui::pos2(30.0, 15.0));
        let mut build = |ui: &mut Ui| {
            ui.add_enabled_ui(false, |ui| {
                let response = ui.add_enabled(false, egui::Button::new("Scrivi"));
                tip(response, "Scrittura in corso");
            });
        };
        bench.frame(None, &mut build);
        bench.wait(at, 0.2, &mut build);
        assert!(has(&bench.frame(at, &mut build), "Scrittura in corso"));
    }

    /// L'elemento che sparisce (o la pagina che cambia) non lascia il suo tooltip: si
    /// mostra solo quello chiesto in questo giro.
    #[test]
    fn a_tooltip_does_not_outlive_its_element() {
        let mut bench = Bench::new(vec2(400.0, 300.0), 0.0);
        let at = Some(egui::pos2(30.0, 15.0));
        let rect = Rect::from_min_size(Pos2::ZERO, vec2(60.0, 30.0));
        bench.frame(None, &mut |_| {});
        bench.wait(at, 0.2, &mut |ui| {
            element(ui, "a", rect, "Primo");
        });
        assert!(has(
            &bench.frame(at, &mut |ui| {
                element(ui, "a", rect, "Primo");
            }),
            "Primo"
        ));
        let out = bench.frame(at, &mut |ui| {
            ui.interact(rect, egui::Id::NULL.with("a"), Sense::hover());
        });
        assert!(!has(&out, "Primo"), "il tooltip resta senza la richiesta");
        // Un'altra pagina, con un altro elemento nello stesso posto: un elemento nuovo
        // è sotto il puntatore dal giro dopo (egui conosce i posti del giro prima).
        let mut other = false;
        for _ in 0..3 {
            let out = bench.frame(at, &mut |ui| {
                element(ui, "altra", rect, "Altro");
            });
            assert!(
                !has(&out, "Primo"),
                "il tooltip della pagina di prima resta"
            );
            other |= has(&out, "Altro");
        }
        assert!(other, "il tooltip della pagina nuova non compare");
    }

    /// Più richieste sullo stesso elemento: vale la prima, e il riquadro è uno.
    #[test]
    fn the_first_request_on_an_element_wins() {
        let mut bench = Bench::new(vec2(400.0, 300.0), 0.0);
        let at = Some(egui::pos2(30.0, 15.0));
        let mut build = |ui: &mut Ui| {
            let r = element(
                ui,
                "a",
                Rect::from_min_size(Pos2::ZERO, vec2(60.0, 30.0)),
                "Primo",
            );
            tip(r, "Secondo");
        };
        bench.frame(None, &mut build);
        bench.wait(at, 0.2, &mut build);
        let out = bench.frame(at, &mut build);
        assert!(has(&out, "Primo") && !has(&out, "Secondo"));
    }

    const LONG: &str =
        "Un testo di spiegazione lungo, che va a capo su più righe e fa un riquadro \
        alto: serve a provare che il tooltip non esce dalla finestra e non copre l'elemento \
        che lo chiede, né il puntatore, vicino ai bordi in basso e a destra della finestra";

    /// Vicino ai bordi (in basso a destra della finestra minima) un tooltip lungo sta
    /// nella finestra e non copre né l'elemento né il puntatore.
    #[test]
    fn a_long_tooltip_near_the_edges_stays_inside_and_uncovered() {
        let screen = Rect::from_min_size(Pos2::ZERO, SMALL);
        // Sotto l'elemento: un elemento in basso a destra.
        let mut bench = Bench::new(SMALL, 0.0);
        let rect = Rect::from_min_size(egui::pos2(900.0, 600.0), vec2(90.0, 30.0));
        let at = Some(rect.center());
        let mut build = |ui: &mut Ui| {
            element(ui, "angolo", rect, LONG);
        };
        bench.frame(None, &mut build);
        bench.wait(at, 0.2, &mut build);
        let out = bench.frame(at, &mut build);
        let frame = tip_box(&out, LONG).expect("il tooltip si apre");
        assert!(
            screen.contains_rect(frame),
            "fuori dalla finestra: {frame:?}"
        );
        assert!(!frame.intersects(rect), "copre l'elemento: {frame:?}");
        // Sotto il puntatore: una riga larga come la tabella, nella metà bassa.
        let mut bench = Bench::new(SMALL, 0.0);
        let row = Rect::from_min_size(egui::pos2(250.0, 520.0), vec2(700.0, 30.0));
        let at = Some(egui::pos2(900.0, 535.0));
        let mut build = |ui: &mut Ui| {
            let r = ui.interact(row, egui::Id::NULL.with("riga"), Sense::hover());
            tip_at_pointer(r, LONG.to_string());
        };
        bench.frame(None, &mut build);
        bench.wait(at, 0.2, &mut build);
        let out = bench.frame(at, &mut build);
        let frame = tip_box(&out, LONG).expect("il tooltip si apre");
        assert!(
            screen.contains_rect(frame),
            "fuori dalla finestra: {frame:?}"
        );
        assert!(
            !frame.contains(egui::pos2(900.0, 535.0)),
            "copre il puntatore: {frame:?}"
        );
    }

    /// Passando da un testo corto a uno lungo vicino ai bordi il riquadro del primo giro
    /// è già quello definitivo (la misura del tooltip di prima non sposta il posto).
    #[test]
    fn a_longer_text_near_the_edge_does_not_jump_a_frame() {
        let mut bench = Bench::new(SMALL, 0.0);
        let mut build = |ui: &mut Ui| {
            element(
                ui,
                "a",
                Rect::from_min_size(egui::pos2(850.0, 580.0), vec2(60.0, 30.0)),
                "Corto",
            );
            element(
                ui,
                "b",
                Rect::from_min_size(egui::pos2(910.0, 580.0), vec2(60.0, 30.0)),
                LONG,
            );
        };
        bench.frame(None, &mut build);
        bench.wait(Some(egui::pos2(880.0, 595.0)), 0.2, &mut build);
        let jump = bench.frame(Some(egui::pos2(940.0, 595.0)), &mut build);
        let first = tip_box(&jump, LONG).expect("il tooltip lungo c'è subito");
        bench.wait(Some(egui::pos2(940.0, 595.0)), 0.2, &mut build);
        let later = bench.frame(Some(egui::pos2(940.0, 595.0)), &mut build);
        let settled = tip_box(&later, LONG).expect("il tooltip lungo resta");
        assert_eq!(first, settled, "il riquadro cambia dopo il primo giro");
    }

    /// I lettori di schermo: il testo del tooltip è la descrizione dell'elemento e, per un
    /// pulsante a sola icona, anche il suo nome (come con `on_hover_text`).
    #[test]
    fn the_tooltip_describes_an_icon_only_button_for_screen_readers() {
        let mut bench = Bench::new(vec2(400.0, 300.0), 0.0);
        bench.ctx.enable_accesskit();
        let mut build = |ui: &mut Ui| {
            let response = ui.interact(
                Rect::from_min_size(Pos2::ZERO, vec2(30.0, 30.0)),
                egui::Id::NULL.with("icona"),
                Sense::click(),
            );
            response.widget_info(|| egui::WidgetInfo::new(egui::Role::Button));
            tip(response, "Ingrandisci");
        };
        let out = bench.frame(None, &mut build);
        let update = out
            .platform_output
            .accesskit_update
            .expect("albero di accessibilità");
        let node = update
            .nodes
            .iter()
            .find(|(_, n)| n.description() == Some("Ingrandisci"))
            .map(|(_, n)| n)
            .expect("nessun nodo con la descrizione");
        assert_eq!(node.label(), Some("Ingrandisci"));
    }

    /// Nessun elemento ha un tooltip suo: tutti passano da `tip` (e `show_tips` ne mostra
    /// uno solo). `on_hover_text` e compagni, o un `Tooltip` o un `Popup` di tipo
    /// tooltip, fuori da qui rimetterebbero un riquadro per elemento, con il giro vuoto
    /// fra due elementi che si toccano. Un solo file è escluso, `widgets.rs` (il
    /// meccanismo), e una sola eccezione è ammessa, per file e forma esatti: la domanda
    /// «Clic non preso» della guardia dei pulsanti (`app::guard_at`), un riquadro sotto il
    /// puntatore per 3 s che non è il tooltip di nessun elemento (oggi nessun pulsante
    /// guardato ha un tooltip; chi gliene desse uno vedrebbe i due riquadri a puntatore
    /// sovrapposti per 3 s).
    #[test]
    fn every_tooltip_goes_through_the_single_mechanism() {
        const FORBIDDEN: [&str; 10] = [
            ".on_hover_text",
            ".on_disabled_hover_text",
            ".on_hover_ui",
            ".on_disabled_hover_ui",
            "::on_hover_",
            "Tooltip::",
            "Tooltip as ",
            "PopupKind::Tooltip",
            "show_tooltip(",
            "show_tooltip_",
        ];
        const ALLOWED: [(&str, &str); 1] = [("src/app.rs", "Tooltip::always_open")];
        fn walk(dir: &std::path::Path, found: &mut Vec<String>) {
            let Ok(entries) = std::fs::read_dir(dir) else {
                return;
            };
            for entry in entries.flatten() {
                let path = entry.path();
                let name = path
                    .to_string_lossy()
                    .replace(std::path::MAIN_SEPARATOR, "/");
                if path.is_dir() {
                    walk(&path, found);
                } else if name.ends_with(".rs") && !name.ends_with("src/widgets.rs") {
                    let Ok(text) = std::fs::read_to_string(&path) else {
                        continue;
                    };
                    for (n, line) in text.lines().enumerate() {
                        let code = line.trim_start();
                        let allowed = ALLOWED
                            .iter()
                            .any(|(file, form)| name.ends_with(file) && code.contains(form));
                        if !code.starts_with("//")
                            && !allowed
                            && FORBIDDEN.iter().any(|f| code.contains(f))
                        {
                            found.push(format!("{name}:{}", n + 1));
                        }
                    }
                }
            }
        }
        let src = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("src");
        let mut found = Vec::new();
        walk(&src, &mut found);
        assert!(
            found.is_empty(),
            "tooltip fuori da widgets::tip: {found:#?}"
        );
    }
}
