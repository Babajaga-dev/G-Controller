//! Le due barre del guscio: la barra in alto (titolo, contesto, pill, tema) e il piè
//! di pagina (collegamento, ultimo messaggio della scheda, valori del collegamento).
//! Nessun testo si accorcia: la barra in alto stringe le pill in un ordine fisso
//! finché il titolo ci sta intero, il contesto perde campi interi dalla fine, il
//! messaggio della scheda prende una riga sua e va a capo.

use eframe::egui::{
    self, pos2, vec2, Align, Frame, Layout, Margin, Panel, Rect, RichText, Ui, UiBuilder,
};
use gc_core::profile::Profile;

use crate::app::{Snapshot, VehicleView};
use crate::chrome::{
    arm_pill, battery_pill, firmware_text, firmware_warning, footer_value, gps_pill, link_numbers,
    mode_pill, status_text, streams_mark, FooterText, GpsForm, CLOCK_WIDEST, LINK_FIELDS,
};
use crate::conn::{sim_mark, state_mark, state_word};
use crate::theme::{Face, ThemeKind, Tokens};
use crate::widgets::{self, Icon};

pub const BAR_HEIGHT: f32 = 56.0;
pub const FOOTER_HEIGHT: f32 = 30.0;
/// Margine ai lati delle due barre.
const SIDE: i8 = 22;
/// Spazio tra il gruppo di sinistra e quello di destra della barra in alto, e tra il
/// titolo e il contesto.
const BAR_GAP: f32 = 14.0;
const PILL_GAP: f32 = 8.0;
/// Spazio tra i due gruppi del piè di pagina e tra i suoi valori.
const FOOTER_GAP: f32 = 18.0;
/// Spazio sopra la riga del messaggio della scheda, quando ne ha una sua.
const MESSAGE_PAD: f32 = 7.0;
/// Margine di sicurezza sulle misure del contesto: un campo che ci sta per meno di
/// così si tratta come se non ci stesse, così l'arrotondamento non lo taglia.
const FIT_SLACK: f32 = 1.0;
/// Lo spazio che il titolo deve avere libero dopo di sé: almeno 4 px (DESIGN.md,
/// Barra in alto), più 1 px per l'arrotondamento al pixel del testo. Con lo schermo al
/// 200 % e un'altra resa dei caratteri il titolo resta intero.
pub const TITLE_ROOM: f32 = 4.0;
const TITLE_MARGIN: f32 = TITLE_ROOM + 1.0;

/// Il titolo della pagina: intero e breve (quello del profilo, se la pagina ne ha uno;
/// altrimenti lo stesso).
#[derive(Clone, Copy)]
pub struct Title<'a> {
    pub full: &'a str,
    pub short: &'a str,
}

/// La riga di contesto della barra in alto, a campi separati da " · ". Si mostrano
/// campi interi, togliendoli dalla fine finché il resto ci sta; se non ci sta neanche
/// il primo, la riga sparisce.
pub struct Context {
    fields: Vec<String>,
    /// Quando il firmware non è un rilascio ufficiale: l'icona di avviso prima del
    /// primo campo (la versione, con il tipo in parole) e il suo tooltip.
    warning: Option<String>,
}

/// Lo spazio dell'icona di avviso del firmware prima del contesto: l'icona e la
/// distanza dal testo.
pub const CONTEXT_MARK: f32 = 14.0 + 6.0;

impl Context {
    /// I primi `n` campi, come si scrivono.
    fn text(&self, n: usize) -> String {
        self.fields[..n].join(" · ")
    }
}

/// Riga di contesto: la scheda col suo firmware solo se è collegata e risponde;
/// altrimenti, per primo, lo stato del collegamento.
pub fn context(profile: &Profile, snap: &Snapshot) -> Context {
    let board = [profile.board.frame.clone(), profile.board.battery.clone()];
    let fields = match &snap.vehicle {
        Some(v) => {
            let firmware = firmware_text(v.copter, v.firmware);
            let sysid = snap.link.target.map(|(sys, _)| format!("SYSID {sys}"));
            std::iter::once(firmware)
                .chain(board)
                .chain(sysid)
                .collect()
        }
        None => std::iter::once(state_word(&snap.link.state))
            .chain(board)
            .collect(),
    };
    let warning = snap
        .vehicle
        .as_ref()
        .and_then(|v| firmware_warning(v.firmware));
    Context { fields, warning }
}

/// Quanto la barra in alto stringe il gruppo di destra.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Fold {
    theme_labels: bool,
    short_title: bool,
    mode_word: bool,
    gps: GpsForm,
}

/// I passi, nell'ordine in cui si fanno finché il titolo ci sta intero: niente; il
/// selettore del tema con le sole icone; il titolo breve del profilo; la pill del modo
/// con l'interruttore a leva al posto della parola; il GPS con il nome breve del fix e
/// l'HDOP senza la parola; il GPS senza l'HDOP. La pill dell'armamento non si stringe mai.
const FOLDS: [Fold; FOLD_STEPS] = [
    Fold {
        theme_labels: true,
        short_title: false,
        mode_word: true,
        gps: GpsForm::Long,
    },
    Fold {
        theme_labels: false,
        short_title: false,
        mode_word: true,
        gps: GpsForm::Long,
    },
    Fold {
        theme_labels: false,
        short_title: true,
        mode_word: true,
        gps: GpsForm::Long,
    },
    Fold {
        theme_labels: false,
        short_title: true,
        mode_word: false,
        gps: GpsForm::Long,
    },
    Fold {
        theme_labels: false,
        short_title: true,
        mode_word: false,
        gps: GpsForm::Short,
    },
    Fold {
        theme_labels: false,
        short_title: true,
        mode_word: false,
        gps: GpsForm::NoHdop,
    },
];

/// Quanti sono i passi di `FOLDS`.
const FOLD_STEPS: usize = 6;

const THEME_OPTIONS: [(Option<Icon>, &str); 2] =
    [(Some(Icon::Moon), "Scuro"), (Some(Icon::Sun), "Chiaro")];

fn title_font() -> egui::FontId {
    Face::Semibold.font(21.0)
}

/// Le pill di modo, batteria, GPS e armamento nella forma di `fold`.
fn pills(ui: &mut Ui, t: &Tokens, vehicle: Option<&VehicleView>, fold: Fold) {
    ui.spacing_mut().item_spacing.x = PILL_GAP;
    mode_pill(
        ui,
        t,
        vehicle.and_then(|v| v.mode.as_deref()),
        fold.mode_word,
    );
    battery_pill(ui, t, vehicle.and_then(|v| v.battery_volt));
    gps_pill(
        ui,
        t,
        vehicle.and_then(|v| v.gps),
        vehicle.and_then(|v| v.hdop_good),
        fold.gps,
    );
    arm_pill(ui, t, vehicle.and_then(|v| v.armed));
}

/// Lo spazio che resterebbe libero dopo il titolo con ognuno dei passi di `FOLDS`, in
/// una barra larga `room`. Tutto si misura in questo passo (le pill in una parte
/// invisibile, il selettore con `segmented_width`) e sempre tutte le forme:
/// la scelta non dipende dalla larghezza ricordata dal disegno precedente, così il
/// passo rifatto da `bar` sceglie lo stesso e la barra si ferma; e le parti invisibili
/// sono sempre le stesse, così gli id dei controlli che seguono non cambiano quando
/// cambia il passo (un clic sul selettore non si perde).
fn fold_rooms(
    ui: &mut Ui,
    t: &Tokens,
    title: Title,
    vehicle: Option<&VehicleView>,
    selected: usize,
    room: f32,
) -> [f32; FOLD_STEPS] {
    let mut rooms = [0.0; FOLD_STEPS];
    for (n, fold) in FOLDS.into_iter().enumerate() {
        let salt = format!("pill-{n}");
        let pills = widgets::measure(ui, &salt, room, |ui| pills(ui, t, vehicle, fold)).x;
        let selector = widgets::segmented_width(ui, &THEME_OPTIONS, selected, fold.theme_labels);
        let shown = if fold.short_title {
            title.short
        } else {
            title.full
        };
        let width = ui
            .painter()
            .layout_no_wrap(shown.to_string(), title_font(), t.tx)
            .size()
            .x;
        rooms[n] = room - (pills + PILL_GAP + selector) - BAR_GAP - width;
    }
    rooms
}

/// Il primo passo di `FOLDS` che lascia al titolo il suo margine; se nessuno basta,
/// l'ultimo.
fn choose_fold(rooms: &[f32; FOLD_STEPS]) -> Fold {
    let n = rooms.iter().position(|free| *free >= TITLE_MARGIN);
    FOLDS[n.unwrap_or(FOLDS.len() - 1)]
}

/// La barra in alto: titolo e contesto a sinistra, pill e selettore di tema a destra.
/// Restituisce il tema, cambiato se si è scelto l'altro.
pub fn top_bar(
    ui: &mut Ui,
    t: &Tokens,
    title: Title,
    context: &Context,
    vehicle: Option<&VehicleView>,
    theme: ThemeKind,
) -> ThemeKind {
    let mut theme = theme;
    Panel::top("topbar")
        .exact_size(BAR_HEIGHT)
        .frame(
            Frame::new()
                .fill(t.panel)
                .inner_margin(Margin::symmetric(SIDE, 0)),
        )
        .show(ui, |ui| {
            let selected = usize::from(theme == ThemeKind::Light);
            let room = ui.available_width();
            let rooms = fold_rooms(ui, t, title, vehicle, selected, room);
            // Le prove leggono gli spazi misurati dalla barra stessa.
            #[cfg(test)]
            ui.ctx()
                .data_mut(|d| d.insert_temp(egui::Id::NULL.with(tests::ROOMS), rooms));
            let fold = choose_fold(&rooms);
            let shown = if fold.short_title {
                title.short
            } else {
                title.full
            };
            widgets::bar(
                ui,
                "topbar",
                BAR_GAP,
                |ui| {
                    ui.spacing_mut().item_spacing.x = BAR_GAP;
                    let text = RichText::new(shown).font(title_font()).color(t.tx);
                    let label = ui.add(egui::Label::new(text).truncate());
                    if shown != title.full {
                        widgets::tip(label, title.full);
                    }
                    context_line(ui, t, context);
                },
                |ui| {
                    pills(ui, t, vehicle, fold);
                    let labels = fold.theme_labels;
                    if let Some(i) = widgets::segmented(ui, t, &THEME_OPTIONS, selected, labels) {
                        theme = if i == 1 {
                            ThemeKind::Light
                        } else {
                            ThemeKind::Dark
                        };
                    }
                },
            );
        });
    theme
}

/// Il contesto nello spazio che resta dopo il titolo: i campi che ci stanno interi,
/// dall'inizio; quelli tolti restano nel tooltip.
fn context_line(ui: &mut Ui, t: &Tokens, context: &Context) {
    let font = Face::Body.font(13.0);
    let mark = if context.warning.is_some() {
        CONTEXT_MARK
    } else {
        0.0
    };
    let room = ui.available_width() - mark;
    let all = context.fields.len();
    let fits = |n: &usize| {
        let text = context.text(*n);
        ui.painter()
            .layout_no_wrap(text, font.clone(), t.tx2)
            .size()
            .x
            + FIT_SLACK
            <= room
    };
    if let Some(n) = (1..=all).rev().find(fits) {
        if let Some(warning) = &context.warning {
            ui.spacing_mut().item_spacing.x = CONTEXT_MARK - 14.0;
            widgets::tip(widgets::icon(ui, Icon::Alert, 14.0, t.warn), warning);
        }
        let text = RichText::new(context.text(n)).font(font).color(t.tx2);
        let response = ui.add(egui::Label::new(text).extend());
        if n < all {
            widgets::tip(response, context.text(all));
        }
    }
}

/// I valori del collegamento e l'ora, ognuno con il posto del suo valore più largo:
/// la larghezza del gruppo non cambia mai.
fn footer_values(ui: &mut Ui, t: &Tokens, snap: &Snapshot, now: &str) {
    ui.spacing_mut().item_spacing.x = FOOTER_GAP;
    let numbers = link_numbers(&snap.link, snap.vehicle.is_some());
    for (number, (prefix, widest, suffix)) in numbers.iter().zip(LINK_FIELDS) {
        footer_value(ui, t, [prefix, number, widest, suffix]);
    }
    footer_value(ui, t, ["", now, CLOCK_WIDEST, ""]);
}

/// Lo stato del collegamento, con il suo segno; con il simulatore la sua scritta
/// (i dati sono finti); da collegato, se la scheda non manda i messaggi richiesti o
/// i flussi non sono stati chiesti nel modo nuovo, il segno discreto che lo dice
/// (`streams_mark`).
fn footer_state(ui: &mut Ui, t: &Tokens, snap: &Snapshot) {
    ui.spacing_mut().item_spacing.x = 7.0;
    state_mark(ui, t, &snap.link);
    ui.label(
        RichText::new(state_word(&snap.link.state))
            .font(Face::Semibold.font(12.0))
            .color(t.tx),
    );
    if snap.simulated {
        sim_mark(ui, t);
    }
    let mark = snap
        .vehicle
        .as_ref()
        .and_then(|_| streams_mark(snap.link.streams, snap.link.streams_silent));
    if let Some((word, tip)) = mark {
        ui.add_space(4.0);
        widgets::icon(ui, Icon::Alert, 14.0, t.warn);
        let label = ui.label(RichText::new(word).font(Face::Body.font(12.0)).color(t.tx2));
        widgets::tip(label, tip);
    }
}

/// L'ultimo messaggio della scheda (o che non ce ne sono), intero.
fn footer_message(ui: &mut Ui, t: &Tokens, snap: &Snapshot, wrap: bool) {
    ui.spacing_mut().item_spacing.x = 7.0;
    let v = snap.vehicle.as_ref();
    let footer = FooterText {
        text: v.and_then(|v| v.last_text.as_ref()),
        only_before: v.is_some_and(|v| v.only_before),
        live: v.is_some(),
        now: snap.now,
    };
    status_text(ui, t, &footer, wrap);
}

/// Il piè di pagina: stato del collegamento e ultimo messaggio della scheda a
/// sinistra; msg/s, heartbeat, perdite e l'ora `now` a destra. Quando il messaggio non
/// ci sta intero accanto ai valori prende una riga sua sopra, a tutta larghezza, e va
/// a capo se serve: il piè di pagina cresce. Restituisce l'altezza usata.
pub fn footer(ui: &mut Ui, t: &Tokens, snap: &Snapshot, now: &str) -> f32 {
    let inner = ui.available_width() - 2.0 * f32::from(SIDE);
    let right = widgets::measure(ui, "piede-valori", inner, |ui| {
        footer_values(ui, t, snap, now)
    })
    .x;
    let left = widgets::measure(ui, "piede-stato", inner, |ui| {
        footer_state(ui, t, snap);
        ui.add_space(11.0);
        footer_message(ui, t, snap, false);
    })
    .x;
    let own_row = left + FOOTER_GAP + right > inner;
    // Si misura sempre, anche quando non serve: le parti invisibili restano le stesse.
    let wrapped = widgets::measure(ui, "piede-messaggio", inner, |ui| {
        footer_message(ui, t, snap, true);
    })
    .y;
    let message = if own_row { wrapped } else { 0.0 };
    let height = if own_row {
        FOOTER_HEIGHT + MESSAGE_PAD + message
    } else {
        FOOTER_HEIGHT
    };
    Panel::bottom("footer")
        .exact_size(height)
        .frame(
            Frame::new()
                .fill(t.panel)
                .inner_margin(Margin::symmetric(SIDE, 0)),
        )
        .show(ui, |ui| {
            let full = ui.max_rect();
            if own_row {
                let row = Rect::from_min_max(
                    full.min + vec2(0.0, MESSAGE_PAD),
                    pos2(full.right(), full.bottom() - FOOTER_HEIGHT),
                );
                let mut row = ui.new_child(
                    UiBuilder::new()
                        .max_rect(row)
                        .layout(Layout::left_to_right(Align::TOP)),
                );
                footer_message(&mut row, t, snap, true);
            }
            let strip =
                Rect::from_min_max(pos2(full.left(), full.bottom() - FOOTER_HEIGHT), full.max);
            let mut strip = ui.new_child(
                UiBuilder::new()
                    .id_salt("piede-riga")
                    .max_rect(strip)
                    .layout(Layout::left_to_right(Align::Center)),
            );
            widgets::bar(
                &mut strip,
                "footer",
                FOOTER_GAP,
                |ui| {
                    footer_state(ui, t, snap);
                    if !own_row {
                        ui.add_space(11.0);
                        footer_message(ui, t, snap, false);
                    }
                },
                |ui| footer_values(ui, t, snap, now),
            );
        });
    height
}

#[cfg(test)]
mod tests {
    use std::sync::OnceLock;
    use std::time::{Duration, SystemTime};

    use egui::{Color32, Pos2};
    use gc_core::link::{LinkState, LinkStats, StreamRequest};
    use gc_core::modes::copter_mode_name;
    use gc_core::transport::LinkError;
    use gc_core::vehicle::{Firmware, FirmwareKind, Gps, StatusText};
    use mavlink::dialects::ardupilotmega::MavType;

    use super::*;
    use crate::app::{nav_entries, RAIL_WIDTH};
    use crate::chrome::{fix_name, short_fix_name};
    use crate::testkit::{self, Drawn};
    use crate::theme;

    /// Il profilo si legge una volta sola: i disegni sono migliaia.
    fn profile() -> &'static Profile {
        static PROFILE: OnceLock<Profile> = OnceLock::new();
        PROFILE.get_or_init(Profile::embedded)
    }

    /// La chiave con cui la barra lascia alle prove lo spazio di ogni passo.
    pub(super) const ROOMS: &str = "spazio-dei-passi";

    const SCREEN_H: f32 = 400.0;
    const NOW: &str = "12:34:56";
    /// Le finestre provate sempre: la minima, attorno ai 1076 px (dove la vecchia soglia
    /// fissa del selettore lasciava al titolo meno spazio che mai) e quella di partenza.
    const FIXED: [f32; 5] = [1000.0, 1075.0, 1076.0, 1077.0, 1360.0];
    /// Il passo della griglia su cui si cercano le soglie, da 1000 a 1400 px.
    const GRID: f32 = 25.0;
    /// Attorno a ogni soglia si prova a passi di 0,25 px (uno schermo al 200 % ha
    /// finestre larghe mezzo punto) per 1,5 px da ogni parte.
    const NEAR: f32 = 1.5;
    const STEP: f32 = 0.25;

    /// Un messaggio vero della scheda (ArduCopter), uno di 50 caratteri e uno lungo.
    const MESSAGES: [&str; 3] = [
        "PreArm: 3D Accel calibration needed",
        "PreArm: Compass offsets too high, check the motors",
        "PreArm: Battery 1 below minimum arming voltage, check the battery and the \
         BATT_ARM_VOLT parameter before arming again",
    ];

    /// Un disegno del guscio senza la pagina.
    struct Shot {
        texts: Vec<Drawn>,
        frames: Vec<Rect>,
        passes: usize,
        footer: f32,
        /// Le larghezze dei primi 1, 2, … campi del contesto.
        context: Vec<f32>,
        /// Lo spazio dopo il titolo con ognuno dei passi, come l'ha misurato la barra.
        rooms: [f32; FOLD_STEPS],
    }

    impl Shot {
        fn top(&self) -> impl Iterator<Item = &Drawn> {
            self.texts.iter().filter(|d| d.rect.center().y < BAR_HEIGHT)
        }

        fn bottom(&self) -> impl Iterator<Item = &Drawn> {
            let top = SCREEN_H - self.footer;
            self.texts.iter().filter(move |d| d.rect.center().y > top)
        }

        /// Le cornici della barra in alto (pill, selettore), senza il fondo.
        fn top_frames(&self) -> Vec<Rect> {
            self.frames
                .iter()
                .copied()
                .filter(|f| f.center().y < BAR_HEIGHT && f.height() < BAR_HEIGHT - 1.0)
                .collect()
        }

        /// Il bordo sinistro del gruppo di destra della barra in alto.
        fn pills_left(&self) -> f32 {
            self.top_frames()
                .iter()
                .map(|f| f.left())
                .fold(f32::INFINITY, f32::min)
        }

        /// Quello che si vede, per riconoscere dove la disposizione cambia.
        fn signature(&self) -> (Vec<String>, u32) {
            let mut texts: Vec<String> = self.texts.iter().map(|d| d.text.clone()).collect();
            texts.sort();
            (texts, self.footer.round() as u32)
        }
    }

    fn draw(
        ctx: &egui::Context,
        width: f32,
        kind: ThemeKind,
        title: Title,
        snap: &Snapshot,
    ) -> Shot {
        let ppp = testkit::ppp(ctx);
        let mut input = egui::RawInput {
            screen_rect: Some(Rect::from_min_size(pos2(0.0, 0.0), vec2(width, SCREEN_H))),
            ..Default::default()
        };
        let viewport = input.viewports.entry(egui::ViewportId::ROOT).or_default();
        viewport.native_pixels_per_point = Some(ppp);
        let t = theme::tokens(kind);
        let context = context(profile(), snap);
        let mut footer_h = 0.0;
        let mut widths = Vec::new();
        let mut output = ctx.run_ui(input, |ui| {
            crate::app::rail_panel(RAIL_WIDTH)
                .frame(Frame::NONE)
                .show(ui, |_| {});
            top_bar(ui, &t, title, &context, snap.vehicle.as_ref(), kind);
            footer_h = footer(ui, &t, snap, NOW);
            widths = (1..=context.fields.len())
                .map(|n| {
                    ui.painter()
                        .layout_no_wrap(context.text(n), Face::Body.font(13.0), t.tx2)
                        .size()
                        .x
                })
                .collect();
        });
        output.textures_delta.clear();
        // La scala è davvero quella chiesta: le prove alle scale frazionarie non sono
        // copie di quella a 1:1.
        assert_eq!(ctx.pixels_per_point(), ppp, "scala dello schermo");
        let rooms = ctx.data(|d| d.get_temp::<[f32; FOLD_STEPS]>(egui::Id::NULL.with(ROOMS)));
        let rooms = rooms.expect("la barra non ha lasciato le sue misure");
        let found = testkit::shapes(&output.shapes);
        Shot {
            texts: found.texts,
            frames: found.frames,
            passes: output.platform_output.num_completed_passes,
            footer: footer_h,
            context: widths,
            rooms,
        }
    }

    /// Un disegno a regime: il primo può essere quello subito dopo un cambio (di stato,
    /// di finestra), il secondo è quello fermo; devono mostrare la stessa cosa.
    fn settle(
        ctx: &egui::Context,
        width: f32,
        kind: ThemeKind,
        title: Title,
        snap: &Snapshot,
        case: &str,
    ) -> Shot {
        let first = draw(ctx, width, kind, title, snap);
        let shot = draw(ctx, width, kind, title, snap);
        assert_eq!(
            first.texts, shot.texts,
            "{case}: il primo disegno è diverso da quello fermo"
        );
        shot
    }

    /// Nessun testo esce dalla sua barra, si accorcia o si sovrappone a un altro.
    fn check_texts<'a>(texts: impl Iterator<Item = &'a Drawn>, bar: Rect, case: &str) {
        let texts: Vec<&Drawn> = texts.collect();
        let shown: Vec<&str> = texts.iter().map(|d| d.text.as_str()).collect();
        assert!(!texts.is_empty(), "{case}: nessun testo");
        for d in &texts {
            assert!(!d.elided, "{case}: \"{}\" è accorciato", d.text);
            assert!(
                bar.expand(0.5).contains_rect(d.rect),
                "{case}: \"{}\" esce dalla barra ({:?} fuori da {bar:?}); {shown:?}",
                d.text,
                d.rect
            );
        }
        for (i, a) in texts.iter().enumerate() {
            for b in &texts[i + 1..] {
                assert!(
                    !a.rect.shrink(0.5).intersects(b.rect.shrink(0.5)),
                    "{case}: \"{}\" si sovrappone a \"{}\"; {shown:?}",
                    a.text,
                    b.text
                );
            }
        }
    }

    /// Le regole della barra in alto e del piè di pagina su un disegno. Restituisce se
    /// la riga di contesto c'è.
    fn check(shot: &Shot, width: f32, title: Title, snap: &Snapshot, case: &str) -> bool {
        check_with(shot, width, title, snap, case, true)
    }

    /// Come `check`; con `fold` falso non controlla il passo della barra (nei cambi di
    /// stato basta che il primo disegno sia uguale a quello fermo).
    fn check_with(
        shot: &Shot,
        width: f32,
        title: Title,
        snap: &Snapshot,
        case: &str,
        fold: bool,
    ) -> bool {
        let left = RAIL_WIDTH + f32::from(SIDE);
        let right = width - f32::from(SIDE);
        let top = Rect::from_min_max(pos2(left, 0.0), pos2(right, BAR_HEIGHT));
        check_texts(shot.top(), top, case);
        let bottom = Rect::from_min_max(pos2(left, SCREEN_H - shot.footer), pos2(right, SCREEN_H));
        check_texts(shot.bottom(), bottom, case);
        // Nessun testo a cavallo del bordo di una pill o del selettore.
        let frames = shot.top_frames();
        for d in shot.top() {
            for f in &frames {
                let inside = f.expand(0.5).contains_rect(d.rect);
                let apart = !f.shrink(0.5).intersects(d.rect);
                assert!(
                    inside || apart,
                    "{case}: \"{}\" attraversa una cornice",
                    d.text
                );
            }
        }
        // Il titolo, intero o breve, c'è e non si accorcia.
        let shown = shot
            .top()
            .find(|d| d.text == title.full || d.text == title.short)
            .unwrap_or_else(|| panic!("{case}: manca il titolo"));
        let free = shot.pills_left() - BAR_GAP - shown.rect.right();
        assert!(
            free >= TITLE_ROOM,
            "{case}: dopo il titolo \"{}\" restano {free} px",
            shown.text
        );
        if fold {
            check_fold(shot, title, snap, shown, free, case);
        }
        // Il contesto: i primi campi interi, quanti ne stanno.
        let context = context(profile(), snap);
        let all = context.fields.len();
        let free: Vec<&Drawn> = shot
            .top()
            .filter(|d| !std::ptr::eq(*d, shown))
            .filter(|d| !frames.iter().any(|f| f.contains_rect(d.rect)))
            .collect();
        assert!(free.len() <= 1, "{case}: testi fuori posto {free:?}");
        let mark = if context.warning.is_some() {
            CONTEXT_MARK
        } else {
            0.0
        };
        let room = shot.pills_left() - BAR_GAP - (shown.rect.right() + BAR_GAP) - mark;
        let fit = |n: usize| shot.context[n - 1] + FIT_SLACK <= room;
        let near = |n: usize| (shot.context[n - 1] + FIT_SLACK - room).abs() < 0.5;
        match free.first() {
            Some(d) => {
                let n = (1..=all)
                    .find(|n| context.text(*n) == d.text)
                    .unwrap_or_else(|| {
                        panic!("{case}: contesto con un campo tagliato: \"{}\"", d.text)
                    });
                assert!(
                    n == all || !fit(n + 1) || near(n + 1),
                    "{case}: il contesto lascia fuori un campo che ci stava"
                );
                if snap.vehicle.is_none() {
                    assert!(d.text.starts_with(&state_word(&snap.link.state)), "{case}");
                }
                true
            }
            None => {
                assert!(
                    !fit(1) || near(1),
                    "{case}: manca il contesto, ma il primo campo ci stava"
                );
                false
            }
        }
    }

    /// La barra stringe il minimo, nell'ordine: il passo che si vede è il primo che
    /// lascia al titolo il suo margine (quelli prima non bastano), e lo spazio misurato
    /// a parte per quel passo è quello che resta davvero sullo schermo.
    fn check_fold(
        shot: &Shot,
        title: Title,
        snap: &Snapshot,
        shown: &Drawn,
        free: f32,
        case: &str,
    ) {
        let has = |text: &str| shot.top().any(|d| d.text == text);
        let gps = snap.vehicle.as_ref().and_then(|v| v.gps);
        let looks_like = |fold: &Fold| {
            let title = if fold.short_title {
                title.short
            } else {
                title.full
            };
            let gps = gps.is_none_or(|g| {
                let short = has(&format!("{} ", short_fix_name(g.fix)));
                let long = has(&format!("{} · ", fix_name(g.fix)));
                let shape = (short, long, has("· HDOP "), has("· "));
                shape
                    == match fold.gps {
                        GpsForm::Long => (false, true, true, false),
                        GpsForm::Short => (true, false, false, true),
                        GpsForm::NoHdop => (true, false, false, false),
                    }
            });
            has("Scuro") == fold.theme_labels
                && shown.text == title
                && has("Modo") == fold.mode_word
                && gps
        };
        // Il passo giusto è il primo con il margine: tutti quelli prima non lo hanno.
        let n = shot.rooms.iter().position(|r| *r >= TITLE_MARGIN);
        let n = n.unwrap_or_else(|| panic!("{case}: nessun passo basta, {:?}", shot.rooms));
        assert!(
            looks_like(&FOLDS[n]),
            "{case}: la barra non mostra il passo {n}, il primo che basta ({:?})",
            shot.rooms
        );
        assert!(
            (free - shot.rooms[n]).abs() < 1.0,
            "{case}: dopo il titolo {free} px, misurati {}",
            shot.rooms[n]
        );
    }

    /// Il messaggio della scheda si legge intero (anche se va a capo).
    /// Con testi solo di prima del ritorno, la frase che lo dice; con un messaggio, la
    /// sua ora (con la data se è di un altro giorno).
    fn check_message(shot: &Shot, snap: &Snapshot, case: &str) {
        let squeeze = |s: &str| s.split_whitespace().collect::<String>();
        let has = |s: &str| shot.bottom().any(|d| squeeze(&d.text) == squeeze(s));
        let Some(v) = snap.vehicle.as_ref() else {
            return;
        };
        let Some(text) = v.last_text.as_ref() else {
            let phrase = if v.only_before {
                crate::chrome::NO_MESSAGES_SINCE_RETURN
            } else {
                widgets::NO_MESSAGES
            };
            assert!(has(phrase), "{case}: manca \"{phrase}\"");
            return;
        };
        assert!(
            has(&text.text),
            "{case}: il messaggio della scheda non si legge intero"
        );
        let at = crate::fmt::stamp(text.at, snap.now);
        assert!(has(&at), "{case}: manca l'ora \"{at}\"");
    }

    fn link(state: LinkState) -> LinkStats {
        LinkStats {
            state,
            target: Some((255, 1)),
            heartbeat_age: Some(Duration::from_millis(2_900)),
            msgs_per_sec: 9999.0,
            loss_percent: 99.6,
            ..LinkStats::default()
        }
    }

    /// Il GPS della copia, per cambiarne un valore.
    fn gps_of(s: &mut Snapshot) -> &mut Gps {
        s.vehicle
            .as_mut()
            .and_then(|v| v.gps.as_mut())
            .expect("GPS")
    }

    fn connected(mode: &'static str, armed: bool, gps: (u8, Option<u8>)) -> Snapshot {
        Snapshot {
            link: link(LinkState::Connected),
            vehicle: Some(VehicleView {
                mode: Some(mode.to_string()),
                custom_mode: None,
                copter: Some(true),
                mav_type: Some(MavType::MAV_TYPE_QUADROTOR),
                armed: Some(armed),
                firmware: Some(Firmware {
                    major: 4,
                    minor: 10,
                    patch: 10,
                    kind: FirmwareKind::Official,
                }),
                battery_volt: Some(25.2),
                // L'HDOP più largo del suo posto, sopra la soglia: in rosso.
                gps: Some(Gps {
                    fix: gps.0,
                    sats: gps.1,
                    hdop: Some(99.99),
                }),
                hdop_good: Some(1.4),
                last_text: None,
                only_before: false,
            }),
            pieces: None,
            now: now_at(),
            arm_epoch: 1,
            arm_events: u32::from(armed),
            arm_facts: crate::app::ArmFacts {
                connected: true,
                armed,
                by_test: false,
            },
            simulated: false,
            mag_phase: gc_core::calib::mag::MagPhase::Idle,
        }
    }

    /// L'ora dei messaggi delle prove: un'ora fissa, con i secondi diversi da quelli
    /// di `NOW`, nello stesso giorno di `now_at`.
    fn message_at() -> SystemTime {
        SystemTime::UNIX_EPOCH + Duration::from_secs(36_007)
    }
    /// L'ora delle copie delle prove: un minuto dopo i messaggi.
    fn now_at() -> SystemTime {
        SystemTime::UNIX_EPOCH + Duration::from_secs(36_067)
    }

    fn with_message(mut snap: Snapshot, severity: u8, text: &str) -> Snapshot {
        if let Some(v) = snap.vehicle.as_mut() {
            let at = message_at();
            v.last_text = Some(StatusText {
                // Un'ora fissa, con i secondi diversi da quelli di `NOW`.
                at,
                first_at: at,
                count: 1,
                severity,
                text: text.to_string(),
                arrived: std::time::Instant::now(),
                board_ms: None,
            });
        }
        snap
    }

    fn unlinked() -> Vec<Snapshot> {
        [
            LinkState::Disconnected,
            LinkState::Connecting,
            LinkState::WaitingForVehicle,
            LinkState::Lost,
            LinkState::Failed(LinkError::Other("porta chiusa".into())),
        ]
        .into_iter()
        .map(|state| Snapshot {
            link: link(state),
            vehicle: None,
            pieces: None,
            now: now_at(),
            arm_epoch: 0,
            arm_events: 0,
            arm_facts: crate::app::ArmFacts::default(),
            simulated: false,
            mag_phase: gc_core::calib::mag::MagPhase::Idle,
        })
        .collect()
    }

    /// Un contesto egui con i caratteri caricati, nel tema scelto.
    fn egui_for(kind: ThemeKind) -> egui::Context {
        testkit::context(kind, 1.0)
    }

    /// Lo stesso su uno schermo con `ppp` pixel per punto (1,25, 1,5 e 2 sono le
    /// scale frazionarie di Windows).
    fn egui_at(kind: ThemeKind, ppp: f32) -> egui::Context {
        testkit::context(kind, ppp)
    }

    /// Il modo di un veicolo che non è di ArduCopter con il numero più grande che
    /// l'heartbeat può portare.
    const NUMBERED_WIDEST: &str = "modo 4294967295";

    #[test]
    fn the_widest_numbered_mode_is_what_the_pill_writes_for_u32_max() {
        let text = crate::chrome::mode_text(Some(false), None, Some(u32::MAX));
        assert_eq!(text.as_deref(), Some(NUMBERED_WIDEST));
    }

    /// Il modo di volo più largo fra tutti quelli che il codice sa scrivere (anche
    /// quelli degli elicotteri e "modo N" col numero più grande), misurato con il
    /// carattere della pill.
    fn widest_mode(ctx: &egui::Context) -> &'static str {
        let mut widest = ("", 0.0);
        let mut output = ctx.run_ui(Default::default(), |ui| {
            let names = (0..=40).filter_map(copter_mode_name);
            for name in names.chain([NUMBERED_WIDEST]) {
                let w = ui
                    .painter()
                    .layout_no_wrap(name.to_string(), Face::Semibold.font(13.0), Color32::WHITE)
                    .size()
                    .x;
                if w > widest.1 {
                    widest = (name, w);
                }
            }
        });
        output.textures_delta.clear();
        widest.0
    }

    /// I valori del banco (disarmato, GPS senza fix), uno armato e quelli più larghi:
    /// il modo più largo, armato e disarmato, ogni fix con 99 satelliti.
    fn connected_cases(mode: &'static str) -> Vec<Snapshot> {
        let mut cases = vec![
            connected("Stabilize", false, (1, Some(0))),
            connected("AltHold", false, (1, None)),
            connected("Loiter", true, (3, Some(12))),
        ];
        for armed in [false, true] {
            for fix in 0..=7 {
                cases.push(connected(mode, armed, (fix, Some(99))));
            }
        }
        cases.extend(odd_cases(mode));
        cases
    }

    /// I casi delle aggiunte: il firmware che non è un rilascio (con l'icona e il tipo
    /// in parole, il più lungo), un veicolo che non è di ArduCopter ("modo N"), il tipo
    /// del veicolo e la versione non ancora arrivati, i flussi chiesti nel modo vecchio
    /// o senza risposta e la scheda che non manda i messaggi richiesti (il segno
    /// del piè di pagina).
    fn odd_cases(mode: &'static str) -> Vec<Snapshot> {
        let mut dev = connected(mode, false, (5, Some(99)));
        if let Some(v) = dev.vehicle.as_mut() {
            v.firmware = v.firmware.map(|f| Firmware {
                // " beta 64": il tipo con il numero più lungo.
                kind: FirmwareKind::Beta(63),
                ..f
            });
        }
        let mut plane = connected(NUMBERED_WIDEST, true, (5, Some(99)));
        if let Some(v) = plane.vehicle.as_mut() {
            v.copter = Some(false);
            v.mav_type = Some(MavType::MAV_TYPE_FIXED_WING);
        }
        let mut early = connected("Stabilize", false, (1, None));
        if let Some(v) = early.vehicle.as_mut() {
            v.mode = None;
            v.copter = None;
            v.mav_type = None;
            v.armed = None;
            v.firmware = None;
        }
        let mut legacy = connected(mode, false, (5, Some(99)));
        legacy.link.streams = StreamRequest::Legacy;
        let mut unanswered = with_message(connected(mode, false, (5, Some(99))), 4, MESSAGES[1]);
        unanswered.link.streams = StreamRequest::Unanswered;
        let mut silent = with_message(connected(mode, false, (5, Some(99))), 4, MESSAGES[1]);
        silent.link.streams = StreamRequest::Intervals;
        silent.link.streams_silent = true;
        vec![dev, plane, early, legacy, unanswered, silent]
    }

    /// I titoli di tutte le pagine, interi e brevi, in ordine e senza doppi.
    fn titles() -> Vec<(String, String)> {
        let mut titles: Vec<(String, String)> = nav_entries(profile())
            .into_iter()
            .map(|e| (e.title, e.short))
            .collect();
        titles.sort();
        titles.dedup();
        titles
    }

    fn title(pair: &(String, String)) -> Title<'_> {
        Title {
            full: &pair.0,
            short: &pair.1,
        }
    }

    /// Le larghezze da provare per una disposizione: la griglia, quelle fisse e,
    /// attorno a ogni soglia trovata per bisezione (dove cambia quello che si vede),
    /// ±3 px a passi di 0,25 px. Ogni disegno si controlla.
    fn sweep(
        ctx: &egui::Context,
        kind: ThemeKind,
        title: Title,
        snap: &Snapshot,
        seen: &mut [bool; 2],
    ) {
        let state = state_word(&snap.link.state);
        let mut at = |width: f32| {
            let case = format!("{width} px, {kind:?}, {state}, \"{}\"", title.full);
            let shot = settle(ctx, width, kind, title, snap, &case);
            let present = check(&shot, width, title, snap, &case);
            check_message(&shot, snap, &case);
            seen[usize::from(present)] = true;
            shot.signature()
        };
        // Per cercare la soglia basta quello che si vede: un disegno solo.
        let look = |width: f32| draw(ctx, width, kind, title, snap).signature();
        let mut widths: Vec<f32> = (0..=16).map(|i| 1000.0 + GRID * i as f32).collect();
        widths.extend(FIXED);
        widths.sort_by(f32::total_cmp);
        widths.dedup();
        let signs: Vec<_> = widths.iter().map(|w| at(*w)).collect();
        for (pair, sign) in widths.windows(2).zip(signs.windows(2)) {
            // In una cella della griglia possono esserci più soglie: dopo ognuna si
            // riparte da dove finiscono i controlli, finché si arriva al bordo destro.
            let (mut from, mut seen_sign) = (pair[0], sign[0].clone());
            while seen_sign != sign[1] && from < pair[1] {
                let (mut lo, mut hi) = (from, pair[1]);
                while hi - lo > STEP {
                    let mid = (lo + hi) / 2.0;
                    if look(mid) == seen_sign {
                        lo = mid;
                    } else {
                        hi = mid;
                    }
                }
                let mut w = (hi - NEAR).max(1000.0);
                // La bisezione può aver rifatto il passo per più disegni di fila, ed egui
                // lo scrive sullo schermo anche nel disegno dopo: due disegni di riposo.
                look(w);
                look(w);
                let mut last = seen_sign.clone();
                while w <= hi + NEAR {
                    last = at(w);
                    w += STEP;
                }
                from = w - STEP;
                seen_sign = last;
            }
        }
    }

    /// I gruppi di casi della scansione, uno per prova, così le prove girano in
    /// parallelo.
    #[derive(Clone, Copy, PartialEq)]
    enum Group {
        /// I cinque stati senza veicolo, con i titoli di posto pari.
        UnlinkedEven,
        /// I cinque stati senza veicolo, con i titoli di posto dispari.
        UnlinkedOdd,
        /// I valori del banco, disarmato.
        Bench,
        /// Uno armato e un messaggio della scheda.
        BenchArmed,
        /// Il modo più largo, disarmato e armato, senza fix.
        WidestNoFix,
        /// Il modo più largo, disarmato e armato, con l'RTK float.
        WidestFloat,
    }

    fn sweep_cases(kind: ThemeKind, group: Group) {
        let ctx = egui_for(kind);
        let mode = widest_mode(&ctx);
        let cases = match group {
            Group::UnlinkedEven | Group::UnlinkedOdd => unlinked(),
            Group::Bench => vec![
                connected("Stabilize", false, (1, Some(0))),
                connected("AltHold", false, (1, None)),
            ],
            Group::BenchArmed => vec![
                connected("Loiter", true, (3, Some(12))),
                with_message(connected("Stabilize", false, (1, Some(0))), 4, MESSAGES[0]),
            ],
            Group::WidestNoFix => vec![
                connected(mode, false, (0, Some(99))),
                connected(mode, true, (1, Some(99))),
            ],
            Group::WidestFloat => vec![
                connected(mode, false, (5, Some(99))),
                connected(mode, true, (5, Some(99))),
            ],
        };
        let mut seen = [false; 2];
        let titles: Vec<(String, String)> = titles()
            .into_iter()
            .enumerate()
            .filter(|(i, _)| match group {
                Group::UnlinkedEven => i % 2 == 0,
                Group::UnlinkedOdd => i % 2 == 1,
                _ => true,
            })
            .map(|(_, pair)| pair)
            .collect();
        for snap in &cases {
            // Il messaggio della scheda sta nel piè di pagina, che non dipende dal titolo,
            // e la barra in alto non lo legge: basta un titolo.
            let has_message = snap.vehicle.as_ref().is_some_and(|v| v.last_text.is_some());
            let titles = if has_message {
                &titles[..1]
            } else {
                &titles[..]
            };
            for pair in titles {
                sweep(&ctx, kind, title(pair), snap, &mut seen);
            }
        }
        // Le regole del contesto si sono viste all'opera: la riga c'è stata e non c'è stata.
        if matches!(group, Group::UnlinkedEven | Group::UnlinkedOdd) {
            assert_eq!(
                seen,
                [true, true],
                "contesto sempre assente o sempre presente"
            );
        }
    }

    macro_rules! sweep_tests {
        ($($name:ident: $kind:ident, $group:ident;)*) => {$(
            #[test]
            fn $name() {
                sweep_cases(ThemeKind::$kind, Group::$group);
            }
        )*};
    }

    sweep_tests! {
        sweep_unlinked_even_dark: Dark, UnlinkedEven;
        sweep_unlinked_even_light: Light, UnlinkedEven;
        sweep_unlinked_odd_dark: Dark, UnlinkedOdd;
        sweep_unlinked_odd_light: Light, UnlinkedOdd;
        sweep_bench_dark: Dark, Bench;
        sweep_bench_light: Light, Bench;
        sweep_bench_armed_dark: Dark, BenchArmed;
        sweep_bench_armed_light: Light, BenchArmed;
        sweep_widest_no_fix_dark: Dark, WidestNoFix;
        sweep_widest_no_fix_light: Light, WidestNoFix;
        sweep_widest_float_dark: Dark, WidestFloat;
        sweep_widest_float_light: Light, WidestFloat;
    }

    /// Ogni stato con tutti i titoli alle finestre fisse; e i cambi di stato su tre
    /// titoli (il più corto, uno di mezzo, il più lungo), arrivando dalla barra più
    /// larga e da quella più stretta, misurate: ogni disegno si controlla e il primo
    /// dopo il cambio è uguale a quello fermo.
    fn every_state(kind: ThemeKind, ppp: f32, widths: &[f32]) {
        let ctx = egui_at(kind, ppp);
        let mut cases = unlinked();
        cases.extend(connected_cases(widest_mode(&ctx)));
        let titles = titles();
        let mut by_length: Vec<&(String, String)> = titles.iter().collect();
        by_length.sort_by_key(|p| p.0.chars().count());
        let three = [
            by_length[0],
            by_length[by_length.len() / 2],
            by_length[by_length.len() - 1],
        ];
        for &width in widths {
            for pair in &titles {
                for snap in &cases {
                    let state = state_word(&snap.link.state);
                    let case = format!("{width} px, {kind:?}, {state}, \"{}\"", pair.0);
                    let shot = settle(&ctx, width, kind, title(pair), snap, &case);
                    check(&shot, width, title(pair), snap, &case);
                }
            }
            // Alle scale frazionarie basta il cuore: i disegni fermi qui sopra.
            if ppp != 1.0 {
                continue;
            }
            let lefts: Vec<f32> = cases
                .iter()
                .map(|snap| settle(&ctx, width, kind, title(three[2]), snap, "misura").pills_left())
                .collect();
            let pick = |better: fn(f32, f32) -> bool| {
                (0..lefts.len())
                    .reduce(|a, b| if better(lefts[b], lefts[a]) { b } else { a })
                    .unwrap()
            };
            let (widest, narrowest) = (pick(|a, b| a < b), pick(|a, b| a > b));
            for pair in three {
                for (i, snap) in cases.iter().enumerate() {
                    let state = state_word(&snap.link.state);
                    for from in [widest, narrowest] {
                        let case = format!(
                            "{width} px, {kind:?}, {state}, \"{}\", da {}",
                            pair.0,
                            state_word(&cases[from].link.state)
                        );
                        for at in [from, i] {
                            let first = draw(&ctx, width, kind, title(pair), &cases[at]);
                            check_with(&first, width, title(pair), &cases[at], &case, false);
                            let next = draw(&ctx, width, kind, title(pair), &cases[at]);
                            check_with(&next, width, title(pair), &cases[at], &case, false);
                            assert_eq!(first.texts, next.texts, "{case}: primo disegno diverso");
                        }
                    }
                }
            }
        }
    }

    macro_rules! every_state_tests {
        ($($name:ident: $kind:ident, $ppp:expr, $widths:expr;)*) => {$(
            #[test]
            fn $name() {
                every_state(ThemeKind::$kind, $ppp, &$widths);
            }
        )*};
    }

    // Le finestre fisse divise in tre gruppi, così le prove girano in parallelo. Alle
    // scale frazionarie (1,25, 1,5 e 2 pixel per punto) bastano la minima e quella di
    // partenza.
    every_state_tests! {
        every_state_dark_minimum: Dark, 1.0, [FIXED[0]];
        every_state_dark_threshold: Dark, 1.0, [FIXED[1], FIXED[2], FIXED[3]];
        every_state_dark_start: Dark, 1.0, [FIXED[4]];
        every_state_light_minimum: Light, 1.0, [FIXED[0]];
        every_state_light_threshold: Light, 1.0, [FIXED[1], FIXED[2], FIXED[3]];
        every_state_light_start: Light, 1.0, [FIXED[4]];
        every_state_dark_at_125_percent: Dark, 1.25, [1000.0, 1360.0];
        every_state_light_at_150_percent: Light, 1.5, [1000.0, 1360.0];
        every_state_dark_at_200_percent: Dark, 2.0, [1000.0, 1360.0];
    }

    /// I testi disegnati con il puntatore fermo in `at` per qualche secondo: compresi i
    /// tooltip, che compaiono solo con il puntatore fermo.
    fn hovered(ctx: &egui::Context, title: Title, snap: &Snapshot, at: Pos2) -> Vec<String> {
        let t = theme::tokens(ThemeKind::Dark);
        let context = context(profile(), snap);
        let mut texts = Vec::new();
        let start = ctx.input(|i| i.time) + 1.0;
        for step in 0..8 {
            let input = egui::RawInput {
                screen_rect: Some(Rect::from_min_size(pos2(0.0, 0.0), vec2(1000.0, SCREEN_H))),
                time: Some(start + f64::from(step) * 0.5),
                // Il puntatore arriva al primo disegno e poi sta fermo.
                events: if step == 0 {
                    vec![egui::Event::PointerMoved(at)]
                } else {
                    Vec::new()
                },
                ..Default::default()
            };
            let mut output = ctx.run_ui(input, |ui| {
                crate::app::rail_panel(RAIL_WIDTH)
                    .frame(Frame::NONE)
                    .show(ui, |_| {});
                top_bar(
                    ui,
                    &t,
                    title,
                    &context,
                    snap.vehicle.as_ref(),
                    ThemeKind::Dark,
                );
                footer(ui, &t, snap, NOW);
                crate::widgets::show_tips(ui.ctx());
            });
            output.textures_delta.clear();
            texts = testkit::shapes(&output.shapes)
                .texts
                .into_iter()
                .map(|d| d.text)
                .collect();
        }
        texts
    }

    /// Le copie invisibili delle pill, misurate in cima alla barra (sotto il titolo),
    /// sono spente: il puntatore sul titolo non mostra il tooltip del GPS, che c'è
    /// invece sulla pill vera.
    #[test]
    fn the_measured_copies_show_no_tooltips() {
        let ctx = egui_for(ThemeKind::Dark);
        let pair = ("Accelerometri".to_string(), "Accelerometri".to_string());
        let snap = connected("Guided_NoGPS", false, (1, Some(9)));
        let shot = settle(
            &ctx,
            1000.0,
            ThemeKind::Dark,
            title(&pair),
            &snap,
            "1000 px",
        );
        // Il passo 4: il GPS ha il nome breve, con il tooltip.
        let gps = shot
            .top()
            .find(|d| d.text == "No fix ")
            .expect("GPS breve")
            .rect;
        let on_gps = hovered(&ctx, title(&pair), &snap, gps.center());
        assert!(
            on_gps.iter().any(|t| t.starts_with("Fix: Nessun fix")),
            "{on_gps:?}"
        );
        let left = pos2(RAIL_WIDTH + f32::from(SIDE) + 4.0, BAR_HEIGHT / 2.0);
        let on_title = hovered(&ctx, title(&pair), &snap, left);
        assert!(
            !on_title.iter().any(|t| t.starts_with("Fix")),
            "{on_title:?}"
        );
    }

    /// Ogni pagina registrata ha lo stesso titolo della sua voce del binario: la barra
    /// in alto mostra quello della pagina, le prove usano quello della voce.
    #[test]
    fn page_titles_match_their_nav_entries() {
        let nav = nav_entries(profile());
        for page in crate::pages::registry() {
            let entry = nav.iter().find(|e| e.id == page.id());
            let entry = entry.unwrap_or_else(|| panic!("{}: nessuna voce", page.id()));
            assert_eq!(entry.title, page.title(), "{}", page.id());
        }
    }

    /// Alla finestra di partenza, con i valori del banco, la barra non stringe niente:
    /// selettore con i nomi, "Modo", titolo intero, "Nessun fix ·".
    #[test]
    fn nothing_is_folded_at_the_start_window() {
        let ctx = egui_for(ThemeKind::Dark);
        let pair = ("Stato dei sensori".to_string(), "Sensori".to_string());
        let snap = connected("Stabilize", false, (1, Some(0)));
        let shot = settle(
            &ctx,
            1360.0,
            ThemeKind::Dark,
            title(&pair),
            &snap,
            "1360 px",
        );
        for word in [
            "Scuro",
            "Chiaro",
            "Modo",
            "Stato dei sensori",
            "Nessun fix · ",
        ] {
            assert!(shot.top().any(|d| d.text == word), "manca \"{word}\"");
        }
        check(&shot, 1360.0, title(&pair), &snap, "1360 px");
    }

    /// Le aggiunte si vedono, intere, alla finestra di partenza: il firmware con il
    /// tipo in parole e la sua icona, mai "ArduCopter" prima della versione, "modo N"
    /// per un altro veicolo e il segno dei flussi nel piè di pagina (solo quando serve).
    #[test]
    fn firmware_kind_numbered_mode_and_streams_mark_are_shown() {
        let ctx = egui_for(ThemeKind::Dark);
        let pair = ("Panoramica".to_string(), "Panoramica".to_string());
        let [dev, plane, early, legacy, unanswered, silent] =
            <[Snapshot; 6]>::try_from(odd_cases("Stabilize"))
                .ok()
                .expect("sei casi");
        let shot_of = |snap: &Snapshot| {
            let shot = settle(&ctx, 1360.0, ThemeKind::Dark, title(&pair), snap, "1360 px");
            check(&shot, 1360.0, title(&pair), snap, "1360 px");
            shot
        };
        let has = |shot: &Shot, text: &str| shot.texts.iter().any(|d| d.text.contains(text));
        let shot = shot_of(&dev);
        assert!(has(&shot, "ArduCopter 4.10.10 beta 64"));
        // Tra il titolo e il contesto c'è il posto dell'icona di avviso; senza
        // l'avviso il contesto segue il titolo.
        let gap = |shot: &Shot| {
            let title = shot.top().find(|d| d.text == "Panoramica").unwrap().rect;
            let context = shot
                .top()
                .find(|d| d.text.contains("4.10.10"))
                .unwrap()
                .rect;
            context.left() - title.right()
        };
        assert!(
            (gap(&shot) - (BAR_GAP + CONTEXT_MARK)).abs() < 1.0,
            "{}",
            gap(&shot)
        );
        let shot = shot_of(&plane);
        assert!(has(&shot, NUMBERED_WIDEST));
        assert!(has(&shot, "ArduPilot 4.10.10"));
        let shot = shot_of(&early);
        assert!(has(&shot, "Firmware —"));
        assert!(!has(&shot, "ArduCopter") && !has(&shot, "ArduPilot"));
        assert!(
            !has(&shot, "DISARMATO"),
            "armamento prima del tipo del veicolo"
        );
        assert!(has(&shot_of(&legacy), "Flussi: richiesta vecchia"));
        assert!(has(&shot_of(&unanswered), "Flussi senza risposta"));
        assert!(has(&shot_of(&silent), crate::chrome::STREAMS_SILENT));
        let bench = connected("Stabilize", false, (1, Some(0)));
        let shot = shot_of(&bench);
        assert!(!has(&shot, "Flussi"));
        assert!(!has(&shot, "Firmware —"));
        assert!((gap(&shot) - BAR_GAP).abs() < 1.0, "{}", gap(&shot));
    }

    /// Con la finestra di partenza e il titolo più corto il contesto si vede intero.
    #[test]
    fn the_context_is_whole_at_the_start_window() {
        let ctx = egui_for(ThemeKind::Dark);
        let titles = titles();
        let shortest = titles.iter().min_by_key(|p| p.0.chars().count()).unwrap();
        for snap in unlinked() {
            let case = format!("1360 px, {}", state_word(&snap.link.state));
            let shot = settle(&ctx, 1360.0, ThemeKind::Dark, title(shortest), &snap, &case);
            let whole = context(profile(), &snap).text(3);
            assert!(
                shot.top().any(|d| d.text == whole),
                "{case}: contesto non intero"
            );
        }
    }

    /// Le parole e l'ora del gruppo di destra del piè di pagina, con la posizione presa
    /// dal fondo del piè di pagina (che può crescere).
    fn footer_words(shot: &Shot) -> Vec<Drawn> {
        let words = ["heartbeat ", "perse ", " msg/s", " s", " %", NOW];
        shot.bottom()
            .filter(|d| words.contains(&d.text.as_str()))
            .map(|d| Drawn {
                rect: d.rect.translate(vec2(0.0, -SCREEN_H)),
                rows: d
                    .rows
                    .iter()
                    .map(|r| r.translate(vec2(0.0, -SCREEN_H)))
                    .collect(),
                // Il ritaglio segue l'altezza del piè di pagina: conta solo dove sta il testo.
                clip: Rect::NOTHING,
                ..d.clone()
            })
            .collect()
    }

    /// Il piè di pagina: il gruppo di destra non cambia mai; il messaggio della scheda
    /// (vero, di 50 caratteri, lungo; con ogni gravità) si legge intero, su una riga sua
    /// quando non ci sta accanto ai valori.
    fn footer_messages(kind: ThemeKind) {
        let ctx = egui_for(kind);
        let bench = || connected("Stabilize", false, (1, Some(0)));
        let mut cases = unlinked();
        cases.push(bench());
        for severity in 0..=7 {
            for text in MESSAGES {
                cases.push(with_message(bench(), severity, text));
            }
        }
        // Dopo un ritorno, con testi solo di prima: la frase che lo dice.
        let mut before = bench();
        if let Some(v) = before.vehicle.as_mut() {
            v.only_before = true;
        }
        cases.push(before);
        // Un messaggio di ieri, il più lungo: l'ora porta la data, e il testo resta
        // intero.
        for text in MESSAGES {
            let mut yesterday = with_message(bench(), 4, text);
            yesterday.now = message_at() + Duration::from_secs(86_400);
            cases.push(yesterday);
        }
        let pair = ("Panoramica".to_string(), "Panoramica".to_string());
        for width in FIXED.into_iter().chain([1100.0, 1200.0, 1300.0, 1400.0]) {
            let mut right: Option<Vec<Drawn>> = None;
            for snap in &cases {
                let case = format!("{width} px, {kind:?}, {}", state_word(&snap.link.state));
                let shot = settle(&ctx, width, kind, title(&pair), snap, &case);
                check(&shot, width, title(&pair), snap, &case);
                check_message(&shot, snap, &case);
                let words = footer_words(&shot);
                assert_eq!(words.len(), 6, "{case}: {words:?}");
                match &right {
                    None => right = Some(words),
                    Some(at) => assert_eq!(at, &words, "{case}: il gruppo di destra si è mosso"),
                }
            }
            // Il messaggio lungo, alla finestra minima, ha una riga sua.
            if width == 1000.0 {
                let long = with_message(bench(), 2, MESSAGES[2]);
                let shot = settle(&ctx, width, kind, title(&pair), &long, "lungo");
                assert!(
                    shot.footer > FOOTER_HEIGHT,
                    "il messaggio lungo non ha una riga sua"
                );
            }
        }
    }

    #[test]
    fn footer_messages_dark() {
        footer_messages(ThemeKind::Dark);
    }

    #[test]
    fn footer_messages_light() {
        footer_messages(ThemeKind::Light);
    }

    /// I numeri dal vivo cambiano di cifre senza cambiare la larghezza delle barre:
    /// nessun passo rifatto, le parole ferme, i numeri allineati a destra nel loro posto.
    #[test]
    fn live_numbers_do_not_move_the_bars() {
        let ctx = egui_for(ThemeKind::Dark);
        let pair = ("Panoramica".to_string(), "Panoramica".to_string());
        type Change = fn(&mut Snapshot);
        let steps: [Change; 16] = [
            |s| s.link.msgs_per_sec = 9.0,
            |s| s.link.msgs_per_sec = 10.0,
            |s| s.link.msgs_per_sec = 9.0,
            |s| s.link.msgs_per_sec = 99.0,
            |s| s.link.msgs_per_sec = 100.0,
            |s| s.link.msgs_per_sec = 99.0,
            |s| s.link.loss_percent = 9.9,
            |s| s.link.loss_percent = 10.0,
            |s| s.link.heartbeat_age = Some(Duration::from_millis(2_900)),
            |s| s.vehicle.as_mut().unwrap().battery_volt = Some(9.99),
            |s| s.vehicle.as_mut().unwrap().battery_volt = Some(10.0),
            |s| gps_of(s).sats = Some(10),
            |s| gps_of(s).sats = Some(9),
            |s| gps_of(s).hdop = Some(9.99),
            |s| gps_of(s).hdop = Some(10.0),
            |s| gps_of(s).hdop = Some(1.31),
        ];
        let digit = |d: &&Drawn| d.text.chars().any(|c| c.is_ascii_digit());
        for width in FIXED {
            let mut snap = connected("Loiter", false, (3, Some(9)));
            snap.link.msgs_per_sec = 9.0;
            snap.link.loss_percent = 0.0;
            snap.link.heartbeat_age = Some(Duration::from_millis(900));
            for _ in 0..3 {
                draw(&ctx, width, ThemeKind::Dark, title(&pair), &snap);
            }
            let mut first: Option<(Vec<Rect>, Vec<f32>)> = None;
            for (n, step) in steps.iter().enumerate() {
                step(&mut snap);
                let shot = draw(&ctx, width, ThemeKind::Dark, title(&pair), &snap);
                let case = format!("{width} px, passo {n}");
                assert_eq!(shot.passes, 1, "{case}: passo rifatto");
                // Le parole (e il fix del GPS) non si muovono; dei numeri resta fermo il
                // bordo destro. Il contesto (con le cifre del firmware) è fermo anche lui.
                let still =
                    |d: &&Drawn| !digit(d) || d.text.contains('·') || d.text.contains("ArduCopter");
                let mut words: Vec<Rect> =
                    shot.texts.iter().filter(still).map(|d| d.rect).collect();
                words.sort_by(|a, b| {
                    a.left()
                        .total_cmp(&b.left())
                        .then(a.top().total_cmp(&b.top()))
                });
                let mut rights: Vec<f32> = shot
                    .texts
                    .iter()
                    .filter(|d| !still(d))
                    .map(|d| d.rect.right())
                    .collect();
                rights.sort_by(f32::total_cmp);
                let now_at = (words, rights);
                match &first {
                    None => first = Some(now_at),
                    Some(at) => assert_eq!(*at, now_at, "{case}: le barre si sono mosse"),
                }
            }
        }
    }
}
