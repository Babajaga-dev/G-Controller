//! La pagina «Telaio e verso della scheda» (pezzo `telaio`, prove 8.1 e 8.2 del
//! piano): il telaio è solo Quad X (`FRAME_CLASS` 1, `FRAME_TYPE` 1), il verso
//! della scheda (`AHRS_ORIENTATION`) si sceglie fra le otto rotazioni in piano,
//! ognuna disegnata e provabile dal vivo, e la posizione del punto O della scheda
//! rispetto al baricentro si scrive in centimetri: da lì si calcolano le tre
//! posizioni dei sensori (le due IMU e l'antenna GNSS), con gli offset fissi del
//! profilo della scheda.
//!
//! La pagina non scrive sulla scheda: ogni scelta (una tessera, «Proponi Quad X»,
//! «Proponi gli offset») va ai Parametri come proposta (`config_ui::Proposer`), che
//! hanno la revisione, il blocco a drone armato e la rilettura. `FRAME_*` e il
//! verso valgono solo dopo il riavvio: «Serve il riavvio» viene da
//! `Shared::reboot_due`.

mod live;
mod orient;
#[cfg(test)]
mod tests;

use eframe::egui::{vec2, Id, Label, Rect, RichText, ScrollArea, Ui};
use gc_core::checks::ParamLookup;
use gc_core::config::{hold_of, hold_text, plan, Hold};
use gc_core::link::{LinkState, Shared};
use gc_core::params::meta::MetaDb;
use gc_core::profile::SensorOffsets;
use gc_core::vehicle::Attitude;

use super::{Page, PageCx};
use crate::calib_ui::{self, action_button, chip_line, ParamCopy, ADVICE};
use crate::config_ui::{
    italian_name, layout, param_rows, piece_header, propose_block, value_text, FromGcs, ParamRow,
    Proposer, Show,
};
use crate::fields;
use crate::fmt::MISSING;
use crate::theme::{Face, Tokens};
use crate::widgets::ShowSettled;
use crate::widgets::{self, Icon, PANEL_GAP};

/// L'id del pezzo nel profilo, e il titolo della pagina (da dove partono le proposte).
const ID: &str = "telaio";
const TITLE: &str = "Telaio e verso della scheda";
const FRAME_CLASS: &str = "FRAME_CLASS";
const FRAME_TYPE: &str = "FRAME_TYPE";
const ORIENTATION: &str = "AHRS_ORIENTATION";
/// I nove nomi delle posizioni dei sensori (decisione 6 del piano): le due IMU e
/// l'antenna del GNSS di bordo, X, Y e Z di ciascuno, tre per sensore nell'ordine
/// di `SENSORS`. Il GNSS ha `GPS1_POS_*` sulla 4.8, non `GPS_POS1_*`.
const OFFSET_NAMES: [&str; 9] = [
    "INS_POS1_X",
    "INS_POS1_Y",
    "INS_POS1_Z",
    "INS_POS2_X",
    "INS_POS2_Y",
    "INS_POS2_Z",
    "GPS1_POS_X",
    "GPS1_POS_Y",
    "GPS1_POS_Z",
];
/// I limiti degli offset, in cm: da −5 a 5 m, come i metadati. Valgono per la
/// posizione di O scritta e per ognuna delle tre calcolate.
const MAX_CM: f32 = 500.0;
/// I tre sensori, nell'ordine di `OFFSET_NAMES`: come si dicono a parole e il
/// prefisso dei loro parametri.
const SENSORS: [(&str, &str); 3] = [
    ("Prima IMU", "INS_POS1"),
    ("Seconda IMU", "INS_POS2"),
    ("Antenna GNSS di bordo", "GPS1_POS"),
];
/// Perché non si propone, quando la posizione calcolata di un sensore esce dai
/// limiti: uno per sensore, nell'ordine di `SENSORS`.
const OUT_OF_LIMITS: [&str; 3] = [
    "con gli offset della scheda la prima IMU esce dai limiti (da −500 a 500 cm)",
    "con gli offset della scheda la seconda IMU esce dai limiti (da −500 a 500 cm)",
    "con gli offset della scheda l'antenna GNSS esce dai limiti (da −500 a 500 cm)",
];
/// I pulsanti di proposta.
const PROPOSE_QUAD_X: &str = "Proponi Quad X";
const PROPOSE_OFFSETS: &str = "Proponi gli offset";
/// I tre campi della posizione: etichetta e unità.
const AXES: [(&str, &str); 3] = [
    ("X, avanti", "cm"),
    ("Y, a destra", "cm"),
    ("Z, in giù", "cm"),
];

/// La rotazione in piano di `AHRS_ORIENTATION`: i valori 0-7 sono None, Yaw45 …
/// Yaw315 (metadati), cioè 0, 45 … 315 gradi. Ogni altro valore (rollio,
/// beccheggio, personalizzati, non interi) non si disegna.
pub(crate) fn flat_yaw_deg(orientation: f32) -> Option<f32> {
    let in_plane =
        orientation.is_finite() && orientation.fract() == 0.0 && (0.0..=7.0).contains(&orientation);
    in_plane.then_some(orientation * 45.0)
}

/// Le posizioni dei tre sensori (prima IMU, seconda IMU, antenna GNSS), in mm
/// interi (X avanti, Y a destra, Z in giù): la posizione `origin_cm` del punto O
/// rispetto al baricentro più l'offset fisso di ciascun sensore dal punto O
/// (`geo`, dal profilo). La somma si fa in centesimi di cm interi e si arrotonda
/// al mm (la metà si allontana da zero): niente rumore di `f32` sulla scheda e
/// niente zero negativo. Il mm è la risoluzione di una misura fatta col metro e
/// più fine del passo di 0,01 m del firmware; i decimi di mm degli offset fissi
/// non contano. Se la posizione di un sensore esce dai limiti dei parametri
/// (`MAX_CM`), dà l'indice di quel sensore: il limite vale sui valori calcolati,
/// non solo su quello scritto, e si controlla sulla somma in centesimi, prima
/// dell'arrotondamento (500,04 cm è rifiutato anche se in mm farebbe 5,000 m: dal
/// lato prudente).
pub(crate) fn sensor_positions(
    origin_cm: [f32; 3],
    geo: &SensorOffsets,
) -> Result<[[i64; 3]; 3], usize> {
    let hundredths = |cm: f32| (f64::from(cm) * 100.0).round() as i64;
    let limit = (f64::from(MAX_CM) * 100.0) as i64;
    let mut out = [[0_i64; 3]; 3];
    for (i, (slot, fixed)) in out
        .iter_mut()
        .zip([geo.imu1, geo.imu2, geo.gnss])
        .enumerate()
    {
        for (mm, (o, f)) in slot.iter_mut().zip(origin_cm.into_iter().zip(fixed)) {
            let sum = hundredths(o) + hundredths(f);
            if sum.abs() > limit {
                return Err(i);
            }
            *mm = sum.signum() * ((sum.abs() + 5) / 10);
        }
    }
    Ok(out)
}

/// I nove valori da proporre, in metri, nell'ordine di `OFFSET_NAMES`.
pub(crate) fn offsets_values(
    origin_cm: [f32; 3],
    geo: &SensorOffsets,
) -> Result<Vec<(String, f32)>, usize> {
    let positions = sensor_positions(origin_cm, geo)?;
    Ok(OFFSET_NAMES
        .iter()
        .zip(positions.iter().flatten())
        .map(|(name, mm)| (name.to_string(), (*mm as f64 / 1000.0) as f32))
        .collect())
}

/// La riga di un sensore con le sue tre posizioni in m, «—» dove non si sanno
/// (campo non valido, fuori dai limiti, profilo senza geometria).
fn position_line(sensor: usize, mm: Option<[i64; 3]>) -> String {
    let (word, prefix) = SENSORS.get(sensor).copied().unwrap_or((MISSING, MISSING));
    let [x, y, z] = match mm {
        Some(mm) => mm.map(|v| crate::fmt::num(Some(v as f64 / 1000.0), 3)),
        None => [MISSING, MISSING, MISSING].map(str::to_string),
    };
    format!("{word} ({prefix}): avanti {x} · destra {y} · giù {z}")
}

/// Un offset scritto nel campo, in cm: virgola o punto, «−» o «-». Un campo vuoto
/// non vale 0: si scrive 0.
fn parse_cm(text: &str) -> Result<f32, &'static str> {
    let clean = text.trim().replace(',', ".").replace('−', "-");
    if clean.is_empty() {
        return Err("scrivi un valore in cm (anche 0)");
    }
    // Letto in f64: in f32 oltre 256 cm il decimale non è esatto e un valore con due
    // decimali sembrerebbe averne di più.
    let v: f64 = clean.parse().map_err(|_| "non è un numero")?;
    if !v.is_finite() {
        return Err("non è un numero finito");
    }
    if v.abs() > f64::from(MAX_CM) {
        return Err("fuori dai limiti: da −500 a 500 cm");
    }
    // Al più due decimali di cm (il centesimo): la risoluzione della somma di
    // `sensor_positions`, che poi arrotonda al mm.
    let hundredths = v * 100.0;
    if (hundredths - hundredths.round()).abs() > 1e-6 {
        return Err("al più due decimali (il centesimo di cm)");
    }
    // Entro ±500 il valore sta in f32 senza perdere i decimali che contano.
    Ok(v as f32)
}

/// Quello che la pagina legge dallo stato condiviso in un giro: i suoi parametri
/// solo a collegamento `Connected` (senza, sono «non letti», mai vecchi) e
/// l'assetto, che c'è solo se è fresco (`Vehicle::attitude` si svuota a scadenza),
/// e se il verso aspetta il riavvio.
struct Snap {
    params: ParamCopy,
    attitude: Option<Attitude>,
    /// Il verso scritto e confermato aspetta il riavvio (`Shared::reboot_due`):
    /// l'assetto della scheda è ancora quello del verso di prima.
    orientation_due: bool,
}

impl Snap {
    fn read(s: &Shared) -> Snap {
        let connected = s.link.state == LinkState::Connected;
        let names = [FRAME_CLASS, FRAME_TYPE, ORIENTATION]
            .into_iter()
            .chain(OFFSET_NAMES)
            .map(str::to_string);
        Snap {
            params: if connected {
                ParamCopy::of(&s.params, names)
            } else {
                ParamCopy::default()
            },
            attitude: s.vehicle.attitude.filter(|_| connected),
            orientation_due: connected && s.reboot_due.contains(ORIENTATION),
        }
    }
}

/// `AHRS_ORIENTATION` letto, o perché non si sa.
fn read_orientation(params: &dyn ParamLookup) -> Result<f32, Hold> {
    match hold_of(params, ORIENTATION) {
        Some(h) => Err(h),
        None => params.value(ORIENTATION).ok_or(Hold::NotRead),
    }
}

/// Il nome che i metadati danno a `v` per `name`, senza traduzione.
fn meta_name<'a>(meta: &'a MetaDb, name: &str, v: f32) -> Option<&'a str> {
    meta.get(name)?
        .values
        .iter()
        .find(|(k, _)| *k as f32 == v)
        .map(|(_, label)| label.as_str())
}

pub struct Telaio {
    proposer: Proposer,
    /// L'ultima proposta della pagina, che il pannello «Proposta» tiene d'occhio
    /// contro la scheda: vuota finché la pagina non ha proposto niente.
    wanted: Vec<(String, f32)>,
    /// I tre campi degli offset, come scritti (cm).
    offsets: [String; 3],
    /// Il verso per cui l'operatore ha detto che il disegno si muove come il
    /// drone: cambiando il verso letto l'osservazione non vale più.
    observed: Option<f32>,
}

impl Telaio {
    pub fn new() -> Telaio {
        Telaio {
            proposer: Proposer::default(),
            wanted: Vec::new(),
            offsets: Default::default(),
            observed: None,
        }
    }

    /// L'osservazione dell'operatore vale solo per il verso per cui l'ha data: con
    /// un altro verso letto (o nessuno) la casella torna vuota.
    fn observation(&self, read: Option<f32>) -> bool {
        read.is_some() && self.observed == read
    }

    /// Manda ai Parametri `wanted` e lo tiene per il pannello della proposta.
    fn propose(&mut self, cx: &mut PageCx, wanted: Vec<(String, f32)>) {
        self.proposer.propose(cx, TITLE, &wanted);
        self.wanted = wanted;
    }

    /// La pagina dentro la sua barra di scorrimento, su quello che si è letto. Il
    /// riavvio passa da `show` (`config_ui::Show`): dal vivo `FromGcs`, nelle prove
    /// con l'età dell'heartbeat fissata.
    fn scrolled(&mut self, ui: &mut Ui, cx: &mut PageCx, snap: &Snap, show: &mut dyn Show) {
        ScrollArea::vertical()
            .auto_shrink([false, false])
            .show_settled(ui, |ui| self.body(ui, cx, snap, show));
    }

    fn body(&mut self, ui: &mut Ui, cx: &mut PageCx, snap: &Snap, show: &mut dyn Show) {
        ui.spacing_mut().item_spacing.y = PANEL_GAP;
        piece_header(ui, cx, ID);
        let mut ask = None;
        match layout(ui.available_width()) {
            calib_ui::CalLayout::Side { main } => {
                ui.horizontal_top(|ui| {
                    ui.spacing_mut().item_spacing.x = PANEL_GAP;
                    ui.vertical(|ui| {
                        ui.set_width(main);
                        ui.spacing_mut().item_spacing.y = PANEL_GAP;
                        ask = self.main_column(ui, cx, snap);
                    });
                    ui.vertical(|ui| {
                        ui.set_width(ui.available_width());
                        ui.spacing_mut().item_spacing.y = PANEL_GAP;
                        self.side_column(ui, cx, snap, show);
                    });
                });
            }
            calib_ui::CalLayout::Stacked => {
                ask = self.main_column(ui, cx, snap);
                self.side_column(ui, cx, snap, show);
            }
        }
        if let Some(wanted) = ask {
            self.propose(cx, wanted);
        }
    }

    /// Telaio, verso della scheda e offset: dà quello che si è chiesto di proporre.
    fn main_column(&mut self, ui: &mut Ui, cx: &PageCx, snap: &Snap) -> Option<Vec<(String, f32)>> {
        let frame = frame_panel(ui, cx, snap);
        let orientation = self
            .orientation_panel(ui, cx, snap)
            .map(|v| vec![(ORIENTATION.to_string(), v)]);
        let offsets = self.offsets_panel(ui, cx, snap);
        frame.or(orientation).or(offsets)
    }

    /// La prova dal vivo, la proposta e il riavvio.
    fn side_column(&mut self, ui: &mut Ui, cx: &mut PageCx, snap: &Snap, show: &mut dyn Show) {
        let read = read_orientation(&snap.params).ok();
        let view = live::Live {
            attitude: snap.attitude,
            observed: self.observation(read) && !snap.orientation_due,
            can_observe: snap.attitude.is_some() && read.is_some() && !snap.orientation_due,
            pending: snap.orientation_due,
        };
        if let Some(on) = live::panel(ui, cx.tokens, &view) {
            self.observed = if on { read } else { None };
        }
        if !self.wanted.is_empty() {
            let wanted = self.wanted.clone();
            self.proposer.ui(ui, cx, TITLE, &wanted);
        }
        show.reboot(ui, cx, &[FRAME_CLASS, FRAME_TYPE, ORIENTATION]);
    }

    /// Le otto tessere e la riga di `AHRS_ORIENTATION`. Dà il valore scelto con un clic.
    fn orientation_panel(&self, ui: &mut Ui, cx: &PageCx, snap: &Snap) -> Option<f32> {
        let t = cx.tokens;
        let read = read_orientation(&snap.params);
        let recommended = cx.profile.recommended_for(ORIENTATION).map(|r| r.value);
        let flat = matches!(read, Ok(v) if flat_yaw_deg(v).is_some());
        let tiles: Vec<orient::Tile> = (0..8u8)
            .filter_map(|i| {
                let value = f32::from(i);
                Some(orient::Tile {
                    value,
                    yaw_deg: flat_yaw_deg(value)?,
                    name: meta_name(cx.meta, ORIENTATION, value).unwrap_or(MISSING),
                    current: read == Ok(value),
                    recommended: recommended == Some(value),
                    enabled: flat,
                })
            })
            .collect();
        let mut picked = None;
        widgets::titled_panel(
            ui,
            t,
            "Verso della scheda",
            "AHRS_ORIENTATION · vale dal riavvio",
            |_| {},
            |ui| {
                widgets::panel_body(ui, 16, |ui| {
                    ui.spacing_mut().item_spacing.y = 10.0;
                    text(
                        ui,
                        t,
                        "Il drone è visto dall'alto, con il muso in alto. La freccia è quella \
                         stampata sulla scheda (verso J5): con il valore 0 punta avanti, con \
                         gli altri è girata di 45° alla volta in senso orario.",
                    );
                    picked = orient::tiles(ui, t, &tiles);
                    // Sotto le tessere: la riga che compare o sparisce non le sposta.
                    match read {
                        Err(h) => chip_line(
                            ui,
                            t,
                            (Icon::Dash, t.off, "Non letto"),
                            &format!("{ORIENTATION} {}: le tessere sono spente", hold_text(h)),
                        ),
                        Ok(v) if flat_yaw_deg(v).is_none() => chip_line(
                            ui,
                            t,
                            (Icon::Info, t.off, "Non disegnabile"),
                            &format!(
                                "{} (nome del firmware, senza traduzione): verso non \
                                 disegnabile qui: si cambia nei Parametri",
                                value_text(cx.meta, ORIENTATION, v)
                            ),
                        ),
                        Ok(_) => {}
                    }
                    note(
                        ui,
                        t,
                        "Bordo ciano: il valore letto dalla scheda. Bordo magenta: il \
                         consigliato dal profilo. Un clic su un'altra tessera la propone ai \
                         Parametri.",
                    );
                });
                calib_ui::rule(ui, t);
                param_rows(
                    ui,
                    cx,
                    &[ParamRow {
                        name: ORIENTATION,
                        label: "Verso della scheda rispetto al drone",
                        recommended: cx.profile.recommended_for(ORIENTATION),
                        tag: None,
                    }],
                );
            },
        );
        picked
    }

    /// Gli offset in cm e i nove valori letti. Dà gli offset da proporre.
    fn offsets_panel(
        &mut self,
        ui: &mut Ui,
        cx: &PageCx,
        snap: &Snap,
    ) -> Option<Vec<(String, f32)>> {
        let t = cx.tokens;
        let mut ask = None;
        widgets::titled_panel(
            ui,
            t,
            "Offset dal baricentro",
            "prova 8.2 · in cm qui, in m sulla scheda",
            |_| {},
            |ui| {
                widgets::panel_body(ui, 16, |ui| {
                    ui.spacing_mut().item_spacing.y = 10.0;
                    text(
                        ui,
                        t,
                        "Una posizione sola: dove sta il punto O, il centro della piastra \
                         blu del case alla quota della faccia superiore della scheda, \
                         rispetto al baricentro del drone. X avanti, Y a destra, Z in giù \
                         (sotto il baricentro è positivo). Le due IMU e l'antenna GNSS \
                         stanno in punti diversi della scheda: G-Controller somma a O i \
                         loro offset fissi, dal profilo della scheda.",
                    );
                    let (parsed, mut errors) = self.offset_fields(ui, t);
                    let geo = cx.profile.sensor_offsets.as_ref();
                    let placed = parsed.zip(geo).map(|(o, g)| sensor_positions(o, g));
                    if let Some(Err(sensor)) = placed {
                        let why = OUT_OF_LIMITS.get(sensor).copied().unwrap_or(MISSING);
                        errors.push(("Posizione calcolata", why));
                    }
                    let wanted = parsed
                        .zip(geo)
                        .and_then(|(o, g)| offsets_values(o, g).ok())
                        .unwrap_or_default();
                    let block = match (parsed, geo, placed) {
                        (None, _, _) => Some("Scrivi X, Y e Z in cm (anche 0)"),
                        (Some(_), None, _) => Some("Il profilo della scheda non ha i suoi offset"),
                        (_, _, Some(Err(_))) => Some("Una posizione calcolata esce dai limiti"),
                        _ => propose_block(&plan(&wanted, &snap.params)),
                    };
                    note(
                        ui,
                        t,
                        "Posizioni calcolate, in m (quelle che vanno alla scheda):",
                    );
                    let mm = placed.and_then(Result::ok);
                    for sensor in 0..SENSORS.len() {
                        text(
                            ui,
                            t,
                            &position_line(sensor, mm.and_then(|p| p.get(sensor).copied())),
                        );
                    }
                    // Le righe che compaiono o spariscono stanno sotto il pulsante e
                    // i campi non cambiano altezza: il pulsante non si sposta. Se si
                    // sposta lo stesso (o compare) sotto il puntatore, vale la guardia.
                    let place = Rect::from_min_size(
                        ui.cursor().min,
                        vec2(ui.available_width(), calib_ui::BUTTON_HEIGHT),
                    );
                    let guard = crate::app::spot_guard(ui, t, offsets_guard_key(), place);
                    let pressed =
                        action_button(ui, t, PROPOSE_OFFSETS, Some(Icon::Params), true, block);
                    if guard.take(ui.ctx(), pressed) {
                        ask = Some(wanted);
                    }
                    if offsets_missing(&snap.params) {
                        chip_line(
                            ui,
                            t,
                            (Icon::Alert, t.warn, ADVICE),
                            "Offset non inseriti: i nove valori sono tutti 0 (prova 8.2)",
                        );
                    }
                    for (label, why) in errors {
                        chip_line(
                            ui,
                            t,
                            (Icon::Alert, t.warn, "Da correggere"),
                            &format!("{label}: {why}"),
                        );
                    }
                });
                calib_ui::rule(ui, t);
                let rows: Vec<ParamRow> = OFFSET_NAMES
                    .iter()
                    .zip(OFFSET_LABELS)
                    .map(|(name, label)| ParamRow {
                        name,
                        label,
                        recommended: None,
                        tag: None,
                    })
                    .collect();
                param_rows(ui, cx, &rows);
            },
        );
        ask
    }

    /// I tre campi in cm; dà i tre valori solo se tutti e tre sono validi, e
    /// l'errore di ogni campo scritto e non valido (etichetta, motivo), da dire
    /// sotto il pulsante: i campi hanno sempre la stessa altezza.
    fn offset_fields(&mut self, ui: &mut Ui, t: &Tokens) -> (Option<[f32; 3]>, FieldErrors) {
        let mut values = [None; 3];
        let mut errors = Vec::new();
        let label_text = |label: &str| RichText::new(label).font(Face::Body.font(13.0)).color(t.tx);
        let label_w = AXES
            .iter()
            .map(|(label, _)| fields::text_width(ui, label_text(label)))
            .fold(0.0, f32::max);
        for (i, ((label, unit), field)) in AXES.iter().zip(&mut self.offsets).enumerate() {
            let parsed = parse_cm(field);
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = 10.0;
                fields::cell(ui, label_w, label_text(label), false);
                let invalid = parsed.is_err() && !field.trim().is_empty();
                fields::text_field(ui, t, field, ("offset", i), "0", invalid);
                ui.label(
                    RichText::new(*unit)
                        .font(Face::Body.font(12.5))
                        .color(t.tx2),
                );
                if let (Err(why), false) = (parsed, field.trim().is_empty()) {
                    errors.push((*label, why));
                }
            });
            if let Some(slot) = values.get_mut(i) {
                *slot = parsed.ok();
            }
        }
        match values {
            [Some(x), Some(y), Some(z)] => (Some([x, y, z]), errors),
            _ => (None, errors),
        }
    }
}

/// Gli errori dei campi degli offset: etichetta del campo e motivo.
type FieldErrors = Vec<(&'static str, &'static str)>;

/// La chiave della guardia dei clic di «Proponi gli offset».
fn offsets_guard_key() -> Id {
    Id::NULL.with("telaio-offset")
}

/// Le etichette delle nove righe dei valori letti, nell'ordine di `OFFSET_NAMES`.
const OFFSET_LABELS: [&str; 9] = [
    "Prima IMU, X (avanti), in m",
    "Prima IMU, Y (a destra), in m",
    "Prima IMU, Z (in giù), in m",
    "Seconda IMU, X (avanti), in m",
    "Seconda IMU, Y (a destra), in m",
    "Seconda IMU, Z (in giù), in m",
    "Antenna GNSS di bordo, X (avanti), in m",
    "Antenna GNSS di bordo, Y (a destra), in m",
    "Antenna GNSS di bordo, Z (in giù), in m",
];

/// Tutti e nove gli offset letti e tutti 0: la posizione non è stata inserita.
/// Un valore non letto non dice niente (il consiglio non compare).
fn offsets_missing(params: &dyn ParamLookup) -> bool {
    OFFSET_NAMES
        .iter()
        .all(|n| hold_of(params, n).is_none() && params.value(n) == Some(0.0))
}

/// Il nome italiano del valore Quad X di `name` (`config_ui::italian_name`).
fn quad_x_word(name: &str) -> &'static str {
    italian_name(name, 1.0).unwrap_or(MISSING)
}

/// `FRAME_CLASS` e `FRAME_TYPE`, e «Proponi Quad X» (i valori del profilo) se la
/// scheda ha un altro telaio. Dà i due nomi da proporre.
fn frame_panel(ui: &mut Ui, cx: &PageCx, snap: &Snap) -> Option<Vec<(String, f32)>> {
    let t = cx.tokens;
    let wanted: Vec<(String, f32)> = [FRAME_CLASS, FRAME_TYPE]
        .into_iter()
        .filter_map(|n| Some((n.to_string(), cx.profile.recommended_for(n)?.value)))
        .collect();
    let changes = plan(&wanted, &snap.params);
    // I nomi dei due valori che la pagina propone, dalla fonte sola dei testi.
    let class_label = format!("Classe del telaio: qui {}", quad_x_word(FRAME_CLASS));
    let type_label = format!("Tipo del telaio: qui {}", quad_x_word(FRAME_TYPE));
    let mut ask = None;
    widgets::titled_panel(
        ui,
        t,
        "Telaio",
        "solo Quad X · vale dal riavvio",
        |_| {},
        |ui| {
            param_rows(
                ui,
                cx,
                &[
                    ParamRow {
                        name: FRAME_CLASS,
                        label: &class_label,
                        recommended: cx.profile.recommended_for(FRAME_CLASS),
                        tag: None,
                    },
                    ParamRow {
                        name: FRAME_TYPE,
                        label: &type_label,
                        recommended: cx.profile.recommended_for(FRAME_TYPE),
                        tag: None,
                    },
                ],
            );
            calib_ui::rule(ui, t);
            widgets::panel_body(ui, 16, |ui| {
                ui.add_space(10.0);
                ui.spacing_mut().item_spacing.y = 10.0;
                let block = propose_block(&changes);
                if action_button(
                    ui,
                    t,
                    PROPOSE_QUAD_X,
                    Some(Icon::Params),
                    block.is_none(),
                    block,
                ) {
                    ask = Some(wanted.clone());
                }
                if block.is_none() {
                    note(
                        ui,
                        t,
                        "G-Controller gestisce solo il Quadricottero a X: la scheda ha un \
                         altro telaio. Dopo la scrittura serve il riavvio.",
                    );
                }
            });
        },
    );
    ask
}

/// Un testo del corpo, che va a capo.
fn text(ui: &mut Ui, t: &Tokens, s: &str) {
    ui.add(Label::new(RichText::new(s).font(Face::Body.font(13.0)).color(t.tx)).wrap());
}

/// Un testo secondario, che va a capo.
fn note(ui: &mut Ui, t: &Tokens, s: &str) {
    ui.add(Label::new(RichText::new(s).font(Face::Body.font(12.5)).color(t.tx2)).wrap());
}

impl Default for Telaio {
    fn default() -> Self {
        Self::new()
    }
}

impl Page for Telaio {
    fn id(&self) -> &'static str {
        ID
    }

    fn title(&self) -> &'static str {
        TITLE
    }

    fn ui(&mut self, ui: &mut Ui, cx: &mut PageCx) {
        let snap = cx.gcs.read(Snap::read);
        self.scrolled(ui, cx, &snap, &mut FromGcs);
    }
}
