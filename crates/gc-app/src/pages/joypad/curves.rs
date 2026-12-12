//! La scheda «Curve» della pagina del joypad: dove la forma delle levette si cambia. Per
//! beccheggio, rollio, salita e imbardata l'asse del joypad che li comanda (con
//! «Assegna»), la curva disegnata con la zona morta di G-Controller, quella della scheda e
//! i due punti vivi, e i cursori delle zone morte e dell'expo; sopra, la calibrazione
//! guidata.
//!
//! Ogni cambio è una bozza: l'anteprima (la curva e il punto sagomato) segue la bozza sulla
//! levetta vera, ma quello che si manda resta la configurazione salvata finché la bozza non
//! è confermata. La conferma dice prima se la prova al banco andrà rifatta (l'impronta del
//! nucleo, `config::fingerprint`), si dà con un pulsante sotto la guardia dei clic, e passa
//! dal runtime (`PilotHandle::save_config`, in un thread suo: il disco non ferma
//! l'interfaccia), che rivalida e rifiuta con il motivo. Niente si cambia quando il runtime
//! dice di no (`PilotStatus::config_edit_blocker`): la scheda lo scrive con le sue parole.

use std::sync::mpsc::{self, Receiver, TryRecvError};
use std::time::{Duration, Instant};

use eframe::egui::{
    pos2, vec2, Color32, CornerRadius, Key, Label, Modifiers, Pos2, Rect, RichText, Sense, Shape,
    Slider, Stroke, Ui, Vec2,
};
use gc_core::pilot::bench::{too_noisy_for_bench, TOO_NOISY_FOR_BENCH};
use gc_core::pilot::board::FirstLive;
use gc_core::pilot::config::{axis_name, fingerprint, ConfigError, PadConfig};
use gc_core::pilot::runtime::{PilotHandle, PilotStatus, NO_COMPENSATION};
use gc_core::pilot::shaping::{
    inner_from_noise, to_units, AttitudeDead, AxisCal, AxisSource, ShapingConfig, DZ_INNER_MAX,
    DZ_INNER_MIN, DZ_OUTER_MAX, DZ_OUTER_MIN, EXPO_MAX, LOWPASS_TAU, NOISE_MARGIN,
};
use gc_core::pilot::{DriveMode, ManualControl, PadAxis, PadHealth, AXES, CAPTURE_TIMEOUT};

use super::fakepad::signed;
use super::flight::reset_offered;
use super::sticks::{
    body_text, caps, cell, num_text, num_width, signed_units, steady, text_width, SticksTab,
    MOVING_REPAINT,
};
use super::JoypadView;
use crate::banner::ClickGuard;
use crate::calib_ui::{self, TagKind};
use crate::fields;
use crate::fmt::{self, MISSING};
use crate::pages::PageCx;
use crate::theme::{Face, Tokens};
use crate::widgets::{self, Icon, CHIP_HEIGHT, PANEL_GAP};

/// Le levette ferme della calibrazione guidata *(scelta della procedura)*.
pub const CAL_STILL: Duration = Duration::from_secs(2);
/// Lo spostamento minimo di un asse che «Assegna» prende, in unità grezze di SDL
/// *(scelta della procedura)*.
pub const CAPTURE_MIN: f32 = 0.5;

/// I testi della scheda.
pub const MODIFIED: &str = "Modificato, non applicato";
pub const APPLIED: &str = "Applicato";
pub const SAVING: &str = "Salvataggio in corso";
pub const BENCH_REDO: &str = "Prova al banco da rifare";
pub const APPLY: &str = "Applica la modifica";
pub const DISCARD: &str = "Scarta la modifica";
pub const QUESTION: &str = "Applicare la modifica? Questo è quello che cambia:";
pub const CONFIRM: &str = "Sì, applica";
pub const BACK: &str = "Torna a modificare";
pub const BENCH_WILL_REDO: &str =
    "La prova al banco andrà rifatta: la mappa degli assi è nell'impronta della prova";
pub const BENCH_STAYS: &str =
    "La prova al banco resta valida: curve e calibrazione non sono nell'impronta della prova";
pub const BENCH_NONE: &str =
    "Nessuna prova al banco salvata: è facoltativa, consigliata prima del volo";
pub const BENCH_ALREADY: &str = "La prova al banco è già da rifare";
pub const BENCH_UNCHANGED: &str =
    "La prova al banco non cambia con questa modifica: curve e calibrazione non sono nell'impronta";
pub const NO_LOWPASS_PREVIEW: &str =
    "l'anteprima è senza il filtro di 30 ms, che ritarda un poco il mandato";
pub const RESET_HINT: &str = "Per ripartire: «Riparti dai valori predefiniti» nella scheda Volo";
pub const NO_EDIT_LINE: &str = "Nessuna modifica: si manda la configurazione salvata";
pub const READ_ONLY: &str = "sola lettura";
pub const NO_CLIMB_EXPO: &str = "Niente expo sulla salita: allargherebbe la banda morta di AltHold";
pub const CALIBRATE: &str = "Calibra le levette";
pub const DONE: &str = "Fatto";
pub const CANCEL: &str = "Annulla";
pub const CAL_TRAVEL: &str = "Gira le levette fino in fondo, poi Fatto";
pub const NEEDS_LIVE_PAD: &str = "serve il joypad vivo";
pub const BUSY: &str = "c'è già un'assegnazione o una calibrazione in corso";
pub const NO_STILL_READINGS: &str =
    "nessuna lettura nelle levette ferme: annulla e ricomincia con il joypad vivo";
pub const CAL_LOST: &str = "Calibrazione annullata: il joypad non è più vivo";
pub const LEGEND: &str = "curva: quello che si manda con i valori mostrati; fascia: zona morta \
     del joypad; linee: zona morta della scheda; cerchio: letto dopo calibrazione e inversione; punto: sagomato";

/// La frase delle levette ferme.
pub fn cal_still_text() -> String {
    format!(
        "Lascia le levette ferme {} s",
        CAL_STILL.as_secs_f32().round()
    )
}

/// La frase del passa-basso acceso dalla calibrazione (decisione 28).
pub fn lowpass_text() -> String {
    format!(
        "Joypad rumoroso oltre la zona morta massima: filtro di {} ms acceso",
        LOWPASS_TAU.as_millis()
    )
}

/// La riga di «Assegna» in corso: come si annulla.
pub fn capture_hint() -> String {
    format!(
        "Esc o {} s per annullare (scelta della procedura)",
        CAPTURE_TIMEOUT.as_secs()
    )
}

/// La riga dell'imbardata quando l'expo la applica la scheda.
pub fn board_expo_text(value: Option<f32>) -> String {
    format!(
        "L'expo l'applica già la scheda (PILOT_Y_EXPO {}): qui non si aggiunge",
        fmt::num(value.map(f64::from), 2)
    )
}

/// Le quattro funzioni della forma.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Function {
    Pitch,
    Roll,
    Climb,
    Yaw,
}

impl Function {
    pub const ALL: [Function; 4] = [
        Function::Pitch,
        Function::Roll,
        Function::Climb,
        Function::Yaw,
    ];

    pub fn label(self) -> &'static str {
        match self {
            Function::Pitch => "Beccheggio",
            Function::Roll => "Rollio",
            Function::Climb => "Salita",
            Function::Yaw => "Imbardata",
        }
    }

    /// Il pulsante di «Assegna» della funzione.
    pub fn assign(self) -> &'static str {
        match self {
            Function::Pitch => "Assegna il beccheggio",
            Function::Roll => "Assegna il rollio",
            Function::Climb => "Assegna la salita",
            Function::Yaw => "Assegna l'imbardata",
        }
    }

    /// Che cosa fare durante «Assegna»: il verso positivo della funzione.
    pub fn prompt(self) -> &'static str {
        match self {
            Function::Pitch => "Muovi la levetta che vuoi, in avanti",
            Function::Roll => "Muovi la levetta che vuoi, a destra",
            Function::Climb => "Muovi la levetta che vuoi, in su",
            Function::Yaw => "Muovi la levetta che vuoi, a destra",
        }
    }

    /// Il posto della funzione fra i quattro assi letti (`ShapingConfig::read`).
    fn index(self) -> usize {
        self as usize
    }

    pub fn source(self, cfg: &ShapingConfig) -> AxisSource {
        let m = &cfg.map;
        match self {
            Function::Pitch => m.pitch,
            Function::Roll => m.roll,
            Function::Climb => m.climb,
            Function::Yaw => m.yaw,
        }
    }

    fn source_mut(self, cfg: &mut ShapingConfig) -> &mut AxisSource {
        let m = &mut cfg.map;
        match self {
            Function::Pitch => &mut m.pitch,
            Function::Roll => &mut m.roll,
            Function::Climb => &mut m.climb,
            Function::Yaw => &mut m.yaw,
        }
    }

    /// Le unità mandate della funzione.
    pub fn units(self, mc: &ManualControl) -> i16 {
        match self {
            Function::Pitch => mc.x(),
            Function::Roll => mc.y(),
            Function::Climb => mc.z(),
            Function::Yaw => mc.r(),
        }
    }

    /// Le unità come si scrivono: con il segno, la salita da 0 a 1000 senza.
    pub fn units_text(self, v: i16) -> String {
        match self {
            Function::Climb => v.to_string(),
            _ => signed_units(v),
        }
    }

    /// Le unità sulla corsa del disegno, fra −1 e 1: la salita attorno a 500.
    pub fn norm(self, units: f32) -> f32 {
        match self {
            Function::Climb => (units - 500.0) / 500.0,
            _ => units / 1000.0,
        }
    }

    /// La zona morta della scheda sul disegno: fin dove, in su e in giù, la scheda non
    /// risponde (le prime unità vive).
    pub fn board_zone(self, live: &FirstLive) -> (f32, f32) {
        let angle = |(pos, neg): (i16, i16)| (f32::from(pos) / 1000.0, f32::from(neg) / 1000.0);
        match self {
            Function::Pitch => angle(live.pitch),
            Function::Roll => angle(live.roll),
            Function::Yaw => angle(live.yaw),
            Function::Climb => (
                f32::from(live.climb_up - 500) / 500.0,
                f32::from(500 - live.climb_down) / 500.0,
            ),
        }
    }

    /// La zona morta interna di G-Controller della funzione, dalla forma del nucleo.
    pub fn pad_dead(self, cfg: &ShapingConfig) -> f32 {
        match (self, cfg.attitude_dead()) {
            (Function::Pitch | Function::Roll, AttitudeDead::Radial(r)) => r,
            (Function::Pitch, AttitudeDead::Axial { pitch, .. }) => pitch,
            (Function::Roll, AttitudeDead::Axial { roll, .. }) => roll,
            (Function::Climb, _) => cfg.climb_dead(),
            (Function::Yaw, _) => cfg.yaw_dead(),
        }
    }
}

/// Un valore che si cambia con un cursore.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Knob {
    Inner,
    Outer,
    ExpoNormal,
    ExpoCine,
}

impl Knob {
    pub const ALL: [Knob; 4] = [Knob::Inner, Knob::Outer, Knob::ExpoNormal, Knob::ExpoCine];

    pub fn label(self) -> &'static str {
        match self {
            Knob::Inner => "Zona morta interna",
            Knob::Outer => "Zona morta esterna",
            Knob::ExpoNormal => "Expo in Normale",
            Knob::ExpoCine => "Expo in Cine",
        }
    }

    /// I limiti del cursore: quelli della procedura nel nucleo.
    pub fn range(self) -> (f32, f32) {
        match self {
            Knob::Inner => (DZ_INNER_MIN, DZ_INNER_MAX),
            Knob::Outer => (DZ_OUTER_MIN, DZ_OUTER_MAX),
            Knob::ExpoNormal | Knob::ExpoCine => (0.0, EXPO_MAX),
        }
    }

    fn is_expo(self) -> bool {
        matches!(self, Knob::ExpoNormal | Knob::ExpoCine)
    }
}

/// Il valore `k` della funzione `f`; `None` per l'expo della salita, che non c'è.
pub fn knob(cfg: &ShapingConfig, f: Function, k: Knob) -> Option<f32> {
    let mut c = cfg.clone();
    knob_mut(&mut c, f, k).map(|v| *v)
}

fn knob_mut(cfg: &mut ShapingConfig, f: Function, k: Knob) -> Option<&mut f32> {
    let curve = match f {
        Function::Pitch => &mut cfg.pitch,
        Function::Roll => &mut cfg.roll,
        Function::Yaw => &mut cfg.yaw,
        Function::Climb => {
            return match k {
                Knob::Inner => Some(&mut cfg.climb.inner),
                Knob::Outer => Some(&mut cfg.climb.outer),
                Knob::ExpoNormal | Knob::ExpoCine => None,
            }
        }
    };
    Some(match k {
        Knob::Inner => &mut curve.dz.inner,
        Knob::Outer => &mut curve.dz.outer,
        Knob::ExpoNormal => &mut curve.expo_normal,
        Knob::ExpoCine => &mut curve.expo_cine,
    })
}

/// I punti della curva della funzione `f`: 101 ingressi da −1 a 1 (gli altri assi fermi),
/// con le unità che si mandano con la forma del nucleo (`ShapingConfig::shape_read`, Cine
/// al miscuglio `blend`) e la compensazione `first`.
pub fn curve_points(
    cfg: &ShapingConfig,
    f: Function,
    board_yaw_expo: bool,
    blend: f32,
    first: &FirstLive,
) -> Vec<(f32, f32)> {
    (0..=100)
        .map(|k| {
            let x = (k as f32 - 50.0) / 50.0;
            let mut read = [0.0; 4];
            if let Some(r) = read.get_mut(f.index()) {
                *r = x;
            }
            let sticks = cfg.shape_read(read, board_yaw_expo, blend);
            (x, f32::from(f.units(&to_units(&sticks, first))))
        })
        .collect()
}

/// L'asse di levetta mosso di più fra `rest` e `now`, almeno di `CAPTURE_MIN`, con il
/// verso: vero se è andato verso il negativo (la funzione lo prende invertito). I
/// grilletti non contano.
pub fn capture_axis(rest: &[f32; AXES], now: &[f32; AXES]) -> Option<(PadAxis, bool)> {
    PadAxis::ALL
        .iter()
        .filter(|a| a.is_stick())
        .filter_map(|&a| {
            let d = now.get(a.index())? - rest.get(a.index())?;
            (d.is_finite() && d.abs() >= CAPTURE_MIN).then_some((a, d))
        })
        .max_by(|x, y| x.1.abs().total_cmp(&y.1.abs()))
        .map(|(a, d)| (a, d < 0.0))
}

/// Le quattro levette di una lettura, nell'ordine di `PadAxis` (LeftX, LeftY, RightX,
/// RightY): quelle che la calibrazione misura.
fn sticks_of(axes: &[f32; AXES]) -> [f32; 4] {
    std::array::from_fn(|i| axes.get(i).copied().unwrap_or(f32::NAN))
}

/// La calibrazione guidata: `CAL_STILL` con le levette ferme (il centro è la media, il
/// rumore il massimo |valore − media|), poi la corsa (minimo e massimo) fino a «Fatto».
#[derive(Debug, Clone)]
pub struct Calibration {
    start: Instant,
    still: Vec<[f32; 4]>,
    min: [f32; 4],
    max: [f32; 4],
    travel: bool,
}

impl Calibration {
    pub fn start(now: Instant) -> Self {
        Calibration {
            start: now,
            still: Vec::new(),
            min: [f32::INFINITY; 4],
            max: [f32::NEG_INFINITY; 4],
            travel: false,
        }
    }

    /// Vero da `CAL_STILL` dopo l'inizio: si gira.
    pub fn in_travel(&self, now: Instant) -> bool {
        now.saturating_duration_since(self.start) >= CAL_STILL
    }

    /// Quanto resta delle levette ferme.
    pub fn still_left(&self, now: Instant) -> Duration {
        CAL_STILL.saturating_sub(now.saturating_duration_since(self.start))
    }

    /// Una lettura all'istante `now`. Una lettura non finita non conta.
    pub fn feed(&mut self, axes: &[f32; AXES], now: Instant) {
        let s = sticks_of(axes);
        if !s.iter().all(|v| v.is_finite()) {
            return;
        }
        if self.in_travel(now) {
            self.travel = true;
        } else {
            self.still.push(s);
        }
        for (i, v) in s.iter().enumerate() {
            if let (Some(lo), Some(hi)) = (self.min.get_mut(i), self.max.get_mut(i)) {
                *lo = lo.min(*v);
                *hi = hi.max(*v);
            }
        }
    }

    /// Le medie delle levette ferme; `None` senza letture ferme o prima della corsa.
    fn centers(&self) -> Option<[f32; 4]> {
        if !self.travel || self.still.is_empty() {
            return None;
        }
        let n = self.still.len() as f32;
        Some(std::array::from_fn(|i| {
            self.still
                .iter()
                .map(|s| s.get(i).copied().unwrap_or(0.0))
                .sum::<f32>()
                / n
        }))
    }

    /// Il rumore a riposo di ogni levetta.
    fn noises(&self) -> Option<[f32; 4]> {
        let c = self.centers()?;
        Some(std::array::from_fn(|i| {
            let mean = c.get(i).copied().unwrap_or(0.0);
            self.still
                .iter()
                .map(|s| (s.get(i).copied().unwrap_or(mean) - mean).abs())
                .fold(0.0, f32::max)
        }))
    }

    /// La calibrazione dei quattro assi delle levette.
    pub fn result(&self) -> Option<[AxisCal; 4]> {
        let c = self.centers()?;
        Some(std::array::from_fn(|i| AxisCal {
            center: c.get(i).copied().unwrap_or(0.0),
            min: self.min.get(i).copied().unwrap_or(-1.0),
            max: self.max.get(i).copied().unwrap_or(1.0),
        }))
    }

    /// Il rumore a riposo: il massimo sulle quattro levette, in unità grezze, senza tetto.
    pub fn rest_noise(&self) -> Option<f32> {
        self.noises().map(|n| n.into_iter().fold(0.0, f32::max))
    }

    /// La zona morta interna dal rumore (`inner_from_noise`).
    pub fn inner(&self) -> Option<f32> {
        self.rest_noise().map(inner_from_noise)
    }

    /// Vero se il rumore supera la zona morta massima: 1,3 × rumore > 0,25 (decisione 28).
    pub fn lowpass_needed(&self) -> Option<bool> {
        self.rest_noise().map(|n| NOISE_MARGIN * n > DZ_INNER_MAX)
    }

    /// La calibrazione nella forma `s`: i quattro assi, la zona morta interna di ogni
    /// funzione, il passa-basso e il rumore a riposo. Falso (e `s` com'era) senza un
    /// risultato.
    pub fn apply(&self, s: &mut ShapingConfig) -> bool {
        let (Some(cal), Some(inner), Some(lowpass), Some(noise)) = (
            self.result(),
            self.inner(),
            self.lowpass_needed(),
            self.rest_noise(),
        ) else {
            return false;
        };
        s.cal = cal;
        for f in Function::ALL {
            if let Some(v) = knob_mut(s, f, Knob::Inner) {
                *v = inner;
            }
        }
        s.lowpass = lowpass;
        s.rest_noise = Some(noise);
        true
    }

    /// Quello che la calibrazione dice dopo «Fatto».
    pub fn notes(&self) -> Vec<String> {
        let mut out = Vec::new();
        if self.lowpass_needed() == Some(true) {
            out.push(lowpass_text());
        }
        if self.rest_noise().is_some_and(too_noisy_for_bench) {
            out.push(TOO_NOISY_FOR_BENCH.to_string());
        }
        out
    }
}

/// La sorgente come si scrive: l'asse e, se c'è, l'inversione.
pub fn source_text(src: AxisSource) -> String {
    format!(
        "{}{}",
        axis_name(src.axis),
        if src.invert { ", invertita" } else { "" }
    )
}

/// Un numero della forma come si scrive.
fn value_text(v: f32) -> String {
    fmt::num(Some(f64::from(v)), 2)
}

/// Quello che cambia da `old` a `new`, una riga per voce.
pub fn changes(old: &ShapingConfig, new: &ShapingConfig) -> Vec<String> {
    let mut out = Vec::new();
    for f in Function::ALL {
        let (a, b) = (f.source(old), f.source(new));
        if a != b {
            out.push(format!(
                "{}: {} → {}",
                f.label(),
                source_text(a),
                source_text(b)
            ));
        }
    }
    for f in Function::ALL {
        for k in Knob::ALL {
            if let (Some(a), Some(b)) = (knob(old, f, k), knob(new, f, k)) {
                if a != b {
                    out.push(format!(
                        "{}: {} {} → {}",
                        f.label(),
                        k.label().to_lowercase(),
                        value_text(a),
                        value_text(b)
                    ));
                }
            }
        }
    }
    if old.cal != new.cal {
        out.push("Calibrazione delle levette: misura nuova".into());
    }
    if old.lowpass != new.lowpass {
        out.push(format!(
            "Filtro di {} ms: {}",
            LOWPASS_TAU.as_millis(),
            if new.lowpass { "acceso" } else { "spento" }
        ));
    }
    if old.rest_noise != new.rest_noise {
        let n = |v: Option<f32>| v.map_or(MISSING.to_string(), value_text);
        out.push(format!(
            "Rumore a riposo: {} → {}",
            n(old.rest_noise),
            n(new.rest_noise)
        ));
    }
    out
}

/// Una mappa di SDL qualsiasi, la stessa ai due lati: due configurazioni hanno la stessa
/// impronta con una mappa se e solo se l'hanno con ogni mappa.
const ANY_MAPPING: &str = "-";

/// Vero se passare da `old` a `new` cambia l'impronta della prova al banco: la regola è
/// quella del nucleo (`config::fingerprint`).
pub fn invalidates_bench(old: &PadConfig, new: &PadConfig) -> bool {
    fingerprint(old, ANY_MAPPING) != fingerprint(new, ANY_MAPPING)
}

/// Le frasi sulla prova al banco che dipendono da quello che la scheda cambia: perché la
/// modifica la invalida o no.
#[derive(Debug, Clone, Copy)]
pub struct BenchTexts {
    pub will_redo: &'static str,
    pub stays: &'static str,
    pub unchanged: &'static str,
}

/// Le frasi della scheda «Curve».
pub const SHAPING_BENCH: BenchTexts = BenchTexts {
    will_redo: BENCH_WILL_REDO,
    stays: BENCH_STAYS,
    unchanged: BENCH_UNCHANGED,
};

/// La frase sulla prova al banco prima di applicare, dai fatti: nessuna prova salvata,
/// una prova già da rifare, una che questa modifica invalida, una che resta (o, con la
/// validità non nota, quella che la modifica non tocca), con le parole `texts`.
pub fn bench_words(
    saved: bool,
    valid: Option<bool>,
    invalidated: bool,
    texts: &BenchTexts,
) -> (Tone, &'static str) {
    match (saved, valid, invalidated) {
        (false, _, _) => (Tone::Warn, BENCH_NONE),
        (true, Some(false), _) => (Tone::Warn, BENCH_ALREADY),
        (true, _, true) => (Tone::Warn, texts.will_redo),
        (true, Some(true), false) => (Tone::Ok, texts.stays),
        (true, None, false) => (Tone::Plain, texts.unchanged),
    }
}

/// Il tono della frase sulla prova al banco.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Tone {
    Warn,
    Ok,
    Plain,
}

/// Il salvataggio verso il runtime. `PilotHandle` lo fa in un thread suo; le prove lo
/// annotano.
pub trait Saver {
    /// Salva la forma `c` sopra la configurazione che sta nell'archivio ADESSO: l'esito
    /// arriva dal ricevitore.
    fn save_shaping(&self, c: ShapingConfig) -> Receiver<Result<(), ConfigError>>;
}

impl Saver for PilotHandle {
    fn save_shaping(&self, c: ShapingConfig) -> Receiver<Result<(), ConfigError>> {
        let pilot = self.clone();
        in_thread(move || pilot.save_shaping(c))
    }
}

/// Perché non c'è una configurazione da modificare: il file che non si carica (con il modo
/// di ripartire, se c'è) o nessun joypad scelto.
pub(super) fn no_config(ui: &mut Ui, t: &Tokens, s: &PilotStatus) {
    let text = match &s.config_error {
        Some(e) if reset_offered(e) => format!("Configurazione del joypad: {e}. {RESET_HINT}"),
        Some(e) => format!("Configurazione del joypad: {e}"),
        None => "Nessun joypad scelto: scegline uno nella scheda Volo".to_string(),
    };
    widgets::notice(ui, t, t.tx2, Icon::Dash, &text, false);
}

/// Un salvataggio in un thread suo (il disco non ferma l'interfaccia): l'esito arriva dal
/// ricevitore.
pub(super) fn in_thread(
    save: impl FnOnce() -> Result<(), ConfigError> + Send + 'static,
) -> Receiver<Result<(), ConfigError>> {
    let (tx, rx) = mpsc::channel();
    let failed = tx.clone();
    let spawned = std::thread::Builder::new()
        .name("gc-salva-joypad".into())
        .spawn(move || {
            let _ = tx.send(save());
        });
    if let Err(e) = spawned {
        let _ = failed.send(Err(ConfigError::Io(format!(
            "il salvataggio non è partito: {e}"
        ))));
    }
    rx
}

/// Una modifica della configurazione da confermare, per il pannello «La modifica».
pub(super) struct Proposal<'a> {
    /// La configurazione salvata.
    pub(super) stored: &'a PadConfig,
    /// La nota del titolo del pannello.
    pub(super) note: &'a str,
    /// La configurazione salvata con la bozza applicata; `None` senza bozza.
    pub(super) applied: Option<&'a PadConfig>,
    /// Quello che cambia, una riga per voce.
    pub(super) lines: Vec<String>,
    pub(super) texts: &'a BenchTexts,
    /// Perché «Applica» e il sì sono spenti (sola lettura, una bozza con problemi).
    pub(super) blocked: Option<&'a str>,
}

/// Il giro di una modifica comune alle schede: la domanda della conferma, il sì sotto la
/// guardia dei clic, il salvataggio in corso e il suo esito.
pub(super) struct EditFlow {
    /// La domanda della conferma è aperta.
    pub(super) ask: bool,
    /// Il salvataggio in corso.
    saving: Option<Receiver<Result<(), ConfigError>>>,
    /// L'esito dell'ultimo salvataggio.
    pub(super) outcome: Option<Result<(), ConfigError>>,
    guard: ClickGuard,
    /// La chiave del sì nella guardia.
    key: &'static str,
}

impl EditFlow {
    pub(super) fn new(key: &'static str) -> Self {
        Self {
            ask: false,
            saving: None,
            outcome: None,
            guard: ClickGuard::default(),
            key,
        }
    }

    /// Da chiamare all'inizio del disegno della scheda.
    pub(super) fn begin(&mut self, ui: &Ui) {
        self.guard.begin(ui);
    }

    pub(super) fn saving(&self) -> bool {
        self.saving.is_some()
    }

    /// L'esito del salvataggio, se è arrivato: vero se la configurazione è salvata.
    pub(super) fn poll(&mut self) -> bool {
        let Some(rx) = &self.saving else {
            return false;
        };
        let got = match rx.try_recv() {
            Ok(r) => r,
            Err(TryRecvError::Empty) => return false,
            Err(TryRecvError::Disconnected) => Err(ConfigError::Io(
                "il salvataggio si è interrotto senza esito".into(),
            )),
        };
        self.saving = None;
        let saved = got.is_ok();
        self.outcome = Some(got);
        saved
    }

    /// Via la domanda e l'esito (un altro joypad, nessun joypad, una modifica nuova).
    pub(super) fn forget(&mut self) {
        self.ask = false;
        self.outcome = None;
    }

    /// Il pannello «La modifica»: lo stato (parole con l'icona, mai il solo colore), i
    /// pulsanti con `extra` in fondo alla riga, la domanda con quello che cambia e la
    /// frase sulla prova al banco, il sì che chiama `save` con la configurazione applicata,
    /// e l'esito. Vero se la bozza va
    /// scartata.
    pub(super) fn panel(
        &mut self,
        ui: &mut Ui,
        t: &Tokens,
        s: &PilotStatus,
        p: Proposal<'_>,
        extra: impl FnOnce(&mut Ui),
        save: impl FnOnce(&PadConfig) -> Receiver<Result<(), ConfigError>>,
    ) -> bool {
        let mut discard = false;
        widgets::titled_panel(
            ui,
            t,
            "La modifica",
            p.note,
            |_| {},
            |ui| {
                widgets::panel_body(ui, 14, |ui| {
                    ui.spacing_mut().item_spacing.y = 10.0;
                    let shown = state_chips(self.saving(), p.applied.is_some(), s, p.stored);
                    chips(ui, t, &shown);
                    if !self.ask {
                        let busy = self.saving().then_some(SAVING);
                        ui.horizontal_wrapped(|ui| {
                            ui.spacing_mut().item_spacing = vec2(10.0, 8.0);
                            ui.set_min_height(BUTTON_ROW);
                            if p.applied.is_none() {
                                ui.add(Label::new(body_text(t, NO_EDIT_LINE)));
                            } else {
                                let off = busy.or(p.blocked);
                                if calib_ui::action_button(ui, t, APPLY, None, true, off) {
                                    self.ask = true;
                                }
                                if calib_ui::action_button(ui, t, DISCARD, None, false, busy) {
                                    discard = true;
                                }
                            }
                            extra(ui);
                        });
                    }
                    match p.applied {
                        Some(applied) if self.ask => {
                            discard = self.question(ui, t, s, applied, &p, save);
                        }
                        _ => self.ask = false,
                    }
                    if let Some(Err(e)) = &self.outcome {
                        widgets::notice(
                            ui,
                            t,
                            t.bad,
                            Icon::Cross,
                            &format!("Modifica non applicata: {e}"),
                            false,
                        );
                    }
                });
            },
        );
        discard
    }

    /// La domanda della conferma: che cosa cambia, che cosa succede alla prova al banco,
    /// il sì sotto la guardia, scartare e tornare a modificare. Vero se la bozza va
    /// scartata.
    fn question(
        &mut self,
        ui: &mut Ui,
        t: &Tokens,
        s: &PilotStatus,
        applied: &PadConfig,
        p: &Proposal<'_>,
        save: impl FnOnce(&PadConfig) -> Receiver<Result<(), ConfigError>>,
    ) -> bool {
        ui.add(
            Label::new(
                RichText::new(QUESTION)
                    .font(Face::Semibold.font(13.0))
                    .color(t.tx),
            )
            .wrap(),
        );
        for line in &p.lines {
            ui.add(
                Label::new(
                    RichText::new(format!("· {line}"))
                        .font(Face::Body.font(12.5))
                        .color(t.tx2),
                )
                .wrap(),
            );
        }
        let (kind, words) = bench_words(
            p.stored.bench.is_some(),
            s.bench_valid,
            invalidates_bench(p.stored, applied),
            p.texts,
        );
        let (tone, glyph) = match kind {
            Tone::Warn => (t.warn, Icon::Alert),
            Tone::Ok => (t.ok, Icon::Check),
            Tone::Plain => (t.tx2, Icon::Dash),
        };
        widgets::notice(ui, t, tone, glyph, words, false);
        let mut discard = false;
        ui.horizontal_wrapped(|ui| {
            ui.spacing_mut().item_spacing = vec2(10.0, 8.0);
            let key = (&mut self.guard, self.key);
            if calib_ui::guarded_button(ui, t, key, CONFIRM, None, true, p.blocked) {
                self.saving = Some(save(applied));
                self.ask = false;
                self.outcome = None;
                return;
            }
            if calib_ui::action_button(ui, t, DISCARD, None, false, None) {
                discard = true;
                self.ask = false;
            }
            if calib_ui::action_button(ui, t, BACK, None, false, None) {
                self.ask = false;
            }
        });
        discard
    }
}

/// Le pastiglie dello stato di una modifica: in salvataggio, modificata o applicata, e
/// la prova al banco da rifare.
fn state_chips(saving: bool, draft: bool, s: &PilotStatus, stored: &PadConfig) -> Vec<Chip> {
    let mut out = vec![if saving {
        Chip::Saving
    } else if draft {
        Chip::Modified
    } else {
        Chip::Applied
    }];
    if stored.bench.is_some() && s.bench_valid == Some(false) {
        out.push(Chip::BenchRedo);
    }
    out
}

/// «Assegna» in corso: la funzione, le letture di partenza e l'ora.
#[derive(Debug, Clone)]
struct Capture {
    f: Function,
    rest: [f32; AXES],
    since: Instant,
}

/// Le chiavi della guardia.
const KEY_CONFIRM: &str = "curve-applica";

/// La larghezza del disegno di una curva e la sua altezza.
pub const CHART: Vec2 = vec2(260.0, 150.0);
/// Da questa larghezza il disegno sta accanto ai cursori.
pub const SIDE_BY_SIDE_FROM: f32 = 860.0;

/// Quello che i pannelli delle funzioni leggono in un giro.
struct Edit<'a> {
    /// La configurazione salvata.
    stored: &'a PadConfig,
    /// Quella mostrata: la bozza o, senza, la salvata.
    shown: &'a PadConfig,
    /// La compensazione della forma del runtime.
    first: FirstLive,
    read_only: bool,
}

/// L'altezza della riga dei pulsanti della modifica: c'è anche senza pulsanti, così
/// quello che segue non si sposta.
const BUTTON_ROW: f32 = 32.0;

/// La scheda «Curve».
pub struct CurvesTab {
    /// La bozza: solo la forma delle levette con le modifiche non applicate; il resto
    /// della configurazione (prova al banco, pulsanti) è sempre quello dell'archivio.
    draft: Option<ShapingConfig>,
    /// Il joypad (GUID) della bozza.
    pad: Option<String>,
    /// La conferma, il salvataggio e il suo esito.
    flow: EditFlow,
    capture: Option<Capture>,
    calibration: Option<Calibration>,
    /// Quello che l'ultima calibrazione ha detto.
    cal_notes: Vec<String>,
    /// Le letture mostrate: cambiano solo oltre `sticks::READ_STEP`.
    shown: Option<[f32; AXES]>,
    /// L'ora da cui contano i tempi dei giri.
    base: Instant,
}

impl Default for CurvesTab {
    fn default() -> Self {
        Self::new()
    }
}

impl CurvesTab {
    pub fn new() -> Self {
        Self {
            draft: None,
            pad: None,
            flow: EditFlow::new(KEY_CONFIRM),
            capture: None,
            calibration: None,
            cal_notes: Vec::new(),
            shown: None,
            base: Instant::now(),
        }
    }

    /// L'esito del salvataggio, se è arrivato: vero se la configurazione è salvata (la
    /// pagina la rilegge dall'archivio prima di disegnare).
    pub fn poll(&mut self) -> bool {
        let saved = self.flow.poll();
        if saved {
            self.draft = None;
        }
        saved
    }

    pub fn ui(&mut self, ui: &mut Ui, cx: &mut PageCx, v: &JoypadView) {
        self.draw(ui, cx.tokens, v, cx.pilot);
    }

    /// Il disegno, con il salvataggio `ctl`.
    pub fn draw(&mut self, ui: &mut Ui, t: &Tokens, v: &JoypadView, ctl: &dyn Saver) {
        self.flow.begin(ui);
        ui.spacing_mut().item_spacing.y = PANEL_GAP;
        let s = v.status;
        let at = self.base + Duration::from_secs_f64(ui.input(|i| i.time).max(0.0));
        let live = SticksTab::read_now(s);
        let moved = steady(&mut self.shown, live);
        let Some(stored) = v.config else {
            self.forget();
            no_config(ui, t, s);
            return;
        };
        if self.pad.as_ref().is_some_and(|g| *g != stored.guid) {
            self.forget();
        }
        let blocker = s.config_edit_blocker().map(|e| e.to_string());
        if blocker.is_some() {
            self.capture = None;
            self.calibration = None;
        }
        self.follow_capture(ui, stored, live, at);
        self.follow_calibration(live, at);
        if moved || self.flow.saving() || self.capture.is_some() || self.calibration.is_some() {
            ui.ctx().request_repaint_after(MOVING_REPAINT);
        }
        if let Some(why) = &blocker {
            widgets::notice(
                ui,
                t,
                t.tx2,
                Icon::Lock,
                &format!("Sola lettura: {why}"),
                false,
            );
        }
        self.state(ui, t, s, stored, blocker.is_some(), ctl);
        self.calibration_panel(ui, t, s, stored, blocker.is_some(), at);
        let shown = self.draft.as_ref().map_or_else(
            || stored.clone(),
            |d| PadConfig {
                shaping: d.clone(),
                ..stored.clone()
            },
        );
        let e = Edit {
            stored,
            shown: &shown,
            first: s.compensation.map_or(NO_COMPENSATION, |b| b.first_live()),
            read_only: blocker.is_some(),
        };
        ui.add(
            Label::new(
                RichText::new(LEGEND)
                    .font(Face::Body.font(12.5))
                    .color(t.tx2),
            )
            .wrap(),
        );
        if shown.shaping.lowpass {
            ui.add(
                Label::new(
                    RichText::new(format!("Filtro acceso: {NO_LOWPASS_PREVIEW}"))
                        .font(Face::Body.font(12.5))
                        .color(t.tx2),
                )
                .wrap(),
            );
        }
        for f in Function::ALL {
            self.function_panel(ui, t, v, &e, f);
        }
    }

    /// Via la bozza e quello che le sta attorno (un altro joypad, nessun joypad).
    fn forget(&mut self) {
        self.draft = None;
        self.pad = None;
        self.flow.forget();
        self.capture = None;
        self.calibration = None;
        self.cal_notes.clear();
    }

    /// La bozza, fatta dalla configurazione salvata alla prima modifica.
    fn edit(&mut self, stored: &PadConfig) -> &mut ShapingConfig {
        self.flow.outcome = None;
        self.pad = Some(stored.guid.clone());
        self.draft.get_or_insert_with(|| stored.shaping.clone())
    }

    /// Dopo una modifica: una bozza uguale alla configurazione salvata non è una bozza.
    fn settle(&mut self, stored: &PadConfig) {
        if self.draft.as_ref() == Some(&stored.shaping) {
            self.draft = None;
            self.flow.ask = false;
        }
    }

    /// «Assegna» in corso: la levetta mossa la prende, Esc o `CAPTURE_TIMEOUT` la
    /// annullano, il joypad che smette di essere vivo pure.
    fn follow_capture(
        &mut self,
        ui: &mut Ui,
        stored: &PadConfig,
        live: Option<[f32; AXES]>,
        at: Instant,
    ) {
        let Some(c) = self.capture.clone() else {
            return;
        };
        let escape = ui.input_mut(|i| i.consume_key(Modifiers::NONE, Key::Escape));
        let Some(axes) = live else {
            self.capture = None;
            return;
        };
        if escape || at.saturating_duration_since(c.since) >= CAPTURE_TIMEOUT {
            self.capture = None;
            return;
        }
        if let Some((axis, invert)) = capture_axis(&c.rest, &axes) {
            self.capture = None;
            let d = self.edit(stored);
            *c.f.source_mut(d) = AxisSource { axis, invert };
            self.settle(stored);
        }
    }

    /// La calibrazione in corso prende le letture del joypad vivo; senza, si annulla.
    fn follow_calibration(&mut self, live: Option<[f32; AXES]>, at: Instant) {
        let Some(cal) = self.calibration.as_mut() else {
            return;
        };
        match live {
            Some(axes) => cal.feed(&axes, at),
            None => {
                self.calibration = None;
                self.cal_notes = vec![CAL_LOST.to_string()];
            }
        }
    }

    /// Il pannello della modifica (`EditFlow::panel`) con quello che cambia nella forma.
    fn state(
        &mut self,
        ui: &mut Ui,
        t: &Tokens,
        s: &PilotStatus,
        stored: &PadConfig,
        read_only: bool,
        ctl: &dyn Saver,
    ) {
        let draft = self.draft.clone();
        let applied = draft.as_ref().map(|d| PadConfig {
            shaping: d.clone(),
            ..stored.clone()
        });
        let p = Proposal {
            stored,
            note: "le curve si provano dal vivo; quello che si manda cambia solo con la conferma",
            applied: applied.as_ref(),
            lines: draft
                .as_ref()
                .map(|d| changes(&stored.shaping, d))
                .unwrap_or_default(),
            texts: &SHAPING_BENCH,
            blocked: read_only.then_some(READ_ONLY),
        };
        let save = |a: &PadConfig| ctl.save_shaping(a.shaping.clone());
        if self.flow.panel(ui, t, s, p, |_| {}, save) {
            self.draft = None;
        }
    }

    /// La calibrazione guidata.
    fn calibration_panel(
        &mut self,
        ui: &mut Ui,
        t: &Tokens,
        s: &PilotStatus,
        stored: &PadConfig,
        read_only: bool,
        at: Instant,
    ) {
        widgets::titled_panel(
            ui,
            t,
            "Calibrazione guidata",
            "centro, corsa e rumore a riposo delle levette",
            |_| {},
            |ui| {
                widgets::panel_body(ui, 14, |ui| {
                    ui.spacing_mut().item_spacing.y = 10.0;
                    match self.calibration.clone() {
                        None => {
                            let alive = s.health == PadHealth::Alive;
                            let off = if read_only {
                                Some(READ_ONLY)
                            } else if self.capture.is_some() || self.flow.saving() {
                                Some(BUSY)
                            } else if !alive {
                                Some(NEEDS_LIVE_PAD)
                            } else {
                                None
                            };
                            if calib_ui::action_button(ui, t, CALIBRATE, None, false, off) {
                                self.calibration = Some(Calibration::start(at));
                                self.cal_notes.clear();
                            }
                        }
                        Some(cal) => {
                            let travel = cal.in_travel(at);
                            let text = if travel {
                                CAL_TRAVEL.to_string()
                            } else {
                                cal_still_text()
                            };
                            ui.horizontal(|ui| {
                                ui.spacing_mut().item_spacing.x = 10.0;
                                ui.add(Label::new(body_text(t, &text)));
                                let left = format!(
                                    "{} s",
                                    fmt::num(Some(cal.still_left(at).as_secs_f64()), 1)
                                );
                                cell(ui, num_width(ui, "0,0 s"), num_text(&left, t.tx2), true);
                            });
                            ui.horizontal_wrapped(|ui| {
                                ui.spacing_mut().item_spacing = vec2(10.0, 8.0);
                                let off = if !travel {
                                    Some(cal_still_text())
                                } else if cal.result().is_none() {
                                    Some(NO_STILL_READINGS.to_string())
                                } else {
                                    None
                                };
                                if calib_ui::action_button(ui, t, DONE, None, true, off.as_deref())
                                {
                                    let d = self.edit(stored);
                                    if cal.apply(d) {
                                        self.cal_notes = cal.notes();
                                    }
                                    self.calibration = None;
                                    self.settle(stored);
                                }
                                if calib_ui::action_button(ui, t, CANCEL, None, false, None) {
                                    self.calibration = None;
                                }
                            });
                        }
                    }
                    for note in &self.cal_notes {
                        widgets::notice(ui, t, t.warn, Icon::Alert, note, false);
                    }
                });
            },
        );
    }

    /// Il pannello di una funzione: l'asse e «Assegna», il disegno con i valori dal vivo
    /// e i cursori.
    fn function_panel(&mut self, ui: &mut Ui, t: &Tokens, v: &JoypadView, e: &Edit, f: Function) {
        let s = v.status;
        let note = match s.drive {
            DriveMode::Normal => "curva in Normale",
            DriveMode::Cine => "curva in Cine",
        };
        let axes = self.shown;
        widgets::titled_panel(
            ui,
            t,
            f.label(),
            note,
            |_| {},
            |ui| {
                widgets::panel_body(ui, 14, |ui| {
                    ui.spacing_mut().item_spacing.y = 10.0;
                    self.source_row(ui, t, e, f, s.health == PadHealth::Alive);
                    let body = |ui: &mut Ui| {
                        chart_block(ui, t, s, &e.shown.shaping, &e.first, f, axes);
                    };
                    if ui.available_width() >= SIDE_BY_SIDE_FROM {
                        ui.horizontal_top(|ui| {
                            ui.spacing_mut().item_spacing.x = PANEL_GAP;
                            ui.vertical(body);
                            ui.vertical(|ui| self.knobs(ui, t, v, e, f));
                        });
                    } else {
                        body(ui);
                        self.knobs(ui, t, v, e, f);
                    }
                });
            },
        );
    }

    /// L'asse della funzione e «Assegna», o le parole di «Assegna» in corso.
    fn source_row(&mut self, ui: &mut Ui, t: &Tokens, e: &Edit, f: Function, alive: bool) {
        ui.add(
            Label::new(body_text(
                t,
                &format!("Asse: {}", source_text(f.source(&e.shown.shaping))),
            ))
            .wrap(),
        );
        let capturing = self.capture.as_ref().map(|c| c.f);
        if capturing == Some(f) {
            ui.add(
                Label::new(
                    RichText::new(f.prompt())
                        .font(Face::Semibold.font(13.0))
                        .color(t.acc),
                )
                .wrap(),
            );
            ui.horizontal_wrapped(|ui| {
                ui.spacing_mut().item_spacing = vec2(10.0, 8.0);
                ui.add(Label::new(
                    RichText::new(capture_hint())
                        .font(Face::Body.font(12.5))
                        .color(t.tx2),
                ));
                if calib_ui::action_button(ui, t, CANCEL, None, false, None) {
                    self.capture = None;
                }
            });
            return;
        }
        let off = if e.read_only {
            Some(READ_ONLY)
        } else if capturing.is_some() || self.calibration.is_some() || self.flow.saving() {
            Some(BUSY)
        } else if !alive {
            Some(NEEDS_LIVE_PAD)
        } else {
            None
        };
        if calib_ui::action_button(ui, t, f.assign(), None, false, off) {
            if let Some(rest) = self.shown {
                let at = self.base + Duration::from_secs_f64(ui.input(|i| i.time).max(0.0));
                self.capture = Some(Capture { f, rest, since: at });
            }
        }
    }

    /// I cursori della funzione: un valore per riga, con la sua etichetta di procedura.
    fn knobs(&mut self, ui: &mut Ui, t: &Tokens, v: &JoypadView, e: &Edit, f: Function) {
        ui.spacing_mut().item_spacing.y = 8.0;
        let board_expo = f == Function::Yaw && v.status.board_yaw_expo;
        let label_w = Knob::ALL
            .iter()
            .map(|k| text_width(ui, body_text(t, k.label())))
            .fold(0.0, f32::max);
        let enabled = !e.read_only && !self.flow.saving();
        for k in Knob::ALL {
            let Some(mut value) = knob(&e.shown.shaping, f, k) else {
                continue;
            };
            if k.is_expo() && board_expo {
                continue;
            }
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = 10.0;
                cell(ui, label_w, body_text(t, k.label()), false);
                let (lo, hi) = k.range();
                let before = value;
                let slider = Slider::new(&mut value, lo..=hi)
                    .show_value(false)
                    .step_by(0.01);
                fields::slider(ui, t, enabled, slider);
                ui.add_enabled_ui(enabled, |ui| {
                    let shown = value_text(value);
                    fields::value_field(ui, t, (f, k), &mut value, lo..=hi, &shown);
                });
                if value != before {
                    let d = self.edit(e.stored);
                    if let Some(x) = knob_mut(d, f, k) {
                        *x = value;
                    }
                    self.settle(e.stored);
                }
                calib_ui::procedure_tag(ui, t, TagKind::Choice);
            });
        }
        let line = match f {
            Function::Climb => Some(NO_CLIMB_EXPO.to_string()),
            Function::Yaw if board_expo => Some(board_expo_text(v.pilot_y_expo)),
            _ => None,
        };
        if let Some(line) = line {
            ui.add(Label::new(RichText::new(line).font(Face::Body.font(12.5)).color(t.tx2)).wrap());
        }
    }
}

/// Una pastiglia dello stato.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Chip {
    Saving,
    Modified,
    Applied,
    BenchRedo,
}

impl Chip {
    const ALL: [Chip; 4] = [Chip::Saving, Chip::Modified, Chip::Applied, Chip::BenchRedo];

    fn look(self, t: &Tokens) -> (Icon, Color32, &'static str) {
        match self {
            Chip::Saving => (Icon::Dash, t.tx2, SAVING),
            Chip::Modified => (Icon::Alert, t.warn, MODIFIED),
            Chip::Applied => (Icon::Check, t.ok, APPLIED),
            Chip::BenchRedo => (Icon::Alert, t.warn, BENCH_REDO),
        }
    }
}

/// Le pastiglie in una riga, ognuna nel posto della più larga: le parole che cambiano non
/// spostano niente.
pub(super) fn chips(ui: &mut Ui, t: &Tokens, shown: &[Chip]) {
    let width = Chip::ALL
        .iter()
        .map(|c| widgets::chip_width(ui, c.look(t).2))
        .fold(0.0, f32::max);
    ui.horizontal_wrapped(|ui| {
        ui.spacing_mut().item_spacing = vec2(10.0, 8.0);
        for slot in 0..2 {
            let (rect, _) = ui.allocate_exact_size(vec2(width, CHIP_HEIGHT), Sense::hover());
            if let Some(c) = shown.get(slot) {
                let (icon, color, word) = c.look(t);
                let painter = ui.painter().clone();
                widgets::paint_chip(ui, &painter, rect.left_center(), color, icon, word);
            }
        }
    });
}

/// Il disegno della curva con i valori dal vivo sotto: letto (la funzione calibrata e
/// invertita, prima della forma; la cella lo dice «calibrato») e sagomato (le unità che la forma mostrata manderebbe).
fn chart_block(
    ui: &mut Ui,
    t: &Tokens,
    s: &PilotStatus,
    cfg: &ShapingConfig,
    first: &FirstLive,
    f: Function,
    axes: Option<[f32; AXES]>,
) {
    let pts = curve_points(cfg, f, s.board_yaw_expo, s.drive_blend, first);
    let raw = axes.and_then(|a| cfg.read(&a).get(f.index()).copied().flatten());
    let shaped = axes.map(|a| {
        let sticks = cfg.preview(&a, s.board_yaw_expo, s.drive_blend);
        f.units(&to_units(&sticks, first))
    });
    let zone = s.compensation.map(|_| f.board_zone(first));
    chart(
        ui,
        t,
        f,
        &pts,
        f.pad_dead(cfg),
        zone,
        raw.zip(shaped).map(|(x, y)| (x, f.norm(f32::from(y)))),
    );
    let read_w = text_width(ui, caps(t, "calibrato")).max(num_width(ui, "−1,00"));
    let sent_w = text_width(ui, caps(t, "sagomato")).max(num_width(ui, "−1000"));
    ui.horizontal(|ui| {
        ui.spacing_mut().item_spacing.x = 12.0;
        cell(ui, read_w, caps(t, "calibrato"), true);
        cell(ui, sent_w, caps(t, "sagomato"), true);
    });
    ui.horizontal(|ui| {
        ui.spacing_mut().item_spacing.x = 12.0;
        let r = raw.map_or(MISSING.to_string(), signed);
        cell(ui, read_w, num_text(&r, t.tx3), true);
        let y = shaped.map_or(MISSING.to_string(), |v| f.units_text(v));
        cell(ui, sent_w, num_text(&y, t.acc), true);
    });
    if s.compensation.is_none() {
        ui.scope(|ui| {
            ui.set_max_width(CHART.x);
            ui.add(
                Label::new(
                    RichText::new("Compensazione della scheda: — (RC1-4 e THR_DZ non letti)")
                        .font(Face::Body.font(12.0))
                        .color(t.tx3),
                )
                .wrap(),
            );
        });
    }
}

/// Il disegno di una curva, sempre della stessa misura: la croce, la zona morta del joypad
/// in fascia (`*-set-soft`), quella della scheda in linee, la curva (`*-set`), il letto
/// (cerchio, testo 3) sulla diagonale e il sagomato (punto, `*-set`).
fn chart(
    ui: &mut Ui,
    t: &Tokens,
    f: Function,
    pts: &[(f32, f32)],
    pad_dead: f32,
    board: Option<(f32, f32)>,
    live: Option<(f32, f32)>,
) {
    let (rect, _) = ui.allocate_exact_size(CHART, Sense::hover());
    let p = ui.painter();
    p.rect_filled(rect, CornerRadius::same(6), t.inset);
    let inner = rect.shrink(8.0);
    let at = |x: f32, y: f32| -> Pos2 {
        pos2(
            inner.center().x + x.clamp(-1.0, 1.0) * inner.width() / 2.0,
            inner.center().y - y.clamp(-1.0, 1.0) * inner.height() / 2.0,
        )
    };
    let dz = pad_dead.clamp(0.0, 1.0);
    p.rect_filled(
        Rect::from_min_max(at(-dz, 1.0), at(dz, -1.0)),
        CornerRadius::ZERO,
        t.acc_soft,
    );
    let thin = Stroke::new(1.0, t.line);
    p.line_segment([at(-1.0, 0.0), at(1.0, 0.0)], thin);
    p.line_segment([at(0.0, -1.0), at(0.0, 1.0)], thin);
    if let Some((up, down)) = board {
        let line = Stroke::new(1.5, t.line2);
        p.line_segment([at(-1.0, up), at(1.0, up)], line);
        p.line_segment([at(-1.0, -down), at(1.0, -down)], line);
    }
    let curve: Vec<Pos2> = pts.iter().map(|&(x, y)| at(x, f.norm(y))).collect();
    p.add(Shape::line(curve, Stroke::new(2.0, t.acc)));
    if let Some((x, y)) = live {
        p.circle_stroke(at(x, x), 3.5, Stroke::new(1.2, t.tx3));
        p.circle_filled(at(x, y), 4.5, t.acc);
    }
}

#[cfg(test)]
mod tests {
    use std::cell::RefCell;

    use eframe::egui::{self, Event};
    use gc_core::pilot::board::{BoardModel, Channel};
    use gc_core::pilot::config::{BenchPass, PassFacts};
    use gc_core::pilot::{Activation, PadBattery};

    use super::*;
    use crate::pages::joypad::flight::tests::{alive, view};
    use crate::testkit;
    use crate::theme::{self, ThemeKind};

    const GUID: &str = "0123456789abcdef0123456789abcdef";

    fn ms(v: u64) -> Duration {
        Duration::from_millis(v)
    }

    fn close(a: f32, b: f32) {
        assert!((a - b).abs() < 1e-4, "{a} ≠ {b}");
    }

    /// Le letture con le quattro levette a `v` e i grilletti a `trig`.
    fn axes(v: [f32; 4], trig: f32) -> [f32; AXES] {
        [v[0], v[1], v[2], v[3], trig, trig]
    }

    #[test]
    fn curve_points_cover_the_range() {
        let cfg = ShapingConfig::default();
        let pts = curve_points(&cfg, Function::Roll, false, 0.0, &NO_COMPENSATION);
        assert_eq!(pts.len(), 101);
        assert_eq!(pts.first(), Some(&(-1.0, -1000.0)));
        assert_eq!(pts.last(), Some(&(1.0, 1000.0)));
        assert_eq!(pts.get(50), Some(&(0.0, 0.0)));
        // La salita va da 0 a 1000, ferma a 500.
        let climb = curve_points(&cfg, Function::Climb, false, 0.0, &NO_COMPENSATION);
        assert_eq!(climb.first().map(|p| p.1), Some(0.0));
        assert_eq!(climb.get(50).map(|p| p.1), Some(500.0));
        assert_eq!(climb.last().map(|p| p.1), Some(1000.0));
    }

    /// Con la scheda la curva parte dalla prima unità viva appena fuori dalla zona morta
    /// del joypad; in Cine finisce a metà.
    #[test]
    fn curve_points_follow_the_board_and_cine() {
        let cfg = ShapingConfig::default();
        let c = Channel {
            min: 1100,
            max: 1900,
            trim: 1500,
            dz: 20,
        };
        let board = BoardModel {
            roll: c,
            pitch: c,
            throttle: c,
            yaw: c,
            thr_dz: 100,
        };
        let live = board.first_live();
        let pts = curve_points(&cfg, Function::Roll, false, 0.0, &live);
        let first_moving = pts
            .iter()
            .find(|p| p.0 > 0.0 && p.1 != 0.0)
            .copied()
            .expect("un punto vivo");
        assert!(first_moving.0 > cfg.roll.dz.inner, "{first_moving:?}");
        assert!(first_moving.1 >= f32::from(live.roll.0), "{first_moving:?}");
        let cine = curve_points(&cfg, Function::Roll, false, 1.0, &NO_COMPENSATION);
        assert_eq!(cine.last().map(|p| p.1), Some(500.0));
    }

    #[test]
    fn capture_picks_the_largest_stick_motion() {
        let rest = [0.0; AXES];
        let mut now = rest;
        now[PadAxis::RightY.index()] = -0.8;
        now[PadAxis::LeftX.index()] = 0.6;
        assert_eq!(capture_axis(&rest, &now), Some((PadAxis::RightY, true)));
        let mut triggers = rest;
        triggers[PadAxis::LeftTrigger.index()] = 1.0;
        triggers[PadAxis::RightX.index()] = 0.55;
        assert_eq!(
            capture_axis(&rest, &triggers),
            Some((PadAxis::RightX, false))
        );
        let small = [0.4, -0.45, 0.3, 0.49, 1.0, 1.0];
        assert_eq!(capture_axis(&rest, &small), None);
    }

    /// Due secondi di levette a 0,02 ± 0,03 (un grilletto che si muove di 0,5), poi la
    /// corsa da −0,92 a 0,97.
    fn measured(amp: f32) -> (Calibration, Instant) {
        let t0 = Instant::now();
        let mut c = Calibration::start(t0);
        for k in 0..100u64 {
            let sign = if k % 2 == 0 { 1.0 } else { -1.0 };
            let trig = if k % 2 == 0 { 0.5 } else { 0.0 };
            c.feed(&axes([0.02 + sign * amp; 4], trig), t0 + ms(19 * k));
        }
        let t1 = t0 + CAL_STILL;
        for (k, v) in [-0.92, 0.97, 0.3].into_iter().enumerate() {
            c.feed(&axes([v; 4], 1.0), t1 + ms(100 * k as u64));
        }
        (c, t1)
    }

    #[test]
    fn calibration_measures_center_noise_and_travel() {
        let (c, _) = measured(0.03);
        let cal = c.result().expect("risultato");
        for a in cal {
            close(a.center, 0.02);
            close(a.min, -0.92);
            close(a.max, 0.97);
        }
        close(c.inner().expect("zona"), inner_from_noise(0.03));
        close(c.inner().expect("zona"), 0.05);
        // Prima della corsa non c'è risultato.
        let mut early = Calibration::start(Instant::now());
        early.feed(&[0.0; AXES], Instant::now());
        assert_eq!(early.result(), None);
    }

    #[test]
    fn noisy_pad_turns_on_the_lowpass() {
        assert_eq!(measured(0.2).0.lowpass_needed(), Some(true));
        assert_eq!(measured(0.1).0.lowpass_needed(), Some(false));
        let mut s = ShapingConfig::default();
        assert!(measured(0.2).0.apply(&mut s));
        assert!(s.lowpass);
        assert!(measured(0.1).0.apply(&mut s));
        assert!(!s.lowpass);
    }

    /// Il rumore salvato è quello delle levette (il grilletto non conta), la forma dopo
    /// «Fatto» lo porta, e l'impronta della prova non cambia.
    #[test]
    fn calibration_saves_the_rest_noise() {
        let (c, _) = measured(0.03);
        close(c.rest_noise().expect("rumore"), 0.03);
        let before = PadConfig::defaults(GUID, "joypad");
        assert_eq!(before.shaping.rest_noise, None);
        let mut after = before.clone();
        assert!(c.apply(&mut after.shaping));
        close(after.shaping.rest_noise.expect("salvato"), 0.03);
        assert!(after.issues().is_empty(), "{:?}", after.issues());
        assert!(!invalidates_bench(&before, &after));
    }

    #[test]
    fn a_pad_too_noisy_for_the_bench_is_told_at_calibration() {
        let noisy = measured(0.2).0;
        assert_eq!(noisy.lowpass_needed(), Some(true));
        assert!(noisy.notes().contains(&TOO_NOISY_FOR_BENCH.to_string()));
        assert!(noisy.notes().contains(&lowpass_text()));
        assert!(measured(0.1).0.notes().is_empty());
    }

    /// Le uscite annotate: le configurazioni salvate e l'esito da dare.
    #[derive(Default)]
    struct Rec {
        saved: RefCell<Vec<ShapingConfig>>,
        answer: RefCell<Option<ConfigError>>,
    }

    impl Saver for Rec {
        fn save_shaping(&self, c: ShapingConfig) -> Receiver<Result<(), ConfigError>> {
            self.saved.borrow_mut().push(c);
            let (tx, rx) = mpsc::channel();
            let _ = tx.send(self.answer.borrow().clone().map_or(Ok(()), Err));
            rx
        }
    }

    /// Lo stato da cui si può cambiare: il joypad vivo, la scheda disarmata.
    fn free() -> PilotStatus {
        let mut s = alive(PadBattery::NoBattery);
        s.armed = Some(false);
        s
    }

    /// Un contesto egui con il tempo dei giri guidato dalle prove.
    struct Drive {
        ctx: egui::Context,
        time: f64,
        /// Senza la configurazione dell'archivio (file guasto, nessun joypad).
        no_config: bool,
    }

    impl Drive {
        fn new() -> Drive {
            Drive {
                ctx: testkit::context(ThemeKind::Dark, 1.0),
                time: 0.0,
                no_config: false,
            }
        }

        fn frame(
            &mut self,
            events: Vec<Event>,
            tab: &mut CurvesTab,
            s: &PilotStatus,
            cfg: &PadConfig,
            ctl: &dyn Saver,
        ) -> egui::FullOutput {
            self.time += 1.0 / 60.0;
            let input = egui::RawInput {
                screen_rect: Some(Rect::from_min_size(Pos2::ZERO, vec2(1000.0, 4000.0))),
                time: Some(self.time),
                events,
                ..Default::default()
            };
            let t = theme::tokens(ThemeKind::Dark);
            let mut out = self.ctx.run_ui(input, |ui| {
                tab.poll();
                let mut v = view(s, 724.0);
                v.config = (!self.no_config).then_some(cfg);
                tab.draw(ui, &t, &v, ctl);
            });
            out.textures_delta.clear();
            out
        }

        fn shapes(
            &mut self,
            tab: &mut CurvesTab,
            s: &PilotStatus,
            cfg: &PadConfig,
            ctl: &dyn Saver,
        ) -> testkit::Shapes {
            testkit::shapes(
                &self
                    .frame(vec![Event::PointerGone], tab, s, cfg, ctl)
                    .shapes,
            )
        }

        /// Un clic sul testo `text`, dopo la guardia dei clic.
        fn click(
            &mut self,
            text: &str,
            tab: &mut CurvesTab,
            s: &PilotStatus,
            cfg: &PadConfig,
            ctl: &dyn Saver,
        ) {
            self.time += 1.0;
            let shapes = self.shapes(tab, s, cfg, ctl);
            let at = find(&shapes, text)
                .unwrap_or_else(|| panic!("«{text}» non c'è: {:?}", all(&shapes)))
                .center();
            let button = |pressed| Event::PointerButton {
                pos: at,
                button: egui::PointerButton::Primary,
                pressed,
                modifiers: Modifiers::NONE,
            };
            self.frame(
                vec![Event::PointerMoved(at), button(true)],
                tab,
                s,
                cfg,
                ctl,
            );
            self.frame(vec![button(false)], tab, s, cfg, ctl);
            self.frame(vec![Event::PointerGone], tab, s, cfg, ctl);
        }

        fn key(
            &mut self,
            key: Key,
            tab: &mut CurvesTab,
            s: &PilotStatus,
            cfg: &PadConfig,
            ctl: &dyn Saver,
        ) {
            let event = |pressed| Event::Key {
                key,
                physical_key: None,
                pressed,
                repeat: false,
                modifiers: Modifiers::NONE,
            };
            self.frame(vec![event(true), event(false)], tab, s, cfg, ctl);
        }
    }

    fn all(s: &testkit::Shapes) -> Vec<String> {
        s.texts.iter().map(|d| d.text.clone()).collect()
    }

    fn find(s: &testkit::Shapes, text: &str) -> Option<Rect> {
        s.texts.iter().find(|d| d.text == text).map(|d| d.rect)
    }

    fn has(s: &testkit::Shapes, part: &str) -> bool {
        s.texts.iter().any(|d| d.text.contains(part))
    }

    fn upper(s: &testkit::Shapes, word: &str) -> bool {
        has(s, &word.to_uppercase())
    }

    /// Una modifica cambia l'anteprima e lo stato, non quello che si salva; «Scarta la
    /// modifica» la toglie.
    #[test]
    fn an_edit_previews_without_saving_and_can_be_discarded() {
        let rec = Rec::default();
        let cfg = PadConfig::defaults(GUID, "joypad");
        let mut s = free();
        if let Some(snap) = s.snapshot.as_mut() {
            snap.axes[PadAxis::RightX.index()] = 0.6;
        }
        let mut tab = CurvesTab::new();
        let mut d = Drive::new();
        let before = d.shapes(&mut tab, &s, &cfg, &rec);
        assert!(upper(&before, APPLIED), "{:?}", all(&before));
        let roll = |sh: &ShapingConfig| {
            let sticks = sh.preview(&s.snapshot.as_ref().expect("lettura").axes, false, 0.0);
            Function::Roll.units_text(Function::Roll.units(&to_units(&sticks, &NO_COMPENSATION)))
        };
        let old = roll(&cfg.shaping);
        assert!(find(&before, &old).is_some(), "{old}: {:?}", all(&before));
        tab.edit(&cfg).roll.expo_normal = 0.0;
        let after = d.shapes(&mut tab, &s, &cfg, &rec);
        let draft = tab.draft.clone().expect("bozza");
        let new = roll(&draft);
        assert_ne!(old, new);
        assert!(find(&after, &new).is_some(), "{new}: {:?}", all(&after));
        assert!(upper(&after, MODIFIED));
        assert!(rec.saved.borrow().is_empty());
        d.click(DISCARD, &mut tab, &s, &cfg, &rec);
        assert_eq!(tab.draft, None);
        assert!(rec.saved.borrow().is_empty());
    }

    /// La conferma dice prima che cosa cambia e che cosa succede alla prova al banco; il
    /// sì manda la bozza al runtime e, salvata, lo stato dice «Applicato».
    #[test]
    fn the_confirmation_says_what_is_invalidated_before_applying() {
        let rec = Rec::default();
        let mut cfg = PadConfig::defaults(GUID, "joypad");
        cfg.bench = Some(
            BenchPass::for_config(
                &cfg,
                "mappa",
                PassFacts {
                    date: "2026-12-03".into(),
                    gc_version: "0".into(),
                    sdl_version: "3.4.20".into(),
                    board: "b".into(),
                    measures: Vec::new(),
                    attempts: vec![gc_core::pilot::config::StepAttempts {
                        step: "Eco delle levette".into(),
                        discarded: 0,
                        failures: 0,
                    }],
                },
            )
            .expect("prova"),
        );
        let mut s = free();
        s.bench_valid = Some(true);
        let mut d = Drive::new();
        // Una curva: la prova resta valida.
        let mut tab = CurvesTab::new();
        tab.edit(&cfg).pitch.expo_cine = 0.6;
        d.click(APPLY, &mut tab, &s, &cfg, &rec);
        let asked = d.shapes(&mut tab, &s, &cfg, &rec);
        assert!(find(&asked, BENCH_STAYS).is_some(), "{:?}", all(&asked));
        assert!(has(&asked, "Beccheggio: expo in cine 0,50 → 0,60"));
        assert!(rec.saved.borrow().is_empty(), "niente prima del sì");
        d.click(BACK, &mut tab, &s, &cfg, &rec);
        assert!(tab.draft.is_some() && !tab.flow.ask);
        // La mappa: la prova andrà rifatta.
        tab.edit(&cfg).map.roll.invert = true;
        d.click(APPLY, &mut tab, &s, &cfg, &rec);
        let asked = d.shapes(&mut tab, &s, &cfg, &rec);
        assert!(find(&asked, BENCH_WILL_REDO).is_some(), "{:?}", all(&asked));
        assert!(has(
            &asked,
            "Rollio: levetta destra orizzontale → levetta destra orizzontale, invertita"
        ));
        d.click(CONFIRM, &mut tab, &s, &cfg, &rec);
        assert_eq!(rec.saved.borrow().len(), 1);
        assert!(rec
            .saved
            .borrow()
            .first()
            .is_some_and(|c| c.map.roll.invert));
        let done = d.shapes(&mut tab, &s, &cfg, &rec);
        assert_eq!(tab.draft, None);
        assert!(upper(&done, APPLIED));
    }

    /// Una configurazione con una prova al banco valida per la sua mappa.
    fn benched(cfg: &PadConfig) -> PadConfig {
        let mut c = cfg.clone();
        c.bench = Some(
            BenchPass::for_config(
                cfg,
                "mappa",
                PassFacts {
                    date: "2026-12-03".into(),
                    gc_version: "0".into(),
                    sdl_version: "3.4.20".into(),
                    board: "b".into(),
                    measures: Vec::new(),
                    attempts: vec![gc_core::pilot::config::StepAttempts {
                        step: "Eco delle levette".into(),
                        discarded: 0,
                        failures: 0,
                    }],
                },
            )
            .expect("prova"),
        );
        c
    }

    /// La domanda dice la verità sulla prova al banco, dai fatti: nessuna prova salvata,
    /// una prova già da rifare, una che la modifica invalida, una che resta; mai «resta
    /// valida» quando non c'è nessuna prova valida (I-2 del primo giro).
    #[test]
    fn the_bench_sentence_follows_the_facts() {
        let bare = PadConfig::defaults(GUID, "joypad");
        let with = benched(&bare);
        let cases: [(&PadConfig, Option<bool>, bool, &str); 6] = [
            (&bare, None, false, BENCH_NONE),
            (&bare, None, true, BENCH_NONE),
            (&with, Some(false), true, BENCH_ALREADY),
            (&with, Some(true), true, BENCH_WILL_REDO),
            (&with, Some(true), false, BENCH_STAYS),
            (&with, None, false, BENCH_UNCHANGED),
        ];
        for (stored, valid, map, want) in cases {
            let rec = Rec::default();
            let mut s = free();
            s.bench_valid = valid;
            let mut d = Drive::new();
            let mut tab = CurvesTab::new();
            if map {
                tab.edit(stored).map.roll.invert = true;
            } else {
                tab.edit(stored).pitch.expo_cine = 0.6;
            }
            d.click(APPLY, &mut tab, &s, stored, &rec);
            let asked = d.shapes(&mut tab, &s, stored, &rec);
            assert!(find(&asked, want).is_some(), "{want}: {:?}", all(&asked));
            for other in [
                BENCH_NONE,
                BENCH_ALREADY,
                BENCH_WILL_REDO,
                BENCH_STAYS,
                BENCH_UNCHANGED,
            ] {
                assert!(other == want || find(&asked, other).is_none(), "{other}");
            }
        }
    }

    /// La bozza è solo la forma: una prova al banco registrata mentre si modifica non è
    /// nella bozza, il sì manda la sola forma (il runtime la salva sopra la configurazione
    /// di adesso) e la bozza torna uguale alla salvata anche con la prova nuova (I-1).
    #[test]
    fn the_draft_is_only_the_shaping() {
        let rec = Rec::default();
        let before = PadConfig::defaults(GUID, "joypad");
        let mut s = free();
        let mut d = Drive::new();
        let mut tab = CurvesTab::new();
        tab.edit(&before).pitch.expo_cine = 0.6;
        // Nel frattempo una prova al banco viene registrata.
        let now = benched(&before);
        s.bench_valid = Some(true);
        d.click(APPLY, &mut tab, &s, &now, &rec);
        let asked = d.shapes(&mut tab, &s, &now, &rec);
        assert!(find(&asked, BENCH_STAYS).is_some(), "{:?}", all(&asked));
        d.click(CONFIRM, &mut tab, &s, &now, &rec);
        let sent = rec.saved.borrow().clone();
        assert_eq!(sent.len(), 1);
        assert_eq!(sent.first().map(|c| c.pitch.expo_cine), Some(0.6));
        // Una bozza uguale alla forma salvata non è una bozza, qualunque sia la prova.
        let mut same = CurvesTab::new();
        same.draft = Some(now.shaping.clone());
        same.settle(&now);
        assert_eq!(same.draft, None);
    }

    /// L'anteprima è senza il passa-basso: con il filtro acceso la pagina lo dice.
    #[test]
    fn the_preview_says_it_leaves_out_the_lowpass() {
        let rec = Rec::default();
        let s = free();
        let mut d = Drive::new();
        let mut cfg = PadConfig::defaults(GUID, "joypad");
        let mut tab = CurvesTab::new();
        let off = d.shapes(&mut tab, &s, &cfg, &rec);
        assert!(!has(&off, NO_LOWPASS_PREVIEW));
        cfg.shaping.lowpass = true;
        let on = d.shapes(&mut tab, &s, &cfg, &rec);
        assert!(has(&on, NO_LOWPASS_PREVIEW), "{:?}", all(&on));
        assert!(has(&on, "30 ms"));
    }

    /// Un file guasto manda a «Riparti dai valori predefiniti» nella scheda Volo; un
    /// errore che Volo non offre di azzerare non lo dice.
    #[test]
    fn a_corrupt_file_points_to_the_reset() {
        let rec = Rec::default();
        let mut d = Drive::new();
        d.no_config = true;
        let mut text = |e: ConfigError| {
            let mut s = free();
            s.config_error = Some(e);
            let cfg = PadConfig::defaults(GUID, "j");
            d.shapes(&mut CurvesTab::new(), &s, &cfg, &rec)
        };
        let bad = text(ConfigError::Unreadable {
            reason: "guasto".into(),
        });
        assert!(
            has(&bad, RESET_HINT) && has(&bad, "Volo"),
            "{:?}",
            all(&bad)
        );
        let newer = text(ConfigError::NewerSchema(9));
        assert!(!has(&newer, RESET_HINT), "{:?}", all(&newer));
    }

    /// La cella dice quello che mostra: la lettura calibrata e invertita, non il grezzo.
    #[test]
    fn the_read_cell_says_calibrated() {
        let rec = Rec::default();
        let s = free();
        let cfg = PadConfig::defaults(GUID, "joypad");
        let shapes = Drive::new().shapes(&mut CurvesTab::new(), &s, &cfg, &rec);
        assert!(upper(&shapes, "calibrato"), "{:?}", all(&shapes));
        assert!(!upper(&shapes, "letto"), "{:?}", all(&shapes));
    }

    /// Un sì scartato dalla guardia (il pulsante appena comparso) non salva niente.
    #[test]
    fn a_confirmation_just_shown_is_not_taken() {
        let rec = Rec::default();
        let cfg = PadConfig::defaults(GUID, "joypad");
        let s = free();
        let mut d = Drive::new();
        let mut tab = CurvesTab::new();
        tab.edit(&cfg).pitch.expo_cine = 0.6;
        d.click(APPLY, &mut tab, &s, &cfg, &rec);
        let shapes = d.shapes(&mut tab, &s, &cfg, &rec);
        let at = find(&shapes, CONFIRM).expect("sì").center();
        let button = |pressed| Event::PointerButton {
            pos: at,
            button: egui::PointerButton::Primary,
            pressed,
            modifiers: Modifiers::NONE,
        };
        // Il pulsante è comparso da un giro: il clic subito è dentro la guardia.
        let mut fresh = CurvesTab::new();
        fresh.edit(&cfg).pitch.expo_cine = 0.6;
        fresh.flow.ask = true;
        d.frame(
            vec![Event::PointerMoved(at), button(true)],
            &mut fresh,
            &s,
            &cfg,
            &rec,
        );
        d.frame(vec![button(false)], &mut fresh, &s, &cfg, &rec);
        assert!(rec.saved.borrow().is_empty());
    }

    /// Il rifiuto del runtime si mostra con il suo motivo e la bozza resta.
    #[test]
    fn a_refusal_of_the_runtime_is_shown_with_its_reason() {
        let rec = Rec::default();
        let refusal = ConfigError::Invalid(vec![gc_core::pilot::config::ConfigIssue::OutOfRange {
            what: "rollio: expo in Normale".into(),
            value: 0.9,
            min: 0.0,
            max: 0.7,
        }]);
        *rec.answer.borrow_mut() = Some(refusal.clone());
        let cfg = PadConfig::defaults(GUID, "joypad");
        let s = free();
        let mut d = Drive::new();
        let mut tab = CurvesTab::new();
        tab.edit(&cfg).roll.expo_normal = 0.9;
        d.click(APPLY, &mut tab, &s, &cfg, &rec);
        d.click(CONFIRM, &mut tab, &s, &cfg, &rec);
        let shown = d.shapes(&mut tab, &s, &cfg, &rec);
        let text = format!("Modifica non applicata: {refusal}");
        assert!(find(&shown, &text).is_some(), "{:?}", all(&shown));
        assert!(tab.draft.is_some());
        assert!(upper(&shown, MODIFIED));
    }

    /// Con il joypad attivato, la scheda armata o d'armamento ignoto, la scheda è in sola
    /// lettura con il motivo del runtime, e «Assegna» e «Calibra» non partono.
    #[test]
    fn read_only_with_the_runtime_reason() {
        let rec = Rec::default();
        let cfg = PadConfig::defaults(GUID, "joypad");
        let mut active = free();
        active.activation = Some(Activation::Bench);
        let mut armed = free();
        armed.armed = Some(true);
        let mut unknown = free();
        unknown.armed = None;
        for s in [active, armed, unknown] {
            let why = s.config_edit_blocker().expect("blocco");
            let mut d = Drive::new();
            let mut tab = CurvesTab::new();
            let shown = d.shapes(&mut tab, &s, &cfg, &rec);
            let text = format!("Sola lettura: {why}");
            assert!(find(&shown, &text).is_some(), "{:?}", all(&shown));
            d.click(Function::Roll.assign(), &mut tab, &s, &cfg, &rec);
            d.click(CALIBRATE, &mut tab, &s, &cfg, &rec);
            assert!(tab.capture.is_none() && tab.calibration.is_none());
        }
    }

    /// «Assegna»: la levetta mossa diventa la sorgente, con il verso; Esc e il tempo la
    /// annullano.
    #[test]
    fn assign_takes_the_moved_stick_and_cancels() {
        let rec = Rec::default();
        let cfg = PadConfig::defaults(GUID, "joypad");
        let mut s = free();
        let mut d = Drive::new();
        let mut tab = CurvesTab::new();
        d.click(Function::Roll.assign(), &mut tab, &s, &cfg, &rec);
        let shown = d.shapes(&mut tab, &s, &cfg, &rec);
        assert!(find(&shown, Function::Roll.prompt()).is_some());
        assert!(find(&shown, &capture_hint()).is_some());
        if let Some(snap) = s.snapshot.as_mut() {
            snap.axes[PadAxis::LeftX.index()] = -0.9;
        }
        d.shapes(&mut tab, &s, &cfg, &rec);
        let src = tab.draft.as_ref().map(|c| c.map.roll);
        assert_eq!(
            src,
            Some(AxisSource {
                axis: PadAxis::LeftX,
                invert: true
            })
        );
        assert!(tab.capture.is_none());
        // Esc annulla.
        let s = free();
        let mut tab = CurvesTab::new();
        d.click(Function::Yaw.assign(), &mut tab, &s, &cfg, &rec);
        d.key(Key::Escape, &mut tab, &s, &cfg, &rec);
        assert!(tab.capture.is_none() && tab.draft.is_none());
        // Il tempo annulla.
        d.click(Function::Yaw.assign(), &mut tab, &s, &cfg, &rec);
        assert!(tab.capture.is_some());
        d.time += CAPTURE_TIMEOUT.as_secs_f64();
        d.shapes(&mut tab, &s, &cfg, &rec);
        assert!(tab.capture.is_none() && tab.draft.is_none());
    }

    /// La calibrazione guidata nella scheda: ferme, poi la corsa, poi «Fatto» mette la
    /// misura nella bozza con le sue note.
    #[test]
    fn the_guided_calibration_fills_the_draft() {
        let rec = Rec::default();
        let cfg = PadConfig::defaults(GUID, "joypad");
        let mut s = free();
        let set = |s: &mut PilotStatus, v: f32| {
            if let Some(snap) = s.snapshot.as_mut() {
                snap.axes = axes([v; 4], 0.0);
            }
        };
        let mut d = Drive::new();
        let mut tab = CurvesTab::new();
        d.click(CALIBRATE, &mut tab, &s, &cfg, &rec);
        let shown = d.shapes(&mut tab, &s, &cfg, &rec);
        assert!(
            find(&shown, &cal_still_text()).is_some(),
            "{:?}",
            all(&shown)
        );
        for k in 0..130 {
            set(&mut s, if k % 2 == 0 { 0.22 } else { -0.18 });
            d.shapes(&mut tab, &s, &cfg, &rec);
        }
        for v in [-0.95, 0.96] {
            set(&mut s, v);
            d.shapes(&mut tab, &s, &cfg, &rec);
        }
        let shown = d.shapes(&mut tab, &s, &cfg, &rec);
        assert!(find(&shown, CAL_TRAVEL).is_some(), "{:?}", all(&shown));
        d.click(DONE, &mut tab, &s, &cfg, &rec);
        let shown = d.shapes(&mut tab, &s, &cfg, &rec);
        let draft = tab.draft.clone().expect("bozza");
        assert!(draft.lowpass);
        assert!(draft.rest_noise.is_some_and(|n| n > 0.19));
        assert!(find(&shown, &lowpass_text()).is_some(), "{:?}", all(&shown));
        assert!(find(&shown, TOO_NOISY_FOR_BENCH).is_some());
        assert!(rec.saved.borrow().is_empty());
    }

    fn repaint_delay(out: &egui::FullOutput) -> Option<Duration> {
        out.viewport_output
            .get(&egui::ViewportId::ROOT)
            .map(|v| v.repaint_delay)
    }

    /// Il joypad fermo e niente in corso: nessun ridisegno chiesto; la levetta che si
    /// muove e «Assegna» in corso lo chiedono a 30 Hz.
    #[test]
    fn only_a_moving_stick_or_an_edit_in_progress_asks_for_repaints() {
        let rec = Rec::default();
        let cfg = PadConfig::defaults(GUID, "joypad");
        let mut s = free();
        let mut d = Drive::new();
        let mut tab = CurvesTab::new();
        for _ in 0..3 {
            d.frame(Vec::new(), &mut tab, &s, &cfg, &rec);
        }
        let still = d.frame(Vec::new(), &mut tab, &s, &cfg, &rec);
        assert!(
            repaint_delay(&still).is_none_or(|x| x > MOVING_REPAINT),
            "{:?}",
            repaint_delay(&still)
        );
        if let Some(snap) = s.snapshot.as_mut() {
            snap.axes[PadAxis::RightX.index()] = 0.5;
        }
        let moved = d.frame(Vec::new(), &mut tab, &s, &cfg, &rec);
        assert!(repaint_delay(&moved).is_some_and(|x| x <= MOVING_REPAINT));
        for _ in 0..3 {
            d.frame(Vec::new(), &mut tab, &s, &cfg, &rec);
        }
        let still = d.frame(Vec::new(), &mut tab, &s, &cfg, &rec);
        assert!(
            repaint_delay(&still).is_none_or(|x| x > MOVING_REPAINT),
            "{:?}",
            repaint_delay(&still)
        );
        d.click(Function::Pitch.assign(), &mut tab, &s, &cfg, &rec);
        let capturing = d.frame(Vec::new(), &mut tab, &s, &cfg, &rec);
        assert!(repaint_delay(&capturing).is_some_and(|x| x <= MOVING_REPAINT));
    }

    /// Le levette e le modifiche cambiano solo i valori: ogni etichetta resta dove sta.
    #[test]
    fn the_layout_does_not_move_with_the_sticks_or_the_edits() {
        let rec = Rec::default();
        let cfg = PadConfig::defaults(GUID, "joypad");
        let labels = |s: &PilotStatus, edit: bool| {
            let mut d = Drive::new();
            let mut tab = CurvesTab::new();
            if edit {
                tab.edit(&cfg).roll.dz.inner = DZ_INNER_MAX;
                tab.edit(&cfg).yaw.expo_normal = EXPO_MAX;
            }
            let shapes = d.shapes(&mut tab, s, &cfg, &rec);
            let mut texts: Vec<(String, [i32; 2])> = shapes
                .texts
                .iter()
                .filter(|x| {
                    ![NO_EDIT_LINE, APPLY, DISCARD].contains(&x.text.as_str())
                        && !x.text.chars().any(|c| c.is_ascii_digit() || c == '—')
                        && Chip::ALL.iter().all(|c| {
                            x.text != c.look(&theme::tokens(ThemeKind::Dark)).2.to_uppercase()
                        })
                })
                .map(|x| (x.text.clone(), [x.rect.left() as i32, x.rect.top() as i32]))
                .collect();
            texts.sort();
            texts
        };
        let still = free();
        let mut moving = free();
        if let Some(snap) = moving.snapshot.as_mut() {
            snap.axes = [-1.0, 1.0, -1.0, 1.0, 1.0, 1.0];
        }
        let base = labels(&still, false);
        assert_eq!(base, labels(&moving, false));
        // La bozza cambia solo pastiglie e numeri: i pulsanti stanno dove stavano.
        let edited: Vec<_> = labels(&still, true);
        assert_eq!(base, edited);
    }

    /// Lo stesso ingresso dà lo stesso disegno: due giri uguali.
    #[test]
    fn the_curves_draw_the_same_frame() {
        let rec = Rec::default();
        let cfg = PadConfig::defaults(GUID, "joypad");
        let mut s = free();
        if let Some(snap) = s.snapshot.as_mut() {
            snap.axes[PadAxis::RightY.index()] = -0.4;
        }
        let mut d = Drive::new();
        let mut tab = CurvesTab::new();
        d.frame(Vec::new(), &mut tab, &s, &cfg, &rec);
        let a = d.frame(Vec::new(), &mut tab, &s, &cfg, &rec);
        let b = d.frame(Vec::new(), &mut tab, &s, &cfg, &rec);
        assert_eq!(format!("{:?}", a.shapes), format!("{:?}", b.shapes));
    }

    /// Gli stati delle prove di disposizione.
    fn every_state() -> Vec<(&'static str, PilotStatus, Option<PadConfig>, CurvesTab)> {
        let cfg = PadConfig::defaults(GUID, "joypad");
        let mut worst = free();
        if let Some(snap) = worst.snapshot.as_mut() {
            snap.axes = [-1.0, -1.0, -1.0, -1.0, 1.0, 1.0];
        }
        worst.board_yaw_expo = true;
        let c = Channel {
            min: 1100,
            max: 1900,
            trim: 1500,
            dz: 20,
        };
        worst.compensation = Some(BoardModel {
            roll: c,
            pitch: c,
            throttle: c,
            yaw: c,
            thr_dz: 100,
        });
        worst.bench_valid = Some(false);
        let mut benched = cfg.clone();
        benched.bench = Some(
            BenchPass::for_config(
                &cfg,
                "mappa",
                PassFacts {
                    date: "2026-12-03".into(),
                    gc_version: "0".into(),
                    sdl_version: "3.4.20".into(),
                    board: "b".into(),
                    measures: Vec::new(),
                    attempts: vec![gc_core::pilot::config::StepAttempts {
                        step: "Eco delle levette".into(),
                        discarded: 0,
                        failures: 0,
                    }],
                },
            )
            .expect("prova"),
        );
        let mut asking = CurvesTab::new();
        asking.edit(&benched).map.roll.invert = true;
        asking.edit(&benched).pitch.expo_cine = EXPO_MAX;
        asking.flow.ask = true;
        asking.cal_notes = vec![lowpass_text(), TOO_NOISY_FOR_BENCH.to_string()];
        let mut refused = CurvesTab::new();
        refused.edit(&benched).roll.expo_normal = 0.9;
        refused.flow.outcome = Some(Err(ConfigError::Invalid(vec![
            gc_core::pilot::config::ConfigIssue::OutOfRange {
                what: "rollio: expo in Normale".into(),
                value: 0.9,
                min: 0.0,
                max: 0.7,
            },
        ])));
        let mut asking_valid = CurvesTab::new();
        asking_valid.edit(&benched).map.roll.invert = true;
        asking_valid.flow.ask = true;
        let mut valid = worst.clone();
        valid.bench_valid = Some(true);
        let mut asking_none = CurvesTab::new();
        asking_none.edit(&cfg).pitch.expo_cine = EXPO_MAX;
        asking_none.flow.ask = true;
        let mut filtered = cfg.clone();
        filtered.shaping.lowpass = true;
        let mut unreadable = worst.clone();
        unreadable.config_error = Some(ConfigError::Unreadable {
            reason: "il file non è JSON valido, riga 3".into(),
        });
        let mut capturing = CurvesTab::new();
        capturing.capture = Some(Capture {
            f: Function::Yaw,
            rest: [0.0; AXES],
            since: capturing.base,
        });
        let mut calibrating = CurvesTab::new();
        calibrating.calibration = Some(Calibration::start(calibrating.base));
        let mut active = worst.clone();
        active.activation = Some(Activation::Flight);
        vec![
            (
                "nessun joypad",
                crate::banner::tests::quiet(),
                None,
                CurvesTab::new(),
            ),
            ("partenza", free(), Some(cfg.clone()), CurvesTab::new()),
            (
                "caso peggiore con la domanda",
                worst.clone(),
                Some(benched.clone()),
                asking,
            ),
            (
                "rifiuto del runtime",
                worst.clone(),
                Some(benched.clone()),
                refused,
            ),
            (
                "domanda con la prova valida",
                valid,
                Some(benched.clone()),
                asking_valid,
            ),
            (
                "domanda senza prova salvata",
                worst.clone(),
                Some(cfg.clone()),
                asking_none,
            ),
            (
                "filtro acceso",
                worst.clone(),
                Some(filtered),
                CurvesTab::new(),
            ),
            ("file illeggibile", unreadable, None, CurvesTab::new()),
            ("assegna in corso", free(), Some(cfg.clone()), capturing),
            (
                "calibrazione in corso",
                free(),
                Some(cfg.clone()),
                calibrating,
            ),
            ("sola lettura", active, Some(benched), CurvesTab::new()),
        ]
    }

    /// Ogni stato, con il selettore delle schede sopra: nessun testo tagliato, accorciato
    /// o sovrapposto.
    fn sweep(sizes: &[egui::Vec2], scales: &[f32]) {
        use crate::pages::joypad::ui::Tab;
        for kind in [ThemeKind::Dark, ThemeKind::Light] {
            let t = theme::tokens(kind);
            for &ppp in scales {
                let ctx = testkit::context(kind, ppp);
                for &size in sizes {
                    for (name, s, cfg, mut tab) in every_state() {
                        let case = testkit::case(size, kind, ppp, name);
                        let rec = Rec::default();
                        let shot =
                            testkit::draw(&ctx, size, egui::style::ScrollStyle::solid(), |ui| {
                                let options: Vec<(Option<Icon>, &str)> =
                                    Tab::ALL.iter().map(|x| (None, x.label())).collect();
                                widgets::segmented(ui, &t, &options, 2, true);
                                ui.add_space(PANEL_GAP);
                                let mut v = view(&s, ui.available_width());
                                v.config = cfg.as_ref();
                                v.pilot_y_expo = Some(-0.5);
                                tab.draw(ui, &t, &v, &rec);
                            });
                        testkit::check(&shot, &case);
                    }
                }
            }
        }
    }

    /// Nessun testo della scheda, in nessuno stato, ha due spazi di seguito: si vedrebbero
    /// a schermo.
    #[test]
    fn no_text_of_the_tab_has_two_consecutive_spaces() {
        use crate::pages::joypad::ui::Tab;
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let t = theme::tokens(ThemeKind::Dark);
        let mut seen = 0;
        for (name, s, cfg, mut tab) in every_state() {
            let rec = Rec::default();
            let size = testkit::SIZES[1];
            let shot = testkit::draw(&ctx, size, egui::style::ScrollStyle::solid(), |ui| {
                let options: Vec<(Option<Icon>, &str)> =
                    Tab::ALL.iter().map(|x| (None, x.label())).collect();
                widgets::segmented(ui, &t, &options, 2, true);
                ui.add_space(PANEL_GAP);
                let mut v = view(&s, ui.available_width());
                v.config = cfg.as_ref();
                v.pilot_y_expo = Some(-0.5);
                tab.draw(ui, &t, &v, &rec);
            });
            for d in &shot.texts {
                seen += 1;
                assert!(!d.text.contains("  "), "{name}: {:?}", d.text);
            }
        }
        assert!(seen > 200, "{seen}");
    }

    #[test]
    fn the_curves_tab_draws_whole_at_the_minimum_window() {
        sweep(&[testkit::SIZES[0]], &[1.0, 2.0]);
    }

    #[test]
    #[ignore = "lenta: le due finestre a tutte le scale, la fa girare il coordinatore"]
    fn the_curves_tab_draws_whole_everywhere() {
        sweep(&testkit::SIZES, &testkit::SCALES);
    }
}
