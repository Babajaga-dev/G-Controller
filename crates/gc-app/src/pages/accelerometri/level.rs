//! Livello e giroscopi: il riquadro "Livello e giroscopi, solo se servono" sotto
//! le condizioni e l'avvio delle sei pose, e il "Fermo" mentre la scheda
//! calibra.
//!
//! Tutti e due i comandi fanno calibrare prima i giroscopi alla scheda, che
//! intanto non manda le IMU (`AccelPhase::Level` e `AccelPhase::Gyro`); l'esito
//! è il risultato dell'ACK pubblicato dal worker (`AccelOutcome`), mai un
//! testo. Dei testi la pagina mostra solo quelli che la scheda manda sul trim
//! («Trim OK: …», «trim over maximum of 10 degrees»), come li manda lei.
//!
//! Quello che **blocca** un avvio rende il risultato sbagliato o è pericoloso o
//! è un controllo del worker: collegamento, identità della scheda, disarmo,
//! eliche, scritture aperte, un'altra calibrazione, il drone in movimento (le
//! due procedure calibrano i giroscopi), e per il livello l'orientamento, il
//! piano oltre i 10° che la scheda accetta e la livella non confermata. La
//! temperatura delle IMU che si muove e un piano fra 5° e 10° sono
//! **consigli**: non bloccano mai. Le condizioni che la pagina ha già sopra
//! (collegamento, identità, disarmo, eliche, scritture, temperature) contano
//! nel motivo dei pulsanti ma qui non si ridisegnano.

use std::collections::VecDeque;
use std::time::{Duration, Instant};

use eframe::egui::{text::LayoutJob, Label, RichText, TextFormat, Ui};
use gc_core::calc::pose::{
    parse_trim_ok, trim_preview_deg, AccelPose, ThermalTrend, HOLD, PROCEDURE,
};
use gc_core::calc::{angle_deg, V3};
use gc_core::calib::accel::{
    AccelOutcome, AccelPhase, AccelRequest, AccelView, InterruptCause, ACK_WAIT,
};
use gc_core::calib::firmware::{ACCEL_TRIGGERS, GYRO_CAL_GIVE_UP, TRIM_OK_PREFIX, TRIM_OVER_LIMIT};
use gc_core::calib::{CalError, CalRequest, Flow, Refusal};
use gc_core::vehicle::Imu;
use mavlink::dialects::ardupilotmega::MavResult;

use super::conditions::{orientation_row, shared_page_conditions, IMU_NAMES};
use super::imu_panel::shown_sample;
use super::{chip_line, refusal_line, text, AccelSnapshot, Actions, Stage, NO_IMU_DURING_GYROS};
use crate::calib_ui::{
    action_button, advice_unmet, checkbox, condition_rows, rule, Condition, TagKind, ADVICE,
};
use crate::fmt::{mav_result, num, MISSING};
use crate::theme::{Face, Tokens};
use crate::widgets::{self, Icon};

/// Il titolo del riquadro.
pub const TITLE: &str = "Livello e giroscopi, solo se servono";
/// I pulsanti che avviano le due procedure.
pub const LEVEL_BUTTON: &str = "Calibra livello";
pub const GYRO_BUTTON: &str = "Calibra giroscopi";
/// La casella della livella: un'osservazione dell'operatore.
pub const SPIRIT_LEVEL: &str = "Ho controllato il piano con la livella";
/// Perché il livello serve di rado.
pub const LEVEL_NOTE: &str = "Con INS_TRIM_OPTION = 1 la calibrazione a sei posizioni ricalcola già il trim dalla posa in piano: serve solo se quel piano non era in bolla o se la FC è stata rimontata.";
/// Chiude l'esito di un livello o dei giroscopi.
pub const CLOSE: &str = "Chiudi l'esito";
/// Il "Fermo" dei due comandi.
pub const STILL_LEVEL: &str =
    "Non muovere il drone: la scheda calibra i giroscopi e poi il livello";
pub const STILL_GYRO: &str = "Non muovere il drone: la scheda calibra i giroscopi";
/// Il motivo di una scheda che manca, accanto alla casella della livella.
const OFFLINE: &str = "Serve la scheda collegata";
/// Quello che costa partire con la temperatura che si muove ancora.
pub const GYRO_THERMAL_COST: &str = "La temperatura delle IMU si muove ancora: puoi calibrare lo stesso, ma l'offset dei giroscopi dipende dalla temperatura e varrà per una che la scheda lascerà.";
/// Il trim che la scheda accetta: ogni asse entro 10° dal piano
/// (`AP_InertialSensor::_calculate_trim` in
/// `libraries/AP_InertialSensor/AP_InertialSensor.cpp`, che altrimenti dice
/// «trim over maximum of 10 degrees»). Oltre il livello non si avvia; fra la tolleranza
/// delle pose e questo limite resta un consiglio.
pub const TRIM_LIMIT_DEG: f64 = 10.0;

/// Quale richiesta ha mandato la pagina per ultima: i rifiuti da lì in poi
/// sono di quella procedura.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Asked {
    /// Le sei pose, o un'altra azione della pagina.
    #[default]
    Accel,
    Level,
    Gyro,
}

/// Quale procedura della scheda è partita da questa pagina per ultima: serve a
/// dire a che cosa si riferisce un «Senza risposta» o una scheda ripartita,
/// che la fase pubblicata non dice. Si aggiorna a ogni giro, anche con la
/// pagina chiusa (`Accelerometri::poll`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Ran {
    #[default]
    Nothing,
    Accel,
    Level,
    Gyro,
}

/// Lo stato della pagina per il livello e i giroscopi.
#[derive(Debug, Clone, Default)]
pub struct Level {
    motion: Motion,
    ran: Ran,
    /// Quando è partita la procedura che la scheda ha fatto per ultima, con
    /// quale era: serve solo a chi l'ha vista partire, mai a una vecchia.
    started: Option<(Ran, Instant)>,
    /// L'ultima richiesta della pagina che i rifiuti possono riguardare.
    pub asked: Asked,
}

impl Level {
    /// I campioni delle due IMU (solo a collegamento vivo): senza dato la
    /// finestra del movimento ricomincia.
    pub fn feed(&mut self, imu: Option<[Option<Imu>; 2]>) {
        self.motion.feed(imu.unwrap_or([None; 2]));
    }

    /// Un riavvio della scheda riconosciuto: la finestra del movimento riparte.
    pub fn reset(&mut self) {
        self.motion = Motion::default();
    }

    /// Ricorda quale procedura è in corso.
    pub fn see(&mut self, phase: &AccelPhase) {
        match phase {
            AccelPhase::Level { since } => self.started = Some((Ran::Level, *since)),
            AccelPhase::Gyro { since } => self.started = Some((Ran::Gyro, *since)),
            // Una pagina in attesa o un'altra procedura: la partenza di prima
            // non è più di nessuna esito che arriverà.
            AccelPhase::Idle
            | AccelPhase::Starting { .. }
            | AccelPhase::WaitingFirstPose
            | AccelPhase::Pose { .. } => self.started = None,
            AccelPhase::Finished(_) => {}
        }
        self.ran = match phase {
            AccelPhase::Starting { .. }
            | AccelPhase::WaitingFirstPose
            | AccelPhase::Pose { .. } => Ran::Accel,
            AccelPhase::Level { .. } => Ran::Level,
            AccelPhase::Gyro { .. } => Ran::Gyro,
            AccelPhase::Idle | AccelPhase::Finished(_) => self.ran,
        };
    }

    /// La parola e la frase dell'esito di un livello o di giroscopi rimasti
    /// senza risposta o interrotti dal riavvio della scheda; `None` per ogni
    /// altra fine, e per le sei pose.
    pub fn ended(&self, stage: &Stage) -> Option<(&'static str, String)> {
        let what = match self.ran {
            Ran::Level => "il livello",
            Ran::Gyro => "i giroscopi",
            Ran::Nothing | Ran::Accel => return None,
        };
        match stage {
            Stage::NoAck => Some((
                "Senza risposta",
                format!(
                    "La scheda non ha risposto entro {} s ({}): non so se ha calibrato {what}",
                    ACK_WAIT.as_secs(),
                    TagKind::Choice.text()
                ),
            )),
            Stage::Interrupted(InterruptCause::BoardRestart) => Some((
                "Interrotta",
                format!("La scheda è ripartita mentre calibrava {what}: nessun esito dalla scheda"),
            )),
            _ => None,
        }
    }
}

/// Fra queste richieste ce n'è una che il worker può rifiutare: la casella
/// della livella no (il worker la tiene sempre), e non cancella un rifiuto.
pub fn asks(requests: &[CalRequest]) -> bool {
    requests
        .iter()
        .any(|r| !matches!(r, CalRequest::Accel(AccelRequest::SetLevelChecked(_))))
}

/// La finestra di campioni di un giroscopio: gli ultimi `HOLD` e un campione
/// più vecchio, perché la finestra copra tutto il tempo.
#[derive(Debug, Clone, Default)]
struct Window {
    samples: VecDeque<(u64, [f32; 3])>,
}

/// Quello che una finestra dice del movimento.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Read {
    /// Nessun campione.
    Absent,
    /// Ci sono campioni ma non coprono ancora `HOLD`.
    Filling,
    /// La massima distanza di un campione dalla media, in °/s.
    Full(f64),
}

impl Window {
    fn push(&mut self, at_ms: u64, gyro_dps: [f32; 3]) {
        if let Some(&(last, _)) = self.samples.back() {
            if at_ms == last {
                return;
            }
            // Indietro nel tempo o un buco più lungo del limite: la serie si
            // spezza (come nel monitor della posa).
            if at_ms < last || at_ms - last > PROCEDURE.max_gap_ms {
                self.samples.clear();
            }
        }
        self.samples.push_back((at_ms, gyro_dps));
        let hold = u64::try_from(HOLD.as_millis()).unwrap_or(u64::MAX);
        while self
            .samples
            .get(1)
            .is_some_and(|&(at, _)| at.saturating_add(hold) <= at_ms)
        {
            self.samples.pop_front();
        }
    }

    fn read(&self) -> Read {
        let (Some(&(first, _)), Some(&(last, _))) = (self.samples.front(), self.samples.back())
        else {
            return Read::Absent;
        };
        let hold = u64::try_from(HOLD.as_millis()).unwrap_or(u64::MAX);
        if last - first < hold {
            return Read::Filling;
        }
        let n = self.samples.len() as f64;
        let mut mean = [0.0f64; 3];
        for (_, g) in &self.samples {
            for (m, v) in mean.iter_mut().zip(g) {
                *m += f64::from(*v) / n;
            }
        }
        let spread = self
            .samples
            .iter()
            .map(|(_, g)| {
                g.iter()
                    .zip(mean)
                    .map(|(v, m)| (f64::from(*v) - m).powi(2))
                    .sum::<f64>()
                    .sqrt()
            })
            .fold(0.0, f64::max);
        Read::Full(spread)
    }
}

/// Il movimento del drone letto dai giroscopi delle due IMU.
#[derive(Debug, Clone, Default)]
pub struct Motion {
    imu: [Window; 2],
}

impl Motion {
    fn feed(&mut self, imu: [Option<Imu>; 2]) {
        for (w, m) in self.imu.iter_mut().zip(imu) {
            match m {
                Some(m) => w.push(m.at_ms, m.gyro_dps),
                None => w.samples.clear(),
            }
        }
    }

    fn reads(&self) -> [Read; 2] {
        [self.imu[0].read(), self.imu[1].read()]
    }
}

/// Il limite del movimento in °/s (tolleranza della procedura: la stessa
/// dell'immobilità delle pose).
fn still_limit_dps() -> f64 {
    PROCEDURE.gyro_rad_s.to_degrees()
}

/// "Drone fermo": vero con tutte le IMU che mandano dati ferme per `HOLD`,
/// falso appena una si muove, ignoto finché la finestra si riempie o senza
/// dati.
fn still_row(motion: &Motion) -> Condition {
    let limit = still_limit_dps();
    let reads = motion.reads();
    let moving = reads
        .iter()
        .any(|r| matches!(r, Read::Full(d) if *d >= limit));
    let waiting = reads.contains(&Read::Filling) || reads.iter().all(|r| *r == Read::Absent);
    let ok = if moving {
        Some(false)
    } else if waiting {
        None
    } else {
        Some(true)
    };
    let value = if reads.iter().all(|r| *r == Read::Absent) {
        MISSING.to_string()
    } else {
        let parts: Vec<String> = IMU_NAMES
            .iter()
            .zip(reads)
            .map(|((name, _), r)| match r {
                Read::Full(d) => format!("{name} {} °/s", num(Some(d), 1)),
                Read::Filling | Read::Absent => format!("{name} {MISSING}"),
            })
            .collect();
        format!("{} · limite {} °/s", parts.join(" · "), num(Some(limit), 1))
    };
    Condition {
        ok,
        label: format!(
            "Drone fermo: nessun movimento negli ultimi {} s",
            num(Some(HOLD.as_secs_f64()), 1)
        ),
        value,
        source: "RAW_IMU e SCALED_IMU2, giroscopio",
        note: Some(TagKind::Tolerance.text()),
        advice: false,
    }
}

/// Un'altra procedura in corso, di queste pagine, della bussola o dei motori.
pub(super) fn busy(s: &AccelSnapshot) -> Option<Flow> {
    s.accel.phase.flow().or(s.other_busy)
}

fn free_row(s: &AccelSnapshot) -> Condition {
    let flow = busy(s);
    Condition {
        ok: Some(flow.is_none()),
        label: "Nessun'altra calibrazione in corso".to_string(),
        value: flow.map_or_else(|| "nessuna".to_string(), |f| f.label().to_string()),
        source: "calibrazioni di G-Controller",
        note: None,
        advice: false,
    }
}

/// Le condizioni di tutte e due le procedure che la pagina non ha sopra: sono
/// quelle che il riquadro disegna.
fn shared_rows(s: &AccelSnapshot, motion: &Motion) -> Vec<Condition> {
    vec![free_row(s), still_row(motion)]
}

/// La gravità di RAW_IMU in mG, se il campione è attuale.
fn gravity_mg(s: &AccelSnapshot) -> Option<V3> {
    shown_sample(s, 0).map(|g| g.map(|v| f64::from(v) * 1000.0))
}

/// Rollio e beccheggio del piano dalla posa in piano, sul dato grezzo di
/// RAW_IMU (la IMU 0) e con la formula del trim del firmware; `None` senza un
/// campione attuale o con una gravità che non è un vettore.
pub fn tilt_axes(s: &AccelSnapshot) -> Option<(f64, f64)> {
    let g = gravity_mg(s)?;
    angle_deg(g, AccelPose::Level.expected_mg())?;
    Some(trim_preview_deg(g))
}

/// Il piano in bolla: il più inclinato dei due assi, come lo giudica la
/// scheda.
pub fn tilt_deg(s: &AccelSnapshot) -> Option<f64> {
    tilt_axes(s).map(|(roll, pitch)| roll.abs().max(pitch.abs()))
}

/// Caratteri della cella di un angolo: il più largo è «−89,9°» (6).
const TILT_CELL: usize = 6;

/// Un angolo con il segno sempre davanti («+1,0°», «−2,0°»; lo zero è «+0,0°»)
/// o «—», allineato a destra in `TILT_CELL` caratteri: il carattere dei numeri
/// è a passo fisso, quindi la cella ha la stessa larghezza qualunque sia il
/// valore.
fn tilt_cell(angle: Option<f64>) -> String {
    let text = match angle {
        Some(a) if a.is_finite() => {
            let n = num(Some(a), 1);
            if n.starts_with('−') {
                format!("{n}°")
            } else {
                format!("+{n}°")
            }
        }
        _ => MISSING.to_string(),
    };
    format!("{text:>TILT_CELL$}")
}

/// Il piano in bolla, asse per asse come il firmware (`_calculate_trim` in
/// `libraries/AP_InertialSensor/AP_InertialSensor.cpp`, master 4.8.0-dev:
/// `fabsf(newtrim.x) <= radians(HAL_INS_TRIM_LIMIT_DEG)` e lo stesso per
/// `newtrim.y`, altrimenti «trim over maximum of 10 degrees»). Fino a 5° (la
/// tolleranza delle pose) in regola; fra 5° e 10° su ogni asse un consiglio,
/// perché la scheda il trim lo accetta e un piano storto vuol dire quasi
/// sempre una FC montata storta, che è proprio il caso del livello; con un
/// asse oltre 10° la scheda rifiuta di sicuro, il livello non parte e la riga
/// dice quale asse. Gli angoli hanno sempre il segno («+» o «−» vero: da che
/// parte è storta la scheda serve a correggere il montaggio) e stanno in celle
/// di larghezza fissa (`tilt_cell`), così la riga non cambia di larghezza con
/// il valore né con il dato che manca.
fn tilt_row(s: &AccelSnapshot) -> Condition {
    let axes = tilt_axes(s);
    let worst = tilt_deg(s);
    let high = worst.is_some_and(|a| a > PROCEDURE.level_deg && a <= TRIM_LIMIT_DEG);
    let limit = format!(
        "la scheda rifiuta oltre {}° su un asse",
        num(Some(TRIM_LIMIT_DEG), 0)
    );
    Condition {
        ok: worst.map(|a| a <= PROCEDURE.level_deg),
        label: format!(
            "Piano in bolla: ogni asse entro {}° dalla posa in piano, {}° al massimo",
            num(Some(PROCEDURE.level_deg), 0),
            num(Some(TRIM_LIMIT_DEG), 0)
        ),
        value: {
            let over: Vec<&str> = axes.map_or_else(Vec::new, |(roll, pitch)| {
                [("rollio", roll), ("beccheggio", pitch)]
                    .into_iter()
                    .filter(|(_, a)| a.abs() > TRIM_LIMIT_DEG)
                    .map(|(name, _)| name)
                    .collect()
            });
            let verdict = if !over.is_empty() {
                format!(" · oltre il limite: {}", over.join(" e "))
            } else if high {
                " · alto: controlla il montaggio della FC".to_string()
            } else {
                String::new()
            };
            format!(
                "rollio {} · beccheggio {} dal piano{verdict} · {limit}",
                tilt_cell(axes.map(|a| a.0)),
                tilt_cell(axes.map(|a| a.1))
            )
        },
        source: "RAW_IMU, dato grezzo",
        note: Some(TagKind::Tolerance.text()),
        advice: high,
    }
}

fn spirit_row(s: &AccelSnapshot) -> Condition {
    Condition {
        ok: Some(s.accel.level_checked),
        label: "Piano controllato con la livella".to_string(),
        value: if s.accel.level_checked {
            "confermato per questo livello"
        } else {
            "non confermato"
        }
        .to_string(),
        source: "casella «Ho controllato il piano con la livella»",
        note: Some(TagKind::Operator.text()),
        advice: false,
    }
}

/// Le condizioni del solo livello.
fn level_rows(s: &AccelSnapshot, recommended: Option<f32>) -> Vec<Condition> {
    vec![
        orientation_row(s.ahrs_orientation, recommended),
        tilt_row(s),
        spirit_row(s),
    ]
}

/// Il nome della condizione che blocca: la prima falsa e, se nessuna è falsa,
/// la prima senza dato. I consigli non bloccano.
fn blocker<'a>(lists: &[&'a [Condition]]) -> Option<&'a str> {
    let rows = || lists.iter().flat_map(|l| l.iter()).filter(|r| !r.advice);
    rows()
        .find(|r| r.ok == Some(false))
        .or_else(|| rows().find(|r| r.ok.is_none()))
        .map(|r| r.label.as_str())
}

/// L'attesa che il worker ha detto con un rifiuto, a quanto manca adesso.
enum Wait<'a> {
    /// Il rifiuto non è un'attesa: si dice con la sua frase.
    Other(&'a CalError),
    /// Manca ancora questo, in secondi interi per eccesso.
    Counting(CalError),
    /// L'attesa è finita: il rifiuto non dice più niente.
    Over,
}

fn wait_of<'a>(r: &'a Refusal, now: Instant) -> Wait<'a> {
    let left = |wait_ms: u64| -> Option<u64> {
        let left = Duration::from_millis(wait_ms)
            .checked_sub(now.saturating_duration_since(r.at))
            .filter(|l| !l.is_zero())?;
        Some(u64::try_from(left.as_millis().div_ceil(1000)).unwrap_or(u64::MAX) * 1000)
    };
    let counting = |wait_ms: u64, make: fn(u64) -> CalError| match left(wait_ms) {
        Some(ms) => Wait::Counting(make(ms)),
        None => Wait::Over,
    };
    match &r.error {
        CalError::TooSoon { wait_ms } => {
            counting(*wait_ms, |wait_ms| CalError::TooSoon { wait_ms })
        }
        CalError::TrimPending { wait_ms } => {
            counting(*wait_ms, |wait_ms| CalError::TrimPending { wait_ms })
        }
        CalError::LateAckWindow { wait_ms } => {
            counting(*wait_ms, |wait_ms| CalError::LateAckWindow { wait_ms })
        }
        other => Wait::Other(other),
    }
}

/// Quello che serve a disegnare il riquadro.
pub struct Cx<'a> {
    pub t: &'a Tokens,
    pub snap: &'a AccelSnapshot,
    pub recommended_orientation: Option<f32>,
    pub thermal: &'a [ThermalTrend; 2],
    pub level: &'a Level,
    /// L'ultimo rifiuto del worker a una richiesta di questa pagina, se la sua
    /// fase è ancora quella.
    pub refusal: Option<&'a Refusal>,
    pub now: Instant,
}

impl<'a> Cx<'a> {
    fn mine(&self, which: Asked) -> Option<&'a Refusal> {
        self.refusal.filter(|_| self.level.asked == which)
    }
}

/// La procedura del livello o dei giroscopi che la scheda sta facendo.
pub fn running(view: &AccelView) -> Option<(Ran, Instant)> {
    match view.phase {
        AccelPhase::Level { since } => Some((Ran::Level, since)),
        AccelPhase::Gyro { since } => Some((Ran::Gyro, since)),
        _ => None,
    }
}

/// "Fermo": la scheda calibra e non manda le IMU, fino all'ACK.
pub fn still_panel(ui: &mut Ui, t: &Tokens, run: (Ran, Instant), now: Instant, connected: bool) {
    let (which, since) = run;
    super::body_panel(ui, t, "Fermo", |ui| {
        text(
            ui,
            t,
            if which == Ran::Level {
                STILL_LEVEL
            } else {
                STILL_GYRO
            },
            true,
        );
        text(ui, t, NO_IMU_DURING_GYROS, false);
        let elapsed = now.saturating_duration_since(since).as_secs_f64();
        text(
            ui,
            t,
            &format!(
                "Tempo trascorso: {} s · la risposta della scheda si aspetta fino a {} s ({})",
                num(Some(elapsed), 1),
                ACK_WAIT.as_secs(),
                TagKind::Choice.text()
            ),
            false,
        );
        if !connected {
            chip_line(
                ui,
                t,
                (Icon::Alert, t.warn, "Attenzione"),
                "Collegamento perso durante la calibrazione",
            );
            text(
                ui,
                t,
                "La scheda continua da sola: l'esito arriva solo se il collegamento torna. \
                 Senza risposta entro il tempo qui sopra la pagina lo dice.",
                false,
            );
        }
    });
}

/// Una riga di testo con i numeri nel loro carattere.
fn mixed(ui: &mut Ui, t: &Tokens, parts: &[(&str, bool)]) {
    let mut job = LayoutJob::default();
    job.wrap.max_width = ui.available_width();
    for (s, number) in parts {
        let (face, color) = if *number {
            (Face::Num, t.tx)
        } else {
            (Face::Body, t.tx2)
        };
        job.append(s, 0.0, TextFormat::simple(face.font(12.5), color));
    }
    ui.add(Label::new(job).wrap());
}

fn heading(ui: &mut Ui, t: &Tokens, s: &str) {
    ui.label(RichText::new(s).font(Face::Semibold.font(14.5)).color(t.tx));
}

/// I PreArm attuali che chiedono i giroscopi.
pub fn gyro_prearm(s: &AccelSnapshot) -> Vec<&str> {
    let triggers: Vec<&str> = ACCEL_TRIGGERS
        .iter()
        .copied()
        .filter(|t| t.starts_with("Gyros"))
        .collect();
    s.prearm
        .iter()
        .map(String::as_str)
        .filter(|p| triggers.iter().any(|t| p.contains(t)))
        .collect()
}

/// Il riquadro "Livello e giroscopi, solo se servono". Con un PreArm sui
/// giroscopi la loro sezione va in cima ed è in evidenza.
pub fn panel(ui: &mut Ui, c: &Cx, out: &mut Actions) {
    let t = c.t;
    let s = c.snap;
    let above = shared_page_conditions(s, c.thermal);
    let shared = shared_rows(s, &c.level.motion);
    let common = Common {
        above: &above,
        shared: &shared,
    };
    let asked_by_board = gyro_prearm(s);
    widgets::titled_panel(
        ui,
        t,
        TITLE,
        "",
        |_| {},
        |ui| {
            if !asked_by_board.is_empty() {
                widgets::panel_body(ui, 12, |ui| {
                    ui.add_space(10.0);
                    ui.spacing_mut().item_spacing.y = 6.0;
                    chip_line(
                        ui,
                        t,
                        (Icon::Alert, t.warn, "Serve"),
                        "La scheda chiede la calibrazione dei giroscopi",
                    );
                    for p in &asked_by_board {
                        text(ui, t, &format!("Dalla scheda: {p}"), false);
                    }
                });
                rule(ui, t);
            }
            widgets::panel_body(ui, 8, |ui| {
                ui.add_space(10.0);
                ui.spacing_mut().item_spacing.y = 6.0;
                heading(ui, t, "Condizioni di tutte e due");
                text(
                    ui,
                    t,
                    "Oltre a quelle di «Prima di cominciare»: tutte e due fanno calibrare \
                     prima i giroscopi alla scheda, con il drone fermo.",
                    false,
                );
            });
            condition_rows(ui, t, &shared);
            let sections = if asked_by_board.is_empty() {
                [Asked::Level, Asked::Gyro]
            } else {
                [Asked::Gyro, Asked::Level]
            };
            for which in sections {
                rule(ui, t);
                if which == Asked::Level {
                    level_section(ui, c, &common, out);
                } else {
                    gyro_section(ui, c, &common, out);
                }
            }
        },
    );
}

/// Le condizioni di tutte e due le procedure: quelle che la pagina ha sopra e
/// quelle che il riquadro disegna.
#[derive(Clone, Copy)]
struct Common<'a> {
    above: &'a [Condition],
    shared: &'a [Condition],
}

impl Common<'_> {
    /// Un consiglio non seguito, il solo che hanno: la temperatura.
    fn advice_unmet(&self) -> bool {
        advice_unmet(self.above) || advice_unmet(self.shared)
    }
}

/// Quello che il pulsante dice quando è spento: un'altra procedura in corso, la
/// condizione che manca, l'attesa del worker.
fn reason(c: &Cx, lists: &[&[Condition]], wait: &Wait) -> Option<String> {
    busy(c.snap)
        .map(|f| CalError::Busy(f).to_string())
        .or_else(|| blocker(lists).map(|label| format!("Manca: {label}")))
        .or_else(|| match wait {
            Wait::Counting(e) => Some(e.to_string()),
            _ => None,
        })
}

fn wait_for<'a>(c: &Cx<'a>, which: Asked) -> Wait<'a> {
    c.mine(which).map_or(Wait::Over, |r| wait_of(r, c.now))
}

fn level_section(ui: &mut Ui, c: &Cx, common: &Common, out: &mut Actions) {
    let (t, s) = (c.t, c.snap);
    let own = level_rows(s, c.recommended_orientation);
    let wait = wait_for(c, Asked::Level);
    widgets::panel_body(ui, 8, |ui| {
        ui.add_space(10.0);
        ui.spacing_mut().item_spacing.y = 6.0;
        heading(ui, t, "Livello");
        text(ui, t, LEVEL_NOTE, false);
        mixed(
            ui,
            t,
            &[
                ("INS_TRIM_OPTION letto sulla scheda: ", false),
                (&num(s.ins_trim_option.map(f64::from), 0), true),
            ],
        );
        let trim = gravity_mg(s).map(trim_preview_deg);
        let deg = |v: Option<f64>| match v {
            Some(v) => format!("{}°", num(Some(v), 2)),
            None => MISSING.to_string(),
        };
        mixed(
            ui,
            t,
            &[
                ("Trim che calcolerà la scheda: rollio ", false),
                (&deg(trim.map(|p| p.0)), true),
                (" · beccheggio ", false),
                (&deg(trim.map(|p| p.1)), true),
                (" · da RAW_IMU, con la formula del firmware", false),
            ],
        );
        if let Some(board) = board_trim(s) {
            mixed(ui, t, &[("Dalla scheda: ", false), (&board, true)]);
        }
    });
    condition_rows(ui, t, &own);
    widgets::panel_body(ui, 14, |ui| {
        ui.add_space(10.0);
        ui.spacing_mut().item_spacing.y = 8.0;
        let free = busy(s).is_none();
        let changed = ui
            .horizontal_wrapped(|ui| {
                let changed = checkbox(
                    ui,
                    s.board.connected && free,
                    s.accel.level_checked,
                    RichText::new(SPIRIT_LEVEL)
                        .font(Face::Semibold.font(13.0))
                        .color(t.tx),
                );
                if !s.board.connected {
                    ui.label(
                        RichText::new(OFFLINE)
                            .font(Face::Body.font(12.5))
                            .color(t.tx2),
                    );
                }
                changed
            })
            .inner;
        if let Some(on) = changed {
            out.requests
                .push(CalRequest::Accel(AccelRequest::SetLevelChecked(on)));
        }
        text(
            ui,
            t,
            "Osservazione dell'operatore: vale per un livello solo e non passa a una sessione nuova.",
            false,
        );
        let block = reason(c, &[common.above, common.shared, &own], &wait);
        if action_button(ui, t, LEVEL_BUTTON, None, true, block.as_deref()) {
            out.requests
                .push(CalRequest::Accel(AccelRequest::StartLevel));
            out.asked = Some(Asked::Level);
        }
        if common.advice_unmet() {
            chip_line(ui, t, (Icon::Alert, t.warn, ADVICE), GYRO_THERMAL_COST);
        }
        if let Wait::Other(e) = wait {
            refusal_line(ui, t, Some(e));
        }
        outcome_block(ui, c, Asked::Level, out);
    });
}

fn gyro_section(ui: &mut Ui, c: &Cx, common: &Common, out: &mut Actions) {
    let t = c.t;
    let wait = wait_for(c, Asked::Gyro);
    widgets::panel_body(ui, 14, |ui| {
        ui.add_space(10.0);
        ui.spacing_mut().item_spacing.y = 8.0;
        heading(ui, t, "Giroscopi");
        text(
            ui,
            t,
            "La scheda calibra i giroscopi con il drone fermo e, finché non risponde, non \
             manda i dati delle IMU.",
            false,
        );
        let block = reason(c, &[common.above, common.shared], &wait);
        if action_button(ui, t, GYRO_BUTTON, None, true, block.as_deref()) {
            out.requests
                .push(CalRequest::Accel(AccelRequest::StartGyro));
            out.asked = Some(Asked::Gyro);
        }
        if common.advice_unmet() {
            chip_line(ui, t, (Icon::Alert, t.warn, ADVICE), GYRO_THERMAL_COST);
        }
        if let Wait::Other(e) = wait {
            refusal_line(ui, t, Some(e));
        }
        outcome_block(ui, c, Asked::Gyro, out);
    });
}

/// Il testo «Trim OK: …» della scheda che il worker ha letto come trim del
/// livello finito: lo stesso trim, con le parole della scheda.
fn board_trim(s: &AccelSnapshot) -> Option<String> {
    let AccelPhase::Finished(AccelOutcome::Level {
        trim_deg: Some(trim),
        ..
    }) = s.accel.phase
    else {
        return None;
    };
    s.texts
        .iter()
        .rev()
        .map(|m| m.text.trim_end_matches(['\0', ' ', '\n', '\r']))
        .find(|m| m.starts_with(TRIM_OK_PREFIX) && parse_trim_ok(m) == Some(trim))
        .map(str::to_string)
}

/// Il motivo del livello fallito, dalla scheda: «trim over maximum of 10
/// degrees», o niente.
fn level_failed_detail(s: &AccelSnapshot, gave_up: Option<String>) -> (String, Option<String>) {
    let over = s
        .texts
        .iter()
        .rev()
        .map(|m| m.text.trim_end_matches(['\0', ' ', '\n', '\r']))
        .find(|m| m.contains(TRIM_OVER_LIMIT));
    match over {
        Some(m) => (
            "Trim rifiutato (oltre 10°)".to_string(),
            Some(format!("Dalla scheda: {m}")),
        ),
        // Senza il messaggio sul trim, dopo un tempo lungo come il limite dei
        // giroscopi la pagina può dire solo questo.
        None => match gave_up {
            Some(long) => (
                "Nessun messaggio sul trim ricevuto dalla scheda: i giroscopi non sono convergiti"
                    .to_string(),
                Some(long),
            ),
            None => (
                "Nessun messaggio sul trim ricevuto dalla scheda".to_string(),
                None,
            ),
        },
    }
}

/// La spiegazione di una procedura finita male dopo il tempo oltre il quale la
/// scheda rinuncia ai giroscopi che non convergono (`GYRO_CAL_GIVE_UP`); prima
/// di allora la pagina non sa perché la scheda abbia detto di no.
fn gave_up(c: &Cx, which: Ran) -> Option<String> {
    // Una partenza vista di un'altra procedura non misura questa.
    let (ran, started) = c.level.started?;
    let elapsed = c
        .snap
        .accel
        .finished_at?
        .checked_duration_since(started)
        .filter(|d| ran == which && *d >= GYRO_CAL_GIVE_UP)?;
    Some(format!(
        "Sono passati {} s: la scheda rinuncia dopo almeno {} s se non trova il drone fermo",
        elapsed.as_secs(),
        GYRO_CAL_GIVE_UP.as_secs()
    ))
}

/// L'esito della procedura `which`, se è quella che la fase pubblicata ha
/// finito: il risultato dell'ACK, mai un testo.
fn outcome_block(ui: &mut Ui, c: &Cx, which: Asked, out: &mut Actions) {
    let (t, s) = (c.t, c.snap);
    let AccelPhase::Finished(done) = s.accel.phase else {
        return;
    };
    let accepted = |r: MavResult| r == MavResult::MAV_RESULT_ACCEPTED;
    let failed = |r: MavResult| r == MavResult::MAV_RESULT_FAILED;
    let (look, line, detail): ((Icon, _, &str), String, Vec<String>) = match (which, done) {
        (Asked::Level, AccelOutcome::Level { result, .. }) if accepted(result) => (
            (Icon::Check, t.ok, "Riuscita"),
            "Livello calibrato (dalla scheda)".to_string(),
            if board_trim(s).is_some() {
                Vec::new()
            } else {
                vec!["Nessun «Trim OK» ricevuto dalla scheda".to_string()]
            },
        ),
        (Asked::Level, AccelOutcome::Level { result, .. }) if failed(result) => {
            let (head, board) = level_failed_detail(s, gave_up(c, Ran::Level));
            (
                (Icon::Cross, t.bad, "Fallita"),
                "Livello non calibrato (dalla scheda)".to_string(),
                std::iter::once(head).chain(board).collect(),
            )
        }
        (Asked::Level, AccelOutcome::Level { result, .. }) => (
            (Icon::Cross, t.bad, "Rifiutata"),
            format!("La scheda ha rifiutato il livello: {}", mav_result(result)),
            if result == MavResult::MAV_RESULT_TEMPORARILY_REJECTED {
                vec![
                    "Lo rifiuta subito, senza calibrare, per 5 s dopo un altro livello e dopo \
                     l'accensione, e con un'altra calibrazione in corso"
                        .to_string(),
                ]
            } else {
                Vec::new()
            },
        ),
        (Asked::Gyro, AccelOutcome::Gyro(result)) if accepted(result) => (
            (Icon::Check, t.ok, "Riuscita"),
            "Giroscopi calibrati (dalla scheda)".to_string(),
            Vec::new(),
        ),
        (Asked::Gyro, AccelOutcome::Gyro(result)) if failed(result) => (
            (Icon::Cross, t.bad, "Fallita"),
            "Giroscopi non calibrati (dalla scheda)".to_string(),
            gave_up(c, Ran::Gyro).into_iter().collect(),
        ),
        (Asked::Gyro, AccelOutcome::Gyro(result)) => (
            (Icon::Cross, t.bad, "Rifiutata"),
            format!("La scheda ha rifiutato i giroscopi: {}", mav_result(result)),
            Vec::new(),
        ),
        _ => return,
    };
    ui.add_space(4.0);
    chip_line(ui, t, look, &line);
    for d in &detail {
        text(ui, t, d, false);
    }
    if action_button(ui, t, CLOSE, None, false, None) {
        out.requests.push(CalRequest::Accel(AccelRequest::Clear));
    }
}

#[cfg(test)]
mod tests;
