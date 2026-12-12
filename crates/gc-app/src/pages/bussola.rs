//! La calibrazione guidata della bussola (pezzo 3 del profilo): le condizioni
//! per partire, la rotazione guidata con la sfera degli 80 settori, il
//! rapporto della scheda per bussola, l'«Accetta» esplicito e quello che la
//! scheda tiene dopo, riletto. Ogni comando passa dal worker
//! (`Command::Calib`), che rifà i controlli al momento dell'invio
//! (`calib::mag`).
//!
//! La scheda chiude ogni passo a 300 campioni, non a sfera piena: la sfera
//! dice dove puntare, l'avanzamento è quello della scheda (`completion_pct`).
//! L'esito è quello della scheda; i calcoli di G-Controller stanno accanto,
//! con la loro provenienza, e non lo cambiano mai.

mod conditions;
mod progress;
mod report;
#[cfg(test)]
mod tests;
mod verify;

use std::time::{Instant, SystemTime};

use eframe::egui::{RichText, ScrollArea, Ui};
use gc_core::calc::compass::{
    advice, cal_mask, compass_slots, describe_dev_id, external_param, fitness_limit, judge,
    slot_of, CompassSlot, FailureCause, Limits, RepeatTracker,
};
use gc_core::calc::mag_guide::MagGuide;
use gc_core::calc::wmm::{decimal_year, expected_field, MagneticField, OutOfModel};
use gc_core::calib::mag::{
    MagOutcome, MagPhase, MagRequest, MagView, SaveCheck, EARLIER_ACCEPT_WARNING, START_DELAY_S,
};
use gc_core::calib::{CalError, CalRequest, Flow, RebootTrack, Refusal};
use gc_core::checks::{ParamLookup, PieceStatus};
use gc_core::link::{Command, Gcs, Shared};
use gc_core::params::Download;
use gc_core::sim::SimMotion;
use gc_core::vehicle::{Attitude, GpsCourse, GpsPosition, SensorState, StatusText};
use mavlink::dialects::ardupilotmega::MagCalStatus;

use super::panoramica::current_prearm;
use super::{Page, PageCx};
use crate::calib_ui::{
    action_button, advice_unmet, blocked_by, body_panel, cal_layout, checkbox, chip_line,
    conditions_panel, messages_panel, need, need_header, other_flow, props_switch, refusal_line,
    session_texts, sim_panel, step_map, text, BoardState, CalLayout, Need, ParamCopy, TagKind,
    ADVICE, MAG_TRIGGERS,
};
use crate::fmt::MISSING;
use crate::theme::{Face, Tokens};
use crate::widgets::ShowSettled;
use crate::widgets::{Icon, PANEL_GAP};
use conditions::mag_conditions;

/// Il pulsante che avvia la calibrazione.
const START: &str = "Avvia calibrazione bussola";
/// Annulla una calibrazione in corso: ferma e basta, mai bloccato.
const CANCEL: &str = "Annulla";
/// Dopo una fine senza «Accetta»: di nuovo le condizioni.
const RETRY: &str = "Riprova";
/// Dopo l'«Accetta»: di nuovo le condizioni.
const NEW: &str = "Nuova calibrazione";
/// I passi della procedura, sempre quattro.
const STEPS: [&str; 4] = [
    "Prima di cominciare",
    "Rotazione",
    "Rapporto",
    "Salvataggio",
];
/// L'osservazione dell'operatore sul posto della calibrazione.
pub const OUTDOORS: &str = "All'aperto, lontano da auto, metallo e ferri del cemento armato";
/// Quello che costa partire senza seguire un consiglio, detto una volta
/// sotto il pulsante.
const ADVICE_COST: &str = "Puoi partire lo stesso: un consiglio non seguito rende il risultato \
                           meno buono, non sbagliato. L'esito lo dà la scheda nel rapporto.";
/// Che cosa succede dopo l'avvio, con l'attesa che lo START chiede alla
/// scheda (`START_DELAY_S`).
fn start_note() -> String {
    format!(
        "Dopo l'avvio la scheda aspetta {} s (scelta della procedura): prendi in mano il \
         drone e giralo con calma, mostrando a terra ogni lato.",
        crate::fmt::num(Some(f64::from(START_DELAY_S)), 0)
    )
}

/// I nomi dei parametri che la pagina legge: le bussole e i loro limiti, il
/// flusso EXTRA3 e quelli che l'«Accetta» scrive (`mag::SAVED_PARAMS`).
fn param_names() -> Vec<String> {
    let mut names: Vec<String> = [
        "COMPASS_PRIO1_ID",
        "COMPASS_PRIO2_ID",
        "COMPASS_PRIO3_ID",
        "COMPASS_USE",
        "COMPASS_USE2",
        "COMPASS_USE3",
        "COMPASS_EXTERNAL",
        "COMPASS_EXTERN2",
        "COMPASS_EXTERN3",
        "COMPASS_CAL_FIT",
        "COMPASS_OFFS_MAX",
        "COMPASS_AUTO_ROT",
        "MAV1_EXTRA3",
        "SR0_EXTRA3",
    ]
    .into_iter()
    .map(str::to_string)
    .collect();
    names.extend(
        gc_core::calib::mag::SAVED_PARAMS
            .iter()
            .map(|n| n.to_string()),
    );
    names
}

/// Le copie del frame di `Shared` che servono alla pagina. I valori della
/// scheda ci sono solo a collegamento `Connected`: altrimenti sono ignoti,
/// non vecchi.
#[derive(Debug, Clone, Default)]
pub struct MagSnapshot {
    pub board: BoardState,
    pub mag: MagView,
    pub reboot: RebootTrack,
    /// Un'altra procedura delle calibrazioni in corso (accelerometri,
    /// livello, giroscopi, prova dei motori): il worker rifiuta l'avvio
    /// (`CalError::Busy`).
    pub other_flow: Option<Flow>,
    /// Il fix di GPS_RAW_INT e i satelliti.
    pub gps_fix: Option<u8>,
    pub gps_sats: Option<u8>,
    /// La bussola secondo SYS_STATUS (`mag0`).
    pub mag_health: Option<SensorState>,
    /// La tensione della batteria.
    pub volt: Option<f32>,
    pub attitude: Option<Attitude>,
    /// Le velocità angolari di ATTITUDE, in rad/s.
    pub rates: Option<[f32; 3]>,
    /// Il campo della bussola 0 di RAW_IMU, in mG.
    pub field: Option<[f32; 3]>,
    /// L'istante della scheda di quel RAW_IMU, in ms: un campione del giro
    /// lento conta una volta.
    pub imu_ms: Option<u64>,
    /// Il campo della bussola 1 di SCALED_IMU2, in mG.
    pub field2: Option<[f32; 3]>,
    /// La rotta e la velocità di GPS_RAW_INT (la prua camminando).
    pub course: Option<GpsCourse>,
    /// La posizione di GPS_RAW_INT, solo con il fix 3D: serve solo al
    /// modello WMM2025, non si mostra mai.
    pub gps_position: Option<GpsPosition>,
    /// La data per il modello WMM2025, in anno decimale: quella del PC,
    /// data da chi legge la copia (la scheda non manda la sua in un messaggio
    /// che G-Controller legge).
    pub year: Option<f64>,
    /// L'ultimo orologio della scheda di questo avvio con il suo arrivo
    /// (`Vehicle::board_clock`): prova il riavvio per la verifica.
    pub board_clock: Option<(u64, Instant)>,
    /// Lo stato dello scaricamento dei parametri.
    pub download: Option<Download>,
    /// Il bit dei controlli d'armamento di SYS_STATUS.
    pub prearm_ok: Option<bool>,
    /// I parametri di `param_names`, con i loro dubbi.
    pub params: ParamCopy,
    /// Gli STATUSTEXT arrivati dall'inizio della procedura.
    pub texts: Vec<StatusText>,
    /// Gli ultimi rifiuti del worker, dal più vecchio.
    pub refusals: Vec<Refusal>,
    /// I PreArm attuali della scheda.
    pub prearm: Vec<String>,
}

impl MagSnapshot {
    /// La copia di `s` all'ora di sistema `now` (per i PreArm attuali).
    pub fn read(s: &Shared, now: SystemTime) -> MagSnapshot {
        let board = BoardState::read(s);
        let connected = board.connected;
        let v = &s.vehicle;
        let texts = s.calib.mag.started_at.map_or_else(Vec::new, |since| {
            session_texts(&v.texts, since)
                .into_iter()
                .cloned()
                .collect()
        });
        let prearm = if connected {
            current_prearm(v, now).into_iter().map(|m| m.text).collect()
        } else {
            Vec::new()
        };
        MagSnapshot {
            board,
            mag: s.calib.mag.clone(),
            reboot: s.calib.reboot.clone(),
            other_flow: other_flow(s, &[Flow::Mag, Flow::MagReport]),
            gps_fix: v.gps.map(|g| g.fix).filter(|_| connected),
            gps_sats: v.gps.and_then(|g| g.sats).filter(|_| connected),
            mag_health: v
                .sensor_health("mag0")
                .map(|h| h.state)
                .filter(|_| connected),
            volt: v.battery.map(|b| b.volt).filter(|_| connected),
            attitude: v.attitude.filter(|_| connected),
            rates: v.attitude_rates.filter(|_| connected),
            field: v.mag_mgauss.filter(|_| connected),
            imu_ms: v.imu[0].map(|i| i.at_ms).filter(|_| connected),
            field2: v.mag2_mgauss.filter(|_| connected),
            course: v.gps_course.filter(|_| connected),
            gps_position: v.gps_position.filter(|_| connected),
            year: Some(decimal_year(now)),
            board_clock: v.board_clock().filter(|_| connected),
            download: connected.then(|| s.params.state().clone()),
            prearm_ok: v.prearm_ok().filter(|_| connected),
            params: if connected {
                ParamCopy::of(&s.params, param_names())
            } else {
                ParamCopy::default()
            },
            texts,
            refusals: s.calib.refusals.iter().cloned().collect(),
            prearm,
        }
    }

    /// Le bussole della scheda, dai parametri letti.
    pub fn slots(&self) -> Vec<CompassSlot> {
        compass_slots(&self.params)
    }
}

/// Da dove arrivano i valori del modello.
pub const MODEL_SOURCE: &str = "modello WMM2025 (NOAA) alla posizione GPS e alla data del PC";

/// Il campo atteso dal modello WMM2025 alla posizione del GPS e alla data di
/// `s.year`; `None` senza fix 3D (la posizione c'è solo con il fix 3D) o
/// senza data. Fuori dal modello (data fuori dal 2025,0–2030,0, quota, polo)
/// l'errore dice il motivo. La quota di GPS_RAW_INT è sul livello del mare:
/// la differenza con l'ellissoide (decine di metri) è trascurabile.
pub fn model_field(s: &MagSnapshot) -> Option<Result<MagneticField, OutOfModel>> {
    let p = s.gps_position?;
    let year = s.year?;
    Some(expected_field(
        p.lat_deg,
        p.lon_deg,
        f64::from(p.alt_msl_m) / 1000.0,
        year,
    ))
}

/// La pastiglia "Serve davvero?": dai PreArm attuali e dallo stato del
/// pezzo; senza collegamento "—".
pub fn page_need(s: &MagSnapshot, piece: Option<PieceStatus>) -> Need {
    if !s.board.connected {
        return Need::Unknown;
    }
    let prearm: Vec<&str> = s.prearm.iter().map(String::as_str).collect();
    need(&prearm, MAG_TRIGGERS, piece)
}

/// Dove è la sessione, per la pagina.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Stage {
    Conditions,
    Starting,
    Running,
    Reported,
    Accepting,
    /// Finita dopo un «Accetta» (con risposta o senza): conta che cosa la
    /// scheda tiene, riletto.
    Saved(MagOutcome),
    /// Finita senza nessun «Accetta» partito.
    Ended(MagOutcome),
}

/// Una fine dopo un «Accetta»: la scheda può aver salvato.
fn after_accept(o: MagOutcome) -> bool {
    matches!(
        o,
        MagOutcome::Accepted
            | MagOutcome::AcceptFailed { .. }
            | MagOutcome::AcceptUnknown { .. }
            | MagOutcome::Cancelled { accept_sent: true }
            | MagOutcome::Interrupted { accept_sent: true }
    )
}

pub fn stage(v: &MagView) -> Stage {
    match v.phase {
        MagPhase::Idle => Stage::Conditions,
        MagPhase::Starting { .. } => Stage::Starting,
        MagPhase::Running => Stage::Running,
        MagPhase::Reported => Stage::Reported,
        MagPhase::Accepting { .. } => Stage::Accepting,
        MagPhase::Finished(o) if after_accept(o) => Stage::Saved(o),
        MagPhase::Finished(o) => Stage::Ended(o),
    }
}

/// Le tessere fatte della mappa dei passi: quelle prima del passo dello
/// stato `s`, e «Salvataggio» solo dopo un «Accetta» con ogni bussola della
/// maschera salvata secondo i parametri riletti (`checks`, da `save_checks`):
/// mai dal solo ACK.
fn steps_done(s: Stage, checks: &[(u8, Option<SaveCheck>)]) -> Vec<bool> {
    let step = step_of(s);
    let saved = matches!(s, Stage::Saved(_)) && report::all_saved(checks);
    (0..STEPS.len())
        .map(|i| i < step || (saved && i == step))
        .collect()
}

/// Il passo della mappa dei passi per lo stato `s`.
fn step_of(s: Stage) -> usize {
    match s {
        Stage::Conditions | Stage::Ended(MagOutcome::Refused(_) | MagOutcome::NoAck) => 0,
        Stage::Starting | Stage::Running | Stage::Ended(_) => 1,
        Stage::Reported => 2,
        Stage::Accepting | Stage::Saved(_) => 3,
    }
}

/// La fase, per riconoscere quando cambia: i rifiuti di prima non dicono più
/// niente.
fn phase_key(v: &MagView) -> u8 {
    match v.phase {
        MagPhase::Idle => 0,
        MagPhase::Starting { .. } => 1,
        MagPhase::Running => 2,
        MagPhase::Reported => 3,
        MagPhase::Accepting { .. } => 4,
        MagPhase::Finished(_) => 5,
    }
}

/// Un comando per il veicolo finto (solo con `--sim`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum SimAction {
    Motion(SimMotion),
    /// La prossima calibrazione finisce con i residui alti.
    FailNext,
}

/// Quello che un disegno della pagina chiede.
#[derive(Debug, Default)]
pub struct Actions {
    pub requests: Vec<CalRequest>,
    pub sim: Vec<SimAction>,
    /// La casella dell'operatore sul posto della calibrazione, cambiata.
    pub outdoors: Option<bool>,
    /// I pulsanti del giro lento e della prua camminando.
    pub checks: Vec<verify::CheckAction>,
    /// «Verifica la bussola» (`true`) o «Chiudi la verifica» (`false`).
    pub verify: Option<bool>,
}

/// Quello che la pagina disegna in un giro, già letto.
pub struct Inputs<'a> {
    pub snap: &'a MagSnapshot,
    pub need: Need,
    pub sim: bool,
}

pub struct Bussola {
    /// L'ultima richiesta mandata da questa pagina: i rifiuti da lì in poi
    /// sono suoi, finché la fase non cambia.
    since: Option<Instant>,
    /// La fase dell'ultimo disegno.
    phase: Option<u8>,
    /// «All'aperto, lontano da…»: osservazione dell'operatore, vale finché
    /// si resta sulla pagina.
    outdoors: bool,
    /// Le cause dei fallimenti di fila (`RepeatTracker`).
    repeats: RepeatTracker,
    /// La sessione (il suo inizio) il cui rapporto è già stato contato.
    counted: Option<Option<SystemTime>>,
    /// Il riquadro «Alternative»: dal secondo fallimento di fila con una
    /// causa in comune.
    alternatives: bool,
    /// La verifica della calibrazione già salvata, aperta con «Verifica la
    /// bussola»: vale finché la fase non cambia e si resta sulla pagina.
    verifying: bool,
    /// Il giro lento e la prua camminando della verifica: valgono finché la
    /// fase non cambia e si resta sulla pagina.
    checks: verify::Checks,
    /// La memoria della guida dei movimenti (la posa e la zona tenute):
    /// vale finché la fase non cambia e si resta sulla pagina.
    guide: MagGuide,
}

impl Bussola {
    pub fn new() -> Self {
        Bussola {
            since: None,
            phase: None,
            outdoors: false,
            repeats: RepeatTracker::default(),
            counted: None,
            alternatives: false,
            verifying: false,
            checks: verify::Checks::default(),
            guide: MagGuide::default(),
        }
    }

    /// L'ultimo rifiuto del worker per questa pagina.
    fn refusal<'a>(&self, s: &'a MagSnapshot) -> Option<&'a CalError> {
        let since = self.since?;
        s.refusals
            .iter()
            .rev()
            .find(|r| r.at >= since)
            .map(|r| &r.error)
    }

    /// Conta una volta per sessione l'esito dei rapporti: un fallimento
    /// registra le sue cause, una riuscita le dimentica.
    fn count_reports(&mut self, v: &MagView, slots: &[CompassSlot], p: &ParamCopy) {
        if v.phase != MagPhase::Reported || self.counted == Some(v.started_at) {
            return;
        }
        self.counted = Some(v.started_at);
        let causes = failure_causes(v, slots, p);
        if causes.is_empty() {
            self.repeats.clear();
            self.alternatives = false;
        } else {
            self.alternatives = self.repeats.record(&causes);
        }
    }

    /// Disegna la pagina; `gcs` serve alla casella delle eliche, che manda da
    /// sola.
    fn draw(&mut self, ui: &mut Ui, t: &Tokens, inp: &Inputs, gcs: &Gcs) -> Actions {
        let mut out = Actions::default();
        let s = inp.snap;
        let key = phase_key(&s.mag);
        if self.phase != Some(key) {
            self.phase = Some(key);
            self.since = None;
            self.verifying = false;
            self.checks = verify::Checks::default();
            self.guide = MagGuide::default();
        }
        let slots = s.slots();
        self.count_reports(&s.mag, &slots, &s.params);
        let refusal = self.refusal(s);
        let now_stage = stage(&s.mag);
        let mode = match now_stage {
            Stage::Saved(_) if verify::after_accept(s) => Some(verify::Mode::AfterReboot),
            Stage::Conditions if self.verifying => Some(verify::Mode::Saved),
            _ => None,
        };
        if mode.is_some_and(|m| m.waiting(s).is_none()) {
            self.checks.feed(s);
        }
        ui.spacing_mut().item_spacing.y = PANEL_GAP;
        need_header(ui, t, inp.need);
        let checks = if matches!(now_stage, Stage::Saved(_)) {
            report::save_checks(s)
        } else {
            Vec::new()
        };
        let guide = if now_stage == Stage::Running {
            progress::guide_view(&mut self.guide, s)
        } else {
            progress::GuideView::default()
        };
        let step = step_of(now_stage);
        step_map(ui, t, &STEPS, step, &steps_done(now_stage, &checks));
        let column = Column {
            t,
            s,
            slots: &slots,
            checks: &checks,
            refusal,
            gcs,
            outdoors: self.outdoors,
            alternatives: self.alternatives,
            verifying: self.verifying,
            collect: &self.checks,
            guide: &guide,
        };
        let main = |ui: &mut Ui, out: &mut Actions| main_column(ui, &column, now_stage, out);
        let side = |ui: &mut Ui, out: &mut Actions| {
            let texts: Vec<&StatusText> = s.texts.iter().collect();
            messages_panel(ui, t, &texts);
            if inp.sim {
                sim_controls(ui, t, out);
            }
        };
        match cal_layout(ui.available_width()) {
            CalLayout::Side { main: width } => {
                ui.horizontal_top(|ui| {
                    ui.spacing_mut().item_spacing.x = PANEL_GAP;
                    ui.vertical(|ui| {
                        ui.set_width(width);
                        ui.spacing_mut().item_spacing.y = PANEL_GAP;
                        main(ui, &mut out);
                    });
                    ui.vertical(|ui| {
                        ui.set_width(ui.available_width());
                        ui.spacing_mut().item_spacing.y = PANEL_GAP;
                        side(ui, &mut out);
                    });
                });
            }
            CalLayout::Stacked => {
                main(ui, &mut out);
                side(ui, &mut out);
            }
        }
        if let Some(on) = out.outdoors {
            self.outdoors = on;
        }
        if let Some(on) = out.verify {
            self.verifying = on;
            self.checks = verify::Checks::default();
        }
        for a in &out.checks {
            self.checks.apply(*a);
        }
        out
    }
}

impl Default for Bussola {
    fn default() -> Self {
        Self::new()
    }
}

impl Page for Bussola {
    fn id(&self) -> &'static str {
        "bussola"
    }

    fn title(&self) -> &'static str {
        "Bussola"
    }

    fn ui(&mut self, ui: &mut Ui, cx: &mut PageCx) {
        let snap = cx.gcs.read(|s| MagSnapshot::read(s, cx.wall));
        let piece = cx
            .pieces
            .and_then(|p| p.iter().find(|r| r.id == self.id()))
            .map(|r| r.status);
        let inp = Inputs {
            snap: &snap,
            need: page_need(&snap, piece),
            sim: cx.sim.is_some(),
        };
        let gcs = cx.gcs;
        let t = cx.tokens;
        let out = ScrollArea::vertical()
            .auto_shrink([false, false])
            .show_settled(ui, |ui| self.draw(ui, t, &inp, gcs))
            .inner;
        if !out.requests.is_empty() {
            self.since = Some(cx.now);
        }
        for r in out.requests {
            gcs.send(Command::Calib(r));
        }
        if let Some(sim) = cx.sim {
            for a in out.sim {
                match a {
                    SimAction::Motion(m) => sim.set_motion(m),
                    SimAction::FailNext => {
                        sim.fail_next_mag_cal(MagCalStatus::MAG_CAL_FAILED_RESIDUALS_HIGH)
                    }
                }
            }
        }
    }

    /// Uscendo, una calibrazione che la scheda sta facendo si annulla: senza
    /// la pagina nessuno la seguirebbe, e il calibratore della scheda non ha
    /// timeout. L'osservazione sul posto e la verifica valgono solo qui. Il
    /// ritiro delle eliche lo aggiunge il guscio.
    fn on_leave(&mut self, gcs: &Gcs) -> Vec<Command> {
        self.outdoors = false;
        self.verifying = false;
        self.checks = verify::Checks::default();
        self.guide = MagGuide::default();
        let phase = gcs.read(|s| s.calib.mag.phase);
        on_leave_commands(phase)
    }
}

/// I comandi d'uscita per la fase `phase`: «Annulla» se la scheda calibra
/// (avvio mandato o calibrazione in corso).
fn on_leave_commands(phase: MagPhase) -> Vec<Command> {
    match phase {
        MagPhase::Starting { .. } | MagPhase::Running => {
            vec![Command::Calib(CalRequest::Mag(MagRequest::Cancel))]
        }
        MagPhase::Idle
        | MagPhase::Reported
        | MagPhase::Accepting { .. }
        | MagPhase::Finished(_) => Vec::new(),
    }
}

/// Le cause dei rapporti falliti della sessione, senza doppioni, nell'ordine
/// delle bussole.
fn failure_causes(v: &MagView, slots: &[CompassSlot], p: &ParamCopy) -> Vec<FailureCause> {
    let mut causes = Vec::new();
    for r in v.reports.values() {
        for c in judge(r, &limits_of(slots, r, p)).causes() {
            if !causes.contains(&c) {
                causes.push(c);
            }
        }
    }
    causes
}

/// I limiti della bussola del rapporto `r`; tutti ignoti senza la bussola.
fn limits_of(
    slots: &[CompassSlot],
    r: &gc_core::calc::compass::MagReport,
    p: &ParamCopy,
) -> Limits {
    slot_of(slots, r).map_or(
        Limits {
            threshold: None,
            threshold_doubled: None,
            offs_max: None,
            auto_rot: None,
            external: None,
            orient: None,
        },
        |slot| Limits::from_params(p, slot),
    )
}

/// Quello che serve a disegnare la colonna principale.
struct Column<'a> {
    t: &'a Tokens,
    s: &'a MagSnapshot,
    slots: &'a [CompassSlot],
    /// Il verdetto dei parametri riletti per ogni bussola della maschera,
    /// dopo un «Accetta» (`report::save_checks`); vuoto prima.
    checks: &'a [(u8, Option<SaveCheck>)],
    refusal: Option<&'a CalError>,
    gcs: &'a Gcs,
    outdoors: bool,
    alternatives: bool,
    /// La verifica della calibrazione già salvata è aperta.
    verifying: bool,
    /// Il giro lento e la prua camminando (`verify::Checks`).
    collect: &'a verify::Checks,
    /// La guida dei movimenti di questo giro (vuota fuori dalla rotazione).
    guide: &'a progress::GuideView,
}

/// Una bussola in parole: chip, bus, interna o esterna con il parametro, e la
/// soglia della fitness.
fn slot_line(slot: &CompassSlot, p: &ParamCopy) -> String {
    let place = match (slot.external, slot.instance.and_then(external_param)) {
        (Some(e), Some(name)) => format!(
            "{} ({name} = {})",
            if e { "esterna" } else { "interna" },
            u8::from(e)
        ),
        _ => format!("{MISSING} (interna o esterna: non letto)"),
    };
    let limits = Limits::from_params(p, slot);
    let threshold = format!(
        "fitness: {}",
        fitness_limit(limits.threshold, limits.threshold_doubled)
    );
    format!(
        "Bussola {}: {} · {place} · {threshold}",
        slot.priority,
        describe_dev_id(slot.dev_id)
    )
}

/// Le bussole della scheda, in testa alle condizioni.
fn compasses_panel(ui: &mut Ui, t: &Tokens, s: &MagSnapshot, slots: &[CompassSlot]) {
    body_panel(ui, t, "Bussole della scheda", |ui| {
        if slots.is_empty() {
            let why = if s.board.connected && s.params.all_read() {
                "Nessuna bussola nell'elenco della scheda (COMPASS_PRIOn_ID)"
            } else {
                "Parametri della bussola non ancora letti"
            };
            text(ui, t, &format!("{MISSING} · {why}"), false);
            return;
        }
        for slot in slots {
            text(ui, t, &slot_line(slot, &s.params), false);
        }
    });
}

/// Gli avvisi di un «Accetta» che la fase non dice già, in un pannello in
/// cima.
fn accept_notices(ui: &mut Ui, t: &Tokens, v: &MagView, now_stage: Stage) {
    let said = matches!(now_stage, Stage::Saved(_) | Stage::Accepting);
    let mut lines: Vec<String> = Vec::new();
    if v.earlier_accept.is_some() {
        lines.push(EARLIER_ACCEPT_WARNING.to_string());
    }
    if let Some(w) = v.accept.and_then(|a| a.warning()).filter(|_| !said) {
        lines.push(w);
    }
    if lines.is_empty() {
        return;
    }
    body_panel(ui, t, "Un «Accetta» da controllare", |ui| {
        for line in &lines {
            chip_line(ui, t, (Icon::Alert, t.warn, "Attenzione"), line);
        }
    });
}

fn main_column(ui: &mut Ui, c: &Column, now_stage: Stage, out: &mut Actions) {
    let Column { t, s, .. } = *c;
    accept_notices(ui, t, &s.mag, now_stage);
    if !s.board.connected && s.mag.phase.flow().is_some() {
        body_panel(ui, t, "Collegamento perso", |ui| {
            chip_line(
                ui,
                t,
                (Icon::Alert, t.warn, "Attenzione"),
                "Calibrazione in corso senza collegamento",
            );
            text(
                ui,
                t,
                "La scheda continua da sola, senza limite di tempo: quando il collegamento \
                 torna la pagina riprende da dove è.",
                false,
            );
        });
    }
    match now_stage {
        Stage::Conditions => conditions_stage(ui, c, out),
        Stage::Starting => body_panel(ui, t, "Avvio", |ui| {
            text(
                ui,
                t,
                "Avvio mandato: aspetto la risposta della scheda.",
                true,
            );
            cancel_button(ui, t, c.refusal, out);
        }),
        Stage::Running => {
            progress::running_panel(ui, t, s, c.guide);
            body_panel(ui, t, "Comandi", |ui| cancel_button(ui, t, c.refusal, out));
        }
        Stage::Reported => report::reported_stage(ui, c, out),
        Stage::Accepting => body_panel(ui, t, "Salvataggio", |ui| {
            text(
                ui,
                t,
                "«Accetta» mandato: aspetto la risposta della scheda.",
                true,
            );
        }),
        Stage::Saved(o) => report::saved_stage(ui, c, o, out),
        Stage::Ended(o) => body_panel(ui, t, "Esito", |ui| {
            chip_line(ui, t, ended_look(t, o), &o.text());
            if action_button(ui, t, RETRY, Some(Icon::Restart), true, None) {
                out.requests.push(CalRequest::Mag(MagRequest::Clear));
            }
            refusal_line(ui, t, c.refusal);
        }),
    }
}

/// La pastiglia di una fine senza «Accetta».
fn ended_look(t: &Tokens, o: MagOutcome) -> (Icon, eframe::egui::Color32, &'static str) {
    match o {
        MagOutcome::Cancelled { .. } => (Icon::Dash, t.off, "Annullata"),
        MagOutcome::Refused(_) => (Icon::Cross, t.bad, "Rifiutata"),
        MagOutcome::NoAck => (Icon::Cross, t.bad, "Senza risposta"),
        MagOutcome::Interrupted { .. } => (Icon::Cross, t.bad, "Interrotta"),
        MagOutcome::Armed => (Icon::Alert, t.warn, "Scartato"),
        MagOutcome::Accepted
        | MagOutcome::AcceptFailed { .. }
        | MagOutcome::AcceptUnknown { .. } => (Icon::Alert, t.warn, "Finita"),
    }
}

fn cancel_button(ui: &mut Ui, t: &Tokens, refusal: Option<&CalError>, out: &mut Actions) {
    if action_button(ui, t, CANCEL, None, false, None) {
        out.requests.push(CalRequest::Mag(MagRequest::Cancel));
    }
    refusal_line(ui, t, refusal);
}

/// Prima di una calibrazione: le bussole, la verifica di quella già salvata
/// e, a verifica chiusa, le condizioni e l'avvio.
fn conditions_stage(ui: &mut Ui, c: &Column, out: &mut Actions) {
    let Column {
        t, s, slots, gcs, ..
    } = *c;
    compasses_panel(ui, t, s, slots);
    out.verify = verify::check_entry(ui, t, s, c.verifying);
    if c.verifying {
        verify::verify_panel(ui, c, verify::Mode::Saved, out);
        return;
    }
    let rows = mag_conditions(
        s,
        slots,
        gc_core::calc::compass::extra3_rate(&s.params),
        c.outdoors,
    );
    conditions_panel(ui, t, "Prima di cominciare", &rows);
    body_panel(ui, t, "Avvio", |ui| {
        props_switch(ui, t, gcs, s.board.props_removed, None);
        let label = RichText::new(OUTDOORS)
            .font(Face::Semibold.font(13.0))
            .color(t.tx);
        if let Some(on) = checkbox(ui, true, c.outdoors, label) {
            out.outdoors = Some(on);
        }
        ui.label(
            RichText::new(TagKind::Operator.text())
                .font(Face::Body.font(12.0))
                .color(t.tx2),
        );
        text(ui, t, &start_note(), false);
        let busy = s
            .mag
            .phase
            .flow()
            .or(s.other_flow)
            .map(|f| CalError::Busy(f).to_string());
        let block = busy.or_else(|| blocked_by(&rows));
        if action_button(ui, t, START, None, true, block.as_deref()) {
            out.requests.push(CalRequest::Mag(MagRequest::Start {
                mask: cal_mask(slots),
            }));
        }
        if advice_unmet(&rows) {
            chip_line(ui, t, (Icon::Alert, t.warn, ADVICE), ADVICE_COST);
        }
        refusal_line(ui, t, c.refusal);
    });
}

/// Il consiglio di G-Controller per ogni causa, con la sua provenienza.
fn advice_line(c: FailureCause) -> String {
    format!("{} ({})", advice(c), gc_core::calc::compass::ADVICE_SOURCE)
}

/// I comandi del veicolo finto.
fn sim_controls(ui: &mut Ui, t: &Tokens, out: &mut Actions) {
    sim_panel(ui, t, crate::calib_ui::SIM_VEHICLE, |ui| {
        ui.spacing_mut().item_spacing.y = 8.0;
        if action_button(ui, t, "Fai ruotare il veicolo finto", None, false, None) {
            out.sim
                .push(SimAction::Motion(SimMotion::Tumble { speed: 1.0 }));
        }
        if action_button(ui, t, "Rotazione veloce ×10", None, false, None) {
            out.sim
                .push(SimAction::Motion(SimMotion::Tumble { speed: 10.0 }));
        }
        if action_button(ui, t, "Fermalo", None, false, None) {
            out.sim.push(SimAction::Motion(SimMotion::default()));
        }
        if action_button(
            ui,
            t,
            "Fai fallire la prossima (residui alti)",
            None,
            false,
            None,
        ) {
            out.sim.push(SimAction::FailNext);
        }
    });
}
