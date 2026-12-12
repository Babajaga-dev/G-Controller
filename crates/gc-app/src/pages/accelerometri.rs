//! La calibrazione guidata degli accelerometri (pezzo 2 del profilo): le sei
//! pose. La pagina dice quale posa prendere, mostra dal vivo se il drone è in
//! quella posa e fermo, e manda la conferma solo quando lo è. Ogni comando passa
//! dal worker (`Command::Calib`), che rifà i controlli al momento dell'invio.
//! Dopo la riuscita e il riavvio, la verifica (`verify`).

mod conditions;
mod guide;
mod imu_panel;
mod level;
mod stage;
mod verify;

use std::time::{Duration, Instant};

use eframe::egui::{self, Id, Key, Modal, Modifiers, RichText, ScrollArea, Ui};
use gc_core::calc::pose::{AccelPose, ThermalTrend};
use gc_core::calib::accel::{
    AccelOutcome, AccelPhase, AccelRequest, AccelView, InterruptCause, ACK_WAIT,
};
use gc_core::calib::firmware::{END_TEXTS, PREARM_PREFIX};
use gc_core::calib::{CalError, CalRequest, Flow, RebootTrack, Refusal};
use gc_core::checks::PieceStatus;
use gc_core::link::{Command, Gcs, LinkState, Shared};
use gc_core::params::meta::MetaDb;
use gc_core::params::Download;
use gc_core::sim::{FakeVehicle, SimMotion};
use gc_core::vehicle::{Attitude, Imu, StatusText};
use mavlink::dialects::ardupilotmega::MavResult;

use super::{Page, PageCx, PollCx};
use crate::app::WindowGuard;
use crate::calib_ui::{
    action_button, advice_unmet, blocked_by, body_panel, cal_layout, chip_line, conditions_panel,
    guarded_block, guarded_reboot, messages_panel, need, need_header, pressed_key, props_switch,
    reboot_button, reboot_state, refusal_line, session_texts, sim_panel, text, BoardState,
    CalLayout, Need, ParamCopy, TagKind, ACCEL_TRIGGERS, ADVICE, NEED_REBOOT, REQUIRES_REBOOT,
};
use crate::conn::DISCONNECT;
use crate::fmt::{mav_result, num};
use crate::theme::{Face, Tokens};
use crate::widgets::ShowSettled;
use crate::widgets::{Icon, PANEL_GAP};
use conditions::{accel_conditions, THERMAL_COST};
use level::{Asked, Level};
use stage::{confirm_block, pose_panel, pose_strip, requested, PoseStep};
use verify::Redo;

/// Il pulsante che avvia le sei pose.
const START: &str = "Avvia calibrazione accelerometri";
/// Il riavvio: sull'esito riuscito, quando la scheda lo chiede e nella finestra
/// dell'annullamento.
const CONTINUE: &str = "Continua la calibrazione";
const CANCEL_TEXT: &str =
    "Annulla vuol dire riavviare la FC: la calibrazione si interrompe e niente viene salvato";
const STILL_TEXT: &str = "Non muovere il drone: la scheda calibra i giroscopi";
/// Durante i giroscopi la scheda manda heartbeat, parametri, ACK e testi (fra
/// cui «Initialising ArduPilot» ogni 5 s), non la telemetria
/// (`GCS_MAVLINK::should_send_message_in_delay_callback`): i dati delle IMU
/// non arrivano, e la pagina non mostra valori vecchi come se fossero vivi.
const NO_IMU_DURING_GYROS: &str =
    "Durante la calibrazione dei giroscopi la scheda non manda i dati delle IMU";
const SUCCESS: &str = "Calibrazione riuscita (dalla scheda)";
const FAILED: &str = "Calibrazione fallita (dalla scheda)";
const RETRY: &str = "Riprova";
/// Il titolo dei pannelli degli esiti.
const OUTCOME: &str = "Esito";
/// La larghezza della finestra dell'annullamento.
const DIALOG_WIDTH: f32 = 420.0;
/// Lo spazio che la finestra dell'annullamento lascia libero sopra e sotto.
const DIALOG_OUTSIDE: f32 = 16.0;
/// Il riavvio della scheda finta senza il comando di G-Controller.
const SIM_RESTART: &str = "Riavvia la scheda finta, come togliendo l'alimentazione";
/// Quanto il comando del veicolo finto fa cadere il collegamento.
const SIM_DROP: Duration = Duration::from_secs(8);
/// Un gruppo di PreArm sono i testi entro 5 s dal più recente, e un gruppo
/// nuovo prende il posto del vecchio solo quando è completo, 5 s dopo il suo
/// primo testo (scelta della procedura). Il fatto: la scheda manda tutti i
/// PreArm di un giro insieme, un giro ogni 30 s (`PREARM_DISPLAY_PERIOD` in
/// `AP_Arming::update`, master 4.8.0-dev); la scelta: 5 s bastano a un giro e
/// stanno ben dentro i 30 s.
const PREARM_BATCH: Duration = Duration::from_secs(5);
/// Il messaggio di esito si cerca entro 2 s dalla fine della sessione, prima o
/// dopo (scelta della procedura). Il fatto: la scheda manda il testo
/// (`AP_AccelCal::success` / `fail`) un passo di `AP_AccelCal::update` (10 Hz)
/// prima della prima fine ripetuta, che parte a circa 1,1 s dall'ultima
/// richiesta; il testo passa da una coda e può arrivare anche dopo la fine.
const END_TEXT_GRACE: Duration = Duration::from_secs(2);
/// Quando la scheda non ha mandato nessun messaggio di esito.
const NO_END_TEXT: &str = "Nessun messaggio di esito ricevuto dalla scheda";
/// La riuscita dopo un riavvio della scheda che la pagina non ha mandato
/// (riconosciuto dal worker).
const RESTARTED: &str = "La scheda si è riavviata dopo la riuscita: i valori nuovi sono in uso.";
/// Il pannello del riavvio quando la scheda lo chiede nei PreArm.
const BOARD_ASKS: &str = "La scheda chiede il riavvio per usare la calibrazione";
/// Il pannello del riavvio quando lo dice solo la riuscita (la scheda non l'ha
/// ancora chiesto).
const AFTER_SUCCESS: &str = "Il riavvio serve dopo una calibrazione riuscita";
const SUCCESS_REBOOT: &str =
    "Le sei pose sono riuscite: i valori nuovi valgono dopo un riavvio della FC.";
/// Sulla riuscita, quando un PreArm attuale della scheda chiede il riavvio.
const BOARD_ASKS_LINE: &str =
    "La scheda chiede un riavvio (PreArm: Accels calibrated requires reboot)";

/// Le copie del frame di `Shared` che servono alla pagina. I valori della scheda
/// ci sono solo a collegamento `Connected`: altrimenti sono ignoti, non vecchi.
/// `end_text`, `prearm`, `board_asks_reboot` e `reboot_needed` li calcola la
/// funzione `complete` della pagina, con gli istanti monotoni in cui il worker
/// ha ricevuto i testi.
#[derive(Debug, Clone, Default)]
pub struct AccelSnapshot {
    /// Lo stato della scheda delle condizioni comuni (collegamento,
    /// identità, heartbeat, disarmo, scritture, eliche, joypad): una sola
    /// lettura, `BoardState::read`, per tutte le pagine delle calibrazioni.
    pub board: BoardState,
    /// Frequenza misurata di RAW_IMU e SCALED_IMU2.
    pub imu_hz: [Option<f32>; 2],
    /// L'ultimo campione di RAW_IMU e SCALED_IMU2.
    pub imu: [Option<Imu>; 2],
    /// `AHRS_ORIENTATION` letto e non in dubbio (`ParamStore::settled`).
    pub ahrs_orientation: Option<f32>,
    /// `INS_TRIM_OPTION` letto e non in dubbio.
    pub ins_trim_option: Option<f32>,
    /// La bussola o la prova dei motori hanno una procedura in corso (anche
    /// il rapporto della bussola che aspetta): bloccano gli avvii della pagina
    /// come una delle nostre, come fa il worker.
    pub other_busy: Option<Flow>,
    pub accel: AccelView,
    pub reboot: RebootTrack,
    /// Gli STATUSTEXT arrivati dall'inizio della procedura, da mostrare.
    pub texts: Vec<StatusText>,
    /// Tutti gli STATUSTEXT tenuti dal worker, per il messaggio di esito e i
    /// PreArm.
    pub board_texts: Vec<StatusText>,
    /// L'istante monotono da cui i testi della scheda sono attuali
    /// (`Vehicle::current_since`): dopo `Lost`, una riapertura del TCP o una
    /// ripresa corta non ancora riconfermata, quelli di prima non sono
    /// richieste attuali della scheda (può essere ripartita senza che si sia
    /// visto).
    pub texts_current_since: Option<Instant>,
    /// Il controllo pre-volo della scheda (`Vehicle::prearm_ok`).
    pub prearm_ok: Option<bool>,
    /// Il messaggio di esito della scheda alla fine della sessione.
    pub end_text: Option<String>,
    /// Gli ultimi rifiuti del worker, dal più vecchio.
    pub refusals: Vec<Refusal>,
    /// I PreArm attuali della scheda (l'ultimo gruppo completo).
    pub prearm: Vec<String>,
    /// La scheda chiede il riavvio nei PreArm attuali.
    pub board_asks_reboot: bool,
    /// Serve il riavvio, a collegamento vivo: la scheda lo chiede, o le sei pose
    /// sono riuscite in questo collegamento e da allora non è partito nessun
    /// riavvio né la scheda si è riavviata.
    pub reboot_needed: bool,
    /// I parametri che la verifica legge, con i loro dubbi (solo a
    /// collegamento `Connected`).
    pub params: ParamCopy,
    /// Lo stato dello scaricamento dei parametri; `None` senza collegamento.
    pub download: Option<Download>,
    /// L'ultimo ATTITUDE non scaduto, solo a collegamento `Connected`.
    pub attitude: Option<Attitude>,
    /// L'ultimo orologio della scheda di questo avvio con il suo arrivo
    /// (`Vehicle::board_clock`), solo a collegamento `Connected`: prova il
    /// riavvio per la verifica (`verify::boot`).
    pub board_clock: Option<(u64, Instant)>,
}

impl AccelSnapshot {
    pub fn read(s: &Shared) -> AccelSnapshot {
        let board = BoardState::read(s);
        let connected = board.connected;
        let rate = |name| s.link.rate_by_msg.get(name).copied().filter(|_| connected);
        let texts: Vec<StatusText> = s.calib.accel.started_at.map_or_else(Vec::new, |since| {
            session_texts(&s.vehicle.texts, since)
                .into_iter()
                .cloned()
                .collect()
        });
        AccelSnapshot {
            board,
            imu_hz: [rate("RAW_IMU"), rate("SCALED_IMU2")],
            imu: if connected { s.vehicle.imu } else { [None; 2] },
            ahrs_orientation: s.params.settled("AHRS_ORIENTATION").filter(|_| connected),
            ins_trim_option: s.params.settled("INS_TRIM_OPTION").filter(|_| connected),
            other_busy: s.calib.mag.phase.flow().or(s.calib.motors.busy()),
            accel: s.calib.accel.clone(),
            reboot: s.calib.reboot.clone(),
            texts,
            board_texts: s.vehicle.texts.iter().cloned().collect(),
            texts_current_since: s.vehicle.current_since(),
            prearm_ok: s.vehicle.prearm_ok().filter(|_| connected),
            refusals: s.calib.refusals.iter().cloned().collect(),
            params: if connected {
                ParamCopy::read(&s.params)
            } else {
                ParamCopy::default()
            },
            download: connected.then(|| s.params.state().clone()),
            attitude: s.vehicle.attitude.filter(|_| connected),
            board_clock: s.vehicle.board_clock().filter(|_| connected),
            ..AccelSnapshot::default()
        }
    }
}

/// I PreArm attuali fra quelli visti (`(istante, testo)`, dal più vecchio):
/// l'ultimo gruppo, o quello prima finché l'ultimo non è completo a `now`.
fn prearm_batch(seen: &[(Instant, String)], now: Instant) -> Vec<String> {
    let group = |newest: Instant| -> (Instant, Vec<String>) {
        let mut start = newest;
        let mut texts = Vec::new();
        for (at, text) in seen
            .iter()
            .filter(|(at, _)| *at <= newest && *at + PREARM_BATCH >= newest)
        {
            start = start.min(*at);
            if !texts.contains(text) {
                texts.push(text.clone());
            }
        }
        (start, texts)
    };
    let Some(newest) = seen.iter().map(|(at, _)| *at).max() else {
        return Vec::new();
    };
    let (start, texts) = group(newest);
    if now.saturating_duration_since(start) >= PREARM_BATCH {
        return texts;
    }
    // Il gruppo nuovo è ancora in arrivo: vale quello prima, se c'è.
    match seen
        .iter()
        .map(|(at, _)| *at)
        .filter(|at| *at < start)
        .max()
    {
        Some(previous) => group(previous).1,
        None => texts,
    }
}

/// Che cosa mostra la colonna principale, dalla fase pubblicata dal worker.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Stage {
    /// "Prima di cominciare": condizioni e avvio. Anche dopo il livello o i
    /// giroscopi, e mentre una di quelle procedure è in corso.
    Conditions,
    /// "Fermo": avvio mandato, la scheda calibra i giroscopi fino all'ACK.
    Still {
        since: Instant,
    },
    /// ACK arrivato, la scheda non ha ancora chiesto la prima posa.
    WaitingFirstPose,
    /// La scheda chiede una posa.
    Pose(PoseStep),
    Success,
    Failed,
    Interrupted(InterruptCause),
    Refused(MavResult),
    NoAck,
}

impl Stage {
    /// Una sessione delle sei pose in corso: l'annullamento ha senso.
    fn in_session(self) -> bool {
        matches!(
            self,
            Stage::Still { .. } | Stage::WaitingFirstPose | Stage::Pose(_)
        )
    }
}

pub fn stage(view: &AccelView) -> Stage {
    match view.phase {
        AccelPhase::Idle | AccelPhase::Level { .. } | AccelPhase::Gyro { .. } => Stage::Conditions,
        AccelPhase::Starting { since } => Stage::Still { since },
        AccelPhase::WaitingFirstPose => Stage::WaitingFirstPose,
        AccelPhase::Pose {
            pose,
            echoed_at,
            sampling,
        } => Stage::Pose(PoseStep {
            pose,
            echoed: echoed_at.is_some(),
            sampling,
            guide_here: false,
        }),
        AccelPhase::Finished(outcome) => match outcome {
            AccelOutcome::Success => Stage::Success,
            AccelOutcome::Failed => Stage::Failed,
            AccelOutcome::Interrupted(cause) => Stage::Interrupted(cause),
            AccelOutcome::Refused(result) => Stage::Refused(result),
            AccelOutcome::NoAck => Stage::NoAck,
            AccelOutcome::Level { .. } | AccelOutcome::Gyro(_) => Stage::Conditions,
        },
    }
}

/// Un numero per fase e posa richiesta: quando cambia, i rifiuti di prima non
/// valgono più per quello che si vede.
fn phase_key(view: &AccelView) -> (u8, Option<AccelPose>) {
    let n = match view.phase {
        AccelPhase::Idle => 0,
        AccelPhase::Starting { .. } => 1,
        AccelPhase::WaitingFirstPose => 2,
        AccelPhase::Pose { .. } => 3,
        AccelPhase::Level { .. } => 4,
        AccelPhase::Gyro { .. } => 5,
        AccelPhase::Finished(_) => 6,
    };
    (n, requested(view))
}

/// Il riavvio mandato dopo la fine della sessione.
fn reboot_after_end(s: &AccelSnapshot) -> bool {
    matches!(
        (s.reboot.sent_at, s.accel.finished_at),
        (Some(sent), Some(end)) if sent >= end
    )
}

/// Completa la copia con quello che dipende dai testi della scheda: il
/// messaggio di esito, i PreArm attuali e se serve il riavvio. Tutto
/// sull'orologio monotono del worker (`StatusText::arrived`, `finished_at`,
/// `restarted_at`, `RebootTrack::sent_at`): una finestra non ridisegnata non
/// cambia niente. La riuscita che aspetta il riavvio la tiene il worker
/// (`AccelView::success_needs_reboot`): la pagina non ne ha una memoria sua.
pub fn complete(s: &mut AccelSnapshot, now: Instant) {
    s.end_text = s.accel.finished_at.and_then(|end| {
        s.board_texts
            .iter()
            .filter(|m| END_TEXTS.contains(&m.text.trim()))
            .filter(|m| {
                let d = if m.arrived >= end {
                    m.arrived - end
                } else {
                    end - m.arrived
                };
                d <= END_TEXT_GRACE
            })
            .max_by_key(|m| m.arrived)
            .map(|m| m.text.clone())
    });
    // Valgono solo i PreArm attuali e di questa accensione: ricevuti dal più
    // tardo fra `restarted_at` (il primo segno del nuovo avvio dato
    // dall'orologio della scheda) e `texts_current_since` (la regola dei testi
    // attuali del veicolo: dopo `Lost` o una riapertura la scheda può essere
    // ripartita senza che si sia visto) e, con una riuscita che aspetta il
    // riavvio, quelli arrivati dopo di lei; dopo un riavvio mandato le
    // richieste di riavvio di prima non contano.
    let success = s.accel.success_needs_reboot;
    let restarted = s.accel.restarted_at.max(s.texts_current_since);
    let prearm: Vec<(Instant, String)> = if !s.board.connected || s.prearm_ok == Some(true) {
        Vec::new()
    } else {
        s.board_texts
            .iter()
            .filter(|m| m.text.starts_with(PREARM_PREFIX))
            .filter(|m| restarted.is_none_or(|r| m.arrived >= r))
            .filter(|m| success.is_none_or(|ok| m.arrived > ok))
            .filter(|m| {
                !(m.text.contains(REQUIRES_REBOOT)
                    && s.reboot.sent_at.is_some_and(|r| m.arrived <= r))
            })
            .map(|m| (m.arrived, m.text.clone()))
            .collect()
    };
    s.prearm = prearm_batch(&prearm, now);
    s.board_asks_reboot = s.prearm.iter().any(|t| t.contains(REQUIRES_REBOOT));
    let reboot_since = success.is_some_and(|ok| s.reboot.sent_at.is_some_and(|r| r >= ok));
    s.reboot_needed =
        s.board.connected && (s.board_asks_reboot || (success.is_some() && !reboot_since));
}

/// La pastiglia "Serve davvero?" della pagina: dai PreArm attuali e dallo stato
/// del pezzo, ma "Serve il riavvio" (salvo una calibrazione chiesta dalla scheda)
/// quando serve il riavvio, e sulla riuscita dal momento della riuscita finché il
/// riavvio mandato dopo non è tornato o la scheda non si è riavviata da sé.
/// Senza collegamento "—": niente della scheda si sa.
pub fn page_need(s: &AccelSnapshot, piece: Option<PieceStatus>) -> Need {
    if !s.board.connected {
        return Need::Unknown;
    }
    let prearm: Vec<&str> = s.prearm.iter().map(String::as_str).collect();
    let n = need(&prearm, ACCEL_TRIGGERS, piece);
    let on_success = s.accel.success_needs_reboot.is_some()
        && stage(&s.accel) == Stage::Success
        && !(reboot_after_end(s) && s.reboot.back);
    if n != Need::Mandatory && (s.reboot_needed || on_success) {
        Need::Reboot
    } else {
        n
    }
}

/// Una sessione delle sei pose è viva ma il collegamento no: l'unica uscita è
/// "Scollega", e la pagina lo dice.
pub fn link_lost_mid_session(s: &AccelSnapshot) -> bool {
    !s.board.connected && s.accel.phase.flow() == Some(Flow::Accel)
}

/// Lo stato da cui dipende un tasto di conferma, letto all'inizio del giro,
/// prima che i controlli disegnati prendano i tasti.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct KeyGuard {
    pub modifiers: Modifiers,
    /// Un controllo ha il fuoco della tastiera.
    pub focused: bool,
    /// Un campo di testo vuole la tastiera.
    pub text_input: bool,
    /// La finestra dell'annullamento è aperta.
    pub dialog: bool,
    /// "Conferma posizione" si può premere.
    pub enabled: bool,
}

/// Invio e barra spaziatrice confermano la posa (le mani del pilota sono sul
/// drone; la scheda stessa dice "press any key"), solo con il pulsante acceso,
/// senza modificatori, senza un controllo con il fuoco o un campo di testo, a
/// finestra chiusa. `key` è la prima pressione nuova del giro (`pressed_key`:
/// mai una ripetizione).
pub fn key_confirms(key: Option<Key>, g: KeyGuard) -> bool {
    matches!(key, Some(Key::Enter | Key::Space))
        && g.modifiers.is_none()
        && !g.focused
        && !g.text_input
        && !g.dialog
        && g.enabled
}

/// Un comando per il veicolo finto (solo con `--sim`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum SimAction {
    Motion(SimMotion),
    FailNext,
    DropLink,
    /// Il riavvio della scheda finta come a togliere l'alimentazione: non lo
    /// manda G-Controller, il worker lo riconosce dall'orologio della scheda.
    Restart,
}

/// Il veicolo finto fermo nella posa `pose` inclinato di 20°: rollio in più
/// nelle pose dove il rollio sposta la gravità, beccheggio verso il piano in
/// quelle di muso (a ±90° di beccheggio il rollio non cambia la gravità).
pub fn tilted(pose: AccelPose) -> SimMotion {
    let (roll, pitch) = pose.attitude_rad();
    let (roll, pitch) = (f64::from(roll).to_degrees(), f64::from(pitch).to_degrees());
    let (roll, pitch) = match pose {
        AccelPose::NoseDown => (roll, pitch + 20.0),
        AccelPose::NoseUp => (roll, pitch - 20.0),
        _ => (roll + 20.0, pitch),
    };
    SimMotion::Still {
        roll_deg: roll,
        pitch_deg: pitch,
        yaw_deg: 0.0,
    }
}

/// Quello che un disegno della pagina chiede: richieste al worker, la finestra
/// dell'annullamento da aprire o chiudere, comandi al veicolo finto.
#[derive(Debug, Default)]
pub struct Actions {
    pub requests: Vec<CalRequest>,
    /// Il livello o i giroscopi avviati in questo giro: i rifiuti da lì in poi
    /// sono suoi.
    pub asked: Option<Asked>,
    pub open_cancel: bool,
    /// Chiusa con "Continua la calibrazione", Esc o un clic fuori.
    pub close_cancel: bool,
    /// Chiusa perché è partito il riavvio.
    pub rebooted: bool,
    pub sim: Vec<SimAction>,
    /// «Rifai le sei pose» (`Some(true)`) o «Smetti» (`Some(false)`): niente
    /// alla scheda.
    pub redo: Option<bool>,
    /// «Rileggi i parametri» della verifica (`Command::RequestParams`).
    pub reread: bool,
}

/// Quello che la pagina disegna in un giro, già letto.
pub struct Inputs<'a> {
    pub snap: &'a AccelSnapshot,
    pub recommended_orientation: Option<f32>,
    pub need: Need,
    pub sim: bool,
    pub now: Instant,
    /// L'altezza della parte visibile della pagina: il disegno della posa si
    /// accorcia perché istruzione, riga di supporto e pulsante stiano in vista.
    pub viewport_h: f32,
    /// I metadati dei parametri, per gli intervalli della verifica.
    pub meta: &'a MetaDb,
}

pub struct Accelerometri {
    /// L'andamento della temperatura delle due IMU, alimentato in `poll`, cioè a
    /// ogni giro dell'interfaccia: se la finestra non si ridisegna per più di 5 s
    /// la storia riparte e il minuto ricomincia (prudente). `poll` gira per
    /// ogni pagina, aperta o no (`app.rs`, il giro delle pagine).
    thermal: [ThermalTrend; 2],
    /// L'ultimo `restart_epoch` visto: quando cambia l'andamento riparte.
    epoch: Option<u32>,
    /// L'ultima richiesta mandata da questa pagina: i rifiuti da lì in poi sono
    /// suoi, finché la fase o la posa non cambiano.
    since: Option<Instant>,
    /// La fase e la posa dell'ultimo disegno.
    phase: Option<(u8, Option<AccelPose>)>,
    cancel_open: bool,
    /// La conferma automatica era accesa all'apertura della finestra
    /// dell'annullamento: è sospesa e torna alla chiusura.
    resume_auto: bool,
    /// Le sei pose rifatte della verifica, alimentate in `poll`.
    redo: Redo,
    /// Il movimento del drone e la procedura in corso per il livello e i
    /// giroscopi, alimentati in `poll`.
    level: Level,
}

impl Accelerometri {
    pub fn new() -> Self {
        Accelerometri {
            thermal: [ThermalTrend::new(), ThermalTrend::new()],
            epoch: None,
            since: None,
            phase: None,
            cancel_open: false,
            resume_auto: false,
            redo: Redo::default(),
            level: Level::default(),
        }
    }

    /// Le temperature delle due IMU (solo a collegamento vivo) nell'andamento
    /// e i campioni nelle pose rifatte; a un riavvio riconosciuto dal worker
    /// (`restart_epoch` cambiato) la storia riparte e le pose rifatte si
    /// fermano.
    fn feed(&mut self, epoch: u32, imu: Option<[Option<Imu>; 2]>) {
        if self.epoch != Some(epoch) {
            self.thermal = [ThermalTrend::new(), ThermalTrend::new()];
            self.epoch = Some(epoch);
            self.redo.stop();
            self.level.reset();
        }
        for (trend, m) in self.thermal.iter_mut().zip(imu.unwrap_or([None; 2])) {
            if let Some((at, c)) = m.and_then(|m| m.temp_c.map(|c| (m.at_ms, c))) {
                trend.push(at, c);
            }
        }
        self.redo.feed(imu);
        self.level.feed(imu);
    }

    /// L'ultimo rifiuto del worker per questa pagina.
    fn refusal_entry<'a>(&self, s: &'a AccelSnapshot) -> Option<&'a Refusal> {
        let since = self.since?;
        s.refusals.iter().rev().find(|r| r.at >= since)
    }

    /// L'ultimo rifiuto a una richiesta delle sei pose.
    fn refusal<'a>(&self, s: &'a AccelSnapshot) -> Option<&'a CalError> {
        self.refusal_entry(s)
            .filter(|_| self.level.asked == Asked::Accel)
            .map(|r| &r.error)
    }

    /// Disegna la pagina; `gcs` serve alla casella delle eliche, che manda da
    /// sola.
    fn draw(&mut self, ui: &mut Ui, t: &Tokens, inp: &Inputs, gcs: &Gcs) -> Actions {
        // Prima di ogni controllo: il fuoco e i modificatori di questo giro.
        let (focused, text_input) = (
            ui.ctx().memory(|m| m.focused().is_some()),
            ui.ctx().text_edit_focused(),
        );
        // I modificatori del giro e quelli portati dagli eventi dei tasti.
        let modifiers = ui.input(|i| {
            i.events.iter().fold(i.modifiers, |m, e| match e {
                egui::Event::Key { modifiers, .. } => m | *modifiers,
                _ => m,
            })
        });
        let fold = ui.max_rect().top() + inp.viewport_h;
        let mut out = Actions::default();
        let s = inp.snap;
        let now_stage = stage(&s.accel);
        // Cambiate fase o posa, i rifiuti di prima non dicono più niente.
        let key = phase_key(&s.accel);
        if self.phase != Some(key) {
            self.phase = Some(key);
            self.since = None;
        }
        // Finita la sessione, la finestra dell'annullamento non serve più.
        if self.cancel_open && !now_stage.in_session() {
            self.close_dialog(&mut out, s.accel.auto_confirm);
        }
        self.level.see(&s.accel.phase);
        let refusal = self.refusal(s);
        let level_refusal = self
            .refusal_entry(s)
            .filter(|_| self.level.asked != Asked::Accel);
        ui.spacing_mut().item_spacing.y = PANEL_GAP;
        need_header(ui, t, inp.need);
        pose_strip(ui, t, &s.accel);
        let layout = cal_layout(ui.available_width());
        // Nella finestra stretta la colonna di supporto sta sotto: durante la
        // posa la posa in 3D prende il posto della scena, in vista.
        let guide_in_stage = layout == CalLayout::Stacked && matches!(now_stage, Stage::Pose(_));
        let main = |ui: &mut Ui, out: &mut Actions| {
            let column = Column {
                guide_in_stage,
                t,
                inp,
                thermal: &self.thermal,
                fold,
                refusal,
                level: &self.level,
                level_refusal,
                gcs,
                redo: &self.redo,
            };
            main_column(ui, &column, out);
        };
        let side = |ui: &mut Ui, out: &mut Actions| {
            if !guide_in_stage {
                guide::guide_panel(ui, t, s);
            }
            imu_panel::imu_panel(ui, t, s);
            let texts: Vec<&StatusText> = s.texts.iter().collect();
            messages_panel(ui, t, &texts);
            if inp.sim {
                sim_controls(ui, t, s, out);
            }
        };
        match layout {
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
        if out.open_cancel && !self.cancel_open {
            self.cancel_open = true;
            // La conferma automatica si sospende mentre si decide.
            if s.accel.auto_confirm {
                self.resume_auto = true;
                out.requests
                    .push(CalRequest::Accel(AccelRequest::SetAutoConfirm(false)));
            }
        }
        if self.cancel_open {
            cancel_dialog(ui, t, s, gcs, &mut out);
            if out.rebooted {
                self.cancel_open = false;
                self.resume_auto = false;
            } else if out.close_cancel {
                self.close_dialog(&mut out, s.accel.auto_confirm);
            }
        }
        if let Stage::Pose(step) = now_stage {
            let guard = KeyGuard {
                modifiers,
                focused,
                text_input,
                dialog: self.cancel_open,
                enabled: confirm_block(s, step.echoed).is_none(),
            };
            if key_confirms(pressed_key(ui.ctx()), guard) && out.requests.is_empty() {
                out.requests
                    .push(CalRequest::Accel(AccelRequest::Confirm(step.pose)));
            }
        }
        out
    }

    /// Chiude la finestra dell'annullamento e rimette la conferma automatica se
    /// era stata sospesa (e non è stata riaccesa nel frattempo).
    fn close_dialog(&mut self, out: &mut Actions, auto_now: bool) {
        self.cancel_open = false;
        if std::mem::take(&mut self.resume_auto) && !auto_now {
            out.requests
                .push(CalRequest::Accel(AccelRequest::SetAutoConfirm(true)));
        }
    }
}

impl Default for Accelerometri {
    fn default() -> Self {
        Self::new()
    }
}

impl Page for Accelerometri {
    fn id(&self) -> &'static str {
        "accel"
    }

    fn title(&self) -> &'static str {
        "Accelerometri"
    }

    fn poll(&mut self, cx: &PollCx) {
        let (epoch, imu, phase) = cx.gcs.read(|s| {
            let connected = s.link.state == LinkState::Connected;
            (
                s.calib.accel.restart_epoch,
                connected.then_some(s.vehicle.imu),
                s.calib.accel.phase,
            )
        });
        self.feed(epoch, imu);
        self.level.see(&phase);
    }

    fn ui(&mut self, ui: &mut Ui, cx: &mut PageCx) {
        let mut snap = cx.gcs.read(AccelSnapshot::read);
        let now = cx.now;
        complete(&mut snap, now);
        let piece = cx
            .pieces
            .and_then(|p| p.iter().find(|r| r.id == self.id()))
            .map(|r| r.status);
        let inp = Inputs {
            snap: &snap,
            recommended_orientation: cx
                .profile
                .recommended_for("AHRS_ORIENTATION")
                .map(|r| r.value),
            need: page_need(&snap, piece),
            sim: cx.sim.is_some(),
            now,
            viewport_h: ui.available_height(),
            meta: cx.meta,
        };
        let gcs = cx.gcs;
        let t = cx.tokens;
        let out = ScrollArea::vertical()
            .auto_shrink([false, false])
            .show_settled(ui, |ui| self.draw(ui, t, &inp, gcs))
            .inner;
        match out.redo {
            Some(true) => self.redo.start(),
            Some(false) => self.redo.stop(),
            None => {}
        }
        if out.reread {
            gcs.send(Command::RequestParams);
        }
        if level::asks(&out.requests) {
            self.since = Some(now);
            self.level.asked = out.asked.unwrap_or(Asked::Accel);
        }
        for r in out.requests {
            gcs.send(Command::Calib(r));
        }
        if let Some(sim) = cx.sim {
            for a in out.sim {
                apply_sim(sim, a);
            }
        }
    }

    /// Uscendo, la conferma automatica si spegne: vale solo finché la pagina
    /// è a schermo; anche le pose rifatte si fermano. Il ritiro delle eliche lo
    /// aggiunge il guscio.
    fn on_leave(&mut self, _gcs: &Gcs) -> Vec<Command> {
        self.cancel_open = false;
        self.resume_auto = false;
        self.redo.stop();
        vec![Command::Calib(CalRequest::Accel(
            AccelRequest::SetAutoConfirm(false),
        ))]
    }
}

fn apply_sim(sim: &FakeVehicle, a: SimAction) {
    match a {
        SimAction::Motion(m) => sim.set_motion(m),
        SimAction::FailNext => sim.fail_next_accel_cal(),
        SimAction::DropLink => sim.drop_link(SIM_DROP),
        SimAction::Restart => sim.reboot_board(),
    }
}

/// Il testo del pannello "Collegamento perso", con il nome vero del pulsante.
fn link_lost_text() -> String {
    format!(
        "La scheda continua a chiedere la posa: quando il collegamento torna la pagina \
         riprende dal passo in corso. L'unica uscita è «{DISCONNECT}», nel pannello del \
         collegamento in basso a sinistra; dopo, la scheda va riavviata perché smetta di \
         chiedere la posa."
    )
}

/// La causa di un'interruzione senza il suo "Calibrazione interrotta: " iniziale,
/// che la pastiglia dice già.
fn interrupt_detail(cause: InterruptCause) -> String {
    let text = cause.text();
    let rest = text
        .strip_prefix("Calibrazione interrotta: ")
        .unwrap_or(text);
    let mut chars = rest.chars();
    chars.next().map_or_else(String::new, |c| {
        c.to_uppercase().chain(chars).collect::<String>()
    })
}

/// Quello che serve a disegnare la colonna principale.
struct Column<'a> {
    /// La posa in 3D sta nella zona di disegno della posa.
    guide_in_stage: bool,
    t: &'a Tokens,
    inp: &'a Inputs<'a>,
    thermal: &'a [ThermalTrend; 2],
    /// Il bordo basso della finestra nella pagina non scorsa.
    fold: f32,
    refusal: Option<&'a CalError>,
    level: &'a Level,
    /// Il rifiuto alla richiesta del livello o dei giroscopi.
    level_refusal: Option<&'a Refusal>,
    gcs: &'a Gcs,
    redo: &'a Redo,
}

/// La scheda è tornata dopo la riuscita, e non chiede un altro riavvio: il
/// riavvio mandato dopo la fine è tornato (`RebootTrack::back`), o la scheda si
/// è riavviata da sé (riconosciuto dal worker). Si apre la sezione della
/// verifica, che prima di leggere vuole il riavvio provato (`verify::boot`).
fn returned(s: &AccelSnapshot) -> bool {
    !s.reboot_needed && ((reboot_after_end(s) && s.reboot.back) || s.accel.restarted_after_success)
}

fn main_column(ui: &mut Ui, c: &Column, out: &mut Actions) {
    let Column {
        guide_in_stage,
        t,
        inp,
        thermal,
        fold,
        refusal,
        level,
        level_refusal,
        gcs,
        redo,
    } = *c;
    let s = inp.snap;
    if link_lost_mid_session(s) {
        body_panel(ui, t, "Collegamento perso", |ui| {
            chip_line(
                ui,
                t,
                (Icon::Alert, t.warn, "Attenzione"),
                "Calibrazione in corso senza collegamento",
            );
            text(ui, t, &link_lost_text(), false);
        });
    }
    let now_stage = stage(&s.accel);
    if let Some((word, line)) = level.ended(&now_stage) {
        outcome(ui, t, (Icon::Cross, t.bad, word), &line, None, refusal, out);
        return;
    }
    match now_stage {
        Stage::Conditions => {
            let lc = level::Cx {
                t,
                snap: s,
                recommended_orientation: inp.recommended_orientation,
                thermal,
                level,
                refusal: level_refusal,
                now: inp.now,
            };
            conditions_stage(ui, inp, refusal, gcs, &lc, out);
        }
        Stage::Still { since } => body_panel(ui, t, "Fermo", |ui| {
            text(ui, t, STILL_TEXT, true);
            text(ui, t, NO_IMU_DURING_GYROS, false);
            let elapsed = inp.now.saturating_duration_since(since).as_secs_f64();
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
            cancel_button(ui, t, refusal, out);
        }),
        Stage::WaitingFirstPose => body_panel(ui, t, "In attesa della prima posa", |ui| {
            text(
                ui,
                t,
                "La scheda ha accettato l'avvio: aspetto che chieda la prima posa",
                true,
            );
            cancel_button(ui, t, refusal, out);
        }),
        Stage::Pose(step) => {
            let step = PoseStep {
                guide_here: guide_in_stage,
                ..step
            };
            pose_panel(ui, t, s, step, fold, refusal, out);
        }
        Stage::Success => {
            success_panel(ui, t, s, refusal, gcs, out);
            if returned(s) {
                verify::verify_panel(ui, t, s, inp.meta, redo, gcs, out);
            }
        }
        Stage::Failed => {
            let board = s.end_text.as_ref().map_or_else(
                || NO_END_TEXT.to_string(),
                |t| format!("Messaggio della scheda alla fine: {t}"),
            );
            outcome(
                ui,
                t,
                (Icon::Cross, t.bad, "Fallita"),
                FAILED,
                Some(&board),
                refusal,
                out,
            );
        }
        Stage::Interrupted(cause) => outcome(
            ui,
            t,
            (Icon::Cross, t.bad, "Interrotta"),
            &interrupt_detail(cause),
            None,
            refusal,
            out,
        ),
        Stage::Refused(result) => outcome(
            ui,
            t,
            (Icon::Cross, t.bad, "Rifiutata"),
            &format!("La scheda ha rifiutato l'avvio: {}", mav_result(result)),
            None,
            refusal,
            out,
        ),
        Stage::NoAck => outcome(
            ui,
            t,
            (Icon::Cross, t.bad, "Senza risposta"),
            &format!(
                "La scheda non ha risposto all'avvio entro {} s ({})",
                ACK_WAIT.as_secs(),
                TagKind::Choice.text()
            ),
            None,
            refusal,
            out,
        ),
    }
}

/// L'esito riuscito: il riavvio si offre finché quello mandato dopo la fine
/// non è tornato, o finché la scheda non si è riavviata da sé.
fn success_panel(
    ui: &mut Ui,
    t: &Tokens,
    s: &AccelSnapshot,
    refusal: Option<&CalError>,
    gcs: &Gcs,
    out: &mut Actions,
) {
    body_panel(ui, t, OUTCOME, |ui| {
        chip_line(ui, t, (Icon::Check, t.ok, "Riuscita"), SUCCESS);
        let after_end = reboot_after_end(s);
        if after_end && s.reboot.back && !s.reboot_needed {
            text(ui, t, "La scheda è tornata dopo il riavvio.", false);
        } else if s.accel.restarted_after_success && !s.reboot_needed {
            text(ui, t, RESTARTED, false);
        } else {
            text(
                ui,
                t,
                "I valori nuovi valgono dopo un riavvio della FC.",
                false,
            );
            if s.board_asks_reboot {
                text(ui, t, BOARD_ASKS_LINE, false);
            }
            if !after_end || s.reboot_needed {
                reboot_block(ui, t, s, gcs, true, out, RebootAt::Panel("esito"));
            }
            if let Some(line) = reboot_state(&s.reboot).filter(|_| after_end) {
                text(ui, t, line, false);
            }
        }
        if action_button(ui, t, "Nuova calibrazione", None, false, None) {
            out.requests.push(CalRequest::Accel(AccelRequest::Clear));
        }
        refusal_line(ui, t, refusal);
    });
}

/// Un esito con "Riprova", che rimette la pagina sulle condizioni.
fn outcome(
    ui: &mut Ui,
    t: &Tokens,
    look: (Icon, egui::Color32, &str),
    line: &str,
    detail: Option<&str>,
    refusal: Option<&CalError>,
    out: &mut Actions,
) {
    body_panel(ui, t, OUTCOME, |ui| {
        chip_line(ui, t, look, line);
        if let Some(detail) = detail {
            text(ui, t, detail, false);
        }
        if action_button(ui, t, RETRY, Some(Icon::Restart), true, None) {
            out.requests.push(CalRequest::Accel(AccelRequest::Clear));
        }
        refusal_line(ui, t, refusal);
    });
}

/// Dove sta un «Riavvia la FC» della pagina, per la sua guardia dei clic.
#[derive(Clone, Copy)]
enum RebootAt {
    /// In una finestra, con la sua guardia (`app::window_guard`); `None` solo nelle
    /// prove del corpo della finestra, fuori dalla finestra.
    Window(Option<WindowGuard>),
    /// In un pannello della pagina, con la guardia del suo posto
    /// (`calib_ui::guarded_reboot`) sotto questa chiave.
    Panel(&'static str),
}

/// "Riavvia la FC" con le sue condizioni: con `with_props` la casella delle
/// eliche se non è confermata (sulla pagina ce n'è una sola alla volta), e il
/// pulsante spento con il motivo finché una manca; sempre con la guardia dei clic
/// di dove sta (`at`).
fn reboot_block(
    ui: &mut Ui,
    t: &Tokens,
    s: &AccelSnapshot,
    gcs: &Gcs,
    with_props: bool,
    out: &mut Actions,
    at: RebootAt,
) {
    let pressed = match at {
        RebootAt::Window(guard) => reboot_button(ui, t, gcs, &s.board, with_props, guard),
        RebootAt::Panel(key) => {
            let key = Id::NULL.with("accelerometri-riavvio").with(key);
            guarded_reboot(ui, t, gcs, &s.board, with_props, key)
        }
    };
    if pressed {
        out.requests.push(CalRequest::Reboot);
        out.rebooted = true;
    }
}

fn cancel_button(ui: &mut Ui, t: &Tokens, refusal: Option<&CalError>, out: &mut Actions) {
    if action_button(ui, t, stage::CANCEL, None, false, None) {
        out.open_cancel = true;
    }
    refusal_line(ui, t, refusal);
}

fn conditions_stage(
    ui: &mut Ui,
    inp: &Inputs,
    refusal: Option<&CalError>,
    gcs: &Gcs,
    lc: &level::Cx,
    out: &mut Actions,
) {
    let (t, thermal) = (lc.t, lc.thermal);
    let s = inp.snap;
    // Il livello o i giroscopi in corso: solo il "Fermo" fino all'ACK.
    if let Some(run) = level::running(&s.accel) {
        level::still_panel(ui, t, run, inp.now, s.board.connected);
        return;
    }
    if s.reboot_needed {
        body_panel(ui, t, "Riavvio della FC", |ui| {
            if s.board_asks_reboot {
                chip_line(ui, t, (Icon::Restart, t.warn, NEED_REBOOT), BOARD_ASKS);
                for line in s.prearm.iter().filter(|l| l.contains(REQUIRES_REBOOT)) {
                    text(ui, t, &format!("Dalla scheda: {line}"), false);
                }
            } else {
                chip_line(ui, t, (Icon::Restart, t.warn, NEED_REBOOT), AFTER_SUCCESS);
                text(ui, t, SUCCESS_REBOOT, false);
            }
            // L'unica casella delle eliche della pagina: qui, in vista, perché
            // il riavvio viene prima dell'avvio.
            let key = Id::NULL.with("accelerometri-riavvio").with("chiesto");
            let pressed = guarded_block(ui, t, key, |ui, guard| {
                props_switch(ui, t, gcs, s.board.props_removed, Some(guard));
                reboot_button(ui, t, gcs, &s.board, false, Some(guard))
            });
            if pressed {
                out.requests.push(CalRequest::Reboot);
                out.rebooted = true;
            }
        });
    } else if let Some(line) = reboot_state(&s.reboot).filter(|_| !s.reboot.back) {
        body_panel(ui, t, "Riavvio della FC", |ui| text(ui, t, line, false));
    }
    let rows = accel_conditions(s, inp.recommended_orientation, thermal);
    conditions_panel(ui, t, "Prima di cominciare", &rows);
    body_panel(ui, t, "Avvio", |ui| {
        if !s.reboot_needed {
            props_switch(ui, t, gcs, s.board.props_removed, None);
        }
        text(
            ui,
            t,
            "All'avvio la scheda calibra prima i giroscopi: tieni il drone fermo in piano.",
            false,
        );
        let busy = level::busy(s).map(|f| CalError::Busy(f).to_string());
        let block = busy.or_else(|| blocked_by(&rows));
        if action_button(ui, t, START, None, true, block.as_deref()) {
            out.requests.push(CalRequest::Accel(AccelRequest::Start));
        }
        if advice_unmet(&rows) {
            chip_line(ui, t, (Icon::Alert, t.warn, ADVICE), THERMAL_COST);
        }
        refusal_line(ui, t, refusal);
    });
    level::panel(ui, lc, out);
}

/// Il contenuto della finestra dell'annullamento.
/// Il corpo della finestra dell'annullamento; `guard` è la guardia della finestra
/// (`app::window_guard`), `None` fuori dalla finestra (le prove del corpo).
fn cancel_body(
    ui: &mut Ui,
    t: &Tokens,
    s: &AccelSnapshot,
    gcs: &Gcs,
    out: &mut Actions,
    guard: Option<WindowGuard>,
) {
    ui.spacing_mut().item_spacing.y = 10.0;
    ui.label(
        RichText::new("Annullare la calibrazione?")
            .font(Face::Semibold.font(15.5))
            .color(t.tx),
    );
    text(ui, t, CANCEL_TEXT, false);
    if s.accel.auto_confirm {
        text(
            ui,
            t,
            "La conferma automatica è sospesa finché la finestra è aperta.",
            false,
        );
    }
    reboot_block(ui, t, s, gcs, true, out, RebootAt::Window(guard));
    if action_button(ui, t, CONTINUE, None, false, None) {
        out.close_cancel = true;
    }
}

pub(crate) fn cancel_dialog(
    ui: &mut Ui,
    t: &Tokens,
    s: &AccelSnapshot,
    gcs: &Gcs,
    out: &mut Actions,
) {
    // Sotto il posto della fascia d'allarme (`dialog_room`): la finestra ci sta intera,
    // al suo centro, e quello che non ci sta scorre.
    let room = crate::app::dialog_room(ui.ctx());
    let width = DIALOG_WIDTH.min(room.width() - 48.0);
    let height = (room.height() - 2.0 * (DIALOG_OUTSIDE + 18.0 + 1.0)).max(0.0);
    // Pannello della pagina (fondo, filetto, angoli da 8 px) con il margine di
    // 18 px: il testo non tocca il bordo.
    let frame = egui::Frame::new()
        .fill(t.panel)
        .stroke(egui::Stroke::new(1.0, t.line2))
        .corner_radius(egui::CornerRadius::same(8))
        .inner_margin(egui::Margin::same(18));
    let id = Id::NULL.with("accel-cancel");
    // «Riavvia la FC» e le eliche spostati con la finestra sotto il puntatore hanno la
    // guardia della fascia.
    let guard = crate::app::window_guard(ui.ctx(), t, id);
    let center = room.center() - ui.ctx().content_rect().center();
    let modal = Modal::new(id)
        .area(
            Modal::default_area(id)
                .anchor(egui::Align2::CENTER_CENTER, center)
                .constrain_to(room),
        )
        .frame(frame);
    let response = modal.show(ui.ctx(), |ui| {
        ui.set_width(width);
        egui::ScrollArea::vertical()
            .id_salt("accel-cancel-window")
            .min_scrolled_height(height)
            .max_height(height)
            .show_settled(ui, |ui| {
                ui.set_width(width);
                cancel_body(ui, t, s, gcs, out, Some(guard));
            });
    });
    // Esc o un clic fuori: si continua, il caso sicuro.
    if response.should_close() {
        out.close_cancel = true;
    }
}

/// I comandi del veicolo finto.
fn sim_controls(ui: &mut Ui, t: &Tokens, s: &AccelSnapshot, out: &mut Actions) {
    sim_panel(ui, t, crate::calib_ui::SIM_VEHICLE, |ui| {
        ui.spacing_mut().item_spacing.y = 8.0;
        let pose = requested(&s.accel);
        let none = pose
            .is_none()
            .then_some("La scheda non chiede nessuna posa");
        if action_button(
            ui,
            t,
            "Metti il veicolo finto nella posa richiesta",
            None,
            false,
            none,
        ) {
            if let Some(p) = pose {
                out.sim.push(SimAction::Motion(SimMotion::pose(p)));
            }
        }
        if action_button(ui, t, "Inclinalo di 20°", None, false, none) {
            if let Some(p) = pose {
                out.sim.push(SimAction::Motion(tilted(p)));
            }
        }
        if action_button(ui, t, "Riportalo al banco", None, false, None) {
            out.sim.push(SimAction::Motion(SimMotion::default()));
        }
        if action_button(ui, t, "Fai fallire la prossima sessione", None, false, None) {
            out.sim.push(SimAction::FailNext);
        }
        let drop = format!("Fai cadere il collegamento per {} s", SIM_DROP.as_secs());
        if action_button(ui, t, &drop, None, false, None) {
            out.sim.push(SimAction::DropLink);
        }
        if action_button(ui, t, SIM_RESTART, None, false, None) {
            out.sim.push(SimAction::Restart);
        }
    });
}

#[cfg(test)]
mod tests {
    use eframe::egui::{
        epaint::PathStroke, pos2, vec2, Color32, Event, PointerButton, Pos2, RawInput, Rect, Shape,
        UiBuilder,
    };
    use gc_core::calc::pose::{ImuCheck, PoseVerdict};
    use gc_core::checks::PieceStatus;
    use gc_core::vehicle::{GapKind, LinkGap};

    use super::stage::tests::verdict;
    use super::stage::{CONFIRM, SAMPLING};
    use super::*;
    use crate::calib_ui::REBOOT;
    use crate::theme::{self, tokens, ThemeKind};
    use std::time::SystemTime;

    // ---- Dalla vista a quello che si mostra ----

    fn text_at(at: SystemTime, text: &str) -> StatusText {
        StatusText {
            at,
            first_at: at,
            count: 1,
            arrived: Instant::now(),
            board_ms: None,
            severity: 2,
            text: text.to_string(),
        }
    }

    #[test]
    fn the_snapshot_copies_board_values_only_when_connected() {
        let mut s = Shared::default();
        s.vehicle.armed = true;
        s.link.heartbeat_age = Some(Duration::from_millis(300));
        s.link.rate_by_msg.insert("RAW_IMU", 25.0);
        s.calib.props_removed = false;
        // Senza collegamento niente della scheda: ignoto, non vecchio.
        let snap = AccelSnapshot::read(&s);
        assert!(!snap.board.connected);
        assert_eq!(snap.board.armed, None);
        assert_eq!(snap.imu_hz, [None, None]);
        assert_eq!(snap.board.writes_open, None);
        s.link.state = LinkState::Connected;
        let snap = AccelSnapshot::read(&s);
        assert_eq!(snap.board.armed, Some(true));
        assert_eq!(snap.imu_hz, [Some(25.0), None]);
        assert_eq!(snap.board.writes_open, Some(false));
        // Senza heartbeat l'armamento non si sa.
        s.link.heartbeat_age = None;
        assert_eq!(AccelSnapshot::read(&s).board.armed, None);
        // I messaggi sono quelli dall'inizio della procedura.
        let t0 = SystemTime::now();
        s.vehicle
            .texts
            .push_back(text_at(t0 - Duration::from_secs(10), "prima"));
        s.vehicle
            .texts
            .push_back(text_at(t0 + Duration::from_secs(1), "dopo"));
        assert!(AccelSnapshot::read(&s).texts.is_empty());
        s.calib.accel.started_at = Some(t0);
        let texts = AccelSnapshot::read(&s).texts;
        assert_eq!(texts.len(), 1);
        assert_eq!(texts[0].text, "dopo");
        // Da quando i testi sono attuali lo dice il veicolo (`current_since`):
        // senza interruzioni da sempre, dopo un silenzio lungo dal ritorno.
        assert_eq!(AccelSnapshot::read(&s).texts_current_since, None);
        let back = Instant::now();
        s.vehicle.gaps.push_back(LinkGap {
            lost_at: t0,
            lost_seen: back - Duration::from_secs(8),
            back_at: t0 + Duration::from_secs(8),
            back_seen: back,
            kind: GapKind::Long,
            confirmed: true,
        });
        assert_eq!(s.vehicle.current_since(), Some(back));
        assert_eq!(AccelSnapshot::read(&s).texts_current_since, Some(back));
        // Le altre procedure: il rapporto della bussola che aspetta e la
        // prova dei motori, come le conta il worker.
        assert_eq!(AccelSnapshot::read(&s).other_busy, None);
        s.calib.motors.spin_unknown = true;
        assert_eq!(AccelSnapshot::read(&s).other_busy, Some(Flow::Motors));
        s.calib.motors.spin_unknown = false;
        s.calib.mag.phase = gc_core::calib::mag::MagPhase::Reported;
        let snap = AccelSnapshot::read(&s);
        assert_eq!(snap.other_busy, Some(Flow::MagReport));
        assert!(snap.board.mag_report);
        s.calib.mag.phase = gc_core::calib::mag::MagPhase::Idle;
        // E l'identità: solo collegata e confermata.
        assert!(!AccelSnapshot::read(&s).board.identity_confirmed);
        s.link.identity_confirmed = true;
        assert!(AccelSnapshot::read(&s).board.identity_confirmed);
        s.link.state = LinkState::Lost;
        assert!(!AccelSnapshot::read(&s).board.identity_confirmed);
    }

    /// Durante i giroscopi la scheda non manda RAW_IMU né SCALED_IMU2: il
    /// veicolo toglie i campioni oltre il loro limite (lo fa `apply`, come il
    /// worker a ogni giro), e la pagina mostra «—» nelle barre e nelle
    /// temperature, mai l'ultimo campione come attuale.
    #[test]
    fn an_expired_imu_sample_is_a_dash_not_the_last_value() {
        use crate::fmt::MISSING;
        use mavlink::dialects::ardupilotmega::{
            MavMessage, RAW_IMU_DATA, SCALED_IMU2_DATA, SYS_STATUS_DATA,
        };
        let mut s = Shared::default();
        s.link.state = LinkState::Connected;
        let t0 = Instant::now();
        let raw = MavMessage::RAW_IMU(RAW_IMU_DATA {
            zacc: -1000,
            temperature: 4123,
            ..RAW_IMU_DATA::DEFAULT
        });
        let scaled = MavMessage::SCALED_IMU2(SCALED_IMU2_DATA {
            zacc: -1000,
            temperature: 4077,
            ..SCALED_IMU2_DATA::DEFAULT
        });
        s.vehicle.apply(&raw, t0, SystemTime::now());
        s.vehicle.apply(&scaled, t0, SystemTime::now());
        let fresh = AccelSnapshot::read(&s).imu;
        assert!(fresh.iter().all(Option::is_some), "{fresh:?}");
        // Dieci secondi senza IMU, con altri messaggi che arrivano.
        let other = MavMessage::SYS_STATUS(SYS_STATUS_DATA::DEFAULT);
        s.vehicle
            .apply(&other, t0 + Duration::from_secs(10), SystemTime::now());
        let expired = AccelSnapshot::read(&s).imu;
        assert_eq!(expired, [None, None]);
        // Le temperature: «—», non 41,2 °C.
        let snap = AccelSnapshot {
            imu: expired,
            ..ready_board()
        };
        let thermal = [ThermalTrend::new(), ThermalTrend::new()];
        let rows = conditions::accel_conditions(&snap, Some(4.0), &thermal);
        let temps: Vec<_> = rows
            .iter()
            .filter(|r| r.label.starts_with("Temperatura"))
            .collect();
        assert_eq!(temps.len(), 2);
        for r in temps {
            assert_eq!((r.ok, r.value.as_str()), (None, MISSING), "{}", r.label);
        }
        // Le barre della posa: «—» sui tre assi delle due IMU, nessun valore in g.
        let pose = AccelSnapshot {
            imu: expired,
            ..in_pose(AccelPose::Level, 2.1, 1400, None)
        };
        // Con il campione fresco i valori in g ci sono: la prova sotto vede.
        let live = AccelSnapshot {
            imu: fresh,
            ..pose.clone()
        };
        let (scene, _) = page_frames(ThemeKind::Dark, WORKS[0], &live, None, vec![Vec::new()]);
        assert!(scene.texts.iter().any(|d| d.text.ends_with(" g")));
        for work in WORKS {
            let (scene, _) = page_frames(ThemeKind::Dark, work, &pose, None, vec![Vec::new()]);
            let dashes = scene.texts.iter().filter(|d| d.text == MISSING).count();
            assert!(dashes >= 6, "{work:?}: {dashes} «—»");
            assert!(
                !scene.texts.iter().any(|d| d.text.ends_with(" g")),
                "{work:?}: un valore in g da un campione scaduto"
            );
        }
    }

    /// I testi della scheda, ognuno arrivato al worker nell'istante monotono dato.
    fn board(texts: &[(Instant, &str)]) -> Vec<StatusText> {
        texts
            .iter()
            .map(|(arrived, text)| StatusText {
                at: SystemTime::now(),
                first_at: SystemTime::now(),
                count: 1,
                arrived: *arrived,
                board_ms: None,
                severity: 2,
                text: text.to_string(),
            })
            .collect()
    }

    /// Come `board`, con la gravità INFO (6) dei testi informativi della
    /// scheda, come «Initialising ArduPilot».
    fn board_info(texts: &[(Instant, &str)]) -> Vec<StatusText> {
        board(texts)
            .into_iter()
            .map(|m| StatusText { severity: 6, ..m })
            .collect()
    }

    fn connected() -> AccelSnapshot {
        AccelSnapshot {
            board: BoardState {
                connected: true,
                identity_confirmed: true,
                ..BoardState::default()
            },
            ..AccelSnapshot::default()
        }
    }

    /// Collegata, con i testi della scheda dati.
    fn with_texts(texts: &[(Instant, &str)]) -> AccelSnapshot {
        AccelSnapshot {
            board_texts: board(texts),
            ..connected()
        }
    }

    #[test]
    fn the_end_message_is_only_a_result_text_near_the_end() {
        let now = Instant::now();
        let end = now - Duration::from_secs(40);
        let after = |ms: u64| end + Duration::from_millis(ms);
        let failed = |texts: &[(Instant, &str)]| {
            let mut s = with_texts(texts);
            s.accel.phase = AccelPhase::Finished(AccelOutcome::Failed);
            s.accel.finished_at = Some(end);
            complete(&mut s, now);
            s.end_text
        };
        let prompt = (
            end - Duration::from_secs(10),
            "Place vehicle level and press any key.",
        );
        // Il testo di esito entro 2 s, fra altri testi: è lui, anche 40 s dopo.
        assert_eq!(
            failed(&[
                prompt,
                (after(500), "Calibration FAILED"),
                (after(1000), "PreArm: 3D Accel calibration needed"),
                (after(1500), "EKF3 IMU0 is using GPS"),
            ])
            .as_deref(),
            Some("Calibration FAILED")
        );
        // Perso: niente, non la richiesta della posa.
        assert_eq!(failed(&[prompt]), None);
        // Arrivato 3 s dopo: fuori dalla finestra.
        assert_eq!(failed(&[prompt, (after(3000), "Calibration FAILED")]), None);
        // Un testo qualunque dentro la finestra non è un esito.
        assert_eq!(
            failed(&[prompt, (after(1000), "EKF3 IMU0 is using GPS")]),
            None
        );
        // Senza fine nessun messaggio.
        let mut s = with_texts(&[(after(500), "Calibration FAILED")]);
        complete(&mut s, now);
        assert_eq!(s.end_text, None);
    }

    /// La vista del worker dopo una riuscita delle sei pose finita a `end`.
    fn success_view(end: Instant) -> AccelView {
        AccelView {
            phase: AccelPhase::Finished(AccelOutcome::Success),
            finished_at: Some(end),
            success_needs_reboot: Some(end),
            ..AccelView::default()
        }
    }

    /// La finestra non ridisegnata per 3 s intorno alla fine (ridotta a icona):
    /// conta l'istante in cui il worker ha ricevuto il testo, non il giro in cui
    /// la pagina lo vede, e il messaggio vero resta.
    #[test]
    fn an_unpainted_window_still_shows_the_real_end_message() {
        let end = Instant::now();
        let mut s = with_texts(&[(end + Duration::from_millis(400), "Calibration FAILED")]);
        s.accel.phase = AccelPhase::Finished(AccelOutcome::Failed);
        s.accel.finished_at = Some(end);
        // Il primo giro dopo la fine arriva 3 s dopo.
        complete(&mut s, end + Duration::from_secs(3));
        assert_eq!(s.end_text.as_deref(), Some("Calibration FAILED"));
        // Lo stesso per i PreArm: uno arrivato prima della riuscita non conta
        // dopo, anche se la pagina lo vede solo al giro seguente.
        let mut s = with_texts(&[(
            end - Duration::from_millis(200),
            "PreArm: 3D Accel calibration needed",
        )]);
        s.accel = success_view(end);
        complete(&mut s, end + Duration::from_secs(8));
        assert!(s.prearm.is_empty(), "{:?}", s.prearm);
    }

    #[test]
    fn reboot_is_needed_only_while_the_board_asks_after_the_last_reboot() {
        let now = Instant::now();
        let ago = |s: u64| now - Duration::from_secs(s);
        let texts = [
            (ago(40), "PreArm: 3D Accel calibration needed"),
            (ago(10), "PreArm: Accels calibrated requires reboot"),
            (ago(10), "PreArm: Compass not calibrated"),
        ];
        let mut s = with_texts(&texts);
        complete(&mut s, now);
        // Il gruppo di 40 s fa non vale più: resta solo il riavvio.
        assert!(s.reboot_needed && s.board_asks_reboot);
        assert!(
            !s.prearm.iter().any(|t| t.contains("3D Accel")),
            "{:?}",
            s.prearm
        );
        assert_eq!(page_need(&s, Some(PieceStatus::Done)), Need::Reboot);
        // Riavvio mandato 5 s fa: la richiesta di prima non vale più.
        let mut s = with_texts(&texts);
        s.reboot.sent_at = Some(ago(5));
        complete(&mut s, now);
        assert!(!s.reboot_needed);
        // La scheda tornata la chiede di nuovo (gruppo completo): vale.
        let mut again = texts.to_vec();
        again.push((ago(1), "PreArm: Accels calibrated requires reboot"));
        let mut s = with_texts(&again);
        s.reboot.sent_at = Some(ago(5));
        complete(&mut s, now + PREARM_BATCH);
        assert!(s.reboot_needed);
    }

    /// Dopo una riuscita i PreArm di prima non contano, anche dopo "Nuova
    /// calibrazione" (fase di nuovo `Idle`): la riuscita che aspetta il riavvio
    /// la tiene il worker.
    #[test]
    fn after_a_success_the_older_prearm_no_longer_counts() {
        let now = Instant::now();
        let end = now - Duration::from_secs(5);
        let mut texts = vec![(
            now - Duration::from_secs(20),
            "PreArm: 3D Accel calibration needed",
        )];
        // Sulla riuscita: nessun PreArm attuale, serve il riavvio, intestazione
        // "Serve il riavvio" dal momento della riuscita.
        let mut s = with_texts(&texts);
        s.accel = success_view(end);
        complete(&mut s, now);
        assert!(s.prearm.is_empty());
        assert!(s.reboot_needed && !s.board_asks_reboot);
        assert_eq!(page_need(&s, Some(PieceStatus::Todo)), Need::Reboot);
        // "Nuova calibrazione": fase `Idle`, la riuscita aspetta ancora.
        let idle = AccelView {
            success_needs_reboot: Some(end),
            ..AccelView::default()
        };
        for later in [0, 10, 25] {
            let mut s = with_texts(&texts);
            s.accel = idle.clone();
            complete(&mut s, now + Duration::from_secs(later));
            assert!(s.prearm.is_empty(), "{later} s: {:?}", s.prearm);
            assert!(s.reboot_needed, "{later} s");
            assert_eq!(
                page_need(&s, Some(PieceStatus::Todo)),
                Need::Reboot,
                "{later} s"
            );
        }
        // Il giro dopo la riuscita chiede il riavvio: si mostra.
        texts.push((
            now + Duration::from_secs(26),
            "PreArm: Accels calibrated requires reboot",
        ));
        let mut s = with_texts(&texts);
        s.accel = idle.clone();
        complete(&mut s, now + Duration::from_secs(32));
        assert_eq!(s.prearm, ["PreArm: Accels calibrated requires reboot"]);
        assert!(s.board_asks_reboot);
        // Riavvio mandato: niente più.
        let mut s = with_texts(&texts);
        s.accel = idle;
        s.reboot.sent_at = Some(now + Duration::from_secs(33));
        s.reboot.back = true;
        complete(&mut s, now + Duration::from_secs(40));
        assert!(!s.reboot_needed);
    }

    /// Riuscita, poi un silenzio lungo (Lost o riapertura del TCP) senza un
    /// riavvio riconosciuto: la richiesta di riavvio della scheda arrivata
    /// prima del silenzio non è più una sua richiesta attuale (la regola dei
    /// testi del veicolo), ma la riuscita da sola dice ancora "Serve il
    /// riavvio".
    #[test]
    fn prearm_texts_before_a_long_gap_are_not_current() {
        let now = Instant::now();
        let end = now - Duration::from_secs(20);
        let texts = [(
            end + Duration::from_secs(2),
            "PreArm: Accels calibrated requires reboot",
        )];
        let mut s = with_texts(&texts);
        s.accel = success_view(end);
        s.texts_current_since = Some(end + Duration::from_secs(10));
        complete(&mut s, now);
        assert!(s.prearm.is_empty(), "{:?}", s.prearm);
        assert!(!s.board_asks_reboot);
        assert!(s.reboot_needed, "la riuscita aspetta ancora il riavvio");
        assert_eq!(page_need(&s, Some(PieceStatus::Done)), Need::Reboot);
        // Senza il silenzio la stessa richiesta è attuale.
        let mut s = with_texts(&texts);
        s.accel = success_view(end);
        complete(&mut s, now);
        assert!(s.board_asks_reboot);
        // Ripetuta dopo il ritorno, torna attuale.
        let mut again = texts.to_vec();
        again.push((
            end + Duration::from_secs(12),
            "PreArm: Accels calibrated requires reboot",
        ));
        let mut s = with_texts(&again);
        s.accel = success_view(end);
        s.texts_current_since = Some(end + Duration::from_secs(10));
        complete(&mut s, now);
        assert!(s.board_asks_reboot);
    }

    /// Un collegamento TCP che si chiude e si riapre da solo non tocca la
    /// riuscita (il worker tiene la sessione): "Serve il riavvio" resta, e la
    /// pagina non dice che la scheda si è riavviata.
    #[test]
    fn a_tcp_reopening_keeps_the_reboot_asked() {
        let now = Instant::now();
        let end = now - Duration::from_secs(5);
        // La vista dopo `Lost`, `WaitingForVehicle`, `Connected`: la stessa.
        let mut s = connected();
        s.accel = success_view(end);
        complete(&mut s, now);
        assert!(s.reboot_needed);
        assert_eq!(page_need(&s, Some(PieceStatus::Done)), Need::Reboot);
        let texts = drawn_texts(&s, ThemeKind::Dark, WORKS[2]);
        assert!(texts.iter().any(|t| t.contains("dopo un riavvio della FC")));
        assert!(!texts.iter().any(|t| t.contains(RESTARTED)));
    }

    /// Riuscita, "Riavvia la FC", riavvio riconosciuto senza un giro di PreArm
    /// in mezzo: i testi dell'accensione di prima non contano più, e
    /// l'intestazione dice quello che dicono i dati nuovi ("Fatta", o "—"),
    /// mai "Obbligatoria" dai testi vecchi.
    #[test]
    fn after_a_recognised_restart_the_old_boot_texts_do_not_count() {
        let now = Instant::now();
        let end = now - Duration::from_secs(10);
        let texts = [(
            end - Duration::from_secs(20),
            "PreArm: 3D Accel calibration needed",
        )];
        let restarted = AccelView {
            phase: AccelPhase::Finished(AccelOutcome::Success),
            finished_at: Some(end),
            success_needs_reboot: None,
            restarted_after_success: true,
            restarted_at: Some(now - Duration::from_secs(2)),
            ..AccelView::default()
        };
        let mut s = with_texts(&texts);
        s.accel = restarted.clone();
        s.reboot.sent_at = Some(end + Duration::from_secs(1));
        s.reboot.back = true;
        complete(&mut s, now);
        assert!(s.prearm.is_empty(), "{:?}", s.prearm);
        assert!(!s.reboot_needed);
        assert_eq!(page_need(&s, Some(PieceStatus::Done)), Need::Done);
        assert_eq!(page_need(&s, None), Need::Unknown);
        // Anche dopo "Nuova calibrazione", e senza un riavvio mandato da qui.
        let mut s = with_texts(&texts);
        s.accel = AccelView {
            restarted_at: restarted.restarted_at,
            restarted_after_success: true,
            ..AccelView::default()
        };
        complete(&mut s, now);
        assert!(s.prearm.is_empty());
        assert_ne!(page_need(&s, Some(PieceStatus::Done)), Need::Mandatory);
        // Un PreArm ricevuto proprio al primo segno del nuovo avvio
        // (`restarted_at`) è della nuova accensione: conta.
        let at_restart = restarted.restarted_at.expect("riavvio");
        let mut s = with_texts(&[(at_restart, "PreArm: 3D Accel calibration needed")]);
        s.accel = restarted.clone();
        complete(&mut s, at_restart + PREARM_BATCH);
        assert_eq!(page_need(&s, Some(PieceStatus::Done)), Need::Mandatory);
        // Un PreArm della nuova accensione conta di nuovo.
        let mut fresh = texts.to_vec();
        fresh.push((
            now - Duration::from_secs(1),
            "PreArm: 3D Accel calibration needed",
        ));
        let mut s = with_texts(&fresh);
        s.accel = restarted;
        complete(&mut s, now + PREARM_BATCH);
        assert_eq!(page_need(&s, Some(PieceStatus::Done)), Need::Mandatory);
    }

    /// La finestra non ridisegnata dalla riuscita fino a dopo il riavvio: il
    /// primo giro dopo vede solo la vista del worker, e lo stato è giusto.
    #[test]
    fn an_unpainted_window_across_success_and_restart_ends_right() {
        let now = Instant::now();
        let end = now - Duration::from_secs(30);
        let mut s = with_texts(&[
            (
                end - Duration::from_secs(5),
                "PreArm: 3D Accel calibration needed",
            ),
            (end, "Calibration successful"),
        ]);
        s.accel = AccelView {
            phase: AccelPhase::Finished(AccelOutcome::Success),
            finished_at: Some(end),
            restarted_after_success: true,
            restarted_at: Some(now - Duration::from_secs(10)),
            ..AccelView::default()
        };
        complete(&mut s, now);
        assert!(!s.reboot_needed);
        assert_eq!(page_need(&s, Some(PieceStatus::Done)), Need::Done);
        let texts = drawn_texts(&s, ThemeKind::Light, WORKS[2]);
        assert!(texts.iter().any(|t| t == RESTARTED), "{texts:?}");
        assert!(!texts.iter().any(|t| t == REBOOT), "{texts:?}");
    }

    /// "Scollega" e "Collega" passano dal `reset` del worker, che dimentica la
    /// riuscita: la vista nuova non la ha, e la pagina non ne tiene una sua.
    #[test]
    fn disconnecting_forgets_the_success() {
        let now = Instant::now();
        let mut s = connected();
        s.accel = success_view(now - Duration::from_secs(5));
        complete(&mut s, now);
        assert!(s.reboot_needed);
        // Dopo il `reset`: la vista di un collegamento nuovo.
        let mut s = connected();
        s.accel = AccelView::default();
        complete(&mut s, now);
        assert!(!s.reboot_needed);
        assert_eq!(page_need(&s, Some(PieceStatus::Done)), Need::Done);
    }

    /// A collegamento perso l'intestazione dice "—" e il riavvio non si
    /// giudica; al ritorno, senza riavvio, serve ancora.
    #[test]
    fn without_link_the_header_says_unknown() {
        let now = Instant::now();
        let view = success_view(now - Duration::from_secs(5));
        let mut s = AccelSnapshot {
            accel: view.clone(),
            ..AccelSnapshot::default()
        };
        complete(&mut s, now);
        assert!(!s.reboot_needed);
        assert_eq!(page_need(&s, Some(PieceStatus::Done)), Need::Unknown);
        let mut s = connected();
        s.accel = view;
        complete(&mut s, now);
        assert!(s.reboot_needed);
        assert_eq!(page_need(&s, Some(PieceStatus::Done)), Need::Reboot);
    }

    /// Un gruppo nuovo di PreArm prende il posto del vecchio solo quando è
    /// completo: il pannello del riavvio non sparisce per un giro.
    #[test]
    fn a_new_prearm_round_replaces_the_old_one_only_when_complete() {
        let now = Instant::now();
        let ago = |ms: u64| now - Duration::from_millis(ms);
        let texts = [
            (ago(31_000), "PreArm: Accels calibrated requires reboot"),
            (ago(30_900), "PreArm: Compass not calibrated"),
            // Il primo testo del giro nuovo, appena arrivato.
            (ago(100), "PreArm: Compass not calibrated"),
        ];
        let mut s = with_texts(&texts);
        complete(&mut s, now);
        assert!(s.reboot_needed, "{:?}", s.prearm);
        // Quando il gruppo nuovo è completo vale lui.
        let mut s = with_texts(&texts);
        complete(&mut s, now + PREARM_BATCH);
        assert_eq!(s.prearm, ["PreArm: Compass not calibrated"]);
        assert!(!s.reboot_needed);
    }

    /// Sulla riuscita l'intestazione dice "Serve il riavvio" finché il riavvio
    /// mandato dopo la fine non è tornato.
    #[test]
    fn the_header_says_reboot_on_the_success() {
        let end = Instant::now();
        let mut s = connected();
        s.accel = success_view(end);
        assert_eq!(page_need(&s, Some(PieceStatus::Done)), Need::Reboot);
        s.reboot.sent_at = Some(end + Duration::from_secs(1));
        assert_eq!(page_need(&s, Some(PieceStatus::Done)), Need::Reboot);
        s.reboot.back = true;
        assert_eq!(page_need(&s, Some(PieceStatus::Done)), Need::Done);
        // Una calibrazione chiesta dalla scheda vince.
        s.prearm = vec!["PreArm: 3D Accel calibration needed".to_string()];
        assert_eq!(page_need(&s, Some(PieceStatus::Done)), Need::Mandatory);
    }

    #[test]
    fn the_stage_follows_the_phase() {
        let t0 = Instant::now();
        let at = |phase| {
            stage(&AccelView {
                phase,
                ..AccelView::default()
            })
        };
        assert_eq!(at(AccelPhase::Idle), Stage::Conditions);
        assert_eq!(
            at(AccelPhase::Starting { since: t0 }),
            Stage::Still { since: t0 }
        );
        assert_eq!(at(AccelPhase::WaitingFirstPose), Stage::WaitingFirstPose);
        let pose = |echoed_at, sampling| AccelPhase::Pose {
            pose: AccelPose::NoseUp,
            echoed_at,
            sampling,
        };
        let step = |echoed, sampling| {
            Stage::Pose(PoseStep {
                pose: AccelPose::NoseUp,
                echoed,
                sampling,
                guide_here: false,
            })
        };
        assert_eq!(at(pose(None, false)), step(false, false));
        // Eco partito, poi ACK: solo con l'ACK la scheda campiona.
        assert_eq!(at(pose(Some(t0), false)), step(true, false));
        assert_eq!(at(pose(Some(t0), true)), step(true, true));
        let end = |o| at(AccelPhase::Finished(o));
        assert_eq!(end(AccelOutcome::Success), Stage::Success);
        assert_eq!(end(AccelOutcome::Failed), Stage::Failed);
        for cause in [InterruptCause::Silence, InterruptCause::BoardRestart] {
            assert_eq!(
                end(AccelOutcome::Interrupted(cause)),
                Stage::Interrupted(cause)
            );
        }
        let denied = MavResult::MAV_RESULT_TEMPORARILY_REJECTED;
        assert_eq!(end(AccelOutcome::Refused(denied)), Stage::Refused(denied));
        assert_eq!(end(AccelOutcome::NoAck), Stage::NoAck);
        // Livello e giroscopi sono di un'altra pagina: qui si torna alle condizioni.
        assert_eq!(at(AccelPhase::Level { since: t0 }), Stage::Conditions);
        let level = AccelOutcome::Level {
            result: MavResult::MAV_RESULT_ACCEPTED,
            trim_deg: Some((0.5, -1.0)),
        };
        assert_eq!(end(level), Stage::Conditions);
        assert_eq!(
            end(AccelOutcome::Gyro(MavResult::MAV_RESULT_ACCEPTED)),
            Stage::Conditions
        );
        // Il testo dell'interruzione non ripete "Calibrazione interrotta".
        let detail = interrupt_detail(InterruptCause::BoardRestart);
        assert!(detail.starts_with("La scheda è ripartita"), "{detail}");
    }

    #[test]
    fn link_lost_is_only_mid_session() {
        let mut s = AccelSnapshot::default();
        assert!(!link_lost_mid_session(&s));
        s.accel.phase = AccelPhase::WaitingFirstPose;
        assert!(link_lost_mid_session(&s));
        s.board.connected = true;
        assert!(!link_lost_mid_session(&s));
        s.board.connected = false;
        s.accel.phase = AccelPhase::Finished(AccelOutcome::Success);
        assert!(!link_lost_mid_session(&s));
        // Il testo nomina il pulsante vero.
        assert!(link_lost_text().contains(&format!("«{DISCONNECT}»")));
    }

    fn free() -> KeyGuard {
        KeyGuard {
            modifiers: Modifiers::NONE,
            focused: false,
            text_input: false,
            dialog: false,
            enabled: true,
        }
    }

    #[test]
    fn keys_confirm_only_with_every_guard_down() {
        assert!(key_confirms(Some(Key::Enter), free()));
        assert!(key_confirms(Some(Key::Space), free()));
        assert!(!key_confirms(None, free()));
        assert!(!key_confirms(Some(Key::A), free()));
        assert!(!key_confirms(Some(Key::Escape), free()));
        let off = |g: KeyGuard| !key_confirms(Some(Key::Enter), g);
        assert!(off(KeyGuard {
            enabled: false,
            ..free()
        }));
        assert!(off(KeyGuard {
            dialog: true,
            ..free()
        }));
        assert!(off(KeyGuard {
            focused: true,
            ..free()
        }));
        assert!(off(KeyGuard {
            text_input: true,
            ..free()
        }));
        for m in [Modifiers::CTRL, Modifiers::SHIFT, Modifiers::ALT] {
            assert!(off(KeyGuard {
                modifiers: m,
                ..free()
            }));
        }
    }

    #[test]
    fn the_thermal_trend_restarts_with_the_restart_epoch() {
        let mut page = Accelerometri::new();
        let imu = |at_ms| {
            Some([
                Some(Imu {
                    at_ms,
                    acc_g: [0.0, 0.0, -1.0],
                    gyro_dps: [0.0; 3],
                    temp_c: Some(38.0),
                }),
                None,
            ])
        };
        for s in 0..=125u64 {
            page.feed(0, imu(s * 1000));
        }
        assert_eq!(page.thermal[0].stable(), Some(true));
        assert_eq!(page.thermal[1].stable(), None);
        // Senza collegamento non entra niente, ma la storia resta.
        page.feed(0, None);
        assert_eq!(page.thermal[0].stable(), Some(true));
        // Il worker ha visto un riavvio: la storia riparte.
        page.feed(1, imu(126_000));
        assert_eq!(page.thermal[0].stable(), None);
        assert_eq!(page.thermal[0].slope_c_per_min(), None);
    }

    #[test]
    fn the_tilted_pose_is_20_degrees_away() {
        for pose in AccelPose::ALL {
            let SimMotion::Still {
                roll_deg,
                pitch_deg,
                ..
            } = tilted(pose)
            else {
                panic!("fermo")
            };
            let (r, p) = (roll_deg.to_radians(), pitch_deg.to_radians());
            // La gravità misurata nell'assetto inclinato, contro quella attesa.
            let acc = [p.sin(), -r.sin() * p.cos(), -r.cos() * p.cos()].map(|v| v * 1000.0);
            let e = pose.expected_mg();
            let dot: f64 = acc.iter().zip(e).map(|(a, b)| a * b).sum::<f64>() / 1e6;
            let angle = dot.clamp(-1.0, 1.0).acos().to_degrees();
            assert!((angle - 20.0).abs() < 0.01, "{pose:?}: {angle}");
        }
    }

    #[test]
    fn leaving_turns_auto_confirm_off() {
        let gcs = Gcs::start(Box::new(|| {}));
        let mut page = Accelerometri::new();
        page.cancel_open = true;
        page.resume_auto = true;
        assert_eq!(
            page.on_leave(&gcs),
            [Command::Calib(CalRequest::Accel(
                AccelRequest::SetAutoConfirm(false)
            ))]
        );
        assert!(!page.cancel_open && !page.resume_auto);
    }

    #[test]
    fn only_refusals_after_the_last_request_are_shown() {
        let mut page = Accelerometri::new();
        let t0 = Instant::now();
        let s = AccelSnapshot {
            refusals: vec![
                Refusal {
                    at: t0,
                    error: CalError::Armed,
                },
                Refusal {
                    at: t0 + Duration::from_millis(20),
                    error: CalError::AlreadyConfirmed,
                },
            ],
            ..AccelSnapshot::default()
        };
        assert_eq!(page.refusal(&s), None);
        page.since = Some(t0 + Duration::from_millis(10));
        assert_eq!(page.refusal(&s), Some(&CalError::AlreadyConfirmed));
        page.since = Some(t0 + Duration::from_millis(30));
        assert_eq!(page.refusal(&s), None);
    }

    // ---- Disegno con i caratteri veri ----

    /// Le aree di lavoro (larghezza e altezza visibile): finestra di 1360×860 (due
    /// colonne, principale 636), 1204×860 (principale 480, il minimo per
    /// affiancare) e 1000×640 (una colonna).
    const WORKS: [(f32, f32); 3] = [(1084.0, 734.0), (928.0, 734.0), (724.0, 514.0)];
    /// La finestra minima con il piè di pagina su due righe.
    const TIGHT: (f32, f32) = (724.0, 496.0);
    /// La finestra minima con il piè di pagina su due righe e l'avviso di cambio
    /// scheda del guscio sopra la pagina (circa 60 px): il cambio di scheda non
    /// chiude la sessione degli accelerometri, e l'avviso può stare a schermo
    /// durante una posa.
    const NOTICED: (f32, f32) = (724.0, 436.0);
    const SCREEN: Rect = Rect {
        min: Pos2::ZERO,
        max: Pos2::new(1600.0, 5000.0),
    };

    struct Drawn {
        text: String,
        rect: Rect,
        clip: Rect,
        elided: bool,
        rows: usize,
    }

    /// Una forma disegnata, per il controllo "a cavallo": un rettangolo pieno
    /// (cornici, fondi, pastiglie), tratti (linee, contorni, frecce), una
    /// superficie piena con il suo contorno, un anello.
    enum Geom {
        Box(Rect),
        Segs(Vec<(Pos2, Pos2)>, f32),
        Poly(Vec<Pos2>),
        Ring(Pos2, f32, f32),
    }

    struct Scene {
        texts: Vec<Drawn>,
        shapes: Vec<Geom>,
    }

    fn path_segs(points: &[Pos2], closed: bool) -> Vec<(Pos2, Pos2)> {
        let mut segs: Vec<(Pos2, Pos2)> = points.windows(2).map(|w| (w[0], w[1])).collect();
        if closed && points.len() > 2 {
            segs.push((points[points.len() - 1], points[0]));
        }
        segs
    }

    fn stroke_width(s: &PathStroke) -> f32 {
        s.width
    }

    fn collect(shape: &Shape, clip: Rect, out: &mut Scene) {
        match shape {
            Shape::Vec(shapes) => shapes.iter().for_each(|s| collect(s, clip, out)),
            Shape::Noop => {}
            Shape::Text(text) => {
                if !text.galley.text().trim().is_empty() {
                    out.texts.push(Drawn {
                        text: text.galley.text().to_string(),
                        rect: text.visual_bounding_rect(),
                        clip,
                        elided: text.galley.elided,
                        rows: text.galley.rows.len(),
                    });
                }
            }
            Shape::LineSegment { points, stroke } => out
                .shapes
                .push(Geom::Segs(vec![(points[0], points[1])], stroke.width)),
            Shape::Path(p) => {
                if p.closed && p.fill != Color32::TRANSPARENT {
                    out.shapes.push(Geom::Poly(p.points.clone()));
                }
                if stroke_width(&p.stroke) > 0.0 {
                    out.shapes.push(Geom::Segs(
                        path_segs(&p.points, p.closed),
                        stroke_width(&p.stroke),
                    ));
                }
            }
            Shape::Circle(c) if c.fill == Color32::TRANSPARENT => {
                out.shapes
                    .push(Geom::Ring(c.center, c.radius, c.stroke.width));
            }
            other => {
                let rect = other.visual_bounding_rect();
                if rect.is_finite() && rect.min.x <= rect.max.x && rect.min.y <= rect.max.y {
                    out.shapes.push(Geom::Box(rect));
                }
            }
        }
    }

    /// Vero se il segmento tocca il rettangolo.
    fn hits(r: Rect, (a, b): (Pos2, Pos2)) -> bool {
        if (a.x < r.min.x && b.x < r.min.x)
            || (a.x > r.max.x && b.x > r.max.x)
            || (a.y < r.min.y && b.y < r.min.y)
            || (a.y > r.max.y && b.y > r.max.y)
        {
            return false;
        }
        if r.contains(a) || r.contains(b) {
            return true;
        }
        let cross =
            |p: Pos2, q: Pos2, s: Pos2| (q.x - p.x) * (s.y - p.y) - (q.y - p.y) * (s.x - p.x);
        let corners = [
            r.left_top(),
            r.right_top(),
            r.right_bottom(),
            r.left_bottom(),
        ];
        (0..4).any(|i| {
            let (c, d) = (corners[i], corners[(i + 1) % 4]);
            let (d1, d2) = (cross(a, b, c), cross(a, b, d));
            let (d3, d4) = (cross(c, d, a), cross(c, d, b));
            d1 * d2 <= 0.0 && d3 * d4 <= 0.0 && !(d1 == 0.0 && d2 == 0.0)
        })
    }

    fn inside(poly: &[Pos2], p: Pos2) -> bool {
        let mut odd = false;
        let n = poly.len();
        for i in 0..n {
            let (a, b) = (poly[i], poly[(i + n - 1) % n]);
            if (a.y > p.y) != (b.y > p.y) && p.x < (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x {
                odd = !odd;
            }
        }
        odd
    }

    /// Il testo `r` tocca la forma `g`: per un rettangolo pieno vale "dentro o
    /// fuori del tutto"; per tratti, superfici e anelli la geometria vera.
    fn clashes(r: Rect, g: &Geom) -> bool {
        match g {
            Geom::Box(b) => !(b.expand(0.5).contains_rect(r) || !b.intersects(r)),
            Geom::Segs(segs, w) => {
                let probe = r.expand(w / 2.0);
                segs.iter().any(|s| hits(probe, *s))
            }
            Geom::Poly(points) => {
                inside(points, r.center()) || path_segs(points, true).iter().any(|s| hits(r, *s))
            }
            Geom::Ring(c, radius, w) => {
                let near = {
                    let dx = (r.min.x - c.x).max(0.0).max(c.x - r.max.x);
                    let dy = (r.min.y - c.y).max(0.0).max(c.y - r.max.y);
                    dx.hypot(dy)
                };
                let far = [
                    r.left_top(),
                    r.right_top(),
                    r.left_bottom(),
                    r.right_bottom(),
                ]
                .iter()
                .map(|p| (*p - *c).length())
                .fold(0.0, f32::max);
                near <= radius + w / 2.0 && far >= radius - w / 2.0
            }
        }
    }

    fn column(width: f32) -> Rect {
        Rect::from_min_size(pos2(20.0, 20.0), vec2(width, 4900.0))
    }

    /// Un contesto con i caratteri veri e il tema `kind`, a `scale` pixel per
    /// punto (lo schermo al 150 % o al 200 %).
    fn context(kind: ThemeKind, scale: f32) -> egui::Context {
        let ctx = egui::Context::default();
        ctx.set_pixels_per_point(scale);
        theme::install_fonts(&ctx);
        theme::apply(&ctx, kind);
        ctx
    }

    fn render<R>(
        kind: ThemeKind,
        width: f32,
        frames: Vec<Vec<Event>>,
        add: impl FnMut(&mut Ui, &Tokens) -> R,
    ) -> (Scene, Vec<R>) {
        render_in(&context(kind, 1.0), kind, width, frames, add)
    }

    /// Disegna con `add` per i giri dati dagli `events` (più uno all'inizio per i
    /// caratteri); restituisce l'ultimo giro e quello che `add` ha dato in ognuno.
    fn render_in<R>(
        ctx: &egui::Context,
        kind: ThemeKind,
        width: f32,
        frames: Vec<Vec<Event>>,
        mut add: impl FnMut(&mut Ui, &Tokens) -> R,
    ) -> (Scene, Vec<R>) {
        let t = tokens(kind);
        let mut results = Vec::new();
        let mut last = Scene {
            texts: Vec::new(),
            shapes: Vec::new(),
        };
        for events in std::iter::once(Vec::new()).chain(frames) {
            let input = RawInput {
                screen_rect: Some(SCREEN),
                events,
                ..Default::default()
            };
            let mut output = ctx.run_ui(input, |ui| {
                let r = ui
                    .scope_builder(UiBuilder::new().max_rect(column(width)), |ui| add(ui, &t))
                    .inner;
                results.push(r);
            });
            output.textures_delta.clear();
            last = Scene {
                texts: Vec::new(),
                shapes: Vec::new(),
            };
            for s in &output.shapes {
                collect(&s.shape, s.clip_rect, &mut last);
            }
        }
        results.remove(0);
        (last, results)
    }

    /// Nessun testo esce dalla colonna o dal suo ritaglio, nessuno è accorciato,
    /// nessuno si sovrappone a un altro, nessuno tocca una forma: né un widget né
    /// una linea dei disegni.
    fn assert_clean(scene: &Scene, width: f32, what: &str) {
        let area = column(width).expand(0.5);
        for d in &scene.texts {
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
            let r = d.rect.shrink(0.5);
            for g in &scene.shapes {
                assert!(
                    !clashes(r, g),
                    "{what} {width}: \"{}\" ({:?}) tocca una forma",
                    d.text,
                    d.rect
                );
            }
        }
        for (i, a) in scene.texts.iter().enumerate() {
            for b in &scene.texts[i + 1..] {
                assert!(
                    !a.rect.shrink(0.5).intersects(b.rect.shrink(0.5)),
                    "{what} {width}: \"{}\" e \"{}\" sovrapposti",
                    a.text,
                    b.text
                );
            }
        }
    }

    fn find<'a>(scene: &'a Scene, text: &str) -> &'a Drawn {
        scene
            .texts
            .iter()
            .find(|d| d.text == text)
            .unwrap_or_else(|| panic!("\"{text}\" non disegnato"))
    }

    fn has(scene: &Scene, part: &str) -> bool {
        scene.texts.iter().any(|d| d.text.contains(part))
    }

    /// Lo STATUSTEXT più lungo che la scheda manda (più pezzi uniti) e uno senza
    /// spazi.
    fn long_texts() -> Vec<StatusText> {
        let at = SystemTime::now();
        [
            "Place vehicle on its LEFT side and press any key.",
            "PreArm: Accels calibrated requires reboot",
            "Calibration FAILED: the offsets of the second accelerometer are out of range \
             and the scale factors could not be estimated from the six samples",
            &"W".repeat(50),
        ]
        .into_iter()
        .map(|text| text_at(at, text))
        .collect()
    }

    fn imu(acc_mg: [f64; 3]) -> Imu {
        Imu {
            at_ms: 200_000,
            acc_g: acc_mg.map(|a| (a / 1000.0) as f32),
            gyro_dps: [0.4, -0.2, 0.1],
            temp_c: Some(38.62),
        }
    }

    /// La scheda del 01/12 collegata e pronta, senza procedura in corso.
    fn ready_board() -> AccelSnapshot {
        AccelSnapshot {
            board: BoardState {
                connected: true,
                identity_confirmed: true,
                heartbeat_age: Some(Duration::from_millis(400)),
                armed: Some(false),
                writes_open: Some(false),
                props_removed: true,
                ..BoardState::default()
            },
            imu_hz: [Some(25.0), Some(25.0)],
            imu: [Some(imu([0.0, 0.0, -1000.0])); 2],
            ahrs_orientation: Some(4.0),
            texts: long_texts(),
            ..AccelSnapshot::default()
        }
    }

    /// La gravità attesa di `pose` inclinata di `deg` gradi.
    fn tilted_mg(pose: AccelPose, deg: f64) -> [f64; 3] {
        let e = pose.expected_mg().map(|v| v / 1000.0);
        let side = if e[2].abs() > 0.5 {
            [1.0, 0.0, 0.0]
        } else {
            [0.0, 0.0, 1.0]
        };
        let (s, c) = deg.to_radians().sin_cos();
        [0, 1, 2].map(|k| 1000.0 * (e[k] * c + side[k] * s))
    }

    /// La sessione nella posa `pose` con il verdetto a `angle` gradi, ferma da
    /// `still_ms`; `echo`: eco partito e, se `Some(true)`, la scheda campiona.
    fn in_pose(pose: AccelPose, angle: f64, still_ms: u64, echo: Option<bool>) -> AccelSnapshot {
        let mut v = verdict(pose, angle, still_ms);
        let mean = tilted_mg(pose, angle);
        for c in &mut v.imu {
            c.mean_mg = Some(mean);
        }
        let k = AccelPose::ALL.iter().position(|p| *p == pose).unwrap_or(0);
        AccelSnapshot {
            imu: [Some(imu(mean)); 2],
            accel: AccelView {
                phase: AccelPhase::Pose {
                    pose,
                    echoed_at: echo.map(|_| Instant::now()),
                    sampling: echo == Some(true),
                },
                done: AccelPose::ALL[..k].to_vec(),
                verdict: Some(v),
                imu_live: [true; 2],
                started_at: Some(SystemTime::UNIX_EPOCH),
                ..AccelView::default()
            },
            ..ready_board()
        }
    }

    fn finished(outcome: AccelOutcome) -> AccelSnapshot {
        AccelSnapshot {
            accel: AccelView {
                phase: AccelPhase::Finished(outcome),
                done: AccelPose::ALL.to_vec(),
                finished_at: Some(Instant::now()),
                ..AccelView::default()
            },
            end_text: Some(
                "Calibration FAILED: the offsets of the second accelerometer are out of \
                 range and the scale factors could not be estimated from the six samples"
                    .to_string(),
            ),
            ..ready_board()
        }
    }

    fn no_data() -> ImuCheck {
        ImuCheck {
            mean_mg: None,
            angle_deg: None,
            spread_mg: None,
            gyro_rad_s: None,
            still_ms: 0,
            gap_ms: None,
            separation_deg: None,
            angle_ok: false,
            still_ok: false,
            separation_ok: false,
        }
    }

    /// Ogni fase della pagina, con il nome per i messaggi d'errore e un rifiuto
    /// da mostrare.
    fn phases() -> Vec<(String, AccelSnapshot, Option<CalError>)> {
        let mut out = vec![
            ("non collegata".to_string(), AccelSnapshot::default(), None),
            (
                "condizioni non vere".to_string(),
                AccelSnapshot {
                    board: BoardState {
                        armed: Some(true),
                        writes_open: Some(true),
                        props_removed: false,
                        ..ready_board().board
                    },
                    imu_hz: [Some(15.0), None],
                    ahrs_orientation: Some(0.0),
                    ..ready_board()
                },
                Some(CalError::LateAckWindow { wait_ms: 2500 }),
            ),
            (
                "pronta".to_string(),
                ready_board(),
                Some(CalError::TrimPending { wait_ms: 1500 }),
            ),
            (
                "joypad attivo e rapporto della bussola".to_string(),
                AccelSnapshot {
                    board: BoardState {
                        interlock: gc_core::calib::Interlock {
                            pilot_stream: true,
                            calib_busy: false,
                        },
                        ..with_report().board
                    },
                    ..with_report()
                },
                Some(CalError::PilotStream),
            ),
            (
                "identità da confermare".to_string(),
                AccelSnapshot {
                    board: BoardState {
                        identity_confirmed: false,
                        ..ready_board().board
                    },
                    reboot_needed: true,
                    ..ready_board()
                },
                Some(CalError::BoardUnconfirmed),
            ),
            (
                "posa con l'identità da confermare".to_string(),
                AccelSnapshot {
                    board: BoardState {
                        identity_confirmed: false,
                        ..in_pose(AccelPose::Level, 2.1, 1400, None).board
                    },
                    ..in_pose(AccelPose::Level, 2.1, 1400, None)
                },
                Some(CalError::BoardUnconfirmed),
            ),
            (
                "serve il riavvio".to_string(),
                AccelSnapshot {
                    board: BoardState {
                        props_removed: false,
                        ..ready_board().board
                    },
                    reboot_needed: true,
                    board_asks_reboot: true,
                    prearm: vec!["PreArm: Accels calibrated requires reboot".to_string()],
                    ..ready_board()
                },
                Some(CalError::PropsNeededForReboot),
            ),
            (
                "serve il riavvio con il rapporto della bussola".to_string(),
                AccelSnapshot {
                    board: BoardState {
                        mag_report: true,
                        ..ready_board().board
                    },
                    reboot_needed: true,
                    ..ready_board()
                },
                None,
            ),
            (
                "fermo".to_string(),
                AccelSnapshot {
                    accel: AccelView {
                        phase: AccelPhase::Starting {
                            since: Instant::now(),
                        },
                        ..AccelView::default()
                    },
                    ..ready_board()
                },
                None,
            ),
            (
                "prima posa".to_string(),
                AccelSnapshot {
                    accel: AccelView {
                        phase: AccelPhase::WaitingFirstPose,
                        ..AccelView::default()
                    },
                    ..ready_board()
                },
                None,
            ),
        ];
        for pose in AccelPose::ALL {
            for (state, angle, still) in [
                ("lontana", 34.0, 0),
                ("tieni", 2.0, 700),
                ("giusta", 2.1, 1400),
            ] {
                out.push((
                    format!("{pose:?} {state}"),
                    in_pose(pose, angle, still, None),
                    Some(CalError::AlreadyConfirmed),
                ));
            }
        }
        // L'inizio di una posa: il drone ancora nella posa di prima, a 180° (fianco
        // destro dopo il sinistro, muso su dopo muso giù) o a 90°.
        for (pose, angle) in [
            (AccelPose::RightDown, 180.0),
            (AccelPose::NoseUp, 180.0),
            (AccelPose::LeftDown, 90.0),
            (AccelPose::Back, 90.0),
        ] {
            out.push((
                format!("{pose:?} inizio a {angle}°"),
                in_pose(pose, angle, 1400, None),
                None,
            ));
        } // I motivi più lunghi: un'IMU senza dati, livella.
        let mut worst = in_pose(AccelPose::Level, 1.0, 1400, None);
        if let Some(v) = worst.accel.verdict.as_mut() {
            v.imu[1] = no_data();
            v.streams_gap_ms = None;
            v.streams_ok = false;
            v.level_checked = false;
            v.ready = false;
        }
        worst.accel.imu_live = [true, false];
        worst.imu[1] = None;
        out.push((
            "una sola IMU".to_string(),
            worst,
            Some(CalError::PoseNotVerified),
        ));
        let mut odd = in_pose(AccelPose::NoseDown, 3.0, 1400, None);
        if let Some(v) = odd.accel.verdict.as_mut() {
            disagree(v);
        }
        out.push(("disaccordo".to_string(), odd, None));
        out.push((
            "conferma inviata".to_string(),
            in_pose(AccelPose::NoseUp, 2.0, 1400, Some(false)),
            Some(CalError::AlreadyConfirmed),
        ));
        out.push((
            "campiona".to_string(),
            in_pose(AccelPose::Back, 2.0, 1400, Some(true)),
            Some(CalError::AlreadyConfirmed),
        ));
        out.push((
            "riuscita".to_string(),
            finished(AccelOutcome::Success),
            None,
        ));
        let mut rebooting = finished(AccelOutcome::Success);
        rebooting.board.props_removed = false;
        rebooting.reboot.sent_at = Some(Instant::now());
        out.push((
            "riuscita, riavvio".to_string(),
            rebooting.clone(),
            Some(CalError::PropsNeededForReboot),
        ));
        rebooting.reboot.back = true;
        out.push(("riuscita, tornata".to_string(), rebooting, None));
        // Il riavvio lo dice solo la riuscita, sulle condizioni.
        out.push((
            "solo riuscita".to_string(),
            AccelSnapshot {
                board: BoardState {
                    props_removed: false,
                    ..ready_board().board
                },
                reboot_needed: true,
                accel: AccelView {
                    success_needs_reboot: Some(Instant::now()),
                    ..AccelView::default()
                },
                ..ready_board()
            },
            Some(CalError::PropsNeededForReboot),
        ));
        // La scheda si è riavviata dopo la riuscita, non da qui.
        let mut restarted = finished(AccelOutcome::Success);
        restarted.accel.restarted_after_success = true;
        out.push(("riuscita, scheda riavviata".to_string(), restarted, None));
        out.push(("fallita".to_string(), finished(AccelOutcome::Failed), None));
        for cause in [InterruptCause::BoardRestart, InterruptCause::Silence] {
            out.push((
                format!("interrotta {cause:?}"),
                finished(AccelOutcome::Interrupted(cause)),
                None,
            ));
        }
        out.push((
            "rifiutata".to_string(),
            finished(AccelOutcome::Refused(
                MavResult::MAV_RESULT_TEMPORARILY_REJECTED,
            )),
            None,
        ));
        out.push(("senza ACK".to_string(), finished(AccelOutcome::NoAck), None));
        let mut lost = in_pose(AccelPose::LeftDown, 2.0, 1400, None);
        lost.board.connected = false;
        lost.board.props_removed = false;
        if let Some(v) = lost.accel.verdict.as_mut() {
            v.imu = [no_data(), no_data()];
            v.streams_gap_ms = None;
            v.streams_ok = false;
            v.ready = false;
        }
        lost.accel.imu_live = [false; 2];
        out.push(("collegamento perso".to_string(), lost, None));
        // La posa in 3D in ogni suo stato.
        out.extend(guide_phases().into_iter().map(|(n, s)| (n, s, None)));
        // La verifica dopo il riavvio, in ogni suo stato.
        out.extend(
            verify::tests::verify_phases()
                .into_iter()
                .map(|(name, snap)| (format!("verifica, {name}"), snap, None)),
        );
        out
    }

    fn disagree(v: &mut PoseVerdict) {
        v.disagreement_deg = Some(11.2);
        v.disagree = true;
    }

    fn inputs(snap: &AccelSnapshot, viewport_h: f32) -> Inputs<'_> {
        Inputs {
            snap,
            recommended_orientation: Some(4.0),
            need: need(
                &["PreArm: 3D Accel calibration needed"],
                ACCEL_TRIGGERS,
                Some(PieceStatus::Todo),
            ),
            sim: true,
            now: Instant::now(),
            viewport_h,
            meta: MetaDb::embedded(),
        }
    }

    /// Disegna la pagina su `snap` in un'area larga `work.0` e alta `work.1`, e
    /// restituisce le azioni.
    fn page_frames(
        kind: ThemeKind,
        work: (f32, f32),
        snap: &AccelSnapshot,
        refusal: Option<&CalError>,
        frames: Vec<Vec<Event>>,
    ) -> (Scene, Vec<Actions>) {
        let gcs = Gcs::start(Box::new(|| {}));
        let mut page = Accelerometri::new();
        page_with(
            &context(kind, 1.0),
            &gcs,
            &mut page,
            kind,
            work,
            snap,
            refusal,
            frames,
        )
    }

    #[allow(clippy::too_many_arguments)]
    fn page_with(
        ctx: &egui::Context,
        gcs: &Gcs,
        page: &mut Accelerometri,
        kind: ThemeKind,
        work: (f32, f32),
        snap: &AccelSnapshot,
        refusal: Option<&CalError>,
        frames: Vec<Vec<Event>>,
    ) -> (Scene, Vec<Actions>) {
        let mut snap = snap.clone();
        if let Some(e) = refusal {
            let t0 = Instant::now();
            snap.refusals.push(Refusal {
                at: t0,
                error: e.clone(),
            });
            // Il primo disegno fissa la fase: il rifiuto è di dopo.
            page.phase = Some(phase_key(&snap.accel));
            page.since = Some(t0);
        }
        let inp = inputs(&snap, work.1);
        render_in(ctx, kind, work.0, frames, |ui, t| {
            page.draw(ui, t, &inp, gcs)
        })
    }

    /// Ogni fase, a ogni larghezza, in un tema e a scala 1 e 2; il rifiuto
    /// compare. La spazzata completa (tutti e due i temi, tre scale) è
    /// `every_phase_in_every_theme_and_scale`.
    fn sweep(kinds: &[ThemeKind], scales: &[f32]) {
        let gcs = Gcs::start(Box::new(|| {}));
        for &scale in scales {
            for &kind in kinds {
                let ctx = context(kind, scale);
                for (name, snap, refusal) in phases() {
                    for work in WORKS.into_iter().chain([TIGHT]) {
                        let mut page = Accelerometri::new();
                        let (scene, _) = page_with(
                            &ctx,
                            &gcs,
                            &mut page,
                            kind,
                            work,
                            &snap,
                            refusal.as_ref(),
                            vec![Vec::new()],
                        );
                        assert_clean(&scene, work.0, &format!("{name} {kind:?} ×{scale}"));
                        if let Some(e) = &refusal {
                            assert!(has(&scene, &e.to_string()), "{name}: rifiuto non mostrato");
                        }
                    }
                }
                // Le sei pose rifatte della verifica, che la pagina tiene da sé.
                for (name, snap, redo) in verify::tests::redo_phases() {
                    for work in WORKS.into_iter().chain([TIGHT]) {
                        let mut page = Accelerometri::new();
                        page.redo = redo.clone();
                        let (scene, _) = page_with(
                            &ctx,
                            &gcs,
                            &mut page,
                            kind,
                            work,
                            &snap,
                            None,
                            vec![Vec::new()],
                        );
                        assert_clean(&scene, work.0, &format!("{name} {kind:?} ×{scale}"));
                    }
                }
            }
        }
    }

    /// Il controllo di ogni modifica. I temi cambiano solo i colori (`theme::apply`
    /// mette le stesse misure in tutti e due; le `Visuals` chiare di egui
    /// differiscono dalle scure solo nei colori e nel cursore dei campi di testo,
    /// che qui non ci sono): basta lo scuro.
    #[test]
    fn every_phase_is_clean() {
        sweep(&[ThemeKind::Dark], &[1.0, 2.0]);
    }

    /// La spazzata completa: tutti e due i temi, tutte le scale (100, 125, 150 e 200 %). Lenta
    /// (qualche minuto): la lancia il coordinatore all'unione.
    #[test]
    #[ignore = "spazzata completa: la lancia il coordinatore all'unione"]
    fn every_phase_in_every_theme_and_scale() {
        sweep(
            &[ThemeKind::Dark, ThemeKind::Light],
            &crate::testkit::SCALES,
        );
    }

    #[test]
    fn instruction_status_and_button_stay_in_view() {
        for work in WORKS.into_iter().chain([TIGHT, NOTICED]) {
            for pose in AccelPose::ALL {
                let snap = in_pose(pose, 34.0, 0, None);
                // Anche a collegamento perso, con il pannello che lo dice in cima.
                let mut lost = snap.clone();
                lost.board.connected = false;
                let (scene, _) = page_frames(ThemeKind::Dark, work, &lost, None, vec![Vec::new()]);
                let fold = column(work.0).top() + work.1;
                for text in [CONFIRM, pose.instruction()] {
                    let d = find(&scene, text);
                    assert!(
                        d.rect.max.y <= fold,
                        "{work:?} {pose:?} senza collegamento: \"{text}\" sotto la piega"
                    );
                }
                let (scene, _) = page_frames(ThemeKind::Dark, work, &snap, None, vec![Vec::new()]);
                let fold = column(work.0).top() + work.1;
                for text in [CONFIRM, pose.instruction(), "Ruota ancora di 34°"] {
                    let d = find(&scene, text);
                    assert!(
                        d.rect.max.y <= fold,
                        "{work:?} {pose:?}: \"{text}\" sotto la piega ({} > {fold})",
                        d.rect.max.y
                    );
                }
            }
        }
    }

    /// I testi disegnati dalla pagina su `snap`, nell'area `work`.
    fn drawn_texts(snap: &AccelSnapshot, kind: ThemeKind, work: (f32, f32)) -> Vec<String> {
        let (scene, _) = page_frames(kind, work, snap, None, vec![Vec::new()]);
        scene.texts.into_iter().map(|d| d.text).collect()
    }

    /// Un avvio delle sei pose rifiutato dalla scheda dice il risultato in
    /// parole, con il nome del risultato accanto.
    #[test]
    fn a_refused_start_of_the_six_poses_says_the_result_in_words() {
        let snap = finished(AccelOutcome::Refused(
            MavResult::MAV_RESULT_TEMPORARILY_REJECTED,
        ));
        let texts = drawn_texts(&snap, ThemeKind::Dark, WORKS[2]);
        assert!(
            texts.iter().any(|t| t
                == "La scheda ha rifiutato l'avvio: rifiutato per ora (MAV_RESULT_TEMPORARILY_REJECTED)"),
            "{texts:?}"
        );
    }

    /// L'identità della scheda da confermare: la riga delle condizioni e il
    /// motivo dei pulsanti dicono che cosa fare, e nessun pulsante che il worker
    /// rifiuterebbe (avvio, riavvio, conferma) manda qualcosa. Alle due misure
    /// della finestra (quella solita e la minima), senza testi tagliati.
    #[test]
    fn an_unconfirmed_board_says_what_to_do_and_sends_nothing() {
        use conditions::IDENTITY_WAIT;
        let unconfirmed = |snap: AccelSnapshot| AccelSnapshot {
            board: BoardState {
                identity_confirmed: false,
                ..snap.board
            },
            ..snap
        };
        let start = unconfirmed(ready_board());
        let reboot = unconfirmed(AccelSnapshot {
            reboot_needed: true,
            board_asks_reboot: true,
            prearm: vec!["PreArm: Accels calibrated requires reboot".to_string()],
            ..ready_board()
        });
        let pose = unconfirmed(in_pose(AccelPose::Level, 2.1, 1400, None));
        for (work, kind) in [WORKS[0], TIGHT]
            .into_iter()
            .flat_map(|w| [(w, ThemeKind::Dark), (w, ThemeKind::Light)])
        {
            for (name, snap, button) in [
                ("avvio", &start, START),
                ("riavvio", &reboot, REBOOT),
                ("posa", &pose, CONFIRM),
            ] {
                let (scene, _) = page_frames(kind, work, snap, None, vec![Vec::new()]);
                assert_clean(&scene, work.0, &format!("{name} {work:?}"));
                assert!(
                    scene.texts.iter().any(|d| d.text.contains(IDENTITY_WAIT)),
                    "{name} {work:?}: motivo non mostrato"
                );
                let at = find(&scene, button).rect.center();
                let (_, actions) = page_frames(kind, work, snap, None, click(at));
                let sent = requests(&actions);
                assert!(
                    !sent.iter().any(|r| matches!(
                        r,
                        CalRequest::Reboot
                            | CalRequest::Accel(AccelRequest::Start | AccelRequest::Confirm(_))
                    )),
                    "{name} {work:?} {kind:?}: {sent:?}"
                );
            }
            // «Annulla (riavvia la FC)» durante la posa: la finestra si apre, il
            // riavvio è spento con il motivo e il clic non manda niente.
            let gcs = Gcs::start(Box::new(|| {}));
            let ctx = context(kind, 1.0);
            let mut page = Accelerometri::new();
            let frame = |page: &mut Accelerometri, frames: Vec<Vec<Event>>| {
                page_with(&ctx, &gcs, page, kind, work, &pose, None, frames)
            };
            let (scene, _) = frame(&mut page, vec![Vec::new()]);
            let at = find(&scene, stage::CANCEL).rect.center();
            frame(&mut page, click(at));
            assert!(page.cancel_open, "{work:?} {kind:?}: finestra chiusa");
            let (scene, _) = frame(&mut page, vec![Vec::new()]);
            find(&scene, CANCEL_TEXT);
            assert!(
                has(&scene, "Manca: Identità della scheda confermata"),
                "{work:?} {kind:?}: motivo del riavvio spento"
            );
            // La finestra ha la sua larghezza: lì il suo contenuto non si taglia.
            let (body, _) = render(kind, DIALOG_WIDTH, vec![Vec::new()], |ui, t| {
                let mut out = Actions::default();
                cancel_body(ui, t, &pose, &gcs, &mut out, None);
            });
            assert_clean(&body, DIALOG_WIDTH, &format!("annulla {kind:?}"));
            let at = find(&scene, REBOOT).rect.center();
            let (_, actions) = frame(&mut page, click(at));
            assert!(
                !requests(&actions).contains(&CalRequest::Reboot),
                "{work:?} {kind:?}: riavvio mandato"
            );
        }
    }

    /// «Fermo»: durante i giroscopi la scheda non manda le IMU, e la pagina
    /// lo dice invece di mostrare l'ultimo campione come vivo (nessun valore
    /// in °/s). «Initialising ArduPilot», che la scheda manda in quella fase
    /// ogni 5 s, è solo un messaggio: non è un PreArm, non chiede il riavvio,
    /// non è un messaggio di esito.
    #[test]
    fn the_still_stage_says_the_imu_data_stops() {
        use gc_core::calib::firmware::INITIALISING;
        let now = Instant::now();
        let initialising = board_info(&[(now, INITIALISING), (now, INITIALISING)]);
        let mut snap = AccelSnapshot {
            accel: AccelView {
                phase: AccelPhase::Starting {
                    since: now - Duration::from_secs(3),
                },
                ..AccelView::default()
            },
            texts: initialising.clone(),
            board_texts: initialising,
            ..ready_board()
        };
        complete(&mut snap, now + PREARM_BATCH);
        assert!(snap.prearm.is_empty());
        assert!(!snap.board_asks_reboot && !snap.reboot_needed);
        assert_eq!(snap.end_text, None);
        assert_eq!(
            stage(&snap.accel),
            Stage::Still {
                since: now - Duration::from_secs(3)
            }
        );
        for work in WORKS {
            let (s, _) = page_frames(ThemeKind::Dark, work, &snap, None, vec![Vec::new()]);
            find(&s, STILL_TEXT);
            find(&s, NO_IMU_DURING_GYROS);
            assert!(!has(&s, "°/s"), "{work:?}");
        }
        // Le barre delle IMU: il campione di prima dei giroscopi non è ancora
        // scaduto nel veicolo, ma non è attuale: «—», nessun valore in g. Lo
        // stesso con il livello e con i giroscopi, che calibrano i giroscopi.
        let since = now - Duration::from_secs(1);
        for phase in [
            AccelPhase::Starting { since },
            AccelPhase::Level { since },
            AccelPhase::Gyro { since },
        ] {
            let quiet = AccelSnapshot {
                accel: AccelView {
                    phase,
                    ..AccelView::default()
                },
                ..ready_board()
            };
            assert!(quiet.imu.iter().all(Option::is_some));
            for work in WORKS {
                let (s, _) = page_frames(ThemeKind::Dark, work, &quiet, None, vec![Vec::new()]);
                assert!(
                    !s.texts.iter().any(|d| d.text.ends_with(" g")),
                    "{phase:?} {work:?}: un valore in g durante i giroscopi"
                );
            }
        }
    }

    /// I giroscopi finiti con FAILED, con «Initialising ArduPilot» arrivato
    /// 20 ms prima dell'ACK (dentro `END_TEXT_GRACE`) e 5 s prima: la fase ha
    /// `finished_at`, quindi la pagina cerca davvero il messaggio di esito, e
    /// quel testo non lo è.
    #[test]
    fn initialising_is_not_an_end_message() {
        use gc_core::calib::firmware::INITIALISING;
        let now = Instant::now();
        let texts = board_info(&[
            (now - Duration::from_secs(5), INITIALISING),
            (now - Duration::from_millis(20), INITIALISING),
        ]);
        let mut snap = AccelSnapshot {
            accel: AccelView {
                phase: AccelPhase::Finished(AccelOutcome::Gyro(MavResult::MAV_RESULT_FAILED)),
                finished_at: Some(now),
                ..AccelView::default()
            },
            texts: texts.clone(),
            board_texts: texts,
            ..ready_board()
        };
        complete(&mut snap, now + PREARM_BATCH);
        assert_eq!(snap.end_text, None);
        assert!(snap.prearm.is_empty());
        assert!(!snap.board_asks_reboot && !snap.reboot_needed);
        // La stessa prova con un vero testo di esito: lo trova.
        let mut with_end = snap.clone();
        with_end.board_texts =
            board_info(&[(now - Duration::from_millis(20), "Calibration FAILED")]);
        complete(&mut with_end, now + PREARM_BATCH);
        assert_eq!(with_end.end_text.as_deref(), Some("Calibration FAILED"));
    }

    #[test]
    fn what_each_phase_says() {
        let kind = ThemeKind::Dark;
        let wide = WORKS[0];
        let draw =
            |snap: &AccelSnapshot, work| page_frames(kind, work, snap, None, vec![Vec::new()]).0;
        let s = draw(&AccelSnapshot::default(), wide);
        find(&s, START);
        assert!(has(&s, "Manca: Collegamento con la scheda"));
        let s = draw(&ready_board(), wide);
        // Temperature con meno di un minuto di dati: un consiglio ancora
        // ignoto, l'avvio non aspetta.
        // Sotto il pulsante d'avvio delle sei pose nessun motivo: quelli che
        // restano sono del riquadro del livello e dei giroscopi, più in basso.
        let start_y = find(&s, START).rect.top();
        let level_y = find(&s, level::TITLE).rect.top();
        assert!(start_y < level_y);
        for reason in s.texts.iter().filter(|d| d.text.starts_with("Manca:")) {
            assert!(
                reason.rect.bottom() <= start_y || reason.rect.top() >= level_y,
                "un motivo accanto all'avvio delle sei pose: {}",
                reason.text
            );
        }
        assert!(has(&s, "0 s di dati su 60"));
        assert!(!has(&s, NEED_REBOOT.to_uppercase().as_str()));
        let s = draw(&in_pose(AccelPose::RightDown, 34.0, 0, None), wide);
        find(&s, "Ruota ancora di 34°");
        find(&s, CONFIRM);
        assert!(has(&s, "IMU 1: 34,0° dalla posa, limite 15°"));
        // A 1360 px le sei tessere, a 1000 px il testo.
        find(&s, "3 · Fianco destro giù");
        let narrow = draw(&in_pose(AccelPose::RightDown, 34.0, 0, None), WORKS[2]);
        assert!(has(&narrow, "Posizione 3 di 6"));
        // Eco partito ma senza ACK: il disegno resta, la riga lo dice; con l'ACK
        // la zona di disegno dice che la scheda campiona.
        let s = draw(&in_pose(AccelPose::Back, 2.0, 1400, Some(false)), wide);
        assert!(!has(&s, SAMPLING));
        assert!(has(&s, "Conferma inviata"));
        let s = draw(&in_pose(AccelPose::Back, 2.0, 1400, Some(true)), wide);
        find(&s, SAMPLING);
        // La scheda chiede il riavvio: lo stato a sé e "Riavvia la FC" sulle
        // condizioni.
        let reboot = AccelSnapshot {
            reboot_needed: true,
            board_asks_reboot: true,
            prearm: vec!["PreArm: Accels calibrated requires reboot".to_string()],
            ..ready_board()
        };
        let s = draw(&reboot, wide);
        find(&s, REBOOT);
        assert!(has(&s, &NEED_REBOOT.to_uppercase()));
        find(&s, BOARD_ASKS);
        find(
            &s,
            "Dalla scheda: PreArm: Accels calibrated requires reboot",
        );
        assert!(!has(&s, AFTER_SUCCESS));
        // Lo dice solo la riuscita: la frase giusta, nessuna attribuita alla
        // scheda.
        let only_success = AccelSnapshot {
            reboot_needed: true,
            accel: AccelView {
                success_needs_reboot: Some(Instant::now()),
                ..AccelView::default()
            },
            ..ready_board()
        };
        let s = draw(&only_success, wide);
        find(&s, AFTER_SUCCESS);
        find(&s, SUCCESS_REBOOT);
        assert!(!has(&s, BOARD_ASKS));
        // Una sola casella delle eliche sulla pagina, nel pannello del riavvio,
        // sopra le condizioni.
        for snap in [&reboot, &only_success] {
            let s = draw(snap, wide);
            let switches: Vec<&Drawn> = s
                .texts
                .iter()
                .filter(|d| d.text == "Ho tolto le eliche")
                .collect();
            assert_eq!(switches.len(), 1);
            assert!(switches[0].rect.max.y < find(&s, "Prima di cominciare").rect.min.y);
        }
        // Senza la casella confermata "Riavvia la FC" del pannello non manda
        // niente; con la casella sì.
        for props in [false, true] {
            let snap = AccelSnapshot {
                board: BoardState {
                    props_removed: props,
                    ..reboot.clone().board
                },
                ..reboot.clone()
            };
            let (scene, _) = page_frames(kind, wide, &snap, None, vec![Vec::new()]);
            assert_eq!(has(&scene, "Manca: Eliche tolte"), !props);
            let at = find(&scene, REBOOT).rect.center();
            // Un giro senza puntatore prima del clic: il primo disegno del
            // pannello prende tutto lo spazio che resta come posto della guardia
            // (`calib_ui::guarded_block`), e il secondo, con l'altezza vera, conta
            // come spostamento se il puntatore è già sopra.
            let mut frames = vec![Vec::new()];
            frames.extend(click(at));
            let (_, actions) = page_frames(kind, wide, &snap, None, frames);
            assert_eq!(
                requests(&actions).contains(&CalRequest::Reboot),
                props,
                "eliche {props}"
            );
        }
        // Riuscita: il riavvio si offre finché quello mandato non è tornato.
        let s = draw(&finished(AccelOutcome::Success), wide);
        find(&s, SUCCESS);
        find(&s, REBOOT);
        let mut back = finished(AccelOutcome::Success);
        back.reboot.sent_at = Some(Instant::now());
        back.reboot.back = true;
        let s = draw(&back, wide);
        assert!(!has(&s, REBOOT), "un secondo riavvio offerto");
        // La scheda si è riavviata da sé dopo la riuscita: lo dice, senza
        // riavvio da offrire.
        let mut restarted = finished(AccelOutcome::Success);
        restarted.accel.restarted_after_success = true;
        let s = draw(&restarted, wide);
        find(&s, RESTARTED);
        assert!(!has(&s, REBOOT));
        // Interrotta: una volta sola "interrotta" fra titolo, pastiglia e testo.
        let s = draw(
            &finished(AccelOutcome::Interrupted(InterruptCause::Silence)),
            wide,
        );
        let count = s
            .texts
            .iter()
            .filter(|d| d.text.to_lowercase().contains("interrott"))
            .count();
        assert_eq!(count, 1, "«interrotta» ripetuto");
        find(&s, RETRY);
        let mut lost = in_pose(AccelPose::LeftDown, 2.0, 1400, None);
        lost.board.connected = false;
        let s = draw(&lost, wide);
        assert!(has(&s, &format!("L'unica uscita è «{DISCONNECT}»")));
        // Il messaggio lungo della scheda va a capo nella colonna da 430 px.
        let s = draw(&finished(AccelOutcome::Failed), wide);
        let long = s
            .texts
            .iter()
            .find(|d| d.text.starts_with("Calibration FAILED: the offsets"))
            .expect("messaggio lungo");
        assert!(long.rows > 1);
        // Le forme ci sono e il controllo le vede: il pulsante contiene il suo testo.
        let s = draw(&in_pose(AccelPose::RightDown, 34.0, 0, None), wide);
        let confirm = find(&s, CONFIRM).rect;
        assert!(s
            .shapes
            .iter()
            .any(|g| matches!(g, Geom::Box(b) if b.contains_rect(confirm))));
        assert!(
            s.shapes
                .iter()
                .filter(|g| matches!(g, Geom::Segs(..)))
                .count()
                > 100
        );
    }

    fn click(at: Pos2) -> Vec<Vec<Event>> {
        let button = |pressed| Event::PointerButton {
            pos: at,
            button: PointerButton::Primary,
            pressed,
            modifiers: Modifiers::NONE,
        };
        vec![
            vec![Event::PointerMoved(at)],
            vec![button(true)],
            vec![button(false)],
            Vec::new(),
        ]
    }

    fn requests(actions: &[Actions]) -> Vec<CalRequest> {
        actions.iter().flat_map(|a| a.requests.clone()).collect()
    }

    /// «Riavvia la FC» del pannello della pagina che ricompare sotto il puntatore
    /// fermo non prende un clic cominciato subito dopo (`calib_ui::guarded_block`);
    /// dopo `banner::CLICK_GUARD` sì.
    #[test]
    fn the_reboot_button_appeared_under_the_pointer_takes_no_early_click() {
        let kind = ThemeKind::Dark;
        let work = WORKS[0];
        let reboot = AccelSnapshot {
            reboot_needed: true,
            board_asks_reboot: true,
            prearm: vec!["PreArm: Accels calibrated requires reboot".to_string()],
            ..ready_board()
        };
        let gcs = Gcs::start(Box::new(|| {}));
        let ctx = context(kind, 1.0);
        let mut page = Accelerometri::new();
        let (scene, _) = page_with(&ctx, &gcs, &mut page, kind, work, &reboot, None, vec![]);
        let at = find(&scene, REBOOT).rect.center();
        // Il pannello sparisce e il puntatore arriva dove stava il pulsante.
        page_with(
            &ctx,
            &gcs,
            &mut page,
            kind,
            work,
            &ready_board(),
            None,
            vec![vec![Event::PointerMoved(at)], Vec::new()],
        );
        let press = |pressed| {
            vec![Event::PointerButton {
                pos: at,
                button: PointerButton::Primary,
                pressed,
                modifiers: Modifiers::NONE,
            }]
        };
        // Ricompare sotto il puntatore: il clic subito dopo non vale.
        let (_, early) = page_with(
            &ctx,
            &gcs,
            &mut page,
            kind,
            work,
            &reboot,
            None,
            vec![press(true), press(false), Vec::new()],
        );
        assert!(!requests(&early).contains(&CalRequest::Reboot));
        // Dopo la guardia (giri da 1/60 s) il clic vale.
        let mut frames = vec![Vec::new(); 40];
        frames.extend([press(true), press(false), Vec::new()]);
        let (_, late) = page_with(&ctx, &gcs, &mut page, kind, work, &reboot, None, frames);
        assert!(requests(&late).contains(&CalRequest::Reboot));
    }

    #[test]
    fn confirm_sends_only_a_ready_pose() {
        for work in WORKS {
            for (snap, sent) in [
                (in_pose(AccelPose::NoseUp, 2.0, 1400, None), true),
                (in_pose(AccelPose::NoseUp, 2.0, 700, None), false),
                (in_pose(AccelPose::NoseUp, 30.0, 1400, None), false),
                (in_pose(AccelPose::NoseUp, 2.0, 1400, Some(false)), false),
            ] {
                let kind = ThemeKind::Light;
                let (scene, _) = page_frames(kind, work, &snap, None, vec![Vec::new()]);
                let at = find(&scene, CONFIRM).rect.center();
                let (_, actions) = page_frames(kind, work, &snap, None, click(at));
                let want =
                    sent.then_some(CalRequest::Accel(AccelRequest::Confirm(AccelPose::NoseUp)));
                assert_eq!(requests(&actions).into_iter().next(), want, "{work:?}");
            }
        }
    }

    fn key(key: Key, pressed: bool, repeat: bool, modifiers: Modifiers) -> Event {
        Event::Key {
            key,
            physical_key: None,
            pressed,
            repeat,
            modifiers,
        }
    }

    /// Le richieste di conferma mandate dalla pagina in quei giri.
    fn confirms(snap: &AccelSnapshot, frames: Vec<Vec<Event>>, open_dialog: bool) -> usize {
        let gcs = Gcs::start(Box::new(|| {}));
        let mut page = Accelerometri::new();
        page.cancel_open = open_dialog;
        let (_, actions) = page_with(
            &context(ThemeKind::Dark, 1.0),
            &gcs,
            &mut page,
            ThemeKind::Dark,
            WORKS[0],
            snap,
            None,
            frames,
        );
        requests(&actions)
            .iter()
            .filter(|r| matches!(r, CalRequest::Accel(AccelRequest::Confirm(_))))
            .count()
    }

    #[test]
    fn enter_confirms_a_ready_pose_and_nothing_else() {
        let none = Modifiers::NONE;
        let press = |m| {
            vec![
                vec![key(Key::Enter, true, false, m)],
                vec![key(Key::Enter, false, false, m)],
            ]
        };
        let ready = in_pose(AccelPose::Level, 1.0, 1400, None);
        assert_eq!(confirms(&ready, press(none), false), 1);
        // Pulsante spento.
        let holding = in_pose(AccelPose::Level, 1.0, 700, None);
        assert_eq!(confirms(&holding, press(none), false), 0);
        // Con un modificatore.
        assert_eq!(confirms(&ready, press(Modifiers::CTRL), false), 0);
        // A finestra aperta.
        assert_eq!(confirms(&ready, press(none), true), 0);
        // Il tasto tenuto giù: la ripetizione non conferma di nuovo.
        let held = vec![
            vec![key(Key::Enter, true, false, none)],
            vec![key(Key::Enter, true, true, none)],
            vec![key(Key::Enter, true, true, none)],
        ];
        assert_eq!(confirms(&ready, held, false), 1);
        // "Conferma posizione" con il fuoco (Tab, il primo controllo della pagina) e
        // Invio tenuto giù: una conferma sola, le ripetizioni non premono di nuovo.
        let tab = |n: usize| {
            (0..n)
                .flat_map(|_| {
                    [
                        vec![key(Key::Tab, true, false, none)],
                        vec![key(Key::Tab, false, false, none)],
                    ]
                })
                .collect::<Vec<_>>()
        };
        let mut held = tab(1);
        held.extend([
            vec![key(Key::Enter, true, false, none)],
            vec![key(Key::Enter, true, true, none)],
            vec![key(Key::Enter, true, true, none)],
            vec![key(Key::Enter, true, true, none)],
            vec![key(Key::Enter, false, false, none)],
        ]);
        assert_eq!(confirms(&ready, held, false), 1);
        // La casella "Conferma da sola" con il fuoco (Tab due volte): la barra
        // spaziatrice è sua e la cambia, nessuna conferma.
        let mut boxed = tab(2);
        boxed.extend([
            vec![key(Key::Space, true, false, none)],
            vec![key(Key::Space, false, false, none)],
        ]);
        let gcs = Gcs::start(Box::new(|| {}));
        let mut page = Accelerometri::new();
        let (_, actions) = page_with(
            &context(ThemeKind::Dark, 1.0),
            &gcs,
            &mut page,
            ThemeKind::Dark,
            WORKS[0],
            &ready,
            None,
            boxed,
        );
        let sent = requests(&actions);
        assert!(
            sent.contains(&CalRequest::Accel(AccelRequest::SetAutoConfirm(true))),
            "la barra spaziatrice non è andata alla casella: {sent:?}"
        );
        assert!(
            !sent
                .iter()
                .any(|r| matches!(r, CalRequest::Accel(AccelRequest::Confirm(_)))),
            "{sent:?}"
        );
    }
    /// Le temperature delle due IMU per 65 s, a 1 Hz, che salgono di
    /// `rate` °C/min; nessuna con `None`.
    fn thermal_page(rate_c_per_min: Option<f32>) -> Accelerometri {
        let mut page = Accelerometri::new();
        if let Some(rate) = rate_c_per_min {
            for s in 0..=65u64 {
                let m = Some(
                    [Some(Imu {
                        at_ms: s * 1000,
                        temp_c: Some(27.0 + rate * s as f32 / 60.0),
                        ..imu([0.0, 0.0, -1000.0])
                    }); 2],
                );
                page.feed(0, m);
            }
        }
        page
    }

    /// La temperatura è un consiglio: ferma, in salita o ancora senza un
    /// minuto di dati l'avvio parte; un disarmo mancato invece blocca.
    #[test]
    fn start_is_pressable_with_every_blocking_condition_true() {
        let gcs = Gcs::start(Box::new(|| {}));
        let armed = AccelSnapshot {
            board: BoardState {
                armed: Some(true),
                ..ready_board().board
            },
            ..ready_board()
        };
        for (name, rate, snap, sent) in [
            ("ferme", Some(0.0), ready_board(), true),
            ("in salita", Some(2.0), ready_board(), true),
            ("senza storia", None, ready_board(), true),
            ("armato", Some(0.0), armed, false),
            ("joypad attivo", Some(0.0), with_pad(), false),
            ("rapporto della bussola", Some(0.0), with_report(), false),
            ("prova dei motori", Some(0.0), with_motors(), false),
        ] {
            let mut page = thermal_page(rate);
            let inp = inputs(&snap, WORKS[0].1);
            let kind = ThemeKind::Dark;
            let (scene, _) = render(kind, WORKS[0].0, vec![Vec::new()], |ui, t| {
                page.draw(ui, t, &inp, &gcs)
            });
            let at = find(&scene, START).rect.center();
            let (_, actions) = render(kind, WORKS[0].0, click(at), |ui, t| {
                page.draw(ui, t, &inp, &gcs)
            });
            assert_eq!(
                requests(&actions).contains(&CalRequest::Accel(AccelRequest::Start)),
                sent,
                "{name}"
            );
        }
    }

    /// Il joypad che comanda la scheda.
    fn with_pad() -> AccelSnapshot {
        AccelSnapshot {
            board: BoardState {
                interlock: gc_core::calib::Interlock {
                    pilot_stream: true,
                    calib_busy: false,
                },
                ..ready_board().board
            },
            ..ready_board()
        }
    }

    /// Un rapporto della bussola che aspetta la decisione.
    fn with_report() -> AccelSnapshot {
        AccelSnapshot {
            board: BoardState {
                mag_report: true,
                ..ready_board().board
            },
            other_busy: Some(Flow::MagReport),
            ..ready_board()
        }
    }

    /// La prova dei motori in corso.
    fn with_motors() -> AccelSnapshot {
        AccelSnapshot {
            other_busy: Some(Flow::Motors),
            ..ready_board()
        }
    }

    /// Gli avvii che il worker rifiuterebbe per il joypad, per il rapporto
    /// della bussola che aspetta o per un'altra procedura sono spenti prima
    /// del clic, con la riga delle condizioni e il motivo accanto al pulsante.
    #[test]
    fn the_joypad_and_the_compass_report_are_said_before_the_click() {
        let kind = ThemeKind::Dark;
        let (scene, _) = page_frames(kind, WORKS[0], &with_pad(), None, vec![Vec::new()]);
        assert!(has(&scene, "Joypad fermo"));
        assert!(has(&scene, "Manca: Joypad fermo"));
        let (scene, _) = page_frames(kind, WORKS[0], &with_report(), None, vec![Vec::new()]);
        assert!(has(&scene, "Nessun rapporto della bussola in attesa"));
        assert!(has(&scene, &CalError::Busy(Flow::MagReport).to_string()));
        let (scene, _) = page_frames(kind, WORKS[0], &with_motors(), None, vec![Vec::new()]);
        assert!(has(&scene, &CalError::Busy(Flow::Motors).to_string()));
        let (scene, _) = page_frames(kind, WORKS[0], &ready_board(), None, vec![Vec::new()]);
        assert!(!has(&scene, "Manca: Joypad fermo"));
        assert!(!has(&scene, &CalError::Busy(Flow::MagReport).to_string()));
    }

    /// Le righe della temperatura con i numeri veri, il consiglio ambra e la
    /// frase che dice che cosa costa partire, alle due finestre, nei due temi,
    /// a ogni scala, con le regole di `testkit::check`.
    #[test]
    fn the_thermal_rows_are_checkable_and_clean() {
        use crate::shell::{BAR_HEIGHT, FOOTER_HEIGHT};
        use crate::testkit::{self, SIZES};
        use eframe::egui::style::ScrollStyle;
        let gcs = Gcs::start(Box::new(|| {}));
        let snap = ready_board();
        let cases = [
            ("ferme", Some(0.0)),
            ("in salita", Some(2.0)),
            ("corte", None),
        ];
        for kind in [ThemeKind::Dark, ThemeKind::Light] {
            let t = tokens(kind);
            for ppp in crate::testkit::SCALES {
                let ctx = testkit::context(kind, ppp);
                for size in SIZES {
                    for (name, rate) in cases {
                        let mut page = thermal_page(rate);
                        let inp = inputs(&snap, size.y - BAR_HEIGHT - FOOTER_HEIGHT - 40.0);
                        let shot = testkit::draw(&ctx, size, ScrollStyle::solid(), |ui| {
                            page.draw(ui, &t, &inp, &gcs);
                        });
                        let case = testkit::case(size, kind, ppp, name);
                        testkit::check(&shot, &case);
                        let all: String = shot
                            .texts
                            .iter()
                            .map(|d| d.text.as_str())
                            .collect::<Vec<_>>()
                            .join("\n");
                        let has = |s: &str| all.contains(s);
                        assert!(
                            !has("Manca: Temperatura"),
                            "{case}: la temperatura non blocca"
                        );
                        let advised = rate == Some(2.0);
                        assert_eq!(has(conditions::THERMAL_COST), advised, "{case}");
                        assert_eq!(has(&ADVICE.to_uppercase()), advised, "{case}");
                        let numbers = match rate {
                            Some(0.0) => {
                                "da 27,0 a 27,0 °C in 1 min 00 s · 0,00 °C/min · 61 campioni"
                            }
                            Some(_) => {
                                "consigliato aspettare · da 27,2 a 29,2 °C in 1 min 00 s · \
                                 2,00 °C/min · 61 campioni"
                            }
                            None => "38,6 °C · — °C/min · 0 s di dati su 60",
                        };
                        assert!(has(numbers), "{case}: {numbers}");
                    }
                }
            }
        }
    }

    /// Il percorso dei dati: `poll` gira per ogni pagina a ogni giro (non solo
    /// per quella aperta), quindi la storia non invecchia mentre la pagina è
    /// chiusa. Un silenzio del collegamento o la telemetria delle IMU scaduta
    /// non lasciano dentro i campioni di prima: al ritorno l'ora della scheda
    /// è avanti di più di 5 s e la storia riparte.
    #[test]
    fn a_silence_or_expired_imu_restarts_the_history() {
        let sample = |at_ms, c| Imu {
            at_ms,
            temp_c: Some(c),
            ..imu([0.0, 0.0, -1000.0])
        };
        let mut page = Accelerometri::new();
        for s in 0..=65u64 {
            page.feed(0, Some([Some(sample(s * 1000, 25.0 + s as f32 * 0.05)); 2]));
        }
        assert_eq!(page.thermal[0].stable(), Some(false));
        // Collegamento perso: niente entra.
        for _ in 0..100 {
            page.feed(0, None);
        }
        // IMU scadute a collegamento vivo: niente entra.
        page.feed(0, Some([None, None]));
        page.feed(
            0,
            Some([Some(sample(95_000, 30.0)), Some(sample(95_000, 31.0))]),
        );
        for trend in &page.thermal {
            assert_eq!(trend.span().map(|s| s.samples), Some(1));
        }
        assert_eq!(page.thermal[1].span().map(|s| s.from_c), Some(31.0));
    }

    #[test]
    fn a_refusal_goes_away_when_the_phase_changes() {
        let gcs = Gcs::start(Box::new(|| {}));
        let ctx = context(ThemeKind::Dark, 1.0);
        let mut page = Accelerometri::new();
        let first = in_pose(AccelPose::Level, 1.0, 1400, Some(false));
        let (scene, _) = page_with(
            &ctx,
            &gcs,
            &mut page,
            ThemeKind::Dark,
            WORKS[0],
            &first,
            Some(&CalError::AlreadyConfirmed),
            vec![Vec::new()],
        );
        assert!(has(&scene, &CalError::AlreadyConfirmed.to_string()));
        // La scheda chiede la posa dopo: il rifiuto di prima non si vede più.
        let mut next = in_pose(AccelPose::LeftDown, 34.0, 0, None);
        next.refusals = first.refusals.clone();
        next.refusals.push(Refusal {
            at: Instant::now(),
            error: CalError::AlreadyConfirmed,
        });
        let inp = inputs(&next, WORKS[0].1);
        let (scene, _) = render_in(
            &ctx,
            ThemeKind::Dark,
            WORKS[0].0,
            vec![Vec::new()],
            |ui, t| page.draw(ui, t, &inp, &gcs),
        );
        assert!(!has(&scene, &CalError::AlreadyConfirmed.to_string()));
    }

    #[test]
    fn the_dialog_pauses_auto_confirm_and_closes_with_the_session() {
        let gcs = Gcs::start(Box::new(|| {}));
        let ctx = context(ThemeKind::Dark, 1.0);
        let mut page = Accelerometri::new();
        let mut snap = in_pose(AccelPose::LeftDown, 34.0, 0, None);
        snap.accel.auto_confirm = true;
        // "Annulla (riavvia la FC)": la finestra si apre e la conferma automatica
        // si sospende.
        let (scene, _) = page_with(
            &ctx,
            &gcs,
            &mut page,
            ThemeKind::Dark,
            WORKS[0],
            &snap,
            None,
            vec![Vec::new()],
        );
        let at = find(&scene, stage::CANCEL).rect.center();
        let (_, actions) = page_with(
            &ctx,
            &gcs,
            &mut page,
            ThemeKind::Dark,
            WORKS[0],
            &snap,
            None,
            click(at),
        );
        assert!(page.cancel_open);
        assert!(
            requests(&actions).contains(&CalRequest::Accel(AccelRequest::SetAutoConfirm(false)))
        );
        // "Continua la calibrazione": si chiude e la conferma automatica torna.
        snap.accel.auto_confirm = false;
        let (scene, _) = page_with(
            &ctx,
            &gcs,
            &mut page,
            ThemeKind::Dark,
            WORKS[0],
            &snap,
            None,
            vec![Vec::new()],
        );
        let at = find(&scene, CONTINUE).rect.center();
        let (_, actions) = page_with(
            &ctx,
            &gcs,
            &mut page,
            ThemeKind::Dark,
            WORKS[0],
            &snap,
            None,
            click(at),
        );
        assert!(!page.cancel_open);
        assert!(requests(&actions).contains(&CalRequest::Accel(AccelRequest::SetAutoConfirm(true))));
        // Aperta, e la sessione finisce: si chiude da sola.
        page.cancel_open = true;
        let done = finished(AccelOutcome::Interrupted(InterruptCause::Silence));
        let (scene, _) = page_with(
            &ctx,
            &gcs,
            &mut page,
            ThemeKind::Dark,
            WORKS[0],
            &done,
            None,
            vec![Vec::new()],
        );
        assert!(!page.cancel_open);
        assert!(!has(&scene, CANCEL_TEXT));
    }

    #[test]
    fn the_cancel_dialog_reboots_only_with_the_props() {
        let gcs = Gcs::start(Box::new(|| {}));
        let snap = in_pose(AccelPose::LeftDown, 34.0, 0, None);
        for props in [false, true] {
            let s = AccelSnapshot {
                board: BoardState {
                    props_removed: props,
                    ..snap.clone().board
                },
                ..snap.clone()
            };
            for kind in [ThemeKind::Dark, ThemeKind::Light] {
                let (scene, _) = render(kind, DIALOG_WIDTH, vec![Vec::new()], |ui, t| {
                    let mut out = Actions::default();
                    cancel_body(ui, t, &s, &gcs, &mut out, None);
                });
                assert_clean(&scene, DIALOG_WIDTH, "annulla");
                find(&scene, CANCEL_TEXT);
                find(&scene, CONTINUE);
                find(&scene, REBOOT);
                assert_eq!(has(&scene, "Manca: Eliche tolte"), !props);
                let at = find(&scene, REBOOT).rect.center();
                let (_, sent) = render(kind, DIALOG_WIDTH, click(at), |ui, t| {
                    let mut out = Actions::default();
                    cancel_body(ui, t, &s, &gcs, &mut out, None);
                    out
                });
                assert_eq!(
                    requests(&sent).contains(&CalRequest::Reboot),
                    props,
                    "eliche {props}"
                );
            }
        }
    }

    // ---- La posa in 3D ----

    /// L'angolo massimo della posa: quello del core.
    fn limit(pose: AccelPose) -> f64 {
        gc_core::calc::pose::limit_deg(pose, &gc_core::calc::pose::PROCEDURE)
    }

    /// Gli stati della posa in 3D: ognuna delle sei pose lontana (60°), vicina
    /// ma fuori soglia (3° oltre) e in posizione (1° dentro), e la posa senza
    /// assetto (IMU non fresca). Prima dell'avvio («pronta»), senza
    /// collegamento e a sessione riuscita sono già fra le fasi.
    fn guide_phases() -> Vec<(String, AccelSnapshot)> {
        let mut out = Vec::new();
        for pose in AccelPose::ALL {
            let l = limit(pose);
            out.push((
                format!("guida {pose:?} lontana"),
                in_pose(pose, 60.0, 0, None),
            ));
            out.push((
                format!("guida {pose:?} vicina"),
                in_pose(pose, l + 3.0, 0, None),
            ));
            out.push((
                format!("guida {pose:?} in posizione"),
                in_pose(pose, l - 1.0, 1400, None),
            ));
        }
        let mut stale = in_pose(AccelPose::RightDown, 3.0, 0, None);
        stale.accel.imu_live = [false; 2];
        out.push(("guida senza assetto".to_string(), stale));
        out
    }

    /// Due testi sulla stessa riga: si sovrappongono in altezza.
    fn same_row(a: Rect, b: Rect) -> bool {
        a.top() < b.bottom() && b.top() < a.bottom()
    }

    /// Le due larghezze della pagina: con la colonna di supporto accanto e
    /// impilata.
    const SIDE_WORK: (f32, f32) = WORKS[0];
    const STACKED_WORK: (f32, f32) = WORKS[2];

    /// La frase e l'angolo della posa in 3D su `snap`, nelle due disposizioni.
    fn guide_says(snap: &AccelSnapshot, work: (f32, f32)) -> (Scene, bool) {
        let (scene, _) = page_frames(ThemeKind::Dark, work, snap, None, vec![Vec::new()]);
        let titled = has(&scene, guide::TITLE);
        (scene, titled)
    }

    /// La frase dice la posa intera da lontano, la parte da abbassare da
    /// vicino, «In posizione» con la spunta dentro la soglia del core (la
    /// stessa della conferma), e che mancano i dati degli accelerometri senza dati freschi; con
    /// la colonna di supporto accanto la guida è nel suo pannello, impilata è
    /// nella zona di disegno della posa al posto della scena.
    #[test]
    fn the_guide_says_where_to_turn() {
        use gc_core::calc::pose_guide::{BodyPart, GuideKey};
        for pose in AccelPose::ALL {
            let l = limit(pose);
            // `tilted_mg` porta la misura verso +X (in piano, a pancia in su) o
            // +Z: il giù va verso la coda o il dorso, e si abbassa l'opposto.
            let part = if pose.expected_mg()[2].abs() > 0.5 {
                BodyPart::Nose
            } else {
                BodyPart::Belly
            };
            let cases = [
                (60.0, GuideKey::TurnTo(pose).sentence()),
                (l + 0.3, GuideKey::Lower(part).sentence()),
                (l - 0.3, GuideKey::InPosition.sentence()),
            ];
            for (deg, sentence) in cases {
                for work in [SIDE_WORK, STACKED_WORK] {
                    let (scene, titled) = guide_says(&in_pose(pose, deg, 0, None), work);
                    let what = format!("{pose:?} {deg}° {work:?}");
                    assert!(has(&scene, sentence), "{what}: «{sentence}»");
                    assert_eq!(
                        has(&scene, GuideKey::InPosition.sentence()),
                        deg <= l,
                        "{what}: «In posizione» solo dentro la soglia"
                    );
                    let angle = format!("{}°", num(Some(deg), 1));
                    assert!(has(&scene, &angle), "{what}: angolo {angle}");
                    // Impilata, la guida sta nella zona di disegno e la scena no.
                    assert_eq!(titled, work == SIDE_WORK, "{what}: pannello");
                    assert_eq!(has(&scene, "gravità attesa"), work == SIDE_WORK, "{what}");
                }
            }
        }
        // Senza dati freschi: niente fantasma, la frase lo dice e l'angolo è «—».
        let mut stale = in_pose(AccelPose::Back, 3.0, 0, None);
        stale.accel.imu_live = [false, true];
        let (scene, _) = guide_says(&stale, SIDE_WORK);
        let line = find(&scene, GuideKey::NoAttitude.sentence()).rect;
        assert!(
            scene
                .texts
                .iter()
                .any(|d| d.text == crate::fmt::MISSING && same_row(d.rect, line)),
            "«—» nella cella dell'angolo"
        );
        // Prima dell'avvio la posa è la prima, in piano, dal RAW_IMU del veicolo.
        let (scene, titled) = guide_says(&ready_board(), SIDE_WORK);
        assert!(titled && has(&scene, GuideKey::InPosition.sentence()));
        let mut tilted = ready_board();
        tilted.imu[0] = Some(imu(tilted_mg(AccelPose::Level, 30.0)));
        let (scene, _) = guide_says(&tilted, SIDE_WORK);
        assert!(has(&scene, GuideKey::Lower(BodyPart::Nose).sentence()));
        assert!(has(&scene, "30,0°"));
        // Senza collegamento l'ultimo campione non vale.
        let mut off = tilted.clone();
        off.board.connected = false;
        let (scene, _) = guide_says(&off, SIDE_WORK);
        assert!(has(&scene, GuideKey::NoAttitude.sentence()));
        // Finita bene: niente da girare.
        let (scene, _) = guide_says(&finished(AccelOutcome::Success), SIDE_WORK);
        assert!(has(&scene, guide::ALL_DONE));
    }

    /// La sessione in `pose` con la IMU 1 a `a1` gradi dalla posa e la IMU 2 a
    /// `a2`, ferme da 1400 ms.
    fn two_imus(pose: AccelPose, a1: f64, a2: f64) -> AccelSnapshot {
        let mut s = in_pose(pose, a1, 1400, None);
        if let Some(v) = s.accel.verdict.as_mut() {
            let c = &mut v.imu[1];
            c.mean_mg = Some(tilted_mg(pose, a2));
            c.angle_deg = Some(a2);
            c.angle_ok = a2 <= limit(pose);
        }
        s
    }

    /// La guida dice «In posizione» e mostra la spunta solo quando la conferma
    /// può passare sull'angolo, cioè con tutte e due le IMU dentro la soglia: con
    /// la IMU 1 a 14° e la IMU 2 a 16° su un fianco (soglia 15°) niente spunta,
    /// la cella mostra 16° (la peggiore) e le parole dicono quale IMU; la frase
    /// della riga di supporto e quella della guida si accordano.
    #[test]
    fn the_guide_agrees_with_the_confirmation_on_both_imus() {
        use gc_core::calc::pose_guide::GuideKey;
        let pose = AccelPose::RightDown;
        assert_eq!(limit(pose), 15.0);
        let (scene, _) = guide_says(&two_imus(pose, 14.0, 16.0), SIDE_WORK);
        assert!(
            !has(&scene, GuideKey::InPosition.sentence()),
            "niente «In posizione»"
        );
        assert!(has(&scene, "Ruota ancora di 16°"), "la riga di supporto");
        assert!(has(&scene, "16,0°"), "la cella mostra la peggiore");
        assert!(!has(&scene, "14,0°") || has(&scene, "IMU 1: 14,0°"));
        assert!(has(
            &scene,
            "Angolo dell'IMU 2, la più lontana (IMU 1: 14,0°)"
        ));
        // Dall'altra parte: la IMU 1 è la peggiore.
        let (scene, _) = guide_says(&two_imus(pose, 16.0, 14.0), SIDE_WORK);
        assert!(!has(&scene, GuideKey::InPosition.sentence()));
        assert!(has(
            &scene,
            "Angolo dell'IMU 1, la più lontana (IMU 2: 14,0°)"
        ));
        // Tutte e due dentro (e vicine): «In posizione» e nessuna nota.
        let (scene, _) = guide_says(&two_imus(pose, 14.0, 14.5), SIDE_WORK);
        assert!(has(&scene, GuideKey::InPosition.sentence()));
        assert!(has(&scene, "14,5°") && !has(&scene, "più lontana"));
        // Una IMU senza angolo blocca la conferma: mai la spunta.
        let mut blind = two_imus(pose, 5.0, 5.0);
        if let Some(v) = blind.accel.verdict.as_mut() {
            v.imu[1].angle_ok = false;
            v.imu[1].angle_deg = None;
        }
        let (scene, _) = guide_says(&blind, SIDE_WORK);
        assert!(!has(&scene, GuideKey::InPosition.sentence()));
    }

    /// Una riga fissa dice che il fantasma si assesta a drone fermo: c'è con il
    /// fantasma, e non sposta niente senza.
    #[test]
    fn the_guide_says_the_ghost_settles() {
        let (scene, _) = guide_says(&in_pose(AccelPose::Level, 30.0, 0, None), SIDE_WORK);
        assert!(has(&scene, guide::SETTLE));
        let mut stale = in_pose(AccelPose::Level, 30.0, 0, None);
        stale.accel.imu_live = [false; 2];
        let (scene, _) = guide_says(&stale, SIDE_WORK);
        assert!(!has(&scene, guide::SETTLE));
        assert!(has(&scene, "Mancano i dati degli accelerometri"));
    }

    /// I posti della posa in 3D non cambiano con lo stato: titolo, frase (dove
    /// comincia), cella dell'angolo (dove finisce) e legenda stanno dove stavano,
    /// a ogni larghezza; cambiano solo le parole e il valore.
    #[test]
    fn the_guide_keeps_its_places() {
        use gc_core::calc::pose_guide::GuideKey;
        let sentences: Vec<&str> = GuideKey::all()
            .into_iter()
            .map(GuideKey::sentence)
            .chain([guide::ALL_DONE])
            .collect();
        for work in WORKS.into_iter().chain([TIGHT, NOTICED]) {
            let mut seen: Vec<(String, Rect)> = Vec::new();
            let mut states = guide_phases();
            if cal_layout(work.0) != CalLayout::Stacked {
                // Impilata, fuori dalla posa la guida sta nel suo pannello in
                // fondo alla pagina: un altro posto, provato a parte.
                states.push(("pronta".to_string(), ready_board()));
                states.push(("riuscita".to_string(), finished(AccelOutcome::Success)));
            }
            let mut sentence_at: Option<Pos2> = None;
            let mut angle_right: Option<f32> = None;
            for (name, snap) in states {
                let (scene, _) = guide_says(&snap, work);
                let what = format!("{work:?} {name}");
                for label in [guide::TITLE, guide::LEGEND_TARGET, guide::LEGEND_GHOST] {
                    let Some(d) = scene.texts.iter().find(|d| d.text == label) else {
                        continue;
                    };
                    match seen.iter().find(|(l, _)| l == label) {
                        Some((_, r)) => assert_eq!(*r, d.rect, "{what}: «{label}» spostato"),
                        None => seen.push((label.to_string(), d.rect)),
                    }
                }
                let Some(line) = scene
                    .texts
                    .iter()
                    .find(|d| sentences.contains(&d.text.as_str()))
                else {
                    panic!("{what}: frase della guida");
                };
                // Il primo carattere può cominciare un punto più in là (il suo
                // margine nel carattere): la frase comincia nello stesso posto.
                let at = *sentence_at.get_or_insert(line.rect.min);
                assert!(
                    (at.x - line.rect.min.x).abs() <= 1.0 && at.y == line.rect.min.y,
                    "{what}: la frase si sposta da {at:?} a {:?}",
                    line.rect.min
                );
                let cell = scene.texts.iter().find(|d| {
                    same_row(d.rect, line.rect)
                        && d.rect.left() > line.rect.right()
                        && d.text.ends_with('°')
                });
                if let Some(cell) = cell {
                    let right = *angle_right.get_or_insert(cell.rect.right());
                    assert!(
                        // Allineato a destra: mezzo punto di arrotondamento.
                        (right - cell.rect.right()).abs() <= 0.5,
                        "{what}: angolo «{}» {:?}, prima finiva a {right}",
                        cell.text,
                        cell.rect
                    );
                }
            }
        }
    }

    /// Lo stesso ingresso dà lo stesso disegno, forma per forma, in ogni stato
    /// della posa in 3D e nelle due disposizioni: niente si muove da solo, il
    /// disegno cambia solo quando cambia l'assetto o la fase.
    #[test]
    fn the_guide_draws_the_same_frame_for_the_same_input() {
        let t = tokens(ThemeKind::Dark);
        let gcs = Gcs::start(Box::new(|| {}));
        let mut states = guide_phases();
        states.push(("pronta".to_string(), ready_board()));
        states.push(("riuscita".to_string(), finished(AccelOutcome::Success)));
        for (name, snap) in states {
            for work in [SIDE_WORK, STACKED_WORK] {
                let ctx = context(ThemeKind::Dark, 1.0);
                let mut page = Accelerometri::new();
                let inp = inputs(&snap, work.1);
                let frames: Vec<String> = (0..4)
                    .map(|_| {
                        let input = RawInput {
                            screen_rect: Some(SCREEN),
                            ..Default::default()
                        };
                        let mut out = ctx.run_ui(input, |ui| {
                            ui.scope_builder(UiBuilder::new().max_rect(column(work.0)), |ui| {
                                page.draw(ui, &t, &inp, &gcs)
                            });
                        });
                        out.textures_delta.clear();
                        format!("{:?}", out.shapes)
                    })
                    .collect();
                for n in 2..frames.len() {
                    assert!(frames[n] == frames[1], "{name} {work:?}: giro {n} diverso");
                }
            }
        }
    }
}
