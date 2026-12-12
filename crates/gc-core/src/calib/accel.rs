//! Accelerometri (sei pose), livello e giroscopi: la macchina del protocollo
//! (`AccelCal`, senza I/O, con istanti espliciti) e il suo lato nel worker
//! (`AccelLink`: monitor della posa, arrivi delle IMU, riavvii).
//!
//! La scheda guida la sessione: chiede una posa alla volta con un COMMAND_LONG
//! `MAV_CMD_ACCELCAL_VEHICLE_POS` ripetuto quando ne è passato più di 1 s
//! (a passi di 10 Hz: circa ogni 1,1 s), e G-Controller
//! risponde con lo stesso comando e la stessa posa (l'eco) solo quando la
//! posa è verificata dal vivo su tutte e due le IMU.
//!
//! I fatti del firmware dietro questo modulo sono stati letti su ArduPilot
//! `master` (4.8.0-dev, la versione della scheda), in
//! `GCS_MAVLink/GCS_Common.cpp`, `AP_AccelCal/AP_AccelCal.cpp`,
//! `AP_AccelCal/AccelCalibrator.cpp` e `AP_InertialSensor.cpp`; dove master e
//! la 4.7.3 differiscono vale master. Ogni tempo qui è un fatto del firmware
//! (detto con la sua fonte) o una scelta della procedura (detta con il
//! motivo).
//!
//! **L'esito viene dai valori del protocollo, mai dai testi.** La riuscita e
//! il fallimento delle sei pose sono il `param1` 16777215 o 16777216 della
//! richiesta della scheda; il livello e i giroscopi sono il risultato del loro
//! ACK. Dei testi il worker legge solo «Trim OK:» (il trim del livello, dato
//! in più: senza, l'esito resta quello dell'ACK); i testi di fine
//! («Calibration successful», «Calibration FAILED») la pagina li mostra come
//! messaggio, non come esito.
//!
//! **La conferma della livella vale per una sessione sola:** ogni procedura
//! nuova (avvio, ripresa, livello, giroscopi, `Clear`) comincia senza.

use std::time::{Duration, Instant, SystemTime};

use mavlink::dialects::ardupilotmega::{
    MavCmd, MavMessage, MavResult, COMMAND_ACK_DATA, COMMAND_LONG_DATA,
};

use super::{command_long, CalError, Flow};
use crate::calc::pose::{parse_trim_ok, AccelPose, ImuSample, PoseMonitor, PoseVerdict, PROCEDURE};
use crate::calc::V3;

/// Attesa dell'ACK dell'avvio, del livello e dei giroscopi, senza ripetere
/// (scelta della procedura). Il fatto: il gestore di
/// `MAV_CMD_PREFLIGHT_CALIBRATION` calibra i giroscopi prima di rispondere;
/// se non convergono (il drone mosso) rinuncia dopo almeno 30,275 s, uguale
/// per avvio, giroscopi e livello (`calib::firmware::GYRO_CAL_GIVE_UP`;
/// `EXPECT_DELAY_MS(30000)` è solo l'avviso al watchdog), più il lavoro
/// MAVLink della scheda, non misurato. Il margine vero fino ai 35 s è quindi
/// al più 4,725 s per tutti e tre, meno quel lavoro: la misura è nell'elenco
/// del banco. Oltre,
/// l'esito è `NoAck` invece di FAILED, e `NO_ACK_QUIET` copre una risposta in
/// ritardo.
pub const ACK_WAIT: Duration = Duration::from_secs(35);

/// La stessa posa richiesta di nuovo più di 1,5 s dopo l'eco: l'eco si è
/// perso e la posa si può confermare di nuovo (scelta della procedura). Il
/// fatto: la scheda ripete la richiesta quando ne è passato più di 1 s
/// (`AP_ACCELCAL_POSITION_REQUEST_INTERVAL_MS` in `AP_AccelCal::update`,
/// chiamato a 10 Hz da `AP_Vehicle::accel_cal_update`: in pratica circa
/// 1,1 s) e, con l'eco accettato, non chiede più quella posa (campiona 0,5 s
/// e passa alla dopo). La scelta: più di un intervallo, meno di due.
pub const ECHO_LOST_AFTER: Duration = Duration::from_millis(1500);

/// Senza richieste della scheda per 5 s a collegamento vivo la sessione è
/// interrotta (scelta della procedura). Il fatto: in una sessione viva la
/// scheda chiede la posa circa ogni 1,1 s (vedi `ECHO_LOST_AFTER`), salvo il
/// campionamento (al più 1,5 s, `AccelCalibrator::check_for_timeout`). La
/// scelta: qualche richiesta persa di fila non chiude la sessione.
pub const SILENCE_LIMIT: Duration = Duration::from_secs(5);

/// Il firmware rifiuta il livello (`TEMPORARILY_REJECTED`) per 5 s dopo un
/// altro livello arrivato oltre i giroscopi, riuscito o fallito nel trim, e
/// per i primi 5 s dopo l'accensione: `AP_InertialSensor::calibrate_trim`
/// confronta con `last_accel_cal_ms`, che scrivono solo `calibrate_trim` (dopo
/// i giroscopi; un livello fallito nei giroscopi non lo scrive) e
/// `simple_accel_cal`, e che parte da 0 (master 4.8.0-dev, fatto 3). Le sei
/// pose non lo scrivono: dopo di loro il livello non aspetta questo. Il worker
/// conta dalla fine di ogni livello che ha visto, anche fallito nei giroscopi
/// o senza ACK, e dal riavvio riconosciuto (che viene dopo l'accensione): il
/// lato severo.
pub const LEVEL_AFTER_LEVEL: Duration = Duration::from_secs(5);

/// Uno STATUSTEXT «Trim OK» arrivato entro 2 s dall'ACK del livello vale
/// ancora per quel livello; e per 2 s dalla riuscita delle sei pose un
/// livello non parte (`TrimPending`), perché il «Trim OK» delle sei pose può
/// ancora arrivare e il livello lo prenderebbe per suo. Scelta della
/// procedura. Il fatto: il testo parte da una coda della scheda, mentre ACK e
/// richieste partono subito, così può arrivare dopo l'ACK del livello
/// (l'ordine sul filo è a confidenza media, da confermare al banco) e dopo la
/// prima fine delle sei pose; con `INS_TRIM_OPTION` = 1 le sei pose riuscite
/// lo mandano (`AP_InertialSensor::_acal_save_calibrations`, master
/// 4.8.0-dev).
pub const TRIM_AFTER_ACK: Duration = Duration::from_secs(2);

/// Dopo un comando di calibrazione rimasto senza ACK (`NoAck`), un altro
/// avvio aspetta 3 s: gli ACK si riconoscono solo dal comando, e una
/// risposta in ritardo a quello di prima passerebbe per quella del nuovo
/// (scelta della procedura).
pub const NO_ACK_QUIET: Duration = Duration::from_secs(3);

/// `param1` della fine riuscita della sessione.
const ACCELCAL_SUCCESS: f32 = 16_777_215.0;
/// `param1` della fine fallita della sessione.
const ACCELCAL_FAILED: f32 = 16_777_216.0;

/// Le richieste della pagina degli accelerometri al worker
/// (`CalRequest::Accel`).
#[derive(Debug, Clone, PartialEq)]
pub enum AccelRequest {
    /// Avvia le sei pose (`MAV_CMD_PREFLIGHT_CALIBRATION`, param5 = 1).
    Start,
    /// Conferma la posa richiesta dalla scheda: parte l'eco, se la posa è
    /// verificata adesso.
    Confirm(AccelPose),
    /// Conferma automatica della posa appena è verificata.
    SetAutoConfirm(bool),
    /// Il piano è stato controllato con la livella (osservazione
    /// dell'operatore).
    SetLevelChecked(bool),
    /// Avvia il livello (param5 = 2).
    StartLevel,
    /// Avvia i giroscopi (param1 = 1).
    StartGyro,
    /// Rimette `Idle` dopo una fine; rifiutata mentre una procedura è in
    /// corso.
    Clear,
}

/// Come è finita una procedura.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum AccelOutcome {
    /// La scheda ha mandato 16777215: le sei pose sono riuscite.
    Success,
    /// La scheda ha mandato 16777216: le sei pose sono fallite.
    Failed,
    /// L'avvio delle sei pose è stato rifiutato con questo risultato.
    Refused(MavResult),
    /// Nessun ACK entro `ACK_WAIT`.
    NoAck,
    /// La procedura è stata interrotta, con il motivo.
    Interrupted(InterruptCause),
    /// Il livello, con il risultato dell'ACK e il trim dello STATUSTEXT
    /// "Trim OK" (gradi, rollio e beccheggio), se è arrivato.
    Level {
        result: MavResult,
        trim_deg: Option<(f32, f32)>,
    },
    /// I giroscopi, con il risultato dell'ACK.
    Gyro(MavResult),
}

/// Perché una procedura è stata interrotta.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum InterruptCause {
    /// La scheda è ripartita (riconosciuto dal worker o dal tempo delle
    /// IMU).
    BoardRestart,
    /// Nessuna richiesta della scheda per `SILENCE_LIMIT` a collegamento
    /// vivo.
    Silence,
}

impl InterruptCause {
    /// Il motivo per l'utente.
    pub fn text(self) -> &'static str {
        match self {
            InterruptCause::BoardRestart => {
                "Calibrazione interrotta: la scheda è ripartita e ha perso le pose confermate"
            }
            InterruptCause::Silence => {
                "Calibrazione interrotta: nessuna richiesta dalla scheda per 5 s a \
                 collegamento vivo (scelta della procedura)"
            }
        }
    }
}

/// La fase delle procedure di questa pagina.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub enum AccelPhase {
    #[default]
    Idle,
    /// Avvio delle sei pose mandato, in attesa dell'ACK.
    Starting {
        since: Instant,
    },
    /// ACK ACCEPTED, in attesa della prima richiesta.
    WaitingFirstPose,
    /// La scheda chiede `pose`. `echoed_at`: quando è partito l'eco;
    /// `sampling`: l'eco ha avuto l'ACK ACCEPTED e la scheda campiona.
    Pose {
        pose: AccelPose,
        echoed_at: Option<Instant>,
        sampling: bool,
    },
    /// Livello mandato, in attesa dell'ACK.
    Level {
        since: Instant,
    },
    /// Giroscopi mandati, in attesa dell'ACK.
    Gyro {
        since: Instant,
    },
    Finished(AccelOutcome),
}

impl AccelPhase {
    /// La procedura in corso in questa fase, che blocca l'avvio delle altre.
    pub fn flow(&self) -> Option<Flow> {
        match self {
            AccelPhase::Starting { .. }
            | AccelPhase::WaitingFirstPose
            | AccelPhase::Pose { .. } => Some(Flow::Accel),
            AccelPhase::Level { .. } => Some(Flow::Level),
            AccelPhase::Gyro { .. } => Some(Flow::Gyro),
            AccelPhase::Idle | AccelPhase::Finished(_) => None,
        }
    }
}

/// Lo stato degli accelerometri pubblicato in `CalState::accel`.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct AccelView {
    pub phase: AccelPhase,
    /// Le pose passate nella sessione: la scheda è andata alla posa dopo, o
    /// ha chiuso con la riuscita.
    pub done: Vec<AccelPose>,
    /// La sessione è stata ripresa da una richiesta arrivata senza un avvio
    /// di G-Controller (dopo una fine o dopo `Clear`).
    pub reattached: bool,
    /// Il verdetto sulla posa richiesta; `None` fuori da `Pose`. È pronto
    /// solo con dati freschi di tutte e due le IMU (vedi `imu_live`).
    pub verdict: Option<PoseVerdict>,
    pub auto_confirm: bool,
    /// Osservazione dell'operatore: il piano è stato controllato con la
    /// livella.
    pub level_checked: bool,
    /// Quando è cominciata la procedura (avvio o ripresa).
    pub started_at: Option<SystemTime>,
    /// Quando è finita.
    pub finished_at: Option<Instant>,
    /// Per ciascuna IMU (RAW_IMU, SCALED_IMU2): è arrivato un campione negli
    /// ultimi 500 ms (tolleranza della procedura). Con una IMU ferma la posa
    /// non è mai pronta.
    pub imu_live: [bool; 2],
    /// Segno di cambio, non un numero da mostrare: cambia a ogni riavvio
    /// della scheda riconosciuto dal worker (dall'orologio della scheda, vedi
    /// `link::BootClock`) e quando la scheda si rivela un'altra
    /// (`LinkStats::board_changes`), e anche con `Disconnect` e `Connect`
    /// (la scheda dopo può essere un'altra). Non torna mai al valore di prima.
    /// Chi tiene un andamento della temperatura lo azzera quando cambia.
    pub restart_epoch: u32,
    /// La fine dell'ultima riuscita delle sei pose che aspetta ancora un
    /// riavvio della scheda: i valori nuovi valgono solo dopo. Resta dopo
    /// `Clear`, dopo un'altra sessione, a collegamento perso e quando un
    /// collegamento TCP si riapre da solo con la stessa scheda; la chiude un
    /// riavvio della scheda riconosciuto dal worker. La dimenticano il `reset`
    /// del collegamento ("Scollega", "Collega", un collegamento UDP che
    /// fallisce) e la scheda che si rivela un'altra (`LinkStats::board_changes`:
    /// un altro sistema o componente, un altro UID, o un'identità che non si
    /// può dimostrare). Un riavvio che il worker non riconosce (quasi sempre
    /// quello durante `Lost`, dopo cui l'orologio della scheda si segue da
    /// capo) la lascia: la pagina continua a dire che il riavvio serve, con
    /// parole sue, finché non torna la scheda dopo il comando di riavvio
    /// (`RebootTrack::back`).
    pub success_needs_reboot: Option<Instant>,
    /// Dopo l'ultima riuscita la scheda si è riavviata (riconosciuto dal
    /// worker): i valori nuovi sono in uso.
    pub restarted_after_success: bool,
    /// L'ultimo riavvio della scheda riconosciuto dal worker, sul suo
    /// orologio: il primo segno del nuovo avvio (il primo `time_boot_ms` tornato
    /// indietro, vedi `link::BootClock`), lo stesso istante da cui il veicolo
    /// tiene i testi (`Vehicle::restart`). I testi ricevuti da lì in poi sono
    /// dell'accensione nuova; quelli prima sono dell'accensione di prima, e il
    /// veicolo li ha già tolti.
    pub restarted_at: Option<Instant>,
}

/// La macchina del protocollo, senza I/O: ogni metodo che manda qualcosa
/// restituisce il messaggio, e chi lo manda, se l'invio fallisce, rimette lo
/// stato di prima (la macchina si copia).
#[derive(Debug, Clone, Default)]
pub struct AccelCal {
    phase: AccelPhase,
    done: Vec<AccelPose>,
    reattached: bool,
    auto_confirm: bool,
    level_checked: bool,
    started_at: Option<SystemTime>,
    finished_at: Option<Instant>,
    /// Da qui il firmware rifiuta il livello per `LEVEL_AFTER_LEVEL`: la
    /// fine dell'ultimo livello o il riavvio riconosciuto, il più recente.
    level_blocked_from: Option<Instant>,
    /// Le medie delle due IMU all'eco della posa in corso.
    echo_means: Option<[V3; 2]>,
    /// Le medie delle pose passate con un eco di G-Controller, per la
    /// separazione.
    confirmed_means: Vec<[V3; 2]>,
    /// Il silenzio delle richieste, contato solo a collegamento vivo.
    silence: Duration,
    /// L'ultimo `tick` o l'ultima richiesta, da cui si conta il silenzio.
    last_tick: Option<Instant>,
    /// Il trim dello STATUSTEXT "Trim OK" visto durante il livello.
    trim_deg: Option<(f32, f32)>,
    /// L'ultimo eco rifiutato dalla scheda: la conferma automatica aspetta
    /// `ECHO_LOST_AFTER` prima di riprovare.
    echo_refused_at: Option<Instant>,
    /// L'ultima fine senza ACK (`NO_ACK_QUIET`).
    no_ack_at: Option<Instant>,
    /// La riuscita delle sei pose: il suo «Trim OK» può ancora arrivare per
    /// `TRIM_AFTER_ACK`, e intanto un livello non parte.
    trim_wait_from: Option<Instant>,
    /// Aumenta a ogni nuova posa richiesta: il monitor della posa riparte.
    request: u64,
    /// Vedi `AccelView::success_needs_reboot`.
    success_needs_reboot: Option<Instant>,
    /// Vedi `AccelView::restarted_after_success`.
    restarted_after_success: bool,
    /// Vedi `AccelView::restarted_at`.
    restarted_at: Option<Instant>,
}

impl AccelCal {
    pub fn new() -> Self {
        Self::default()
    }

    /// La vista della macchina. Il verdetto, le IMU vive e i riavvii li
    /// aggiunge il worker (`AccelLink::view`).
    pub fn view(&self) -> AccelView {
        AccelView {
            phase: self.phase,
            done: self.done.clone(),
            reattached: self.reattached,
            verdict: None,
            auto_confirm: self.auto_confirm,
            level_checked: self.level_checked,
            started_at: self.started_at,
            finished_at: self.finished_at,
            imu_live: [false; 2],
            restart_epoch: 0,
            success_needs_reboot: self.success_needs_reboot,
            restarted_after_success: self.restarted_after_success,
            restarted_at: self.restarted_at,
        }
    }

    /// La procedura in corso, che blocca l'avvio delle altre.
    pub fn busy(&self) -> Option<Flow> {
        self.phase.flow()
    }

    /// Avvia le sei pose: `MAV_CMD_PREFLIGHT_CALIBRATION` con param5 = 1,
    /// una volta sola (una ripetizione rifarebbe solo i giroscopi). `wall` è
    /// l'ora di sistema di `now` (l'inizio della sessione, da mostrare).
    pub fn start(
        &mut self,
        target: (u8, u8),
        now: Instant,
        wall: SystemTime,
    ) -> Result<MavMessage, CalError> {
        self.can_start(now)?;
        self.begin(AccelPhase::Starting { since: now }, Some(wall));
        Ok(preflight(target, [0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0]))
    }

    /// Avvia il livello (param5 = 2), con il piano controllato con la livella
    /// in questa sessione, non prima di `LEVEL_AFTER_LEVEL` da un livello o da
    /// un riavvio, e non prima di `TRIM_AFTER_ACK` dalla riuscita delle sei
    /// pose. La conferma della livella si consuma: il livello dopo ne vuole
    /// una nuova.
    pub fn start_level(
        &mut self,
        target: (u8, u8),
        level_checked: bool,
        now: Instant,
        wall: SystemTime,
    ) -> Result<MavMessage, CalError> {
        self.can_start(now)?;
        if !level_checked {
            return Err(CalError::LevelNotChecked);
        }
        if let Some(wait_ms) = wait_left(self.level_blocked_from, LEVEL_AFTER_LEVEL, now) {
            return Err(CalError::TooSoon { wait_ms });
        }
        // Il «Trim OK» delle sei pose appena riuscite può ancora arrivare: non
        // deve cadere su questo livello.
        if let Some(wait_ms) = wait_left(self.trim_wait_from, TRIM_AFTER_ACK, now) {
            return Err(CalError::TrimPending { wait_ms });
        }
        self.begin(AccelPhase::Level { since: now }, Some(wall));
        Ok(preflight(target, [0.0, 0.0, 0.0, 0.0, 2.0, 0.0, 0.0]))
    }

    /// Avvia i giroscopi (param1 = 1).
    pub fn start_gyro(
        &mut self,
        target: (u8, u8),
        now: Instant,
        wall: SystemTime,
    ) -> Result<MavMessage, CalError> {
        self.can_start(now)?;
        self.begin(AccelPhase::Gyro { since: now }, Some(wall));
        Ok(preflight(target, [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]))
    }

    /// L'eco della posa `pose`, solo se è quella richiesta, non ha già un
    /// eco e `ready` dice che è verificata adesso. È un COMMAND_LONG
    /// `MAV_CMD_ACCELCAL_VEHICLE_POS` con la stessa posa, per la scheda: mai
    /// un COMMAND_ACK, che ArduPilot intercetta.
    ///
    /// Contratto: la separazione dalle pose già fatte si giudica sulle medie
    /// delle due IMU al momento dell'eco, che questo metodo non riceve. Chi
    /// manda l'eco deve chiamare `attach_means` subito dopo una conferma
    /// riuscita (lo fa `AccelLink::confirm`); senza, quella posa non conta
    /// per la separazione delle successive.
    pub fn confirm(
        &mut self,
        target: (u8, u8),
        pose: AccelPose,
        ready: bool,
        now: Instant,
    ) -> Result<MavMessage, CalError> {
        match self.phase {
            AccelPhase::Pose {
                pose: requested,
                echoed_at,
                ..
            } => {
                if requested != pose {
                    return Err(CalError::WrongPose {
                        requested: Some(requested),
                        got: pose,
                    });
                }
                if echoed_at.is_some() {
                    return Err(CalError::AlreadyConfirmed);
                }
            }
            AccelPhase::Starting { .. } | AccelPhase::WaitingFirstPose => {
                return Err(CalError::WrongPose {
                    requested: None,
                    got: pose,
                });
            }
            AccelPhase::Idle
            | AccelPhase::Level { .. }
            | AccelPhase::Gyro { .. }
            | AccelPhase::Finished(_) => return Err(CalError::NotRunning),
        }
        if !ready {
            return Err(CalError::PoseNotVerified);
        }
        self.phase = AccelPhase::Pose {
            pose,
            echoed_at: Some(now),
            sampling: false,
        };
        self.echo_means = None;
        Ok(command_long(
            target,
            MavCmd::MAV_CMD_ACCELCAL_VEHICLE_POS,
            [pose.param(), 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        ))
    }

    /// Un COMMAND_LONG della scheda: contano solo le richieste
    /// `MAV_CMD_ACCELCAL_VEHICLE_POS`. `wall` è l'ora di sistema di `now`.
    pub fn on_command_long(&mut self, c: &COMMAND_LONG_DATA, now: Instant, wall: SystemTime) {
        if c.command != MavCmd::MAV_CMD_ACCELCAL_VEHICLE_POS {
            return;
        }
        if let Some(pose) = AccelPose::from_param(c.param1) {
            self.on_request(pose, now, wall);
            return;
        }
        // Le fini contano solo in una sessione viva: la scheda le ripete ogni
        // secondo dopo qualsiasi calibrazione passata.
        let AccelPhase::Pose { pose, .. } = self.phase else {
            return;
        };
        if c.param1 == ACCELCAL_SUCCESS {
            self.pose_passed(pose);
            self.finish(AccelOutcome::Success, now);
        } else if c.param1 == ACCELCAL_FAILED {
            self.finish(AccelOutcome::Failed, now);
        }
    }

    /// La scheda chiede `pose`.
    fn on_request(&mut self, pose: AccelPose, now: Instant, wall: SystemTime) {
        match self.phase {
            // La richiesta della prima posa vale come ACK perso (decisione
            // 12); le altre non avviano niente.
            AccelPhase::Starting { .. } if pose == AccelPose::Level => self.enter_pose(pose, now),
            AccelPhase::Starting { .. } | AccelPhase::Level { .. } | AccelPhase::Gyro { .. } => {}
            AccelPhase::WaitingFirstPose => self.enter_pose(pose, now),
            AccelPhase::Pose {
                pose: requested,
                echoed_at,
                ..
            } if requested == pose => {
                self.silence = Duration::ZERO;
                self.last_tick = Some(now);
                // Chiesta di nuovo più di 1,5 s dopo l'eco: l'eco si è perso.
                if echoed_at.is_some_and(|t| now.saturating_duration_since(t) > ECHO_LOST_AFTER) {
                    self.phase = AccelPhase::Pose {
                        pose,
                        echoed_at: None,
                        sampling: false,
                    };
                    self.echo_means = None;
                }
            }
            // Il firmware non torna mai indietro: una richiesta di una posa
            // prima di quella in corso è vecchia e si ignora.
            AccelPhase::Pose {
                pose: requested, ..
            } if pose.param() < requested.param() => {}
            AccelPhase::Pose {
                pose: requested, ..
            } => {
                self.pose_passed(requested);
                self.enter_pose(pose, now);
            }
            // Una sessione che G-Controller non segue (dopo una fine, dopo
            // `Clear`, o avviata da un altro): ci si riaggancia.
            AccelPhase::Idle | AccelPhase::Finished(_) => {
                self.begin(AccelPhase::Idle, Some(wall));
                self.reattached = true;
                self.enter_pose(pose, now);
            }
        }
    }

    /// La scheda è passata oltre `pose`: è fatta, e le medie del suo eco
    /// valgono per la separazione.
    fn pose_passed(&mut self, pose: AccelPose) {
        if !self.done.contains(&pose) {
            self.done.push(pose);
        }
        if let Some(means) = self.echo_means.take() {
            self.confirmed_means.push(means);
        }
    }

    fn enter_pose(&mut self, pose: AccelPose, now: Instant) {
        self.phase = AccelPhase::Pose {
            pose,
            echoed_at: None,
            sampling: false,
        };
        self.echo_means = None;
        self.echo_refused_at = None;
        self.silence = Duration::ZERO;
        self.last_tick = Some(now);
        self.request += 1;
    }

    /// Un ACK per G-Controller: quello dell'avvio, del livello, dei
    /// giroscopi o dell'eco. `MAV_RESULT_IN_PROGRESS` non chiude niente.
    pub fn on_ack(&mut self, a: &COMMAND_ACK_DATA, now: Instant) {
        if a.result == MavResult::MAV_RESULT_IN_PROGRESS {
            return;
        }
        let accepted = a.result == MavResult::MAV_RESULT_ACCEPTED;
        match (a.command, self.phase) {
            (MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION, AccelPhase::Starting { .. }) => {
                if accepted {
                    self.phase = AccelPhase::WaitingFirstPose;
                    self.silence = Duration::ZERO;
                    self.last_tick = Some(now);
                } else {
                    self.finish(AccelOutcome::Refused(a.result), now);
                }
            }
            (MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION, AccelPhase::Level { .. }) => {
                let trim_deg = self.trim_deg;
                self.finish(
                    AccelOutcome::Level {
                        result: a.result,
                        trim_deg,
                    },
                    now,
                );
            }
            (MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION, AccelPhase::Gyro { .. }) => {
                self.finish(AccelOutcome::Gyro(a.result), now);
            }
            (
                MavCmd::MAV_CMD_ACCELCAL_VEHICLE_POS,
                AccelPhase::Pose {
                    pose,
                    echoed_at: Some(echoed_at),
                    ..
                },
            ) => {
                if accepted {
                    self.phase = AccelPhase::Pose {
                        pose,
                        echoed_at: Some(echoed_at),
                        sampling: true,
                    };
                } else {
                    // Eco rifiutato: la posa si può confermare di nuovo; la
                    // conferma automatica aspetta (`echo_refused_at`).
                    self.phase = AccelPhase::Pose {
                        pose,
                        echoed_at: None,
                        sampling: false,
                    };
                    self.echo_means = None;
                    self.echo_refused_at = Some(now);
                }
            }
            _ => {}
        }
    }

    /// Uno STATUSTEXT: "Trim OK: roll=… pitch=…" dà il trim applicato,
    /// durante il livello o entro `TRIM_AFTER_ACK` dal suo ACK.
    pub fn on_text(&mut self, text: &str, now: Instant) {
        let Some(trim) = parse_trim_ok(text) else {
            return;
        };
        match &mut self.phase {
            AccelPhase::Level { .. } => self.trim_deg = Some(trim),
            // Dopo l'ACK vale solo per un livello accettato, entro
            // `TRIM_AFTER_ACK`.
            AccelPhase::Finished(AccelOutcome::Level { result, trim_deg })
                if *result == MavResult::MAV_RESULT_ACCEPTED
                    && trim_deg.is_none()
                    && self
                        .finished_at
                        .is_some_and(|t| now.saturating_duration_since(t) <= TRIM_AFTER_ACK) =>
            {
                *trim_deg = Some(trim);
                self.trim_deg = Some(trim);
            }
            _ => {}
        }
    }

    /// La scheda è ripartita, riconosciuto a `now`: la procedura in corso è
    /// interrotta e le pose confermate non valgono più (il firmware le ha
    /// perse). Una riuscita che aspettava il riavvio l'ha avuto.
    pub fn on_board_restart(&mut self, now: Instant) {
        self.on_board_restart_since(now, now);
    }

    /// Come `on_board_restart`, con i testi dell'accensione nuova da `since`
    /// (vedi `AccelView::restarted_at`). Il riavvio può essere riconosciuto
    /// tardi (dopo un silenzio, quando la versione conferma la stessa
    /// scheda): una procedura finita per il silenzio (`Silence`) a `since` o
    /// dopo è finita per il riavvio, e lo dice, con l'ora della fine di
    /// allora.
    pub fn on_board_restart_since(&mut self, now: Instant, since: Instant) {
        self.restarted_at = Some(since);
        // Nei primi 5 s dopo l'accensione il firmware rifiuta il livello.
        self.block_level_from(since);
        if self.success_needs_reboot.take().is_some() {
            self.restarted_after_success = true;
        }
        let silenced_by_the_restart = self.phase
            == AccelPhase::Finished(AccelOutcome::Interrupted(InterruptCause::Silence))
            && self.finished_at.is_some_and(|at| at >= since);
        if self.busy().is_some() || silenced_by_the_restart {
            self.done.clear();
            self.confirmed_means.clear();
            self.echo_means = None;
        }
        if self.busy().is_some() {
            self.finish(AccelOutcome::Interrupted(InterruptCause::BoardRestart), now);
        } else if silenced_by_the_restart {
            self.phase =
                AccelPhase::Finished(AccelOutcome::Interrupted(InterruptCause::BoardRestart));
        }
    }

    /// Il tempo che passa: l'attesa degli ACK (`ACK_WAIT`) e il silenzio
    /// delle richieste (`SILENCE_LIMIT`), contato solo a collegamento vivo.
    pub fn tick(&mut self, now: Instant, connected: bool) {
        match self.phase {
            AccelPhase::Starting { since }
            | AccelPhase::Level { since }
            | AccelPhase::Gyro { since } => {
                if now.saturating_duration_since(since) >= ACK_WAIT {
                    self.finish(AccelOutcome::NoAck, now);
                }
            }
            AccelPhase::WaitingFirstPose | AccelPhase::Pose { .. } => {
                if connected {
                    if let Some(last) = self.last_tick {
                        self.silence += now.saturating_duration_since(last);
                    }
                }
                self.last_tick = Some(now);
                if self.silence >= SILENCE_LIMIT {
                    self.finish(AccelOutcome::Interrupted(InterruptCause::Silence), now);
                }
            }
            AccelPhase::Idle | AccelPhase::Finished(_) => {}
        }
    }

    /// Il collegamento è uscito da `Connected`: il silenzio contato finora si
    /// azzera, e al ritorno la scheda ha di nuovo `SILENCE_LIMIT` interi.
    pub fn on_link_left(&mut self) {
        self.silence = Duration::ZERO;
        self.last_tick = None;
    }

    pub fn set_auto_confirm(&mut self, on: bool) {
        self.auto_confirm = on;
    }

    pub fn set_level_checked(&mut self, on: bool) {
        self.level_checked = on;
    }

    pub fn level_checked(&self) -> bool {
        self.level_checked
    }

    /// Rimette `Idle` dopo una fine; la conferma automatica resta, la
    /// conferma della livella no (era della sessione finita). Mentre una
    /// procedura è in corso è rifiutata: la scheda continuerebbe da sola.
    pub fn clear(&mut self) -> Result<(), CalError> {
        self.not_busy()?;
        self.begin(AccelPhase::Idle, None);
        Ok(())
    }

    /// Le medie delle due IMU registrate all'eco di ogni posa passata.
    pub fn confirmed_means(&self) -> &[[V3; 2]] {
        &self.confirmed_means
    }

    /// Le medie delle due IMU all'eco appena mandato: contano per la
    /// separazione quando la scheda passa alla posa dopo; un eco rifiutato o
    /// perso le scarta.
    pub fn attach_means(&mut self, means: [V3; 2]) {
        if matches!(
            self.phase,
            AccelPhase::Pose {
                echoed_at: Some(_),
                ..
            }
        ) {
            self.echo_means = Some(means);
        }
    }

    /// La posa richiesta adesso e il numero della richiesta, che cambia a
    /// ogni posa nuova.
    fn requested(&self) -> (Option<AccelPose>, u64) {
        match self.phase {
            AccelPhase::Pose { pose, .. } => (Some(pose), self.request),
            _ => (None, self.request),
        }
    }

    fn not_busy(&self) -> Result<(), CalError> {
        match self.busy() {
            Some(flow) => Err(CalError::Busy(flow)),
            None => Ok(()),
        }
    }

    /// I controlli comuni a ogni avvio (`MAV_CMD_PREFLIGHT_CALIBRATION`):
    /// nessuna procedura in corso e niente fine senza ACK negli ultimi
    /// `NO_ACK_QUIET`.
    fn can_start(&self, now: Instant) -> Result<(), CalError> {
        self.not_busy()?;
        match wait_left(self.no_ack_at, NO_ACK_QUIET, now) {
            Some(wait_ms) => Err(CalError::LateAckWindow { wait_ms }),
            None => Ok(()),
        }
    }

    /// La conferma automatica aspetta: l'ultimo eco è stato rifiutato meno
    /// di `ECHO_LOST_AFTER` fa.
    fn auto_retry_held(&self, now: Instant) -> bool {
        self.echo_refused_at
            .is_some_and(|t| now.saturating_duration_since(t) < ECHO_LOST_AFTER)
    }

    /// Una procedura nuova, cominciata all'ora di sistema `started_at`: la
    /// storia di quella di prima si dimentica, e con lei la conferma della
    /// livella (ogni sessione comincia senza).
    fn begin(&mut self, phase: AccelPhase, started_at: Option<SystemTime>) {
        self.phase = phase;
        self.level_checked = false;
        self.done.clear();
        self.reattached = false;
        self.started_at = started_at;
        self.finished_at = None;
        self.echo_means = None;
        self.confirmed_means.clear();
        self.silence = Duration::ZERO;
        self.last_tick = None;
        self.trim_deg = None;
        self.echo_refused_at = None;
    }

    fn finish(&mut self, outcome: AccelOutcome, now: Instant) {
        // Un livello finito in qualunque modo (anche senza ACK: la scheda può
        // averlo fatto) fa aspettare il prossimo.
        if self.phase.flow() == Some(Flow::Level) {
            self.block_level_from(now);
        }
        if outcome == AccelOutcome::NoAck {
            self.no_ack_at = Some(now);
        }
        if outcome == AccelOutcome::Success {
            self.success_needs_reboot = Some(now);
            self.restarted_after_success = false;
            self.trim_wait_from = Some(now);
        }
        self.phase = AccelPhase::Finished(outcome);
        self.finished_at = Some(now);
    }

    /// Il firmware rifiuta il livello per `LEVEL_AFTER_LEVEL` da `from`; vale
    /// il più recente degli istanti visti.
    fn block_level_from(&mut self, from: Instant) {
        self.level_blocked_from = Some(self.level_blocked_from.map_or(from, |t| t.max(from)));
    }
}

/// Quanto manca, in ms arrotondati per eccesso, perché passi `limit` da
/// `since`; `None` se è già passato o se non c'è `since`.
fn wait_left(since: Option<Instant>, limit: Duration, now: Instant) -> Option<u64> {
    let elapsed = now.saturating_duration_since(since?);
    let left = limit.checked_sub(elapsed).filter(|l| !l.is_zero())?;
    Some(u64::try_from(left.as_nanos().div_ceil(1_000_000)).unwrap_or(u64::MAX))
}

/// `MAV_CMD_PREFLIGHT_CALIBRATION` con `params`.
fn preflight(target: (u8, u8), params: [f32; 7]) -> MavMessage {
    command_long(target, MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION, params)
}

/// Il campione per il monitor della posa da RAW_IMU (IMU 0, `time_usec` in
/// µs) o SCALED_IMU2 (IMU 1, `time_boot_ms`): tempo in ms, accelerazione in
/// mG, giroscopio da mrad/s a rad/s. Tutti e due i tempi sono quelli
/// dall'accensione della scheda. `None` per gli altri messaggi.
pub(crate) fn imu_sample(m: &MavMessage) -> Option<(usize, ImuSample)> {
    let (imu, at_ms, acc, gyro) = match m {
        MavMessage::RAW_IMU(i) => (
            0,
            i.time_usec / 1000,
            [i.xacc, i.yacc, i.zacc],
            [i.xgyro, i.ygyro, i.zgyro],
        ),
        MavMessage::SCALED_IMU2(i) => (
            1,
            u64::from(i.time_boot_ms),
            [i.xacc, i.yacc, i.zacc],
            [i.xgyro, i.ygyro, i.zgyro],
        ),
        _ => return None,
    };
    Some((
        imu,
        ImuSample {
            at_ms,
            acc_mg: acc.map(f64::from),
            gyro_rad_s: gyro.map(|g| f64::from(g) / 1000.0),
        },
    ))
}

/// Il lato degli accelerometri nel worker: la macchina, il monitor della
/// posa sulle IMU in arrivo e l'istante dell'ultimo campione di ciascuna.
///
/// Il monitor non ha un orologio: qui la posa è pronta solo se di tutte e
/// due le IMU è arrivato un campione negli ultimi `PROCEDURE.max_gap_ms`,
/// sull'orologio del worker. Il monitor riparte a ogni posa nuova, quando
/// cade il collegamento e quando la scheda riparte.
///
/// Il riavvio della scheda non si giudica qui: lo riconosce il worker
/// dall'orologio della scheda (`link::BootClock`) e lo passa con
/// `on_board_restart`, una sola fonte per il veicolo, i testi e le
/// calibrazioni. Un tempo delle IMU che torna indietro fa solo ripartire la
/// serie del monitor.
#[derive(Debug, Clone, Default)]
pub(crate) struct AccelLink {
    pub(crate) cal: AccelCal,
    monitor: PoseMonitor,
    /// La richiesta della macchina su cui sta lavorando il monitor.
    monitor_request: u64,
    /// L'arrivo dell'ultimo campione di ciascuna IMU, sull'orologio del
    /// worker.
    imu_seen: [Option<Instant>; 2],
    /// Vedi `AccelView::restart_epoch`.
    restart_epoch: u32,
    /// L'ultimo rifiuto della conferma automatica, con la richiesta a cui
    /// valeva: lo stesso non si registra di nuovo a ogni tick.
    auto_refused: Option<(u64, CalError)>,
}

impl AccelLink {
    /// Un messaggio delle IMU per il monitor, arrivato ad `at`. Un tempo che
    /// torna indietro di più di `PROCEDURE.max_gap_ms` fa ripartire la serie
    /// (`PoseMonitor::push`); se è un riavvio lo dice il worker.
    pub(crate) fn on_imu(&mut self, m: &MavMessage, at: Instant) {
        let Some((imu, sample)) = imu_sample(m) else {
            return;
        };
        self.imu_seen[imu] = Some(at);
        // Il monitor ha già ripreso da questo campione: le pose confermate, che
        // tiene la macchina, restano finché il worker non riconosce il
        // riavvio.
        let _jumped_back = self.monitor.push(imu, sample);
    }

    /// Dopo ogni cambio della macchina: con una posa nuova il monitor
    /// riparte, e i campioni di prima non contano.
    pub(crate) fn sync(&mut self) {
        let (_, request) = self.cal.requested();
        if request != self.monitor_request {
            self.monitor.reset();
            self.monitor_request = request;
        }
    }

    /// Il collegamento è caduto (uscito da `Connected`): i campioni di prima
    /// del buco si dimenticano, e il silenzio delle richieste riparte da 0.
    /// La posa richiesta resta.
    pub(crate) fn on_link_lost(&mut self) {
        self.monitor.reset();
        self.imu_seen = [None; 2];
        self.cal.on_link_left();
    }

    /// La scheda è ripartita (riconosciuto dal worker), a `now`, con i testi
    /// dell'accensione nuova da `since`.
    pub(crate) fn on_board_restart(&mut self, now: Instant, since: Instant) {
        self.cal.on_board_restart_since(now, since);
        self.monitor.reset();
        self.restart_epoch = self.restart_epoch.wrapping_add(1);
    }

    /// Vedi `AccelView::restart_epoch`.
    pub(crate) fn restart_epoch(&self) -> u32 {
        self.restart_epoch
    }

    /// Il segno di cambio di un `AccelLink` nuovo che prende il posto di uno di
    /// prima (la scheda si è rivelata un'altra): deve cambiare anche lui.
    pub(crate) fn set_restart_epoch(&mut self, epoch: u32) {
        self.restart_epoch = epoch;
    }

    /// Per ciascuna IMU: un campione è arrivato negli ultimi
    /// `PROCEDURE.max_gap_ms` a `now`.
    fn live(&self, now: Instant) -> [bool; 2] {
        let limit = Duration::from_millis(PROCEDURE.max_gap_ms);
        self.imu_seen
            .map(|seen| seen.is_some_and(|t| now.saturating_duration_since(t) <= limit))
    }

    /// Il verdetto sulla posa richiesta a `now`, con le medie delle pose
    /// confermate e la livella; pronto solo con dati freschi di tutte e due
    /// le IMU. `None` fuori da `Pose`.
    pub(crate) fn verdict(&self, now: Instant) -> Option<PoseVerdict> {
        let (Some(pose), _) = self.cal.requested() else {
            return None;
        };
        let mut v = self.monitor.verdict(
            pose,
            self.cal.confirmed_means(),
            self.cal.level_checked(),
            &PROCEDURE,
        );
        if !self.live(now).iter().all(|&l| l) {
            v.ready = false;
        }
        Some(v)
    }

    pub(crate) fn view(&self, now: Instant) -> AccelView {
        AccelView {
            verdict: self.verdict(now),
            imu_live: self.live(now),
            restart_epoch: self.restart_epoch,
            ..self.cal.view()
        }
    }

    /// La conferma di `pose`, giudicata adesso: l'eco parte solo se la posa
    /// è verificata a `now`, e con lui si registrano le medie delle due IMU.
    pub(crate) fn confirm(
        &mut self,
        target: (u8, u8),
        pose: AccelPose,
        now: Instant,
    ) -> Result<MavMessage, CalError> {
        let ready = self.verdict(now).is_some_and(|v| v.pose == pose && v.ready);
        let m = self.cal.confirm(target, pose, ready, now)?;
        if let [Some(a), Some(b)] = self.monitor.means() {
            self.cal.attach_means([a, b]);
        }
        Ok(m)
    }

    /// La posa da confermare da sola: conferma automatica accesa, posa senza
    /// eco e verificata a `now`, e nessun eco rifiutato negli ultimi
    /// `ECHO_LOST_AFTER` (una scheda che rifiuta non riceve un eco a ogni
    /// tick).
    pub(crate) fn auto_confirm_due(&self, now: Instant) -> Option<AccelPose> {
        if !self.cal.auto_confirm || self.cal.auto_retry_held(now) {
            return None;
        }
        let AccelPhase::Pose {
            pose,
            echoed_at: None,
            ..
        } = self.cal.phase
        else {
            return None;
        };
        self.verdict(now).is_some_and(|v| v.ready).then_some(pose)
    }

    /// `true` se il rifiuto `e` della conferma automatica va registrato: non
    /// lo è già stato per la richiesta in corso.
    pub(crate) fn auto_refused(&mut self, e: &CalError) -> bool {
        let (_, request) = self.cal.requested();
        let entry = (request, e.clone());
        if self.auto_refused.as_ref() == Some(&entry) {
            return false;
        }
        self.auto_refused = Some(entry);
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mavlink::dialects::ardupilotmega::{RAW_IMU_DATA, SCALED_IMU2_DATA};

    const TARGET: (u8, u8) = (1, 1);

    fn ms(n: u64) -> Duration {
        Duration::from_millis(n)
    }

    /// L'ora di sistema delle prove: l'inizio di una sessione si segna, non si
    /// confronta.
    fn wall() -> SystemTime {
        SystemTime::UNIX_EPOCH + Duration::from_secs(1_800_000_000)
    }

    fn request(param1: f32) -> COMMAND_LONG_DATA {
        COMMAND_LONG_DATA {
            command: MavCmd::MAV_CMD_ACCELCAL_VEHICLE_POS,
            param1,
            ..COMMAND_LONG_DATA::DEFAULT
        }
    }

    fn ack(command: MavCmd, result: MavResult) -> COMMAND_ACK_DATA {
        COMMAND_ACK_DATA {
            command,
            result,
            ..COMMAND_ACK_DATA::DEFAULT
        }
    }

    fn long(m: MavMessage) -> COMMAND_LONG_DATA {
        match m {
            MavMessage::COMMAND_LONG(c) => c,
            other => panic!("atteso COMMAND_LONG: {other:?}"),
        }
    }

    const ACCEPTED: MavResult = MavResult::MAV_RESULT_ACCEPTED;
    const PREFLIGHT: MavCmd = MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION;
    const POS: MavCmd = MavCmd::MAV_CMD_ACCELCAL_VEHICLE_POS;

    /// La macchina in `Pose { pose }` all'istante `t0`, dopo avvio, ACK e
    /// richiesta.
    fn in_pose(pose: AccelPose, t0: Instant) -> AccelCal {
        let mut c = AccelCal::new();
        c.start(TARGET, t0, wall()).unwrap();
        c.on_ack(&ack(PREFLIGHT, ACCEPTED), t0);
        c.on_command_long(&request(pose.param()), t0, wall());
        assert_eq!(c.view().phase, pose_phase(pose, None, false));
        c
    }

    fn interrupted(cause: InterruptCause) -> AccelPhase {
        AccelPhase::Finished(AccelOutcome::Interrupted(cause))
    }

    fn pose_phase(pose: AccelPose, echoed_at: Option<Instant>, sampling: bool) -> AccelPhase {
        AccelPhase::Pose {
            pose,
            echoed_at,
            sampling,
        }
    }

    #[test]
    fn start_sends_preflight_calibration_with_param5_1() {
        let t0 = Instant::now();
        let mut c = AccelCal::new();
        let m = long(c.start(TARGET, t0, wall()).unwrap());
        assert_eq!(m.command, PREFLIGHT);
        assert_eq!(
            [m.param1, m.param2, m.param3, m.param4, m.param5, m.param6, m.param7],
            [0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0]
        );
        assert_eq!((m.target_system, m.target_component), TARGET);
        assert_eq!(c.view().phase, AccelPhase::Starting { since: t0 });
        assert_eq!(c.busy(), Some(Flow::Accel));
        assert!(c.view().started_at.is_some());
        // Mentre è in corso, un altro avvio è rifiutato.
        assert_eq!(
            c.start(TARGET, t0, wall()),
            Err(CalError::Busy(Flow::Accel))
        );
        assert_eq!(
            c.start_gyro(TARGET, t0, wall()),
            Err(CalError::Busy(Flow::Accel))
        );
    }

    #[test]
    fn ack_wait_is_35_seconds_without_repeat() {
        let t0 = Instant::now();
        let mut c = AccelCal::new();
        c.start(TARGET, t0, wall()).unwrap();
        c.tick(t0 + ms(34_900), true);
        assert_eq!(c.view().phase, AccelPhase::Starting { since: t0 });
        c.tick(t0 + ms(35_100), true);
        assert_eq!(c.view().phase, AccelPhase::Finished(AccelOutcome::NoAck));
        assert_eq!(c.view().finished_at, Some(t0 + ms(35_100)));
        // `tick` non restituisce niente: nessun secondo invio è possibile.
        let () = c.tick(t0 + ms(40_000), true);
        assert_eq!(c.busy(), None);
    }

    /// I giroscopi che non convergono rispondono FAILED dopo almeno 30,275 s,
    /// uguale per avvio, giroscopi e livello (`calibrate_trim` risponde dopo
    /// `calibrate_gyros`, prima dei suoi 500 ms): dentro `ACK_WAIT`, con il
    /// margine di 4,725 s che resta per il lavoro della scheda, l'esito è il
    /// FAILED della scheda, non `NoAck`. Intanto la scheda manda «Initialising
    /// ArduPilot» ogni 5 s: non è un trim, non cambia la fase.
    #[test]
    fn a_gyro_calibration_that_gives_up_ends_in_its_failed_ack() {
        use crate::calib::firmware::{GYRO_CAL_GIVE_UP, INITIALISING};
        assert_eq!(GYRO_CAL_GIVE_UP, ms(30_275));
        assert_eq!(ACK_WAIT - GYRO_CAL_GIVE_UP, ms(4_725));
        let failed = MavResult::MAV_RESULT_FAILED;
        let t0 = Instant::now();
        // 30,275 s più 4,7 s di lavoro della scheda.
        let late = t0 + GYRO_CAL_GIVE_UP + ms(4_700);
        // L'avvio del comando e l'esito atteso.
        type Start = fn(&mut AccelCal, Instant);
        let starts: [(Start, AccelOutcome); 3] = [
            (
                |c, t| {
                    c.start_level(TARGET, true, t, wall()).unwrap();
                },
                AccelOutcome::Level {
                    result: failed,
                    trim_deg: None,
                },
            ),
            (
                |c, t| {
                    c.start(TARGET, t, wall()).unwrap();
                },
                AccelOutcome::Refused(failed),
            ),
            (
                |c, t| {
                    c.start_gyro(TARGET, t, wall()).unwrap();
                },
                AccelOutcome::Gyro(failed),
            ),
        ];
        for (start, outcome) in starts {
            let mut c = AccelCal::new();
            start(&mut c, t0);
            let phase = c.view().phase;
            let mut t = t0;
            while t < late {
                c.on_text(INITIALISING, t);
                c.tick(t, true);
                assert_eq!(c.view().phase, phase);
                t += ms(5_001);
            }
            c.tick(late, true);
            c.on_ack(&ack(PREFLIGHT, failed), late);
            assert_eq!(c.view().phase, AccelPhase::Finished(outcome));
        }
    }

    #[test]
    fn ack_results_of_the_start() {
        let t0 = Instant::now();
        let mut c = AccelCal::new();
        c.start(TARGET, t0, wall()).unwrap();
        // IN_PROGRESS non chiude l'attesa.
        c.on_ack(&ack(PREFLIGHT, MavResult::MAV_RESULT_IN_PROGRESS), t0);
        assert_eq!(c.view().phase, AccelPhase::Starting { since: t0 });
        // L'ACK di un altro comando non conta.
        c.on_ack(&ack(POS, ACCEPTED), t0);
        assert_eq!(c.view().phase, AccelPhase::Starting { since: t0 });
        c.on_ack(&ack(PREFLIGHT, ACCEPTED), t0);
        assert_eq!(c.view().phase, AccelPhase::WaitingFirstPose);

        let mut c = AccelCal::new();
        c.start(TARGET, t0, wall()).unwrap();
        let denied = MavResult::MAV_RESULT_TEMPORARILY_REJECTED;
        c.on_ack(&ack(PREFLIGHT, denied), t0 + ms(10));
        assert_eq!(
            c.view().phase,
            AccelPhase::Finished(AccelOutcome::Refused(denied))
        );
    }

    #[test]
    fn first_request_counts_as_lost_ack() {
        let t0 = Instant::now();
        let mut c = AccelCal::new();
        c.start(TARGET, t0, wall()).unwrap();
        // Una posa diversa dalla prima non avvia niente.
        c.on_command_long(&request(3.0), t0, wall());
        assert_eq!(c.view().phase, AccelPhase::Starting { since: t0 });
        // Nemmeno le fini, che la scheda ripete dopo ogni calibrazione.
        c.on_command_long(&request(ACCELCAL_SUCCESS), t0, wall());
        assert_eq!(c.view().phase, AccelPhase::Starting { since: t0 });
        c.on_command_long(&request(1.0), t0 + ms(100), wall());
        assert_eq!(c.view().phase, pose_phase(AccelPose::Level, None, false));
        assert!(!c.view().reattached);
    }

    #[test]
    fn success_outside_session_is_ignored() {
        let t0 = Instant::now();
        let mut c = AccelCal::new();
        for end in [ACCELCAL_SUCCESS, ACCELCAL_FAILED] {
            c.on_command_long(&request(end), t0, wall());
            assert_eq!(c.view().phase, AccelPhase::Idle);
        }
        // Prima della prima richiesta la sessione non è ancora viva.
        c.start(TARGET, t0, wall()).unwrap();
        c.on_ack(&ack(PREFLIGHT, ACCEPTED), t0);
        c.on_command_long(&request(ACCELCAL_SUCCESS), t0, wall());
        assert_eq!(c.view().phase, AccelPhase::WaitingFirstPose);
        // Dopo una fine, le fini ripetute non cambiano niente.
        let mut c = in_pose(AccelPose::Level, t0);
        c.on_command_long(&request(ACCELCAL_FAILED), t0 + ms(1), wall());
        c.on_command_long(&request(ACCELCAL_SUCCESS), t0 + ms(2), wall());
        assert_eq!(c.view().phase, AccelPhase::Finished(AccelOutcome::Failed));
        assert_eq!(c.view().finished_at, Some(t0 + ms(1)));
    }

    #[test]
    fn request_while_idle_reattaches() {
        let t0 = Instant::now();
        let mut c = AccelCal::new();
        c.on_command_long(&request(3.0), t0, wall());
        let v = c.view();
        assert_eq!(v.phase, pose_phase(AccelPose::RightDown, None, false));
        assert!(v.reattached);
        assert!(v.started_at.is_some());
        assert_eq!(c.busy(), Some(Flow::Accel));
        // Anche dopo una fine.
        let mut c = in_pose(AccelPose::Level, t0);
        c.on_command_long(&request(ACCELCAL_FAILED), t0, wall());
        c.on_command_long(&request(1.0), t0 + ms(10), wall());
        assert!(c.view().reattached);
        assert_eq!(c.view().finished_at, None);
        // Gli altri comandi della scheda si ignorano.
        let mut c = AccelCal::new();
        let other = COMMAND_LONG_DATA {
            command: MavCmd::MAV_CMD_DO_MOTOR_TEST,
            param1: 1.0,
            ..COMMAND_LONG_DATA::DEFAULT
        };
        c.on_command_long(&other, t0, wall());
        assert_eq!(c.view().phase, AccelPhase::Idle);
    }

    #[test]
    fn poses_move_to_done_and_success_closes() {
        let t0 = Instant::now();
        let mut c = in_pose(AccelPose::Level, t0);
        let mut t = t0;
        for pose in &AccelPose::ALL[1..] {
            t += ms(1000);
            c.on_command_long(&request(pose.param()), t, wall());
        }
        assert_eq!(c.view().done, AccelPose::ALL[..5].to_vec());
        c.on_command_long(&request(ACCELCAL_SUCCESS), t + ms(1000), wall());
        let v = c.view();
        assert_eq!(v.phase, AccelPhase::Finished(AccelOutcome::Success));
        assert_eq!(v.done, AccelPose::ALL.to_vec());
        assert_eq!(v.finished_at, Some(t + ms(1000)));
    }

    #[test]
    fn confirm_rules() {
        let t0 = Instant::now();
        let mut c = AccelCal::new();
        assert_eq!(
            c.confirm(TARGET, AccelPose::Level, true, t0),
            Err(CalError::NotRunning)
        );
        c.start(TARGET, t0, wall()).unwrap();
        assert_eq!(
            c.confirm(TARGET, AccelPose::Level, true, t0),
            Err(CalError::WrongPose {
                requested: None,
                got: AccelPose::Level
            })
        );
        let mut c = in_pose(AccelPose::Level, t0);
        assert_eq!(
            c.confirm(TARGET, AccelPose::Back, true, t0),
            Err(CalError::WrongPose {
                requested: Some(AccelPose::Level),
                got: AccelPose::Back
            })
        );
        assert_eq!(
            c.confirm(TARGET, AccelPose::Level, false, t0),
            Err(CalError::PoseNotVerified)
        );
        assert_eq!(c.view().phase, pose_phase(AccelPose::Level, None, false));
        let m = long(
            c.confirm(TARGET, AccelPose::Level, true, t0 + ms(5))
                .unwrap(),
        );
        // L'eco è un COMMAND_LONG con la stessa posa, alla scheda.
        assert_eq!(m.command, POS);
        assert_eq!(m.param1, 1.0);
        assert_eq!((m.target_system, m.target_component), TARGET);
        assert_eq!(
            c.view().phase,
            pose_phase(AccelPose::Level, Some(t0 + ms(5)), false)
        );
    }

    #[test]
    fn double_confirm_is_refused() {
        let t0 = Instant::now();
        let mut c = in_pose(AccelPose::Level, t0);
        c.confirm(TARGET, AccelPose::Level, true, t0).unwrap();
        assert_eq!(
            c.confirm(TARGET, AccelPose::Level, true, t0 + ms(10)),
            Err(CalError::AlreadyConfirmed)
        );
        // L'ACK ACCEPTED dell'eco: la scheda campiona.
        c.on_ack(&ack(POS, ACCEPTED), t0 + ms(20));
        assert_eq!(c.view().phase, pose_phase(AccelPose::Level, Some(t0), true));
        assert_eq!(
            c.confirm(TARGET, AccelPose::Level, true, t0 + ms(30)),
            Err(CalError::AlreadyConfirmed)
        );
    }

    #[test]
    fn echo_cleared_when_request_repeats_after_1500_ms() {
        let t0 = Instant::now();
        let mut c = in_pose(AccelPose::Level, t0);
        c.confirm(TARGET, AccelPose::Level, true, t0).unwrap();
        c.on_ack(&ack(POS, ACCEPTED), t0 + ms(20));
        c.on_command_long(&request(1.0), t0 + ms(1400), wall());
        assert_eq!(c.view().phase, pose_phase(AccelPose::Level, Some(t0), true));
        c.on_command_long(&request(1.0), t0 + ms(1600), wall());
        assert_eq!(c.view().phase, pose_phase(AccelPose::Level, None, false));
        assert!(c
            .confirm(TARGET, AccelPose::Level, true, t0 + ms(1700))
            .is_ok());
    }

    #[test]
    fn failed_echo_ack_allows_retry() {
        let t0 = Instant::now();
        let mut c = in_pose(AccelPose::Level, t0);
        c.confirm(TARGET, AccelPose::Level, true, t0).unwrap();
        c.attach_means([[0.0, 0.0, -1000.0]; 2]);
        c.on_ack(&ack(POS, MavResult::MAV_RESULT_FAILED), t0 + ms(20));
        assert_eq!(c.view().phase, pose_phase(AccelPose::Level, None, false));
        // Le medie dell'eco fallito non contano.
        c.on_command_long(&request(2.0), t0 + ms(1000), wall());
        assert!(c.confirmed_means().is_empty());
        let mut c = in_pose(AccelPose::Level, t0);
        c.confirm(TARGET, AccelPose::Level, true, t0).unwrap();
        c.on_ack(&ack(POS, MavResult::MAV_RESULT_FAILED), t0 + ms(20));
        assert!(c
            .confirm(TARGET, AccelPose::Level, true, t0 + ms(30))
            .is_ok());
    }

    #[test]
    fn means_of_the_echo_count_when_the_board_moves_on() {
        let t0 = Instant::now();
        let level = [[0.0, 0.0, -1000.0], [0.0, 0.0, -990.0]];
        let mut c = in_pose(AccelPose::Level, t0);
        c.confirm(TARGET, AccelPose::Level, true, t0).unwrap();
        c.attach_means(level);
        assert!(c.confirmed_means().is_empty());
        c.on_command_long(&request(2.0), t0 + ms(800), wall());
        assert_eq!(c.confirmed_means(), &[level]);
        assert_eq!(c.view().done, vec![AccelPose::Level]);
        // Un nuovo avvio le dimentica.
        c.on_command_long(&request(ACCELCAL_FAILED), t0 + ms(900), wall());
        c.start(TARGET, t0 + ms(1000), wall()).unwrap();
        assert!(c.confirmed_means().is_empty());
        assert!(c.view().done.is_empty());
    }

    /// Dopo le sei pose il livello non aspetta i 5 s del firmware (fatto 3:
    /// valgono solo dopo un livello e dopo l'accensione), ma solo il «Trim OK»
    /// che la riuscita può ancora mandare (`TRIM_AFTER_ACK`).
    #[test]
    fn after_the_six_poses_the_level_waits_only_for_their_trim_text() {
        let t0 = Instant::now();
        let mut c = in_pose(AccelPose::Back, t0 - ms(1));
        c.on_command_long(&request(ACCELCAL_SUCCESS), t0, wall());
        assert_eq!(c.view().phase, AccelPhase::Finished(AccelOutcome::Success));
        assert_eq!(
            c.start_level(TARGET, true, t0 + ms(1900), wall()),
            Err(CalError::TrimPending { wait_ms: 100 })
        );
        assert_eq!(
            c.start_level(TARGET, false, t0 + ms(2000), wall()),
            Err(CalError::LevelNotChecked)
        );
        let m = long(c.start_level(TARGET, true, t0 + ms(2000), wall()).unwrap());
        assert_eq!(m.command, PREFLIGHT);
        assert_eq!(
            [m.param1, m.param2, m.param3, m.param4, m.param5, m.param6, m.param7],
            [0.0, 0.0, 0.0, 0.0, 2.0, 0.0, 0.0]
        );
        assert_eq!(
            c.view().phase,
            AccelPhase::Level {
                since: t0 + ms(2000)
            }
        );
        assert_eq!(c.busy(), Some(Flow::Level));
        // Una sessione fallita non manda «Trim OK»: niente attesa.
        let mut c = in_pose(AccelPose::Back, t0 - ms(1));
        c.on_command_long(&request(ACCELCAL_FAILED), t0, wall());
        assert!(c.start_level(TARGET, true, t0, wall()).is_ok());
        // Il «Trim OK» delle sei pose (INS_TRIM_OPTION = 1) arrivato dopo la
        // loro fine non è un livello.
        let mut c = in_pose(AccelPose::Back, t0 - ms(1));
        c.on_command_long(&request(ACCELCAL_SUCCESS), t0, wall());
        c.on_text("Trim OK: roll=0.52 pitch=-1.03 yaw=0.00", t0 + ms(100));
        assert_eq!(c.view().phase, AccelPhase::Finished(AccelOutcome::Success));
    }

    /// Il firmware rifiuta il livello per 5 s dopo un altro livello (riuscito
    /// o no) e dopo l'accensione (`AP_InertialSensor::calibrate_trim`,
    /// `last_accel_cal_ms`): il worker aspetta dalla sua fine e dal riavvio
    /// riconosciuto, che vengono dopo quelli della scheda.
    #[test]
    fn level_waits_5_s_after_a_level_and_after_a_restart() {
        let t0 = Instant::now();
        for result in [ACCEPTED, MavResult::MAV_RESULT_FAILED] {
            let mut c = AccelCal::new();
            c.start_level(TARGET, true, t0, wall()).unwrap();
            c.on_ack(&ack(PREFLIGHT, result), t0 + ms(500));
            assert_eq!(
                c.start_level(TARGET, true, t0 + ms(5400), wall()),
                Err(CalError::TooSoon { wait_ms: 100 }),
                "{result:?}"
            );
            assert!(c.start_level(TARGET, true, t0 + ms(5500), wall()).is_ok());
        }
        // Anche un livello rimasto senza ACK: la scheda può averlo fatto.
        let mut c = AccelCal::new();
        c.start_level(TARGET, true, t0, wall()).unwrap();
        c.tick(t0 + ACK_WAIT, true);
        let end = t0 + ACK_WAIT;
        assert_eq!(
            c.start_level(TARGET, true, end + ms(4900), wall()),
            Err(CalError::TooSoon { wait_ms: 100 })
        );
        // Dopo un riavvio riconosciuto, dai testi dell'accensione nuova.
        let mut c = AccelCal::new();
        c.on_board_restart_since(t0 + ms(300), t0 + ms(200));
        assert_eq!(
            c.start_level(TARGET, true, t0 + ms(5100), wall()),
            Err(CalError::TooSoon { wait_ms: 100 })
        );
        assert!(c.start_level(TARGET, true, t0 + ms(5200), wall()).is_ok());
        // I giroscopi e le sei pose non hanno attesa.
        let mut c = AccelCal::new();
        c.start_level(TARGET, true, t0, wall()).unwrap();
        c.on_ack(&ack(PREFLIGHT, ACCEPTED), t0);
        assert!(c.start_gyro(TARGET, t0 + ms(1), wall()).is_ok());
    }

    /// La conferma della livella vale per una sessione sola: ogni procedura
    /// nuova (sei pose, ripresa, livello, giroscopi) comincia senza.
    #[test]
    fn each_session_starts_without_the_spirit_level() {
        let t0 = Instant::now();
        let mut c = AccelCal::new();
        c.set_level_checked(true);
        c.start(TARGET, t0, wall()).unwrap();
        assert!(!c.level_checked());
        // Confermata durante la sessione, resta fino alla sua fine.
        c.on_ack(&ack(PREFLIGHT, ACCEPTED), t0);
        c.on_command_long(&request(1.0), t0, wall());
        c.set_level_checked(true);
        c.on_command_long(&request(2.0), t0 + ms(1000), wall());
        assert!(c.level_checked());
        c.on_command_long(&request(ACCELCAL_FAILED), t0 + ms(2000), wall());
        assert!(c.level_checked());
        // Il livello la vuole e la consuma.
        c.start_level(TARGET, true, t0 + ms(2000), wall()).unwrap();
        assert!(!c.view().level_checked);
        // La ripresa di una sessione della scheda comincia senza.
        let mut c = AccelCal::new();
        c.set_level_checked(true);
        c.on_command_long(&request(1.0), t0, wall());
        assert!(!c.level_checked());
        // E così i giroscopi.
        let mut c = AccelCal::new();
        c.set_level_checked(true);
        c.start_gyro(TARGET, t0, wall()).unwrap();
        assert!(!c.level_checked());
    }

    /// Uscendo da `Connected` il silenzio contato si azzera: al ritorno la
    /// scheda ha di nuovo `SILENCE_LIMIT` interi per farsi sentire.
    #[test]
    fn leaving_the_link_clears_the_silence() {
        let t0 = Instant::now();
        let mut c = in_pose(AccelPose::Level, t0);
        c.tick(t0 + ms(3000), true);
        c.on_link_left();
        c.tick(t0 + ms(3500), false);
        c.tick(t0 + ms(8400), true);
        assert_eq!(c.view().phase, pose_phase(AccelPose::Level, None, false));
        c.tick(t0 + ms(8500), true);
        assert_eq!(c.view().phase, interrupted(InterruptCause::Silence));
    }

    #[test]
    fn trim_ok_text_is_captured() {
        let t0 = Instant::now();
        let mut c = AccelCal::new();
        c.start_level(TARGET, true, t0, wall()).unwrap();
        // Fuori dal livello il testo non conta; qui sì.
        c.on_text("Trim OK: roll=0.52 pitch=-1.03", t0 + ms(100));
        c.on_ack(&ack(PREFLIGHT, ACCEPTED), t0 + ms(500));
        assert_eq!(
            c.view().phase,
            AccelPhase::Finished(AccelOutcome::Level {
                result: ACCEPTED,
                trim_deg: Some((0.52, -1.03))
            })
        );
        // Un testo arrivato fuori dal livello non entra nel livello dopo.
        let mut c = AccelCal::new();
        c.on_text("Trim OK: roll=0.52 pitch=-1.03", t0);
        c.start_level(TARGET, true, t0, wall()).unwrap();
        c.on_ack(&ack(PREFLIGHT, MavResult::MAV_RESULT_FAILED), t0);
        assert_eq!(
            c.view().phase,
            AccelPhase::Finished(AccelOutcome::Level {
                result: MavResult::MAV_RESULT_FAILED,
                trim_deg: None
            })
        );
        // Senza ACK: NoAck.
        let mut c = AccelCal::new();
        c.start_level(TARGET, true, t0, wall()).unwrap();
        c.tick(t0 + ACK_WAIT, true);
        assert_eq!(c.view().phase, AccelPhase::Finished(AccelOutcome::NoAck));
    }

    #[test]
    fn gyro_sends_param1_and_waits_for_the_ack() {
        let t0 = Instant::now();
        let mut c = AccelCal::new();
        let m = long(c.start_gyro(TARGET, t0, wall()).unwrap());
        assert_eq!(m.command, PREFLIGHT);
        assert_eq!(
            [m.param1, m.param2, m.param3, m.param4, m.param5, m.param6, m.param7],
            [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        );
        assert_eq!(c.busy(), Some(Flow::Gyro));
        c.tick(t0 + ms(34_900), true);
        assert_eq!(c.view().phase, AccelPhase::Gyro { since: t0 });
        c.on_ack(&ack(PREFLIGHT, ACCEPTED), t0 + ms(35_000));
        assert_eq!(
            c.view().phase,
            AccelPhase::Finished(AccelOutcome::Gyro(ACCEPTED))
        );
        // Dopo i giroscopi il livello non deve aspettare.
        assert!(c.start_level(TARGET, true, t0 + ms(35_001), wall()).is_ok());
    }

    #[test]
    fn board_restart_interrupts_the_session() {
        let t0 = Instant::now();
        let mut c = in_pose(AccelPose::Level, t0);
        c.on_command_long(&request(2.0), t0 + ms(100), wall());
        c.on_board_restart(t0 + ms(200));
        let v = c.view();
        assert_eq!(v.phase, interrupted(InterruptCause::BoardRestart));
        // Le pose confermate non valgono più: la scheda le ha perse.
        assert!(v.done.is_empty());
        assert!(c.confirmed_means().is_empty());
        assert_eq!(v.finished_at, Some(t0 + ms(200)));
        // Il livello dopo aspetta come dopo ogni fine delle sei pose.
        assert_eq!(
            c.start_level(TARGET, true, t0 + ms(5100), wall()),
            Err(CalError::TooSoon { wait_ms: 100 })
        );

        // Senza richieste per 5,1 s a collegamento vivo.
        let mut c = in_pose(AccelPose::Level, t0);
        c.tick(t0 + ms(2000), true);
        c.tick(t0 + ms(5100), true);
        assert_eq!(c.view().phase, interrupted(InterruptCause::Silence));
        assert_eq!(c.view().finished_at, Some(t0 + ms(5100)));

        // Senza collegamento il tempo non conta.
        let mut c = in_pose(AccelPose::Level, t0);
        c.tick(t0 + ms(10_000), false);
        assert_eq!(c.view().phase, pose_phase(AccelPose::Level, None, false));
        c.tick(t0 + ms(14_900), true);
        assert_eq!(c.view().phase, pose_phase(AccelPose::Level, None, false));
        // Una richiesta azzera il silenzio.
        c.on_command_long(&request(1.0), t0 + ms(14_950), wall());
        c.tick(t0 + ms(19_900), true);
        assert_eq!(c.view().phase, pose_phase(AccelPose::Level, None, false));

        // Fuori da una procedura il riavvio non cambia niente.
        let mut c = AccelCal::new();
        c.on_board_restart(t0);
        assert_eq!(c.view().phase, AccelPhase::Idle);
        // Il livello e i giroscopi sono interrotti anche loro.
        let mut c = AccelCal::new();
        c.start_gyro(TARGET, t0, wall()).unwrap();
        c.on_board_restart(t0);
        assert_eq!(c.view().phase, interrupted(InterruptCause::BoardRestart));
    }

    /// Il riavvio riconosciuto tardi (la versione che conferma la stessa
    /// scheda arriva dopo i 5 s del silenzio): una procedura finita per il
    /// silenzio dopo il primo segno del nuovo avvio era del riavvio, e lo
    /// dice. Finita per il silenzio prima del segno resta com'era.
    #[test]
    fn a_silence_after_the_restart_sign_becomes_the_restart() {
        let t0 = Instant::now();
        let mut c = in_pose(AccelPose::Level, t0);
        c.tick(t0 + ms(5100), true);
        assert_eq!(c.view().phase, interrupted(InterruptCause::Silence));
        c.on_board_restart_since(t0 + ms(9000), t0 + ms(100));
        let v = c.view();
        assert_eq!(v.phase, interrupted(InterruptCause::BoardRestart));
        assert_eq!(v.finished_at, Some(t0 + ms(5100)));
        assert!(v.done.is_empty());
        assert!(c.confirmed_means().is_empty());

        let mut c = in_pose(AccelPose::Level, t0);
        c.tick(t0 + ms(5100), true);
        c.on_board_restart_since(t0 + ms(9000), t0 + ms(6000));
        assert_eq!(c.view().phase, interrupted(InterruptCause::Silence));
    }

    #[test]
    fn clear_only_after_the_end() {
        let t0 = Instant::now();
        let mut c = in_pose(AccelPose::Level, t0);
        assert_eq!(c.clear(), Err(CalError::Busy(Flow::Accel)));
        c.set_auto_confirm(true);
        c.set_level_checked(true);
        c.on_command_long(&request(ACCELCAL_FAILED), t0, wall());
        assert_eq!(c.clear(), Ok(()));
        let v = c.view();
        assert_eq!(v.phase, AccelPhase::Idle);
        assert!(v.done.is_empty() && v.started_at.is_none() && v.finished_at.is_none());
        // La scelta della conferma automatica resta; la livella era della
        // sessione finita.
        assert!(v.auto_confirm && !v.level_checked);
    }

    /// La riuscita aspetta il riavvio anche dopo `Clear` e dopo un'altra
    /// sessione fallita; un riavvio riconosciuto la chiude, e lo dice.
    #[test]
    fn a_success_waits_for_a_reboot_until_the_board_restarts() {
        let t0 = Instant::now();
        let mut c = in_pose(AccelPose::Back, t0);
        assert_eq!(c.view().success_needs_reboot, None);
        let end = t0 + ms(100);
        c.on_command_long(&request(ACCELCAL_SUCCESS), end, wall());
        let v = c.view();
        assert_eq!(v.success_needs_reboot, Some(end));
        assert!(!v.restarted_after_success);
        assert_eq!(c.clear(), Ok(()));
        assert_eq!(c.view().success_needs_reboot, Some(end));
        // Un'altra sessione, fallita: la riuscita di prima aspetta ancora.
        c.on_command_long(&request(1.0), t0 + ms(200), wall());
        c.on_command_long(&request(ACCELCAL_FAILED), t0 + ms(300), wall());
        assert_eq!(c.view().success_needs_reboot, Some(end));
        // Il riavvio riconosciuto.
        let restart = t0 + ms(400);
        c.on_board_restart(restart);
        let v = c.view();
        assert_eq!(v.success_needs_reboot, None);
        assert!(v.restarted_after_success);
        assert_eq!(v.restarted_at, Some(restart));
        // Un riavvio senza riuscita in attesa non dice niente di nuovo; una
        // riuscita nuova lo azzera.
        let mut c = in_pose(AccelPose::Back, t0);
        c.on_board_restart(t0 + ms(10));
        assert!(!c.view().restarted_after_success);
        let mut c = in_pose(AccelPose::Back, t0);
        c.on_command_long(&request(ACCELCAL_SUCCESS), t0 + ms(10), wall());
        c.on_board_restart(t0 + ms(20));
        c.on_command_long(&request(1.0), t0 + ms(30), wall());
        for p in [2.0, 3.0, 4.0, 5.0, 6.0] {
            c.on_command_long(&request(p), t0 + ms(40), wall());
        }
        c.on_command_long(&request(ACCELCAL_SUCCESS), t0 + ms(50), wall());
        let v = c.view();
        assert_eq!(v.success_needs_reboot, Some(t0 + ms(50)));
        assert!(!v.restarted_after_success);
    }

    // Il lato del worker.

    fn raw_imu(at_ms: u64, acc: [i16; 3], gyro_mrad_s: [i16; 3]) -> MavMessage {
        MavMessage::RAW_IMU(RAW_IMU_DATA {
            time_usec: at_ms * 1000,
            xacc: acc[0],
            yacc: acc[1],
            zacc: acc[2],
            xgyro: gyro_mrad_s[0],
            ygyro: gyro_mrad_s[1],
            zgyro: gyro_mrad_s[2],
            ..RAW_IMU_DATA::DEFAULT
        })
    }

    fn scaled_imu2(at_ms: u32, acc: [i16; 3], gyro_mrad_s: [i16; 3]) -> MavMessage {
        MavMessage::SCALED_IMU2(SCALED_IMU2_DATA {
            time_boot_ms: at_ms,
            xacc: acc[0],
            yacc: acc[1],
            zacc: acc[2],
            xgyro: gyro_mrad_s[0],
            ygyro: gyro_mrad_s[1],
            zgyro: gyro_mrad_s[2],
            ..SCALED_IMU2_DATA::DEFAULT
        })
    }

    #[test]
    fn imu_messages_are_converted_to_ms_mg_and_rad_s() {
        let (imu, s) = imu_sample(&raw_imu(1234, [10, -20, -1000], [50, -100, 0])).unwrap();
        assert_eq!(imu, 0);
        assert_eq!(s.at_ms, 1234);
        assert_eq!(s.acc_mg, [10.0, -20.0, -1000.0]);
        assert_eq!(s.gyro_rad_s, [0.05, -0.1, 0.0]);
        let (imu, s) = imu_sample(&scaled_imu2(1234, [0, 1000, 3], [0, 0, 7])).unwrap();
        assert_eq!(imu, 1);
        assert_eq!(s.at_ms, 1234);
        assert_eq!(s.acc_mg, [0.0, 1000.0, 3.0]);
        assert_eq!(s.gyro_rad_s, [0.0, 0.0, 0.007]);
        assert_eq!(imu_sample(&MavMessage::HEARTBEAT(Default::default())), None);
    }

    /// Il lato del worker in `Pose { pose }` all'istante `t0`.
    fn link_in_pose(pose: AccelPose, t0: Instant) -> AccelLink {
        let mut a = AccelLink {
            cal: in_pose(pose, t0),
            ..AccelLink::default()
        };
        a.sync();
        a
    }

    /// Campioni delle due IMU ogni 40 ms con il tempo della scheda da `from`
    /// a `to` ms, arrivati al worker a `t0` più lo stesso tempo.
    fn feed(a: &mut AccelLink, t0: Instant, from: u64, to: u64, acc: [i16; 3], gyro: [i16; 3]) {
        let mut t = from;
        while t <= to {
            let at = t0 + ms(t);
            a.on_imu(&raw_imu(t, acc, gyro), at);
            a.on_imu(&scaled_imu2(u32::try_from(t).unwrap(), acc, gyro), at);
            t += 40;
        }
    }

    const LEVEL: [i16; 3] = [0, 0, -1000];

    #[test]
    fn worker_side_verdict_on_real_shaped_messages() {
        let t0 = Instant::now();
        let mut a = link_in_pose(AccelPose::Level, t0);
        a.cal.set_level_checked(true);
        feed(&mut a, t0, 0, 1400, LEVEL, [0; 3]);
        let v = a.verdict(t0 + ms(1400)).unwrap();
        assert!(v.ready, "{v:?}");
        // Il tempo di RAW_IMU è in µs: 1400 ms di permanenza, non 1400 s.
        assert_eq!(v.imu[0].still_ms, 1400);
        assert_eq!(v.imu[1].still_ms, 1400);
        assert_eq!(v.streams_gap_ms, Some(0));
        assert_eq!(v.imu[0].mean_mg, Some([0.0, 0.0, -1000.0]));
        assert_eq!(a.view(t0 + ms(1400)).imu_live, [true; 2]);
        // 50 mrad/s sono 0,05 rad/s: fermo. 150 mrad/s no.
        let mut a = link_in_pose(AccelPose::Level, t0);
        a.cal.set_level_checked(true);
        feed(&mut a, t0, 0, 1400, LEVEL, [50, 0, 0]);
        let v = a.verdict(t0 + ms(1400)).unwrap();
        assert!(v.ready, "{v:?}");
        assert!((v.imu[0].gyro_rad_s.unwrap() - 0.05).abs() < 1e-9);
        let mut a = link_in_pose(AccelPose::Level, t0);
        a.cal.set_level_checked(true);
        feed(&mut a, t0, 0, 1400, LEVEL, [150, 0, 0]);
        assert!(!a.verdict(t0 + ms(1400)).unwrap().ready);
    }

    #[test]
    fn ready_drops_when_samples_stop_arriving() {
        let t0 = Instant::now();
        let mut a = link_in_pose(AccelPose::Level, t0);
        a.cal.set_level_checked(true);
        feed(&mut a, t0, 0, 1400, LEVEL, [0; 3]);
        assert!(a.verdict(t0 + ms(1900)).unwrap().ready);
        assert_eq!(a.view(t0 + ms(1900)).imu_live, [true; 2]);
        let v = a.verdict(t0 + ms(1901)).unwrap();
        assert!(!v.ready);
        // Gli altri controlli restano veri: il solo motivo è l'età dei dati.
        assert!(v.streams_ok && v.imu.iter().all(|c| c.still_ok && c.angle_ok));
        assert_eq!(a.view(t0 + ms(1901)).imu_live, [false; 2]);
        // Una conferma a quell'istante è rifiutata.
        assert_eq!(
            a.confirm(TARGET, AccelPose::Level, t0 + ms(1901)),
            Err(CalError::PoseNotVerified)
        );
        assert!(a.confirm(TARGET, AccelPose::Level, t0 + ms(1900)).is_ok());
    }

    #[test]
    fn one_imu_board_is_never_ready() {
        let t0 = Instant::now();
        let mut a = link_in_pose(AccelPose::Level, t0);
        a.cal.set_level_checked(true);
        let mut t = 0;
        while t <= 2000 {
            a.on_imu(&raw_imu(t, LEVEL, [0; 3]), t0 + ms(t));
            t += 40;
        }
        let v = a.verdict(t0 + ms(2000)).unwrap();
        assert!(!v.ready);
        assert_eq!(v.imu[1].mean_mg, None);
        assert!(!v.streams_ok);
        assert_eq!(a.view(t0 + ms(2000)).imu_live, [true, false]);
    }

    #[test]
    fn monitor_restarts_with_each_new_request() {
        let t0 = Instant::now();
        let mut a = link_in_pose(AccelPose::Level, t0);
        a.cal.set_level_checked(true);
        feed(&mut a, t0, 0, 1400, LEVEL, [0; 3]);
        a.cal
            .confirm(TARGET, AccelPose::Level, true, t0 + ms(1400))
            .unwrap();
        // La stessa posa ripetuta non azzera.
        a.cal.on_command_long(&request(1.0), t0 + ms(1400), wall());
        a.sync();
        assert_eq!(a.verdict(t0 + ms(1400)).unwrap().imu[0].still_ms, 1400);
        // Una posa nuova sì.
        a.cal.on_command_long(&request(2.0), t0 + ms(1440), wall());
        a.sync();
        let v = a.verdict(t0 + ms(1440)).unwrap();
        assert_eq!(v.pose, AccelPose::LeftDown);
        assert_eq!(v.imu[0].mean_mg, None);
        // E così un avvio nuovo nella stessa posa.
        let mut a = link_in_pose(AccelPose::Level, t0);
        feed(&mut a, t0, 0, 1400, LEVEL, [0; 3]);
        a.cal
            .on_command_long(&request(ACCELCAL_FAILED), t0 + ms(1400), wall());
        a.cal.start(TARGET, t0 + ms(1400), wall()).unwrap();
        a.cal.on_command_long(&request(1.0), t0 + ms(1420), wall());
        a.sync();
        assert_eq!(a.verdict(t0 + ms(1420)).unwrap().imu[0].mean_mg, None);
    }

    #[test]
    fn link_confirm_records_the_means_of_the_echo() {
        let t0 = Instant::now();
        let mut a = link_in_pose(AccelPose::Level, t0);
        a.cal.set_level_checked(true);
        feed(&mut a, t0, 0, 1400, LEVEL, [0; 3]);
        a.confirm(TARGET, AccelPose::Level, t0 + ms(1400)).unwrap();
        a.cal.on_command_long(&request(2.0), t0 + ms(2000), wall());
        a.sync();
        assert_eq!(a.cal.confirmed_means(), &[[[0.0, 0.0, -1000.0]; 2]]);
        // La posa dopo, troppo vicina alla prima, non è pronta.
        feed(&mut a, t0, 2040, 3500, LEVEL, [0; 3]);
        let v = a.verdict(t0 + ms(3500)).unwrap();
        assert!(!v.ready);
        assert_eq!(v.imu[0].separation_deg, Some(0.0));
    }

    /// Il riavvio lo riconosce solo il worker (`on_board_restart`): un tempo
    /// delle IMU che torna indietro fa ripartire la serie del monitor, ma non
    /// interrompe la sessione e non cambia il segno dei riavvii.
    #[test]
    fn only_the_worker_recognises_a_restart() {
        let t0 = Instant::now();
        let mut a = link_in_pose(AccelPose::Level, t0);
        feed(&mut a, t0, 10_000, 11_400, LEVEL, [0; 3]);
        a.cal
            .on_command_long(&request(2.0), t0 + ms(11_400), wall());
        a.sync();
        feed(&mut a, t0, 11_440, 12_000, LEVEL, [0; 3]);
        assert!(a.verdict(t0 + ms(12_000)).unwrap().imu[0].mean_mg.is_some());
        // Il tempo delle IMU torna a 100 ms: la serie riparte da lì.
        a.on_imu(&raw_imu(100, LEVEL, [0; 3]), t0 + ms(12_040));
        let v = a.view(t0 + ms(12_040));
        assert!(matches!(v.phase, AccelPhase::Pose { .. }), "{v:?}");
        assert_eq!(v.restart_epoch, 0);
        assert_eq!(v.verdict.unwrap().imu[0].still_ms, 0);
        // Il riavvio riconosciuto dal worker interrompe la sessione.
        a.on_board_restart(t0 + ms(12_100), t0 + ms(12_040));
        let v = a.view(t0 + ms(12_100));
        assert_eq!(v.phase, interrupted(InterruptCause::BoardRestart));
        assert_eq!(v.finished_at, Some(t0 + ms(12_100)));
        assert!(v.done.is_empty());
        assert_eq!(v.restart_epoch, 1);
        assert_eq!(v.restarted_at, Some(t0 + ms(12_040)));
        assert_eq!(v.verdict, None);
    }

    #[test]
    fn link_loss_forgets_the_samples() {
        let t0 = Instant::now();
        let mut a = link_in_pose(AccelPose::Level, t0);
        a.cal.set_level_checked(true);
        feed(&mut a, t0, 0, 1400, LEVEL, [0; 3]);
        a.on_link_lost();
        let v = a.verdict(t0 + ms(1400)).unwrap();
        assert!(!v.ready);
        assert_eq!(v.imu[0].mean_mg, None);
        assert_eq!(a.view(t0 + ms(1400)).imu_live, [false; 2]);
        // La posa richiesta resta.
        assert_eq!(a.view(t0).phase, pose_phase(AccelPose::Level, None, false));
    }

    #[test]
    fn auto_confirm_is_due_only_when_ready_and_not_echoed() {
        let t0 = Instant::now();
        let mut a = link_in_pose(AccelPose::Level, t0);
        a.cal.set_level_checked(true);
        feed(&mut a, t0, 0, 1400, LEVEL, [0; 3]);
        assert_eq!(a.auto_confirm_due(t0 + ms(1400)), None);
        a.cal.set_auto_confirm(true);
        assert_eq!(a.auto_confirm_due(t0 + ms(1400)), Some(AccelPose::Level));
        assert_eq!(a.auto_confirm_due(t0 + ms(2000)), None, "dati vecchi");
        a.confirm(TARGET, AccelPose::Level, t0 + ms(1400)).unwrap();
        assert_eq!(a.auto_confirm_due(t0 + ms(1400)), None);
        // Lo stesso rifiuto si registra una volta per richiesta.
        assert!(a.auto_refused(&CalError::Armed));
        assert!(!a.auto_refused(&CalError::Armed));
        assert!(a.auto_refused(&CalError::NotSent));
        a.cal.on_command_long(&request(2.0), t0 + ms(2000), wall());
        a.sync();
        assert!(a.auto_refused(&CalError::NotSent));
    }

    #[test]
    fn interrupt_causes_read_in_italian() {
        assert_eq!(
            InterruptCause::BoardRestart.text(),
            "Calibrazione interrotta: la scheda è ripartita e ha perso le pose confermate"
        );
        assert_eq!(
            InterruptCause::Silence.text(),
            "Calibrazione interrotta: nessuna richiesta dalla scheda per 5 s a collegamento \
             vivo (scelta della procedura)"
        );
    }

    #[test]
    fn a_lower_pose_request_is_ignored() {
        let t0 = Instant::now();
        let mut c = in_pose(AccelPose::Level, t0);
        c.on_command_long(&request(3.0), t0 + ms(1000), wall());
        assert_eq!(c.view().done, vec![AccelPose::Level]);
        // Una richiesta vecchia della posa 2 arriva dopo: niente cambia.
        c.on_command_long(&request(2.0), t0 + ms(1100), wall());
        let v = c.view();
        assert_eq!(v.phase, pose_phase(AccelPose::RightDown, None, false));
        assert_eq!(v.done, vec![AccelPose::Level]);
        // E non azzera il silenzio: conta solo la posa in corso.
        c.tick(t0 + ms(6000), true);
        assert_eq!(c.view().phase, interrupted(InterruptCause::Silence));
    }

    #[test]
    fn trim_ok_after_the_level_ack_counts_for_2_s() {
        let t0 = Instant::now();
        let trim = "Trim OK: roll=0.52 pitch=-1.03 yaw=0.00";
        let level = |trim_deg| {
            AccelPhase::Finished(AccelOutcome::Level {
                result: ACCEPTED,
                trim_deg,
            })
        };
        // ACK prima, testo entro 2 s.
        let mut c = AccelCal::new();
        c.start_level(TARGET, true, t0, wall()).unwrap();
        c.on_ack(&ack(PREFLIGHT, ACCEPTED), t0 + ms(500));
        assert_eq!(c.view().phase, level(None));
        c.on_text(trim, t0 + ms(2500));
        assert_eq!(c.view().phase, level(Some((0.52, -1.03))));
        // Testo oltre i 2 s: non conta.
        let mut c = AccelCal::new();
        c.start_level(TARGET, true, t0, wall()).unwrap();
        c.on_ack(&ack(PREFLIGHT, ACCEPTED), t0 + ms(500));
        c.on_text(trim, t0 + ms(2501));
        assert_eq!(c.view().phase, level(None));
        // Testo prima dell'ACK: come sempre.
        let mut c = AccelCal::new();
        c.start_level(TARGET, true, t0, wall()).unwrap();
        c.on_text(trim, t0 + ms(400));
        c.on_ack(&ack(PREFLIGHT, ACCEPTED), t0 + ms(500));
        assert_eq!(c.view().phase, level(Some((0.52, -1.03))));
        // Dopo i giroscopi un "Trim OK" non entra da nessuna parte.
        let mut c = AccelCal::new();
        c.start_gyro(TARGET, t0, wall()).unwrap();
        c.on_ack(&ack(PREFLIGHT, ACCEPTED), t0);
        c.on_text(trim, t0 + ms(100));
        assert_eq!(
            c.view().phase,
            AccelPhase::Finished(AccelOutcome::Gyro(ACCEPTED))
        );
    }

    #[test]
    fn a_new_start_waits_3_s_after_no_ack() {
        let t0 = Instant::now();
        let mut c = AccelCal::new();
        c.start(TARGET, t0, wall()).unwrap();
        let end = t0 + ACK_WAIT;
        c.tick(end, true);
        assert_eq!(c.view().phase, AccelPhase::Finished(AccelOutcome::NoAck));
        let late = Err(CalError::LateAckWindow { wait_ms: 100 });
        assert_eq!(c.start(TARGET, end + ms(2900), wall()), late);
        assert_eq!(c.start_gyro(TARGET, end + ms(2900), wall()), late);
        assert_eq!(c.start_level(TARGET, true, end + ms(2900), wall()), late);
        // Un ACK in ritardo nella finestra non cambia niente.
        c.on_ack(&ack(PREFLIGHT, ACCEPTED), end + ms(2950));
        assert_eq!(c.view().phase, AccelPhase::Finished(AccelOutcome::NoAck));
        assert!(c.start(TARGET, end + ms(3000), wall()).is_ok());
        // Dopo una fine con l'ACK nessuna attesa.
        let mut c = AccelCal::new();
        c.start_gyro(TARGET, t0, wall()).unwrap();
        c.on_ack(&ack(PREFLIGHT, ACCEPTED), t0 + ms(10));
        assert!(c.start_gyro(TARGET, t0 + ms(11), wall()).is_ok());
    }

    #[test]
    fn auto_retry_waits_after_a_refused_echo() {
        let t0 = Instant::now();
        let mut a = link_in_pose(AccelPose::Level, t0);
        a.cal.set_level_checked(true);
        a.cal.set_auto_confirm(true);
        // Tutti gli istanti vanno avanti: dati fino a 1400 ms, conferma,
        // eco rifiutato a 1500, dati che continuano ad arrivare.
        feed(&mut a, t0, 0, 1400, LEVEL, [0; 3]);
        a.confirm(TARGET, AccelPose::Level, t0 + ms(1400)).unwrap();
        a.cal
            .on_ack(&ack(POS, MavResult::MAV_RESULT_FAILED), t0 + ms(1500));
        feed(&mut a, t0, 1440, 1600, LEVEL, [0; 3]);
        assert_eq!(a.auto_confirm_due(t0 + ms(1600)), None);
        feed(&mut a, t0, 1640, 2960, LEVEL, [0; 3]);
        // Rifiutato a 1500 ms: la conferma automatica aspetta fino a 3000.
        assert_eq!(a.auto_confirm_due(t0 + ms(2999)), None);
        assert_eq!(a.auto_confirm_due(t0 + ms(3000)), Some(AccelPose::Level));

        // Il pulsante invece non aspetta, e una posa nuova riparte senza
        // attesa.
        let mut a = link_in_pose(AccelPose::Level, t0);
        a.cal.set_level_checked(true);
        a.cal.set_auto_confirm(true);
        feed(&mut a, t0, 0, 1400, LEVEL, [0; 3]);
        a.confirm(TARGET, AccelPose::Level, t0 + ms(1400)).unwrap();
        a.cal
            .on_ack(&ack(POS, MavResult::MAV_RESULT_FAILED), t0 + ms(1500));
        feed(&mut a, t0, 1440, 2000, LEVEL, [0; 3]);
        assert!(a.cal.auto_retry_held(t0 + ms(2000)));
        assert!(a.confirm(TARGET, AccelPose::Level, t0 + ms(2000)).is_ok());
        a.cal
            .on_ack(&ack(POS, MavResult::MAV_RESULT_FAILED), t0 + ms(2010));
        a.cal.on_command_long(&request(2.0), t0 + ms(2020), wall());
        assert!(!a.cal.auto_retry_held(t0 + ms(2030)));
    }

    /// Il «Trim OK» di un livello arriva prima che un altro livello possa
    /// partire: i 5 s del firmware dopo un livello (`LEVEL_AFTER_LEVEL`) sono
    /// più lunghi di `TRIM_AFTER_ACK`. Un livello rifiutato non prende il
    /// testo che arriva dopo il suo ACK.
    #[test]
    fn the_trim_text_of_a_level_cannot_fall_on_the_next() {
        assert!(LEVEL_AFTER_LEVEL > TRIM_AFTER_ACK);
        let t0 = Instant::now();
        let trim = "Trim OK: roll=0.52 pitch=-1.03 yaw=0.00";
        let mut c = AccelCal::new();
        c.start_level(TARGET, true, t0, wall()).unwrap();
        let failed = MavResult::MAV_RESULT_FAILED;
        c.on_ack(&ack(PREFLIGHT, failed), t0 + ms(500));
        c.on_text(trim, t0 + ms(600));
        assert_eq!(
            c.view().phase,
            AccelPhase::Finished(AccelOutcome::Level {
                result: failed,
                trim_deg: None
            })
        );
        assert!(matches!(
            c.start_level(TARGET, true, t0 + ms(2600), wall()),
            Err(CalError::TooSoon { .. })
        ));
    }
}
