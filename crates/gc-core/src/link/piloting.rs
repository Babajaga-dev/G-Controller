//! Il collegamento al servizio del pilota (`Joypad_Sicurezza.md`): gli invii
//! di MANUAL_CONTROL con l'ora di ciascuno, i comandi al veicolo seguiti fino
//! alla risposta e i silenzi della prova al banco.
//!
//! Il worker resta l'unica uscita verso la scheda. Le parti pure (`ManualLog`,
//! `VehicleCommands`) prendono l'istante da chi le chiama: i test le provano
//! con istanti virtuali, così i tempi esatti non dipendono dal carico.

use std::collections::VecDeque;
use std::time::{Duration, Instant};

use mavlink::dialects::ardupilotmega::{MavCmd, MavMessage, MavResult, COMMAND_ACK_DATA};

use super::{LinkState, Worker, GCS_COMPONENT_ID, GCS_SYSTEM_ID};
use crate::pilot::{
    CommandId, CommandResult, Interruption, ManualControl, Refusal, VehicleCommand, BENCH_MUTE_MAX,
    COMMAND_ATTEMPTS, COMMAND_RETRY, GUIDED_MODE, SNAPSHOT_MAX_AGE,
};

/// Un intervallo fra due MANUAL_CONTROL oltre questo è un buco.
pub const GAP_LIMIT: Duration = Duration::from_millis(100);
/// La finestra del buco peggiore.
pub const GAP_WINDOW: Duration = Duration::from_secs(10);
/// Comandi tenuti in `Shared::commands`.
const COMMANDS_KEPT: usize = 64;

/// I silenzi della prova al banco.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mute {
    /// «Ferma l'invio»: si scarta solo MANUAL_CONTROL, l'HEARTBEAT della GCS
    /// continua.
    ManualOnly,
    /// «Silenzia tutto»: si scarta ogni invio, HEARTBEAT compreso; la
    /// ricezione continua. Solo «Spegni i motori» passa, e chiude il silenzio.
    All,
}

/// Come è finito un silenzio della prova al banco.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SilenceEnd {
    /// Dopo `BENCH_MUTE_MAX`.
    Timeout,
    /// Con `Command::BenchUnmute`.
    Unmuted,
    /// Con un HEARTBEAT della scheda disarmata.
    Disarmed,
    /// Interrotto da «Spegni i motori», che parte sempre.
    Kill,
    /// Collegamento nuovo o azzerato.
    LinkReset,
}

/// Gli invii di MANUAL_CONTROL partiti davvero, cioè passati al trasporto
/// senza errori.
#[derive(Default, Clone, Debug)]
pub struct ManualStats {
    /// Quanti dall'avvio del worker.
    pub sent: u64,
    /// Quanti caduti perché la scheda non è nota.
    pub dropped_no_target: u64,
    /// Quanti caduti con la scheda nota ma il trasporto chiuso (TCP in attesa
    /// di riaprirsi).
    pub dropped_no_link: u64,
    /// Quanti caduti perché sono rimasti in coda più di `SNAPSHOT_MAX_AGE`
    /// (levette vecchie non si mandano).
    pub dropped_stale: u64,
    /// Quanti caduti perché erano di un flusso finito con un cambio di scheda (la
    /// generazione in `Command::Manual` non è più `LinkStats::manual_stream`),
    /// quando che siano entrati in coda: erano per la scheda di prima.
    pub dropped_old_stream: u64,
    /// Quanti caduti perché il flusso cominciava (nessun invio dall'ultima
    /// pausa, `last_sent` vuoto) con l'identità della scheda non dimostrata:
    /// attivare il pilota non dà i comandi a una scheda di cui non si sa chi
    /// è. Un flusso già attivo non cade mai per l'identità.
    pub refused_unconfirmed: u64,
    /// Quanti il trasporto ha rifiutato con un errore.
    pub send_errors: u64,
    /// L'ora dell'ultimo; `None` prima del primo, dopo `ManualPause`, alla
    /// fine di un silenzio e dopo un `Connect` o `Disconnect`.
    pub last_sent: Option<Instant>,
    /// Gli intervalli oltre 100 ms fra due invii.
    pub gaps_over_100ms: u32,
    /// L'intervallo più lungo fra due invii, fra quelli finiti negli ultimi
    /// 10 s.
    pub worst_gap: Option<Duration>,
}

/// Un comando al veicolo con il suo esito.
#[derive(Clone, Debug)]
pub struct CommandRecord {
    pub id: CommandId,
    pub cmd: VehicleCommand,
    /// Gli invii fatti: 0 per un comando mai partito.
    pub attempts: u8,
    /// `None` finché il comando è aperto.
    pub result: Option<CommandResult>,
    /// L'arrivo della risposta della scheda che ha chiuso il comando, sullo stesso
    /// orologio degli HEARTBEAT; `None` per un comando chiuso senza risposta o aperto.
    pub answered_at: Option<Instant>,
}

/// Un «Spegni i motori» finito senza una risposta di accettazione della
/// scheda, con la causa (`KillCause`). Il contratto (revisione dell'unione
/// della base 0.1.4, N1, N3, N4; deciso dal coordinatore):
///
/// - **Ogni** arresto che si chiude senza un ACK accettato si segna qui, nel
///   momento in cui si sa che non avrà conferma: la strada verso la scheda si
///   perde (TCP chiuso, `Worker::retry_later`; UDP fallito, `Worker::reset`
///   con `Failed`; anche un arresto che non parte affatto, `NotSent`), il collegamento si
///   riapre (`Worker::attach`), l'utente lo chiude o lo rifà (`Connect`,
///   `Disconnect`), il collegamento rivela un'altra scheda
///   (`Worker::board_changed`, o un altro sistema/componente scelto
///   dall'heartbeat), i tentativi finiscono con il trasporto ancora aperto
///   (`NoAnswer`: Wi-Fi fuori portata su UDP, TCP senza chiusura, una scheda
///   viva che non risponde), o la scheda lo rifiuta (`Refused`). Un arresto
///   sostituito da uno più nuovo (`Superseded`) non si segna: conta l'esito
///   di quello nuovo, che a sua volta si conferma o si segna.
/// - Il segno **resta** (è della scheda, non del collegamento). Lo tolgono
///   solo un arresto più nuovo davvero **partito** e chiuso con un ACK
///   accettato, o la presa visione esplicita di chi lo mostra
///   (`Command::AcknowledgeKill` con il suo `id`). Non lo tolgono un arresto
///   mai partito, `Connect`, `Disconnect`, un collegamento fallito, un cambio di
///   scheda. Un arresto più nuovo non confermato ne prende il posto (resta il
///   più recente, con il suo istante); lo stesso arresto tiene la prima causa e
///   il primo istante.
///
/// Il worker non rimanda l'arresto da solo: al cambio di scheda rimandarlo
/// potrebbe spegnere i motori di un altro drone. Il rinvio alla stessa scheda
/// tornata armata, con le sue regole, lo fa il runtime del pilota
/// (`pilot::runtime`), che copia il segno in `PilotStatus::kill_unconfirmed`;
/// la fascia del pilota (task 19) lo mostra subito e in modo da non perderlo,
/// con `KillUnconfirmed::text`, e chiama la presa visione quando l'utente l'ha
/// visto. La presa visione di un arresto ancora aperto non vale.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct KillUnconfirmed {
    /// Il «Spegni i motori» abbandonato.
    pub id: CommandId,
    /// Quando è stato abbandonato, sull'orologio monotono.
    pub at: Instant,
    /// Perché.
    pub cause: KillCause,
}

/// Perché un «Spegni i motori» è finito senza conferma.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum KillCause {
    /// Il collegamento ha rivelato un'altra scheda.
    BoardChanged,
    /// Il collegamento con la scheda si è interrotto (TCP chiuso, UDP fallito,
    /// nessuna strada per il primo invio).
    LinkLost,
    /// I tentativi sono finiti senza risposta con il trasporto ancora aperto:
    /// la scheda fuori portata o muta.
    NoAnswer,
    /// La scheda ha risposto rifiutandolo.
    Refused,
    /// Il collegamento TCP si è riaperto con l'arresto ancora aperto.
    LinkReopened,
    /// L'utente ha chiuso o rifatto il collegamento (`Connect`, `Disconnect`).
    UserReset,
}

impl KillUnconfirmed {
    /// Il testo per l'interfaccia.
    pub fn text(&self) -> &'static str {
        match self.cause {
            KillCause::BoardChanged => "Arresto non confermato: la scheda è cambiata",
            KillCause::LinkLost => {
                "Arresto non confermato: il collegamento con la scheda si è interrotto"
            }
            KillCause::NoAnswer => "Arresto non confermato: la scheda non ha risposto",
            KillCause::Refused => "Arresto non confermato: la scheda l'ha rifiutato",
            KillCause::LinkReopened => {
                "Arresto non confermato: il collegamento si è chiuso e riaperto"
            }
            KillCause::UserReset => {
                "Arresto non confermato: il collegamento è stato chiuso o rifatto da qui"
            }
        }
    }
}

/// Il conto degli invii di MANUAL_CONTROL.
#[derive(Default)]
pub(super) struct ManualLog {
    stats: ManualStats,
    /// Gli intervalli fra due invii, con l'istante del secondo, degli ultimi
    /// 10 s.
    intervals: VecDeque<(Instant, Duration)>,
}

impl ManualLog {
    pub(super) fn stats(&self) -> &ManualStats {
        &self.stats
    }

    /// Un MANUAL_CONTROL è partito a `at`.
    pub(super) fn sent(&mut self, at: Instant) {
        if let Some(previous) = self.stats.last_sent {
            let gap = at.saturating_duration_since(previous);
            if gap > GAP_LIMIT {
                self.stats.gaps_over_100ms = self.stats.gaps_over_100ms.saturating_add(1);
            }
            self.intervals.push_back((at, gap));
            self.stats.worst_gap = self.stats.worst_gap.max(Some(gap));
        }
        self.stats.last_sent = Some(at);
        self.stats.sent += 1;
    }

    /// Il flusso si ferma apposta: la ripresa non conta come buco.
    pub(super) fn pause(&mut self) {
        self.stats.last_sent = None;
    }

    /// Dimentica gli intervalli finiti più di 10 s prima di `now`. `true` se
    /// il buco peggiore è cambiato.
    pub(super) fn expire(&mut self, now: Instant) -> bool {
        let before = self.intervals.len();
        while self
            .intervals
            .front()
            .is_some_and(|(t, _)| now.saturating_duration_since(*t) > GAP_WINDOW)
        {
            self.intervals.pop_front();
        }
        if self.intervals.len() == before {
            return false;
        }
        let worst = self.intervals.iter().map(|(_, gap)| *gap).max();
        let changed = worst != self.stats.worst_gap;
        self.stats.worst_gap = worst;
        changed
    }
}

/// Un comando con il suo record e, se è aperto, la prossima scadenza.
struct Entry {
    record: CommandRecord,
    /// Quando rimandarlo, o chiuderlo come `NoAck` dopo l'ultimo invio.
    /// `None` fra un invio e `VehicleCommands::sent`, e da chiuso.
    retry_at: Option<Instant>,
}

impl Entry {
    fn is_open(&self) -> bool {
        self.record.result.is_none()
    }

    fn close(&mut self, result: CommandResult) {
        self.record.result = Some(result);
        self.retry_at = None;
    }
}

/// Un invio ancora senza risposta: di quale comando, e fino a quando una
/// risposta può essere sua.
struct Unanswered {
    command: MavCmd,
    id: CommandId,
    expires: Instant,
}

/// Per quanto una risposta può essere di un invio: il tempo di tutti i
/// tentativi.
const ANSWER_WINDOW: Duration =
    Duration::from_millis(COMMAND_RETRY.as_millis() as u64 * COMMAND_ATTEMPTS as u64);

/// I comandi al veicolo: al più uno aperto per `MavCmd`, quindi al più
/// quattro.
#[derive(Default)]
pub(super) struct VehicleCommands {
    /// Gli ultimi, dal più vecchio.
    entries: VecDeque<Entry>,
    /// Gli invii senza risposta, dal più vecchio. COMMAND_ACK porta solo il
    /// `MavCmd`: ogni risposta va all'invio più vecchio dello stesso `MavCmd`.
    /// Così una risposta in ritardo, o doppia, a un comando già chiuso o
    /// sostituito non chiude quello nuovo: al più costa un tentativo in più o
    /// un `NoAck`, mai una conferma falsa.
    ///
    /// Resta un'ambiguità accettata: COMMAND_ACK non porta un numero
    /// dell'invio, e una risposta arrivata più di 1,2 s dopo il suo invio non
    /// lo trova più. Va al primo invio ancora valido dello stesso `MavCmd`: se
    /// è di un comando nuovo, lo chiude con l'esito della risposta vecchia.
    /// Chi guarda vede quell'esito sul comando nuovo (per esempio
    /// «accettato»); il modo e l'armamento a schermo vengono comunque
    /// dall'HEARTBEAT, che resta la conferma vera.
    unanswered: VecDeque<Unanswered>,
    /// L'ultimo Guided aperto, per il decollo dallo schermo che lo segue.
    guided: Option<CommandId>,
    /// Il primo altro comando aperto dopo `guided` (`Interruption::of`): da lì il
    /// decollo dallo schermo non parte più.
    after_guided: Option<Interruption>,
}

impl VehicleCommands {
    /// I record per `Shared::commands`.
    pub(super) fn records(&self) -> VecDeque<CommandRecord> {
        self.entries.iter().map(|e| e.record.clone()).collect()
    }

    /// Apre `cmd` verso `route` e restituisce il primo invio, con
    /// confirmation 0; il comando aperto con lo stesso `MavCmd` chiude come
    /// `Superseded`. Con `route` in errore il comando chiude subito con
    /// quell'esito. Armare o disarmare non sostituisce un «Spegni i motori»
    /// aperto: si rifiuta.
    ///
    /// Ogni comando del pilota, anche uno che poi non parte, chiude un
    /// NAV_TAKEOFF aperto come `Superseded`, senza altri tentativi: un modo, un
    /// disarmo, «Spegni i motori» o un Land sono una decisione del pilota, e un
    /// tentativo del decollo che arrivasse dopo un Loiter farebbe decollare in
    /// Loiter (`has_user_takeoff`, revisione del task 32, I2). Un disarmo o «Spegni i
    /// motori» chiudono anche il Guided aperto del decollo dallo schermo, allo stesso modo:
    /// un tentativo del Guided dopo il disarmo porterebbe in Guided una scheda che il
    /// pilota ha fermato (task 32, giro 4, m3).
    ///
    /// Il decollo dallo schermo (`after_guided`) parte solo con l'ultimo Guided aperto
    /// accettato dalla scheda, nessun altro comando aperto dopo di lui, da qualunque
    /// sorgente (il giro del pilota, la fascia, la pagina, la maniglia), e l'ultimo
    /// HEARTBEAT in Guided (`mode`, il `custom_mode` del worker): altrimenti chiude subito
    /// come `Refused` con il motivo (`Refusal::TakeoffAfter`,
    /// `Refusal::TakeoffWithoutGuided`, `Refusal::TakeoffNotInGuided`). Tutti i comandi passano da qui, uno alla volta e
    /// nell'ordine in cui vanno sul filo: un comando aperto prima del decollo gli sta
    /// davanti anche sul filo, e lo ferma; uno aperto dopo arriva alla scheda dopo il
    /// NAV_TAKEOFF, mandato in Guided (ri-revisione del task 32, N1).
    pub(super) fn open(
        &mut self,
        id: CommandId,
        cmd: VehicleCommand,
        route: Result<(u8, u8), CommandResult>,
        mode: Option<u32>,
    ) -> Option<MavMessage> {
        if !matches!(cmd, VehicleCommand::Takeoff { .. }) {
            self.close_takeoff();
        }
        if matches!(cmd, VehicleCommand::Disarm | VehicleCommand::ForceDisarm) {
            self.close_guided();
        }
        if cmd == VehicleCommand::Guided {
            self.guided = Some(id);
            self.after_guided = None;
        } else if let Some(i) = Interruption::of(&cmd) {
            self.after_guided.get_or_insert(i);
        }
        let refused = |result| CommandRecord {
            id,
            cmd,
            attempts: 0,
            result: Some(result),
            answered_at: None,
        };
        if let VehicleCommand::Takeoff {
            after_guided: true, ..
        } = cmd
        {
            if let Some(why) = self.screen_takeoff_refusal(mode) {
                self.push(refused(CommandResult::Refused(why)));
                return None;
            }
        }
        let target = match route {
            Ok(target) => target,
            Err(result) => {
                self.push(refused(result));
                return None;
            }
        };
        let weaker = matches!(cmd, VehicleCommand::Arm | VehicleCommand::Disarm);
        let kill_open = self
            .entries
            .iter()
            .any(|e| e.is_open() && e.record.cmd == VehicleCommand::ForceDisarm);
        if weaker && kill_open {
            self.push(refused(CommandResult::Refused(Refusal::KillPending)));
            return None;
        }
        if let Some(previous) = self.open_mut(cmd.mav_cmd()) {
            previous.close(CommandResult::Superseded);
        }
        self.push(CommandRecord {
            id,
            cmd,
            attempts: 1,
            result: None,
            answered_at: None,
        });
        Some(cmd.to_command_long(target, 0))
    }

    /// I comandi appena mandati aspettano la risposta per `COMMAND_RETRY` da
    /// `at`, l'istante dopo l'invio.
    pub(super) fn sent(&mut self, at: Instant) {
        // Anche senza risposte la coda resta corta: al più gli invii degli
        // ultimi 1,2 s.
        self.unanswered.retain(|u| u.expires > at);
        for e in &mut self.entries {
            if e.is_open() && e.retry_at.is_none() {
                e.retry_at = Some(at + COMMAND_RETRY);
                self.unanswered.push_back(Unanswered {
                    command: e.record.cmd.mav_cmd(),
                    id: e.record.id,
                    expires: at + ANSWER_WINDOW,
                });
            }
        }
    }

    /// Un «Spegni i motori» aperto ha un nuovo invio dovuto a `now`: non la
    /// scadenza finale, che lo chiude come `NoAck`.
    pub(super) fn kill_retry_due(&self, now: Instant) -> bool {
        self.entries.iter().any(|e| {
            e.record.cmd == VehicleCommand::ForceDisarm
                && e.record.attempts < COMMAND_ATTEMPTS
                && e.retry_at.is_some_and(|t| t <= now)
        })
    }

    /// Un «Spegni i motori» aperto ha la scadenza finale a `now`: tutti i
    /// tentativi sono partiti, e senza risposta si chiude `NoAck`.
    pub(super) fn kill_final_due(&self, now: Instant) -> bool {
        self.entries.iter().any(|e| {
            e.record.cmd == VehicleCommand::ForceDisarm
                && e.record.attempts >= COMMAND_ATTEMPTS
                && e.retry_at.is_some_and(|t| t <= now)
        })
    }

    /// Perché il decollo dallo schermo non parte adesso: un comando aperto dopo l'ultimo
    /// Guided, l'ultimo Guided non accettato (ancora aperto, rifiutato, senza risposta, o
    /// dimenticato con la scheda di prima), o l'ultimo HEARTBEAT (`mode`) che non dice
    /// Guided: un cambio di modo che non passa da qui (un failsafe della scheda, un'altra
    /// GCS, il radiocomando), visto all'istante dell'invio (task 32, giro 3, M1). `None`:
    /// parte.
    fn screen_takeoff_refusal(&self, mode: Option<u32>) -> Option<Refusal> {
        if let Some(i) = self.after_guided {
            return Some(Refusal::TakeoffAfter(i));
        }
        let accepted = self
            .guided
            .is_some_and(|g| self.result_of(g) == Some(CommandResult::Accepted));
        if !accepted {
            return Some(Refusal::TakeoffWithoutGuided);
        }
        (mode != Some(GUIDED_MODE)).then_some(Refusal::TakeoffNotInGuided)
    }

    /// L'esito del comando `id`, se è chiuso.
    pub(super) fn result_of(&self, id: CommandId) -> Option<CommandResult> {
        self.entries
            .iter()
            .find(|e| e.record.id == id)
            .and_then(|e| e.record.result)
    }

    /// La prima scadenza dei comandi aperti.
    pub(super) fn next_retry(&self) -> Option<Instant> {
        self.entries.iter().filter_map(|e| e.retry_at).min()
    }

    /// Chiude il NAV_TAKEOFF aperto, se c'è, come `Superseded`: nessun altro
    /// tentativo.
    pub(super) fn close_takeoff(&mut self) {
        if let Some(open) = self.open_mut(MavCmd::MAV_CMD_NAV_TAKEOFF) {
            open.close(CommandResult::Superseded);
        }
    }

    /// Chiude il Guided aperto del decollo dallo schermo, se c'è, come `Superseded`:
    /// nessun altro tentativo (task 32, giro 4, m3).
    fn close_guided(&mut self) {
        if let Some(open) = self
            .open_mut(MavCmd::MAV_CMD_DO_SET_MODE)
            .filter(|e| e.record.cmd == VehicleCommand::Guided)
        {
            open.close(CommandResult::Superseded);
        }
    }

    /// I tentativi dovuti a `now`: i comandi senza risposta si rimandano verso
    /// `route(cmd)` con confirmation 1, poi 2; dopo `COMMAND_ATTEMPTS` invii
    /// chiudono come `NoAck`. Senza bersaglio non si rimanda: chiudono subito
    /// come `NoAck`, perché sono già partiti almeno una volta. Il decollo dallo
    /// schermo (`after_guided`) si rimanda solo con l'ultimo HEARTBEAT in Guided
    /// (`mode`): fuori da Guided chiude come `NotRepeated` (il modo l'ha cambiato
    /// qualcuno, o la scheda), perché in Loiter, AltHold o PosHold la scheda
    /// decollerebbe. Il gesto «Decollo» parte nel modo del pilota e si rimanda come
    /// ogni comando.
    pub(super) fn due(
        &mut self,
        now: Instant,
        mode: Option<u32>,
        route: impl Fn(&VehicleCommand) -> Option<(u8, u8)>,
    ) -> Vec<MavMessage> {
        if mode != Some(GUIDED_MODE) {
            if let Some(e) = self.open_mut(MavCmd::MAV_CMD_NAV_TAKEOFF).filter(|e| {
                matches!(
                    e.record.cmd,
                    VehicleCommand::Takeoff {
                        after_guided: true,
                        ..
                    }
                ) && e.retry_at.is_some_and(|t| t <= now)
            }) {
                e.close(CommandResult::NotRepeated);
            }
        }
        let mut retries = Vec::new();
        for e in &mut self.entries {
            if !e.retry_at.is_some_and(|t| t <= now) {
                continue;
            }
            match route(&e.record.cmd) {
                Some(target) if e.record.attempts < COMMAND_ATTEMPTS => {
                    retries.push(e.record.cmd.to_command_long(target, e.record.attempts));
                    e.record.attempts += 1;
                    e.retry_at = None;
                }
                _ => e.close(CommandResult::NoAck),
            }
        }
        retries
    }

    /// La risposta della scheda, arrivata a `now`, va all'invio più vecchio
    /// senza risposta del suo `MavCmd`; chiude il comando solo se quell'invio
    /// è del comando aperto: `Accepted`, o `Rejected` con il motivo.
    /// `MAV_RESULT_IN_PROGRESS` non chiude niente (ArduCopter non lo manda per
    /// questi comandi): l'esito vero arriva dopo, e i tentativi continuano.
    /// `true` se ha chiuso un comando.
    pub(super) fn on_ack(&mut self, ack: &COMMAND_ACK_DATA, now: Instant) -> bool {
        if !addressed_to_gcs(ack) || ack.result == MavResult::MAV_RESULT_IN_PROGRESS {
            return false;
        }
        self.unanswered.retain(|u| u.expires > now);
        let Some(oldest) = self
            .unanswered
            .iter()
            .position(|u| u.command == ack.command)
        else {
            return false;
        };
        let answered = self.unanswered.remove(oldest).map(|u| u.id);
        let Some(open) = self
            .open_mut(ack.command)
            .filter(|e| Some(e.record.id) == answered)
        else {
            return false;
        };
        open.close(match ack.result {
            MavResult::MAV_RESULT_ACCEPTED => CommandResult::Accepted,
            refused => CommandResult::Rejected(refused),
        });
        open.record.answered_at = Some(now);
        true
    }

    /// Il «Spegni i motori» aperto, se c'è.
    pub(super) fn open_kill(&self) -> Option<CommandId> {
        self.entries
            .iter()
            .find(|e| e.is_open() && e.record.cmd == VehicleCommand::ForceDisarm)
            .map(|e| e.record.id)
    }

    /// La scheda di prima non c'è più: i comandi aperti, già partiti, non
    /// avranno risposta. `true` se ne ha chiuso almeno uno.
    pub(super) fn abandon(&mut self) -> bool {
        self.unanswered.clear();
        // Il Guided accettato era della scheda di prima: il decollo dallo schermo che
        // lo seguiva non parte più.
        self.guided = None;
        self.after_guided = None;
        let mut closed = false;
        for e in self.entries.iter_mut().filter(|e| e.is_open()) {
            e.close(CommandResult::NoAck);
            closed = true;
        }
        closed
    }

    fn open_mut(&mut self, command: MavCmd) -> Option<&mut Entry> {
        self.entries
            .iter_mut()
            .find(|e| e.is_open() && e.record.cmd.mav_cmd() == command)
    }

    /// Aggiunge `record`, togliendo il chiuso più vecchio oltre i 64: gli
    /// aperti sono al più quattro, un chiuso da togliere c'è sempre.
    fn push(&mut self, record: CommandRecord) {
        if self.entries.len() >= COMMANDS_KEPT {
            if let Some(oldest) = self.entries.iter().position(|e| !e.is_open()) {
                self.entries.remove(oldest);
            }
        }
        self.entries.push_back(Entry {
            record,
            retry_at: None,
        });
    }
}

/// La risposta è per G-Controller: indirizzata alla GCS 255/190, o a nessuno
/// (0, da una scheda che non riempie i campi). Una risposta a un altro
/// mittente, come gli script del banco con il sistema 250, non chiude i
/// comandi di G-Controller.
pub(super) fn addressed_to_gcs(ack: &COMMAND_ACK_DATA) -> bool {
    let system = u32::from(ack.target_system);
    (system == 0 || system == GCS_SYSTEM_ID)
        && (ack.target_component == 0 || ack.target_component == GCS_COMPONENT_ID)
}

/// Un silenzio della prova al banco in corso.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) struct Silence {
    pub(super) kind: Mute,
    /// La fine al più tardi: `BENCH_MUTE_MAX` dall'inizio.
    until: Instant,
}

impl Worker {
    /// MANUAL_CONTROL del flusso `stream`, entrato in coda a `queued`, parte a
    /// `now` (l'ora dell'invio riuscito la dà `clock` dopo l'invio) verso la
    /// scheda seguita, solo nella generazione del flusso di adesso,
    /// con il trasporto aperto, fuori dai silenzi e, per il
    /// primo di un flusso, con l'identità della scheda dimostrata: in
    /// `Connected` e anche in `Lost`, perché la scheda può essere armata e
    /// ricevere ancora (il flusso non si ferma mai da armata). Con la scheda
    /// nota c'è sempre uno di questi due stati. Si segna l'ora solo di un
    /// invio riuscito. Ogni messaggio che cade si conta col suo motivo, tranne
    /// nei silenzi, che si vedono in `Shared::mute`.
    pub(super) fn on_manual(
        &mut self,
        mc: ManualControl,
        stream: u64,
        queued: Instant,
        now: Instant,
        clock: impl Fn() -> Instant,
    ) {
        // Di un flusso finito con un cambio di scheda: era per quella di prima, anche
        // se è entrato in coda dopo il cambio (un giro del runtime che non l'aveva
        // ancora visto). Non parte mai; il flusso riparte solo da un'attivazione
        // nuova, che prende la generazione di adesso.
        if stream != self.stats.manual_stream {
            self.manual.stats.dropped_old_stream += 1;
            self.manual_unpublished = true;
            return;
        }
        if now.saturating_duration_since(queued) > SNAPSHOT_MAX_AGE {
            // Levette ferme in coda (il worker era in ritardo): mandarle
            // adesso sarebbe mandare il passato.
            self.manual.stats.dropped_stale += 1;
            self.manual_unpublished = true;
            return;
        }
        // I messaggi che cadono si pubblicano a coda vuota (vedi `run`): anche
        // senza collegamento, quando il giro può non pubblicare.
        let Some((system, _)) = self.stats.target else {
            self.manual.stats.dropped_no_target += 1;
            self.manual_unpublished = true;
            return;
        };
        if self.link.is_none() {
            self.manual.stats.dropped_no_link += 1;
            self.manual_unpublished = true;
            return;
        }
        if self.silence.is_some() {
            return;
        }
        // Un flusso che comincia vuole l'identità della scheda dimostrata.
        // Uno già attivo continua anche mentre l'identità si riconferma dopo
        // un silenzio breve: fermarlo farebbe scattare il failsafe della
        // scheda in volo.
        if self.manual.stats.last_sent.is_none() && !self.identity_confirmed() {
            self.manual.stats.refused_unconfirmed += 1;
            self.manual_unpublished = true;
            return;
        }
        if self.send(&mc.to_message(system)) {
            self.manual.sent(clock());
        } else {
            self.manual.stats.send_errors += 1;
        }
    }

    /// Un comando al veicolo: parte con confirmation 0, o chiude subito con il
    /// motivo. «Spegni i motori» parte sempre, anche nei silenzi della prova
    /// al banco, che chiude, e anche in `Lost` (vedi `kill_route`). I 400 ms
    /// dell'attesa si contano da dopo l'invio, all'ora che dà `clock`. Il decollo dallo schermo guarda anche
    /// il modo dell'ultimo HEARTBEAT (`Vehicle::custom_mode`), fresco perché senza
    /// `Connected` non c'è strada.
    pub(super) fn on_vehicle_command(
        &mut self,
        id: CommandId,
        cmd: VehicleCommand,
        clock: impl Fn() -> Instant,
    ) {
        let route = if cmd == VehicleCommand::ForceDisarm {
            self.end_silence(SilenceEnd::Kill);
            self.kill_route().ok_or(CommandResult::NotSent)
        } else {
            self.command_route(&cmd)
        };
        let unsent_kill = cmd == VehicleCommand::ForceDisarm && route.is_err();
        if let Some(m) = self.commands.open(id, cmd, route, self.vehicle.custom_mode) {
            self.send(&m);
            self.commands.sent(clock());
        }
        // Un arresto che non parte non toglie il segno di prima: ne prende il
        // posto, senza strada (vedi `KillUnconfirmed`).
        if unsent_kill {
            self.mark_kill(id, clock(), KillCause::LinkLost);
        }
        self.commands_dirty = true;
        // L'esito di un comando non partito si vede subito: senza collegamento
        // il giro può non pubblicare.
        self.publish(clock());
    }

    /// La scheda a cui va «Spegni i motori»: quella seguita, con il trasporto
    /// aperto, in `Connected` e anche in `Lost`. La scheda può essere armata
    /// e ricevere ancora: spegnere i motori non aspetta il suo heartbeat.
    fn kill_route(&self) -> Option<(u8, u8)> {
        self.stats.target.filter(|_| self.link.is_some())
    }

    /// La scheda a cui vanno gli altri comandi: quella seguita, solo
    /// `Connected` (che ha sempre un bersaglio), o l'esito di un comando che
    /// non parte.
    ///
    /// L'identità della scheda (`identity_confirmed`): nessun comando che può
    /// far partire i motori va a una scheda di cui non si sa chi è
    /// (`Refusal::BoardUnconfirmed`). `Arm`, `Guided` e `Takeoff` la vogliono
    /// sempre (Guided serve solo al decollo, che la vuole: senza, la scheda
    /// resterebbe armata in Guided a terra con il decollo rifiutato);
    /// `SetMode` e `Aux` solo con la scheda che l'ultimo heartbeat dà
    /// disarmata: in volo, durante il nuovo riconoscimento dopo un silenzio
    /// breve, rifiutare un RTL o un LAND sarebbe il pericolo più grande.
    /// `Disarm` non la chiede mai, e «Spegni i motori» passa da `kill_route`:
    /// fermare i motori non aspetta la risposta della versione. Vale anche per
    /// i tentativi dopo il primo (`on_pilot_deadline`).
    fn command_route(&self, cmd: &VehicleCommand) -> Result<(u8, u8), CommandResult> {
        self.route_check()(cmd)
    }

    /// Il controllo di `command_route` con lo stato di adesso, staccato dal
    /// worker: i tentativi lo usano mentre aggiornano `commands`.
    fn route_check(&self) -> impl Fn(&VehicleCommand) -> Result<(u8, u8), CommandResult> {
        let silenced = self.silenced();
        let target = self
            .stats
            .target
            .filter(|_| self.stats.state == LinkState::Connected);
        let confirmed = self.identity_confirmed();
        let armed = self.vehicle.armed;
        move |cmd| {
            if silenced {
                return Err(CommandResult::Refused(Refusal::BenchSilence));
            }
            let target = target.ok_or(CommandResult::NotSent)?;
            let needs_identity = match cmd {
                VehicleCommand::Arm | VehicleCommand::Guided | VehicleCommand::Takeoff { .. } => {
                    true
                }
                VehicleCommand::SetMode(_) | VehicleCommand::Aux { .. } => !armed,
                VehicleCommand::Disarm | VehicleCommand::ForceDisarm => false,
            };
            if needs_identity && !confirmed {
                return Err(CommandResult::Refused(Refusal::BoardUnconfirmed));
            }
            Ok(target)
        }
    }

    /// La risposta della scheda. Un «Spegni i motori» partito e accettato
    /// toglie il segno dell'arresto non confermato; uno rifiutato lo mette
    /// (`KillCause::Refused`).
    pub(super) fn on_command_ack(&mut self, ack: &COMMAND_ACK_DATA, now: Instant) {
        let open_kill = self.commands.open_kill();
        if self.commands.on_ack(ack, now) {
            self.commands_dirty = true;
        }
        let Some(id) = open_kill else {
            return;
        };
        match self.commands.result_of(id) {
            Some(CommandResult::Accepted) => self.kill_unconfirmed = None,
            Some(CommandResult::Rejected(_)) => self.mark_kill(id, now, KillCause::Refused),
            _ => {}
        }
    }

    /// La presa visione del segno dell'arresto non confermato `id` da chi lo
    /// mostra: lo toglie, se è ancora quello (uno più nuovo resta) e se
    /// quell'arresto non è ancora aperto. Fra la caduta del TCP e la sua
    /// prossima scadenza un arresto segnato è ancora aperto, senza strada, e
    /// quando si chiude non si segna di nuovo: la presa visione lì non vale, e
    /// il segno resta finché l'arresto non si chiude (giro 5 della revisione
    /// dell'unione 0.1.4, m-i).
    pub(super) fn on_kill_acknowledged(&mut self, id: CommandId, now: Instant) {
        if self.commands.open_kill() == Some(id) {
            return;
        }
        if self.kill_unconfirmed.is_some_and(|k| k.id == id) {
            self.kill_unconfirmed = None;
            self.publish(now);
        }
    }

    /// Un silenzio dura al più `BENCH_MUTE_MAX` dal suo inizio: uno chiesto
    /// mentre un altro è in corso ne cambia il tipo, non la fine. Così il
    /// flusso non resta mai fermo più a lungo.
    pub(super) fn on_bench_mute(&mut self, kind: Mute, now: Instant) {
        let until = match self.silence {
            Some(s) => s.until,
            None => {
                self.silence_end = None;
                now + BENCH_MUTE_MAX
            }
        };
        self.silence = Some(Silence { kind, until });
        self.publish(now);
    }

    pub(super) fn on_bench_unmute(&mut self, now: Instant) {
        self.end_silence(SilenceEnd::Unmuted);
        self.publish(now);
    }

    /// Un HEARTBEAT della scheda che la dice disarmata chiude il silenzio: la
    /// prova ha avuto il suo esito.
    pub(super) fn end_silence_if_disarmed(&mut self, now: Instant) {
        if self.silence.is_some() && !self.vehicle.armed {
            self.end_silence(SilenceEnd::Disarmed);
            self.publish(now);
        }
    }

    /// Fine del silenzio, con la causa: la ripresa del flusso non conta come
    /// buco.
    fn end_silence(&mut self, cause: SilenceEnd) {
        if self.silence.take().is_some() {
            self.manual.pause();
            self.silence_end = Some(cause);
        }
    }

    /// «Silenzia tutto» in corso: non parte niente.
    pub(super) fn silenced(&self) -> bool {
        self.silence.is_some_and(|s| s.kind == Mute::All)
    }

    /// La prossima scadenza del pilota: un tentativo da rifare o la fine di un
    /// silenzio.
    pub(super) fn pilot_deadline(&self) -> Option<Instant> {
        let silence = self.silence.map(|s| s.until);
        self.commands.next_retry().into_iter().chain(silence).min()
    }

    /// Le scadenze arrivate a `now`. Prima la fine del silenzio, così un
    /// tentativo dovuto insieme parte. L'ora dopo gli invii la dà `clock`.
    pub(super) fn on_pilot_deadline(&mut self, now: Instant, clock: impl Fn() -> Instant) {
        if self.silence.is_some_and(|s| now >= s.until) {
            self.end_silence(SilenceEnd::Timeout);
        }
        // Un tentativo di «Spegni i motori» che parte adesso (c'è un invio da
        // rifare e la scheda è raggiungibile) parte anche in un silenzio, e lo
        // chiude come un «Spegni i motori» nuovo. La scadenza finale, o un
        // tentativo senza bersaglio, non manda niente: il silenzio resta.
        if self.kill_route().is_some() && self.commands.kill_retry_due(now) {
            self.end_silence(SilenceEnd::Kill);
        }
        // La scadenza finale dell'arresto con la strada ancora aperta lo chiude
        // senza risposta: la scheda è fuori portata o muta. Si segna prima che
        // si chiuda. Senza strada l'ha già segnato chi l'ha persa
        // (`retry_later`, `reset`, `attach`, il cambio di scheda).
        if self.kill_route().is_some() && self.commands.kill_final_due(now) {
            self.note_abandoned_kill(now, KillCause::NoAnswer);
        }
        if self.commands.next_retry().is_some_and(|t| t <= now) {
            let (kill, others) = (self.kill_route(), self.route_check());
            let route = |cmd: &VehicleCommand| match cmd {
                VehicleCommand::ForceDisarm => kill,
                _ => others(cmd).ok(),
            };
            let retries = self.commands.due(now, self.vehicle.custom_mode, route);
            for m in &retries {
                self.send(m);
            }
            self.commands.sent(clock());
            self.commands_dirty = true;
        }
        self.publish(clock());
    }

    /// Un «Spegni i motori» ancora aperto finirà senza conferma, a `now`, per
    /// `cause` (lo chiudono `forget_pilot`, `board_changed` o la scadenza dopo):
    /// si segna in `kill_unconfirmed` (vedi `KillUnconfirmed`).
    pub(super) fn note_abandoned_kill(&mut self, now: Instant, cause: KillCause) {
        if let Some(id) = self.commands.open_kill() {
            self.mark_kill(id, now, cause);
        }
    }

    /// Segna l'arresto `id` non confermato: lo stesso arresto già segnato tiene
    /// la prima causa e il primo istante; uno diverso, più nuovo, prende il
    /// posto di quello di prima. Non toglie mai il segno.
    pub(super) fn mark_kill(&mut self, id: CommandId, now: Instant, cause: KillCause) {
        if self.kill_unconfirmed.is_some_and(|k| k.id == id) {
            return;
        }
        self.kill_unconfirmed = Some(KillUnconfirmed { id, at: now, cause });
    }

    /// Il collegamento è nuovo, o non c'è più: i comandi aperti chiudono come
    /// `NoAck` e il silenzio finisce. L'ora dell'ultimo MANUAL_CONTROL resta:
    /// il buco di una riapertura TCP è vero, e conta (la azzera solo
    /// `reset`).
    pub(super) fn forget_pilot(&mut self) {
        if self.commands.abandon() {
            self.commands_dirty = true;
        }
        if self.silence.take().is_some() {
            self.silence_end = Some(SilenceEnd::LinkReset);
        }
    }
}

#[cfg(test)]
mod tests {
    use std::io;
    use std::sync::{Arc, RwLock};
    use std::time::SystemTime;

    use mavlink::dialects::ardupilotmega::{
        MavAutopilot, MavModeFlag, MavType, AUTOPILOT_VERSION_DATA, COMMAND_LONG_DATA,
        HEARTBEAT_DATA,
    };
    use mavlink::MavHeader;

    use super::*;
    use std::thread;

    use crate::link::{ActiveLink, Command, Shared, LOST_AFTER as LOST};
    use crate::pilot::{AuxPosition, FlightMode};
    use crate::transport::{memory_pair, Endpoint, Frame, LinkError, Transport};

    fn ms(n: u64) -> Duration {
        Duration::from_millis(n)
    }

    fn command_long(m: &MavMessage) -> &COMMAND_LONG_DATA {
        match m {
            MavMessage::COMMAND_LONG(c) => c,
            other => panic!("non è un COMMAND_LONG: {other:?}"),
        }
    }

    fn ack(command: MavCmd, result: MavResult) -> COMMAND_ACK_DATA {
        COMMAND_ACK_DATA {
            command,
            result,
            target_system: 255,
            target_component: 190,
            ..COMMAND_ACK_DATA::DEFAULT
        }
    }

    fn record(c: &VehicleCommands, id: u32) -> CommandRecord {
        c.records()
            .into_iter()
            .find(|r| r.id == CommandId(id))
            .expect("record")
    }

    fn result(c: &VehicleCommands, id: u32) -> Option<CommandResult> {
        record(c, id).result
    }

    const LOITER: VehicleCommand = VehicleCommand::SetMode(FlightMode::Loiter);
    const MODE: MavCmd = MavCmd::MAV_CMD_DO_SET_MODE;
    const ARM: MavCmd = MavCmd::MAV_CMD_COMPONENT_ARM_DISARM;
    const TARGET: Result<(u8, u8), CommandResult> = Ok((7, 1));
    /// Il modo dell'ultimo HEARTBEAT nelle prove: Guided, così il decollo dallo schermo
    /// dipende solo dai comandi aperti prima.
    const HEARD: Option<u32> = Some(GUIDED_MODE);

    /// Apre `cmd` e lo manda a `at`.
    fn send(c: &mut VehicleCommands, id: u32, cmd: VehicleCommand, at: Instant) {
        let first = c
            .open(CommandId(id), cmd, TARGET, HEARD)
            .expect("primo invio");
        assert_eq!(command_long(&first).confirmation, 0);
        c.sent(at);
    }

    /// Un comando aperto e mandato a `t0`.
    fn opened(id: u32, cmd: VehicleCommand, t0: Instant) -> VehicleCommands {
        let mut c = VehicleCommands::default();
        send(&mut c, id, cmd, t0);
        c
    }

    #[test]
    fn gaps_over_100_ms_are_counted_and_the_worst_lasts_10_s() {
        let t0 = Instant::now();
        let mut log = ManualLog::default();
        log.sent(t0);
        assert_eq!(log.stats().worst_gap, None, "un invio solo");
        // 20 ms, 100 ms (non oltre), 101 ms.
        for at in [20, 120, 221] {
            log.sent(t0 + ms(at));
        }
        let s = log.stats();
        assert_eq!((s.sent, s.gaps_over_100ms), (4, 1));
        assert_eq!(s.worst_gap, Some(ms(101)));
        assert_eq!(s.last_sent, Some(t0 + ms(221)));
        // L'intervallo di 101 ms finisce a 221 ms: vale fino a 10 s dopo.
        // Escono i primi due, più corti: il peggiore non cambia.
        assert!(!log.expire(t0 + ms(221) + GAP_WINDOW));
        assert_eq!(log.stats().worst_gap, Some(ms(101)));
        assert!(log.expire(t0 + ms(222) + GAP_WINDOW));
        assert_eq!(log.stats().worst_gap, None);
        assert!(!log.expire(t0 + ms(300) + GAP_WINDOW), "niente da togliere");
        // Il conto dei buchi non scade.
        assert_eq!(log.stats().gaps_over_100ms, 1);
    }

    #[test]
    fn worst_gap_falls_back_to_the_next_one_in_the_window() {
        let t0 = Instant::now();
        let mut log = ManualLog::default();
        for at in [0, 500, 520, 600] {
            log.sent(t0 + ms(at));
        }
        assert_eq!(log.stats().worst_gap, Some(ms(500)));
        assert!(log.expire(t0 + ms(501) + GAP_WINDOW));
        assert_eq!(log.stats().worst_gap, Some(ms(80)));
    }

    #[test]
    fn pause_forgets_the_last_send() {
        let t0 = Instant::now();
        let mut log = ManualLog::default();
        log.sent(t0);
        log.pause();
        assert_eq!(log.stats().last_sent, None);
        log.sent(t0 + Duration::from_secs(2));
        let s = log.stats();
        assert_eq!((s.sent, s.gaps_over_100ms, s.worst_gap), (2, 0, None));
    }

    #[test]
    fn retries_every_400_ms_then_no_ack_at_1_2_s() {
        let t0 = Instant::now();
        let mut c = opened(1, LOITER, t0);
        let target = TARGET.ok();
        assert_eq!(c.next_retry(), Some(t0 + COMMAND_RETRY));
        let mut at = t0;
        for confirmation in 1..COMMAND_ATTEMPTS {
            // Non un istante prima dei 400 ms.
            assert!(c.due(at + ms(399), None, |_| target).is_empty());
            at += COMMAND_RETRY;
            let retry = c.due(at, None, |_| target);
            assert_eq!(retry.len(), 1);
            let retry = command_long(&retry[0]);
            assert_eq!(retry.confirmation, confirmation);
            assert_eq!((retry.target_system, retry.target_component), (7, 1));
            assert_eq!((retry.param1, retry.param2), (1.0, 5.0));
            c.sent(at);
            assert_eq!(record(&c, 1).attempts, confirmation + 1);
        }
        // Dopo il terzo invio, 400 ms ancora: NoAck a 1,2 s dal primo.
        assert!(c.due(t0 + ms(1199), None, |_| target).is_empty());
        assert_eq!(result(&c, 1), None);
        assert!(c.due(t0 + ms(1200), None, |_| target).is_empty());
        let r = record(&c, 1);
        assert_eq!(
            (r.result, r.attempts),
            (Some(CommandResult::NoAck), COMMAND_ATTEMPTS)
        );
        assert_eq!(c.next_retry(), None);
    }

    #[test]
    fn retries_count_from_the_actual_send() {
        // Un tentativo partito in ritardo (il worker era fermo): il prossimo
        // aspetta 400 ms da lui.
        let t0 = Instant::now();
        let mut c = opened(1, LOITER, t0);
        assert_eq!(c.due(t0 + ms(650), None, |_| TARGET.ok()).len(), 1);
        c.sent(t0 + ms(651));
        assert_eq!(c.next_retry(), Some(t0 + ms(1051)));
    }

    #[test]
    fn rejection_closes_without_retry() {
        let t0 = Instant::now();
        let mut c = opened(1, VehicleCommand::Arm, t0);
        assert!(c.on_ack(&ack(ARM, MavResult::MAV_RESULT_FAILED), t0 + ms(50)));
        let r = record(&c, 1);
        assert_eq!(
            (r.result, r.attempts),
            (
                Some(CommandResult::Rejected(MavResult::MAV_RESULT_FAILED)),
                1
            )
        );
        assert_eq!(c.next_retry(), None);
        assert!(c
            .due(t0 + Duration::from_secs(5), None, |_| TARGET.ok())
            .is_empty());
        // Una seconda risposta non trova niente da chiudere, e non sposta l'istante.
        assert!(!c.on_ack(&ack(ARM, MavResult::MAV_RESULT_ACCEPTED), t0 + ms(60)));
        assert_eq!(record(&c, 1).answered_at, Some(t0 + ms(50)));
    }

    #[test]
    fn ack_after_the_second_attempt_is_accepted() {
        let t0 = Instant::now();
        let mut c = opened(1, LOITER, t0);
        assert_eq!(c.due(t0 + COMMAND_RETRY, None, |_| TARGET.ok()).len(), 1);
        c.sent(t0 + COMMAND_RETRY);
        let t = t0 + ms(450);
        assert!(c.on_ack(&ack(MODE, MavResult::MAV_RESULT_ACCEPTED), t));
        let r = record(&c, 1);
        assert_eq!((r.result, r.attempts), (Some(CommandResult::Accepted), 2));
        // L'istante è quello dell'arrivo della risposta, non della lettura.
        assert_eq!(r.answered_at, Some(t));
        assert!(c
            .due(t0 + Duration::from_secs(5), None, |_| TARGET.ok())
            .is_empty());
    }

    #[test]
    fn in_progress_and_other_commands_close_nothing() {
        let t0 = Instant::now();
        let mut c = opened(1, LOITER, t0);
        let t = t0 + ms(50);
        assert!(!c.on_ack(&ack(MODE, MavResult::MAV_RESULT_IN_PROGRESS), t));
        assert!(!c.on_ack(&ack(ARM, MavResult::MAV_RESULT_ACCEPTED), t));
        assert_eq!(result(&c, 1), None);
        // I tentativi continuano, e l'esito vero chiude ancora.
        assert_eq!(c.due(t0 + COMMAND_RETRY, None, |_| TARGET.ok()).len(), 1);
        c.sent(t0 + COMMAND_RETRY);
        assert!(c.on_ack(&ack(MODE, MavResult::MAV_RESULT_ACCEPTED), t0 + ms(450)));
        assert_eq!(result(&c, 1), Some(CommandResult::Accepted));
    }

    #[test]
    fn ack_for_another_sender_closes_nothing() {
        let t0 = Instant::now();
        let mut c = opened(1, LOITER, t0);
        let t = t0 + ms(50);
        // Gli script del banco usano il sistema 250; un'altra GCS un altro
        // componente.
        for (system, component) in [(250, 190), (255, 1)] {
            let other = COMMAND_ACK_DATA {
                target_system: system,
                target_component: component,
                ..ack(MODE, MavResult::MAV_RESULT_ACCEPTED)
            };
            assert!(!c.on_ack(&other, t), "{system}/{component}");
        }
        assert_eq!(result(&c, 1), None);
        // Una scheda che non riempie i campi: vale per tutti.
        let unaddressed = COMMAND_ACK_DATA {
            target_system: 0,
            target_component: 0,
            ..ack(MODE, MavResult::MAV_RESULT_ACCEPTED)
        };
        assert!(c.on_ack(&unaddressed, t));
        assert_eq!(result(&c, 1), Some(CommandResult::Accepted));
    }

    #[test]
    fn newer_command_of_the_same_kind_supersedes() {
        let t0 = Instant::now();
        let mut c = opened(1, LOITER, t0);
        let rtl = VehicleCommand::SetMode(FlightMode::Rtl);
        let first = c.open(CommandId(2), rtl, TARGET, HEARD).expect("RTL");
        assert_eq!(command_long(&first).param2, 6.0);
        c.sent(t0 + ms(10));
        // Un altro `MavCmd` non tocca niente.
        assert!(c
            .open(CommandId(3), VehicleCommand::Arm, TARGET, HEARD)
            .is_some());
        c.sent(t0 + ms(20));
        let old = record(&c, 1);
        assert_eq!(
            (old.result, old.attempts),
            (Some(CommandResult::Superseded), 1)
        );
        assert_eq!(result(&c, 2), None);
        assert_eq!(result(&c, 3), None);
        // Il primo tentativo dovuto è del RTL, non del Loiter.
        let due = c.due(t0 + ms(410), None, |_| TARGET.ok());
        assert_eq!(due.len(), 1);
        assert_eq!(command_long(&due[0]).param2, 6.0);
    }

    /// Il decollo dallo schermo a 2 m.
    const SCREEN_TAKEOFF: VehicleCommand = VehicleCommand::Takeoff {
        alt_m: 2.0,
        after_guided: true,
    };
    /// Il gesto «Decollo» a 2 m.
    const GESTURE_TAKEOFF: VehicleCommand = VehicleCommand::Takeoff {
        alt_m: 2.0,
        after_guided: false,
    };

    /// Guided (9) aperto e accettato, poi `takeoff` (1) aperto e mandato a `t0`.
    fn guided_then(takeoff: VehicleCommand, t0: Instant) -> VehicleCommands {
        let mut c = opened(9, VehicleCommand::Guided, t0);
        assert!(c.on_ack(&ack(MODE, MavResult::MAV_RESULT_ACCEPTED), t0));
        send(&mut c, 1, takeoff, t0);
        assert_eq!(record(&c, 1).attempts, 1, "{takeoff:?}");
        c
    }

    /// Revisione del task 32, I2: ogni comando del pilota (un modo, Land, il
    /// disarmo, «Spegni i motori», l'Arm, una funzione ausiliaria), anche
    /// rifiutato prima di partire, chiude il NAV_TAKEOFF aperto, dello schermo
    /// o del gesto: nessun tentativo del decollo dopo, e l'esito «sostituito» è
    /// vero.
    #[test]
    fn any_pilot_command_closes_the_open_takeoff() {
        let aux = VehicleCommand::Aux {
            function: 41,
            position: AuxPosition::High,
        };
        let others = [
            LOITER,
            VehicleCommand::SetMode(FlightMode::Land),
            VehicleCommand::Guided,
            VehicleCommand::Disarm,
            VehicleCommand::ForceDisarm,
            VehicleCommand::Arm,
            aux,
        ];
        for takeoff in [SCREEN_TAKEOFF, GESTURE_TAKEOFF] {
            for refused in [false, true] {
                for other in others {
                    let t0 = Instant::now();
                    let mut c = guided_then(takeoff, t0);
                    let route = if refused {
                        Err(CommandResult::Refused(Refusal::BenchSilence))
                    } else {
                        TARGET
                    };
                    c.open(CommandId(2), other, route, HEARD);
                    c.sent(t0 + ms(10));
                    assert_eq!(
                        result(&c, 1),
                        Some(CommandResult::Superseded),
                        "{takeoff:?}, {other:?}, rifiutato: {refused}"
                    );
                    let retries = c.due(t0 + ms(1000), Some(GUIDED_MODE), |_| TARGET.ok());
                    assert!(
                        retries
                            .iter()
                            .all(|m| command_long(m).command != MavCmd::MAV_CMD_NAV_TAKEOFF),
                        "{other:?}: {retries:?}"
                    );
                }
            }
        }
    }

    /// Revisione del task 32, I2: il decollo dallo schermo si rimanda solo con
    /// l'ultimo HEARTBEAT in Guided; fuori da Guided (il modo cambiato da
    /// altri) chiude senza altri tentativi, «non ripetuto», non «sostituito»
    /// (ri-revisione, N2).
    #[test]
    fn a_screen_takeoff_is_resent_only_in_guided() {
        let t0 = Instant::now();
        let mut c = guided_then(SCREEN_TAKEOFF, t0);
        let retry = c.due(t0 + COMMAND_RETRY, Some(GUIDED_MODE), |_| TARGET.ok());
        assert_eq!(retry.len(), 1);
        assert_eq!(command_long(&retry[0]).command, MavCmd::MAV_CMD_NAV_TAKEOFF);
        for mode in [Some(5), Some(2), None] {
            let mut c = guided_then(SCREEN_TAKEOFF, t0);
            assert!(c.due(t0 + COMMAND_RETRY, mode, |_| TARGET.ok()).is_empty());
            assert_eq!(result(&c, 1), Some(CommandResult::NotRepeated), "{mode:?}");
        }
    }

    /// Ri-revisione del task 32, N2: il gesto «Decollo» parte nel modo del
    /// pilota (AltHold, Loiter, PosHold) e si rimanda come prima del task 32,
    /// in ogni modo, fino all'esito vero: l'ACK accettato che arriva dopo il
    /// secondo invio lo chiude accettato.
    #[test]
    fn the_gesture_takeoff_is_resent_in_the_pilot_mode() {
        for mode in [Some(5), Some(2), Some(16), None] {
            let t0 = Instant::now();
            let mut c = opened(1, GESTURE_TAKEOFF, t0);
            let retry = c.due(t0 + COMMAND_RETRY, mode, |_| TARGET.ok());
            assert_eq!(retry.len(), 1, "{mode:?}");
            assert_eq!(command_long(&retry[0]).command, MavCmd::MAV_CMD_NAV_TAKEOFF);
            c.sent(t0 + COMMAND_RETRY);
            let accepted = ack(MavCmd::MAV_CMD_NAV_TAKEOFF, MavResult::MAV_RESULT_ACCEPTED);
            assert!(c.on_ack(&accepted, t0 + COMMAND_RETRY + ms(50)));
            assert_eq!(result(&c, 1), Some(CommandResult::Accepted), "{mode:?}");
        }
    }

    /// Ri-revisione del task 32, N1: dopo l'ultimo Guided accettato, ogni altro
    /// comando aperto (anche rifiutato prima di partire) ferma il decollo dallo
    /// schermo aperto dopo di lui: nessun NAV_TAKEOFF, e il motivo dice quale.
    /// Un Guided nuovo, accettato, ricomincia; il gesto non c'entra.
    #[test]
    fn a_screen_takeoff_never_leaves_after_another_command() {
        let aux = VehicleCommand::Aux {
            function: 41,
            position: AuxPosition::High,
        };
        let others = [
            (LOITER, Interruption::Mode),
            (
                VehicleCommand::SetMode(FlightMode::Land),
                Interruption::Land,
            ),
            (VehicleCommand::Disarm, Interruption::Disarm),
            (VehicleCommand::ForceDisarm, Interruption::Kill),
            (VehicleCommand::Arm, Interruption::Arm),
            (aux, Interruption::Aux),
        ];
        for refused in [false, true] {
            for (other, why) in others {
                let t0 = Instant::now();
                let mut c = opened(1, VehicleCommand::Guided, t0);
                assert!(c.on_ack(&ack(MODE, MavResult::MAV_RESULT_ACCEPTED), t0));
                let route = if refused {
                    Err(CommandResult::Refused(Refusal::BenchSilence))
                } else {
                    TARGET
                };
                c.open(CommandId(2), other, route, HEARD);
                assert!(c
                    .open(CommandId(3), SCREEN_TAKEOFF, TARGET, HEARD)
                    .is_none());
                assert_eq!(
                    result(&c, 3),
                    Some(CommandResult::Refused(Refusal::TakeoffAfter(why))),
                    "{other:?}, rifiutato: {refused}"
                );
                // Il gesto parte comunque, nel modo del pilota.
                assert!(c
                    .open(CommandId(4), GESTURE_TAKEOFF, TARGET, HEARD)
                    .is_some());
                // Un Guided nuovo accettato ricomincia.
                send(&mut c, 5, VehicleCommand::Guided, t0 + ms(10));
                assert!(c.on_ack(&ack(MODE, MavResult::MAV_RESULT_ACCEPTED), t0 + ms(20)));
                assert!(c
                    .open(CommandId(6), SCREEN_TAKEOFF, TARGET, HEARD)
                    .is_some());
            }
        }
    }

    /// Ri-revisione del task 32, N1: il decollo dallo schermo vuole l'ultimo
    /// Guided accettato: senza Guided, con il Guided ancora senza risposta,
    /// rifiutato, sostituito da un Guided nuovo senza risposta, o della scheda
    /// di prima, non parte.
    #[test]
    fn a_screen_takeoff_needs_the_last_guided_accepted() {
        let t0 = Instant::now();
        let without = Some(CommandResult::Refused(Refusal::TakeoffWithoutGuided));
        let mut c = VehicleCommands::default();
        assert!(c
            .open(CommandId(1), SCREEN_TAKEOFF, TARGET, HEARD)
            .is_none());
        assert_eq!(result(&c, 1), without);
        let mut c = opened(1, VehicleCommand::Guided, t0);
        assert!(c
            .open(CommandId(2), SCREEN_TAKEOFF, TARGET, HEARD)
            .is_none());
        assert_eq!(result(&c, 2), without);
        let mut c = opened(1, VehicleCommand::Guided, t0);
        assert!(c.on_ack(&ack(MODE, MavResult::MAV_RESULT_DENIED), t0));
        assert!(c
            .open(CommandId(2), SCREEN_TAKEOFF, TARGET, HEARD)
            .is_none());
        assert_eq!(result(&c, 2), without);
        let mut c = opened(1, VehicleCommand::Guided, t0);
        assert!(c.on_ack(&ack(MODE, MavResult::MAV_RESULT_ACCEPTED), t0));
        send(&mut c, 2, VehicleCommand::Guided, t0 + ms(10));
        assert!(c
            .open(CommandId(3), SCREEN_TAKEOFF, TARGET, HEARD)
            .is_none());
        assert_eq!(result(&c, 3), without);
        let mut c = opened(1, VehicleCommand::Guided, t0);
        assert!(c.on_ack(&ack(MODE, MavResult::MAV_RESULT_ACCEPTED), t0));
        c.abandon();
        assert!(c
            .open(CommandId(2), SCREEN_TAKEOFF, TARGET, HEARD)
            .is_none());
        assert_eq!(result(&c, 2), without);
    }

    /// Task 32, giro 3 (M1): anche al primo invio il decollo dallo schermo guarda il
    /// modo dell'ultimo HEARTBEAT nel worker. Con il Guided accettato ma la scheda che
    /// dice un altro modo (un failsafe della scheda, un'altra GCS, il radiocomando) o
    /// nessun modo sentito non parte, con il motivo; il gesto non c'entra.
    #[test]
    fn a_screen_takeoff_needs_the_heartbeat_in_guided() {
        const LOITER_MODE: u32 = 5;
        for heard in [Some(LOITER_MODE), None] {
            let t0 = Instant::now();
            let mut c = opened(1, VehicleCommand::Guided, t0);
            assert!(c.on_ack(&ack(MODE, MavResult::MAV_RESULT_ACCEPTED), t0));
            assert!(c
                .open(CommandId(2), SCREEN_TAKEOFF, TARGET, heard)
                .is_none());
            assert_eq!(
                result(&c, 2),
                Some(CommandResult::Refused(Refusal::TakeoffNotInGuided)),
                "{heard:?}"
            );
            assert!(c
                .open(CommandId(3), GESTURE_TAKEOFF, TARGET, heard)
                .is_some());
            // Con l'HEARTBEAT di nuovo in Guided parte.
            assert!(c
                .open(CommandId(4), SCREEN_TAKEOFF, TARGET, HEARD)
                .is_some());
        }
    }

    #[test]
    fn late_ack_of_a_replaced_mode_does_not_close_the_new_one() {
        // RTL rifiutato, ma la risposta arriva dopo che Land l'ha sostituito:
        // la risposta va all'invio del RTL, Land resta aperto.
        let t0 = Instant::now();
        let mut c = opened(1, VehicleCommand::SetMode(FlightMode::Rtl), t0);
        send(
            &mut c,
            2,
            VehicleCommand::SetMode(FlightMode::Land),
            t0 + ms(30),
        );
        assert_eq!(result(&c, 1), Some(CommandResult::Superseded));
        let denied = ack(MODE, MavResult::MAV_RESULT_DENIED);
        assert!(!c.on_ack(&denied, t0 + ms(40)));
        assert_eq!(result(&c, 1), Some(CommandResult::Superseded));
        assert_eq!(result(&c, 2), None);
        // La risposta a Land lo chiude.
        assert!(c.on_ack(&ack(MODE, MavResult::MAV_RESULT_ACCEPTED), t0 + ms(60)));
        assert_eq!(result(&c, 2), Some(CommandResult::Accepted));
    }

    #[test]
    fn late_disarm_failure_does_not_close_the_kill() {
        // Il disarmo normale fallisce (Copter in volo), ma la risposta arriva
        // dopo l'invio di «Spegni i motori», che lo sostituisce: non deve
        // chiudere «Spegni i motori» come rifiutato.
        let t0 = Instant::now();
        let mut c = opened(1, VehicleCommand::Disarm, t0);
        send(&mut c, 2, VehicleCommand::ForceDisarm, t0 + ms(30));
        assert_eq!(result(&c, 1), Some(CommandResult::Superseded));
        assert!(!c.on_ack(&ack(ARM, MavResult::MAV_RESULT_FAILED), t0 + ms(40)));
        assert_eq!(result(&c, 2), None);
        assert!(c.on_ack(&ack(ARM, MavResult::MAV_RESULT_ACCEPTED), t0 + ms(60)));
        assert_eq!(result(&c, 2), Some(CommandResult::Accepted));
    }

    #[test]
    fn a_duplicate_ack_never_confirms_a_newer_command() {
        // Loiter mandato due volte, la prima risposta lo chiude. Il secondo
        // invio resta senza risposta: una risposta doppia va a lui, non al
        // RTL dopo, che aspetta la sua.
        let t0 = Instant::now();
        let mut c = opened(1, LOITER, t0);
        assert_eq!(c.due(t0 + COMMAND_RETRY, None, |_| TARGET.ok()).len(), 1);
        c.sent(t0 + COMMAND_RETRY);
        let accepted = ack(MODE, MavResult::MAV_RESULT_ACCEPTED);
        assert!(c.on_ack(&accepted, t0 + ms(410)));
        send(
            &mut c,
            2,
            VehicleCommand::SetMode(FlightMode::Rtl),
            t0 + ms(420),
        );
        assert!(!c.on_ack(&accepted, t0 + ms(430)), "risposta doppia");
        assert_eq!(result(&c, 2), None);
        assert!(c.on_ack(&accepted, t0 + ms(440)));
        assert_eq!(result(&c, 2), Some(CommandResult::Accepted));
    }

    #[test]
    fn unanswered_sends_expire_after_all_the_attempts() {
        // Una risposta più tarda di tutti i tentativi non è più di nessun
        // invio vecchio: va al primo ancora valido.
        let t0 = Instant::now();
        let mut c = opened(1, LOITER, t0);
        send(
            &mut c,
            2,
            VehicleCommand::SetMode(FlightMode::Rtl),
            t0 + ms(800),
        );
        let accepted = ack(MODE, MavResult::MAV_RESULT_ACCEPTED);
        assert!(c.on_ack(&accepted, t0 + ANSWER_WINDOW + ms(1)));
        assert_eq!(result(&c, 2), Some(CommandResult::Accepted));
    }

    #[test]
    fn unanswered_sends_stay_bounded_without_answers() {
        // Una scheda che non risponde mai: la coda tiene solo gli invii degli
        // ultimi 1,2 s.
        let t0 = Instant::now();
        let mut c = VehicleCommands::default();
        for k in 0..100u32 {
            send(&mut c, k, LOITER, t0 + Duration::from_secs(2) * k);
            assert_eq!(c.unanswered.len(), 1, "invio {k}");
        }
    }

    #[test]
    fn arm_or_disarm_never_replaces_a_pending_kill() {
        let t0 = Instant::now();
        let mut c = opened(1, VehicleCommand::ForceDisarm, t0);
        for (id, cmd) in [(2, VehicleCommand::Disarm), (3, VehicleCommand::Arm)] {
            assert!(
                c.open(CommandId(id), cmd, TARGET, HEARD).is_none(),
                "{cmd:?}"
            );
            let r = record(&c, id);
            let refused = CommandResult::Refused(Refusal::KillPending);
            assert_eq!((r.result, r.attempts), (Some(refused), 0), "{cmd:?}");
        }
        assert_eq!(result(&c, 1), None, "«Spegni i motori» resta aperto");
        assert!(Refusal::KillPending.reason().contains("Spegni i motori"));
        // Un altro «Spegni i motori» invece lo sostituisce.
        send(&mut c, 4, VehicleCommand::ForceDisarm, t0 + ms(10));
        assert_eq!(result(&c, 1), Some(CommandResult::Superseded));
    }

    /// Task 32, giro 4 (m3): un disarmo o «Spegni i motori» chiude il Guided aperto del
    /// decollo dallo schermo, senza altri tentativi: dopo il disarmo nessun cambio di modo
    /// verso Guided parte più. Un Arm non lo chiude.
    #[test]
    fn a_disarm_or_a_kill_closes_the_open_guided() {
        let t0 = Instant::now();
        for cmd in [VehicleCommand::Disarm, VehicleCommand::ForceDisarm] {
            let mut c = opened(1, VehicleCommand::Guided, t0);
            send(&mut c, 2, cmd, t0 + ms(30));
            let r = record(&c, 1);
            let closed = (Some(CommandResult::Superseded), 1);
            assert_eq!((r.result, r.attempts), closed, "{cmd:?}");
            assert_eq!(result(&c, 2), None, "{cmd:?}");
            assert!(
                c.due(t0 + ms(1000), HEARD, |_| Some((7, 1)))
                    .iter()
                    .all(|m| !matches!(m, MavMessage::COMMAND_LONG(l) if l.command == MODE)),
                "{cmd:?}"
            );
        }
        let mut c = opened(1, VehicleCommand::Guided, t0);
        send(&mut c, 2, VehicleCommand::Arm, t0 + ms(30));
        assert_eq!(result(&c, 1), None);
    }

    #[test]
    fn without_route_nothing_is_sent() {
        let t0 = Instant::now();
        let mut c = VehicleCommands::default();
        assert!(c
            .open(CommandId(1), LOITER, Err(CommandResult::NotSent), HEARD)
            .is_none());
        let r = record(&c, 1);
        assert_eq!((r.result, r.attempts), (Some(CommandResult::NotSent), 0));
        assert_eq!(c.next_retry(), None);
        // Un comando già partito non si rimanda senza bersaglio: NoAck.
        let mut c = opened(2, LOITER, t0);
        assert!(c.due(t0 + COMMAND_RETRY, None, |_| None).is_empty());
        let r = record(&c, 2);
        assert_eq!((r.result, r.attempts), (Some(CommandResult::NoAck), 1));
    }

    #[test]
    fn abandon_closes_the_open_commands() {
        let t0 = Instant::now();
        let mut c = opened(1, LOITER, t0);
        assert!(c
            .open(
                CommandId(2),
                VehicleCommand::Arm,
                Err(CommandResult::NotSent),
                HEARD
            )
            .is_none());
        assert!(c.abandon());
        assert_eq!(result(&c, 1), Some(CommandResult::NoAck));
        assert_eq!(result(&c, 2), Some(CommandResult::NotSent));
        assert!(!c.abandon(), "niente da chiudere");
        assert_eq!(c.next_retry(), None);
        // Gli invii alla scheda di prima si dimenticano: la prima risposta
        // dopo è del comando nuovo.
        send(&mut c, 3, LOITER, t0 + ms(10));
        assert!(c.on_ack(&ack(MODE, MavResult::MAV_RESULT_ACCEPTED), t0 + ms(20)));
        assert_eq!(result(&c, 3), Some(CommandResult::Accepted));
    }

    #[test]
    fn keeps_the_last_64_and_never_drops_an_open_one() {
        let t0 = Instant::now();
        let mut c = opened(0, VehicleCommand::Arm, t0);
        for id in 1..=70 {
            assert!(c
                .open(CommandId(id), LOITER, Err(CommandResult::NotSent), HEARD)
                .is_none());
        }
        let records = c.records();
        assert_eq!(records.len(), COMMANDS_KEPT);
        assert_eq!(records[0].id, CommandId(0), "l'aperto resta");
        assert_eq!(records[0].result, None);
        assert_eq!(records[1].id, CommandId(8), "i chiusi più vecchi escono");
        assert_eq!(records[COMMANDS_KEPT - 1].id, CommandId(70));
    }

    // Il worker su un trasporto in memoria: quello che manda resta nel capo
    // della scheda, che il test tiene vivo.

    fn worker() -> Worker {
        Worker::new(
            Arc::new(RwLock::new(Shared::default())),
            Box::new(|| {}),
            Instant::now(),
        )
    }

    /// Il worker collegato alla scheda (1, 1), armata o no, con l'identità
    /// dimostrata (AUTOPILOT_VERSION con l'UID e un heartbeat dopo), e il capo
    /// della scheda.
    fn connected(armed: bool, now: Instant) -> (Worker, Arc<dyn Transport>) {
        let (gcs_end, board) = memory_pair();
        let mut w = worker();
        w.attach(gcs_end, now);
        heartbeat(&mut w, armed, now);
        assert_eq!(w.stats.state, LinkState::Connected);
        version(&mut w, 7, now);
        heartbeat(&mut w, armed, now);
        assert!(w.identity_confirmed());
        (w, board)
    }

    const BOARD: MavHeader = MavHeader {
        system_id: 1,
        component_id: 1,
        sequence: 0,
    };

    /// AUTOPILOT_VERSION della scheda (1, 1) con l'UID `uid`.
    fn version(w: &mut Worker, uid: u64, now: Instant) {
        let m = MavMessage::AUTOPILOT_VERSION(AUTOPILOT_VERSION_DATA {
            uid,
            ..AUTOPILOT_VERSION_DATA::DEFAULT
        });
        w.on_message(&BOARD, &m, now);
    }

    /// Il worker di `connected` dopo un silenzio di 3 s: l'heartbeat torna e
    /// l'identità della scheda è da confermare.
    fn resumed(armed: bool, t0: Instant) -> (Worker, Arc<dyn Transport>, Instant) {
        let (mut w, board) = connected(armed, t0);
        let t1 = t0 + Duration::from_secs(3);
        heartbeat(&mut w, armed, t1);
        assert_eq!(w.stats.state, LinkState::Connected);
        assert!(!w.identity_confirmed());
        (w, board, t1)
    }

    fn heartbeat(w: &mut Worker, armed: bool, now: Instant) {
        let header = BOARD;
        let mut base_mode = MavModeFlag::MAV_MODE_FLAG_CUSTOM_MODE_ENABLED;
        if armed {
            base_mode |= MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED;
        }
        let m = MavMessage::HEARTBEAT(HEARTBEAT_DATA {
            autopilot: MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA,
            mavtype: MavType::MAV_TYPE_QUADROTOR,
            base_mode,
            ..HEARTBEAT_DATA::DEFAULT
        });
        w.on_message(&header, &m, now);
    }

    fn published_mute(w: &Worker) -> Option<Mute> {
        w.shared.read().unwrap().mute
    }

    fn published_end(w: &Worker) -> Option<SilenceEnd> {
        w.shared.read().unwrap().silence_end
    }

    /// Un MANUAL_CONTROL appena entrato in coda.
    fn manual(w: &mut Worker) {
        let now = Instant::now();
        w.on_manual(
            ManualControl::NEUTRAL,
            w.stats.manual_stream,
            now,
            now,
            Instant::now,
        );
    }

    const UNCONFIRMED: Option<CommandResult> =
        Some(CommandResult::Refused(Refusal::BoardUnconfirmed));

    #[test]
    fn arm_and_takeoff_wait_for_the_board_identity() {
        let (mut w, _board, t1) = resumed(false, Instant::now());
        w.on_vehicle_command(CommandId(1), VehicleCommand::Arm, Instant::now);
        w.on_vehicle_command(
            CommandId(2),
            VehicleCommand::Takeoff {
                alt_m: 2.0,
                after_guided: false,
            },
            Instant::now,
        );
        assert_eq!(result(&w.commands, 1), UNCONFIRMED);
        assert_eq!(result(&w.commands, 2), UNCONFIRMED);
        assert_eq!(record(&w.commands, 1).attempts, 0, "mai partito");
        assert!(Refusal::BoardUnconfirmed
            .reason()
            .starts_with("identità della scheda non ancora confermata"));
        // Anche da armata: il decollo fa girare i motori.
        heartbeat(&mut w, true, t1 + ms(100));
        w.on_vehicle_command(
            CommandId(3),
            VehicleCommand::Takeoff {
                alt_m: 2.0,
                after_guided: false,
            },
            Instant::now,
        );
        assert_eq!(result(&w.commands, 3), UNCONFIRMED);
        // La versione conferma la stessa scheda: partono.
        version(&mut w, 7, t1 + ms(200));
        assert!(w.identity_confirmed());
        w.on_vehicle_command(
            CommandId(4),
            VehicleCommand::Takeoff {
                alt_m: 2.0,
                after_guided: false,
            },
            Instant::now,
        );
        assert_eq!(record(&w.commands, 4).attempts, 1);
    }

    /// Revisione del task 32, m2: Guided serve solo al decollo dallo schermo e
    /// vuole l'identità della scheda anche da armata, come il decollo.
    #[test]
    fn guided_waits_for_the_board_identity_even_armed() {
        for armed in [false, true] {
            let (mut w, _board, _) = resumed(armed, Instant::now());
            w.on_vehicle_command(CommandId(1), VehicleCommand::Guided, Instant::now);
            assert_eq!(result(&w.commands, 1), UNCONFIRMED, "armata: {armed}");
        }
    }

    #[test]
    fn mode_and_aux_wait_for_the_identity_only_on_the_ground() {
        let aux = VehicleCommand::Aux {
            function: 41,
            position: AuxPosition::High,
        };
        // A terra: rifiutati.
        let (mut w, _board, _) = resumed(false, Instant::now());
        w.on_vehicle_command(CommandId(1), LOITER, Instant::now);
        w.on_vehicle_command(CommandId(2), aux, Instant::now);
        assert_eq!(result(&w.commands, 1), UNCONFIRMED);
        assert_eq!(result(&w.commands, 2), UNCONFIRMED);
        // In volo: un RTL o un LAND non aspettano il nuovo riconoscimento.
        let (mut w, _board, _) = resumed(true, Instant::now());
        w.on_vehicle_command(
            CommandId(1),
            VehicleCommand::SetMode(FlightMode::Rtl),
            Instant::now,
        );
        w.on_vehicle_command(CommandId(2), aux, Instant::now);
        assert_eq!(record(&w.commands, 1).attempts, 1);
        assert_eq!(record(&w.commands, 2).attempts, 1);
    }

    /// Revisione A del task 18, C3: un flusso attivo verso una scheda non continua verso
    /// quella che si rivela un'altra: il prossimo MANUAL_CONTROL è l'inizio di un flusso,
    /// che passa dal cancello dell'identità (qui la risposta della versione l'ha già data).
    #[test]
    fn a_board_change_restarts_the_stream() {
        let t0 = Instant::now();
        let (mut w, _board) = connected(false, t0);
        manual(&mut w);
        assert!(w.manual.stats.last_sent.is_some());
        version(&mut w, 8, t0 + ms(100));
        assert_eq!(w.stats.board_changes, 1);
        assert_eq!(w.manual.stats.last_sent, None, "il flusso continua");
    }

    /// Revisione 2 del task 18, m-c, e la corsa della 0.2.1: i MANUAL_CONTROL del flusso
    /// di prima non vanno alla scheda nuova, nemmeno con l'identità già dimostrata, sia
    /// quelli già in coda al cambio sia quello messo in coda dopo da un giro che vedeva
    /// ancora la scheda di prima; solo il flusso ripartito (la generazione nuova) passa,
    /// e la generazione resta dopo un `Connect`.
    #[test]
    fn frames_of_the_stream_before_a_board_change_never_reach_the_new_board() {
        let t0 = Instant::now();
        let (mut w, _board) = connected(false, t0);
        let old = w.stats.manual_stream;
        let manual = |stream| Command::Manual {
            mc: ManualControl::NEUTRAL,
            stream,
        };
        version(&mut w, 8, t0 + ms(100));
        assert_eq!(w.stats.board_changes, 1);
        assert!(w.identity_confirmed());
        let new = w.stats.manual_stream;
        assert_ne!(new, old);
        // In coda prima del cambio, e dopo il cambio dal giro che non l'aveva visto.
        w.on_command(0, t0 + ms(50), manual(old), Instant::now, SystemTime::now());
        w.on_command(
            0,
            Instant::now(),
            manual(old),
            Instant::now,
            SystemTime::now(),
        );
        let s = &w.manual.stats;
        assert_eq!((s.sent, s.dropped_old_stream, s.dropped_stale), (0, 2, 0));
        w.on_command(
            0,
            Instant::now(),
            manual(new),
            Instant::now,
            SystemTime::now(),
        );
        assert_eq!(w.manual.stats.sent, 1, "il flusso ripartito passa");
        w.reset(LinkState::Disconnected, Instant::now());
        assert_eq!(
            w.stats.manual_stream, new,
            "la generazione non torna indietro"
        );
    }

    #[test]
    fn disarm_and_kill_never_wait_for_the_identity() {
        for armed in [false, true] {
            let (mut w, _board, _) = resumed(armed, Instant::now());
            w.on_vehicle_command(CommandId(1), VehicleCommand::Disarm, Instant::now);
            assert_eq!(record(&w.commands, 1).attempts, 1, "armata: {armed}");
            w.on_vehicle_command(CommandId(2), VehicleCommand::ForceDisarm, Instant::now);
            assert_eq!(record(&w.commands, 2).attempts, 1, "armata: {armed}");
        }
    }

    #[test]
    fn an_arm_retry_waits_for_the_identity_too() {
        // L'Arm parte con l'identità dimostrata; nel silenzio dopo la scheda
        // torna da riconoscere: il tentativo non parte e chiude come NoAck.
        let t0 = Instant::now();
        let (mut w, _board) = connected(false, t0);
        w.on_vehicle_command(CommandId(1), VehicleCommand::Arm, Instant::now);
        w.unconfirm_board();
        let due = w.commands.next_retry().expect("tentativo dovuto");
        w.on_pilot_deadline(due, Instant::now);
        let r = record(&w.commands, 1);
        assert_eq!((r.result, r.attempts), (Some(CommandResult::NoAck), 1));
    }

    #[test]
    fn manual_control_starts_only_with_the_board_identity() {
        // Un flusso che comincia con l'identità da confermare: niente parte,
        // e il motivo si conta.
        let (mut w, _board, t1) = resumed(true, Instant::now());
        manual(&mut w);
        let s = w.manual.stats();
        assert_eq!((s.sent, s.refused_unconfirmed), (0, 1));
        assert!(w.manual_unpublished);
        version(&mut w, 7, t1 + ms(100));
        manual(&mut w);
        assert_eq!(w.manual.stats().sent, 1);
        // Un flusso già attivo continua mentre l'identità si riconferma dopo
        // un silenzio breve: fermarlo farebbe scattare il failsafe in volo.
        heartbeat(&mut w, true, t1 + Duration::from_secs(3));
        assert!(!w.identity_confirmed());
        manual(&mut w);
        let s = w.manual.stats();
        assert_eq!((s.sent, s.refused_unconfirmed), (2, 1));
        // Fermato apposta, ripartire è cominciare di nuovo.
        w.manual.pause();
        manual(&mut w);
        assert_eq!(w.manual.stats().refused_unconfirmed, 2);
    }

    /// Il segno dell'arresto non confermato, pubblicato adesso.
    fn mark(w: &mut Worker) -> Option<KillUnconfirmed> {
        w.publish(Instant::now());
        w.shared.read().unwrap().kill_unconfirmed
    }

    /// Il segno pubblicato come (id, causa).
    fn marked(w: &mut Worker) -> Option<(CommandId, KillCause)> {
        mark(w).map(|k| (k.id, k.cause))
    }

    /// Tutte le scadenze dei comandi aperti, nell'ordine.
    fn run_deadlines(w: &mut Worker) {
        while let Some(due) = w.commands.next_retry() {
            w.on_pilot_deadline(due, Instant::now);
        }
    }

    /// La risposta della scheda all'ARM/DISARM.
    fn arm_ack(w: &mut Worker, result: MavResult, at: Instant) {
        let m = MavMessage::COMMAND_ACK(ack(ARM, result));
        w.on_message(&BOARD, &m, at);
    }

    /// Un comando dalla sua strada vera, come il canale del worker.
    fn order(w: &mut Worker, c: Command) {
        w.on_command(
            w.generation,
            Instant::now(),
            c,
            Instant::now,
            SystemTime::now(),
        );
    }

    /// L'apertura TCP finta: un thread che non fa niente (nessuna rete).
    fn idle(_: &str, _: Box<dyn FnOnce() + Send>) -> io::Result<thread::JoinHandle<()>> {
        Ok(thread::spawn(|| {}))
    }

    #[test]
    fn a_kill_abandoned_by_a_board_change_is_reported() {
        let t0 = Instant::now();
        let (mut w, _board) = connected(true, t0);
        w.on_vehicle_command(CommandId(1), VehicleCommand::ForceDisarm, Instant::now);
        assert_eq!(result(&w.commands, 1), None, "aspetta la risposta");
        // La versione dice un altro UID: un'altra scheda. I tentativi si
        // abbandonano, ma non in silenzio.
        let at = t0 + ms(100);
        version(&mut w, 8, at);
        assert_eq!(w.stats.board_changes, 1);
        assert_eq!(result(&w.commands, 1), Some(CommandResult::NoAck));
        assert_eq!(
            w.commands.next_retry(),
            None,
            "nessun tentativo verso l'altra"
        );
        w.publish(Instant::now());
        let first = KillUnconfirmed {
            id: CommandId(1),
            at,
            cause: KillCause::BoardChanged,
        };
        assert_eq!(mark(&mut w), Some(first));
        assert_eq!(first.text(), "Arresto non confermato: la scheda è cambiata");
        // Un arresto nuovo, partito, non lo toglie finché non è accettato.
        w.on_vehicle_command(CommandId(2), VehicleCommand::ForceDisarm, Instant::now);
        assert_eq!(mark(&mut w), Some(first));
        // Un altro sistema scelto dall'heartbeat dopo Lost: lo stesso, e il
        // segno è del più recente.
        w.reacquire = true;
        let other = MavHeader {
            system_id: 2,
            ..BOARD
        };
        let m = MavMessage::HEARTBEAT(HEARTBEAT_DATA {
            autopilot: MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA,
            mavtype: MavType::MAV_TYPE_QUADROTOR,
            ..HEARTBEAT_DATA::DEFAULT
        });
        let later = at + ms(50);
        w.on_message(&other, &m, later);
        assert_eq!(result(&w.commands, 2), Some(CommandResult::NoAck));
        w.publish(Instant::now());
        let second = KillUnconfirmed {
            id: CommandId(2),
            at: later,
            cause: KillCause::BoardChanged,
        };
        assert_eq!(mark(&mut w), Some(second));
        // Senza un arresto aperto un cambio di scheda non dice niente.
        let (mut w, _board) = connected(true, t0);
        version(&mut w, 8, at);
        assert_eq!(w.stats.board_changes, 1);
        assert_eq!(w.kill_unconfirmed, None);
    }

    /// Il collegamento TCP cade con un «Spegni i motori» aperto, per la strada
    /// vera (`on_closed`): l'arresto si segna non confermato alla caduta, il
    /// tentativo dovuto senza strada lo chiude come `NoAck` e il segno resta,
    /// anche dopo la riapertura. Un arresto premuto di nuovo senza strada non
    /// parte e non toglie il segno: ne prende il posto, perché è il più
    /// recente.
    #[test]
    fn a_kill_lost_with_the_tcp_link_is_reported() {
        let t0 = Instant::now();
        let (mut w, _board) = connected(true, t0);
        w.endpoint = Some(Endpoint::Tcp {
            remote: "127.0.0.1:5760".parse().expect("indirizzo"),
        });
        w.on_vehicle_command(CommandId(1), VehicleCommand::ForceDisarm, Instant::now);
        w.on_closed(&io::ErrorKind::UnexpectedEof.into(), Instant::now());
        assert_eq!(w.stats.state, LinkState::Lost);
        let lost = mark(&mut w).expect("segnato alla caduta");
        assert_eq!((lost.id, lost.cause), (CommandId(1), KillCause::LinkLost));
        assert_eq!(
            lost.text(),
            "Arresto non confermato: il collegamento con la scheda si è interrotto"
        );
        assert_eq!(result(&w.commands, 1), None, "ancora aperto");
        let due = w.commands.next_retry().expect("tentativo dovuto");
        w.on_pilot_deadline(due, Instant::now);
        assert_eq!(result(&w.commands, 1), Some(CommandResult::NoAck));
        assert_eq!(mark(&mut w), Some(lost));
        // Di nuovo «Spegni i motori» senza strada: non parte, il segno resta.
        w.on_vehicle_command(CommandId(2), VehicleCommand::ForceDisarm, Instant::now);
        assert_eq!(result(&w.commands, 2), Some(CommandResult::NotSent));
        assert_eq!(marked(&mut w), Some((CommandId(2), KillCause::LinkLost)));
        // La riapertura non lo toglie e non lo cambia.
        let unsent = mark(&mut w);
        let (gcs_end, _again) = memory_pair();
        w.attach(gcs_end, due + Duration::from_secs(2));
        w.publish(Instant::now());
        assert_eq!(mark(&mut w), unsent);
    }

    /// La scheda smette di rispondere con il trasporto ancora aperto (Wi-Fi
    /// fuori portata su UDP): i tentativi partono nel vuoto, l'ultima scadenza
    /// chiude l'arresto e lo segna `NoAnswer`. La stessa scheda che torna e si
    /// riconferma non lo toglie. Lo stesso con la scheda viva che non risponde.
    #[test]
    fn a_kill_without_an_answer_is_reported_with_the_link_open() {
        let t0 = Instant::now();
        let (mut w, _board) = connected(true, t0);
        w.on_vehicle_command(CommandId(1), VehicleCommand::ForceDisarm, Instant::now);
        // Nessun heartbeat: il collegamento passa a Lost, il trasporto resta.
        w.tick(t0 + LOST + ms(100));
        assert_eq!(w.stats.state, LinkState::Lost);
        assert!(w.link.is_some());
        run_deadlines(&mut w);
        assert_eq!(result(&w.commands, 1), Some(CommandResult::NoAck));
        let silent = mark(&mut w).expect("segnato all'ultima scadenza");
        assert_eq!(
            (silent.id, silent.cause),
            (CommandId(1), KillCause::NoAnswer)
        );
        assert_eq!(
            silent.text(),
            "Arresto non confermato: la scheda non ha risposto"
        );
        // La stessa scheda torna e si riconferma: il segno resta.
        let back = t0 + Duration::from_secs(10);
        heartbeat(&mut w, true, back);
        version(&mut w, 7, back);
        heartbeat(&mut w, true, back + ms(10));
        assert!(w.identity_confirmed());
        w.publish(Instant::now());
        assert_eq!(mark(&mut w), Some(silent));
        // La scheda viva (heartbeat che arrivano) che non risponde: lo stesso.
        let (mut w, _board) = connected(true, t0);
        w.on_vehicle_command(CommandId(2), VehicleCommand::ForceDisarm, Instant::now);
        while let Some(due) = w.commands.next_retry() {
            heartbeat(&mut w, true, due);
            w.on_pilot_deadline(due, Instant::now);
        }
        assert_eq!(w.stats.state, LinkState::Connected);
        assert_eq!(marked(&mut w), Some((CommandId(2), KillCause::NoAnswer)));
    }

    /// Un arresto rifiutato dalla scheda si segna (`Refused`); uno accettato no.
    #[test]
    fn a_refused_kill_is_reported_and_an_accepted_one_is_not() {
        let t0 = Instant::now();
        let (mut w, _board) = connected(true, t0);
        w.on_vehicle_command(CommandId(1), VehicleCommand::ForceDisarm, Instant::now);
        arm_ack(&mut w, MavResult::MAV_RESULT_DENIED, t0 + ms(50));
        assert_eq!(
            result(&w.commands, 1),
            Some(CommandResult::Rejected(MavResult::MAV_RESULT_DENIED))
        );
        w.publish(Instant::now());
        let refused = mark(&mut w).expect("segnato");
        assert_eq!(
            (refused.id, refused.cause),
            (CommandId(1), KillCause::Refused)
        );
        assert_eq!(
            refused.text(),
            "Arresto non confermato: la scheda l'ha rifiutato"
        );
        let (mut w, _board) = connected(true, t0);
        w.on_vehicle_command(CommandId(1), VehicleCommand::ForceDisarm, Instant::now);
        arm_ack(&mut w, MavResult::MAV_RESULT_ACCEPTED, t0 + ms(50));
        assert_eq!(result(&w.commands, 1), Some(CommandResult::Accepted));
        assert_eq!(mark(&mut w), None);
    }

    /// Il segno resta: un collegamento UDP fallito, `Disconnect` e `Connect`
    /// (dalla strada dei comandi), un arresto mai partito e un cambio di scheda
    /// non lo tolgono. Lo tolgono un arresto più nuovo partito e accettato, e la
    /// presa visione con il suo `id` (quella di un altro `id` no).
    #[test]
    fn the_kill_mark_is_latched_until_confirmed_or_acknowledged() {
        let t0 = Instant::now();
        let (mut w, _board) = connected(true, t0);
        assert!(!w.is_tcp());
        w.on_vehicle_command(CommandId(1), VehicleCommand::ForceDisarm, Instant::now);
        w.on_closed(&io::ErrorKind::ConnectionReset.into(), Instant::now());
        assert!(matches!(w.stats.state, LinkState::Failed(_)));
        assert_eq!(result(&w.commands, 1), Some(CommandResult::NoAck));
        assert_eq!(marked(&mut w), Some((CommandId(1), KillCause::LinkLost)));
        let first = mark(&mut w);
        // `Disconnect` e `Connect` dalla strada dei comandi: resta.
        order(&mut w, Command::Disconnect);
        assert_eq!(mark(&mut w), first);
        w.spawn = idle;
        order(
            &mut w,
            Command::Connect(Endpoint::Tcp {
                remote: "127.0.0.1:9".parse().expect("indirizzo"),
            }),
        );
        assert_eq!(mark(&mut w), first);
        // La presa visione di un altro arresto non lo tocca; la sua sì.
        order(&mut w, Command::AcknowledgeKill(CommandId(9)));
        assert_eq!(mark(&mut w), first);
        order(&mut w, Command::AcknowledgeKill(CommandId(1)));
        assert_eq!(mark(&mut w), None);

        // Un arresto chiuso da `Disconnect` si segna `UserReset`; un secondo
        // collegamento fallito, senza arresti aperti, non toglie il segno.
        let (mut w, _board) = connected(true, t0);
        w.on_vehicle_command(CommandId(2), VehicleCommand::ForceDisarm, Instant::now);
        order(&mut w, Command::Disconnect);
        let closed = mark(&mut w).expect("segnato");
        assert_eq!(
            (closed.id, closed.cause),
            (CommandId(2), KillCause::UserReset)
        );
        assert_eq!(
            closed.text(),
            "Arresto non confermato: il collegamento è stato chiuso o rifatto da qui"
        );
        w.reset(LinkState::Failed(LinkError::Other("prova".into())), t0);
        assert_eq!(mark(&mut w), Some(closed));

        // Un cambio di scheda senza arresti aperti non lo toglie; un arresto
        // nuovo partito e accettato sì.
        let (mut w, _board) = connected(true, t0);
        w.on_vehicle_command(CommandId(3), VehicleCommand::ForceDisarm, Instant::now);
        arm_ack(&mut w, MavResult::MAV_RESULT_DENIED, t0 + ms(10));
        assert_eq!(marked(&mut w), Some((CommandId(3), KillCause::Refused)));
        version(&mut w, 8, t0 + ms(20));
        assert_eq!(w.stats.board_changes, 1);
        w.publish(Instant::now());
        assert_eq!(marked(&mut w), Some((CommandId(3), KillCause::Refused)));
        heartbeat(&mut w, true, t0 + ms(30));
        version(&mut w, 8, t0 + ms(40));
        heartbeat(&mut w, true, t0 + ms(50));
        w.on_vehicle_command(CommandId(4), VehicleCommand::ForceDisarm, Instant::now);
        assert_eq!(result(&w.commands, 4), None, "partito");
        assert_eq!(marked(&mut w), Some((CommandId(3), KillCause::Refused)));
        arm_ack(&mut w, MavResult::MAV_RESULT_ACCEPTED, t0 + ms(60));
        assert_eq!(result(&w.commands, 4), Some(CommandResult::Accepted));
        assert_eq!(mark(&mut w), None);
    }

    /// m-i: fra la caduta del TCP e la scadenza dopo, l'arresto segnato è
    /// ancora aperto; una presa visione lì non toglie il segno, che resta anche
    /// quando la scadenza senza strada lo chiude. Chiuso, la presa visione vale.
    #[test]
    fn an_acknowledgement_never_clears_an_open_kill() {
        let t0 = Instant::now();
        let (mut w, _board) = connected(true, t0);
        w.endpoint = Some(Endpoint::Tcp {
            remote: "127.0.0.1:5760".parse().expect("indirizzo"),
        });
        w.on_vehicle_command(CommandId(1), VehicleCommand::ForceDisarm, Instant::now);
        w.on_closed(&io::ErrorKind::UnexpectedEof.into(), Instant::now());
        let lost = mark(&mut w).expect("segnato alla caduta");
        assert_eq!(w.commands.open_kill(), Some(CommandId(1)), "ancora aperto");
        order(&mut w, Command::AcknowledgeKill(CommandId(1)));
        assert_eq!(
            mark(&mut w),
            Some(lost),
            "la presa visione di un arresto aperto"
        );
        let due = w.commands.next_retry().expect("tentativo dovuto");
        w.on_pilot_deadline(due, Instant::now);
        assert_eq!(result(&w.commands, 1), Some(CommandResult::NoAck));
        assert_eq!(
            mark(&mut w),
            Some(lost),
            "chiuso senza strada: il segno resta"
        );
        order(&mut w, Command::AcknowledgeKill(CommandId(1)));
        assert_eq!(mark(&mut w), None);
    }

    /// m-l: un ACCEPTED arrivato dopo l'ultima scadenza, ancora dentro la
    /// finestra delle risposte, non toglie il segno «la scheda non ha
    /// risposto»: per `COMMAND_ACK` (senza il numero dell'invio) potrebbe
    /// essere di un ARM o di un disarmo vecchio, e l'arresto resterebbe
    /// confermato a torto. La verità la dice l'HEARTBEAT (il runtime del
    /// pilota toglie il segno quando la stessa scheda si dice disarmata).
    #[test]
    fn a_late_accept_never_clears_the_kill_mark() {
        let t0 = Instant::now();
        let (mut w, _board) = connected(true, t0);
        w.on_vehicle_command(CommandId(1), VehicleCommand::ForceDisarm, Instant::now);
        let mut last = t0;
        while let Some(due) = w.commands.next_retry() {
            heartbeat(&mut w, true, due);
            w.on_pilot_deadline(due, Instant::now);
            last = due;
        }
        assert_eq!(marked(&mut w), Some((CommandId(1), KillCause::NoAnswer)));
        arm_ack(&mut w, MavResult::MAV_RESULT_ACCEPTED, last + ms(10));
        assert_eq!(result(&w.commands, 1), Some(CommandResult::NoAck));
        assert_eq!(marked(&mut w), Some((CommandId(1), KillCause::NoAnswer)));
    }

    /// Una riapertura del TCP con un «Spegni i motori» ancora aperto (il
    /// trasporto riaperto prima del suo tentativo dovuto): lo dice anche lei,
    /// con la sua causa.
    #[test]
    fn a_kill_abandoned_by_a_tcp_reopening_is_reported() {
        let t0 = Instant::now();
        let (mut w, _board) = connected(true, t0);
        w.on_vehicle_command(CommandId(1), VehicleCommand::ForceDisarm, Instant::now);
        let at = t0 + ms(100);
        let (gcs_end, _again) = memory_pair();
        w.attach(gcs_end, at);
        assert_eq!(result(&w.commands, 1), Some(CommandResult::NoAck));
        w.publish(Instant::now());
        let reopened = KillUnconfirmed {
            id: CommandId(1),
            at,
            cause: KillCause::LinkReopened,
        };
        assert_eq!(w.shared.read().unwrap().kill_unconfirmed, Some(reopened));
        assert_eq!(
            reopened.text(),
            "Arresto non confermato: il collegamento si è chiuso e riaperto"
        );
        // Senza un arresto aperto una riapertura non dice niente.
        let (mut w, _board) = connected(true, t0);
        let (gcs_end, _again) = memory_pair();
        w.attach(gcs_end, at);
        assert_eq!(w.kill_unconfirmed, None);
    }

    #[test]
    fn bench_mute_ends_by_itself_after_3_s() {
        let t0 = Instant::now();
        let (mut w, _board) = connected(true, t0);
        w.on_bench_mute(Mute::ManualOnly, t0);
        assert_eq!(published_mute(&w), Some(Mute::ManualOnly));
        assert_eq!(w.pilot_deadline(), Some(t0 + BENCH_MUTE_MAX));
        w.on_pilot_deadline(t0 + BENCH_MUTE_MAX - ms(1), Instant::now);
        assert_eq!(published_mute(&w), Some(Mute::ManualOnly));
        // Finisce a 3 s esatti: entro i 3,1 s della prova al banco.
        w.on_pilot_deadline(t0 + BENCH_MUTE_MAX, Instant::now);
        assert_eq!(published_mute(&w), None);
        assert_eq!(published_end(&w), Some(SilenceEnd::Timeout));
        assert_eq!(w.pilot_deadline(), None);
    }

    #[test]
    fn a_second_mute_changes_the_kind_not_the_end() {
        let t0 = Instant::now();
        let (mut w, _board) = connected(true, t0);
        w.on_bench_mute(Mute::ManualOnly, t0);
        w.on_bench_mute(Mute::All, t0 + Duration::from_secs(2));
        assert_eq!(published_mute(&w), Some(Mute::All));
        assert_eq!(w.pilot_deadline(), Some(t0 + BENCH_MUTE_MAX));
    }

    #[test]
    fn disarmed_heartbeat_or_unmute_ends_the_mute() {
        let t0 = Instant::now();
        let (mut w, _board) = connected(true, t0);
        w.on_bench_mute(Mute::All, t0);
        heartbeat(&mut w, true, t0 + ms(500));
        assert_eq!(published_mute(&w), Some(Mute::All));
        heartbeat(&mut w, false, t0 + ms(1000));
        assert_eq!(published_mute(&w), None);
        assert_eq!(published_end(&w), Some(SilenceEnd::Disarmed));

        w.on_bench_mute(Mute::ManualOnly, t0 + ms(1100));
        assert_eq!(published_end(&w), None, "un silenzio nuovo è in corso");
        w.on_bench_unmute(Instant::now());
        assert_eq!(published_mute(&w), None);
        assert_eq!(published_end(&w), Some(SilenceEnd::Unmuted));
    }

    #[test]
    fn manual_control_goes_out_in_connected_and_lost() {
        let t0 = Instant::now();
        let (mut w, _board) = connected(true, t0);
        manual(&mut w);
        assert_eq!(w.manual.stats().sent, 1);
        // `Lost`: la scheda può essere armata e ricevere ancora. Il flusso
        // continua.
        w.stats.state = LinkState::Lost;
        manual(&mut w);
        assert_eq!(w.manual.stats().sent, 2);
        // I silenzi lo fermano, e la loro fine azzera l'ora dell'ultimo invio.
        for kind in [Mute::ManualOnly, Mute::All] {
            w.on_bench_mute(kind, t0);
            manual(&mut w);
            assert_eq!(w.manual.stats().sent, 2, "{kind:?}");
            w.on_bench_unmute(Instant::now());
            assert_eq!(w.manual.stats().last_sent, None, "{kind:?}");
        }
        let s = w.manual.stats();
        assert_eq!((s.dropped_no_target, s.dropped_no_link), (0, 0));
    }

    #[test]
    fn manual_control_without_transport_counts_the_drop() {
        // TCP chiuso dalla scheda: la scheda è nota, il trasporto no.
        let t0 = Instant::now();
        let (mut w, _board) = connected(true, t0);
        w.retry_later(LinkError::Other("chiuso".into()), t0);
        manual(&mut w);
        let s = w.manual.stats();
        assert_eq!((s.sent, s.dropped_no_link, s.dropped_no_target), (0, 1, 0));
        assert!(w.manual_unpublished, "da pubblicare a coda vuota");
    }

    #[test]
    fn manual_control_stale_in_the_queue_is_dropped() {
        let (mut w, _board) = connected(true, Instant::now());
        let queued = Instant::now();
        w.on_manual(
            ManualControl::NEUTRAL,
            0,
            queued,
            queued + SNAPSHOT_MAX_AGE,
            Instant::now,
        );
        assert_eq!(w.manual.stats().sent, 1, "al limite parte");
        w.on_manual(
            ManualControl::NEUTRAL,
            0,
            queued,
            queued + SNAPSHOT_MAX_AGE + ms(1),
            Instant::now,
        );
        let s = w.manual.stats();
        assert_eq!((s.sent, s.dropped_stale), (1, 1));
    }

    #[test]
    fn dropped_manual_controls_are_published_once() {
        // Una coda di levette vecchie si smaltisce senza pubblicare a ogni
        // messaggio: il conto esce con la pubblicazione dopo (a coda vuota, in
        // `run`).
        let (mut w, _board) = connected(true, Instant::now());
        let queued = Instant::now();
        let late = queued + SNAPSHOT_MAX_AGE + ms(1);
        for _ in 0..5 {
            w.on_manual(ManualControl::NEUTRAL, 0, queued, late, Instant::now);
        }
        assert_eq!(w.shared.read().unwrap().manual.dropped_stale, 0);
        assert!(w.manual_unpublished);
        w.publish(Instant::now());
        assert!(!w.manual_unpublished);
        assert_eq!(w.shared.read().unwrap().manual.dropped_stale, 5);
    }

    /// Un trasporto che rifiuta ogni invio.
    struct Broken;

    impl Transport for Broken {
        fn recv_frame(&self) -> io::Result<Frame> {
            Err(io::ErrorKind::NotConnected.into())
        }

        fn send(&self, _: &MavHeader, _: &MavMessage) -> io::Result<()> {
            Err(io::ErrorKind::BrokenPipe.into())
        }

        fn close(&self) -> bool {
            true
        }
    }

    #[test]
    fn failed_write_is_counted_not_stamped() {
        let t0 = Instant::now();
        let (mut w, _board) = connected(true, t0);
        manual(&mut w);
        let stamped = w.manual.stats().last_sent;
        // Il trasporto si rompe con la scheda ancora seguita.
        w.link = Some(broken_link(t0));
        manual(&mut w);
        let s = w.manual.stats();
        assert_eq!((s.sent, s.send_errors), (1, 1));
        assert_eq!(s.last_sent, stamped, "l'ora resta quella dell'invio vero");
    }

    /// Un collegamento aperto sul trasporto che rifiuta gli invii.
    fn broken_link(at: Instant) -> ActiveLink {
        let (_, incoming) = crossbeam_channel::unbounded();
        ActiveLink {
            transport: Arc::new(Broken),
            incoming,
            feed: None,
            opened_at: at,
        }
    }

    #[test]
    fn mute_all_refuses_commands_with_its_reason() {
        let t0 = Instant::now();
        let (mut w, _board) = connected(true, t0);
        w.on_vehicle_command(CommandId(1), VehicleCommand::Disarm, Instant::now);
        assert_eq!(result(&w.commands, 1), None);
        w.on_bench_mute(Mute::All, t0);
        w.on_vehicle_command(
            CommandId(2),
            VehicleCommand::SetMode(FlightMode::Land),
            Instant::now,
        );
        let refused = CommandResult::Refused(Refusal::BenchSilence);
        assert_eq!(result(&w.commands, 2), Some(refused));
        assert_eq!(
            Refusal::BenchSilence.reason(),
            "silenzio della prova al banco"
        );
        // Quello aperto non si rimanda.
        let due = w.commands.next_retry().expect("tentativo dovuto");
        w.on_pilot_deadline(due, Instant::now);
        let r = record(&w.commands, 1);
        assert_eq!((r.result, r.attempts), (Some(CommandResult::NoAck), 1));
        // «Ferma l'invio» lascia partire i comandi.
        w.on_bench_unmute(Instant::now());
        w.on_bench_mute(Mute::ManualOnly, t0);
        w.on_vehicle_command(CommandId(3), VehicleCommand::Disarm, Instant::now);
        assert_eq!(result(&w.commands, 3), None);
    }

    #[test]
    fn kill_always_goes_out_and_ends_the_mute() {
        let t0 = Instant::now();
        let (mut w, board) = connected(true, t0);
        w.on_bench_mute(Mute::All, t0);
        w.on_vehicle_command(CommandId(1), VehicleCommand::ForceDisarm, Instant::now);
        assert_eq!(result(&w.commands, 1), None, "partito, aspetta la risposta");
        assert_eq!(published_mute(&w), None);
        assert_eq!(published_end(&w), Some(SilenceEnd::Kill));
        // Il COMMAND_LONG è arrivato alla scheda: l'ultimo messaggio mandato.
        drop(w);
        let mut last = None;
        while let Ok((_, m)) = board.recv() {
            last = Some(m);
        }
        let kill = last.expect("niente mandato");
        assert_eq!(command_long(&kill).param2, 21196.0);
    }

    #[test]
    fn kill_goes_out_in_lost_and_keeps_retrying() {
        // `Lost` con il trasporto aperto: la scheda può essere armata e
        // ricevere ancora. «Spegni i motori» parte e i suoi tentativi
        // continuano; gli altri comandi aspettano `Connected`.
        let t0 = Instant::now();
        let (mut w, _board) = connected(true, t0);
        w.stats.state = LinkState::Lost;
        w.on_vehicle_command(CommandId(1), VehicleCommand::ForceDisarm, Instant::now);
        let r = record(&w.commands, 1);
        assert_eq!((r.result, r.attempts), (None, 1));
        w.on_vehicle_command(
            CommandId(2),
            VehicleCommand::SetMode(FlightMode::Land),
            Instant::now,
        );
        assert_eq!(result(&w.commands, 2), Some(CommandResult::NotSent));
        let due = w.commands.next_retry().expect("tentativo dovuto");
        w.on_pilot_deadline(due, Instant::now);
        let r = record(&w.commands, 1);
        assert_eq!((r.result, r.attempts), (None, 2));
        // Senza trasporto non parte niente.
        w.retry_later(LinkError::Other("chiuso".into()), t0);
        w.on_vehicle_command(CommandId(3), VehicleCommand::ForceDisarm, Instant::now);
        assert_eq!(result(&w.commands, 3), Some(CommandResult::NotSent));
    }

    #[test]
    fn kill_retry_ends_a_later_mute() {
        // «Spegni i motori» aperto, poi «Silenzia tutto»: il tentativo parte lo
        // stesso e chiude il silenzio, come un «Spegni i motori» nuovo.
        let t0 = Instant::now();
        let (mut w, board) = connected(true, t0);
        w.on_vehicle_command(CommandId(1), VehicleCommand::ForceDisarm, Instant::now);
        w.on_bench_mute(Mute::All, Instant::now());
        let due = w.commands.next_retry().expect("tentativo dovuto");
        w.on_pilot_deadline(due, Instant::now);
        assert_eq!(record(&w.commands, 1).attempts, 2);
        assert_eq!(published_mute(&w), None);
        assert_eq!(published_end(&w), Some(SilenceEnd::Kill));
        // Il tentativo è arrivato alla scheda: due «Spegni i motori», con
        // confirmation 0 e 1.
        drop(w);
        let mut kills = Vec::new();
        while let Ok((_, m)) = board.recv() {
            if let MavMessage::COMMAND_LONG(c) = m {
                if c.command == ARM && c.param2 == 21196.0 {
                    kills.push(c.confirmation);
                }
            }
        }
        assert_eq!(kills, [0, 1]);
    }

    #[test]
    fn kill_final_deadline_leaves_a_later_mute() {
        // Tutti i tentativi già fatti: la scadenza finale chiude come NoAck
        // senza mandare niente, e il silenzio cominciato dopo resta.
        let t0 = Instant::now();
        let (mut w, _board) = connected(true, t0);
        w.on_vehicle_command(CommandId(1), VehicleCommand::ForceDisarm, Instant::now);
        for _ in 1..COMMAND_ATTEMPTS {
            let due = w.commands.next_retry().expect("tentativo dovuto");
            w.on_pilot_deadline(due, Instant::now);
        }
        assert_eq!(record(&w.commands, 1).attempts, COMMAND_ATTEMPTS);
        w.on_bench_mute(Mute::All, Instant::now());
        let last = w.commands.next_retry().expect("scadenza finale");
        w.on_pilot_deadline(last, Instant::now);
        assert_eq!(result(&w.commands, 1), Some(CommandResult::NoAck));
        assert_eq!(published_mute(&w), Some(Mute::All));
        assert_eq!(published_end(&w), None);
    }

    #[test]
    fn kill_retry_without_route_leaves_a_later_mute() {
        // Il trasporto si chiude (TCP): il tentativo non può partire, il
        // comando chiude come NoAck e il silenzio cominciato dopo resta.
        let t0 = Instant::now();
        let (mut w, _board) = connected(true, t0);
        w.on_vehicle_command(CommandId(1), VehicleCommand::ForceDisarm, Instant::now);
        w.retry_later(LinkError::Other("chiuso".into()), t0);
        w.on_bench_mute(Mute::All, Instant::now());
        let due = w.commands.next_retry().expect("tentativo dovuto");
        w.on_pilot_deadline(due, Instant::now);
        let r = record(&w.commands, 1);
        assert_eq!((r.result, r.attempts), (Some(CommandResult::NoAck), 1));
        assert_eq!(published_mute(&w), Some(Mute::All));
        assert_eq!(published_end(&w), None);
    }

    #[test]
    fn lost_link_closes_due_commands_as_no_ack() {
        let t0 = Instant::now();
        let (mut w, _board) = connected(false, t0);
        w.on_vehicle_command(CommandId(1), VehicleCommand::Arm, Instant::now);
        w.stats.state = LinkState::Lost;
        let due = w.commands.next_retry().expect("tentativo dovuto");
        w.on_pilot_deadline(due, Instant::now);
        let r = record(&w.commands, 1);
        assert_eq!((r.result, r.attempts), (Some(CommandResult::NoAck), 1));
        // Un comando nuovo non parte.
        w.on_vehicle_command(CommandId(2), VehicleCommand::Arm, Instant::now);
        assert_eq!(result(&w.commands, 2), Some(CommandResult::NotSent));
    }

    #[test]
    fn a_reopened_link_keeps_the_gap_clock_and_reset_clears_it() {
        let t0 = Instant::now();
        let (mut w, _board) = connected(true, t0);
        manual(&mut w);
        w.on_vehicle_command(CommandId(1), VehicleCommand::Arm, Instant::now);
        w.on_bench_mute(Mute::All, t0);
        // Una riapertura TCP passa da `forget_board`: comandi chiusi e
        // silenzio finito, ma l'ora dell'ultimo invio resta e il buco conta.
        w.forget_board();
        assert_eq!(result(&w.commands, 1), Some(CommandResult::NoAck));
        assert_eq!(w.silence, None);
        assert_eq!(w.silence_end, Some(SilenceEnd::LinkReset));
        assert!(w.manual.stats().last_sent.is_some());
        // Un Connect o Disconnect dell'utente la azzera, e pubblica.
        w.on_bench_mute(Mute::ManualOnly, t0);
        w.reset(LinkState::Disconnected, Instant::now());
        assert_eq!(w.manual.stats().last_sent, None);
        assert_eq!(published_mute(&w), None);
    }

    #[test]
    fn worst_gap_expires_without_a_link() {
        let mut w = worker();
        let now = Instant::now();
        let old = now - GAP_WINDOW - Duration::from_secs(1);
        w.manual.sent(old);
        w.manual.sent(old + ms(150));
        // Pubblicato quand'era fresco; poi niente collegamento, niente
        // pubblicazioni del giro.
        w.shared.write().unwrap().manual = w.manual.stats().clone();
        assert!(w.link.is_none());
        w.tick_after_arrived(Instant::now, SystemTime::now());
        assert_eq!(w.shared.read().unwrap().manual.worst_gap, None);
    }
}
