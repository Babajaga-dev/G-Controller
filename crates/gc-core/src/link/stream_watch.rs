//! La sorveglianza dei flussi chiesti: con l'heartbeat vivo, i messaggi che
//! portano l'orologio della scheda (`time_boot_ms`: ATTITUDE, SCALED_IMU2,
//! SCALED_PRESSURE e SCALED_PRESSURE2) che tacciono.
//!
//! Il perché: gli intervalli chiesti con MAV_CMD_SET_MESSAGE_INTERVAL stanno
//! solo nella RAM della scheda (`GCS_MAVLINK::set_message_interval`, master,
//! `libraries/GCS_MAVLink/GCS_Common.cpp`). Dopo un riavvio la scheda manda
//! solo quello che dicono i parametri `MAVn_*` del canale
//! (`initialise_message_intervals_from_streamrates`, al primo `update_send`),
//! e per Copter valgono 0 (`GCS_MAVLink_Parameters.cpp`): restano gli
//! heartbeat. Un riavvio con un buco degli heartbeat di al più 2 s non passa
//! da nessuna ripresa, e senza un `time_boot_ms` il riavvio non si vede: i
//! flussi tacerebbero per sempre. Lo stesso per intervalli azzerati da altri
//! sullo stesso canale.
//!
//! La regola, con i numeri:
//! - la sorveglianza parte dalla prima richiesta dei flussi: anche una
//!   richiesta a cui non è mai arrivato niente (persa su UDP, o una scheda
//!   che accetta e non manda) ha i suoi tentativi, e una scheda senza le
//!   sentinelle (senza AHRS) finisce, a ragione, in «non manda». Dopo
//!   un'altra scheda (`reset`, senza una richiesta nuova) parte dal suo primo
//!   messaggio con l'orologio;
//! - un episodio comincia quando, dall'ultima richiesta dei flussi e
//!   dall'ultimo messaggio con l'orologio, se ce n'è uno dopo, passano più di
//!   `STREAM_SILENCE` (3 s, `streams::valid_for` di ATTITUDE: a quel punto i
//!   valori sono già scaduti): si chiedono di nuovo tutti i flussi;
//! - un nuovo tentativo al più ogni `STREAM_RETRY` (5 s), al più
//!   `STREAM_ATTEMPTS` (3) per episodio; `STREAM_RETRY` dopo il terzo, se il
//!   silenzio continua, la scheda «non manda i messaggi richiesti» (`silent`,
//!   pubblicato in `LinkStats::streams_silent`);
//! - da lì, finché chi chiama lascia guardare (heartbeat vivo), un tentativo
//!   lento ogni `STREAM_SLOW_RETRY` (30 s, una richiesta sola), con `silent`
//!   che resta acceso: un tratto di collegamento cattivo, o la scheda ferma
//!   in una calibrazione lunga dei giroscopi, non lascia i flussi muti per
//!   sempre. Mai una raffica in volo: il costo è un giro di richieste ogni
//!   30 s;
//! - l'episodio finisce al primo messaggio con l'orologio; se era aperto, è
//!   la prova possibile di un riavvio (`end` dà `true`), che decide
//!   l'orologio della scheda (`BootClock`) come dopo ogni ritorno;
//! - con l'heartbeat in `MAV_STATE_BOOT` la scheda si sta avviando e non
//!   manda flussi (`AP_Vehicle::scheduler_delay_callback` manda HEARTBEAT e
//!   SYS_STATUS a 1 Hz, e `GCS_MAVLINK::should_send_message_in_delay_callback`
//!   lascia passare solo HEARTBEAT, NEXT_PARAM e AUTOPILOT_VERSION;
//!   `GCS_MAVLINK_Copter::vehicle_system_status` dice BOOT finché
//!   `!copter.ap.initialised`, fino a `set_land_complete` di
//!   `Copter::init_ardupilot`, dopo la calibrazione dei giroscopi): la
//!   sorveglianza aspetta. Un BOOT dopo un heartbeat che non lo era apre un
//!   episodio (un possibile riavvio, mai la prova da solo), e all'uscita da
//!   BOOT i flussi si chiedono subito (`heartbeat` dà `BootEnd`). Non è un
//!   obbligo: una richiesta arrivata durante il BOOT resterebbe
//!   (`GCS_MAVLINK::update_send` chiama
//!   `initialise_message_intervals_from_streamrates` al primo giro, anche
//!   dentro la callback del ritardo, prima del primo heartbeat), ma una
//!   richiesta di prima del riavvio è persa con la RAM: è una ridondanza
//!   voluta, che fa tornare i flussi senza aspettare `STREAM_SILENCE`.
//!
//! Chi chiama decide quando la sorveglianza può guardare (`due`): collegato,
//! heartbeat fresco, richiesta dei flussi già risposta o ripiegata, niente
//! silenzio della prova al banco. Un messaggio che la scheda rifiuta (un id
//! che il firmware non ha) non conta: basta uno dei messaggi con l'orologio,
//! e ATTITUDE c'è sempre.

use std::time::{Duration, Instant};

use mavlink::dialects::ardupilotmega::MavState;

/// Silenzio dei messaggi con l'orologio oltre cui si chiedono di nuovo i
/// flussi: `streams::valid_for` di ATTITUDE.
pub(super) const STREAM_SILENCE: Duration = Duration::from_secs(3);
/// Intervallo minimo fra due tentativi dello stesso episodio, e dopo
/// l'ultimo prima di dire che la scheda non manda i messaggi.
pub(super) const STREAM_RETRY: Duration = Duration::from_secs(5);
/// Tentativi per episodio.
pub(super) const STREAM_ATTEMPTS: u8 = 3;
/// Intervallo fra due tentativi lenti, dopo che la scheda «non manda».
pub(super) const STREAM_SLOW_RETRY: Duration = Duration::from_secs(30);

/// Che cosa fare adesso, secondo la sorveglianza.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum WatchAction {
    /// Chiedere di nuovo tutti i flussi: un tentativo dell'episodio.
    Ask,
    /// I tentativi sono finiti: la scheda non manda i messaggi richiesti.
    GiveUp,
}

/// Quello che un heartbeat dice dell'avvio della scheda.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum BootEdge {
    /// Niente di nuovo.
    None,
    /// La scheda è uscita da `MAV_STATE_BOOT` con un episodio aperto: i
    /// flussi si chiedono adesso.
    BootEnd,
}

#[derive(Debug, Default)]
pub(super) struct StreamWatch {
    /// L'ultima richiesta dei flussi.
    asked_at: Option<Instant>,
    /// L'ultimo messaggio con l'orologio della scheda seguita.
    last_clock: Option<Instant>,
    /// I tentativi dell'episodio in corso, e l'ultimo (anche il «non manda»
    /// e i tentativi lenti dopo).
    attempts: u8,
    last_attempt: Option<Instant>,
    /// Un episodio è aperto (silenzio con un tentativo, o BOOT dopo un
    /// heartbeat che non lo era): un possibile riavvio.
    open: bool,
    /// L'ultimo heartbeat diceva `MAV_STATE_BOOT`; `None` prima del primo.
    booting: Option<bool>,
    /// I tentativi sono finiti senza risposta: da qui solo quelli lenti.
    silent: bool,
}

impl StreamWatch {
    /// I flussi sono stati chiesti a `now` (da chiunque: ingresso in
    /// Connected, ripresa, riavvio, sorveglianza).
    pub(super) fn asked(&mut self, now: Instant) {
        self.asked_at = Some(now);
    }

    /// Un messaggio con l'orologio della scheda seguita a `now`. Chiude
    /// l'episodio: `true` se era aperto (un possibile riavvio).
    pub(super) fn clock_message(&mut self, now: Instant) -> bool {
        self.last_clock = Some(now);
        self.attempts = 0;
        self.last_attempt = None;
        self.silent = false;
        std::mem::take(&mut self.open)
    }

    /// Un heartbeat della scheda seguita con `status`.
    pub(super) fn heartbeat(&mut self, status: MavState) -> BootEdge {
        let booting = status == MavState::MAV_STATE_BOOT;
        let before = self.booting.replace(booting);
        match (before, booting) {
            (Some(false), true) => {
                self.open = true;
                BootEdge::None
            }
            (Some(true), false) if self.open => BootEdge::BootEnd,
            _ => BootEdge::None,
        }
    }

    /// Il giro della sorveglianza a `now`, quando chi chiama dice che può
    /// guardare.
    pub(super) fn due(&mut self, now: Instant) -> Option<WatchAction> {
        if self.booting == Some(true) {
            return None;
        }
        // Dalla richiesta, anche se non è mai arrivato niente; dall'ultimo
        // messaggio con l'orologio se è venuto dopo. Senza richieste (dopo
        // `reset` per un'altra scheda) dal primo messaggio con l'orologio.
        let since = match (self.asked_at, self.last_clock) {
            (Some(a), c) => c.map_or(a, |c| c.max(a)),
            (None, c) => c?,
        };
        if now.saturating_duration_since(since) <= STREAM_SILENCE {
            return None;
        }
        let since_attempt = |wait: Duration| {
            self.last_attempt
                .is_some_and(|t| now.saturating_duration_since(t) < wait)
        };
        if self.silent {
            if since_attempt(STREAM_SLOW_RETRY) {
                return None;
            }
            self.last_attempt = Some(now);
            return Some(WatchAction::Ask);
        }
        if since_attempt(STREAM_RETRY) {
            return None;
        }
        if self.attempts >= STREAM_ATTEMPTS {
            self.silent = true;
            self.last_attempt = Some(now);
            return Some(WatchAction::GiveUp);
        }
        self.attempts += 1;
        self.last_attempt = Some(now);
        self.open = true;
        Some(WatchAction::Ask)
    }

    /// La scheda non manda i messaggi richiesti.
    pub(super) fn silent(&self) -> bool {
        self.silent
    }

    /// L'episodio in corso si chiude senza conclusioni (Lost: al ritorno le
    /// richieste ripartono da capo).
    pub(super) fn end_episode(&mut self) {
        self.attempts = 0;
        self.last_attempt = None;
        self.open = false;
        self.silent = false;
    }

    /// Tutto da capo: un collegamento nuovo o un'altra scheda.
    pub(super) fn reset(&mut self) {
        *self = StreamWatch::default();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ms(n: u64) -> Duration {
        Duration::from_millis(n)
    }

    #[test]
    fn three_attempts_five_seconds_apart_then_silent_once() {
        let t0 = Instant::now();
        let mut w = StreamWatch::default();
        w.asked(t0);
        w.clock_message(t0 + ms(500));
        assert_eq!(w.due(t0 + ms(3500)), None);
        let mut actions = Vec::new();
        for at in (3550..=25_000).step_by(50) {
            let now = t0 + ms(at);
            if let Some(a) = w.due(now) {
                actions.push((at, a));
                if a == WatchAction::Ask {
                    w.asked(now);
                }
            }
        }
        assert_eq!(
            actions,
            vec![
                (3550, WatchAction::Ask),
                (8550, WatchAction::Ask),
                (13_550, WatchAction::Ask),
                (18_550, WatchAction::GiveUp),
            ]
        );
        assert!(w.silent());
        // Il primo messaggio chiude l'episodio, che era aperto.
        assert!(w.clock_message(t0 + ms(26_000)));
        assert!(!w.silent());
        assert!(!w.clock_message(t0 + ms(26_050)));
    }

    /// Dopo «non manda» un tentativo lento ogni `STREAM_SLOW_RETRY`, con lo
    /// stato che resta finché non torna un messaggio con l'orologio. Vista
    /// fallire con la sorveglianza muta per sempre dopo il terzo tentativo.
    #[test]
    fn after_giving_up_a_slow_attempt_every_30_s_until_the_streams_return() {
        let t0 = Instant::now();
        let mut w = StreamWatch::default();
        w.asked(t0);
        w.clock_message(t0 + ms(500));
        let mut actions = Vec::new();
        for at in (3550..=100_000).step_by(50) {
            let now = t0 + ms(at);
            if let Some(a) = w.due(now) {
                actions.push((at, a));
                if a == WatchAction::Ask {
                    w.asked(now);
                }
            }
        }
        assert_eq!(
            actions,
            vec![
                (3550, WatchAction::Ask),
                (8550, WatchAction::Ask),
                (13_550, WatchAction::Ask),
                (18_550, WatchAction::GiveUp),
                (48_550, WatchAction::Ask),
                (78_550, WatchAction::Ask),
            ]
        );
        assert!(w.silent());
        assert!(w.clock_message(t0 + ms(100_000)));
        assert!(!w.silent());
    }

    /// Una richiesta a cui non è mai arrivato niente (persa su UDP, o una
    /// scheda che accetta e non manda) si sorveglia dall'istante della
    /// richiesta. Vista fallire con la sorveglianza che partiva solo dal primo
    /// messaggio con l'orologio.
    #[test]
    fn a_request_never_answered_is_watched_from_when_it_was_asked() {
        let t0 = Instant::now();
        let mut w = StreamWatch::default();
        // Niente chiesto, niente da sorvegliare.
        assert_eq!(w.due(t0 + ms(30_000)), None);
        w.asked(t0 + ms(30_000));
        assert_eq!(w.due(t0 + ms(33_000)), None);
        assert_eq!(w.due(t0 + ms(33_001)), Some(WatchAction::Ask));
    }

    #[test]
    fn nothing_during_boot_and_its_end_asks() {
        let t0 = Instant::now();
        let mut w = StreamWatch::default();
        w.asked(t0);
        w.clock_message(t0 + ms(30_000));
        assert_eq!(w.heartbeat(MavState::MAV_STATE_STANDBY), BootEdge::None);
        // BOOT dopo un heartbeat che non lo era: episodio aperto, e niente
        // tentativi finché dura.
        assert_eq!(w.heartbeat(MavState::MAV_STATE_BOOT), BootEdge::None);
        assert_eq!(w.due(t0 + ms(60_000)), None);
        assert_eq!(w.heartbeat(MavState::MAV_STATE_STANDBY), BootEdge::BootEnd);
        w.asked(t0 + ms(60_000));
        assert_eq!(w.due(t0 + ms(63_000)), None);
        assert_eq!(w.due(t0 + ms(63_001)), Some(WatchAction::Ask));
        assert!(w.clock_message(t0 + ms(63_100)));
    }

    #[test]
    fn a_first_heartbeat_in_boot_opens_nothing() {
        let mut w = StreamWatch::default();
        assert_eq!(w.heartbeat(MavState::MAV_STATE_BOOT), BootEdge::None);
        assert_eq!(w.heartbeat(MavState::MAV_STATE_STANDBY), BootEdge::None);
        assert!(!w.clock_message(Instant::now()));
    }
}
