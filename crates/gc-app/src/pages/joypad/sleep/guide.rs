//! La logica della «Prova del sonno», senza disegno e senza orologio: chi la usa le passa
//! a ogni giro quello che vede del joypad (`Seen`) e l'istante, e manda la micro-vibrazione
//! quando `Guide::tick` lo chiede. Così le prove girano a tempo virtuale.
//!
//! La guida misura perché il Pro Controller in Bluetooth si spegne da fermo con l'app
//! aperta (`Docs/Joypad_Sicurezza.md`, «Prova del sonno»): è una misura, non il rimedio.
//! Fuori dal passo della micro-vibrazione non chiede nessuna vibrazione.

use std::time::{Duration, Instant};

use gc_core::pilot::runtime::PilotStatus;
use gc_core::pilot::safety::SafetyState;
use gc_core::pilot::PadBus;

use crate::pad_idle;

/// L'intensità della micro-vibrazione: il primo gradino non nullo di SDL (1 su 65 535).
/// Zero non manderebbe nulla, perché SDL non ripete una richiesta uguale alla precedente
/// (`SDL_RumbleJoystick` in `SDL_joystick.c` di SDL 3.4.20: «Just update the expiration»).
pub const MICRO: f32 = 1.0 / 65_535.0;
/// La durata della micro-vibrazione.
pub const MICRO_FOR: Duration = Duration::from_millis(10);
/// I periodi della micro-vibrazione da provare, in secondi. Mai sotto i 10 s: il traffico
/// fitto in Bluetooth è proprio quello che può far cadere il controller (`hid-nintendo.c` di
/// Linux: «Sending subcommands and/or rumble data at too high a rate can cause bluetooth
/// controller disconnections»).
pub const PERIODS: [u64; 3] = [15, 30, 60];
/// Il periodo più corto ammesso.
pub const MIN_PERIOD: Duration = Duration::from_secs(10);
/// Quanto dura al più una misura senza un tempo di riferimento.
pub const LIMIT: Duration = Duration::from_secs(40 * 60);
/// Quanto oltre il tempo della prova da fermo vanno le misure con la vibrazione e col cavo.
pub const MARGIN: Duration = Duration::from_secs(10 * 60);

/// Il passo della guida, nell'ordine.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Step {
    Connect,
    LightsBefore,
    Idle,
    LightsAfter,
    Return,
    Rumble,
    Cable,
    Summary,
}

impl Step {
    pub const ALL: [Step; 8] = [
        Step::Connect,
        Step::LightsBefore,
        Step::Idle,
        Step::LightsAfter,
        Step::Return,
        Step::Rumble,
        Step::Cable,
        Step::Summary,
    ];

    /// Il posto nell'ordine, da 0.
    pub fn index(self) -> usize {
        Step::ALL.iter().position(|s| *s == self).unwrap_or(0)
    }

    fn at(i: usize) -> Step {
        Step::ALL.get(i).copied().unwrap_or(Step::Summary)
    }

    /// Il passo misura il tempo da fermo da solo.
    fn timed(self) -> bool {
        matches!(self, Step::Idle | Step::Rumble | Step::Cable)
    }
}

/// Le quattro luci del giocatore, come le vede l'utente.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Lights {
    Steady,
    Scrolling,
    Off,
}

impl Lights {
    pub const ALL: [Lights; 3] = [Lights::Steady, Lights::Scrolling, Lights::Off];

    pub fn text(self) -> &'static str {
        match self {
            Lights::Steady => "Una luce fissa",
            Lights::Scrolling => "Le luci scorrono",
            Lights::Off => "Tutte spente",
        }
    }
}

/// L'esito di una misura da fermo.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Timed {
    /// Il joypad è sparito dopo questo tempo da fermo.
    Gone(Duration),
    /// Ancora collegato allo scadere del tempo.
    StillOn(Duration),
}

/// Il ritorno del joypad dopo lo spegnimento.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Back {
    /// È tornato con un pulsante, senza fare altro.
    Woke,
    /// Windows chiede di riassociarlo.
    Repair,
    /// Non torna.
    Never,
}

impl Back {
    pub fn text(self) -> &'static str {
        match self {
            Back::Woke => "È tornato da solo",
            Back::Repair => "Windows chiede di riassociarlo",
            Back::Never => "Non torna",
        }
    }
}

/// Una misura con la micro-vibrazione.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RumbleRun {
    pub period: Duration,
    pub timed: Timed,
    pub sent: u32,
    /// La risposta a «La senti in mano?»; `None` finché non risponde.
    pub felt: Option<bool>,
}

/// La risposta di un passo.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Answer {
    Skipped,
    Pad { name: String, bus: PadBus },
    Lights(Lights),
    Timed(Timed),
    Back(Back),
    Rumble(Vec<RumbleRun>),
}

/// Quello che la guida vede del joypad scelto in un giro.
#[derive(Debug, Clone, PartialEq)]
pub struct Seen {
    pub now: Instant,
    /// Il joypad scelto c'è e non è scollegato.
    pub present: bool,
    /// Quando il lettore l'ha visto sparire, se lo sa.
    pub gone_at: Option<Instant>,
    /// Un pulsante premuto o una levetta mossa.
    pub touched: bool,
    pub name: Option<String>,
    pub bus: Option<PadBus>,
    /// Perché la guida è ferma (scheda armata, joypad attivato); `None` se può andare.
    pub blocked: Option<&'static str>,
}

/// Perché la guida si ferma con la scheda armata.
pub const BLOCK_ARMED: &str = "la scheda è armata";
/// Perché la guida si ferma con il joypad attivato.
pub const BLOCK_ACTIVE: &str = "il joypad è attivato: disattivalo per fare la prova";

/// Quello che la guida vede nello stato del pilota.
pub fn seen(s: &PilotStatus, now: Instant) -> Seen {
    let snap = s.snapshot.as_ref();
    let pad = snap.and_then(|x| x.pad.as_ref());
    let present = pad_idle::present(s);
    let touched = present && snap.is_some_and(pad_idle::touched);
    let blocked = if s.armed == Some(true) {
        Some(BLOCK_ARMED)
    } else if !matches!(s.state, SafetyState::Off) {
        Some(BLOCK_ACTIVE)
    } else {
        None
    };
    Seen {
        now,
        present,
        gone_at: snap.and_then(|x| x.disconnected_at),
        touched,
        name: pad.map(|p| p.name.clone()),
        bus: pad.map(|p| p.bus),
        blocked,
    }
}

/// Una misura da fermo in corso.
#[derive(Debug, Clone, PartialEq)]
pub struct Watch {
    /// L'ultimo tocco, o l'inizio.
    pub since: Instant,
    pub limit: Duration,
    /// I tocchi che hanno fatto ripartire il cronometro.
    pub touches: u32,
    /// Periodo e prossima micro-vibrazione, solo nel passo della vibrazione.
    rumble: Option<(Duration, Instant)>,
    pub sent: u32,
}

impl Watch {
    fn new(now: Instant, limit: Duration, period: Option<Duration>) -> Watch {
        Watch {
            since: now,
            limit,
            touches: 0,
            rumble: period.map(|p| (p, now + p)),
            sent: 0,
        }
    }

    /// Il tempo da fermo fin qui.
    pub fn still(&self, now: Instant) -> Duration {
        now.saturating_duration_since(self.since)
    }

    pub fn period(&self) -> Option<Duration> {
        self.rumble.map(|(p, _)| p)
    }
}

/// La guida: il passo, le risposte, la misura in corso.
#[derive(Debug, Clone, PartialEq)]
pub struct Guide {
    step: Step,
    answers: [Option<Answer>; 7],
    watch: Option<Watch>,
    /// Il periodo scelto nel passo della vibrazione, prima che la misura parta.
    period: Option<Duration>,
    /// Il joypad è sparito durante il passo del ritorno (o lo era all'inizio).
    was_gone: bool,
    /// Il joypad è tornato dopo essere sparito, nel passo del ritorno.
    came_back: bool,
    /// Una misura interrotta perché la guida si è fermata.
    pub stopped: Option<&'static str>,
}

impl Default for Guide {
    fn default() -> Self {
        Self::new()
    }
}

impl Guide {
    pub fn new() -> Guide {
        Guide {
            step: Step::Connect,
            answers: Default::default(),
            watch: None,
            period: None,
            was_gone: false,
            came_back: false,
            stopped: None,
        }
    }

    pub fn step(&self) -> Step {
        self.step
    }

    pub fn answer(&self, step: Step) -> Option<&Answer> {
        self.answers.get(step.index()).and_then(Option::as_ref)
    }

    pub fn watch(&self) -> Option<&Watch> {
        self.watch.as_ref()
    }

    pub fn period(&self) -> Option<Duration> {
        self.period
    }

    pub fn came_back(&self) -> bool {
        self.came_back
    }

    /// Le misure con la vibrazione fatte fin qui.
    pub fn runs(&self) -> &[RumbleRun] {
        match self.answer(Step::Rumble) {
            Some(Answer::Rumble(r)) => r,
            _ => &[],
        }
    }

    /// Un giro: segue il joypad e dice se mandare ora la micro-vibrazione.
    pub fn tick(&mut self, s: &Seen) -> bool {
        if let Some(why) = s.blocked {
            if self.watch.take().is_some() {
                self.stopped = Some(why);
            }
            return false;
        }
        match self.step {
            Step::Connect => {
                if s.present {
                    if let Some(bus) = s.bus {
                        let name = s.name.clone().unwrap_or_default();
                        self.set(Answer::Pad { name, bus });
                    }
                }
                false
            }
            Step::Return => {
                if !s.present {
                    self.was_gone = true;
                } else if self.was_gone {
                    self.came_back = true;
                }
                false
            }
            step if step.timed() => self.follow(s),
            _ => false,
        }
    }

    /// La misura da fermo dei passi a tempo.
    fn follow(&mut self, s: &Seen) -> bool {
        if self.answer(self.step).is_some() && self.step != Step::Rumble {
            return false;
        }
        let Some(w) = self.watch.as_mut() else {
            if self.ready(s) {
                let limit = self.limit();
                let period = if self.step == Step::Rumble {
                    match self.period {
                        Some(p) => Some(p),
                        None => return false,
                    }
                } else {
                    None
                };
                self.watch = Some(Watch::new(s.now, limit, period));
                self.stopped = None;
            }
            return false;
        };
        if !s.present {
            let at = s.gone_at.unwrap_or(s.now).max(w.since);
            let timed = Timed::Gone(at - w.since);
            self.finish(timed);
            return false;
        }
        if s.touched {
            w.since = s.now;
            w.touches += 1;
            if let Some((p, next)) = w.rumble.as_mut() {
                *next = s.now + *p;
            }
            return false;
        }
        if w.still(s.now) >= w.limit {
            let timed = Timed::StillOn(w.limit);
            self.finish(timed);
            return false;
        }
        match w.rumble.as_mut() {
            Some((p, next)) if s.now >= *next => {
                *next = s.now + *p;
                w.sent += 1;
                true
            }
            _ => false,
        }
    }

    /// Il joypad è pronto per la misura del passo: c'è e, per il cavo, è via cavo.
    fn ready(&self, s: &Seen) -> bool {
        s.present && !s.touched && (self.step != Step::Cable || s.bus == Some(PadBus::Wired))
    }

    /// Il limite della misura: il tempo della prova da fermo più il margine, o `LIMIT`.
    pub fn limit(&self) -> Duration {
        match (self.step, self.answer(Step::Idle)) {
            (Step::Idle, _) => LIMIT,
            (_, Some(Answer::Timed(Timed::Gone(d)))) => *d + MARGIN,
            _ => LIMIT,
        }
    }

    fn finish(&mut self, timed: Timed) {
        let Some(w) = self.watch.take() else {
            return;
        };
        if self.step == Step::Rumble {
            let run = RumbleRun {
                period: w.period().unwrap_or(MIN_PERIOD),
                timed,
                sent: w.sent,
                felt: None,
            };
            let mut runs = self.runs().to_vec();
            runs.push(run);
            self.set(Answer::Rumble(runs));
            self.period = None;
        } else {
            self.set(Answer::Timed(timed));
        }
    }

    fn set(&mut self, a: Answer) {
        if let Some(slot) = self.answers.get_mut(self.step.index()) {
            *slot = Some(a);
        }
    }

    /// Le risposte date dall'utente.
    pub fn lights(&mut self, l: Lights) {
        if matches!(self.step, Step::LightsBefore | Step::LightsAfter) {
            self.set(Answer::Lights(l));
        }
    }

    /// Il ritorno: «È tornato da solo» vale solo se la guida l'ha visto tornare.
    pub fn back(&mut self, b: Back) {
        if self.step == Step::Return && (b != Back::Woke || self.came_back) {
            self.set(Answer::Back(b));
        }
    }

    /// Il periodo della prossima misura con la vibrazione; mai sotto `MIN_PERIOD`.
    pub fn choose_period(&mut self, secs: u64) {
        if self.step == Step::Rumble && self.watch.is_none() && self.unanswered_felt().is_none() {
            self.period = Some(Duration::from_secs(secs).max(MIN_PERIOD));
        }
    }

    /// L'ultima misura con la vibrazione che aspetta «La senti in mano?».
    pub fn unanswered_felt(&self) -> Option<&RumbleRun> {
        self.runs().last().filter(|r| r.felt.is_none())
    }

    pub fn felt(&mut self, yes: bool) {
        if self.step != Step::Rumble {
            return;
        }
        let mut runs = self.runs().to_vec();
        if let Some(last) = runs.last_mut().filter(|r| r.felt.is_none()) {
            last.felt = Some(yes);
            self.set(Answer::Rumble(runs));
        }
    }

    /// Butta via la misura del passo per rifarla.
    pub fn redo(&mut self) {
        if matches!(self.step, Step::Idle | Step::Cable) {
            if let Some(slot) = self.answers.get_mut(self.step.index()) {
                *slot = None;
            }
        }
        self.watch = None;
        self.stopped = None;
    }

    /// «Avanti» si può: il passo ha la sua risposta, e la vibrazione ha la domanda chiusa.
    pub fn can_next(&self) -> bool {
        match self.step {
            Step::Summary => false,
            Step::Rumble => !self.runs().is_empty() && self.unanswered_felt().is_none(),
            s => self.answer(s).is_some(),
        }
    }

    pub fn next(&mut self) {
        if self.can_next() {
            self.go(self.step.index() + 1);
        }
    }

    pub fn back_step(&mut self) {
        if let Some(i) = self.step.index().checked_sub(1) {
            self.go(i);
        }
    }

    /// «Salta questa prova»: il passo risulta saltato.
    pub fn skip(&mut self) {
        if self.step != Step::Summary {
            self.set(Answer::Skipped);
            self.go(self.step.index() + 1);
        }
    }

    pub fn restart(&mut self) {
        *self = Guide::new();
    }

    fn go(&mut self, i: usize) {
        self.step = Step::at(i);
        self.watch = None;
        self.period = None;
        self.stopped = None;
        self.was_gone = false;
        self.came_back = false;
    }

    /// Una misura sta andando: la pagina la segue anche nascosta.
    pub fn measuring(&self) -> bool {
        self.watch.is_some()
    }
}

/// Una durata come «12 min 40 s».
pub fn duration_text(d: Duration) -> String {
    let s = d.as_secs();
    match (s / 60, s % 60) {
        (0, s) => format!("{s} s"),
        (m, 0) => format!("{m} min"),
        (m, s) => format!("{m} min {s} s"),
    }
}

pub fn timed_text(t: Timed) -> String {
    match t {
        Timed::Gone(d) => format!("si è spento dopo {} da fermo", duration_text(d)),
        Timed::StillOn(d) => format!("ancora collegato dopo {}", duration_text(d)),
    }
}

pub fn bus_text(b: PadBus) -> &'static str {
    match b {
        PadBus::Wireless => "Bluetooth",
        PadBus::Wired => "cavo",
        PadBus::Unknown => "collegamento non noto",
    }
}

/// Il nome di ogni passo nel riepilogo.
pub fn step_name(s: Step) -> &'static str {
    match s {
        Step::Connect => "Joypad",
        Step::LightsBefore => "Luci prima",
        Step::Idle => "Da fermo",
        Step::LightsAfter => "Luci dopo",
        Step::Return => "Ritorno",
        Step::Rumble => "Micro-vibrazione",
        Step::Cable => "Cavo USB",
        Step::Summary => "Riepilogo",
    }
}

/// La riga del riepilogo di un passo.
pub fn answer_text(a: Option<&Answer>) -> String {
    match a {
        None => "—".into(),
        Some(Answer::Skipped) => "saltata".into(),
        Some(Answer::Pad { name, bus }) => {
            let name = if name.is_empty() { "—" } else { name };
            format!("{name}, {}", bus_text(*bus))
        }
        Some(Answer::Lights(l)) => l.text().into(),
        Some(Answer::Timed(t)) => timed_text(*t),
        Some(Answer::Back(b)) => b.text().into(),
        Some(Answer::Rumble(runs)) => runs
            .iter()
            .map(|r| {
                let felt = match r.felt {
                    Some(true) => "si sente",
                    Some(false) => "non si sente",
                    None => "sensazione —",
                };
                format!(
                    "ogni {}: {}, {} mandate, {felt}",
                    duration_text(r.period),
                    timed_text(r.timed),
                    r.sent
                )
            })
            .collect::<Vec<_>>()
            .join("; "),
    }
}

/// Il riepilogo in testo, per gli appunti e per il file.
pub fn report(g: &Guide, date: &str) -> String {
    let mut out = format!("G-Controller, prova del sonno del joypad, {date}\n");
    for s in Step::ALL.iter().filter(|s| **s != Step::Summary) {
        out.push_str(&format!(
            "{}: {}\n",
            step_name(*s),
            answer_text(g.answer(*s))
        ));
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn at(t0: Instant, secs: u64) -> Instant {
        t0 + Duration::from_secs(secs)
    }

    fn pad(now: Instant) -> Seen {
        Seen {
            now,
            present: true,
            gone_at: None,
            touched: false,
            name: Some("Pro Controller".into()),
            bus: Some(PadBus::Wireless),
            blocked: None,
        }
    }

    fn gone(now: Instant) -> Seen {
        Seen {
            present: false,
            gone_at: Some(now),
            ..pad(now)
        }
    }

    /// La guida al passo `step`, con le risposte di prima saltate.
    fn guide_at(step: Step) -> Guide {
        let mut g = Guide::new();
        while g.step() != step {
            g.skip();
        }
        g
    }

    #[test]
    fn the_pad_step_reads_name_and_bus_by_itself() {
        let t0 = Instant::now();
        let mut g = Guide::new();
        assert!(!g.can_next());
        g.tick(&gone(t0));
        assert!(!g.can_next());
        g.tick(&pad(t0));
        assert_eq!(
            g.answer(Step::Connect),
            Some(&Answer::Pad {
                name: "Pro Controller".into(),
                bus: PadBus::Wireless
            })
        );
        g.next();
        assert_eq!(g.step(), Step::LightsBefore);
    }

    #[test]
    fn the_lights_need_an_answer() {
        let mut g = guide_at(Step::LightsBefore);
        g.next();
        assert_eq!(g.step(), Step::LightsBefore);
        g.lights(Lights::Steady);
        g.next();
        assert_eq!(g.step(), Step::Idle);
    }

    #[test]
    fn the_idle_clock_restarts_on_touch_and_stops_when_the_pad_goes() {
        let t0 = Instant::now();
        let mut g = guide_at(Step::Idle);
        g.tick(&pad(t0));
        assert!(g.measuring());
        g.tick(&pad(at(t0, 60)));
        g.tick(&Seen {
            touched: true,
            ..pad(at(t0, 100))
        });
        assert_eq!(g.watch().map(|w| w.touches), Some(1));
        g.tick(&gone(at(t0, 100 + 760)));
        assert_eq!(
            g.answer(Step::Idle),
            Some(&Answer::Timed(Timed::Gone(Duration::from_secs(760))))
        );
        assert!(!g.measuring());
        assert!(g.can_next());
    }

    #[test]
    fn the_idle_clock_gives_up_at_the_limit() {
        let t0 = Instant::now();
        let mut g = guide_at(Step::Idle);
        g.tick(&pad(t0));
        g.tick(&pad(t0 + LIMIT));
        assert_eq!(
            g.answer(Step::Idle),
            Some(&Answer::Timed(Timed::StillOn(LIMIT)))
        );
    }

    #[test]
    fn the_idle_clock_never_rumbles() {
        let t0 = Instant::now();
        let mut g = guide_at(Step::Idle);
        for s in 0..2000 {
            assert!(!g.tick(&pad(at(t0, s))));
        }
    }

    #[test]
    fn an_armed_board_or_an_active_pad_stops_the_measure() {
        let t0 = Instant::now();
        let mut g = guide_at(Step::Rumble);
        g.choose_period(15);
        g.tick(&pad(t0));
        assert!(g.measuring());
        let armed = Seen {
            blocked: Some(BLOCK_ARMED),
            ..pad(at(t0, 15))
        };
        assert!(!g.tick(&armed));
        assert!(!g.measuring());
        assert_eq!(g.stopped, Some(BLOCK_ARMED));
        assert!(g.runs().is_empty());
        // Ferma, non riparte e non vibra finché è bloccata.
        assert!(!g.tick(&armed));
        assert!(!g.measuring());
    }

    #[test]
    fn the_micro_rumble_goes_only_at_its_period_and_counts() {
        let t0 = Instant::now();
        let mut g = guide_at(Step::Rumble);
        // Senza periodo non parte niente.
        assert!(!g.tick(&pad(t0)));
        assert!(!g.measuring());
        g.choose_period(30);
        assert!(!g.tick(&pad(t0)));
        let mut when = Vec::new();
        for s in 1..=95 {
            if g.tick(&pad(at(t0, s))) {
                when.push(s);
            }
        }
        assert_eq!(when, vec![30, 60, 90]);
        assert_eq!(g.watch().map(|w| w.sent), Some(3));
    }

    #[test]
    fn the_period_never_goes_below_ten_seconds() {
        let mut g = guide_at(Step::Rumble);
        g.choose_period(1);
        assert_eq!(g.period(), Some(MIN_PERIOD));
    }

    #[test]
    fn the_micro_rumble_is_never_zero() {
        // Il primo gradino di SDL: 1 su 65 535 (convert::rumble_strength).
        assert_eq!((MICRO * f32::from(u16::MAX)).round(), 1.0);
        assert!(PERIODS
            .iter()
            .all(|p| Duration::from_secs(*p) >= MIN_PERIOD));
    }

    #[test]
    fn a_rumble_run_ends_with_the_felt_question() {
        let t0 = Instant::now();
        let mut g = guide_at(Step::Idle);
        g.tick(&pad(t0));
        g.tick(&gone(at(t0, 300)));
        g.next();
        g.skip();
        g.skip();
        assert_eq!(g.step(), Step::Rumble);
        g.choose_period(15);
        g.tick(&pad(at(t0, 400)));
        g.tick(&gone(at(t0, 400 + 500)));
        assert_eq!(
            g.unanswered_felt().map(|r| r.timed),
            Some(Timed::Gone(Duration::from_secs(500)))
        );
        assert!(!g.can_next());
        // Prima la risposta, poi un altro periodo.
        g.choose_period(30);
        assert_eq!(g.period(), None);
        g.felt(false);
        assert!(g.can_next());
        g.choose_period(30);
        assert_eq!(g.period(), Some(Duration::from_secs(30)));
    }

    #[test]
    fn the_limit_follows_the_idle_time() {
        let t0 = Instant::now();
        let mut g = guide_at(Step::Idle);
        g.tick(&pad(t0));
        g.tick(&gone(at(t0, 600)));
        g.next();
        while g.step() != Step::Cable {
            g.skip();
        }
        assert_eq!(g.limit(), Duration::from_secs(600) + MARGIN);
        assert_eq!(guide_at(Step::Cable).limit(), LIMIT);
    }

    #[test]
    fn the_cable_measure_waits_for_the_cable() {
        let t0 = Instant::now();
        let mut g = guide_at(Step::Cable);
        g.tick(&pad(t0));
        assert!(!g.measuring());
        let wired = Seen {
            bus: Some(PadBus::Wired),
            ..pad(at(t0, 5))
        };
        g.tick(&wired);
        assert!(g.measuring());
    }

    #[test]
    fn woke_needs_a_seen_return() {
        let t0 = Instant::now();
        let mut g = guide_at(Step::Return);
        g.tick(&pad(t0));
        g.back(Back::Woke);
        assert_eq!(g.answer(Step::Return), None);
        g.tick(&gone(at(t0, 1)));
        g.tick(&pad(at(t0, 2)));
        assert!(g.came_back());
        g.back(Back::Woke);
        assert_eq!(g.answer(Step::Return), Some(&Answer::Back(Back::Woke)));
        g.back(Back::Repair);
        assert_eq!(g.answer(Step::Return), Some(&Answer::Back(Back::Repair)));
    }

    #[test]
    fn leaving_a_step_stops_its_measure() {
        let t0 = Instant::now();
        let mut g = guide_at(Step::Idle);
        g.tick(&pad(t0));
        assert!(g.measuring());
        g.back_step();
        assert!(!g.measuring());
    }

    #[test]
    fn the_report_names_every_test_and_the_skipped_ones() {
        let t0 = Instant::now();
        let mut g = Guide::new();
        g.tick(&pad(t0));
        g.next();
        g.skip();
        g.tick(&pad(t0));
        g.tick(&gone(at(t0, 760)));
        let text = report(&g, "2026-12-08");
        assert!(text.contains("Joypad: Pro Controller, Bluetooth"), "{text}");
        assert!(text.contains("Luci prima: saltata"), "{text}");
        assert!(
            text.contains("Da fermo: si è spento dopo 12 min 40 s da fermo"),
            "{text}"
        );
        assert!(text.contains("Cavo USB: —"), "{text}");
    }

    #[test]
    fn durations_read_as_minutes_and_seconds() {
        assert_eq!(duration_text(Duration::from_secs(45)), "45 s");
        assert_eq!(duration_text(Duration::from_secs(120)), "2 min");
        assert_eq!(duration_text(Duration::from_secs(760)), "12 min 40 s");
    }
}
