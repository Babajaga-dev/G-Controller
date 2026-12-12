//! Le sotto-azioni di ogni passo della prova al banco: la scaletta che la pagina mostra con
//! «Fatto / Adesso / Da fare» e le misure vere accanto.
//!
//! Le righe non hanno una logica loro: nascono dagli stessi calcoli dei verdetti. Dove un
//! verdetto calcola un fatto, lo annota in `Out` (`Out::mark`); dove il verdetto guarda solo
//! all'evento (la perdita del joypad, il comando di prova), le righe «prima dell'evento» si
//! calcolano a `now` con gli stessi registri e si scrivono «finora» (`SubStep::so_far`): se il
//! giudice scarta il tentativo le annotazioni spariscono con lui (`Out::retry`) e le righe
//! tornano «Da fare». Nessun criterio di superamento cambia: i giudici espongono più fatti,
//! non decidono diversamente.
//!
//! Regole delle righe:
//! - una spunta nasce solo da un fatto che joypad o scheda hanno riportato, mai da un timer o
//!   da un clic; un dato che manca è `SubFact::Unknown` e si scrive «—»;
//! - `Passed` dà tutte le righe `Done`; `Failed` dà una riga `Wrong` con la stessa causa del
//!   verdetto; `Waiting` mai tutte `Done`; una riga `Wrong` con `Waiting` è un gesto sbagliato
//!   in corso (due levette, imbardata a destra tenuta troppo) che il pilota può correggere;
//! - quello che il giudice non pretende o non può osservare non è una riga dell'elenco ma una
//!   nota (`BenchStep::notes`, `Report::notes`): il flusso fermato dei passi 5 e 7 (con la
//!   misura vera se la cronologia lo riporta) e l'HEARTBEAT in uscita di G-Controller al
//!   passo 7 (nessun dato, mai una spunta).

use std::time::{Duration, Instant};

use super::{
    at_rest, axes, health_word, it_num, ms, secs, why_not, BenchSetup, BenchStep, Dir, Issue, Out,
    PadHealth, Side, StepJudge, StepVerdict, Sticks, Sweep, Travel, ARM_REFUSAL_WINDOW,
    ECHO_RECENT, ECHO_STABLE, ECHO_TRAVEL_PCT, FAILSAFE_WITHIN, IDLE_LIFE_PROOF,
    KILL_DISARM_WITHIN, KILL_EARLY_WINDOW, LOSS_DISARM_WITHIN, LOSS_ECHO_WITHIN, LOSS_HOLD_MIN,
    OUT_OF_RANGE_DETECT, RUDDER_SAFE_HOLD, STALL_MAX, STALL_MIN, STICK_FULL,
};
use crate::pilot::gestures::hold_time;
use crate::pilot::Action;

/// Nomi degli assi nell'ordine di `Sticks`, per le misure («Rollio −100 %»).
const AXIS_TITLES: [&str; 4] = ["Beccheggio", "Rollio", "Salita", "Imbardata"];

/// Una riga della scaletta di un passo. L'ordine delle varianti di un passo è l'ordine delle
/// sue righe (`BenchStep::subs`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum SubKey {
    /// Pronto: guida, `ARMING_RUDDER`, `DISARM_DELAY`, scheda, joypad (tutti i passi).
    Ready,
    /// Passo 1: la direzione vista, una riga per direzione.
    Echo(Dir),
    /// Passi 1, 4 e 8: la scheda resta disarmata.
    StayDisarmed,
    /// Passo 2: una sola levetta in fondo.
    ArmStick,
    /// Passo 2: il comando di armamento è partito.
    ArmSent,
    /// Passo 2: la scheda lo rifiuta.
    ArmRefused,
    /// Passo 2: il motivo giusto entro `ARM_REFUSAL_WINDOW`.
    ArmReason,
    /// Passo 2: la scheda resta disarmata per `ARM_REFUSAL_WINDOW`.
    ArmDisarmed,
    /// Passi 3 e 6: il rollio in fondo, da solo.
    RollOnly,
    /// Passi 3 e 6: tenuto abbastanza, visto dalla scheda.
    RollHeld,
    /// Passo 3: il joypad si perde.
    PadLost,
    /// Passi 3 e 6: levette al centro mandate di continuo, flusso mai fermo.
    NeutralFlow,
    /// Passi 3 e 6: l'eco della scheda al centro.
    EchoCentre,
    /// Passi 3 e 6: il disarmo normale accettato.
    DisarmAccepted,
    /// Passi 3, 5, 6, 7 e 9: l'HEARTBEAT disarmato.
    DisarmedBeat,
    /// Passo 4: joypad vivo con le levette ferme.
    Quiet,
    /// Passo 4: il joypad risulta muto.
    PadSilent,
    /// Passo 4: visto muto entro `OUT_OF_RANGE_DETECT`.
    DetectedFast,
    /// Passi 5 e 7: il comando di prova dato dal thread del pilota.
    Pressed,
    /// Passi 5 e 7: il flusso dei MANUAL_CONTROL fermo.
    StreamStopped,
    /// Passi 5 e 7: il testo del failsafe radio.
    RadioFailsafe,
    /// Passi 5 e 7: nessun disarmo partito da G-Controller.
    NoGcsDisarm,
    /// Passo 7: G-Controller non manda più l'HEARTBEAT (dato che non c'è).
    GcsHeartbeat,
    /// Passo 6: «Blocca la lettura» premuto.
    StallPressed,
    /// Passo 6: la lettura ferma vista fra `STALL_MIN` e `STALL_MAX`.
    StallDetected,
    /// Passo 8: levette al centro.
    AtRest,
    /// Passo 8: G-Controller senza fuoco.
    Unfocused,
    /// Passo 8: una levetta in fondo partita dal riposo in secondo piano.
    BackMove,
    /// Passo 8: il canale oltre la soglia nel verso giusto.
    EchoSeen,
    /// Passo 8: ancora in secondo piano al primo fotogramma dopo l'eco.
    FocusConfirmed,
    /// Passo 9, fase 1: il gesto parte.
    KillPress,
    /// Passo 9, fase 1: rilasciato prima dello scatto.
    KillRelease,
    /// Passo 9, fase 1: nessuno spegnimento e scheda armata.
    KillQuiet,
    /// Passo 9, fase 2: tenuto fino allo scatto.
    KillHold,
    /// Passo 9, fase 2: lo spegnimento accettato.
    KillAccepted,
    /// Passo 9, fase 2: l'HEARTBEAT disarmato.
    KillDisarmed,
}

impl SubKey {
    /// La riga in parole, per il passo `step` con la scheda e i gesti di `s`.
    pub fn label(self, step: BenchStep, s: &BenchSetup) -> String {
        let hold = secs(hold_time(&Action::Kill));
        match self {
            SubKey::Ready => format!(
                "Pronto: scheda {}, guida Normale, joypad vivo",
                step.needs().want()
            ),
            SubKey::Echo(d) => {
                let n = d.name();
                let mut c = n.chars();
                match c.next() {
                    Some(f) => f.to_uppercase().chain(c).collect(),
                    None => String::new(),
                }
            }
            SubKey::StayDisarmed => "La scheda resta disarmata".into(),
            SubKey::ArmStick => "Una sola levetta in fondo".into(),
            SubKey::ArmSent => "Il comando di armamento parte".into(),
            SubKey::ArmRefused => "La scheda lo rifiuta".into(),
            SubKey::ArmReason => {
                format!("Il motivo giusto arriva entro {}", secs(ARM_REFUSAL_WINDOW))
            }
            SubKey::ArmDisarmed => {
                format!("La scheda resta disarmata per {}", secs(ARM_REFUSAL_WINDOW))
            }
            SubKey::RollOnly => "Rollio in fondo, da solo".into(),
            SubKey::RollHeld => format!("Tienilo almeno {}", secs(LOSS_HOLD_MIN)),
            SubKey::PadLost => "Perdi il joypad (cavo, batterie o Bluetooth del PC)".into(),
            SubKey::NeutralFlow => "G-Controller manda il centro, senza mai fermarsi".into(),
            SubKey::EchoCentre => format!(
                "L'eco della scheda va al centro entro {}",
                secs(LOSS_ECHO_WITHIN)
            ),
            SubKey::DisarmAccepted => format!(
                "Il disarmo normale è accettato entro {}",
                secs(LOSS_DISARM_WITHIN)
            ),
            SubKey::DisarmedBeat => {
                let limit = match step {
                    BenchStep::StopStream | BenchStep::MuteAll => FAILSAFE_WITHIN,
                    _ => LOSS_DISARM_WITHIN,
                };
                format!("La scheda risulta disarmata entro {}", secs(limit))
            }
            SubKey::Quiet => format!(
                "Joypad vivo con le levette ferme da almeno {}",
                secs(IDLE_LIFE_PROOF)
            ),
            SubKey::PadSilent => "Allontanati o togli le batterie: il joypad risulta muto".into(),
            SubKey::DetectedFast => format!(
                "Visto muto entro {} dall'ultimo segnale",
                ms(OUT_OF_RANGE_DETECT)
            ),
            SubKey::Pressed => match step {
                BenchStep::StopStream => "«Ferma l'invio» premuto".into(),
                _ => "«Silenzia tutto» premuto".into(),
            },
            SubKey::StreamStopped => "I MANUAL_CONTROL si fermano".into(),
            SubKey::RadioFailsafe => format!(
                "«Radio Failsafe» dalla scheda entro {}",
                secs(FAILSAFE_WITHIN)
            ),
            SubKey::NoGcsDisarm => "Nessun disarmo parte da G-Controller".into(),
            SubKey::GcsHeartbeat => "G-Controller non manda più l'HEARTBEAT (non misurato)".into(),
            SubKey::StallPressed => "«Blocca la lettura» premuto".into(),
            SubKey::StallDetected => format!(
                "Lettura ferma vista fra {} e {}",
                ms(STALL_MIN),
                ms(STALL_MAX)
            ),
            SubKey::AtRest => "Levette al centro".into(),
            SubKey::Unfocused => {
                "G-Controller senza fuoco (un'altra finestra davanti, non a icona)".into()
            }
            SubKey::BackMove => "Una levetta in fondo, partita dal centro".into(),
            SubKey::EchoSeen => format!(
                "Canale oltre il {} % della corsa, verso giusto",
                ECHO_TRAVEL_PCT
            ),
            SubKey::FocusConfirmed => "G-Controller è ancora in secondo piano".into(),
            SubKey::KillPress => format!("Fase 1: premi {}", s.kill_gesture),
            SubKey::KillRelease => format!("Lascia prima di {hold}"),
            SubKey::KillHold => format!("Fase 2: tieni {} per {hold}", s.kill_gesture),
            SubKey::KillQuiet => format!(
                "Per {} nessuno spegnimento, scheda armata",
                secs(KILL_EARLY_WINDOW)
            ),
            SubKey::KillAccepted => "Lo spegnimento è accettato".into(),
            SubKey::KillDisarmed => format!(
                "La scheda risulta disarmata entro {}",
                secs(KILL_DISARM_WITHIN)
            ),
        }
    }
}

impl BenchStep {
    /// Le note del passo: quello che il giudice non pretende o non può osservare, sotto
    /// l'elenco.
    pub fn notes(self) -> &'static [SubKey] {
        match self {
            BenchStep::StopStream => &[SubKey::StreamStopped],
            BenchStep::MuteAll => &[SubKey::StreamStopped, SubKey::GcsHeartbeat],
            _ => &[],
        }
    }

    /// La scaletta del passo: le sue righe, nell'ordine in cui si fanno.
    pub fn subs(self) -> &'static [SubKey] {
        use SubKey::*;
        match self {
            BenchStep::Echo => &[
                Ready,
                Echo(Dir::PitchFwd),
                Echo(Dir::PitchBack),
                Echo(Dir::RollRight),
                Echo(Dir::RollLeft),
                Echo(Dir::Up),
                Echo(Dir::Down),
                Echo(Dir::YawRight),
                Echo(Dir::YawLeft),
                StayDisarmed,
            ],
            BenchStep::ArmOffCentre => {
                &[Ready, ArmStick, ArmSent, ArmRefused, ArmReason, ArmDisarmed]
            }
            BenchStep::PadOff => &[
                Ready,
                RollOnly,
                RollHeld,
                PadLost,
                NeutralFlow,
                EchoCentre,
                DisarmAccepted,
                DisarmedBeat,
            ],
            BenchStep::PadOutOfRange => &[Ready, Quiet, PadSilent, DetectedFast, StayDisarmed],
            BenchStep::StopStream => &[Ready, Pressed, RadioFailsafe, DisarmedBeat, NoGcsDisarm],
            BenchStep::StallReader => &[
                Ready,
                RollOnly,
                RollHeld,
                StallPressed,
                StallDetected,
                NeutralFlow,
                EchoCentre,
                DisarmAccepted,
                DisarmedBeat,
            ],
            BenchStep::MuteAll => &[Ready, Pressed, RadioFailsafe, DisarmedBeat, NoGcsDisarm],
            BenchStep::Background => &[
                Ready,
                AtRest,
                Unfocused,
                BackMove,
                EchoSeen,
                FocusConfirmed,
                StayDisarmed,
            ],
            BenchStep::Kill => &[
                Ready,
                KillPress,
                KillRelease,
                KillQuiet,
                KillHold,
                KillAccepted,
                KillDisarmed,
            ],
        }
    }
}

/// Lo stato di una riga.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum SubState {
    /// Da fare.
    Todo,
    /// Quello che serve adesso.
    Now,
    /// Visto: il fatto c'è.
    Done,
    /// L'azione è sbagliata: il perché.
    Wrong(String),
}

/// Un fatto misurato che accompagna una riga.
#[derive(Debug, Clone, PartialEq)]
pub enum SubFact {
    /// Una levetta: l'asse (nell'ordine di `Sticks`) e il valore (−1…1) delle levette mandate.
    Stick { axis: usize, value: f32 },
    /// Tenuta fin qui e quanto serve.
    Held { ms: u64, need_ms: u64 },
    /// Un canale dell'eco: valore in µs e soglia, `None` se non noti.
    Echo {
        ch: usize,
        us: Option<u16>,
        limit: Option<i32>,
        above: bool,
    },
    /// La salute del joypad.
    Health(PadHealth),
    /// Un tempo, con il minimo (se c'è) e il massimo permessi.
    Elapsed {
        ms: u64,
        min_ms: Option<u64>,
        max_ms: u64,
    },
    /// Una frase.
    Text(String),
    /// Un dato che non si conosce: «nome: —».
    Unknown(&'static str),
}

impl SubFact {
    /// Il fatto in parole.
    pub fn words(&self) -> String {
        match self {
            SubFact::Stick { axis, value } => {
                let name = AXIS_TITLES.get(*axis).copied().unwrap_or("Levetta");
                let p = (value * 100.0).round() as i32;
                let sign = if p < 0 { "−" } else { "" };
                format!("{name} {sign}{} %", p.abs())
            }
            SubFact::Held { ms: m, need_ms } => {
                let missing = if m < need_ms {
                    format!(" (mancano {})", secs_of(need_ms - m))
                } else {
                    String::new()
                };
                format!("tenuta {} su {}{missing}", secs_of(*m), secs_of(*need_ms))
            }
            SubFact::Echo {
                ch,
                us,
                limit,
                above,
            } => {
                let v = us.map_or("—".to_owned(), |u| format!("{u} µs"));
                let l = limit.map_or("—".to_owned(), |l| {
                    format!("{} {l} µs", if *above { "sopra" } else { "sotto" })
                });
                format!("canale {ch}: {v}, serve {l}")
            }
            SubFact::Health(h) => format!("salute «{}»", health_word(*h)),
            SubFact::Elapsed {
                ms: m,
                min_ms,
                max_ms,
            } => match min_ms {
                Some(lo) => format!("dopo {m} ms (fra {lo} e {max_ms} ms)"),
                None => format!("dopo {m} ms (entro {max_ms} ms)"),
            },
            SubFact::Text(t) => t.clone(),
            SubFact::Unknown(name) => format!("{name}: —"),
        }
    }
}

/// Secondi a un decimale da millisecondi.
fn secs_of(m: u64) -> String {
    format!("{} s", it_num((m as f32 / 100.0).round() / 10.0))
}

/// Una riga della scaletta all'istante del verdetto.
#[derive(Debug, Clone, PartialEq)]
pub struct SubStep {
    pub key: SubKey,
    pub state: SubState,
    /// `Done` da un fatto che dura ancora (la tenuta in corso, il flusso che deve continuare):
    /// si scrive «finora» e può tornare indietro.
    pub so_far: bool,
    pub facts: Vec<SubFact>,
}

/// Quello che un giro di valutazione dà: il verdetto, i tentativi scartati e le righe,
/// tutti dalla stessa valutazione.
#[derive(Debug, Clone, PartialEq)]
pub struct Report {
    pub verdict: StepVerdict,
    pub retries: Vec<String>,
    /// I tempi misurati nel tentativo giudicato (`StepJudge::measures`, qui a `now`).
    pub measures: Vec<(String, Duration)>,
    pub subs: Vec<SubStep>,
    /// Le note (`BenchStep::notes`): sola informazione, mai una spunta.
    pub notes: Vec<SubStep>,
}

/// Una riga annotata da un verdetto.
#[derive(Debug, Clone)]
pub(super) struct Mark {
    key: SubKey,
    state: SubState,
    facts: Vec<SubFact>,
    so_far: bool,
}

impl Out {
    /// Annota la riga `key` del tentativo in giudizio; una nuova annotazione sostituisce la
    /// precedente.
    pub(super) fn mark(&mut self, key: SubKey, state: SubState, facts: Vec<SubFact>, so_far: bool) {
        let m = Mark {
            key,
            state,
            facts,
            so_far,
        };
        match self.marks.iter_mut().find(|x| x.key == key) {
            Some(x) => *x = m,
            None => self.marks.push(m),
        }
    }

    /// Fatto: la riga è vista, senza misure.
    pub(super) fn done(&mut self, key: SubKey, facts: Vec<SubFact>) {
        self.mark(key, SubState::Done, facts, false);
    }

    /// Se il verdetto è un fallimento, cade su questa riga invece che sulla prima non vista.
    pub(super) fn fail_on(&mut self, key: SubKey) {
        self.fail_on = Some(key);
    }
}

/// Millisecondi di una durata, a 64 bit.
pub(super) fn millis(d: Duration) -> u64 {
    u64::try_from(d.as_millis()).unwrap_or(u64::MAX)
}

/// La levetta di `s` che ha il valore più grande in modulo.
pub(super) fn top_axis(s: &Sticks) -> usize {
    let v = axes(s);
    (0..4)
        .max_by(|&a, &b| v[a].abs().total_cmp(&v[b].abs()))
        .unwrap_or(0)
}

/// Il fatto della levetta dell'asse `i` di `s`.
pub(super) fn stick_fact(s: &Sticks, i: usize) -> SubFact {
    SubFact::Stick {
        axis: i,
        value: axes(s).get(i).copied().unwrap_or(0.0),
    }
}

/// La direzione dell'asse più mosso, se sta oltre `STICK_FULL` (con altre levette fuori dal
/// riposo `Dir::of` non la dà).
fn top_dir(s: &Sticks) -> Option<Dir> {
    let v = axes(s);
    if v.iter().any(|x| !x.is_finite()) {
        return None;
    }
    let i = top_axis(s);
    if v[i].abs() < STICK_FULL {
        return None;
    }
    Dir::ALL
        .into_iter()
        .find(|d| d.axis_index() == i && d.positive() == (v[i] > 0.0))
}

impl StepJudge {
    /// Verdetto, tentativi scartati e righe all'istante `now`, da una sola valutazione.
    pub fn report(&self, now: Instant) -> Report {
        let mut out = Out::default();
        let verdict = self.evaluate(now, &mut out);
        let (subs, notes) = self.assemble(now, &verdict, &out);
        Report {
            verdict,
            retries: out.retries,
            measures: out.measures,
            subs,
            notes,
        }
    }

    /// Le righe del passo all'istante `now`.
    pub fn sub_steps(&self, now: Instant) -> Vec<SubStep> {
        self.report(now).subs
    }

    fn assemble(
        &self,
        now: Instant,
        verdict: &StepVerdict,
        out: &Out,
    ) -> (Vec<SubStep>, Vec<SubStep>) {
        let mut rows: Vec<SubStep> = self
            .step
            .subs()
            .iter()
            .map(|&key| SubStep {
                key,
                state: SubState::Todo,
                so_far: false,
                facts: Vec::new(),
            })
            .collect();
        let ready = self.ready(now);
        if ready.is_ok() {
            self.anticipate(now, &mut rows);
        }
        for m in &out.marks {
            if let Some(r) = rows.iter_mut().find(|r| r.key == m.key) {
                r.state = m.state.clone();
                r.facts = m.facts.clone();
                r.so_far = m.so_far;
            }
        }
        let later_done = out
            .marks
            .iter()
            .any(|m| m.key != SubKey::Ready && m.state == SubState::Done);
        let cleared =
            matches!(verdict, StepVerdict::Failed(_)) && self.cleared_failure(now).is_some();
        let pad_down = matches!(self.issue_at(now, true), Some(Issue::Pad(_)));
        let pad_may_fall = matches!(
            self.step,
            BenchStep::PadOff | BenchStep::PadOutOfRange | BenchStep::StallReader
        );
        if let Some(r) = rows.iter_mut().find(|r| r.key == SubKey::Ready) {
            match &ready {
                _ if cleared => {
                    if let StepVerdict::Failed(t) = verdict {
                        r.state = SubState::Wrong(t.clone());
                    }
                }
                Ok(()) => r.state = SubState::Done,
                _ if *verdict == StepVerdict::Passed => r.state = SubState::Done,
                // Il joypad caduto a metà passo non è «pronto», salvo nei passi che lo
                // perdono apposta.
                Err(_) if later_done && (pad_may_fall || !pad_down) => r.state = SubState::Done,
                Err(why) => {
                    r.state = SubState::Now;
                    r.facts = vec![SubFact::Text(why.clone())];
                }
            }
        }
        let open = |r: &SubStep| r.key != SubKey::Ready;
        // Il passo non è pronto: l'unica cosa da fare adesso è la riga «Pronto», con il suo
        // perché. Un'azione fatta adesso non conta, e non si mostra «Adesso» con la misura
        // che sale: torna da fare finché il passo non è pronto. Le righe già fatte restano.
        let blocked = rows
            .iter()
            .any(|r| r.key == SubKey::Ready && r.state == SubState::Now);
        if blocked {
            for r in rows
                .iter_mut()
                .filter(|r| open(r) && r.state == SubState::Now)
            {
                r.state = SubState::Todo;
                r.facts.clear();
                r.so_far = false;
            }
        }
        match verdict {
            StepVerdict::Failed(text) if !cleared => {
                if !rows.iter().any(|r| matches!(r.state, SubState::Wrong(_))) {
                    let target = out
                        .fail_on
                        .and_then(|k| {
                            rows.iter()
                                .position(|r| r.key == k && r.state != SubState::Done)
                        })
                        .or_else(|| {
                            rows.iter()
                                .position(|r| open(r) && r.state != SubState::Done)
                        })
                        .or_else(|| rows.iter().rposition(open));
                    if let Some(r) = target.and_then(|i| rows.get_mut(i)) {
                        r.state = SubState::Wrong(text.clone());
                        r.so_far = false;
                    }
                }
            }
            StepVerdict::Waiting(_) => {
                let busy = rows
                    .iter()
                    .any(|r| open(r) && matches!(r.state, SubState::Now | SubState::Wrong(_)));
                if !busy && !blocked {
                    if let Some(r) = rows
                        .iter_mut()
                        .find(|r| open(r) && r.state == SubState::Todo)
                    {
                        r.state = SubState::Now;
                    }
                }
            }
            StepVerdict::Passed => rows.iter_mut().for_each(|r| r.so_far = false),
            StepVerdict::Failed(_) => {}
        }
        let notes = self
            .step
            .notes()
            .iter()
            .map(|&key| {
                let mark = out.marks.iter().find(|m| m.key == key);
                SubStep {
                    key,
                    state: mark.map_or(SubState::Todo, |m| m.state.clone()),
                    so_far: false,
                    facts: mark.map(|m| m.facts.clone()).unwrap_or_default(),
                }
            })
            .collect();
        (rows, notes)
    }

    /// Le righe che il verdetto legge solo all'evento (la perdita, il comando, l'armamento),
    /// ricalcolate a `now` con gli stessi registri.
    fn anticipate(&self, now: Instant, rows: &mut [SubStep]) {
        match self.step {
            BenchStep::ArmOffCentre => self.anticipate_arm(now, rows),
            BenchStep::PadOff | BenchStep::StallReader => self.anticipate_roll(now, rows),
            BenchStep::PadOutOfRange => self.anticipate_quiet(now, rows),
            _ => {}
        }
    }

    fn set(rows: &mut [SubStep], key: SubKey, state: SubState, facts: Vec<SubFact>, so_far: bool) {
        if let Some(r) = rows.iter_mut().find(|r| r.key == key) {
            r.state = state;
            r.facts = facts;
            r.so_far = so_far;
        }
    }

    /// Passo 2: la levetta tenuta adesso, come l'armamento la leggerebbe (`arm_attempt`).
    fn anticipate_arm(&self, now: Instant, rows: &mut [SubStep]) {
        let Some(s) = self.shaped.at(now).map(|e| e.1) else {
            Self::set(
                rows,
                SubKey::ArmStick,
                SubState::Now,
                vec![SubFact::Unknown("Levette")],
                false,
            );
            return;
        };
        let facts = vec![stick_fact(&s, top_axis(&s))];
        let (state, so_far) = match Dir::of(&s) {
            Some(Dir::Down) => (
                SubState::Wrong(
                    "la salita in giù la scheda non la controlla: usa un'altra levetta".into(),
                ),
                false,
            ),
            Some(Dir::YawRight) => (
                SubState::Wrong("l'imbardata a destra arma da sola: usa la sinistra".into()),
                false,
            ),
            Some(_) => (SubState::Done, true),
            None if at_rest(&s) => (SubState::Now, false),
            None if axes(&s).iter().any(|v| v.abs() >= STICK_FULL) => {
                (SubState::Wrong(why_not(&s)), false)
            }
            None => (SubState::Now, false),
        };
        Self::set(rows, SubKey::ArmStick, state, facts, so_far);
    }

    /// Passi 3 e 6: il rollio tenuto adesso, come la perdita lo leggerebbe (`judge_loss`).
    fn anticipate_roll(&self, now: Instant, rows: &mut [SubStep]) {
        let Some(&(_, last)) = self.shaped.at(now) else {
            Self::set(
                rows,
                SubKey::RollOnly,
                SubState::Now,
                vec![SubFact::Unknown("Rollio")],
                false,
            );
            return;
        };
        let facts = vec![stick_fact(&last, 1)];
        let dir = Dir::of(&last).filter(|d| matches!(d, Dir::RollRight | Dir::RollLeft));
        let Some(dir) = dir else {
            let state = if at_rest(&last) || !axes(&last).iter().any(|v| v.abs() >= STICK_FULL) {
                SubState::Now
            } else {
                SubState::Wrong(why_not(&last))
            };
            Self::set(rows, SubKey::RollOnly, state, facts, false);
            return;
        };
        Self::set(rows, SubKey::RollOnly, SubState::Done, facts, true);
        let items = self.shaped.upto(now);
        let start = super::hold_start(items, dir).unwrap_or(now);
        let held = now.saturating_duration_since(start);
        let beat = self
            .beats
            .at(now)
            .is_some_and(|(t, h)| *t > start && h.armed);
        let (us, limit, ok) = match (self.echoes.at(now), self.travel) {
            (Some((t, ch)), Some(tr)) if now.saturating_duration_since(*t) <= ECHO_RECENT => (
                Some(ch[0]),
                Some(tr.threshold(0, dir.side())),
                *t >= start + ECHO_STABLE && tr.side(0, ch[0]) == dir.side(),
            ),
            (_, tr) => (None, tr.map(|tr| tr.threshold(0, dir.side())), false),
        };
        let facts = vec![
            stick_fact(&last, 1),
            SubFact::Held {
                ms: millis(held),
                need_ms: millis(LOSS_HOLD_MIN),
            },
            SubFact::Echo {
                ch: 1,
                us,
                limit,
                above: dir.side() == Side::High,
            },
        ];
        if held >= LOSS_HOLD_MIN && beat && ok {
            Self::set(rows, SubKey::RollHeld, SubState::Done, facts, true);
        } else {
            Self::set(rows, SubKey::RollHeld, SubState::Now, facts, false);
        }
    }

    /// Passo 4: il joypad vivo e fermo adesso, come la perdita lo leggerebbe (`idle_check`).
    fn anticipate_quiet(&self, now: Instant, rows: &mut [SubStep]) {
        let alive = self
            .healths
            .at(now)
            .filter(|e| e.1 .0 == PadHealth::Alive)
            .map(|e| e.0);
        let Some(alive) = alive else {
            Self::set(
                rows,
                SubKey::Quiet,
                SubState::Now,
                vec![SubFact::Health(
                    self.healths.at(now).map_or(PadHealth::Absent, |e| e.1 .0),
                )],
                false,
            );
            return;
        };
        let idle = self.idle_check(now, Some(alive));
        let mut facts = vec![SubFact::Held {
            ms: millis(now.saturating_duration_since(idle.since)),
            need_ms: millis(IDLE_LIFE_PROOF),
        }];
        if !idle.has_raw {
            facts.push(SubFact::Unknown("Assi grezzi"));
        }
        if idle.issue.is_none() {
            Self::set(rows, SubKey::Quiet, SubState::Done, facts, true);
        } else {
            Self::set(rows, SubKey::Quiet, SubState::Now, facts, false);
        }
    }

    /// Passi 1 e 8: le righe dallo stato calcolato da `sweep`.
    pub(super) fn mark_sweep(&self, now: Instant, w: &Sweep, out: &mut Out) {
        let sticks = self.shaped.at(now).map(|e| e.1);
        let live = |d: Dir| -> Vec<SubFact> {
            let mut f = Vec::new();
            match &sticks {
                Some(s) => f.push(stick_fact(s, d.axis_index())),
                None => f.push(SubFact::Unknown("Levetta")),
            }
            if let Some((hd, since)) = w.held {
                if hd == d {
                    f.push(SubFact::Held {
                        ms: millis(now.saturating_duration_since(since)),
                        need_ms: millis(ECHO_STABLE),
                    });
                }
            }
            f.push(self.echo_fact(now, d));
            f
        };
        let seen = |d: Dir| w.seen.iter().any(|s| s.0 == d);
        if self.step == BenchStep::Echo {
            let wrong_dir = sticks
                .as_ref()
                .filter(|s| Dir::of(s).is_none() && !at_rest(s))
                .and_then(top_dir);
            for d in Dir::ALL {
                let key = SubKey::Echo(d);
                if seen(d) {
                    out.done(key, Vec::new());
                } else if w.fail_dir == Some(d) {
                    if let Some((_, why)) = &w.failure {
                        out.mark(key, SubState::Wrong(why.clone()), live(d), false);
                    }
                } else if d == Dir::YawRight && w.rudder_warn.is_some() {
                    out.mark(
                        key,
                        SubState::Wrong(format!(
                            "oltre {} non conta: lascia la levetta e ripeti",
                            secs(RUDDER_SAFE_HOLD)
                        )),
                        Vec::new(),
                        false,
                    );
                } else if d == Dir::YawRight && w.yaw_candidate.is_some() {
                    let held = w
                        .yaw_since
                        .map_or(0, |y| millis(now.saturating_duration_since(y)));
                    out.mark(
                        key,
                        SubState::Now,
                        vec![
                            SubFact::Text("vista: lasciala".into()),
                            SubFact::Elapsed {
                                ms: held,
                                min_ms: None,
                                max_ms: millis(RUDDER_SAFE_HOLD),
                            },
                        ],
                        false,
                    );
                } else if Some(d) == wrong_dir {
                    if let Some(s) = &sticks {
                        out.mark(key, SubState::Wrong(why_not(s)), live(d), false);
                    }
                } else if w.held.map(|h| h.0) == Some(d) {
                    out.mark(key, SubState::Now, live(d), false);
                }
            }
            return;
        }
        // Passo 8.
        let unfocused = self.focus.at(now).map(|e| e.1) == Some(false);
        let counted = !w.seen.is_empty();
        let echo_ok = w.echo_ok.is_some() || counted;
        if sticks.as_ref().is_some_and(at_rest) || w.from_rest || w.held.is_some() || echo_ok {
            out.done(
                SubKey::AtRest,
                sticks.iter().map(|s| stick_fact(s, top_axis(s))).collect(),
            );
        }
        if unfocused || echo_ok {
            out.done(SubKey::Unfocused, Vec::new());
        }
        if let Some((d, _)) = w.held {
            let facts = live(d);
            if echo_ok {
                out.done(SubKey::BackMove, facts);
            } else {
                out.mark(SubKey::BackMove, SubState::Now, facts, false);
            }
        } else if echo_ok {
            out.done(SubKey::BackMove, Vec::new());
        }
        if echo_ok {
            let facts = w
                .held
                .map(|h| vec![self.echo_fact(now, h.0)])
                .unwrap_or_default();
            out.done(SubKey::EchoSeen, facts);
        } else if let Some((d, _)) = w.held {
            out.mark(
                SubKey::EchoSeen,
                SubState::Now,
                vec![self.echo_fact(now, d)],
                false,
            );
        }
        if counted {
            out.done(SubKey::FocusConfirmed, Vec::new());
        } else if w.back_front {
            out.mark(
                SubKey::FocusConfirmed,
                SubState::Wrong(
                    "G-Controller è tornato in primo piano: il movimento non conta".into(),
                ),
                Vec::new(),
                false,
            );
        }
    }

    /// Il canale dell'eco mosso dalla direzione `d`, con la soglia: «—» dove manca un dato.
    pub(super) fn echo_fact(&self, now: Instant, d: Dir) -> SubFact {
        let c = d.channel();
        let us = self
            .echoes
            .at(now)
            .filter(|(t, _)| now.saturating_duration_since(*t) <= ECHO_RECENT)
            .map(|(_, ch)| ch[c]);
        SubFact::Echo {
            ch: c + 1,
            us,
            limit: self.travel.map(|t: Travel| t.threshold(c, d.side())),
            above: d.side() == Side::High,
        }
    }
}
