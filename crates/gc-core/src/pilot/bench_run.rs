//! La prova al banco intera (task 25): i nove passi, ciascuno con il suo giudice
//! ([`StepJudge`]), alimentati dalla cronologia del runtime (`PilotStatus::timeline`). I
//! passi si fanno in fila, ma il pilota può scegliere un passo non ancora superato
//! ([`BenchRun::select`], 09/12/2026: il passo 2 al chiuso non si può fare); superato un
//! passo si apre il primo non superato dopo di lui, ripartendo dall'inizio, e la prova è
//! finita con i nove superati.
//! Logica pura, provata con il tempo virtuale; la pagina «Prova al banco» la mostra e la
//! guida, i passi e i criteri sono quelli di [`super::bench`].
//!
//! Regole:
//! - la prova vale per quello che ha provato ([`BenchIdentity`]): GUID del joypad, impronta
//!   della configurazione e della mappa di SDL, identità della scheda e `SAFETY_REVISION`,
//!   fissati all'avvio. Un cambio di uno qualunque, a metà prova o a prova finita, la fa
//!   ricominciare dal passo 1 ([`BenchRun::check_identity`]); `record_bench_pass` del
//!   runtime rifiuta il salvataggio se al momento di salvare non coincidono;
//! - la cronologia si legge con il numero delle voci (`timeline_seq`): il giudice riceve
//!   solo le voci nuove. Un buco (la prima voce disponibile è oltre il cursore) rende il
//!   passo corrente «non verificato: dati persi, ripeti il passo»;
//! - le voci di un giro della cronologia non sono in ordine di istanti (l'ora di ricezione
//!   dei messaggi della scheda, l'ora del giro, l'ora della lettura del joypad), e una voce
//!   può arrivare in un giro dopo. Il giudice le riceve quindi in ordine dei loro istanti e
//!   solo fino a [`PASS_LAG`] prima dell'ultima voce ricevuta, e il verdetto si guarda solo
//!   dopo tutte le voci di un istante: un «superato» si fissa solo quando le voci che
//!   potevano smentirlo sono arrivate;
//! - una voce che arriva con l'istante non dopo quello già giudicato (in ritardo di più di
//!   [`PASS_LAG`]: la coda del collegamento non ha limite) non entra in silenzio. Se è
//!   prima di un superamento già fissato, quel passo torna in dubbio e si rifà, con i
//!   passi superati dopo di lui; altrimenti il passo corrente si ferma. In tutti e due i casi il
//!   passo è «non verificato» ([`LATE_ENTRY`]) e il fermo conta fra i tentativi scartati; una prova
//!   già salvata che torna indietro così la pagina la toglie dal file
//!   (`PilotHandle::withdraw_bench_pass`). Un giudice nuovo («Ripeti solo questo passo», parametri
//!   cambiati) si apre all'ultima voce ricevuta: le voci prima della sua apertura sono
//!   stato di prima, e la soglia riparte da quello che lui ha giudicato;
//! - i fermi non contati ([`Pause`]: la pagina del joypad non a schermo, lo scarico dei
//!   parametri, l'attivazione persa, la coda buttata) e «Ripeti solo questo passo» seguono una
//!   regola sola (giro 9 del task 25): al fermo il giudice riceve prima le voci già
//!   arrivate, poi i suoi conti si fissano all'istante [`BenchRun::clock`] di prima, fin
//!   dove le voci sono complete (`PASS_LAG` prima dell'ultima, giro 11); durante il fermo
//!   le voci valgono per il cursore, lo stato e le voci in ritardo, ma il giudice non le
//!   riceve e non giudica; alla ripresa il passo si apre con un giudice nuovo dopo l'ultima
//!   voce ricevuta, così nessuna scadenza guarda il tempo passato fermo. Un fermo non
//!   aggiunge mai fallimenti, né tentativi quando il tentativo non era cominciato; un
//!   tentativo che il pilota aveva già cominciato (il comando di prova o l'armamento visti
//!   dal giudice) e che il fermo interrompe vale come scartato, come con «Ripeti solo questo passo»
//!   (giro 10). La causa di un fermo è un valore, mai un testo. Più fermi insieme si
//!   sommano: il passo riparte quando sono finiti tutti e non c'è un fermo contato. Le voci
//!   tenute in coda dalla pagina fuori dalla pagina arrivano tutte insieme al ritorno, con
//!   il passo fermo: costano un tempo lineare; dopo una coda buttata la prova ricomincia
//!   dal passo 1 oltre il buco, ferma finché non arriva una voce
//!   ([`BenchRun::restart_after_gap`]);
//! - il verdetto si dà a quell'istante ([`BenchRun::clock`]), mai con l'orologio
//!   dell'interfaccia: un fallimento per una scadenza si fissa solo quando le voci ricevute
//!   l'hanno superata;
//! - il fuoco della finestra entra a ogni fotogramma con la sua ora ([`BenchRun::feed_focus`])
//!   e non muove l'istante del verdetto;
//! - un giudice nuovo (apertura del passo, «Ripeti solo questo passo», parametri cambiati) riceve
//!   per primi, in ordine di tempo, gli HEARTBEAT dall'ultimo disarmato in poi e l'ultima
//!   voce di `Health`, `Shaped`, `Raw`, `Focus` e `Drive`; «RC overrides cleared by pilot
//!   input» vale per tutta la prova e lo riceve ogni giudice nuovo;
//! - al primo `Passed` il giudice non riceve più niente e si apre il passo dopo;
//! - più di `BENCH_LATE_TICKS_MAX` giri del pilota saltati in tutto durante un passo: il
//!   passo non vale («Ripeti il passo: il PC ha rallentato il thread del pilota …»);
//! - per ogni passo si contano i tentativi scartati (i «Ripeti il passo» del giudice, i
//!   dati persi, il PC lento, un superamento smentito da una voce in ritardo, e qualunque
//!   fermo a tentativo cominciato) e i fallimenti (un giudice
//!   finito `Failed`): vanno nei fatti della prova salvata e restano quando la prova
//!   ricomincia dal passo 1. Nessun tentativo si conta due volte: i conti di un giudice si
//!   fissano al suo primo fermo, e un fermo contato che arriva durante un fermo non contato
//!   non aggiunge niente.

use std::time::{Duration, Instant};

use super::bench::{
    BenchObs, BenchSetup, BenchStep, StepJudge, StepVerdict, OVERRIDES_CLEARED, STEPS,
};
use super::config::{Measure, PassFacts, StepAttempts, StepPass, StepProgress};
use super::{BENCH_LATE_TICKS_MAX, SAFETY_REVISION, SEND_PERIOD, SNAPSHOT_MAX_AGE};
use crate::link::{BoardIdentity, PUBLISH_TICK};

/// La causa del passo riaperto per un parametro della scheda cambiato durante il passo.
pub const PARAMS_CHANGED: &str = "Ripeti il passo: parametri della scheda cambiati";
/// La causa del passo riaperto per la configurazione del joypad cambiata durante il passo.
pub const CONFIG_CHANGED: &str = "Ripeti il passo: configurazione del joypad cambiata";
/// L'inizio del verdetto di un passo con un buco nella cronologia.
pub const DATA_LOST: &str = "Non verificato: dati persi, ripeti il passo";
/// L'inizio del verdetto di un passo con una voce della cronologia arrivata in ritardo.
pub const LATE_ENTRY: &str =
    "Non verificato: una voce della cronologia è arrivata in ritardo, ripeti il passo";
/// L'inizio del verdetto di un passo con troppi giri del pilota saltati.
pub const PILOT_SLOWED: &str = "Ripeti il passo: il PC ha rallentato il thread del pilota";
/// La causa del passo riaperto al ritorno sulla pagina del joypad, dopo un'uscita dalla
/// pagina ([`Pause::Away`]).
pub const AWAY_RUN: &str = "Ripeti il passo: la pagina del joypad non era a schermo";
/// L'inizio della causa di una prova ricominciata per un cambio di joypad, configurazione,
/// scheda o revisione.
pub const RESTARTED: &str = "Ricomincia dal passo 1";

/// Il ritardo con cui il giudice riceve le voci: quanto una voce può arrivare, di norma,
/// dopo una voce più recente. Un messaggio della scheda porta l'ora di ricezione del
/// lettore del collegamento; il pilota lo vede quando il collegamento pubblica lo stato
/// del veicolo (ogni `link::PUBLISH_TICK`, 50 ms, dopo la sua coda) e lo registra al primo
/// giro dopo, fino a `BENCH_LATE_TICKS_MAX` giri saltati più uno (oltre, il passo si
/// ripete): 50 + 20 × 6 = 170 ms. Una lettura del joypad porta l'ora della lettura, al più
/// `SNAPSHOT_MAX_AGE` (100 ms) prima del giro. Il più grande dei due: 170 ms. La coda del
/// collegamento non ha limite: una voce più in ritardo di così non si giudica in
/// silenzio, ferma il passo ([`LATE_ENTRY`]).
pub const PASS_LAG: Duration = {
    let board = PUBLISH_TICK.saturating_add(SEND_PERIOD.saturating_mul(BENCH_LATE_TICKS_MAX + 1));
    if board.as_nanos() >= SNAPSHOT_MAX_AGE.as_nanos() {
        board
    } else {
        SNAPSHOT_MAX_AGE
    }
};

/// I dati della prova che non vengono dai passi: data (`AAAA-MM-GG`), versioni e scheda.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PassMeta {
    pub date: String,
    pub gc_version: String,
    pub sdl_version: String,
    pub board: String,
}

/// Quello che una prova prova (C-1 della revisione del task 25): il joypad, la sua
/// configurazione con la mappa di SDL (l'impronta di `config::fingerprint`), la scheda
/// (sistema, componente e UID confermati) e la revisione di sicurezza. Lo dà il runtime
/// (`PilotHandle::bench_identity`); la prova lo fissa all'avvio.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct BenchIdentity {
    pub guid: String,
    pub fingerprint: u64,
    pub board: BoardIdentity,
    pub safety_revision: u32,
}

impl BenchIdentity {
    /// Il joypad `guid` con l'impronta `fingerprint`, sulla scheda `board`, con la revisione
    /// di sicurezza di adesso.
    pub fn new(guid: &str, fingerprint: u64, board: BoardIdentity) -> Self {
        Self {
            guid: guid.to_owned(),
            fingerprint,
            board,
            safety_revision: SAFETY_REVISION,
        }
    }

    /// Che cosa è cambiato da `self` a `now`, a parole; `None` se niente.
    pub fn change(&self, now: &BenchIdentity) -> Option<&'static str> {
        if self.guid != now.guid {
            Some("il joypad è un altro")
        } else if self.fingerprint != now.fingerprint {
            Some(
                "la configurazione del joypad è cambiata (assi, inversioni, gesti di «Spegni i \
                 motori», «Arma / disarma» o «Riprendi il comando», o la mappa di SDL)",
            )
        } else if self.board != now.board {
            Some("la scheda è un'altra")
        } else if self.safety_revision != now.safety_revision {
            Some("la revisione di sicurezza di G-Controller è cambiata")
        } else {
            None
        }
    }
}

/// La causa di un fermo non contato del passo corrente: un valore, mai un testo (n8-3 della
/// ri-revisione 8 del task 25). Il passo aspetta senza giudicare e senza contare finché le
/// cause non sono finite tutte ([`BenchRun::pause`], [`BenchRun::resume`]); al fermo vale
/// come scartato solo un tentativo che il pilota aveva già cominciato (giro 10).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Pause {
    /// La pagina del joypad non è a schermo: un'altra pagina davanti, la finestra ridotta a
    /// icona, un giro senza disegno.
    Away,
    /// Uno scarico dei parametri della scheda.
    Download,
    /// Il joypad non è più attivato per la prova.
    Inactive,
    /// La coda della pagina buttata: la prova è ricominciata dal passo 1
    /// ([`BenchRun::restart_after_gap`]) e aspetta una voce della cronologia oltre il buco.
    Gap,
}

/// La prova al banco in corso.
#[derive(Debug, Clone)]
pub struct BenchRun {
    identity: BenchIdentity,
    setup: BenchSetup,
    /// Il passo corrente in `STEPS`; 9 a prova finita.
    index: usize,
    /// Per passo in `STEPS`, se superato: le sue misure e l'istante del superamento (`None`
    /// per i passi dati per superati senza giudice, solo nelle prove: `starting_at` e
    /// `finished`).
    done_steps: [Option<Passed>; 9],
    judge: StepJudge,
    opened: Instant,
    /// I conti del giudice corrente (tentativi scartati, fallimenti) fissati al suo primo
    /// fermo: con un valore il passo è fermo, e il giudice non riceve né giudica più niente.
    frozen: Option<(u32, u32)>,
    /// Il fermo contato (dati persi, voce in ritardo, PC lento), a parole: lo toglie
    /// «Ripeti solo questo passo».
    fault: Option<String>,
    /// I fermi non contati in corso, con le loro parole, nell'ordine in cui sono cominciati.
    pauses: Vec<(Pause, String)>,
    /// Il cursore della cronologia al buco di [`Pause::Gap`]: quel fermo finisce solo con
    /// una voce oltre.
    gap_from: Option<u64>,
    /// La causa della riapertura del passo, detta finché il passo non finisce o si ripete.
    note: Option<String>,
    /// Fin dove il giudice corrente è stato guardato per un superamento: una voce che
    /// arriva dopo con l'istante non oltre è in ritardo.
    judged: Option<Instant>,
    /// Per passo: tentativi scartati e fallimenti dei giudici già chiusi.
    counts: [(u32, u32); 9],
    /// Il numero della prossima voce della cronologia.
    cursor: Option<u64>,
    /// L'istante più avanti fra le voci ricevute.
    last_at: Option<Instant>,
    /// Fin dove il giudice ha ricevuto le voci: `last_at` − `PASS_LAG` nel flusso normale;
    /// un fermo dà al giudice tutte le voci ricevute e lo porta a `last_at`.
    done: Option<Instant>,
    /// Le voci ricevute e non ancora date, in ordine dei loro istanti.
    pending: Vec<BenchObs>,
    beats: Vec<BenchObs>,
    health: Option<BenchObs>,
    shaped: Option<BenchObs>,
    raw: Option<BenchObs>,
    focus: Option<BenchObs>,
    drive: Option<BenchObs>,
    overrides: Option<BenchObs>,
    /// Giri del pilota saltati dall'apertura del passo.
    late: u32,
    /// Un tentativo è cominciato nel passo (il comando di prova, o l'armamento): il numero
    /// dei tentativi scartati dal giudice in quel momento. Un «Ripeti» del pilota con lo
    /// stesso numero scarta quel tentativo, e si conta.
    attempt: Option<usize>,
}

/// Un passo superato: le sue misure e l'istante del superamento.
type Passed = (Vec<(String, Duration)>, Option<Instant>);

impl BenchRun {
    /// La prova che parte adesso dal passo 1, con la scheda e i gesti di `setup`, per il
    /// joypad, la configurazione e la scheda di `identity`.
    pub fn new(now: Instant, setup: BenchSetup, identity: BenchIdentity) -> Self {
        Self::from_index(now, setup, identity, 0)
    }

    fn from_index(now: Instant, setup: BenchSetup, identity: BenchIdentity, index: usize) -> Self {
        let step = STEPS.get(index).copied().unwrap_or(BenchStep::Echo);
        Self {
            identity,
            judge: StepJudge::new(step, now, setup.clone()),
            setup,
            index,
            opened: now,
            frozen: None,
            fault: None,
            pauses: Vec::new(),
            gap_from: None,
            note: None,
            done_steps: Default::default(),
            judged: None,
            counts: [(0, 0); 9],
            cursor: None,
            last_at: None,
            done: None,
            pending: Vec::new(),
            beats: Vec::new(),
            health: None,
            shaped: None,
            raw: None,
            focus: None,
            drive: None,
            overrides: None,
            late: 0,
            attempt: None,
        }
    }

    /// Il passo corrente; `None` a prova finita.
    pub fn current(&self) -> Option<BenchStep> {
        STEPS.get(self.index).copied()
    }

    /// Il giudice del passo corrente; `None` a prova finita.
    pub fn judge(&self) -> Option<&StepJudge> {
        self.current().map(|_| &self.judge)
    }

    /// La fotografia della scheda e dei gesti del passo corrente.
    pub fn setup(&self) -> &BenchSetup {
        &self.setup
    }

    /// Il joypad, la configurazione e la scheda per cui vale la prova.
    pub fn identity(&self) -> &BenchIdentity {
        &self.identity
    }

    /// L'istante del verdetto: fin dove il giudice ha ricevuto le voci (l'ultima voce
    /// ricevuta meno [`PASS_LAG`]), non prima dell'apertura del passo.
    pub fn clock(&self) -> Instant {
        self.done.map_or(self.opened, |l| l.max(self.opened))
    }

    /// Il numero della prossima voce della cronologia che serve; `None` prima della prima.
    pub fn cursor(&self) -> Option<u64> {
        self.cursor
    }

    /// Perché il passo corrente è fermo, se lo è: il fermo contato (dati persi, voce in
    /// ritardo, PC lento) o, senza, l'ultimo fermo non contato cominciato ([`Pause`]).
    pub fn held(&self) -> Option<&str> {
        self.frozen?;
        self.fault
            .as_deref()
            .or_else(|| self.pauses.last().map(|(_, w)| w.as_str()))
    }

    /// Il passo è fermo per `p`.
    pub fn paused(&self, p: Pause) -> bool {
        self.pauses.iter().any(|(q, _)| *q == p)
    }

    /// Lo stato di prima della cronologia (`PilotStatus::timeline_base`: la guida, la salute,
    /// le levette sagomate e gli assi grezzi già usciti dalla cronologia, con il loro istante
    /// vero): si tiene come lo stato che ogni giudice nuovo riceve, e il giudice del passo
    /// corrente si riapre allo stesso istante con lui. Una voce più vecchia di quella già
    /// tenuta dello stesso tipo non la sostituisce. Si chiama all'avvio della prova e dopo
    /// la coda buttata, prima delle voci della cronologia: senza, una prova partita con lo
    /// stato fermo da oltre 30 s non sapeva la guida e il passo 1 non partiva mai.
    pub fn seed(&mut self, base: &[BenchObs]) {
        let before = (
            self.health.clone(),
            self.shaped.clone(),
            self.raw.clone(),
            self.drive.clone(),
        );
        for o in base.iter().filter(|o| {
            matches!(
                o,
                BenchObs::Health { .. }
                    | BenchObs::Shaped { .. }
                    | BenchObs::Raw { .. }
                    | BenchObs::Drive { .. }
            )
        }) {
            self.remember(o);
        }
        let after = (
            self.health.clone(),
            self.shaped.clone(),
            self.raw.clone(),
            self.drive.clone(),
        );
        if before != after && self.judged.is_none() && self.attempt.is_none() {
            let frozen = self.frozen;
            self.open(self.opened);
            self.frozen = frozen;
        }
    }

    /// La voce n. `seq` della cronologia. Le voci già viste si ignorano; una voce oltre il
    /// cursore dice che ne mancano; una voce con l'istante non dopo quello già giudicato è
    /// in ritardo ([`LATE_ENTRY`]). Il giudice la riceve quando la cronologia è andata oltre
    /// di [`PASS_LAG`].
    pub fn feed(&mut self, seq: u64, o: &BenchObs) {
        if let Some(c) = self.cursor {
            if seq < c {
                return;
            }
            if seq > c {
                self.fault(
                    format!(
                        "{DATA_LOST} ({} voci della cronologia perse)",
                        seq.saturating_sub(c)
                    ),
                    self.clock(),
                );
            }
        }
        self.cursor = Some(seq.saturating_add(1));
        let at = o.at();
        self.check_late(at);
        self.last_at = Some(self.last_at.map_or(at, |l| l.max(at)));
        self.queue(o.clone());
        self.drain(None);
    }

    /// La prova ricomincia dal passo 1 come con [`BenchRun::restart`], dopo un buco della
    /// cronologia che la pagina sa spiegare con `why` (la coda buttata, n5-1 e n6-1 delle
    /// ri-revisioni 5 e 6 del task 25), ferma per [`Pause::Gap`]: la cronologia riprende
    /// dalla voce n. `first`. Le voci fra il cursore e `first` non arriveranno più e non sono
    /// un [`DATA_LOST`]; il cursore non torna mai indietro. Il passo in corso si ferma prima
    /// di ricominciare, come a ogni fermo (`halt`). Il fermo finisce ([`BenchRun::resume`])
    /// solo dopo una voce oltre il buco, e il giudice del passo 1 si apre dopo l'ultima
    /// ricevuta: con il giudice aperto prima del buco il primo giro completo del pilota
    /// fallirebbe per un buco di HEARTBEAT che non c'è stato (n7-2 della ri-revisione 7).
    /// Altrove un buco resta [`DATA_LOST`].
    pub fn restart_after_gap(
        &mut self,
        identity: BenchIdentity,
        setup: BenchSetup,
        why: String,
        first: u64,
    ) {
        self.pause(Pause::Gap, &why);
        self.restart(identity, setup, Some(why));
        self.cursor = Some(self.cursor.map_or(first, |c| c.max(first)));
        self.gap_from = self.cursor;
    }

    /// Comincia il fermo non contato `p` con le parole `why` (n8-2 della ri-revisione 8 del
    /// task 25): se il passo non era già fermo, il giudice riceve le voci già arrivate e i
    /// suoi conti si fissano `PASS_LAG` prima dell'ultima voce ricevuta (`halt`); poi il
    /// giudice non riceve né giudica più niente, e nessuna sua scadenza conta. Il fermo in sé
    /// non conta niente: solo un tentativo che il pilota aveva già cominciato vale come
    /// scartato (n9-2 della ri-revisione 9).
    pub fn pause(&mut self, p: Pause, why: &str) {
        self.halt();
        match self.pauses.iter_mut().find(|(q, _)| *q == p) {
            Some((_, w)) => {
                if w != why {
                    why.clone_into(w);
                }
            }
            None => self.pauses.push((p, why.to_owned())),
        }
    }

    /// Finisce il fermo `p`. Finiti tutti, e senza un fermo contato, il passo si riapre
    /// dicendo `why`, con un giudice nuovo dopo l'ultima voce ricevuta. [`Pause::Gap`]
    /// finisce solo con una voce oltre il buco.
    pub fn resume(&mut self, p: Pause, why: &str) {
        if p == Pause::Gap
            && self
                .gap_from
                .is_some_and(|g| self.cursor.is_none_or(|c| c <= g))
        {
            return;
        }
        let before = self.pauses.len();
        self.pauses.retain(|(q, _)| *q != p);
        if self.pauses.len() == before {
            return;
        }
        if p == Pause::Gap {
            self.gap_from = None;
        }
        self.settle(Some(why));
    }

    /// Un fotogramma dell'interfaccia all'ora `at`, con il fuoco della finestra. Non sposta
    /// l'istante del verdetto.
    pub fn feed_focus(&mut self, at: Instant, focused: bool) {
        self.queue(BenchObs::Focus { at, focused });
        self.drain(None);
    }

    /// Il verdetto del passo corrente, all'istante [`BenchRun::clock`]; `Passed` a prova
    /// finita.
    pub fn poll(&mut self) -> StepVerdict {
        self.verdict()
    }

    /// «Ripeti solo questo passo»: i conti del giudice si fissano come a ogni fermo (`halt`), con
    /// il tentativo cominciato e non ancora giudicato che vale come scartato (M-b), il fermo
    /// contato si toglie, e il passo si riapre con un giudice nuovo dopo l'ultima voce
    /// ricevuta. Durante un fermo non contato ([`Pause`]) il passo resta fermo fino alla sua
    /// fine.
    pub fn retry(&mut self) {
        if self.current().is_none() {
            return;
        }
        self.halt();
        self.fault = None;
        self.settle(None);
    }

    /// La prova ricomincia dal passo 1 per `identity` e `setup`, dicendo `why` se c'è. I
    /// passi superati si rifanno; i conti dei tentativi restano, fissati come a ogni fermo
    /// (`halt`), con il tentativo in corso scartato. I fermi non contati restano: il passo 1
    /// aspetta la loro fine.
    pub fn restart(&mut self, identity: BenchIdentity, setup: BenchSetup, why: Option<String>) {
        self.halt();
        if self.current().is_some() {
            self.account();
        }
        self.identity = identity;
        self.setup = setup;
        self.index = 0;
        self.done_steps = Default::default();
        self.note = why;
        self.open(self.clock());
    }

    /// Il joypad, la configurazione e la scheda di adesso: se non sono quelli fissati
    /// all'avvio, la prova ricomincia dal passo 1 con loro (anche a prova finita) e lo dice.
    /// Vero se è ricominciata.
    pub fn check_identity(&mut self, now: &BenchIdentity, setup: &BenchSetup) -> bool {
        let Some(what) = self.identity.change(now) else {
            return false;
        };
        let why = format!("{RESTARTED}: {what} durante la prova");
        self.restart(now.clone(), setup.clone(), Some(why));
        true
    }

    /// Il pilota sceglie il passo `step`, non ancora superato e non già il corrente: il
    /// passo corrente si chiude come con «Ricomincia» (i conti si fissano come a ogni fermo,
    /// con il tentativo in corso scartato) e `step` si apre con un giudice nuovo dopo l'ultima
    /// voce ricevuta. I fermi non contati restano: il passo scelto aspetta la loro fine.
    pub fn select(&mut self, step: BenchStep) {
        let Some(i) = STEPS.iter().position(|s| *s == step) else {
            return;
        };
        if i == self.index || self.done_steps[i].is_some() {
            return;
        }
        self.halt();
        if self.current().is_some() {
            self.account();
        }
        self.index = i;
        self.note = None;
        self.open(self.clock());
    }

    /// La scheda e i gesti di adesso: se sono cambiati, il passo ricomincia con loro, come
    /// dopo un fermo non contato; un passo fermo li usa alla ripresa.
    pub fn set_setup(&mut self, setup: BenchSetup) {
        if setup == self.setup {
            return;
        }
        let board = setup.board != self.setup.board
            || setup.disarm_delay != self.setup.disarm_delay
            || setup.disarm_halves != self.setup.disarm_halves
            || setup.arming_rudder != self.setup.arming_rudder;
        self.setup = setup;
        self.reopen(if board {
            PARAMS_CHANGED
        } else {
            CONFIG_CHANGED
        });
    }

    /// Il verdetto di ogni passo raggiunto: i superati e quello corrente, nell'ordine dei
    /// passi.
    pub fn results(&self) -> Vec<(BenchStep, StepVerdict)> {
        STEPS
            .iter()
            .enumerate()
            .filter_map(|(i, s)| {
                if self.done_steps[i].is_some() {
                    Some((*s, StepVerdict::Passed))
                } else {
                    (i == self.index).then(|| (*s, self.verdict()))
                }
            })
            .collect()
    }

    /// Per ogni passo: tentativi scartati e fallimenti, compresi quelli del passo corrente.
    pub fn attempts(&self) -> Vec<(BenchStep, u32, u32)> {
        let live = self.live_counts();
        STEPS
            .iter()
            .zip(self.counts)
            .enumerate()
            .map(|(i, (s, (d, f)))| {
                if i == self.index {
                    (*s, d.saturating_add(live.0), f.saturating_add(live.1))
                } else {
                    (*s, d, f)
                }
            })
            .collect()
    }

    /// I fatti della prova superata, solo con i nove passi superati: misure e tentativi per
    /// passo. Revisione e impronta le mette `record_bench_pass`.
    pub fn pass(&self, meta: PassMeta) -> Option<PassFacts> {
        if self.index < STEPS.len() || self.done_steps.iter().any(Option::is_none) {
            return None;
        }
        let measures = STEPS
            .iter()
            .zip(self.done_steps.iter().flatten().map(|d| &d.0))
            .enumerate()
            .flat_map(|(i, (s, ms))| {
                ms.iter().map(move |(what, d)| Measure {
                    what: format!("Passo {} · {}: {what}", i + 1, s.title()),
                    ms: u32::try_from(d.as_millis()).unwrap_or(u32::MAX),
                })
            })
            .collect();
        let attempts = STEPS
            .iter()
            .zip(self.counts)
            .map(|(s, (discarded, failures))| StepAttempts {
                step: s.title().to_owned(),
                discarded,
                failures,
            })
            .collect();
        Some(PassFacts {
            date: meta.date,
            gc_version: meta.gc_version,
            sdl_version: meta.sdl_version,
            board: meta.board,
            measures,
            attempts,
        })
    }

    /// I passi superati, con le loro misure, e i tentativi per passo: quello che si salva
    /// a ogni passo superato o tornato in dubbio, perché la prova lo riprenda alla riapertura
    /// ([`BenchRun::restore`]).
    pub fn progress(&self) -> StepProgress {
        let passed = STEPS
            .iter()
            .zip(&self.done_steps)
            .filter_map(|(s, d)| {
                let measures = d.as_ref()?.0.iter().map(|(what, d)| Measure {
                    what: what.clone(),
                    ms: u32::try_from(d.as_millis()).unwrap_or(u32::MAX),
                });
                Some(StepPass {
                    step: s.title().to_owned(),
                    measures: measures.collect(),
                })
            })
            .collect();
        let attempts = self
            .attempts()
            .into_iter()
            .map(|(s, discarded, failures)| StepAttempts {
                step: s.title().to_owned(),
                discarded,
                failures,
            })
            .collect();
        StepProgress { passed, attempts }
    }

    /// I passi superati in una prova di prima, salvati per lo stesso joypad con la stessa
    /// configurazione ([`BenchRun::progress`]): valgono come superati, con le loro misure, e
    /// i loro tentativi si sommano a quelli di adesso. Un passo superato così non ha l'istante
    /// del superamento: nessuna voce di questa corsa lo può smentire. Se il passo corrente è
    /// fra loro, si apre il primo non superato. Un titolo che non è un passo si ignora: quel
    /// passo si rifà. Dà quanti passi ha ripreso.
    pub fn restore(&mut self, saved: &StepProgress) -> usize {
        let at = |title: &str| STEPS.iter().position(|s| s.title() == title);
        let mut n = 0;
        for p in &saved.passed {
            let Some(d) = at(&p.step).and_then(|i| self.done_steps.get_mut(i)) else {
                continue;
            };
            if d.is_none() {
                n += 1;
            }
            let ms = p
                .measures
                .iter()
                .map(|m| (m.what.clone(), Duration::from_millis(u64::from(m.ms))))
                .collect();
            *d = Some((ms, None));
        }
        for a in &saved.attempts {
            if let Some(c) = at(&a.step).and_then(|i| self.counts.get_mut(i)) {
                c.0 = c.0.saturating_add(a.discarded);
                c.1 = c.1.saturating_add(a.failures);
            }
        }
        if self.done_steps.get(self.index).is_some_and(Option::is_some) {
            self.index = self
                .done_steps
                .iter()
                .position(Option::is_none)
                .unwrap_or(STEPS.len());
            self.open(self.clock());
        }
        n
    }

    // ---- Dentro ----

    fn verdict(&self) -> StepVerdict {
        if self.current().is_none() {
            return StepVerdict::Passed;
        }
        if let Some(h) = self.held() {
            return StepVerdict::Waiting(h.to_owned());
        }
        match (self.judge.verdict(self.clock()), &self.note) {
            (StepVerdict::Waiting(w), Some(n)) => StepVerdict::Waiting(format!("{n}. {w}")),
            (v, _) => v,
        }
    }

    /// I conti del giudice corrente: quelli fissati al suo primo fermo o, senza fermo, i suoi
    /// tentativi scartati e il suo fallimento all'istante [`BenchRun::clock`].
    fn live_counts(&self) -> (u32, u32) {
        if self.current().is_none() {
            return (0, 0);
        }
        self.frozen
            .unwrap_or_else(|| self.judge_counts(self.clock(), false))
    }

    /// I tentativi scartati e il fallimento del giudice corrente all'istante `now`, con le
    /// sole voci fino a `now`; con `drop` il tentativo cominciato e non giudicato a `now` (né
    /// scartato né fallito) vale come scartato, anche se cominciato dopo `now`.
    fn judge_counts(&self, now: Instant, drop: bool) -> (u32, u32) {
        let n = self.judge.retries(now).len();
        let retries = u32::try_from(n).unwrap_or(u32::MAX);
        match self.judge.verdict(now) {
            StepVerdict::Failed(_) => (retries, 1),
            _ if drop && self.attempt.is_some_and(|a| a >= n) => (retries.saturating_add(1), 0),
            _ => (retries, 0),
        }
    }

    /// Un fermo del giudice corrente (n9-2 e n10-1 delle ri-revisioni 9 e 10 del task 25).
    /// L'istante dei conti è [`BenchRun::clock`] di prima, cioè `PASS_LAG` prima dell'ultima
    /// voce ricevuta, come nel giudizio di ogni giro: una scadenza caduta dopo non è un
    /// fallimento, perché la voce che la rispetta può essere ancora in viaggio. Poi il
    /// giudice riceve tutte le voci già arrivate, senza guardare il superamento: così un
    /// comando di prova degli ultimi `PASS_LAG` non si perde. Infine, se è il suo primo
    /// fermo, i conti si fissano a quell'istante, con il tentativo cominciato e non ancora
    /// giudicato che vale come scartato (vedi `judge_counts`); anche un PC lento visto fra
    /// quelle voci li fissa lì. Un fermo dopo il primo non cambia i conti.
    fn halt(&mut self) {
        let at = self.clock();
        self.drain(Some(at));
        if self.frozen.is_none() && self.current().is_some() {
            self.frozen = Some(self.judge_counts(at, true));
        }
    }

    /// Il fermo contato `text` (dati persi, voce in ritardo, PC lento), con i conti
    /// all'istante `at`: se è il primo fermo del giudice e il giudice non è fallito a `at`,
    /// vale come tentativo scartato.
    fn fault(&mut self, text: String, at: Instant) {
        if self.current().is_none() {
            return;
        }
        if self.frozen.is_none() {
            let (d, f) = self.judge_counts(at, false);
            let d = if f == 0 { d.saturating_add(1) } else { d };
            self.frozen = Some((d, f));
        }
        self.fault = Some(text);
    }

    /// Il passo fermo riparte, con la nota `why`, se niente lo tiene più fermo.
    fn settle(&mut self, why: Option<&str>) {
        if self.frozen.is_some() && self.fault.is_none() && self.pauses.is_empty() {
            self.drain(Some(self.clock()));
            self.account();
            self.note = why.map(str::to_owned);
            self.open(self.clock());
        }
    }

    /// Riapre il passo corrente dicendo `why` (per esempio [`PARAMS_CHANGED`]): i conti si
    /// fissano come a ogni fermo (`halt`), e il passo riparte se niente lo tiene fermo.
    fn reopen(&mut self, why: &str) {
        self.halt();
        self.settle(Some(why));
    }

    /// Chiude i conti del giudice corrente prima di sostituirlo.
    fn account(&mut self) {
        let (d, f) = self.live_counts();
        if let Some(c) = self.counts.get_mut(self.index) {
            c.0 = c.0.saturating_add(d);
            c.1 = c.1.saturating_add(f);
        }
    }

    /// Una voce con l'istante `at` è arrivata: se è prima di un superamento già fissato, si
    /// rifà da quel passo; se è prima di quanto il giudice corrente ha già guardato, il
    /// passo si ferma. Tutti e due come «non verificato», contato fra i tentativi scartati:
    /// il superamento smentito lo è sempre, anche durante un fermo non contato.
    fn check_late(&mut self, at: Instant) {
        let behind = self
            .last_at
            .map_or(0, |l| l.saturating_duration_since(at).as_millis());
        // I superamenti smentiti: quelli fissati non prima di `at`; si rifà il primo di loro.
        let undone: Vec<(usize, Instant)> = self
            .done_steps
            .iter()
            .enumerate()
            .filter_map(|(i, d)| d.as_ref()?.1.filter(|p| at <= *p).map(|p| (i, p)))
            .collect();
        if let Some(&(i, _)) = undone.iter().min_by_key(|(_, p)| *p) {
            self.halt();
            if self.current().is_some() {
                self.account();
            }
            self.index = i;
            for (u, _) in undone {
                self.done_steps[u] = None;
            }
            self.note = None;
            self.open(self.clock());
            if let Some(c) = self.counts.get_mut(i) {
                c.0 = c.0.saturating_add(1);
            }
            self.frozen = Some((0, 0));
            self.fault = Some(format!(
                "{LATE_ENTRY} ({behind} ms dopo una voce più recente: il passo era già \
                 superato e si rifà, con quelli dopo)"
            ));
        } else if self.frozen.is_none() && self.judged.is_some_and(|j| at <= j) {
            self.fault(
                format!("{LATE_ENTRY} ({behind} ms dopo una voce più recente)"),
                self.clock(),
            );
        }
    }

    /// Un giudice nuovo per il passo corrente, aperto ad `at`, con lo stato di prima: fermo
    /// fin dall'apertura, senza conti, se c'è un fermo non contato in corso.
    fn open(&mut self, at: Instant) {
        let Some(step) = self.current() else {
            return;
        };
        self.judge = StepJudge::new(step, at, self.setup.clone());
        self.opened = at;
        self.judged = None;
        self.late = 0;
        self.frozen = (!self.pauses.is_empty()).then_some((0, 0));
        self.fault = None;
        self.attempt = None;
        let mut prior: Vec<BenchObs> = self.beats.clone();
        prior.extend(
            [
                &self.health,
                &self.shaped,
                &self.raw,
                &self.focus,
                &self.drive,
                &self.overrides,
            ]
            .into_iter()
            .flatten()
            .cloned(),
        );
        prior.sort_by_key(BenchObs::at);
        for o in &prior {
            self.judge.feed(o);
        }
    }

    /// Mette la voce fra quelle da dare, al posto del suo istante.
    fn queue(&mut self, o: BenchObs) {
        let at = o.at();
        // I fotogrammi in fondo con lo stesso fuoco: si tengono il primo e l'ultimo (il
        // primo fotogramma a un'ora qualunque dice lo stesso), così una cronologia ferma non
        // li accumula.
        if let BenchObs::Focus { focused, .. } = &o {
            let same = |x: Option<&BenchObs>| {
                matches!(
                    x,
                    Some(BenchObs::Focus { at: a, focused: f }) if f == focused && *a <= at
                )
            };
            let n = self.pending.len();
            if n >= 2 && same(self.pending.get(n - 1)) && same(self.pending.get(n - 2)) {
                if let Some(last) = self.pending.last_mut() {
                    *last = o;
                }
                return;
            }
        }
        let i = self.pending.partition_point(|p| p.at() <= at);
        self.pending.insert(i, o);
    }

    /// Dà al giudice, in ordine, le voci fino a `PASS_LAG` prima dell'ultima ricevuta, e
    /// giudica a quell'istante; con `halt` le dà tutte, senza superamenti (a un fermo o prima
    /// di sostituire il giudice), e un PC lento visto fra queste fissa i conti all'istante
    /// `halt`.
    fn drain(&mut self, halt: Option<Instant>) {
        let all = halt.is_some();
        let Some(last) = self.last_at else {
            // Nessuna voce della cronologia: solo fotogrammi, che non spostano l'orologio.
            return;
        };
        let until = if all {
            last
        } else {
            match last.checked_sub(PASS_LAG) {
                Some(u) => u,
                None => return,
            }
        };
        let n = self.pending.partition_point(|p| p.at() <= until);
        let ready: Vec<BenchObs> = self.pending.drain(..n).collect();
        for (k, o) in ready.iter().enumerate() {
            // Il verdetto si guarda solo dopo l'ultima voce di un istante (m-1).
            let group_end = ready.get(k + 1).is_none_or(|next| next.at() > o.at());
            self.process(o, (!all && group_end).then_some(until), halt);
        }
        if self.done.is_none_or(|d| d < until) {
            self.done = Some(until);
        }
        if !all {
            self.check_pass(until);
        }
    }

    /// Una voce data al giudice nel suo ordine; con `frontier` si guarda il superamento
    /// all'istante della voce, se non è oltre la frontiera delle voci complete. Un PC lento
    /// fissa i conti all'istante `halt` di un fermo o, senza, a quello della voce.
    fn process(&mut self, o: &BenchObs, frontier: Option<Instant>, halt: Option<Instant>) {
        let at = o.at();
        if self.done.is_none_or(|d| d < at) && !matches!(o, BenchObs::Focus { .. }) {
            self.done = Some(at);
        }
        self.remember(o);
        if let BenchObs::LateTick { at, missed } = o {
            if *at >= self.opened && self.frozen.is_none() && self.current().is_some() {
                self.late = self.late.saturating_add(*missed);
                if self.late > BENCH_LATE_TICKS_MAX {
                    let counts_at = halt.unwrap_or_else(|| self.clock());
                    self.fault(
                        format!("{PILOT_SLOWED} ({} giri saltati)", self.late),
                        counts_at,
                    );
                }
            }
        }
        self.give(o);
        if let Some(f) = frontier {
            let now = self.clock();
            if now <= f {
                self.check_pass(now);
            }
        }
    }

    /// Dà la voce al giudice, se il passo non è fermo, e annota l'inizio di un tentativo.
    fn give(&mut self, o: &BenchObs) {
        if self.frozen.is_some() || self.current().is_none() {
            return;
        }
        self.judge.feed(o);
        if self.starts_attempt(o) {
            // I tentativi scartati appena prima: se il giudice scarta questo, il numero
            // cresce e il «Ripeti» del pilota non lo conta di nuovo.
            let before = o
                .at()
                .checked_sub(Duration::from_nanos(1))
                .unwrap_or(o.at());
            self.attempt = Some(self.judge.retries(before).len());
        }
    }

    /// Al primo `Passed` all'istante `now` chiude il passo e apre quello dopo. `now` non è
    /// mai oltre la frontiera delle voci complete; prima dell'apertura non si guarda.
    fn check_pass(&mut self, now: Instant) {
        if self.frozen.is_some() || self.current().is_none() || now < self.opened {
            return;
        }
        self.judged = Some(self.judged.map_or(now, |j| j.max(now)));
        if self.judge.verdict(now) == StepVerdict::Passed {
            if let Some(d) = self.done_steps.get_mut(self.index) {
                *d = Some((self.judge.measures(), Some(now)));
            }
            self.account();
            // Il primo passo non superato dopo questo, ripartendo dall'inizio; nessuno: finita.
            let n = STEPS.len();
            self.index = (1..=n)
                .map(|k| (self.index + k) % n)
                .find(|i| self.done_steps[*i].is_none())
                .unwrap_or(n);
            self.note = None;
            self.open(now);
        }
    }

    /// La voce comincia un tentativo del passo corrente: il comando di prova del passo, o
    /// l'armamento della scheda dopo l'apertura.
    fn starts_attempt(&self, o: &BenchObs) -> bool {
        match o {
            BenchObs::Trigger { at, step } => Some(*step) == self.current() && *at >= self.opened,
            BenchObs::Vehicle {
                at, armed: true, ..
            } if *at >= self.opened => {
                // Il primo HEARTBEAT armato dopo l'ultimo disarmato (i battiti tenuti partono
                // da lì): l'armamento è avvenuto nel passo.
                self.beats
                    .iter()
                    .find(|b| matches!(b, BenchObs::Vehicle { armed: true, .. }))
                    .is_some_and(|b| b.at() == *at)
                    && self
                        .beats
                        .first()
                        .is_some_and(|b| matches!(b, BenchObs::Vehicle { armed: false, .. }))
            }
            _ => false,
        }
    }

    /// Tiene lo stato che un giudice nuovo riceve.
    fn remember(&mut self, o: &BenchObs) {
        let newer = |slot: &Option<BenchObs>| slot.as_ref().is_none_or(|x| x.at() <= o.at());
        match o {
            BenchObs::Vehicle { .. } => {
                let at = o.at();
                let i = self.beats.partition_point(|b| b.at() <= at);
                self.beats.insert(i, o.clone());
                if let Some(last) = self
                    .beats
                    .iter()
                    .rposition(|b| matches!(b, BenchObs::Vehicle { armed: false, .. }))
                {
                    self.beats.drain(..last);
                }
            }
            BenchObs::Health { .. } if newer(&self.health) => self.health = Some(o.clone()),
            BenchObs::Shaped { .. } if newer(&self.shaped) => self.shaped = Some(o.clone()),
            BenchObs::Raw { .. } if newer(&self.raw) => self.raw = Some(o.clone()),
            BenchObs::Focus { .. } if newer(&self.focus) => self.focus = Some(o.clone()),
            BenchObs::Drive { .. } if newer(&self.drive) => self.drive = Some(o.clone()),
            BenchObs::Text { text, .. }
                if text.contains(OVERRIDES_CLEARED)
                    && self.overrides.as_ref().is_none_or(|x| o.at() < x.at()) =>
            {
                self.overrides = Some(o.clone());
            }
            _ => {}
        }
    }
}

/// Per le prove, anche delle pagine (`test-hooks`).
#[cfg(any(test, feature = "test-hooks"))]
impl BenchRun {
    /// La prova che parte adesso dal passo `step`, con i passi prima considerati superati
    /// senza misure.
    pub fn starting_at(
        now: Instant,
        setup: BenchSetup,
        identity: BenchIdentity,
        step: BenchStep,
    ) -> Self {
        let index = STEPS.iter().position(|s| *s == step).unwrap_or(0);
        let mut run = Self::from_index(now, setup, identity, index);
        for d in run.done_steps.iter_mut().take(index) {
            *d = Some((Vec::new(), None));
        }
        run
    }

    /// Come `starting_at`, con il passo prima di `step` superato all'istante `at`: una voce
    /// che arriva dopo con l'istante non oltre `at` lo riapre.
    pub fn starting_after_pass(
        now: Instant,
        setup: BenchSetup,
        identity: BenchIdentity,
        step: BenchStep,
        at: Instant,
    ) -> Self {
        let mut run = Self::starting_at(now, setup, identity, step);
        let before = run.index.checked_sub(1);
        if let Some(Some(last)) = before.and_then(|i| run.done_steps.get_mut(i)) {
            last.1 = Some(at);
        }
        run
    }

    /// La prova con i nove passi superati, senza misure.
    pub fn finished(now: Instant, setup: BenchSetup, identity: BenchIdentity) -> Self {
        let mut run = Self::from_index(now, setup, identity, STEPS.len());
        run.done_steps = std::array::from_fn(|_| Some((Vec::new(), None)));
        run
    }

    /// Come `finished`, con il passo 9 superato all'istante `at`: una voce che arriva dopo
    /// con l'istante non oltre `at` lo riapre.
    pub fn finished_at(
        now: Instant,
        setup: BenchSetup,
        identity: BenchIdentity,
        at: Instant,
    ) -> Self {
        let mut run = Self::finished(now, setup, identity);
        if let Some(last) = run.done_steps.last_mut().and_then(Option::as_mut) {
            last.1 = Some(at);
        }
        run
    }
}

#[cfg(test)]
mod tests;
