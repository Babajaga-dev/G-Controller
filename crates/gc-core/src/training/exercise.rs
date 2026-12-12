//! Il giudizio degli esercizi di addestramento (la parte pura): riceve i
//! campioni della telemetria uno alla volta e dice a che punto è la prova, la
//! chiude con un urto o con l'uscita dall'area e alla fine dà i punteggi.
//!
//! **Solo dati della telemetria.** Un campione porta solo quello che la scheda
//! ha mandato; quello che manca è `None` e non conta mai: nessun valore
//! ricordato o predefinito. Un intervallo fra due campioni si somma (secondi
//! dentro l'anello, secondi di volo) solo se i due campioni hanno una
//! posizione e sono distanti al più [`POSITION_STALE_S`]: oltre, la prova va
//! in pausa e lo dice ([`Fail::LinkStale`]) e quei secondi non contano.
//! Ripetizioni e tempi che tornano indietro sono ignorati. Nessun ingresso fa
//! panico.
//!
//! **Un buco di dati.** Dopo un buco oltre [`POSITION_STALE_S`] il tratto
//! riparte dalla posizione di ritorno: un ritorno dentro un solido (ingrossato
//! del raggio del drone) è un urto, uno oltre il confine è l'uscita dall'area
//! (lato severo); uno schianto a terra non si dichiara, perché la velocità non
//! si conosce. La finestra delle velocità verticali si svuota: un appoggio non
//! si giudica mai con velocità di prima del buco. Se all'appoggio la velocità
//! non c'è, l'esito è «non giudicabile»: la prova finisce non completa, con
//! [`Result::note`] che lo dice e la velocità «—» (né uno schianto né un
//! atterraggio morbido inventati).
//!
//! **Regole comuni** (dal NIST, ricerca §2): un urto o l'uscita dall'area
//! chiudono la prova; il tempo conta solo per una prova completa; non è una
//! gara. Un urto lo decide [`contact_timed`] sul tratto fra due campioni (non
//! sul solo punto), quindi un passo lungo attraverso un paletto è un urto. Un
//! appoggio a terra con la velocità verticale oltre la soglia di [`is_crash`]
//! è uno schianto. La posizione dell'urto è il punto in cui il centro del
//! drone entra nel solido ingrossato del suo raggio (la taglia vera del
//! drone, non il punto sulla superficie); la posizione dei solidi viene dal
//! mondo.
//!
//! **Che cosa conta.** Finché la scheda non è nel modo richiesto la prova è in
//! attesa ([`Phase::WaitingMode`]) e non conta niente; lo stesso se il pilota
//! esce dal modo a metà (i passi fatti restano). Prima del decollo un campione
//! con `armed == Some(false)` non conta. Dopo il decollo un disarmo chiude
//! sempre la prova: in aria è un fallimento ([`Fail::Disarmed`]); a terra (la
//! posizione a terra o la quota sotto [`LANDED_ALT_M`]) è un appoggio, giudicato
//! come gli altri. Il tempo comincia al decollo (la quota passa
//! [`AIRBORNE_ALT_M`]; l'intervallo del campione che la supera conta intero,
//! al più un passo di campione in più) e non conta i secondi passati fuori dal
//! modo richiesto, disarmati o in pausa: chi cambia modo non «ferma il
//! tempo» per questo, ma il tempo di una prova completa è quello di volo
//! contato, non l'orologio. Un appoggio dopo il decollo
//! chiude la prova: completa se è al passo dell'atterraggio (sulla piazzola,
//! se richiesto), incompleta altrimenti. L'appoggio lo dice la posizione a
//! terra o il flag `landed` con la quota sotto [`LANDED_ALT_M`] (il flag arriva
//! a 1 Hz e durante il decollo resta vero: da solo non basta).
//!
//! **Costanti.** Quelle che vengono dal piano sono dette «Dal piano» nel loro
//! commento (in `syllabus`); tutte le altre di questo file e di `syllabus` sono
//! **scelte del programma**, non verificate e da portare nel `DESIGN.md`
//! (soglie di quota, freschezza della posizione, finestra dell'appoggio, modo
//! di fabbrica AltHold in attesa della domanda 4 del proprietario). Il giudizio
//! non manda niente al veicolo. Un nuovo giudizio si fa con `Exercise::new`
//! («Ricomincia»): non si rimette in gioco uno già alimentato, perché il
//! campione dopo un salto di posizione sarebbe un tratto lungo e potrebbe
//! contare un urto.

use std::mem;

use super::collide::{contact, contact_timed, is_crash, Contact};
use super::route::{self, Goal, Route};
use super::syllabus::{
    course, Anchor, Guide, Kind, Step, ALT_TOLERANCE_M, HEADINGS, HEADING_TOLERANCE_DEG,
    RING_RADIUS_M, SLALOM_OFFSET_M, VIA_RADIUS_M,
};
use super::world::{Solid, World, DRONE_RADIUS_M, P3};
use crate::pilot::FlightMode;
use crate::text::it_fixed;

/// Dopo quanti secondi senza posizione la prova va in pausa. È la freschezza
/// della posizione della schermata di volo (spec §3.2). Scelta del programma
/// (non dal piano).
pub const POSITION_STALE_S: f64 = 2.0;
/// Quota, in metri sopra la terra, da cui si dice che il drone ha decollato.
/// Scelta del programma.
pub const AIRBORNE_ALT_M: f32 = 1.0;
/// Quota massima, in metri, a cui il flag «a terra» vale come appoggio. Scelta
/// del programma.
pub const LANDED_ALT_M: f32 = 0.3;
/// Il modo richiesto di fabbrica: AltHold (2), dove la documentazione di
/// ArduPilot dice di cominciare. Scelta provvisoria del programma, finché il
/// proprietario non risponde alla domanda 4 del piano; `Exercise::with_mode`
/// la cambia.
pub const DEFAULT_MODE: u32 = 2;

/// Vero se il modo `mode` della scheda vale per una prova che chiede `want`. Una prova in
/// Loiter si vola come sul drone vero: decollo e atterraggio in AltHold, gli spostamenti in
/// Loiter (che tiene il punto con il GPS); quindi con Loiter richiesto vale anche AltHold.
pub fn mode_counts(want: u32, mode: u32) -> bool {
    mode == want || (want == FlightMode::Loiter.number() && mode == FlightMode::AltHold.number())
}
/// Quanto indietro si guarda per la velocità verticale di un appoggio dato
/// dal solo flag (o da un disarmo vicino a terra), in secondi. Scelta del
/// programma. Il numero che ne viene è la discesa più veloce di
/// quell'ultimo secondo, non quella al contatto: lato severo (un atterraggio
/// che frena negli ultimi istanti risulta più duro del vero, mai più dolce).
const TOUCH_WINDOW_S: f64 = 1.0;

/// Gli esercizi, dal più facile (l'ordine è quello di `syllabus()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum ExerciseId {
    /// Decollo e hovering: 2 m dentro l'anello per 10 s, poi atterrare.
    TakeoffHover,
    /// Atterraggio di precisione: da 3 m sopra un segno a 5 m, sulla piazzola.
    PrecisionLanding,
    /// Le quattro direzioni del muso, ferme e poi con uno spostamento di 3 m.
    FourHeadings,
    /// Il quadrato di 10 m, due giri.
    Square10,
    /// L'otto attorno a due paletti, due giri.
    FigureEight,
    /// Lo slalom fra cinque paletti, andata e ritorno.
    Slalom,
    /// Sei porte a quote diverse in un giro chiuso.
    Gates,
}

/// Un campione della telemetria. Solo dati veri: `None` è «—».
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Sample {
    /// L'ora del campione in secondi, crescente.
    pub t: f64,
    /// La posizione in metri NED attorno alla piazzola, se la telemetria la dà.
    pub pos: Option<P3>,
    /// La prua in gradi (0 = nord, 90 = est), se la telemetria la dà.
    pub yaw_deg: Option<f32>,
    /// Il modo di volo (`custom_mode`), se noto.
    pub mode: Option<u32>,
    /// Se il drone è armato, se noto.
    pub armed: Option<bool>,
    /// Se la scheda dice che il drone è a terra, se noto.
    pub landed: Option<bool>,
}

/// A che punto è la prova.
#[derive(Debug, Clone, PartialEq)]
pub enum Phase {
    /// La scheda non è nel modo richiesto (`want`, `custom_mode`): non conta
    /// niente.
    WaitingMode { want: u32 },
    /// In corso, al passo `step` del percorso.
    Running { step: usize },
    /// Finita, con i punteggi.
    Done(Result),
    /// Chiusa da un urto, dall'uscita dall'area o da un disarmo in aria,
    /// oppure in pausa per i dati scaduti ([`Fail::LinkStale`]: torna in corso con la posizione).
    Failed(Fail),
}

impl Phase {
    /// Vero a prova chiusa: finita, con un urto, fuori dall'area o disarmata in volo. La
    /// pausa per i dati scaduti ([`Fail::LinkStale`]) non è chiusa: torna in corso.
    pub fn is_closed(&self) -> bool {
        matches!(
            self,
            Phase::Done(_) | Phase::Failed(Fail::Crash { .. } | Fail::OutOfBounds | Fail::Disarmed)
        )
    }
}

/// Perché una prova è chiusa o ferma.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Fail {
    /// Un urto: il drone ha toccato un solido o la terra a velocità di
    /// schianto, nel punto `at`.
    Crash { at: P3 },
    /// Il drone è uscito dal quadrato dell'area.
    OutOfBounds,
    /// Nessuna posizione da più di [`POSITION_STALE_S`]: la prova è in pausa e
    /// non conta niente, finché la posizione non torna.
    LinkStale,
    /// La scheda ha disarmato il drone in aria, dopo il decollo.
    Disarmed,
}

impl Fail {
    /// Il testo per il pilota, in italiano.
    pub fn text(&self) -> &'static str {
        match self {
            Fail::Crash { .. } => "Urto: prova finita",
            Fail::OutOfBounds => "Fuori dall'area",
            Fail::LinkStale => "Posizione scaduta: prova in pausa",
            Fail::Disarmed => "Disarmato in volo: prova finita",
        }
    }
}

/// L'esito di una prova finita.
#[derive(Debug, Clone, PartialEq)]
pub struct Result {
    /// I punteggi, nome e valore già scritti all'italiana («—» se manca il
    /// dato).
    pub scores: Vec<(String, String)>,
    /// Vero se la prova è stata portata a termine come chiede l'esercizio.
    pub complete: bool,
    /// Dal decollo alla fine, in secondi: solo per una prova completa.
    pub elapsed_s: Option<f32>,
    /// Perché l'esito non si può giudicare, in italiano: l'appoggio senza una
    /// velocità verticale vera (dati mancanti) non è né schianto né
    /// atterraggio morbido, e la prova non è completa.
    pub note: Option<&'static str>,
}

/// Una somma con il suo massimo, per gli scarti.
#[derive(Debug, Clone, Copy, Default)]
struct Acc {
    sum: f64,
    n: u32,
    max: f32,
}

impl Acc {
    fn add(&mut self, v: f32) {
        if v.is_finite() {
            self.sum += f64::from(v);
            self.n += 1;
            self.max = self.max.max(v);
        }
    }

    fn mean(&self) -> Option<f32> {
        (self.n > 0).then(|| (self.sum / f64::from(self.n)) as f32)
    }

    fn max(&self) -> Option<f32> {
        (self.n > 0).then_some(self.max)
    }
}

/// Scarto tipico di una serie di valori (Welford).
#[derive(Debug, Clone, Copy, Default)]
struct Spread {
    n: u32,
    mean: f64,
    m2: f64,
}

impl Spread {
    fn add(&mut self, v: f32) {
        if v.is_finite() {
            self.n += 1;
            let d = f64::from(v) - self.mean;
            self.mean += d / f64::from(self.n);
            self.m2 += d * (f64::from(v) - self.mean);
        }
    }

    fn deviation(&self) -> Option<f32> {
        (self.n >= 2).then(|| (self.m2 / f64::from(self.n)).sqrt() as f32)
    }
}

/// Quanto è stato fatto nelle soste di uno stesso nome.
#[derive(Debug, Clone)]
struct Group {
    name: &'static str,
    inside_s: f64,
    total_s: f64,
}

/// Lo stato del passo corrente.
#[derive(Debug, Clone, Copy, Default)]
struct StepState {
    inside_s: f64,
    total_s: f64,
    was_inside: bool,
    entered: bool,
}

#[derive(Debug, Clone, Copy)]
struct Touch {
    dist_m: Option<f32>,
    /// La velocità verticale all'appoggio: quella del contatto, o (appoggio dato
    /// dal flag o da un disarmo) la discesa più veloce dell'ultimo secondo;
    /// `None` se non si conosce.
    vz: Option<f32>,
    on_pad: Option<bool>,
}

#[derive(Debug, Clone, Default)]
struct Stats {
    groups: Vec<Group>,
    /// Scarto dal centro e quota durante le soste, dopo il primo ingresso.
    hold_dev: Option<f32>,
    alt_max: Option<f32>,
    alt_min: Option<f32>,
    dev: Acc,
    head: Acc,
    speed: Spread,
    legs: Vec<f32>,
    arrivals: Vec<f32>,
    /// Per ogni paletto passato: dal lato giusto, e di quanto dal punto ideale.
    poles: Vec<(bool, f32)>,
    gates_passed: usize,
    out_of_order: usize,
    touch: Option<Touch>,
    /// Quanti urti contro un paletto (al più uno: l'urto chiude la prova).
    pole_hits: usize,
}

/// Una prova in corso. Si crea con [`Exercise::new`] e si alimenta con
/// [`Exercise::feed`].
#[derive(Debug, Clone)]
pub struct Exercise {
    id: ExerciseId,
    world: World,
    want: u32,
    steps: Vec<Step>,
    step: usize,
    state: StepState,
    phase: Phase,
    /// La fase che la pausa per i dati scaduti ha fermato.
    resume: Option<Phase>,
    stats: Stats,
    first_t: Option<f64>,
    last_t: Option<f64>,
    last_pos: Option<P3>,
    last_pos_t: Option<f64>,
    /// L'ultimo campione contato (ora e posizione): da lì al prossimo corre
    /// un intervallo da sommare.
    prev: Option<(f64, P3)>,
    airborne: bool,
    air_s: f64,
    mark_air: f64,
    anchor: Option<P3>,
    /// Le velocità verticali dell'ultimo secondo (ora, m/s verso il basso).
    window: Vec<(f64, f32)>,
}

impl Exercise {
    /// Una prova nuova nel mondo dato, in attesa del modo richiesto
    /// ([`DEFAULT_MODE`]). Il mondo è di solito `world_for(id)`; i passi che
    /// nominano un solido (porte, paletti) lo cercano lì e, se non c'è, non si
    /// superano mai.
    pub fn new(id: ExerciseId, world: &World) -> Exercise {
        Exercise {
            id,
            world: world.clone(),
            want: DEFAULT_MODE,
            steps: course(id),
            step: 0,
            state: StepState::default(),
            phase: Phase::WaitingMode { want: DEFAULT_MODE },
            resume: None,
            stats: Stats::default(),
            first_t: None,
            last_t: None,
            last_pos: None,
            last_pos_t: None,
            prev: None,
            airborne: false,
            air_s: 0.0,
            mark_air: 0.0,
            anchor: None,
            window: Vec::new(),
        }
    }

    /// Cambia il modo richiesto (da usare prima del primo campione).
    pub fn with_mode(mut self, want: u32) -> Exercise {
        self.want = want;
        if let Phase::WaitingMode { want: w } = &mut self.phase {
            *w = want;
        }
        self
    }

    /// Quale esercizio è.
    pub fn id(&self) -> ExerciseId {
        self.id
    }

    /// A che punto è la prova.
    pub fn phase(&self) -> &Phase {
        &self.phase
    }

    /// Il percorso dell'esercizio e la meta del passo in corso, come punti per chi li
    /// disegna ([`Route`]). La meta c'è mentre la prova aspetta il modo, corre o è in
    /// pausa per i dati scaduti (il passo si conserva); a prova chiusa no.
    pub fn route(&self) -> Route {
        let live = match (&self.phase, &self.resume) {
            (Phase::Failed(Fail::LinkStale), Some(back)) => back,
            (phase, _) => phase,
        };
        let pending =
            matches!(live, Phase::WaitingMode { .. } | Phase::Running { .. }).then_some(self.step);
        route::route(&self.steps, &self.world, pending)
    }

    /// Che cosa chiede il passo in corso (punto, quota, prua, sosta), in sola lettura, per
    /// chi consiglia i comandi ([`hint`](super::hint)). C'è mentre la prova aspetta il
    /// modo, corre o è in pausa per i dati scaduti (il passo si conserva), come la meta
    /// di [`Exercise::route`]; a prova chiusa no. Non cambia il giudizio.
    pub fn goal(&self) -> Option<Goal> {
        let live = match (&self.phase, &self.resume) {
            (Phase::Failed(Fail::LinkStale), Some(back)) => back,
            (phase, _) => phase,
        };
        matches!(live, Phase::WaitingMode { .. } | Phase::Running { .. })
            .then(|| self.steps.get(self.step))
            .flatten()
            .map(|step| route::goal_of(step, &self.world))
    }

    /// I secondi di volo contati finora (dal decollo), per chi li mostra mentre
    /// la prova è in corso.
    pub fn air_s(&self) -> f32 {
        self.air_s as f32
    }

    /// Dà alla prova il campione successivo e dice a che punto è. Un campione
    /// con l'ora non finita, ripetuta o passata è ignorato; a prova chiusa
    /// (urto, uscita, finita) niente la cambia più.
    pub fn feed(&mut self, s: &Sample) -> &Phase {
        if self.phase.is_closed() || !s.t.is_finite() || self.last_t.is_some_and(|l| s.t <= l) {
            return &self.phase;
        }
        let first_t = *self.first_t.get_or_insert(s.t);
        self.last_t = Some(s.t);
        match s.pos.filter(P3::is_finite) {
            Some(pos) => self.take(s, pos),
            None => {
                if s.t - self.last_pos_t.unwrap_or(first_t) > POSITION_STALE_S {
                    self.pause();
                }
            }
        }
        &self.phase
    }

    fn pause(&mut self) {
        self.prev = None;
        self.window.clear();
        if self.resume.is_none() {
            let paused = mem::replace(&mut self.phase, Phase::Failed(Fail::LinkStale));
            self.resume = Some(paused);
        }
    }

    fn fail(&mut self, why: Fail) {
        self.resume = None;
        self.phase = Phase::Failed(why);
    }

    /// Il punto del tratto in cui comincia il contatto: cerca per bisezione il
    /// primo istante da cui il tratto accorciato tocca.
    fn impact_point(&self, from: P3, to: P3) -> P3 {
        let at = |f: f32| {
            P3::new(
                from.n + (to.n - from.n) * f,
                from.e + (to.e - from.e) * f,
                from.d + (to.d - from.d) * f,
            )
        };
        let (mut lo, mut hi) = (0.0_f32, 1.0_f32);
        for _ in 0..24 {
            let mid = (lo + hi) / 2.0;
            if matches!(contact(&self.world, from, at(mid)), Contact::None) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        at(hi)
    }

    /// Un campione con una posizione valida.
    fn take(&mut self, s: &Sample, pos: P3) {
        let fresh = self
            .last_pos_t
            .is_some_and(|lp| s.t - lp <= POSITION_STALE_S);
        if let Some(back) = self.resume.take() {
            self.phase = back;
        }
        if !fresh {
            // Le velocità di prima di un buco non sono di adesso.
            self.window.clear();
        }
        let from = if fresh { self.last_pos } else { None }.unwrap_or(pos);
        let dt = if fresh {
            self.last_pos_t.map(|lp| s.t - lp)
        } else {
            None
        };
        self.last_pos = Some(pos);
        self.last_pos_t = Some(s.t);

        // Gli urti non guardano il modo: valgono sempre.
        let ground = match contact_timed(&self.world, from, pos, dt.map_or(1.0, |d| d as f32)) {
            Contact::None => None,
            Contact::Solid(i) => {
                if matches!(self.world.solids.get(i), Some(Solid::Pole { .. })) {
                    self.stats.pole_hits += 1;
                }
                let at = self.impact_point(from, pos);
                return self.fail(Fail::Crash { at });
            }
            Contact::OutOfBounds => return self.fail(Fail::OutOfBounds),
            Contact::Ground { vz } => {
                // Senza un intervallo vero la velocità non si conosce: non si
                // inventa uno schianto e non si inventa un valore.
                if dt.is_some() && is_crash(vz) {
                    let at = self.impact_point(from, pos);
                    return self.fail(Fail::Crash { at });
                }
                Some(dt.map(|_| vz))
            }
        };

        if self.airborne && s.armed == Some(false) {
            // Dopo il decollo un disarmo chiude sempre la prova, in qualunque
            // modo: il tratto fino a qui conta per la velocità d'appoggio.
            self.prev = None;
            if let Some(dt) = dt {
                self.remember_descent(s.t, from, pos, dt);
            }
            return self.disarmed(s.t, pos, ground);
        }
        if !s.mode.is_some_and(|m| mode_counts(self.want, m)) {
            if matches!(self.phase, Phase::Running { .. }) {
                self.phase = Phase::WaitingMode { want: self.want };
            }
            self.prev = None;
            return;
        }
        if matches!(self.phase, Phase::WaitingMode { .. }) {
            self.phase = Phase::Running { step: self.step };
        }
        if s.armed == Some(false) {
            self.prev = None;
            return;
        }

        let alt = -pos.d;
        if alt >= AIRBORNE_ALT_M {
            self.airborne = true;
        }
        let seg = if fresh { self.prev } else { None }.map(|(t0, p0)| (p0, s.t - t0));
        self.prev = Some((s.t, pos));
        if let Some((p0, dt)) = seg {
            self.record_motion(s.t, p0, pos, dt);
        }
        let down_by_flag = s.landed == Some(true) && alt <= LANDED_ALT_M;
        if self.airborne && (ground.is_some() || down_by_flag) {
            let vz = ground.flatten().or_else(|| self.window_vz(s.t));
            return self.touchdown(pos, vz);
        }
        let yaw = s.yaw_deg.filter(|y| y.is_finite());
        self.run_step(pos, yaw, seg);
    }

    /// Somma l'intervallo e ricorda la velocità verticale dell'ultimo secondo.
    fn record_motion(&mut self, t: f64, p0: P3, pos: P3, dt: f64) {
        if self.airborne {
            self.air_s += dt;
            self.state.total_s += dt;
        }
        self.remember_descent(t, p0, pos, dt);
    }

    /// Ricorda la velocità verticale del tratto da `p0` a `pos` (`dt` > 0).
    fn remember_descent(&mut self, t: f64, p0: P3, pos: P3, dt: f64) {
        let vz = ((f64::from(pos.d) - f64::from(p0.d)) / dt) as f32;
        self.window.retain(|(wt, _)| t - wt <= TOUCH_WINDOW_S);
        self.window.push((t, vz));
    }

    /// La discesa più veloce dell'ultimo secondo prima di `now`, in m/s verso
    /// il basso; `None` se la finestra non ha campioni di quel secondo.
    fn window_vz(&self, now: f64) -> Option<f32> {
        self.window
            .iter()
            .filter(|(wt, _)| now - wt <= TOUCH_WINDOW_S)
            .map(|(_, v)| *v)
            .reduce(f32::max)
            .map(|v| v.max(0.0))
    }

    /// Un campione disarmato dopo il decollo: a terra (contatto con la terra o
    /// quota sotto [`LANDED_ALT_M`]) è un appoggio, in aria è un fallimento.
    fn disarmed(&mut self, t: f64, pos: P3, ground: Option<Option<f32>>) {
        if ground.is_some() || -pos.d <= LANDED_ALT_M {
            let vz = ground.flatten().or_else(|| self.window_vz(t));
            self.touchdown(pos, vz);
        } else {
            self.fail(Fail::Disarmed);
        }
    }

    /// Centro e raggio della prima piazzola del mondo.
    fn pad(&self) -> Option<([f32; 2], f32)> {
        self.world.solids.iter().find_map(|s| match *s {
            Solid::Pad { at, radius } if s.is_valid() => Some(([at.n, at.e], radius)),
            _ => None,
        })
    }

    fn touchdown(&mut self, pos: P3, vz: Option<f32>) {
        if vz.is_some_and(is_crash) {
            return self.fail(Fail::Crash { at: pos });
        }
        let land = match self.steps.get(self.step).map(|s| s.kind) {
            Some(Kind::Land { on_pad }) => Some(on_pad),
            _ => None,
        };
        let pad = self.pad();
        let on_pad = pad.map(|(c, r)| dist(pos, c) <= r);
        self.stats.touch = Some(Touch {
            dist_m: pad.map(|(c, _)| dist(pos, c)),
            vz,
            on_pad,
        });
        // Senza una velocità vera non si sa se è stato un appoggio o uno
        // schianto: l'esito non si giudica e non si dà per riuscito.
        let judged = vz.is_some();
        let complete = judged
            && match land {
                Some(true) => on_pad == Some(true),
                Some(false) => true,
                None => false,
            };
        let note = (!judged).then_some("Appoggio non giudicabile: dati mancanti");
        self.finish(complete, note);
    }

    fn finish(&mut self, complete: bool, note: Option<&'static str>) {
        self.resume = None;
        self.phase = Phase::Done(Result {
            scores: self.scores(),
            complete,
            elapsed_s: complete.then_some(self.air_s as f32),
            note,
        });
    }

    fn advance(&mut self) {
        self.step += 1;
        self.state = StepState::default();
        self.mark_air = self.air_s;
        if self.step >= self.steps.len() {
            let complete = self.stats.poles.iter().all(|(ok, _)| *ok);
            self.finish(complete, None);
        } else {
            self.phase = Phase::Running { step: self.step };
        }
    }

    /// Un campione contato dentro il passo corrente. `seg` è il campione
    /// contato prima e l'intervallo da allora.
    fn run_step(&mut self, pos: P3, yaw: Option<f32>, seg: Option<(P3, f64)>) {
        if !self.airborne {
            return;
        }
        let Some(step) = self.steps.get(self.step).copied() else {
            return;
        };
        match step.kind {
            Kind::Stop { .. } => self.run_stop(&step, pos, yaw, seg),
            Kind::Via { at } => self.run_via(&step, at, pos, yaw, seg),
            Kind::Gate { solid } => self.run_gate(solid, seg, pos),
            Kind::Pole { solid, side, east } => self.run_pole(solid, (side, east), seg, pos),
            Kind::Land { .. } => {}
        }
    }

    /// Scarto dalla guida e dalla prua, per un campione contato.
    fn follow_guide(&mut self, step: &Step, pos: P3, yaw: Option<f32>) {
        if let Some(d) = guide_dev(step.guide, pos) {
            self.stats.dev.add(d);
        }
        if step.follow {
            if let (Some(y), Some(h)) = (yaw, guide_heading(step.guide, pos)) {
                self.stats.head.add(ang_diff(y, h));
            }
        }
    }

    fn run_stop(&mut self, step: &Step, pos: P3, yaw: Option<f32>, seg: Option<(P3, f64)>) {
        let Kind::Stop {
            at,
            alt: want_alt,
            secs,
            face,
            group,
        } = step.kind
        else {
            return;
        };
        let off = dist(pos, at);
        let alt = -pos.d;
        let in_ring = off <= RING_RADIUS_M && (alt - want_alt).abs() <= ALT_TOLERANCE_M;
        let face_ok =
            face.is_none_or(|f| yaw.is_some_and(|y| ang_diff(y, f) <= HEADING_TOLERANCE_DEG));
        let inside = in_ring && face_ok;
        if seg.is_some() && !self.state.entered {
            self.follow_guide(step, pos, yaw);
        }
        if in_ring && !self.state.entered {
            self.state.entered = true;
            if !matches!(step.guide, Guide::None) {
                self.stats.legs.push((self.air_s - self.mark_air) as f32);
            }
        }
        if self.state.entered {
            let s = &mut self.stats;
            s.hold_dev = Some(s.hold_dev.map_or(off, |m| m.max(off)));
            s.alt_max = Some(s.alt_max.map_or(alt, |m| m.max(alt)));
            s.alt_min = Some(s.alt_min.map_or(alt, |m| m.min(alt)));
        }
        if inside && self.state.was_inside {
            if let Some((_, dt)) = seg {
                self.state.inside_s += dt;
            }
        }
        self.state.was_inside = inside;
        if self.state.inside_s >= secs {
            self.close_group(group);
            match step.anchor {
                Anchor::Start => self.anchor = Some(pos),
                Anchor::Arrive => {
                    if let Some(a) = self.anchor {
                        self.stats.arrivals.push(dist(pos, [a.n, a.e]));
                    }
                }
                Anchor::None => {}
            }
            self.advance();
        }
    }

    fn close_group(&mut self, name: &'static str) {
        let (inside_s, total_s) = (self.state.inside_s, self.state.total_s);
        match self.stats.groups.iter_mut().find(|g| g.name == name) {
            Some(g) => {
                g.inside_s += inside_s;
                g.total_s += total_s;
            }
            None => self.stats.groups.push(Group {
                name,
                inside_s,
                total_s,
            }),
        }
    }

    fn run_via(
        &mut self,
        step: &Step,
        at: [f32; 2],
        pos: P3,
        yaw: Option<f32>,
        seg: Option<(P3, f64)>,
    ) {
        let Some((p0, dt)) = seg else {
            return;
        };
        self.follow_guide(step, pos, yaw);
        // La velocità si conta solo lungo la guida: il trasferimento di
        // avvicinamento (passo senza guida) non è parte del percorso.
        if !matches!(step.guide, Guide::None) {
            let speed = f64::from(dist(pos, [p0.n, p0.e])) / dt;
            self.stats.speed.add(speed as f32);
        }
        if seg_point_dist([p0.n, p0.e], [pos.n, pos.e], at) <= VIA_RADIUS_M {
            self.advance();
        }
    }

    fn run_gate(&mut self, solid: usize, seg: Option<(P3, f64)>, pos: P3) {
        let Some((p0, _)) = seg else {
            return;
        };
        let later: Vec<usize> = self
            .steps
            .iter()
            .skip(self.step + 1)
            .filter_map(|s| match s.kind {
                Kind::Gate { solid } => Some(solid),
                _ => None,
            })
            .collect();
        self.stats.out_of_order += later
            .into_iter()
            .filter(|g| self.crosses(*g, p0, pos))
            .count();
        if self.crosses(solid, p0, pos) {
            self.stats.gates_passed += 1;
            self.advance();
        }
    }

    fn crosses(&self, solid: usize, a: P3, b: P3) -> bool {
        match self.world.solids.get(solid) {
            Some(g @ Solid::Gate { .. }) => crosses_gate(g, a, b),
            _ => false,
        }
    }

    fn run_pole(
        &mut self,
        solid: usize,
        (side, east): (f32, bool),
        seg: Option<(P3, f64)>,
        pos: P3,
    ) {
        let Some((p0, _)) = seg else {
            return;
        };
        let Some(&pole @ Solid::Pole { at, height, .. }) = self.world.solids.get(solid) else {
            return;
        };
        // La linea dei paletti corre da ovest a est: si passa il paletto quando
        // il tratto attraversa il suo est, nel verso del passo.
        let crossing = if east {
            p0.e < at.e && pos.e >= at.e
        } else {
            p0.e > at.e && pos.e <= at.e
        };
        if !pole.is_valid() || !crossing {
            return;
        }
        let f = (at.e - p0.e) / (pos.e - p0.e);
        let n = p0.n + f * (pos.n - p0.n);
        let alt = -(p0.d + f * (pos.d - p0.d));
        let over = alt > height + DRONE_RADIUS_M;
        let right = !over && (n - at.n) * side > 0.0;
        self.stats
            .poles
            .push((right, (n - (at.n + side * SLALOM_OFFSET_M)).abs()));
        self.advance();
    }

    /// I punteggi di adesso: a prova in corso sono il giudizio che si sta
    /// formando, a prova finita quelli del risultato. Il dato che manca è «—».
    pub fn scores(&self) -> Vec<(String, String)> {
        let st = &self.stats;
        let mut out: Vec<(String, String)> = Vec::new();
        let mut add = |label: &str, value: String| out.push((label.to_string(), value));
        let vz = |t: Option<&Touch>| unit(t.and_then(|t| t.vz), 1, "m/s");
        match self.id {
            ExerciseId::TakeoffHover => {
                add("Dentro l'anello", self.group_text("Anello", " di volo"));
                add("Scarto massimo dal centro", unit(st.hold_dev, 1, "m"));
                add("Quota massima", unit(st.alt_max, 1, "m"));
                add("Quota minima", unit(st.alt_min, 1, "m"));
                add("Velocità verticale all'appoggio", vz(st.touch.as_ref()));
            }
            ExerciseId::PrecisionLanding => {
                let t = st.touch.as_ref();
                add(
                    "Distanza dal centro",
                    unit(t.and_then(|t| t.dist_m).map(|m| m * 100.0), 0, "cm"),
                );
                add("Velocità verticale all'appoggio", vz(t));
                let on_pad = match t.and_then(|t| t.on_pad) {
                    Some(true) => "sì",
                    Some(false) => "no",
                    None => "—",
                };
                add("Appoggio sulla piazzola", on_pad.to_string());
            }
            ExerciseId::FourHeadings => {
                for (name, _) in HEADINGS {
                    add(name, self.group_text(name, ""));
                }
            }
            ExerciseId::Square10 => {
                add("Scarto medio dal lato", unit(st.dev.mean(), 1, "m"));
                add("Scarto massimo dal lato", unit(st.dev.max(), 1, "m"));
                add("Tempo fra gli angoli", list(&st.legs, 1, "s"));
                add("Scarto fra partenza e arrivo", list(&st.arrivals, 1, "m"));
                add("Scarto del muso", degrees(st.head.mean()));
            }
            ExerciseId::FigureEight => {
                add("Scarto medio dal percorso", unit(st.dev.mean(), 1, "m"));
                add("Scarto massimo dal percorso", unit(st.dev.max(), 1, "m"));
                let steadiness = match st.speed.deviation() {
                    Some(d) => format!("± {}", unit(Some(d), 1, "m/s")),
                    None => "—".to_string(),
                };
                add("Regolarità della velocità", steadiness);
                add("Scarto del muso", degrees(st.head.mean()));
                let hits = match self.last_pos_t {
                    Some(_) => st.pole_hits.to_string(),
                    None => "—".to_string(),
                };
                add("Paletti toccati", hits);
            }
            ExerciseId::Slalom => {
                let total = self
                    .steps
                    .iter()
                    .filter(|s| matches!(s.kind, Kind::Pole { .. }))
                    .count();
                let right = st.poles.iter().filter(|(ok, _)| *ok).count();
                add("Paletti dal lato giusto", format!("{right} su {total}"));
                let mut offs = Acc::default();
                for (_, o) in &st.poles {
                    offs.add(*o);
                }
                add(
                    "Scarto medio dal passaggio ideale",
                    unit(offs.mean(), 1, "m"),
                );
            }
            ExerciseId::Gates => {
                let total = self
                    .steps
                    .iter()
                    .filter(|s| matches!(s.kind, Kind::Gate { .. }))
                    .count();
                add("Porte passate", format!("{} su {total}", st.gates_passed));
                add("Fuori ordine", st.out_of_order.to_string());
            }
        }
        out
    }

    /// «secondi dentro su secondi totali» di un gruppo di soste, comprese
    /// quelle in corso; «—» se non è ancora cominciato.
    fn group_text(&self, name: &str, tail: &str) -> String {
        let (mut inside, mut total) = (0.0, 0.0);
        for g in self.stats.groups.iter().filter(|g| g.name == name) {
            inside += g.inside_s;
            total += g.total_s;
        }
        if let Some(Step {
            kind: Kind::Stop { group, .. },
            ..
        }) = self.steps.get(self.step)
        {
            if *group == name {
                inside += self.state.inside_s;
                total += self.state.total_s;
            }
        }
        if total <= 0.0 {
            return "—".to_string();
        }
        format!(
            "{} s su {} s{tail}",
            it_fixed(Some(inside), 1),
            it_fixed(Some(total), 1)
        )
    }
}

/// Distanza orizzontale fra un punto e un altro (nord, est).
fn dist(p: P3, at: [f32; 2]) -> f32 {
    (p.n - at[0]).hypot(p.e - at[1])
}

/// Distanza del punto `p` dal segmento da `a` a `b` (nord, est).
fn seg_point_dist(a: [f32; 2], b: [f32; 2], p: [f32; 2]) -> f32 {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let len2 = dx * dx + dy * dy;
    let f = if len2 > 0.0 {
        (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / len2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    (p[0] - (a[0] + f * dx)).hypot(p[1] - (a[1] + f * dy))
}

/// La differenza fra due prue, in gradi, da 0 a 180.
fn ang_diff(a: f32, b: f32) -> f32 {
    ((a - b + 180.0).rem_euclid(360.0) - 180.0).abs()
}

/// Lo scarto dalla guida, in metri; `None` senza guida.
fn guide_dev(g: Guide, p: P3) -> Option<f32> {
    match g {
        Guide::None => None,
        Guide::Line { from, to } => Some(seg_point_dist(from, to, [p.n, p.e])),
        Guide::Arc { center, radius, .. } => Some((dist(p, center) - radius).abs()),
    }
}

/// La prua che segue la guida nel punto `p`, in gradi.
fn guide_heading(g: Guide, p: P3) -> Option<f32> {
    let (tn, te) = match g {
        Guide::None => return None,
        Guide::Line { from, to } => (to[0] - from[0], to[1] - from[1]),
        Guide::Arc {
            center, increasing, ..
        } => {
            let a = (p.e - center[1]).atan2(p.n - center[0]);
            let (s, c) = a.sin_cos();
            if increasing {
                (-s, c)
            } else {
                (s, -c)
            }
        }
    };
    (tn != 0.0 || te != 0.0).then(|| te.atan2(tn).to_degrees())
}

/// Vero se il tratto da `a` a `b` attraversa l'apertura della porta `g` nel suo
/// verso (da dietro a davanti).
fn crosses_gate(g: &Solid, a: P3, b: P3) -> bool {
    let Solid::Gate {
        at,
        yaw,
        width,
        height,
        ..
    } = *g
    else {
        return false;
    };
    if !g.is_valid() {
        return false;
    }
    let (s, c) = yaw.sin_cos();
    let local = |p: P3| {
        let (n, e, d) = (p.n - at.n, p.e - at.e, p.d - at.d);
        (-s * n + c * e, c * n + s * e, -d)
    };
    let ((ua, wa, za), (ub, wb, zb)) = (local(a), local(b));
    if !(wa < 0.0 && wb >= 0.0) {
        return false;
    }
    let f = -wa / (wb - wa);
    let (u, z) = (ua + f * (ub - ua), za + f * (zb - za));
    u.abs() <= width / 2.0 && z.abs() <= height / 2.0
}

/// Un numero con la sua unità; «—» da solo se manca o non è finito.
fn unit(v: Option<f32>, decimals: usize, unit: &str) -> String {
    match v.filter(|v| v.is_finite()) {
        Some(v) => format!("{} {unit}", it_fixed(Some(f64::from(v)), decimals)),
        None => "—".to_string(),
    }
}

fn degrees(v: Option<f32>) -> String {
    match v.filter(|v| v.is_finite()) {
        Some(v) => format!("{}°", it_fixed(Some(f64::from(v)), 1)),
        None => "—".to_string(),
    }
}

/// Più valori con la stessa unità, separati da «;»; «—» se non ce n'è nessuno.
fn list(values: &[f32], decimals: usize, unit_text: &str) -> String {
    if values.is_empty() {
        return "—".to_string();
    }
    values
        .iter()
        .map(|v| unit(Some(*v), decimals, unit_text))
        .collect::<Vec<_>>()
        .join("; ")
}

#[cfg(test)]
mod tests {
    use super::super::syllabus::{
        syllabus, world_for, EIGHT_CENTERS, HEADINGS, SLALOM_E, SLALOM_N, SQUARE,
    };
    use super::super::world::DRONE_RADIUS_M;
    use super::*;

    const DT: f64 = 0.5;

    /// Un pilota di prova: un punto che vola in linea retta a campioni di 0,5 s.
    struct Pilot {
        t: f64,
        n: f32,
        e: f32,
        alt: f32,
        yaw: f32,
        mode: u32,
        armed: bool,
    }

    impl Pilot {
        fn new() -> Pilot {
            Pilot {
                t: 0.0,
                n: 0.0,
                e: 0.0,
                alt: 0.0,
                yaw: 0.0,
                mode: DEFAULT_MODE,
                armed: true,
            }
        }

        fn sample(&self) -> Sample {
            Sample {
                t: self.t,
                pos: Some(P3::new(self.n, self.e, -self.alt)),
                yaw_deg: Some(self.yaw),
                mode: Some(self.mode),
                armed: Some(self.armed),
                landed: Some(self.alt <= 0.0),
            }
        }

        fn feed(&self, ex: &mut Exercise) {
            ex.feed(&self.sample());
        }

        /// Vola in linea retta verso il punto, a `speed` m/s, un campione ogni
        /// 0,5 s; l'ultimo cade esattamente sul punto.
        fn goto(&mut self, ex: &mut Exercise, n: f32, e: f32, alt: f32, speed: f32) {
            let (dn, de, da) = (n - self.n, e - self.e, alt - self.alt);
            let dist = (dn * dn + de * de + da * da).sqrt();
            let steps = ((dist / (speed * DT as f32)).ceil() as usize).max(1);
            let (n0, e0, a0) = (self.n, self.e, self.alt);
            for i in 1..=steps {
                let f = i as f32 / steps as f32;
                self.n = n0 + dn * f;
                self.e = e0 + de * f;
                self.alt = (a0 + da * f).max(0.0);
                self.t += DT;
                self.feed(ex);
            }
        }

        fn hold(&mut self, ex: &mut Exercise, secs: f64) {
            for _ in 0..(secs / DT).round() as usize {
                self.t += DT;
                self.feed(ex);
            }
        }
    }

    fn start(id: ExerciseId) -> (Exercise, Pilot) {
        let ex = Exercise::new(id, &world_for(id));
        let p = Pilot::new();
        let mut ex = ex;
        p.feed(&mut ex);
        (ex, p)
    }

    fn running(ex: &Exercise) -> usize {
        match ex.phase() {
            Phase::Running { step } => *step,
            other => panic!("non in corso: {other:?}"),
        }
    }

    fn done(ex: &Exercise) -> &Result {
        match ex.phase() {
            Phase::Done(r) => r,
            other => panic!("non finita: {other:?}"),
        }
    }

    fn score<'a>(scores: &'a [(String, String)], label: &str) -> &'a str {
        scores
            .iter()
            .find(|(k, _)| k == label)
            .map(|(_, v)| v.as_str())
            .unwrap_or_else(|| panic!("manca «{label}» in {scores:?}"))
    }

    // ---- 1. decollo e hovering -------------------------------------------

    #[test]
    fn hover_counts_only_seconds_inside_the_ring() {
        let (mut ex, mut p) = start(ExerciseId::TakeoffHover);
        p.goto(&mut ex, 0.0, 0.0, 2.0, 4.0);
        p.hold(&mut ex, 5.0);
        // Fuori dall'anello per 4 s: niente da contare.
        p.goto(&mut ex, 3.0, 0.0, 2.0, 6.0);
        p.hold(&mut ex, 4.0);
        // Il campione del rientro non somma: l'intervallo prima era fuori.
        p.goto(&mut ex, 0.0, 0.0, 2.0, 6.0);
        p.hold(&mut ex, 4.0);
        assert_eq!(running(&ex), 0, "9 s dentro non bastano");
        assert!(score(&ex.scores(), "Dentro l'anello").starts_with("9,0 s su "));
        p.hold(&mut ex, 1.0);
        assert_eq!(running(&ex), 1, "10 s dentro: la sosta è fatta");
        assert!(score(&ex.scores(), "Dentro l'anello").starts_with("10,0 s su "));
    }

    #[test]
    fn hover_wrong_altitude_does_not_count() {
        let (mut ex, mut p) = start(ExerciseId::TakeoffHover);
        p.goto(&mut ex, 0.0, 0.0, 3.0, 1.0);
        p.hold(&mut ex, 20.0);
        assert_eq!(
            running(&ex),
            0,
            "a 3 m si è fuori dalla fascia di 2 m ± 0,5"
        );
    }

    #[test]
    fn hover_scores_the_flight_and_the_landing() {
        let (mut ex, mut p) = start(ExerciseId::TakeoffHover);
        p.goto(&mut ex, 0.0, 0.0, 2.0, 4.0);
        p.hold(&mut ex, 2.0);
        // Un po' fuori centro, 0,6 m, e più basso di 0,3 m.
        p.goto(&mut ex, 0.6, 0.0, 1.7, 1.0);
        p.hold(&mut ex, 2.0);
        p.goto(&mut ex, 0.0, 0.0, 2.4, 1.0);
        p.hold(&mut ex, 7.0);
        p.goto(&mut ex, 0.0, 0.0, 0.0, 0.5);
        let r = done(&ex);
        assert!(r.complete);
        assert_eq!(score(&r.scores, "Scarto massimo dal centro"), "0,6 m");
        assert_eq!(score(&r.scores, "Quota massima"), "2,4 m");
        assert_eq!(score(&r.scores, "Quota minima"), "1,7 m");
        assert_eq!(
            score(&r.scores, "Velocità verticale all'appoggio"),
            "0,5 m/s"
        );
    }

    // ---- 2. atterraggio di precisione ------------------------------------

    fn fly_to_the_mark(ex: &mut Exercise, p: &mut Pilot) {
        p.goto(ex, 5.0, 0.0, 3.0, 2.0);
        p.hold(ex, 2.5);
    }

    #[test]
    fn landing_scores_the_distance_from_the_centre() {
        let (mut ex, mut p) = start(ExerciseId::PrecisionLanding);
        fly_to_the_mark(&mut ex, &mut p);
        assert_eq!(running(&ex), 1);
        p.goto(&mut ex, 0.3, 0.4, 3.0, 2.0);
        p.goto(&mut ex, 0.3, 0.4, 0.0, 0.5);
        let r = done(&ex);
        assert!(r.complete);
        assert_eq!(score(&r.scores, "Distanza dal centro"), "50 cm");
        assert_eq!(
            score(&r.scores, "Velocità verticale all'appoggio"),
            "0,5 m/s"
        );
        assert_eq!(score(&r.scores, "Appoggio sulla piazzola"), "sì");
    }

    #[test]
    fn landing_off_the_pad_is_not_complete() {
        let (mut ex, mut p) = start(ExerciseId::PrecisionLanding);
        fly_to_the_mark(&mut ex, &mut p);
        p.goto(&mut ex, 3.0, 0.0, 3.0, 2.0);
        p.goto(&mut ex, 3.0, 0.0, 0.0, 0.5);
        let r = done(&ex);
        assert!(!r.complete);
        assert_eq!(r.elapsed_s, None);
        assert_eq!(score(&r.scores, "Distanza dal centro"), "300 cm");
        assert_eq!(score(&r.scores, "Appoggio sulla piazzola"), "no");
    }

    #[test]
    fn a_landing_by_the_flag_uses_the_descent_before_it() {
        // La posizione non arriva mai a terra: lo dice il flag «a terra».
        let (mut ex, mut p) = start(ExerciseId::PrecisionLanding);
        fly_to_the_mark(&mut ex, &mut p);
        p.goto(&mut ex, 0.0, 0.0, 3.0, 2.0);
        p.goto(&mut ex, 0.0, 0.0, 0.5, 0.5);
        p.t += DT;
        p.alt = 0.2;
        let mut s = p.sample();
        s.landed = Some(true);
        ex.feed(&s);
        let r = done(&ex);
        assert!(r.complete);
        assert_eq!(
            score(&r.scores, "Velocità verticale all'appoggio"),
            "0,6 m/s"
        );
    }

    #[test]
    fn a_climb_with_a_stale_landed_flag_is_not_a_landing() {
        // Il flag «a terra» arriva a 1 Hz: durante il decollo resta vero.
        let (mut ex, mut p) = start(ExerciseId::TakeoffHover);
        for alt in [0.5, 1.0, 1.2] {
            p.t += DT;
            p.alt = alt;
            let mut s = p.sample();
            s.landed = Some(true);
            ex.feed(&s);
        }
        assert_eq!(running(&ex), 0);
    }

    // ---- 3. le quattro direzioni del muso --------------------------------

    #[test]
    fn four_headings_complete_when_each_direction_is_held() {
        let (mut ex, mut p) = start(ExerciseId::FourHeadings);
        p.goto(&mut ex, 0.0, 0.0, 2.0, 1.0);
        for (_, deg) in HEADINGS {
            p.yaw = deg;
            p.hold(&mut ex, 10.5);
        }
        assert_eq!(running(&ex), 4, "il primo giro è fatto");
        for (_, deg) in HEADINGS {
            p.yaw = deg;
            p.goto(&mut ex, 3.0, 0.0, 2.0, 3.0);
            p.hold(&mut ex, 3.5);
            p.goto(&mut ex, 0.0, 0.0, 2.0, 3.0);
            p.hold(&mut ex, 3.5);
        }
        let r = done(&ex);
        assert!(r.complete);
        assert!(r.elapsed_s.is_some());
        for (name, _) in HEADINGS {
            assert!(score(&r.scores, name).contains(" s su "), "{name}");
        }
    }

    #[test]
    fn four_headings_need_the_nose_where_asked() {
        let (mut ex, mut p) = start(ExerciseId::FourHeadings);
        p.goto(&mut ex, 0.0, 0.0, 2.0, 1.0);
        p.hold(&mut ex, 10.5);
        assert_eq!(running(&ex), 1);
        // Muso a destra invece che a sinistra: nessun secondo conta.
        p.yaw = 90.0;
        p.hold(&mut ex, 30.0);
        assert_eq!(running(&ex), 1);
        assert!(score(&ex.scores(), "Muso a sinistra").starts_with("0,0 s su "));
        // Un grado di scarto va bene, la prua che passa lo zero pure.
        p.yaw = 280.0;
        p.hold(&mut ex, 10.5);
        assert_eq!(running(&ex), 2);
    }

    #[test]
    fn an_unknown_yaw_does_not_count_for_a_heading() {
        let (mut ex, mut p) = start(ExerciseId::FourHeadings);
        p.goto(&mut ex, 0.0, 0.0, 2.0, 1.0);
        for _ in 0..40 {
            p.t += DT;
            let mut s = p.sample();
            s.yaw_deg = None;
            ex.feed(&s);
        }
        assert_eq!(running(&ex), 0);
    }

    // ---- 4. quadrato -------------------------------------------------------

    fn fly_the_square(ex: &mut Exercise, p: &mut Pilot, skip_second_lap: bool) {
        p.goto(ex, SQUARE[0][0], SQUARE[0][1], 2.0, 3.0);
        p.hold(ex, 3.0);
        for lap in 0..2 {
            if lap == 1 && skip_second_lap {
                return;
            }
            for k in 1..=4 {
                let (from, to) = (SQUARE[k - 1], SQUARE[k % 4]);
                if lap == 1 {
                    p.yaw = (to[1] - from[1]).atan2(to[0] - from[0]).to_degrees();
                }
                p.goto(ex, to[0], to[1], 2.0, 3.0);
                p.hold(ex, 3.0);
            }
        }
    }

    #[test]
    fn the_square_scores_the_sides_and_the_return() {
        let (mut ex, mut p) = start(ExerciseId::Square10);
        fly_the_square(&mut ex, &mut p, false);
        let r = done(&ex);
        assert!(r.complete);
        assert!(r.elapsed_s.is_some());
        assert_eq!(score(&r.scores, "Scarto medio dal lato"), "0,0 m");
        assert_eq!(score(&r.scores, "Scarto massimo dal lato"), "0,0 m");
        assert_eq!(
            score(&r.scores, "Scarto fra partenza e arrivo"),
            "0,0 m; 0,0 m"
        );
        assert_eq!(score(&r.scores, "Scarto del muso"), "0,0°");
        assert_eq!(
            score(&r.scores, "Tempo fra gli angoli")
                .matches(';')
                .count(),
            7
        );
    }

    #[test]
    fn the_square_sees_a_wide_side() {
        let (mut ex, mut p) = start(ExerciseId::Square10);
        let [n0, e0] = SQUARE[0];
        let [n1, e1] = SQUARE[1];
        p.goto(&mut ex, n0, e0, 2.0, 3.0);
        p.hold(&mut ex, 3.5);
        // Il primo lato passa 2 m a sud della sua linea.
        p.goto(&mut ex, n0 - 2.0, (e0 + e1) / 2.0, 2.0, 3.0);
        p.goto(&mut ex, n1, e1, 2.0, 3.0);
        let scores = ex.scores();
        let max = score(&scores, "Scarto massimo dal lato");
        assert!(max.starts_with("2,"), "scarto massimo {max}");
    }

    #[test]
    fn an_early_landing_ends_the_square_incomplete() {
        let (mut ex, mut p) = start(ExerciseId::Square10);
        fly_the_square(&mut ex, &mut p, true);
        p.goto(&mut ex, 0.0, 0.0, 2.0, 3.0);
        p.goto(&mut ex, 0.0, 0.0, 0.0, 0.5);
        let r = done(&ex);
        assert!(!r.complete);
        assert_eq!(r.elapsed_s, None);
    }

    // ---- 5. otto -----------------------------------------------------------

    /// L'incrocio dell'otto: il punto medio dei due centri.
    fn eight_cross() -> [f32; 2] {
        let [a, b] = EIGHT_CENTERS;
        [(a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0]
    }

    #[test]
    fn the_figure_eight_is_two_equal_laps_around_the_poles() {
        let (mut ex, mut p) = start(ExerciseId::FigureEight);
        let cross = eight_cross();
        let lap = [
            [11.0, 3.0],
            [8.0, 6.0],
            [5.0, 3.0],
            cross,
            [11.0, -3.0],
            [8.0, -6.0],
            [5.0, -3.0],
            cross,
        ];
        p.goto(&mut ex, 0.0, 0.0, 2.0, 1.0);
        p.goto(&mut ex, cross[0], cross[1], 2.0, 3.0);
        let mut from = cross;
        for _ in 0..2 {
            for to in lap {
                p.yaw = (to[1] - from[1]).atan2(to[0] - from[0]).to_degrees();
                p.goto(&mut ex, to[0], to[1], 2.0, 3.0);
                from = to;
            }
            assert!(matches!(ex.phase(), Phase::Running { .. } | Phase::Done(_)));
        }
        let r = done(&ex);
        assert!(r.complete);
        assert!(score(&r.scores, "Scarto medio dal percorso").ends_with(" m"));
        assert!(score(&r.scores, "Regolarità della velocità").starts_with("± "));
        assert_eq!(score(&r.scores, "Paletti toccati"), "0");
    }

    #[test]
    fn one_lap_of_the_eight_is_not_the_exercise() {
        let (mut ex, mut p) = start(ExerciseId::FigureEight);
        let cross = eight_cross();
        p.goto(&mut ex, 0.0, 0.0, 2.0, 1.0);
        for to in [cross, [11.0, 3.0], [8.0, 6.0], [5.0, 3.0], cross] {
            p.goto(&mut ex, to[0], to[1], 2.0, 3.0);
        }
        assert!(matches!(ex.phase(), Phase::Running { .. }));
    }

    // ---- 6. slalom ---------------------------------------------------------

    /// Il giro dello slalom dai punti dati (nord, est), con l'avvicinamento
    /// dall'ovest e il giro in fondo.
    fn fly_slalom(ex: &mut Exercise, p: &mut Pilot, out: [[f32; 2]; 5], back: [[f32; 2]; 5]) {
        let (n, w, east) = (SLALOM_N, SLALOM_E[0] - 2.0, SLALOM_E[4] + 2.0);
        p.goto(ex, 0.0, 0.0, 1.5, 1.0);
        p.goto(ex, n / 2.0, w, 1.5, 3.0);
        p.goto(ex, n + 1.5, w, 1.5, 3.0);
        for [n, e] in out {
            p.goto(ex, n, e, 1.5, 3.0);
        }
        for [n, e] in [[n + 1.5, east], [n - 1.5, east]] {
            p.goto(ex, n, e, 1.5, 3.0);
        }
        for [n, e] in back {
            p.goto(ex, n, e, 1.5, 3.0);
        }
    }

    /// Dove si passa il paletto `k`, a nord (`north`) o a sud.
    fn pass_at(k: usize, north: bool) -> [f32; 2] {
        [SLALOM_N + if north { 1.5 } else { -1.5 }, SLALOM_E[k]]
    }

    /// Il giro dell'andata: nord, sud, nord, sud, nord.
    fn out() -> [[f32; 2]; 5] {
        std::array::from_fn(|k| pass_at(k, k % 2 == 0))
    }

    /// Il ritorno: il lato opposto dell'andata, dall'ultimo paletto al primo.
    fn back() -> [[f32; 2]; 5] {
        std::array::from_fn(|i| pass_at(4 - i, (4 - i) % 2 != 0))
    }

    #[test]
    fn the_slalom_completes_with_every_pole_on_its_side() {
        let (mut ex, mut p) = start(ExerciseId::Slalom);
        fly_slalom(&mut ex, &mut p, out(), back());
        let r = done(&ex);
        assert!(r.complete);
        assert!(r.elapsed_s.is_some());
        assert_eq!(score(&r.scores, "Paletti dal lato giusto"), "10 su 10");
        assert_eq!(
            score(&r.scores, "Scarto medio dal passaggio ideale"),
            "0,0 m"
        );
    }

    #[test]
    fn the_slalom_needs_each_pole_on_its_side() {
        let (mut ex, mut p) = start(ExerciseId::Slalom);
        let mut out = out();
        out[2] = pass_at(2, false); // il terzo paletto dal lato sbagliato all'andata
        fly_slalom(&mut ex, &mut p, out, back());
        let r = done(&ex);
        assert!(!r.complete, "un lato sbagliato rende la prova non completa");
        assert_eq!(r.elapsed_s, None);
        assert_eq!(score(&r.scores, "Paletti dal lato giusto"), "9 su 10");
    }

    #[test]
    fn flying_over_a_pole_is_the_wrong_side() {
        let (mut ex, mut p) = start(ExerciseId::Slalom);
        p.goto(&mut ex, 0.0, 0.0, 4.0, 1.0);
        p.goto(&mut ex, SLALOM_N, SLALOM_E[0] - 2.0, 4.0, 3.0);
        p.goto(&mut ex, SLALOM_N, SLALOM_E[0], 4.0, 3.0);
        assert!(score(&ex.scores(), "Paletti dal lato giusto").starts_with("0 su"));
        assert_eq!(running(&ex), 1);
    }

    #[test]
    fn a_pole_crossed_out_of_turn_does_not_count() {
        let (mut ex, mut p) = start(ExerciseId::Slalom);
        p.goto(&mut ex, 0.0, 0.0, 1.5, 1.0);
        // Dal terzo paletto, verso est: il primo non è ancora passato.
        p.goto(&mut ex, SLALOM_N - 1.5, SLALOM_E[2] - 1.0, 1.5, 3.0);
        p.goto(&mut ex, SLALOM_N - 1.5, SLALOM_E[2] + 1.0, 1.5, 3.0);
        assert_eq!(running(&ex), 0);
    }

    // ---- 7. porte ------------------------------------------------------------

    /// Il centro di una porta e il suo verso di attraversamento.
    fn gate_pose(world: &World, i: usize) -> ([f32; 3], f32) {
        match world.solids[1 + i] {
            super::super::world::Solid::Gate { at, yaw, .. } => ([at.n, at.e, -at.d], yaw),
            other => panic!("non è una porta: {other:?}"),
        }
    }

    fn fly_gate(ex: &mut Exercise, p: &mut Pilot, world: &World, i: usize) {
        let ([n, e, alt], yaw) = gate_pose(world, i);
        let (tn, te) = (yaw.cos(), yaw.sin());
        p.goto(ex, n - 1.5 * tn, e - 1.5 * te, alt, 3.0);
        p.goto(ex, n + 1.5 * tn, e + 1.5 * te, alt, 3.0);
    }

    #[test]
    fn gates_are_flown_in_a_closed_lap() {
        let world = world_for(ExerciseId::Gates);
        let (mut ex, mut p) = start(ExerciseId::Gates);
        p.goto(&mut ex, 0.0, 0.0, 1.5, 1.0);
        for i in 0..6 {
            fly_gate(&mut ex, &mut p, &world, i);
        }
        let r = done(&ex);
        assert!(r.complete);
        assert!(r.elapsed_s.is_some());
        assert_eq!(score(&r.scores, "Porte passate"), "6 su 6");
        assert_eq!(score(&r.scores, "Fuori ordine"), "0");
    }

    #[test]
    fn gates_must_be_flown_in_order() {
        let world = world_for(ExerciseId::Gates);
        let (mut ex, mut p) = start(ExerciseId::Gates);
        p.goto(&mut ex, 0.0, 0.0, 1.5, 1.0);
        fly_gate(&mut ex, &mut p, &world, 0);
        assert_eq!(running(&ex), 1);
        // La terza prima della seconda: non conta e si dice.
        fly_gate(&mut ex, &mut p, &world, 2);
        assert_eq!(running(&ex), 1);
        assert_eq!(score(&ex.scores(), "Fuori ordine"), "1");
        // Si torna al centro (senza ripassare dalla terza porta) e si rifà bene.
        p.goto(&mut ex, 0.0, 0.0, 1.5, 3.0);
        // Dritto dal centro alla porta tagliarebbe la sua trave laterale: ci si
        // allinea prima, 4 m dietro l'apertura.
        let ([n, e, alt], yaw) = gate_pose(&world, 1);
        p.goto(&mut ex, n - 4.0 * yaw.cos(), e - 4.0 * yaw.sin(), alt, 3.0);
        fly_gate(&mut ex, &mut p, &world, 1);
        assert_eq!(running(&ex), 2);
        fly_gate(&mut ex, &mut p, &world, 2);
        assert_eq!(running(&ex), 3);
    }

    #[test]
    fn a_gate_flown_backwards_does_not_count() {
        let world = world_for(ExerciseId::Gates);
        let (mut ex, mut p) = start(ExerciseId::Gates);
        p.goto(&mut ex, 0.0, 0.0, 1.5, 1.0);
        let ([n, e, alt], yaw) = gate_pose(&world, 0);
        let (tn, te) = (yaw.cos(), yaw.sin());
        p.goto(&mut ex, n + 1.5 * tn, e + 1.5 * te, alt, 3.0);
        p.goto(&mut ex, n - 1.5 * tn, e - 1.5 * te, alt, 3.0);
        assert_eq!(running(&ex), 0);
    }

    #[test]
    fn every_gate_is_in_front_of_the_pilot_and_inside_the_area() {
        use super::super::world::{Solid, AREA_HALF_M};
        let world = world_for(ExerciseId::Gates);
        for i in 0..6 {
            let Solid::Gate {
                at,
                yaw,
                width,
                bar,
                ..
            } = world.solids[1 + i]
            else {
                panic!("non è una porta");
            };
            assert!(at.n >= 0.0, "porta {i}: n = {}", at.n);
            // L'ingombro: mezza apertura più la trave lungo l'apertura (che è
            // perpendicolare alla direzione di attraversamento), mezza trave
            // nell'altro verso.
            let (half_u, half_w) = (width / 2.0 + bar, bar / 2.0);
            let (s, c) = yaw.sin_cos();
            let reach_n = half_u * s.abs() + half_w * c.abs();
            let reach_e = half_u * c.abs() + half_w * s.abs();
            assert!(
                at.n.abs() + reach_n <= AREA_HALF_M,
                "porta {i}: n = {}",
                at.n
            );
            assert!(
                at.e.abs() + reach_e <= AREA_HALF_M,
                "porta {i}: e = {}",
                at.e
            );
        }
    }

    // ---- urti, uscita, tempo -------------------------------------------------

    #[test]
    fn a_crash_ends_the_trial() {
        let (mut ex, mut p) = start(ExerciseId::Slalom);
        p.goto(&mut ex, 0.0, 0.0, 1.5, 1.0);
        // Dritto contro il primo paletto.
        let (pn, pe) = (SLALOM_N, SLALOM_E[0]);
        p.goto(&mut ex, pn, pe, 1.5, 3.0);
        let Phase::Failed(Fail::Crash { at }) = *ex.phase() else {
            panic!("urto atteso: {:?}", ex.phase());
        };
        let off = ((at.n - pn).powi(2) + (at.e - pe).powi(2)).sqrt();
        assert!(
            (off - (0.1 + DRONE_RADIUS_M)).abs() < 0.02,
            "punto dell'urto a {off} m"
        );
        // La prova è chiusa: altri campioni non la cambiano.
        let before = ex.phase().clone();
        p.goto(&mut ex, 0.0, 0.0, 1.5, 3.0);
        assert_eq!(*ex.phase(), before);
    }

    #[test]
    fn a_fast_touchdown_is_a_crash() {
        let (mut ex, mut p) = start(ExerciseId::TakeoffHover);
        p.goto(&mut ex, 0.0, 0.0, 2.0, 1.0);
        p.goto(&mut ex, 0.0, 0.0, 0.0, 4.0);
        assert!(matches!(ex.phase(), Phase::Failed(Fail::Crash { .. })));
    }

    #[test]
    fn leaving_the_area_ends_the_trial() {
        let (mut ex, mut p) = start(ExerciseId::TakeoffHover);
        p.goto(&mut ex, 0.0, 0.0, 2.0, 1.0);
        p.goto(&mut ex, 0.0, 25.0, 2.0, 5.0);
        assert_eq!(*ex.phase(), Phase::Failed(Fail::OutOfBounds));
    }

    #[test]
    fn time_counts_only_for_a_complete_trial() {
        let (mut ex, mut p) = start(ExerciseId::TakeoffHover);
        p.goto(&mut ex, 0.0, 0.0, 2.0, 1.0);
        p.hold(&mut ex, 10.0);
        p.goto(&mut ex, 0.0, 0.0, 0.0, 0.5);
        let r = done(&ex);
        assert!(r.complete);
        let secs = r.elapsed_s.expect("prova completa: il tempo c'è");
        // Dal decollo all'appoggio: 1,5 s di salita, 10 s di sosta, 4 s di
        // discesa (il primo intervallo oltre 1 m conta intero).
        assert!((secs - 15.5).abs() < 1e-4, "tempo {secs}");

        // Atterrare prima della fine della sosta: prova non completa, niente tempo.
        let (mut ex, mut p) = start(ExerciseId::TakeoffHover);
        p.goto(&mut ex, 0.0, 0.0, 2.0, 1.0);
        p.hold(&mut ex, 2.0);
        p.goto(&mut ex, 0.0, 0.0, 0.0, 0.5);
        let r = done(&ex);
        assert!(!r.complete);
        assert_eq!(r.elapsed_s, None);
    }

    #[test]
    fn the_wrong_mode_does_not_count() {
        let mut ex = Exercise::new(
            ExerciseId::TakeoffHover,
            &world_for(ExerciseId::TakeoffHover),
        );
        let mut p = Pilot::new();
        p.mode = 0; // Stabilize: la prova vuole AltHold
        p.feed(&mut ex);
        assert_eq!(*ex.phase(), Phase::WaitingMode { want: DEFAULT_MODE });
        p.goto(&mut ex, 0.0, 0.0, 2.0, 1.0);
        p.hold(&mut ex, 30.0);
        assert_eq!(*ex.phase(), Phase::WaitingMode { want: DEFAULT_MODE });
        assert!(
            score(&ex.scores(), "Dentro l'anello").starts_with('—'),
            "nessun secondo"
        );
        // Il modo giusto: da qui si conta.
        p.mode = DEFAULT_MODE;
        p.hold(&mut ex, 1.0);
        assert_eq!(running(&ex), 0);
        p.hold(&mut ex, 10.0);
        assert_eq!(running(&ex), 1);
        // Un modo sconosciuto non è il modo giusto.
        p.t += DT;
        let mut s = p.sample();
        s.mode = None;
        assert_eq!(*ex.feed(&s), Phase::WaitingMode { want: DEFAULT_MODE });
    }

    #[test]
    fn the_wanted_mode_can_be_chosen() {
        let world = world_for(ExerciseId::TakeoffHover);
        let mut ex = Exercise::new(ExerciseId::TakeoffHover, &world).with_mode(0);
        let mut p = Pilot::new();
        p.mode = 0;
        p.feed(&mut ex);
        assert_eq!(running(&ex), 0);
    }

    /// Con Loiter richiesto contano AltHold (decollo e atterraggio) e Loiter; non il
    /// contrario, né Stabilize.
    #[test]
    fn loiter_also_counts_althold() {
        let (alt_hold, loiter) = (FlightMode::AltHold.number(), FlightMode::Loiter.number());
        assert!(mode_counts(loiter, alt_hold));
        assert!(mode_counts(loiter, loiter));
        assert!(!mode_counts(loiter, 0));
        assert!(!mode_counts(alt_hold, loiter));
        let world = world_for(ExerciseId::TakeoffHover);
        let mut ex = Exercise::new(ExerciseId::TakeoffHover, &world).with_mode(loiter);
        let mut p = Pilot::new();
        p.mode = alt_hold;
        p.feed(&mut ex);
        assert_eq!(running(&ex), 0);
    }

    #[test]
    fn a_stale_sample_pauses_and_says_so() {
        let (mut ex, mut p) = start(ExerciseId::TakeoffHover);
        p.goto(&mut ex, 0.0, 0.0, 2.0, 1.0);
        p.hold(&mut ex, 3.0);
        let no_pos = |t: f64| Sample {
            t,
            pos: None,
            yaw_deg: None,
            mode: Some(DEFAULT_MODE),
            armed: Some(true),
            landed: None,
        };
        // Un buco di 1 s: ancora in corso, nessun valore inventato.
        assert!(matches!(ex.feed(&no_pos(p.t + 1.0)), Phase::Running { .. }));
        // Oltre 2 s dall'ultima posizione: in pausa, e lo dice.
        assert_eq!(*ex.feed(&no_pos(p.t + 2.5)), Phase::Failed(Fail::LinkStale));
        assert_eq!(*ex.feed(&no_pos(p.t + 6.0)), Phase::Failed(Fail::LinkStale));
        let frozen = ex.scores();
        // La posizione torna: la prova riprende da dove era, senza i secondi del buco.
        p.t += 10.0;
        p.feed(&mut ex);
        assert_eq!(running(&ex), 0);
        assert_eq!(ex.scores(), frozen, "il campione del ritorno non somma");
        p.hold(&mut ex, 7.5);
        assert_eq!(running(&ex), 1, "3 s + 7 s dentro: 10 s");
    }

    #[test]
    fn a_link_with_no_position_from_the_start_is_stale_too() {
        let mut ex = Exercise::new(ExerciseId::Slalom, &world_for(ExerciseId::Slalom));
        let s = |t: f64| Sample {
            t,
            pos: None,
            yaw_deg: None,
            mode: None,
            armed: None,
            landed: None,
        };
        assert!(matches!(ex.feed(&s(100.0)), Phase::WaitingMode { .. }));
        assert_eq!(*ex.feed(&s(102.5)), Phase::Failed(Fail::LinkStale));
    }

    #[test]
    fn odd_samples_never_panic_or_count_twice() {
        let (mut ex, mut p) = start(ExerciseId::TakeoffHover);
        p.goto(&mut ex, 0.0, 0.0, 2.0, 1.0);
        p.hold(&mut ex, 2.0);
        let before = ex.scores();
        let phase = ex.phase().clone();
        // Lo stesso campione ripetuto e il tempo che torna indietro.
        let s = p.sample();
        ex.feed(&s);
        ex.feed(&s);
        let mut back = s;
        back.t -= 1.0;
        ex.feed(&back);
        assert_eq!(ex.scores(), before);
        assert_eq!(*ex.phase(), phase);
        // Posizioni e tempi non validi: nessun effetto.
        for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
            let mut s = p.sample();
            s.t = p.t + 0.25;
            s.pos = Some(P3::new(bad, 0.0, -2.0));
            ex.feed(&s);
            s.t = f64::NAN;
            ex.feed(&s);
            s.t = f64::INFINITY;
            ex.feed(&s);
        }
        assert_eq!(ex.scores(), before, "niente è stato contato");
        assert_eq!(*ex.phase(), phase);
        // Una prua non valida è una prua che manca: il campione conta, senza
        // numeri strani nei punteggi.
        for (i, bad) in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY]
            .into_iter()
            .enumerate()
        {
            let mut s = p.sample();
            s.t = p.t + 0.5 + 0.25 * i as f64;
            s.yaw_deg = Some(bad);
            ex.feed(&s);
        }
        assert!(matches!(ex.phase(), Phase::Running { .. }));
        for (label, value) in ex.scores() {
            assert!(!value.contains("NaN") && !value.contains("inf"), "{label}");
        }
    }

    // ---- elenco, mondi, testi ----------------------------------------------

    #[test]
    fn the_syllabus_keeps_the_order_of_the_plan() {
        assert_eq!(
            syllabus(),
            &[
                ExerciseId::TakeoffHover,
                ExerciseId::PrecisionLanding,
                ExerciseId::FourHeadings,
                ExerciseId::Square10,
                ExerciseId::FigureEight,
                ExerciseId::Slalom,
                ExerciseId::Gates,
            ]
        );
        for id in syllabus() {
            assert!(!id.title().is_empty());
        }
    }

    #[test]
    fn every_world_has_the_pad_first_and_the_area() {
        use super::super::world::{Solid, AREA_HALF_M};
        for &id in syllabus() {
            let w = world_for(id);
            assert!(
                matches!(w.solids.first(), Some(Solid::Pad { .. })),
                "{id:?}"
            );
            assert_eq!(w.bound_half, AREA_HALF_M);
            assert!(w.solids.iter().all(Solid::is_valid), "{id:?}");
        }
        let counts = |id| world_for(id).solids.len();
        assert_eq!(counts(ExerciseId::Square10), 1 + 4);
        assert_eq!(counts(ExerciseId::FigureEight), 1 + 2);
        assert_eq!(counts(ExerciseId::Slalom), 1 + 5);
        assert_eq!(counts(ExerciseId::Gates), 1 + 6);
    }

    #[test]
    fn a_world_without_the_course_solids_never_completes_and_never_panics() {
        let empty = World {
            solids: Vec::new(),
            bound_half: 20.0,
        };
        for id in [ExerciseId::Slalom, ExerciseId::Gates] {
            let mut ex = Exercise::new(id, &empty);
            let mut p = Pilot::new();
            p.feed(&mut ex);
            p.goto(&mut ex, 0.0, 0.0, 1.5, 1.0);
            p.goto(&mut ex, SLALOM_N - 1.5, -14.0, 1.5, 3.0);
            p.goto(&mut ex, SLALOM_N - 1.5, 14.0, 1.5, 3.0);
            assert!(matches!(ex.phase(), Phase::Running { .. }), "{id:?}");
        }
    }

    #[test]
    fn score_texts_use_the_comma_and_the_dash() {
        // Senza dati ogni voce è «—», mai uno zero.
        let ex = Exercise::new(ExerciseId::Square10, &world_for(ExerciseId::Square10));
        for (label, value) in ex.scores() {
            assert_eq!(value, "—", "{label}");
        }
        let ex = Exercise::new(ExerciseId::Gates, &world_for(ExerciseId::Gates));
        assert_eq!(score(&ex.scores(), "Porte passate"), "0 su 6");
        // Virgola decimale, mai il punto, e il vero segno meno.
        let (mut ex, mut p) = start(ExerciseId::TakeoffHover);
        p.goto(&mut ex, 0.0, 0.0, 2.0, 1.0);
        p.hold(&mut ex, 1.0);
        for (label, value) in ex.scores() {
            assert!(!value.contains('.'), "{label}: {value}");
            assert!(!value.contains("  "), "{label}: {value}");
        }
    }

    #[test]
    fn fail_texts_are_plain_italian() {
        assert_eq!(
            Fail::Crash { at: P3::default() }.text(),
            "Urto: prova finita"
        );
        assert_eq!(Fail::OutOfBounds.text(), "Fuori dall'area");
        assert_eq!(Fail::LinkStale.text(), "Posizione scaduta: prova in pausa");
        assert_eq!(Fail::Disarmed.text(), "Disarmato in volo: prova finita");
    }

    // ---- rilievi della revisione (I1-I3, m1, m2, m4, m8) ---------------------

    /// Un campione senza posizione, nel modo richiesto e armato.
    fn no_pos(t: f64) -> Sample {
        Sample {
            t,
            pos: None,
            yaw_deg: None,
            mode: Some(DEFAULT_MODE),
            armed: Some(true),
            landed: None,
        }
    }

    #[test]
    fn a_descent_from_before_a_data_gap_is_never_used_for_the_touchdown() {
        // Si scende a 3 m/s, i dati mancano per 3 s e la posizione torna a terra:
        // la velocità di prima del buco non è quella dell'appoggio.
        let (mut ex, mut p) = start(ExerciseId::TakeoffHover);
        p.goto(&mut ex, 0.0, 0.0, 4.0, 2.0);
        p.goto(&mut ex, 0.0, 0.0, 2.0, 3.0);
        ex.feed(&no_pos(p.t + 3.0));
        p.t += 6.0;
        p.alt = 0.0;
        p.feed(&mut ex);
        let r = done(&ex);
        assert!(!r.complete, "con la velocità ignota non si dà per riuscita");
        assert_eq!(
            score(&r.scores, "Velocità verticale all'appoggio"),
            "—",
            "nessuna velocità ricordata"
        );
    }

    #[test]
    fn a_landing_flag_after_a_data_gap_has_no_old_descent_either() {
        let (mut ex, mut p) = start(ExerciseId::TakeoffHover);
        p.goto(&mut ex, 0.0, 0.0, 4.0, 2.0);
        p.goto(&mut ex, 0.0, 0.0, 2.0, 3.0);
        ex.feed(&no_pos(p.t + 3.0));
        p.t += 6.0;
        p.alt = 0.2;
        let mut s = p.sample();
        s.landed = Some(true);
        ex.feed(&s);
        let r = done(&ex);
        assert!(!r.complete);
        assert_eq!(score(&r.scores, "Velocità verticale all'appoggio"), "—");
    }

    #[test]
    fn a_disarm_in_the_air_ends_the_trial() {
        let (mut ex, mut p) = start(ExerciseId::TakeoffHover);
        p.goto(&mut ex, 0.0, 0.0, 2.0, 1.0);
        p.hold(&mut ex, 3.0);
        p.armed = false;
        p.hold(&mut ex, 0.5);
        assert_eq!(*ex.phase(), Phase::Failed(Fail::Disarmed));
    }

    #[test]
    fn a_disarm_just_before_the_contact_ends_the_trial() {
        let (mut ex, mut p) = start(ExerciseId::TakeoffHover);
        p.goto(&mut ex, 0.0, 0.0, 2.0, 1.0);
        p.hold(&mut ex, 10.0);
        p.goto(&mut ex, 0.0, 0.0, 1.0, 0.5);
        p.armed = false;
        p.goto(&mut ex, 0.0, 0.0, 0.0, 0.5);
        assert_eq!(*ex.phase(), Phase::Failed(Fail::Disarmed));
        // Chiusa: un campione dopo non la cambia.
        p.hold(&mut ex, 1.0);
        assert_eq!(*ex.phase(), Phase::Failed(Fail::Disarmed));
    }

    #[test]
    fn a_disarm_on_the_ground_after_the_landing_closes_by_the_exercise_rules() {
        let (mut ex, mut p) = start(ExerciseId::TakeoffHover);
        p.goto(&mut ex, 0.0, 0.0, 2.0, 1.0);
        p.hold(&mut ex, 10.0);
        p.goto(&mut ex, 0.0, 0.0, 0.5, 0.5);
        // L'ultimo campione è a terra e già disarmato (disarmo automatico).
        p.armed = false;
        p.goto(&mut ex, 0.0, 0.0, 0.0, 0.5);
        let r = done(&ex);
        assert!(r.complete, "10 s dentro l'anello e appoggio dolce");
        // Lo stesso, ma atterrando prima della fine della sosta.
        let (mut ex, mut p) = start(ExerciseId::TakeoffHover);
        p.goto(&mut ex, 0.0, 0.0, 2.0, 1.0);
        p.hold(&mut ex, 2.0);
        p.goto(&mut ex, 0.0, 0.0, 0.5, 0.5);
        p.armed = false;
        p.goto(&mut ex, 0.0, 0.0, 0.0, 0.5);
        assert!(!done(&ex).complete);
    }

    #[test]
    fn a_disarm_before_the_takeoff_does_not_close_anything() {
        let (mut ex, mut p) = start(ExerciseId::TakeoffHover);
        p.armed = false;
        p.hold(&mut ex, 2.0);
        assert_eq!(running(&ex), 0);
    }

    #[test]
    fn the_poles_touched_is_a_real_count() {
        // Nessun campione: nessun dato.
        let ex = Exercise::new(ExerciseId::FigureEight, &world_for(ExerciseId::FigureEight));
        assert_eq!(score(&ex.scores(), "Paletti toccati"), "—");
        // In volo senza urti: zero.
        let (mut ex, mut p) = start(ExerciseId::FigureEight);
        p.goto(&mut ex, 0.0, 0.0, 2.0, 1.0);
        assert_eq!(score(&ex.scores(), "Paletti toccati"), "0");
        // Urto contro un paletto: uno, anche a prova chiusa.
        p.goto(&mut ex, EIGHT_CENTERS[0][0], EIGHT_CENTERS[0][1], 2.0, 3.0);
        assert!(matches!(ex.phase(), Phase::Failed(Fail::Crash { .. })));
        assert_eq!(score(&ex.scores(), "Paletti toccati"), "1");
        // Uno schianto a terra non è un paletto.
        let (mut ex, mut p) = start(ExerciseId::FigureEight);
        p.goto(&mut ex, 0.0, 0.0, 2.0, 1.0);
        p.goto(&mut ex, 0.0, 0.0, 0.0, 4.0);
        assert!(matches!(ex.phase(), Phase::Failed(Fail::Crash { .. })));
        assert_eq!(score(&ex.scores(), "Paletti toccati"), "0");
    }

    #[test]
    fn a_return_inside_a_solid_after_a_data_gap_is_a_crash() {
        let (mut ex, mut p) = start(ExerciseId::Slalom);
        p.goto(&mut ex, 0.0, 0.0, 1.5, 1.0);
        ex.feed(&no_pos(p.t + 3.0));
        // La posizione torna dentro il primo paletto: è un urto.
        p.t += 6.0;
        p.n = SLALOM_N;
        p.e = SLALOM_E[0];
        p.feed(&mut ex);
        assert!(matches!(ex.phase(), Phase::Failed(Fail::Crash { .. })));
    }

    #[test]
    fn a_return_past_the_edge_after_a_data_gap_is_out_of_bounds() {
        let (mut ex, mut p) = start(ExerciseId::TakeoffHover);
        p.goto(&mut ex, 0.0, 0.0, 2.0, 1.0);
        ex.feed(&no_pos(p.t + 3.0));
        p.t += 6.0;
        p.e = 25.0;
        p.feed(&mut ex);
        assert_eq!(*ex.phase(), Phase::Failed(Fail::OutOfBounds));
    }

    #[test]
    fn the_scores_after_an_early_landing_are_the_result_ones() {
        let (mut ex, mut p) = start(ExerciseId::TakeoffHover);
        p.goto(&mut ex, 0.0, 0.0, 2.0, 1.0);
        p.hold(&mut ex, 2.0);
        p.goto(&mut ex, 0.0, 0.0, 0.0, 0.5);
        let r = done(&ex).clone();
        assert_eq!(ex.scores(), r.scores);
        assert_eq!(
            score(&r.scores, "Dentro l'anello"),
            "3,5 s su 7,5 s di volo"
        );
    }

    #[test]
    fn a_slow_transfer_does_not_spoil_the_speed_of_the_eight() {
        let (mut ex, mut p) = start(ExerciseId::FigureEight);
        p.goto(&mut ex, 0.0, 0.0, 2.0, 1.0);
        // Il trasferimento lento verso l'incrocio non è parte dell'otto.
        let cross = eight_cross();
        p.goto(&mut ex, cross[0] - 1.6, cross[1], 2.0, 1.0);
        p.goto(&mut ex, cross[0], cross[1], 2.0, 4.0);
        let lap = [
            [11.0, 3.0],
            [8.0, 6.0],
            [5.0, 3.0],
            cross,
            [11.0, -3.0],
            [8.0, -6.0],
            [5.0, -3.0],
            cross,
        ];
        for _ in 0..2 {
            for to in lap {
                p.goto(&mut ex, to[0], to[1], 2.0, 3.0);
            }
        }
        let r = done(&ex);
        assert!(r.complete);
        assert_eq!(score(&r.scores, "Regolarità della velocità"), "± 0,0 m/s");
        // Tre campioni per lato lungo la corda: due a 0,76 m dal cerchio e
        // uno sul cerchio.
        assert_eq!(score(&r.scores, "Scarto medio dal percorso"), "0,5 m");
        assert_eq!(score(&r.scores, "Scarto massimo dal percorso"), "0,8 m");
        assert_eq!(score(&r.scores, "Paletti toccati"), "0");
    }

    #[test]
    fn the_air_time_counts_from_the_takeoff() {
        let (mut ex, mut p) = start(ExerciseId::TakeoffHover);
        assert_eq!(ex.air_s(), 0.0);
        p.goto(&mut ex, 0.0, 0.0, 2.0, 1.0);
        // Il campione che porta oltre 1 m conta il suo intervallo intero, poi
        // altri due.
        assert!((ex.air_s() - 1.5).abs() < 1e-4, "{}", ex.air_s());
        p.hold(&mut ex, 10.0);
        p.goto(&mut ex, 0.0, 0.0, 0.0, 0.5);
        let secs = done(&ex).elapsed_s.expect("prova completa");
        assert!((secs - 15.5).abs() < 1e-4, "tempo {secs}");
        assert_eq!(ex.air_s(), secs);
    }

    #[test]
    fn a_mode_left_halfway_keeps_the_steps_done() {
        let (mut ex, mut p) = start(ExerciseId::FourHeadings);
        p.goto(&mut ex, 0.0, 0.0, 2.0, 1.0);
        p.hold(&mut ex, 10.5);
        assert_eq!(running(&ex), 1);
        p.mode = 0;
        p.hold(&mut ex, 2.0);
        assert!(matches!(ex.phase(), Phase::WaitingMode { .. }));
        p.mode = DEFAULT_MODE;
        p.hold(&mut ex, 1.0);
        assert_eq!(running(&ex), 1, "il primo passo resta fatto");
    }
}
