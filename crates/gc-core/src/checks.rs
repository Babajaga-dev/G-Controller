//! I controlli "fatto / da fare" della Panoramica: solo parametri della scheda e fatti
//! veri del joypad (prova al banco, eco).
//! Un parametro senza valore può essere "non letto" (lo scaricamento non è
//! completo: forse c'è), "in dubbio" (letto, ma una sua scrittura è aperta o il
//! valore della scheda è incerto: `ParamLookup::doubt`) o "assente sulla scheda"
//! (scaricamento completo: il firmware non lo ha). Un pezzo con un parametro non
//! letto è `Unknown`, uno con un parametro in dubbio `InDoubt`: né fatto né da
//! fare; con un parametro assente si giudica con quello che c'è, e il dettaglio
//! lo dice. Il dubbio su un nome non cambia quello che si dice degli altri.

use std::cell::RefCell;
use std::collections::HashMap;

use mavlink::dialects::ardupilotmega::MavParamType;

use crate::calc::initial::{compute, InitialValue};
use crate::calc::motors::{esc_need, EscNeed, EscRecord};
use crate::calc::notch::ALL_IMUS_BIT;
use crate::calib::esc_register::RegisterError;
use crate::config::{hold_words, known, Hold};
use crate::params::{same_value, Param, ParamStore};
use crate::pilot::preflight::{gate, EchoVerdict, GateItem, NOT_READ, NOT_READ_MANY};
use crate::profile::{PieceKind, PieceSpec, Profile};
use crate::text::it_num;

pub trait ParamLookup {
    fn value(&self, name: &str) -> Option<f32>;
    /// Il tipo del parametro: i valori si confrontano con `params::same_value`.
    fn kind(&self, name: &str) -> Option<MavParamType>;
    /// Sono arrivati tutti i parametri della scheda: un nome senza valore e
    /// senza dubbio (`doubt`) è assente sulla scheda, non "non letto". Senza
    /// implementazione di base: chi implementa il tratto deve dirlo.
    fn all_read(&self) -> bool;
    /// Perché il valore di `name`, letto, non è noto adesso: allora `value` e
    /// `kind` danno `None`. Per un elenco senza scritture (un file, il veicolo
    /// finto) non c'è mai un dubbio.
    fn doubt(&self, _name: &str) -> Option<Doubt> {
        None
    }
}

/// Perché un parametro letto non ha un valore noto.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Doubt {
    /// Una sua scrittura è aperta: la scheda può avere già il valore nuovo.
    /// Si chiude da sola con la risposta della scheda (o senza, dopo i
    /// reinvii).
    Writing,
    /// Il valore della scheda è incerto (`ParamStore::unsettled`: una
    /// scrittura chiusa senza risposta o una copia in ritardo): torna noto
    /// solo con uno scaricamento nuovo.
    Uncertain,
}

/// Un valore in dubbio non è noto: con una sua scrittura ancora aperta
/// (`ParamStore::pending`, `Doubt::Writing`) o con il valore della scheda
/// incerto (`ParamStore::unsettled`, `Doubt::Uncertain`) il nome non ha valore
/// né tipo, e `doubt` dice perché. Chi legge i parametri con questo tratto (i
/// controlli dei pezzi, il cancello del joypad, `BoardModel::from_params`) non
/// scambia mai un dubbio per un valore noto; i controlli dei pezzi lo dicono
/// come tale, non come "non letto". Tutti letti quando l'ultimo scaricamento non
/// ha indici mancanti (`ParamStore::missing() == Some(0)`): un dubbio su un nome
/// non rende "non letti" gli assenti.
impl ParamLookup for ParamStore {
    fn value(&self, name: &str) -> Option<f32> {
        self.known(name).map(|p| p.value)
    }

    fn kind(&self, name: &str) -> Option<MavParamType> {
        self.known(name).map(|p| p.kind)
    }

    fn all_read(&self) -> bool {
        self.missing() == Some(0)
    }

    fn doubt(&self, name: &str) -> Option<Doubt> {
        if self.pending().any(|n| n == name) {
            Some(Doubt::Writing)
        } else if self.unsettled(name) {
            Some(Doubt::Uncertain)
        } else {
            None
        }
    }
}

impl ParamStore {
    /// Il parametro `name` in elenco, se il suo valore non è in dubbio.
    fn known(&self, name: &str) -> Option<&Param> {
        self.get(name).filter(|_| self.doubt(name).is_none())
    }
}

/// Valori senza tipo: si confrontano come float. Sono un elenco intero (per
/// esempio un file `.parm` della scheda): un nome che manca è assente.
impl ParamLookup for HashMap<String, f32> {
    fn value(&self, name: &str) -> Option<f32> {
        self.get(name).copied()
    }

    fn kind(&self, name: &str) -> Option<MavParamType> {
        self.contains_key(name)
            .then_some(MavParamType::MAV_PARAM_TYPE_REAL32)
    }

    fn all_read(&self) -> bool {
        true
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PieceStatus {
    Done,
    Partial,
    Todo,
    Blocked,
    AfterFlight,
    /// Non letto: lo scaricamento non è completo e almeno un parametro che il
    /// controllo usa non è arrivato; non si dà un verdetto.
    Unknown,
    /// In dubbio: tutti i parametri che il controllo usa sono arrivati, ma il
    /// valore di almeno uno non è noto adesso (`Doubt`: una scrittura aperta o
    /// un valore incerto); non si dà un verdetto.
    InDoubt,
}

#[derive(Debug, Clone)]
pub struct PieceReport {
    pub id: String,
    pub number: u8,
    pub title: String,
    pub plan_ref: String,
    pub status: PieceStatus,
    pub detail: String,
    /// Rileggere i parametri serve a dare un verdetto: il pezzo è `Unknown`
    /// (un parametro non è arrivato), o è `InDoubt` per un valore incerto
    /// (`Doubt::Uncertain`), che torna noto solo con uno scaricamento nuovo.
    /// Un dubbio che è solo una scrittura aperta no: si chiude da solo.
    pub reread: bool,
}

/// Quello che il registro delle calibrazioni degli ESC dice della scheda
/// collegata, per il pezzo `esc`.
#[derive(Debug, Clone, Copy)]
pub enum EscRegisterFact<'a> {
    /// L'ultima calibrazione registrata della scheda, se c'è: una voce senza
    /// scheda non è di nessuna.
    Latest(Option<&'a EscRecord>),
    /// Il registro è rifiutato o non disponibile: non vale «nessuna
    /// calibrazione».
    Refused(&'a RegisterError),
    /// Le calibrazioni passate non si leggono (simulatore, scheda non
    /// confermata o senza UID): la frase che lo dice e perché.
    NotRead(&'static str),
}

/// I fatti del joypad che il pezzo «Joypad e modi di volo» legge oltre ai
/// parametri. Il `Default` non sa niente: nessuna prova al banco nota, eco non
/// confrontabile.
#[derive(Debug, Clone, Default)]
pub struct PilotFacts {
    /// La prova al banco con il joypad scelto: `None` se non c'è un joypad scelto
    /// (non si sa), `Some(false)` se non è superata con quel joypad.
    pub bench_passed: Option<bool>,
    /// L'eco RC_CHANNELS della scheda confrontata con l'uscita di G-Controller.
    pub echo: EchoVerdict,
}

/// Gli offset del primo e del secondo accelerometro.
const ACCEL_FIRST: [&str; 3] = ["INS_ACCOFFS_X", "INS_ACCOFFS_Y", "INS_ACCOFFS_Z"];
const ACCEL_SECOND: [&str; 3] = ["INS_ACC2OFFS_X", "INS_ACC2OFFS_Y", "INS_ACC2OFFS_Z"];
/// Gli offset della bussola.
const COMPASS_OFFSETS: [&str; 3] = ["COMPASS_OFS_X", "COMPASS_OFS_Y", "COMPASS_OFS_Z"];
/// Il filtro notch: l'accensione, e i parametri che a notch acceso compaiono
/// alla rilettura o, se no, dopo il riavvio.
const NOTCH: &str = "INS_HNTCH_ENABLE";
const NOTCH_MODE: &str = "INS_HNTCH_MODE";
const NOTCH_REF: &str = "INS_HNTCH_REF";
const NOTCH_OPTS: &str = "INS_HNTCH_OPTS";
const NOTCH_ON: [&str; 5] = [
    NOTCH_MODE,
    "INS_HNTCH_FREQ",
    "INS_HNTCH_BW",
    NOTCH_REF,
    NOTCH_OPTS,
];

/// Un `ParamLookup` che segna i nomi che gli si chiedono, nell'ordine e senza
/// ripetizioni.
struct Recorder<'a> {
    inner: &'a dyn ParamLookup,
    names: RefCell<Vec<String>>,
}

impl Recorder<'_> {
    fn note(&self, name: &str) {
        let mut names = self.names.borrow_mut();
        if !names.iter().any(|n| n == name) {
            names.push(name.to_string());
        }
    }
}

impl ParamLookup for Recorder<'_> {
    fn value(&self, name: &str) -> Option<f32> {
        self.note(name);
        self.inner.value(name)
    }

    fn kind(&self, name: &str) -> Option<MavParamType> {
        self.note(name);
        self.inner.kind(name)
    }

    fn all_read(&self) -> bool {
        self.inner.all_read()
    }

    fn doubt(&self, name: &str) -> Option<Doubt> {
        self.note(name);
        self.inner.doubt(name)
    }
}

/// Le voci del cancello del joypad (`pilot::preflight::gate`, l'unica fonte delle
/// regole) e i nomi dei parametri che il cancello ha letto per darle: le soglie
/// non si ripetono qui.
fn gate_read(params: &dyn ParamLookup) -> (Vec<GateItem>, Vec<String>) {
    let recorder = Recorder {
        inner: params,
        names: RefCell::new(Vec::new()),
    };
    let items = gate(&recorder);
    (items, recorder.names.into_inner())
}

/// I parametri che il controllo del pezzo legge.
fn inputs(kind: PieceKind, spec: &PieceSpec, p: &Profile, params: &dyn ParamLookup) -> Vec<String> {
    let names = |list: &[&str]| list.iter().map(|n| n.to_string()).collect();
    match kind {
        PieceKind::Telaio | PieceKind::Batteria | PieceKind::Failsafe => spec.params.clone(),
        PieceKind::Accel => names(&[ACCEL_FIRST, ACCEL_SECOND].concat()),
        PieceKind::Bussola => names(&COMPASS_OFFSETS),
        PieceKind::Joypad => {
            let (_, gate_names, others) = joypad_names(spec, params);
            gate_names.into_iter().chain(others).collect()
        }
        PieceKind::Notch if equals(params, NOTCH, 1.0) == Some(true) => {
            names(&[&[NOTCH][..], &NOTCH_ON].concat())
        }
        PieceKind::Notch => names(&[NOTCH]),
        PieceKind::Esc => names(&["MOT_PWM_TYPE", "RC_SPEED", "MOT_PWM_MIN", "MOT_PWM_MAX"]),
        PieceKind::Iniziali => initial_judged(p)
            .iter()
            .map(|v| v.param.to_string())
            .collect(),
    }
}

/// Valore e tipo di `name`, se noti (`config::known`): un valore in dubbio o
/// non finito non si confronta mai.
fn read(params: &dyn ParamLookup, name: &str) -> Option<(f32, MavParamType)> {
    known(params, name).ok()
}

/// Il parametro `name` vale `wanted`, con la regola di `params::same_value` e
/// il tipo del parametro; `None` se il valore non è noto.
fn equals(params: &dyn ParamLookup, name: &str, wanted: f32) -> Option<bool> {
    read(params, name).map(|(got, kind)| same_value(wanted, got, kind))
}

/// Almeno uno dei parametri è stato letto e non vale 0.
fn nonzero(params: &dyn ParamLookup, names: &[&str]) -> bool {
    names.iter().any(|n| equals(params, n, 0.0) == Some(false))
}

/// La frase di un gruppo di nomi in dubbio per lo stesso motivo.
fn doubt_text(doubt: Doubt, names: &[&str]) -> String {
    let list = names.join(", ");
    match (doubt, names.len() == 1) {
        (Doubt::Writing, true) => {
            format!("Scrittura in corso: {list} (aspetta la risposta della scheda)")
        }
        (Doubt::Writing, false) => {
            format!("Scritture in corso: {list} (aspetta la risposta della scheda)")
        }
        (Doubt::Uncertain, true) => {
            format!("Valore incerto sulla scheda: {list} (rileggi i parametri)")
        }
        (Doubt::Uncertain, false) => {
            format!("Valori incerti sulla scheda: {list} (rileggi i parametri)")
        }
    }
}

/// `words` con la prima lettera maiuscola.
fn capitalized(words: &str) -> String {
    let mut chars = words.chars();
    chars
        .next()
        .map(|c| c.to_uppercase().chain(chars).collect())
        .unwrap_or_default()
}

/// I parametri di `names` senza valore. Quelli in dubbio (`ParamLookup::doubt`)
/// o con un valore della scheda non finito sono letti ma non noti; gli altri,
/// se lo scaricamento non è completo, sono "non letti". Con uno di questi
/// `Err`: `Unknown` se qualcuno non è letto (rileggere serve), altrimenti
/// `InDoubt`, con i nomi di ciascun gruppo. Se no gli altri sono assenti sulla
/// scheda: `Ok` con la nota da aggiungere al dettaglio ("" se non ce ne sono),
/// e il pezzo si giudica con quello che c'è.
fn without_value(
    params: &dyn ParamLookup,
    names: &[&str],
) -> Result<String, (PieceStatus, String)> {
    // Il motivo di ogni nome senza valore: la regola è `config::known`, la
    // stessa delle proposte di Configurazione.
    let reasons: Vec<(&str, Hold)> = names
        .iter()
        .filter_map(|n| known(params, n).err().map(|h| (*n, h)))
        .collect();
    let with = |d: Doubt| -> Vec<&str> {
        reasons
            .iter()
            .filter(|(_, h)| *h == Hold::InDoubt(d))
            .map(|(n, _)| *n)
            .collect()
    };
    let (writing, uncertain) = (with(Doubt::Writing), with(Doubt::Uncertain));
    let of_kind = |kind: Hold| -> Vec<&str> {
        reasons
            .iter()
            .filter(|(_, h)| *h == kind)
            .map(|(n, _)| *n)
            .collect()
    };
    let not_read_names = of_kind(Hold::NotRead);
    let absent = of_kind(Hold::Absent);
    let not_finite = of_kind(Hold::BoardNotFinite);
    let mut unknown = Vec::new();
    let not_read = !not_read_names.is_empty();
    if not_read {
        let words = hold_words(Hold::NotRead, not_read_names.len() > 1);
        unknown.push(format!(
            "{} dalla scheda: {}",
            capitalized(words),
            not_read_names.join(", ")
        ));
    }
    if !writing.is_empty() {
        unknown.push(doubt_text(Doubt::Writing, &writing));
    }
    if !uncertain.is_empty() {
        unknown.push(doubt_text(Doubt::Uncertain, &uncertain));
    }
    // Un valore della scheda non finito non è un valore: in dubbio, come uno
    // incerto, con le parole comuni.
    if !not_finite.is_empty() {
        let words = hold_words(Hold::BoardNotFinite, not_finite.len() > 1);
        unknown.push(format!("{}: {}", capitalized(words), not_finite.join(", ")));
    }
    // Scaricamento completo: i nomi senza valore e senza dubbio sono assenti
    // sulla scheda, e lo si dice anche accanto a un dubbio.
    let absent_note = if absent.is_empty() {
        String::new()
    } else {
        format!(
            "; {} {}",
            absent.join(", "),
            hold_words(Hold::Absent, absent.len() > 1)
        )
    };
    if !unknown.is_empty() {
        let status = if not_read {
            PieceStatus::Unknown
        } else {
            PieceStatus::InDoubt
        };
        return Err((status, format!("{}{absent_note}", unknown.join("; "))));
    }
    Ok(absent_note)
}

/// `(stato, dettaglio)` con la nota sui parametri assenti in coda al dettaglio.
fn noted(status: PieceStatus, detail: &str, note: &str) -> (PieceStatus, String) {
    (status, format!("{detail}{note}"))
}

/// Lo stato di ogni pezzo di `p`. `Profile::from_toml` verifica la coerenza
/// del profilo, ma i campi sono pubblici: un pezzo senza controllo diventa
/// `Blocked` e un parametro senza consigliato una voce del dettaglio, senza
/// panico. `pilot` dà al pezzo del joypad la prova al banco e l'eco; `esc` dà al pezzo
/// degli ESC quello che il registro dice della scheda collegata.
pub fn evaluate(
    p: &Profile,
    params: &dyn ParamLookup,
    pilot: &PilotFacts,
    esc: EscRegisterFact<'_>,
) -> Vec<PieceReport> {
    p.pieces
        .iter()
        .map(|spec| {
            let (status, detail, reread) = match spec.kind() {
                Some(kind) => {
                    let (status, detail) = check(kind, spec, p, params, pilot, esc);
                    // Il dubbio sul registro (rifiutato, non letto) non si toglie
                    // rileggendo i parametri.
                    let registry =
                        kind == PieceKind::Esc && !matches!(esc, EscRegisterFact::Latest(_));
                    let uncertain = || {
                        !registry
                            && inputs(kind, spec, p, params)
                                .iter()
                                .any(|n| params.doubt(n) == Some(Doubt::Uncertain))
                    };
                    let reread = match status {
                        PieceStatus::Unknown => true,
                        PieceStatus::InDoubt => uncertain(),
                        _ => false,
                    };
                    (status, detail, reread)
                }
                None => (
                    PieceStatus::Blocked,
                    format!(
                        "Nessun controllo per il pezzo {}: il profilo non è valido",
                        spec.id
                    ),
                    false,
                ),
            };
            PieceReport {
                id: spec.id.clone(),
                number: spec.number,
                title: spec.title.clone(),
                plan_ref: spec.plan_ref.clone(),
                status,
                detail,
                reread,
            }
        })
        .collect()
}

fn check(
    kind: PieceKind,
    spec: &PieceSpec,
    p: &Profile,
    params: &dyn ParamLookup,
    pilot: &PilotFacts,
    esc: EscRegisterFact<'_>,
) -> (PieceStatus, String) {
    use PieceStatus::*;
    match kind {
        PieceKind::Telaio | PieceKind::Batteria | PieceKind::Failsafe => {
            vs_recommended(kind, spec, p, params)
        }
        PieceKind::Accel => {
            let note = match without_value(params, &[ACCEL_FIRST, ACCEL_SECOND].concat()) {
                Ok(note) => note,
                Err(unknown) => return unknown,
            };
            let first = nonzero(params, &ACCEL_FIRST);
            let (status, detail) = match (first, nonzero(params, &ACCEL_SECOND)) {
                (true, true) => (Done, "Offset presenti su entrambi gli accelerometri"),
                (false, false) => (Todo, "Nessun offset: accelerometri non calibrati"),
                (true, false) => (Partial, "Offset solo sul primo accelerometro"),
                (false, true) => (Partial, "Offset solo sul secondo accelerometro"),
            };
            noted(status, detail, &note)
        }
        PieceKind::Bussola => match without_value(params, &COMPASS_OFFSETS) {
            Err(unknown) => unknown,
            Ok(note) if nonzero(params, &COMPASS_OFFSETS) => {
                noted(Done, "Offset della bussola presenti", &note)
            }
            Ok(note) => noted(Todo, "Nessun offset: bussola non calibrata", &note),
        },
        PieceKind::Joypad => joypad(spec, p, params, pilot),
        PieceKind::Esc => esc_piece(esc, params),
        PieceKind::Iniziali => initial(p, params),
        PieceKind::Notch => notch(params),
    }
}

/// Pezzo 9. Spento: da fare dopo il primo volo, con i dati di vibrazione. Acceso
/// servono i suoi parametri: assenti a scaricamento completo, il pezzo li
/// nomina e dice di rileggere e, se mancano ancora, di riavviare. Poi il giudizio: modo 1 (legato al gas), `REF`
/// maggiore di zero (con 0 il notch non segue il gas) e il bit «tutte le IMU» di
/// `INS_HNTCH_OPTS`.
fn notch(params: &dyn ParamLookup) -> (PieceStatus, String) {
    use PieceStatus::*;
    let note = match without_value(params, &[NOTCH]) {
        Ok(note) => note,
        Err(unknown) => return unknown,
    };
    if equals(params, NOTCH, 1.0) != Some(true) {
        return noted(
            AfterFlight,
            "Si imposta dopo il primo volo, con i dati di vibrazione",
            &note,
        );
    }
    if let Err(unknown) = without_value(params, &NOTCH_ON) {
        return unknown;
    }
    let missing: Vec<&str> = NOTCH_ON
        .iter()
        .copied()
        .filter(|n| params.value(n).is_none())
        .collect();
    if !missing.is_empty() {
        let (verb, again) = if missing.len() > 1 {
            ("mancano", "mancano")
        } else {
            ("manca", "manca")
        };
        return (
            Partial,
            format!(
                "Notch acceso, ma {verb} {}: rileggi i parametri; se {again} ancora, riavvia la scheda",
                missing.join(", ")
            ),
        );
    }
    let mut wrong = Vec::new();
    if equals(params, NOTCH_MODE, 1.0) != Some(true) {
        let mode = read(params, NOTCH_MODE).map_or(String::new(), |(m, _)| it_num(m));
        wrong.push(format!(
            "{NOTCH_MODE} {mode} (consigliato 1, legato al gas)"
        ));
    }
    if !read(params, NOTCH_REF).is_some_and(|(r, _)| r > 0.0) {
        wrong.push(format!("{NOTCH_REF} 0: il notch non segue il gas"));
    }
    let all_imus = read(params, NOTCH_OPTS).is_some_and(|(opts, _)| {
        // `as u32` satura: un valore negativo o NaN dà 0, senza bit.
        (opts as u32) & (1 << ALL_IMUS_BIT) != 0
    });
    if !all_imus {
        wrong.push("solo sull'IMU primaria".to_string());
    }
    if wrong.is_empty() {
        (
            Done,
            "Filtro notch acceso, legato al gas, su tutte le IMU".into(),
        )
    } else {
        (Partial, wrong.join("; "))
    }
}

/// La nota del pezzo 8 quando i valori della scheda differiscono dal calcolo: la
/// pagina «Parametri iniziali» la cita, e la prova la cerca nel dettaglio vero.
pub const AUTOTUNE_NOTE: &str = "diverso dal calcolo: normale dopo la messa a punto in volo";

/// I parametri iniziali che il pezzo 8 giudica; nessuno se il profilo non
/// permette il calcolo (il pezzo è allora `Blocked`).
fn initial_judged(p: &Profile) -> Vec<InitialValue> {
    compute(&p.airframe)
        .map(|list| list.into_iter().filter(|v| v.judged).collect())
        .unwrap_or_default()
}

/// Pezzo 8: i valori della scheda contro il calcolo di `calc::initial` per
/// l'elica e la batteria del profilo. L'AutoTune li cambia di proposito: con
/// qualcuno uguale e qualcuno no il pezzo è parziale, e lo dice. I nomi senza
/// valore seguono `without_value`; un nome assente si salta nel confronto, il
/// dettaglio lo dice e il pezzo non è «fatto» (un valore assente non è uguale al
/// calcolo). `MOT_THST_HOVER` non si giudica (la scheda lo impara in volo).
fn initial(p: &Profile, params: &dyn ParamLookup) -> (PieceStatus, String) {
    use PieceStatus::*;
    let airframe = &p.airframe;
    if let Err(e) = compute(airframe) {
        return (Blocked, format!("Parametri iniziali non calcolabili: {e}"));
    }
    let list = initial_judged(p);
    let names: Vec<&str> = list.iter().map(|v| v.param).collect();
    let note = match without_value(params, &names) {
        Ok(note) => note,
        Err(unknown) => return unknown,
    };
    let mut equal = 0usize;
    let mut diff = Vec::new();
    for v in &list {
        match read(params, v.param) {
            Some((cur, kind)) if same_value(v.value, cur, kind) => equal += 1,
            Some((cur, _)) => diff.push(format!(
                "{} {} (calcolo {})",
                v.param,
                it_num(cur),
                it_num(v.value)
            )),
            // Assente sulla scheda: `without_value` l'ha già messo nella nota.
            None => {}
        }
    }
    let detail = diff.join("; ");
    match (equal, diff.is_empty()) {
        (0, true) => noted(Todo, "Nessun parametro del calcolo sulla scheda", &note),
        (_, true) => {
            // «Fatto» solo se ogni valore c'è ed è uguale: un nome assente
            // sulla scheda non è «uguale al calcolo», e il pezzo resta parziale.
            let (status, equal_words) = if note.is_empty() {
                (Done, "Valori uguali")
            } else {
                (Partial, "Valori presenti uguali")
            };
            noted(
                status,
                &format!(
                    "{equal_words} al calcolo per elica {}\" e {}S {}",
                    it_num(airframe.prop_in),
                    airframe.cells,
                    airframe.chemistry.name()
                ),
                &note,
            )
        }
        (0, false) => noted(Todo, &detail, &note),
        (_, false) => noted(Partial, &format!("{detail}; {AUTOTUNE_NOTE}"), &note),
    }
}

/// I parametri degli ESC senza valore, con le parole di ognuno dei tre casi (come
/// `without_value`): non letti (scaricamento incompleto: `Unknown`, rileggere
/// serve), in dubbio (scrittura aperta o valore incerto) e assenti sulla scheda
/// (scaricamento completo). Senza un valore noto non c'è verdetto. Lo usano il
/// pezzo della Panoramica e il passo 1 della pagina ESC: un solo testo.
pub fn esc_without_value(params: &dyn ParamLookup, names: &[&str]) -> (PieceStatus, String) {
    let of = |d: Option<Doubt>| -> Vec<&str> {
        names
            .iter()
            .copied()
            .filter(|n| params.doubt(n) == d)
            .collect()
    };
    let (writing, uncertain, plain) = (
        of(Some(Doubt::Writing)),
        of(Some(Doubt::Uncertain)),
        of(None),
    );
    let not_read = !plain.is_empty() && !params.all_read();
    let mut parts = Vec::new();
    if !plain.is_empty() {
        let list = plain.join(", ");
        parts.push(if not_read {
            format!("Parametri degli ESC non letti: {list}")
        } else {
            format!("Parametri degli ESC assenti sulla scheda: {list}")
        });
    }
    if !writing.is_empty() {
        parts.push(doubt_text(Doubt::Writing, &writing));
    }
    if !uncertain.is_empty() {
        parts.push(doubt_text(Doubt::Uncertain, &uncertain));
    }
    let status = if not_read {
        PieceStatus::Unknown
    } else {
        PieceStatus::InDoubt
    };
    (status, parts.join("; "))
}

/// Il pezzo degli ESC dal registro della scheda collegata e dai parametri di
/// adesso (`esc_need`). Senza un verdetto (parametri senza valore, registro
/// rifiutato o non letto) non è né fatto né da rifare.
fn esc_piece(esc: EscRegisterFact<'_>, params: &dyn ParamLookup) -> (PieceStatus, String) {
    use PieceStatus::*;
    match esc {
        EscRegisterFact::NotRead(why) => (InDoubt, why.to_string()),
        EscRegisterFact::Refused(e) => (InDoubt, format!("Registro degli ESC non leggibile: {e}")),
        EscRegisterFact::Latest(record) => match esc_need(record, params) {
            EscNeed::NoRecord => (
                Todo,
                "Nessuna calibrazione degli ESC registrata da G-Controller".into(),
            ),
            EscNeed::Unread(names) => esc_without_value(params, &names),
            EscNeed::Changed(changes) => (
                Partial,
                format!(
                    "Parametri cambiati dall'ultima calibrazione ({}): ricalibra",
                    changes.join(", ")
                ),
            ),
            EscNeed::UpToDate => (
                Done,
                format!(
                    "ESC calibrati il {} su questa scheda",
                    record.map_or("—", |r| r.date.as_str())
                ),
            ),
        },
    }
}

/// Le voci del cancello, i nomi che il cancello legge e gli altri parametri del
/// pezzo, che il cancello non guarda e si confrontano con il consigliato.
fn joypad_names(
    spec: &PieceSpec,
    params: &dyn ParamLookup,
) -> (Vec<GateItem>, Vec<String>, Vec<String>) {
    let (items, gate_names) = gate_read(params);
    let others = spec
        .params
        .iter()
        .filter(|n| !gate_names.contains(n))
        .cloned()
        .collect();
    (items, gate_names, others)
}

/// I parametri uguali a un consigliato ancora da verificare (`Recommended::verify`):
/// non valgono come verificati, e il pezzo che li confronta resta parziale. La
/// stessa frase per ogni pezzo.
fn to_verify_text(names: &[&str]) -> String {
    let equal = if names.len() == 1 { "uguale" } else { "uguali" };
    format!(
        "{} {equal} al consigliato, ancora da verificare al banco",
        names.join(", ")
    )
}

/// Il pezzo del joypad (decisione 21 del piano del joypad): fatto con il cancello
/// dei parametri superato, gli altri parametri del pezzo uguali ai consigliati, la
/// prova al banco superata con il joypad scelto e un'eco che non smentisce
/// l'uscita. Un parametro del pezzo o del cancello non letto o in dubbio non dà un
/// verdetto, come negli altri pezzi; uno assente su questo firmware lo dicono la
/// voce del cancello o la differenza dal consigliato. Un parametro confrontato con
/// un consigliato ancora da verificare (`Recommended::verify`) lascia il pezzo
/// parziale, come negli altri pezzi; quelli del cancello li giudica la sua regola.
fn joypad(
    spec: &PieceSpec,
    p: &Profile,
    params: &dyn ParamLookup,
    pilot: &PilotFacts,
) -> (PieceStatus, String) {
    use PieceStatus::*;
    let (items, gate_names, others) = joypad_names(spec, params);
    let names: Vec<&str> = gate_names
        .iter()
        .chain(&others)
        .map(String::as_str)
        .collect();
    if let Err(unknown) = without_value(params, &names) {
        return unknown;
    }
    // Il testo del cancello per un parametro senza valore copre i tre stati; qui i
    // non letti e quelli in dubbio sono già esclusi, e resta solo l'assente.
    let precise = |item: &GateItem| {
        item.text()
            .replace(NOT_READ_MANY, "assenti sulla scheda")
            .replace(NOT_READ, "assente sulla scheda")
    };
    let wrong: Vec<String> = items.iter().filter(|i| !i.ok).map(precise).collect();
    if !wrong.is_empty() {
        return (Todo, format!("Da sistemare: {}", wrong.join("; ")));
    }
    // Fuori dal cancello: il confronto con il consigliato, come negli altri pezzi.
    // Qui ogni nome senza valore è assente sulla scheda (`without_value` ha già
    // escluso i non letti e quelli in dubbio).
    let mut diff = Vec::new();
    let mut unverified = Vec::new();
    for name in &others {
        let Some(rec) = p.recommended_for(name) else {
            // Solo in un profilo che non è passato da `Profile::from_toml`.
            diff.push(format!("{name} senza consigliato nel profilo"));
            continue;
        };
        match read(params, name) {
            Some((cur, kind)) if same_value(rec.value, cur, kind) => {
                if rec.verify {
                    unverified.push(name.as_str());
                }
            }
            Some((cur, _)) => diff.push(format!(
                "{name} {} (consigliato {})",
                it_num(cur),
                it_num(rec.value)
            )),
            None => diff.push(format!(
                "{name} assente sulla scheda (consigliato {})",
                it_num(rec.value)
            )),
        }
    }
    let (status, detail) = match (pilot.bench_passed, &pilot.echo) {
        (None, _) => (
            Partial,
            "Nessun joypad scelto: la prova al banco si fa con il joypad".to_string(),
        ),
        (Some(false), _) => (
            Partial,
            "Prova al banco consigliata, non fatta con questo joypad".to_string(),
        ),
        (
            Some(true),
            EchoVerdict::Mismatch {
                channel,
                expected,
                got,
            },
        ) => (
            Partial,
            format!(
                "Eco di RC_CHANNELS diverso dall'uscita: canale {channel} atteso {expected} µs, \
                 letto {got} µs"
            ),
        ),
        (Some(true), EchoVerdict::Ok) => (
            Done,
            "Parametri giusti e prova al banco superata; eco verificato".to_string(),
        ),
        (Some(true), EchoVerdict::Unknown(_)) => (
            Done,
            "Parametri giusti e prova al banco superata".to_string(),
        ),
    };
    // Un valore che il pezzo prende per buono solo perché è uguale a un consigliato
    // ancora da verificare non fa il pezzo «fatto»: resta parziale.
    let mut parts = Vec::new();
    if !diff.is_empty() {
        parts.push(format!("Da completare: {}", diff.join("; ")));
    }
    if !unverified.is_empty() {
        parts.push(to_verify_text(&unverified));
    }
    if parts.is_empty() {
        return (status, detail);
    }
    if status != Done {
        parts.push(detail);
    }
    (Partial, parts.join("; "))
}

fn vs_recommended(
    kind: PieceKind,
    spec: &PieceSpec,
    p: &Profile,
    params: &dyn ParamLookup,
) -> (PieceStatus, String) {
    let mut equal = 0usize;
    let mut not_read = false;
    let mut in_doubt = false;
    let mut diff = Vec::new();
    let mut unverified = Vec::new();
    for name in &spec.params {
        let Some(rec) = p.recommended_for(name) else {
            // Solo in un profilo che non è passato da `Profile::from_toml`.
            diff.push(format!("{name} senza consigliato nel profilo"));
            continue;
        };
        match known(params, name) {
            Ok((cur, kind)) if same_value(rec.value, cur, kind) => {
                equal += 1;
                if rec.verify {
                    unverified.push(name.as_str());
                }
            }
            Ok((cur, _)) => diff.push(format!(
                "{name} {} (consigliato {})",
                it_num(cur),
                it_num(rec.value)
            )),
            // Letto, ma il valore non è noto adesso: nessun verdetto, e si
            // dice perché.
            Err(Hold::InDoubt(doubt)) => {
                in_doubt = true;
                let why = match doubt {
                    Doubt::Writing => "scrittura in corso",
                    Doubt::Uncertain => "valore incerto, rileggi i parametri",
                };
                diff.push(format!("{name} {why} (consigliato {})", it_num(rec.value)));
            }
            // Un valore della scheda non finito non è un valore: in dubbio, con
            // le parole comuni. (`known` non dà mai `NotFinite`, che è del
            // valore voluto: lo si dice allo stesso modo.)
            Err(hold @ (Hold::BoardNotFinite | Hold::NotFinite)) => {
                in_doubt = true;
                diff.push(format!(
                    "{name} {} (consigliato {})",
                    hold_words(hold, false),
                    it_num(rec.value)
                ));
            }
            // Scaricamento completo: il firmware non ha il parametro, ed è
            // una differenza come le altre.
            Err(Hold::Absent) => diff.push(format!(
                "{name} {} (consigliato {})",
                hold_words(Hold::Absent, false),
                it_num(rec.value)
            )),
            Err(Hold::NotRead) => {
                not_read = true;
                diff.push(format!(
                    "{name} {} (consigliato {})",
                    hold_words(Hold::NotRead, false),
                    it_num(rec.value)
                ));
            }
        }
    }
    // Un parametro non letto o in dubbio: nessun verdetto. Il telaio è tutto o niente;
    // batteria e failsafe hanno anche lo stato parziale. Tutti uguali ma qualcuno a un
    // consigliato ancora da verificare: parziale, per ogni pezzo.
    let status = if not_read {
        PieceStatus::Unknown
    } else if in_doubt {
        PieceStatus::InDoubt
    } else if diff.is_empty() && unverified.is_empty() {
        PieceStatus::Done
    } else if diff.is_empty() || (equal > 0 && kind != PieceKind::Telaio) {
        PieceStatus::Partial
    } else {
        PieceStatus::Todo
    };
    if !unverified.is_empty() {
        diff.push(to_verify_text(&unverified));
    }
    let detail = if diff.is_empty() {
        "Tutti i parametri uguali ai consigliati".to_string()
    } else {
        diff.join("; ")
    };
    (status, detail)
}
