//! Le proposte delle pagine di Configurazione: dato l'elenco dei valori voluti
//! e quello della scheda, quali modifiche sono davvero da fare (`plan`) e,
//! dopo la scrittura, come tornare ai valori di prima (`Before::revert`).
//! Un nome senza valore noto (non letto, in dubbio, assente) non si propone
//! mai: sta in `held` con il motivo, con le stesse regole dei controlli dei
//! pezzi (`checks`).

use std::time::SystemTime;

use mavlink::dialects::ardupilotmega::MavParamType;

use crate::checks::{Doubt, ParamLookup};
use crate::link::{BoardIdentity, BoardUid};
use crate::params::same_value;

/// Perché un nome non si può proporre né ripristinare.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Hold {
    /// Lo scaricamento non è completo: forse la scheda lo ha.
    NotRead,
    /// Letto, ma il valore della scheda adesso non è noto.
    InDoubt(Doubt),
    /// Scaricamento completo: il firmware non lo ha.
    Absent,
    /// Il valore voluto non è un numero finito (NaN o infinito): non si
    /// propone mai.
    NotFinite,
    /// Il valore letto dalla scheda non è un numero finito: non è un valore
    /// noto, né come «prima» di una modifica né come valore già a posto.
    BoardNotFinite,
}

/// Le parole di `hold`, le stesse dei controlli dei pezzi.
pub fn hold_text(h: Hold) -> &'static str {
    hold_words(h, false)
}

/// Le parole di `hold` per uno o per più nomi insieme (singolare e plurale): la
/// fonte unica delle frasi di `checks` e delle pagine.
pub fn hold_words(h: Hold, many: bool) -> &'static str {
    match (h, many) {
        (Hold::NotRead, false) => "non letto",
        (Hold::NotRead, true) => "non letti",
        (Hold::InDoubt(_), _) => "in dubbio",
        (Hold::Absent, false) => "assente sulla scheda",
        (Hold::Absent, true) => "assenti sulla scheda",
        (Hold::NotFinite, false) => "valore voluto non finito",
        (Hold::NotFinite, true) => "valori voluti non finiti",
        (Hold::BoardNotFinite, false) => "valore della scheda non finito",
        (Hold::BoardNotFinite, true) => "valori della scheda non finiti",
    }
}

/// Una modifica da fare: il valore della scheda adesso e quello voluto.
#[derive(Debug, Clone, PartialEq)]
pub struct Change {
    pub name: String,
    pub before: f32,
    pub after: f32,
    /// Tutti i valori proposti per `name` da quando si tiene `before`, compreso
    /// `after` (l'ultimo): in un `Plan` è il solo `after`. Un valore che la
    /// scheda ha fra questi l'abbiamo scritto noi.
    pub proposed: Vec<f32>,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct Plan {
    /// Valori diversi da quelli voluti, con quello di prima.
    pub changes: Vec<Change>,
    /// Nomi che hanno già il valore voluto.
    pub same: Vec<String>,
    /// Nomi senza valore noto: non si propongono.
    pub held: Vec<(String, Hold)>,
}

impl Plan {
    /// Le sole modifiche, per `Handoff::Edits`.
    pub fn values(&self) -> Vec<(String, f32)> {
        self.changes
            .iter()
            .map(|c| (c.name.clone(), c.after))
            .collect()
    }
}

/// Valore e tipo di `name`, o il motivo per cui non c'è: la regola unica delle
/// proposte e dei controlli dei pezzi (`checks`). Un valore della scheda non
/// finito non è noto (`Hold::BoardNotFinite`): non diventa il «prima» di una
/// modifica, né un valore già a posto, né un valore da riproporre, né un valore
/// che un pezzo confronta.
pub(crate) fn known(params: &dyn ParamLookup, name: &str) -> Result<(f32, MavParamType), Hold> {
    match params.value(name).zip(params.kind(name)) {
        Some((v, _)) if !v.is_finite() => Err(Hold::BoardNotFinite),
        Some(found) => Ok(found),
        None => Err(match params.doubt(name) {
            Some(d) => Hold::InDoubt(d),
            None if params.all_read() => Hold::Absent,
            None => Hold::NotRead,
        }),
    }
}

/// Il motivo per cui `name` non ha un valore noto (`None` se lo ha): la regola
/// di `known`, che usano anche `plan` e i controlli dei pezzi. Le righe delle
/// pagine dicono lo stato di un nome con questo.
pub fn hold_of(params: &dyn ParamLookup, name: &str) -> Option<Hold> {
    known(params, name).err()
}

/// Divide i valori voluti in modifiche, nomi già a posto e nomi trattenuti. Un
/// valore voluto non finito non si propone mai (`Hold::NotFinite`), né uno
/// della scheda non finito (`Hold::BoardNotFinite`). Se un nome
/// è ripetuto vale l'ultimo valore voluto, nella posizione dell'ultimo.
pub fn plan(wanted: &[(String, f32)], params: &dyn ParamLookup) -> Plan {
    let mut out = Plan::default();
    for (i, (name, after)) in wanted.iter().enumerate() {
        if wanted[i + 1..].iter().any(|(n, _)| n == name) {
            continue;
        }
        if !after.is_finite() {
            out.held.push((name.clone(), Hold::NotFinite));
            continue;
        }
        match known(params, name) {
            Ok((got, kind)) if same_value(*after, got, kind) => out.same.push(name.clone()),
            Ok((before, _)) => out.changes.push(Change {
                name: name.clone(),
                before,
                after: *after,
                proposed: vec![*after],
            }),
            Err(hold) => out.held.push((name.clone(), hold)),
        }
    }
    out
}

/// I valori di prima di una scrittura, con la scheda da cui sono stati presi.
#[derive(Debug, Clone, PartialEq)]
pub struct Before {
    pub taken_at: SystemTime,
    /// La scheda dei valori: il suo UID era confermato.
    pub board: BoardIdentity,
    pub changes: Vec<Change>,
}

/// Un'identità con l'UID confermato (`BoardUid::Known`): con `Unknown` o
/// `NotReported` non si sa se la scheda è la stessa.
fn confirmed(board: Option<BoardIdentity>) -> Option<BoardIdentity> {
    board.filter(|b| matches!(b.uid, BoardUid::Known { .. }))
}

impl Before {
    /// I valori di prima di `plan`, presi dalla scheda `board`. Senza
    /// un'identità con l'UID confermato non si prende niente (`None`): un
    /// valore di prima di una scheda non riconosciuta non si riproporrebbe.
    pub fn of(plan: &Plan, at: SystemTime, board: Option<BoardIdentity>) -> Option<Self> {
        confirmed(board).map(|board| Self {
            taken_at: at,
            board,
            changes: plan.changes.clone(),
        })
    }

    /// Unisce una proposta più nuova, presa sulla stessa scheda. Per ogni nome
    /// resta il `before` più vecchio e si tiene l'insieme di tutti gli `after`
    /// proposti da allora (`Change::after` è l'ultimo): una proposta non è una
    /// scrittura e può non essere confermata, quindi un nome non esce mai
    /// perché una proposta lo riporta al valore di prima.
    pub fn merge(&mut self, newer: Before) {
        for c in newer.changes {
            match self.changes.iter_mut().find(|o| o.name == c.name) {
                Some(o) => {
                    o.after = c.after;
                    o.proposed.extend(c.proposed);
                }
                None => self.changes.push(c),
            }
        }
    }
}

/// Perché non si ripropone niente, a prescindere dai valori.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Refusal {
    /// La scheda collegata non ha un'identità con l'UID confermato.
    BoardNotConfirmed,
    /// La scheda collegata non è quella da cui sono stati presi i valori.
    OtherBoard,
}

/// Le parole di `refusal`.
pub fn refusal_text(r: Refusal) -> &'static str {
    match r {
        Refusal::BoardNotConfirmed => {
            "la scheda collegata non ha un'identità confermata: non si sa se è quella dei valori di prima"
        }
        Refusal::OtherBoard => "la scheda collegata non è quella dei valori di prima",
    }
}

/// Cosa si può rimettere com'era.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Revert {
    /// Se c'è, niente si ripropone e gli altri elenchi sono vuoti.
    pub refused: Option<Refusal>,
    /// Da riscrivere: il valore di prima di quello che abbiamo scritto noi.
    pub values: Vec<(String, f32)>,
    /// La scheda ha un altro valore, né il nostro né quello di prima: non si tocca.
    pub changed_elsewhere: Vec<String>,
    /// La scheda ha ancora il valore di prima: la scrittura non è avvenuta o è già tornata.
    pub not_written: Vec<String>,
    /// Senza valore noto adesso.
    pub held: Vec<(String, Hold)>,
}

impl Before {
    /// Ripropone solo i nomi che la scheda ha ancora a uno dei valori che
    /// abbiamo proposto (`Change::proposed`; uno scritto da noi, o uno più
    /// vecchio di una proposta non confermata dopo): quello che è cambiato da altre parti non si tocca. `board` è la
    /// scheda collegata adesso: se non ha l'UID confermato o non è quella dei
    /// valori, non si ripropone niente e `refused` dice perché.
    pub fn revert(&self, params: &dyn ParamLookup, board: Option<BoardIdentity>) -> Revert {
        let mut out = Revert::default();
        match confirmed(board) {
            None => out.refused = Some(Refusal::BoardNotConfirmed),
            Some(b) if b != self.board => out.refused = Some(Refusal::OtherBoard),
            Some(_) => {}
        }
        if out.refused.is_some() {
            return out;
        }
        for c in &self.changes {
            match known(params, &c.name) {
                Ok((now, kind)) if same_value(c.before, now, kind) => {
                    out.not_written.push(c.name.clone());
                }
                Ok((now, kind)) if c.proposed.iter().any(|p| same_value(*p, now, kind)) => {
                    out.values.push((c.name.clone(), c.before));
                }
                Ok(_) => out.changed_elsewhere.push(c.name.clone()),
                Err(hold) => out.held.push((c.name.clone(), hold)),
            }
        }
        out
    }
}
