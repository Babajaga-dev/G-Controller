//! La scrittura sulla scheda: le modifiche in coda, le scritture aperte e i loro
//! esiti. Ogni esito a schermo viene da `write_log`; il controllo dell'armato lo
//! rifà il collegamento nel momento dell'invio.

use std::collections::{BTreeMap, BTreeSet, HashSet, VecDeque};

use gc_core::link::Command;
use gc_core::params::{same_value, WriteError, WriteOutcome};
use mavlink::dialects::ardupilotmega::MavParamType;

use super::edits::Edits;

/// Una voce di `write_log`: il nome del parametro e l'esito della sua scrittura.
pub type LogEntry = (String, Result<WriteOutcome, WriteError>);

/// Le scritture aperte insieme, al massimo. `write_log` tiene le ultime 100 voci:
/// con 10 scritture aperte, tra una lettura del registro e la successiva arrivano
/// al più 10 esiti (e le riletture tardive), e nessuno esce dal registro prima di
/// essere letto; quali voci sono nuove lo dice `Shared::write_count`. Il resto delle
/// modifiche aspetta in coda. I parametri che possono interrompere il collegamento
/// (`cuts_link`) non usano questi posti: partono uno alla volta (`Writes::pump`).
pub const MAX_OPEN: usize = 10;

/// Il testo di un esito o di un rifiuto, per l'utente: quello del `Display` di
/// gc-core. Ogni variante ha il suo ramo: una variante nuova non compila finché
/// non ha il suo testo.
pub fn write_text(r: &Result<WriteOutcome, WriteError>) -> String {
    match r {
        Ok(o @ WriteOutcome::Confirmed(_)) => o.to_string(),
        Ok(o @ WriteOutcome::Mismatch { .. }) => o.to_string(),
        Ok(o @ WriteOutcome::Timeout) => o.to_string(),
        Ok(o @ WriteOutcome::Interrupted) => o.to_string(),
        Ok(o @ WriteOutcome::CalibrationInterrupted) => o.to_string(),
        Ok(o @ WriteOutcome::LateReadback(_)) => o.to_string(),
        Ok(o @ WriteOutcome::Uncertain(_)) => o.to_string(),
        // «Rifiutato dalla scheda: <motivo>; …»: il PARAM_ERROR della scheda.
        Ok(o @ WriteOutcome::Refused { .. }) => o.to_string(),
        Err(e @ WriteError::Armed) => e.to_string(),
        Err(e @ WriteError::UnknownParam) => e.to_string(),
        Err(e @ WriteError::AlreadyPending) => e.to_string(),
        Err(e @ WriteError::InvalidValue) => e.to_string(),
        Err(e @ WriteError::NotConnected) => e.to_string(),
        Err(e @ WriteError::NoFreshHeartbeat) => e.to_string(),
        Err(e @ WriteError::Busy) => e.to_string(),
        // «Identità della scheda non ancora confermata».
        Err(e @ WriteError::BoardUnconfirmed) => e.to_string(),
        Err(e @ WriteError::CalibrationRunning) => e.to_string(),
        // La frase del rapporto della bussola che aspetta, dal core.
        Err(e @ WriteError::CompassReportWaiting) => e.to_string(),
    }
}

/// Quante voci in fondo al registro sono nuove: quelle entrate dopo le `seen` già
/// lette (`total` è `Shared::write_count`), al più quante il registro ne tiene
/// ancora. Le altre, se ne sono entrate più di quante il registro tiene, sono uscite
/// senza essere lette.
fn new_entries(seen: u64, total: u64, len: usize) -> usize {
    usize::try_from(total.saturating_sub(seen)).map_or(len, |n| n.min(len))
}

/// I nomi dei parametri che, cambiati, possono interrompere il collegamento con la
/// scheda: l'identità MAVLink del veicolo e della stazione di terra (`MAV_SYSID`,
/// `MAV_GCS_SYSID`, `MAV_GCS_SYSID_HI`, `MAV_OPTIONS` che obbliga all'identità
/// della stazione).
const LINK_NAMES: [&str; 4] = [
    "MAV_SYSID",
    "MAV_GCS_SYSID",
    "MAV_GCS_SYSID_HI",
    "MAV_OPTIONS",
];

/// Cambiare `name` può interrompere il collegamento: i nomi di `LINK_NAMES`, le
/// porte seriali (`SERIAL*`: protocollo, velocità, opzioni, passaggio), la rete
/// (`NET_*`), le opzioni dei canali MAVLink (`MAVn_OPTIONS`) e il controllo di
/// flusso delle seriali (`BRD_SERn_*`).
pub fn cuts_link(name: &str) -> bool {
    // Quello che segue il numero di `rest`, se `rest` comincia con un numero.
    let after_number = |rest: &'_ str| {
        let n = rest.bytes().take_while(u8::is_ascii_digit).count();
        (n > 0).then(|| rest[n..].to_string())
    };
    LINK_NAMES.contains(&name)
        || name.strip_prefix("SERIAL").is_some_and(|rest| {
            rest.starts_with('_') || after_number(rest).is_some_and(|t| t.starts_with('_'))
        })
        || name.starts_with("NET_")
        || name
            .strip_prefix("MAV")
            .and_then(after_number)
            .is_some_and(|t| t == "_OPTIONS")
        || name
            .strip_prefix("BRD_SER")
            .and_then(after_number)
            .is_some_and(|t| t.starts_with('_'))
}

/// L'ordine in cui si scrivono `names`: quello dato, con in fondo i parametri che
/// possono interrompere il collegamento. `Writes::pump` li manda solo quando ogni
/// scrittura prima di loro è confermata, uno alla volta: se il collegamento cade dopo
/// uno di loro, le altre modifiche sono già scritte.
pub fn write_order<'a>(names: impl Iterator<Item = &'a str>) -> Vec<&'a str> {
    let (link, rest): (Vec<&str>, Vec<&str>) = names.partition(|n| cuts_link(n));
    rest.into_iter().chain(link).collect()
}

/// Dove e perché la coda si è fermata da sola: la prima scrittura senza risposta, o
/// rifiutata perché la scheda non dà più segni di vita.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Halt {
    pub name: String,
    /// Il testo dell'esito, quello che la riga mostra.
    pub why: String,
    /// Le modifiche rimaste in coda e non mandate.
    pub not_sent: usize,
}

/// Perché un parametro che può interrompere il collegamento resta da scrivere e non
/// parte: una scrittura prima di lui non è stata confermata.
pub const LINK_HELD: &str = "Non mandata: può interrompere il collegamento e una scrittura \
     precedente non è stata confermata";

/// Il testo dell'avviso di una coda fermata, con le scritture confermate finora.
pub fn halt_text(halt: &Halt, written: usize) -> String {
    let mut why = halt.why.clone();
    if let Some(first) = why.get(..1) {
        why = first.to_lowercase() + &why[1..];
    }
    format!(
        "Scrittura fermata a {}: {why}. Confermate {written}, non mandate {}: le \
         modifiche non scritte restano. Per riprendere premi «Scrivi sulla scheda».",
        halt.name, halt.not_sent
    )
}

/// L'ultimo esito di una riga che resta a schermo.
#[derive(Debug, Clone, PartialEq)]
pub enum RowResult {
    /// La scrittura non è andata: la riga diventa rossa con il motivo.
    Failed(String),
    /// La scheda ha riletto il valore voluto in ritardo: la modifica è fatta.
    Late(String),
    /// Il valore della scheda è incerto (`ParamStore::unsettled`): il valore
    /// arrivato può essere la copia in ritardo di una risposta precedente. La
    /// scheda non ha detto che la scrittura è fallita: il motivo è un avviso in
    /// ambra, non una riga rossa. Va via quando uno scaricamento lo rende noto
    /// (`drop_settled`), non con una conferma.
    Uncertain(String),
}

/// Le scritture chieste da questa pagina.
#[derive(Debug, Default)]
pub struct Writes {
    /// Le modifiche ancora da mandare, in ordine.
    queue: VecDeque<String>,
    /// Gli stessi nomi della coda, per sapere subito se una riga è in coda.
    queued: HashSet<String>,
    /// Le scritture mandate e il valore mandato, in attesa dell'esito.
    open: BTreeMap<String, f32>,
    /// Le scritture chiuse senza rilettura: la scheda può ancora rispondere dopo.
    late: BTreeSet<String>,
    results: BTreeMap<String, RowResult>,
    /// Quante voci di `write_log` sono già state lette (`Shared::write_count` alla
    /// lettura precedente).
    seen: u64,
    /// Le scritture della scrittura in corso (mandate o da mandare) e quante hanno
    /// già il loro esito.
    batch: usize,
    done: usize,
    /// Le scritture della scrittura in corso confermate dalla scheda.
    written: usize,
    /// Una scrittura della scrittura in corso si è chiusa senza conferma (valore
    /// diverso, nessuna risposta, interrotta o rifiutata): i parametri che possono
    /// interrompere il collegamento non partono più.
    failed: bool,
    /// I nomi della scrittura in corso, come l'utente l'ha chiesta: l'avviso del fermo
    /// parla di loro.
    names: BTreeSet<String>,
    /// Le modifiche della scrittura in corso uscite dalla coda senza partire (coda
    /// fermata, scrittura bloccata, Annulla), per l'avviso del fermo.
    unsent: usize,
    /// Dove la coda si è fermata da sola, finché l'utente non chiude l'avviso o
    /// scrive di nuovo.
    halt: Option<Halt>,
}

impl Writes {
    /// Mette in coda, nell'ordine di `write_order`, le modifiche dei parametri che si
    /// possono scrivere (`sendable`: sulla scheda, non di sola lettura né volatili) e
    /// toglie i loro esiti vecchi.
    pub fn start(&mut self, edits: &Edits, sendable: impl Fn(&str) -> bool) {
        self.queue = write_order(edits.names().filter(|n| sendable(n)))
            .into_iter()
            .map(str::to_string)
            .collect();
        self.queued = self.queue.iter().cloned().collect();
        self.names = self.queue.iter().cloned().collect();
        for name in &self.queue {
            self.results.remove(name);
        }
        self.batch = self.queue.len();
        self.done = 0;
        self.written = 0;
        self.failed = false;
        self.unsent = 0;
        self.halt = None;
    }

    /// Ferma la coda dopo l'esito `r` di `name`, la prima volta.
    fn halt_after(&mut self, name: &str, r: &Result<WriteOutcome, WriteError>) {
        if self.halt.is_none() {
            // Le non mandate sono anche quelle uscite dalla coda prima del fermo: la
            // scrittura bloccata perché il collegamento si è perso prima dell'esito.
            self.take_queue();
            self.halt = Some(Halt {
                name: name.to_string(),
                why: write_text(r),
                not_sent: self.unsent,
            });
        }
    }

    /// Dove la coda si è fermata da sola, se si è fermata.
    pub fn halt(&self) -> Option<&Halt> {
        self.halt.as_ref()
    }

    /// L'utente chiude l'avviso della coda fermata.
    pub fn dismiss_halt(&mut self) {
        self.halt = None;
    }

    /// L'avviso del fermo dice che le modifiche non scritte restano: quando nessuna
    /// modifica della scrittura fermata resta (la scheda ha risposto in ritardo con i
    /// valori voluti, o l'utente le ha tolte) e niente aspetta più un esito, non vale
    /// più e si chiude.
    pub fn settle_halt(&mut self, edits: &Edits) {
        let left = self.names.iter().any(|n| edits.modified(n));
        if self.halt.is_some() && !self.busy() && !left {
            self.halt = None;
        }
    }

    /// Le scritture della scrittura in corso confermate dalla scheda.
    pub fn written(&self) -> usize {
        self.written
    }

    /// La scheda collegata non è più quella delle scritture: niente più coda,
    /// scritture aperte, esiti, riletture tardive attese né fermo. Resta il punto a
    /// cui `write_log` è già stato letto.
    pub fn forget_board(&mut self) {
        *self = Writes {
            seen: self.seen,
            ..Writes::default()
        };
    }

    /// Legge da `log` gli esiti nuovi delle scritture di questa pagina:
    /// - confermata: la modifica è fatta e si toglie;
    /// - valore diverso, nessuna risposta, interrotta, rifiutata qui o dalla scheda
    ///   (PARAM_ERROR, con il motivo): la modifica resta
    ///   e la riga diventa rossa con il motivo;
    /// - riletta in ritardo: uguale al valore voluto, la modifica è fatta; diversa,
    ///   la riga resta rossa con il valore riletto.
    ///
    /// Le voci nuove sono le ultime `total - seen` di `log` (`total` è
    /// `Shared::write_count`). `kind_of` dà il tipo del parametro sulla scheda, per
    /// confrontare i valori.
    pub fn absorb(
        &mut self,
        log: &VecDeque<LogEntry>,
        total: u64,
        edits: &mut Edits,
        kind_of: impl Fn(&str) -> Option<MavParamType>,
    ) {
        let fresh = new_entries(self.seen, total, log.len());
        self.seen = total;
        for (name, r) in log.range(log.len() - fresh..) {
            self.on_outcome(name, r, edits, &kind_of);
        }
    }

    fn on_outcome(
        &mut self,
        name: &str,
        r: &Result<WriteOutcome, WriteError>,
        edits: &mut Edits,
        kind_of: &impl Fn(&str) -> Option<MavParamType>,
    ) {
        // Una rilettura tardiva chiude una scrittura già chiusa, non una aperta; un
        // valore incerto non chiude niente.
        let sent = match r {
            Ok(WriteOutcome::LateReadback(_) | WriteOutcome::Uncertain(_)) => None,
            _ => self.open.remove(name),
        };
        if sent.is_some() {
            self.done += 1;
        }
        match (r, sent) {
            (Ok(WriteOutcome::LateReadback(got)), _) => {
                if !self.late.remove(name) {
                    return;
                }
                let applied = edits
                    .get(name)
                    .zip(kind_of(name))
                    .is_some_and(|(wanted, kind)| same_value(wanted, *got, kind));
                let result = if applied {
                    edits.remove(name);
                    self.written += 1;
                    RowResult::Late(write_text(r))
                } else {
                    RowResult::Failed(write_text(r))
                };
                self.results.insert(name.to_string(), result);
            }
            // Il valore della scheda non è noto (una copia in ritardo di una
            // risposta di prima): la riga lo dice finché uno scaricamento non lo
            // rilegge (`drop_settled`); la modifica resta. Vale per la riga anche
            // se la scrittura non è di questa pagina: è il valore della scheda a
            // essere incerto, e una rilettura tardiva non arriverà più (il core
            // la tiene per un dubbio).
            (Ok(WriteOutcome::Uncertain(_)), _) => {
                self.late.remove(name);
                self.results
                    .insert(name.to_string(), RowResult::Uncertain(write_text(r)));
            }
            // L'esito di una scrittura che questa pagina non ha aperto non la riguarda.
            (_, None) => {}
            (Ok(WriteOutcome::Confirmed(_)), Some(sent)) => {
                if edits.get(name) == Some(sent) {
                    edits.remove(name);
                }
                // Un dubbio arrivato con la scrittura aperta resta: la scheda
                // lo toglie solo con uno scaricamento (`drop_settled`).
                if !matches!(self.results.get(name), Some(RowResult::Uncertain(_))) {
                    self.results.remove(name);
                }
                self.written += 1;
            }
            (
                Ok(
                    WriteOutcome::Timeout
                    | WriteOutcome::Interrupted
                    | WriteOutcome::CalibrationInterrupted,
                ),
                Some(_),
            ) => {
                self.failed = true;
                self.late.insert(name.to_string());
                self.results
                    .insert(name.to_string(), RowResult::Failed(write_text(r)));
                // Nessuna risposta: la scheda può non ricevere più niente (un
                // parametro che interrompe il collegamento, il collegamento che cade).
                // La coda si ferma qui; un'armata la ferma già `pump` con il motivo.
                if matches!(r, Ok(WriteOutcome::Timeout)) {
                    self.halt_after(name, r);
                }
            }
            (
                Ok(WriteOutcome::Mismatch { .. } | WriteOutcome::Refused { .. }) | Err(_),
                Some(_),
            ) => {
                self.failed = true;
                self.results
                    .insert(name.to_string(), RowResult::Failed(write_text(r)));
                // La scheda non dà più segni di vita: anche le prossime sarebbero
                // rifiutate per lo stesso motivo.
                if matches!(
                    r,
                    Err(WriteError::NoFreshHeartbeat | WriteError::NotConnected)
                ) {
                    self.halt_after(name, r);
                }
            }
        }
    }

    /// I comandi da mandare ora: le modifiche in coda finché ci sono meno di
    /// `MAX_OPEN` scritture aperte. Un parametro che può interrompere il collegamento
    /// (`cuts_link`, in fondo alla coda) parte solo senza altre scritture aperte, e
    /// da solo; se una scrittura prima di lui non è stata confermata non parte più e
    /// resta da scrivere, con la riga rossa e il motivo (`LINK_HELD`). Se scrivere non
    /// si può, `blocked` dice perché (drone armato, scheda non collegata, parametri
    /// non letti): la coda si svuota e ogni modifica rimasta resta da scrivere, con la
    /// riga rossa e il motivo. Una modifica tolta nel frattempo, o di un parametro che
    /// la scheda non ha più (`on_board`), non si manda.
    pub fn pump(
        &mut self,
        edits: &Edits,
        blocked: Option<&str>,
        on_board: impl Fn(&str) -> bool,
    ) -> Vec<Command> {
        if let Some(reason) = blocked {
            for name in self.take_queue() {
                let text = format!("Non mandata. {reason}");
                self.results.insert(name, RowResult::Failed(text));
            }
            return Vec::new();
        }
        let mut out = Vec::new();
        while self.open.len() < MAX_OPEN {
            let Some(front) = self.queue.front() else {
                break;
            };
            let link = cuts_link(front);
            if link && self.failed {
                // Da qui in fondo la coda ha solo parametri che possono interrompere
                // il collegamento (`write_order`): nessuno parte.
                for name in self.take_queue() {
                    let held = RowResult::Failed(LINK_HELD.to_string());
                    self.results.insert(name, held);
                }
                break;
            }
            if link && !self.open.is_empty() {
                // Aspetta l'esito delle scritture aperte.
                break;
            }
            let Some(name) = self.queue.pop_front() else {
                break;
            };
            self.queued.remove(&name);
            match edits.get(&name).filter(|_| on_board(&name)) {
                Some(value) => {
                    self.late.remove(&name);
                    self.open.insert(name.clone(), value);
                    out.push(Command::SetParam { name, value });
                    if link {
                        // Uno alla volta: il prossimo aspetta il suo esito.
                        break;
                    }
                }
                None => self.batch = self.batch.saturating_sub(1),
            }
        }
        out
    }

    /// Svuota la coda: quello che non è partito esce dalla scrittura in corso e si
    /// conta tra le non mandate.
    fn take_queue(&mut self) -> Vec<String> {
        self.queued.clear();
        self.batch = self.batch.saturating_sub(self.queue.len());
        self.unsent += self.queue.len();
        self.queue.drain(..).collect()
    }

    /// Toglie i segni di valore incerto delle righe che la scheda non dà più
    /// per incerte (`ParamStore::unsettled`): uno scaricamento le ha rilette.
    pub fn drop_settled(&mut self, unsettled: impl Fn(&str) -> bool) {
        self.results
            .retain(|name, r| !matches!(r, RowResult::Uncertain(_)) || unsettled(name));
    }

    /// L'ultimo esito della riga `name`.
    pub fn result(&self, name: &str) -> Option<&RowResult> {
        self.results.get(name)
    }

    /// La riga `name` è in coda o aspetta l'esito.
    pub fn is_writing(&self, name: &str) -> bool {
        self.open.contains_key(name) || self.queued.contains(name)
    }

    /// Una scrittura è in coda o aspetta l'esito.
    pub fn busy(&self) -> bool {
        !self.open.is_empty() || !self.queue.is_empty()
    }

    /// Ci sono modifiche in coda, non ancora mandate.
    pub fn has_queue(&self) -> bool {
        !self.queue.is_empty()
    }

    /// Quante scritture della scrittura in corso hanno già il loro esito, su quante.
    pub fn progress(&self) -> (usize, usize) {
        (self.done, self.batch)
    }

    /// L'utente cambia di nuovo la riga: l'esito vecchio non vale più, e nemmeno una
    /// rilettura tardiva che arrivasse dopo.
    pub fn forget(&mut self, name: &str) {
        self.results.remove(name);
        self.late.remove(name);
    }

    /// Il collegamento è stato chiuso e i parametri azzerati prima dell'esito delle
    /// scritture aperte: non ne arriverà nessuno, le modifiche restano da scrivere.
    pub fn forget_open(&mut self) {
        self.batch = self.batch.saturating_sub(self.open.len());
        self.open.clear();
    }

    /// Annulla durante una scrittura: le modifiche non ancora mandate escono dalla
    /// coda e restano da scrivere; le scritture già mandate aspettano il loro esito,
    /// che si vede nella riga.
    pub fn stop(&mut self) {
        self.take_queue();
    }

    /// Annulla a scrittura finita: niente più esiti a schermo, riletture tardive
    /// attese né avviso del fermo, che parlava delle modifiche tolte. Le scritture
    /// aperte, se ce ne fossero, restano seguite.
    pub fn cancel(&mut self) {
        self.late.clear();
        self.results.clear();
        self.halt = None;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mavlink::dialects::ardupilotmega::MavParamError;

    const CAPACITY: &str = "BATT_CAPACITY";

    fn real(_: &str) -> Option<MavParamType> {
        Some(MavParamType::MAV_PARAM_TYPE_REAL32)
    }

    fn on_board(_: &str) -> bool {
        true
    }

    const ARMED: &str = "Il drone è armato: disarma prima di scrivere";

    /// Il registro come lo tiene il collegamento: le ultime `CAP` voci (come
    /// `WRITE_LOG_CAP`) e quante ne sono entrate in tutto (`write_count`).
    #[derive(Default)]
    struct Log {
        entries: VecDeque<LogEntry>,
        total: u64,
    }

    const CAP: usize = 100;

    impl Log {
        fn of(
            entries: impl IntoIterator<Item = (&'static str, Result<WriteOutcome, WriteError>)>,
        ) -> Log {
            let mut log = Log::default();
            for (name, r) in entries {
                log.push(name, r);
            }
            log
        }

        fn push(&mut self, name: &str, r: Result<WriteOutcome, WriteError>) {
            if self.entries.len() == CAP {
                self.entries.pop_front();
            }
            self.entries.push_back((name.to_string(), r));
            self.total += 1;
        }

        /// La pagina legge il registro com'è adesso.
        fn read(&self, w: &mut Writes, edits: &mut Edits) {
            w.absorb(&self.entries, self.total, edits, real);
        }
    }

    /// Una modifica di `BATT_CAPACITY` a 5000 già mandata alla scheda.
    fn sent() -> (Writes, Edits) {
        let mut edits = Edits::default();
        edits.set(CAPACITY, 5000.0);
        let mut w = Writes::default();
        w.start(&edits, on_board);
        let commands = w.pump(&edits, None, on_board);
        assert_eq!(
            commands,
            [Command::SetParam {
                name: CAPACITY.to_string(),
                value: 5000.0
            }]
        );
        assert!(w.is_writing(CAPACITY));
        (w, edits)
    }

    /// Il testo atteso di un rifiuto e il rifiuto che viene dopo nella catena. Il
    /// `match` elenca ogni variante di `WriteError`: un rifiuto nuovo non compila
    /// finché non ha qui il suo testo e il suo posto nella catena, che la prova
    /// percorre tutta.
    fn refusal(e: WriteError) -> (&'static str, Option<WriteError>) {
        match e {
            WriteError::Armed => (
                "Il drone è armato: disarma prima di scrivere",
                Some(WriteError::UnknownParam),
            ),
            WriteError::UnknownParam => (
                "Parametro sconosciuto: non è nell'elenco della scheda",
                Some(WriteError::AlreadyPending),
            ),
            WriteError::AlreadyPending => (
                "Una scrittura di questo parametro è già in corso",
                Some(WriteError::InvalidValue),
            ),
            WriteError::InvalidValue => (
                "Valore non valido: deve essere un numero, intero per un parametro intero",
                Some(WriteError::NotConnected),
            ),
            WriteError::NotConnected => (
                "Scheda non collegata: impossibile scrivere",
                Some(WriteError::NoFreshHeartbeat),
            ),
            WriteError::NoFreshHeartbeat => (
                "Nessun heartbeat recente dalla scheda: non scrivo",
                Some(WriteError::Busy),
            ),
            WriteError::Busy => (
                "Lettura dei parametri in corso: riprova tra poco",
                Some(WriteError::BoardUnconfirmed),
            ),
            WriteError::BoardUnconfirmed => (
                "Identità della scheda non ancora confermata",
                Some(WriteError::CalibrationRunning),
            ),
            WriteError::CalibrationRunning => (
                "Calibrazione in corso: i parametri si scrivono quando è finita",
                Some(WriteError::CompassReportWaiting),
            ),
            WriteError::CompassReportWaiting => (
                "C'è un rapporto della bussola che aspetta: decidi nella pagina Bussola, poi scrivi",
                None,
            ),
        }
    }

    /// Lo stesso per gli esiti: il testo atteso e l'esito dopo nella catena.
    fn outcome(o: WriteOutcome) -> (&'static str, Option<WriteOutcome>) {
        match o {
            WriteOutcome::Confirmed(_) => (
                "Confermato dalla scheda: 5000",
                Some(WriteOutcome::Mismatch {
                    wanted: 5000.0,
                    got: 4000.0,
                }),
            ),
            WriteOutcome::Mismatch { .. } => (
                "La scheda ha tenuto 4000 invece di 5000",
                Some(WriteOutcome::Timeout),
            ),
            WriteOutcome::Timeout => (
                "Nessuna risposta dalla scheda",
                Some(WriteOutcome::Interrupted),
            ),
            WriteOutcome::Interrupted => (
                "Interrotta: il drone si è armato, esito non confermato",
                Some(WriteOutcome::CalibrationInterrupted),
            ),
            WriteOutcome::CalibrationInterrupted => (
                "Interrotta: è in corso una calibrazione, esito non confermato",
                Some(WriteOutcome::LateReadback(10.5)),
            ),
            WriteOutcome::LateReadback(_) => (
                "Valore riletto in ritardo: 10,5",
                Some(WriteOutcome::Uncertain(3300.0)),
            ),
            WriteOutcome::Uncertain(_) => (
                "Valore incerto: 3300 può essere una copia in ritardo di una risposta precedente \
                 della scheda",
                Some(WriteOutcome::Refused {
                    error: MavParamError::MAV_PARAM_ERROR_PERMISSION_DENIED,
                    kept: Some(0.0),
                }),
            ),
            WriteOutcome::Refused { .. } => (
                "Rifiutato dalla scheda: scrittura non permessa; la scheda tiene 0",
                None,
            ),
        }
    }

    #[test]
    fn every_outcome_and_refusal_has_its_italian_text() {
        let mut seen = Vec::new();
        let mut next = Some(WriteOutcome::Confirmed(5000.0));
        while let Some(o) = next {
            let (text, after) = outcome(o);
            assert_eq!(write_text(&Ok(o)), text, "{o:?}");
            assert!(!seen.contains(&text), "catena chiusa su se stessa: {o:?}");
            seen.push(text);
            next = after;
        }
        let mut next = Some(WriteError::Armed);
        while let Some(e) = next {
            let (text, after) = refusal(e);
            assert_eq!(write_text(&Err(e)), text, "{e:?}");
            assert!(!seen.contains(&text), "catena chiusa su se stessa: {e:?}");
            seen.push(text);
            next = after;
        }
        // Otto esiti e dieci rifiuti: una variante nuova cambia il conto, e la
        // prova lo ricorda anche se la catena fosse stata spezzata.
        assert_eq!(seen.len(), 18);
    }

    #[test]
    fn a_confirmed_write_removes_the_edit() {
        let (mut w, mut edits) = sent();
        let log = Log::of([(CAPACITY, Ok(WriteOutcome::Confirmed(5000.0)))]);
        log.read(&mut w, &mut edits);
        assert!(edits.is_clean());
        assert_eq!(w.result(CAPACITY), None);
        assert!(!w.is_writing(CAPACITY));
    }

    #[test]
    fn a_different_readback_leaves_the_row_red_with_the_value_read() {
        let (mut w, mut edits) = sent();
        let mismatch = WriteOutcome::Mismatch {
            wanted: 5000.0,
            got: 4000.0,
        };
        let log = Log::of([(CAPACITY, Ok(mismatch))]);
        log.read(&mut w, &mut edits);
        assert_eq!(edits.get(CAPACITY), Some(5000.0));
        assert_eq!(
            w.result(CAPACITY),
            Some(&RowResult::Failed(
                "La scheda ha tenuto 4000 invece di 5000".to_string()
            ))
        );
        assert!(!w.is_writing(CAPACITY));
    }

    /// Un rifiuto della scheda (PARAM_ERROR) lascia la riga rossa con il
    /// motivo e il valore che la scheda tiene, non «Nessuna risposta», e non
    /// ferma la coda: la scheda risponde.
    #[test]
    fn a_refusal_by_the_board_leaves_the_row_red_with_the_reason() {
        let (mut w, mut edits) = sent();
        let refused = WriteOutcome::Refused {
            error: MavParamError::MAV_PARAM_ERROR_PERMISSION_DENIED,
            kept: Some(3300.0),
        };
        let log = Log::of([(CAPACITY, Ok(refused))]);
        log.read(&mut w, &mut edits);
        assert_eq!(edits.get(CAPACITY), Some(5000.0));
        assert_eq!(
            w.result(CAPACITY),
            Some(&RowResult::Failed(
                "Rifiutato dalla scheda: scrittura non permessa; la scheda tiene 3300".to_string()
            ))
        );
        assert!(!w.is_writing(CAPACITY));
        assert!(w.halt().is_none());
    }

    #[test]
    fn no_answer_leaves_the_row_red_until_a_late_readback() {
        let (mut w, mut edits) = sent();
        let mut log = Log::of([(CAPACITY, Ok(WriteOutcome::Timeout))]);
        log.read(&mut w, &mut edits);
        assert_eq!(
            w.result(CAPACITY),
            Some(&RowResult::Failed(
                "Nessuna risposta dalla scheda".to_string()
            ))
        );
        assert_eq!(edits.get(CAPACITY), Some(5000.0));
        // La scheda risponde dopo, con il valore voluto: la modifica è fatta.
        log.push(CAPACITY, Ok(WriteOutcome::LateReadback(5000.0)));
        log.read(&mut w, &mut edits);
        assert!(edits.is_clean());
        assert_eq!(
            w.result(CAPACITY),
            Some(&RowResult::Late(
                "Valore riletto in ritardo: 5000".to_string()
            ))
        );
    }

    #[test]
    fn an_uncertain_value_marks_the_row_until_a_download_rereads_it() {
        let (mut w, mut edits) = sent();
        let mut log = Log::of([(CAPACITY, Ok(WriteOutcome::Confirmed(5000.0)))]);
        log.read(&mut w, &mut edits);
        assert!(edits.is_clean());
        // Una copia in ritardo di una risposta di prima, dopo la conferma.
        log.push(CAPACITY, Ok(WriteOutcome::Uncertain(3300.0)));
        log.read(&mut w, &mut edits);
        let uncertain = RowResult::Uncertain(
            "Valore incerto: 3300 può essere una copia in ritardo di una risposta \
             precedente della scheda"
                .to_string(),
        );
        assert_eq!(w.result(CAPACITY), Some(&uncertain));
        // Resta finché la scheda lo dà per incerto; uno scaricamento lo toglie.
        w.drop_settled(|_| true);
        assert_eq!(w.result(CAPACITY), Some(&uncertain));
        w.drop_settled(|_| false);
        assert_eq!(w.result(CAPACITY), None);
    }

    #[test]
    fn a_confirmation_keeps_a_doubt_that_arrived_while_the_write_was_open() {
        let (mut w, mut edits) = sent();
        // Una copia di un elenco di prima arriva con la scrittura aperta, poi la
        // conferma: la scheda resta incerta, la riga anche.
        let mut log = Log::of([(CAPACITY, Ok(WriteOutcome::Uncertain(1000.0)))]);
        log.read(&mut w, &mut edits);
        log.push(CAPACITY, Ok(WriteOutcome::Confirmed(5000.0)));
        log.read(&mut w, &mut edits);
        assert!(edits.is_clean());
        assert!(matches!(w.result(CAPACITY), Some(RowResult::Uncertain(_))));
        w.drop_settled(|_| true);
        assert!(matches!(w.result(CAPACITY), Some(RowResult::Uncertain(_))));
        // Uno scaricamento lo rende noto.
        w.drop_settled(|_| false);
        assert_eq!(w.result(CAPACITY), None);
        // Gli altri esiti non sono toccati da `drop_settled`.
        let (mut w, mut edits) = sent();
        let log = Log::of([(CAPACITY, Ok(WriteOutcome::Timeout))]);
        log.read(&mut w, &mut edits);
        w.drop_settled(|_| false);
        assert!(matches!(w.result(CAPACITY), Some(RowResult::Failed(_))));
    }

    #[test]
    fn a_late_readback_of_the_old_value_keeps_the_row_red() {
        let (mut w, mut edits) = sent();
        let mut log = Log::of([(CAPACITY, Ok(WriteOutcome::Interrupted))]);
        log.read(&mut w, &mut edits);
        log.push(CAPACITY, Ok(WriteOutcome::LateReadback(3300.0)));
        log.read(&mut w, &mut edits);
        assert_eq!(edits.get(CAPACITY), Some(5000.0));
        assert_eq!(
            w.result(CAPACITY),
            Some(&RowResult::Failed(
                "Valore riletto in ritardo: 3300".to_string()
            ))
        );
    }

    #[test]
    fn a_refused_write_shows_why_and_keeps_the_edit() {
        for (error, text) in [
            (
                WriteError::Armed,
                "Il drone è armato: disarma prima di scrivere",
            ),
            (
                WriteError::NoFreshHeartbeat,
                "Nessun heartbeat recente dalla scheda: non scrivo",
            ),
            // Scaricamento in corso: Scrivi è spento, ma un rifiuto che arriva lo
            // stesso si mostra e la modifica resta.
            (
                WriteError::Busy,
                "Lettura dei parametri in corso: riprova tra poco",
            ),
        ] {
            let (mut w, mut edits) = sent();
            let log = Log::of([(CAPACITY, Err(error))]);
            log.read(&mut w, &mut edits);
            assert_eq!(edits.get(CAPACITY), Some(5000.0));
            assert_eq!(
                w.result(CAPACITY),
                Some(&RowResult::Failed(text.to_string()))
            );
            assert!(!w.is_writing(CAPACITY));
        }
    }

    #[test]
    fn only_the_entries_after_the_last_read_are_new() {
        let mut edits = Edits::default();
        let mut w = Writes::default();
        // Un esito di prima che la pagina scrivesse: letto, non riguarda la pagina.
        let mut log = Log::of([(CAPACITY, Ok(WriteOutcome::Timeout))]);
        log.read(&mut w, &mut edits);
        edits.set(CAPACITY, 5000.0);
        w.start(&edits, on_board);
        assert_eq!(w.pump(&edits, None, on_board).len(), 1);
        // Riletto senza voci nuove: la voce vecchia non chiude la scrittura.
        log.read(&mut w, &mut edits);
        assert!(w.is_writing(CAPACITY));
        assert_eq!(w.result(CAPACITY), None);
        // Una voce nuova uguale alla vecchia è nuova lo stesso: il numero la dice.
        log.push(CAPACITY, Ok(WriteOutcome::Timeout));
        log.read(&mut w, &mut edits);
        assert!(!w.is_writing(CAPACITY));
        assert!(matches!(w.result(CAPACITY), Some(RowResult::Failed(_))));
    }

    #[test]
    fn a_full_log_that_drops_its_oldest_entries_still_gives_the_new_ones() {
        let mut edits = Edits::default();
        let mut w = Writes::default();
        let mut log = Log::default();
        for i in 0..CAP {
            log.push(&format!("P{i}"), Ok(WriteOutcome::Confirmed(1.0)));
        }
        log.read(&mut w, &mut edits);
        edits.set(CAPACITY, 5000.0);
        w.start(&edits, on_board);
        w.pump(&edits, None, on_board);
        // Pieno: la voce più vecchia esce e la nuova entra in fondo.
        log.push(CAPACITY, Ok(WriteOutcome::Confirmed(5000.0)));
        assert_eq!(log.entries.len(), CAP);
        log.read(&mut w, &mut edits);
        assert!(edits.is_clean());
        assert!(!w.is_writing(CAPACITY));
    }

    #[test]
    fn more_new_entries_than_the_log_holds_are_read_as_far_as_they_remain() {
        assert_eq!(new_entries(0, 3, 3), 3);
        assert_eq!(new_entries(3, 3, 3), 0);
        // 150 entrate dopo l'ultima lettura, 100 ancora nel registro: tutte nuove.
        assert_eq!(new_entries(40, 190, CAP), CAP);
        let (mut w, mut edits) = sent();
        let mut log = Log::default();
        for i in 0..CAP + 20 {
            log.push(&format!("P{i}"), Ok(WriteOutcome::Confirmed(1.0)));
        }
        // L'esito della pagina è l'ultimo: resta nel registro e si legge.
        log.push(CAPACITY, Ok(WriteOutcome::Confirmed(5000.0)));
        log.read(&mut w, &mut edits);
        assert!(edits.is_clean());
        assert!(!w.is_writing(CAPACITY));
    }

    #[test]
    fn at_most_ten_writes_are_open_and_none_start_when_writing_is_not_allowed() {
        let mut edits = Edits::default();
        for i in 0..12 {
            edits.set(&format!("P{i:02}"), 1.0);
        }
        let mut w = Writes::default();
        w.start(&edits, on_board);
        assert_eq!(w.pump(&edits, None, on_board).len(), MAX_OPEN);
        assert!(w.pump(&edits, None, on_board).is_empty());
        // Due esiti liberano due posti.
        let log = Log::of([
            ("P00", Ok(WriteOutcome::Confirmed(1.0))),
            ("P01", Ok(WriteOutcome::Confirmed(1.0))),
        ]);
        log.read(&mut w, &mut edits);
        // Il drone si è armato: la coda si ferma e le modifiche restano da scrivere,
        // con il motivo; non contano tra gli esiti arrivati.
        assert!(w.pump(&edits, Some(ARMED), on_board).is_empty());
        assert!(w.pump(&edits, None, on_board).is_empty());
        assert!(!w.is_writing("P10"));
        assert_eq!(edits.len(), 10);
        assert_eq!(
            w.result("P10"),
            Some(&RowResult::Failed(format!("Non mandata. {ARMED}")))
        );
        assert_eq!(w.progress(), (2, 10));
    }

    #[test]
    fn stopping_mid_write_keeps_the_writes_already_sent_and_their_outcomes() {
        let mut edits = Edits::default();
        for i in 0..12 {
            edits.set(&format!("P{i:02}"), 1.0);
        }
        let mut w = Writes::default();
        w.start(&edits, on_board);
        assert_eq!(w.pump(&edits, None, on_board).len(), MAX_OPEN);
        w.stop();
        // Le due non mandate tornano da scrivere, senza esito; le dieci aspettano.
        assert!(w.busy());
        assert!(w.is_writing("P00"));
        assert!(!w.is_writing("P11"));
        assert_eq!(w.result("P11"), None);
        assert_eq!(edits.len(), 12);
        assert!(w.pump(&edits, None, on_board).is_empty());
        let log = Log::of([
            ("P00", Ok(WriteOutcome::Timeout)),
            ("P01", Ok(WriteOutcome::Confirmed(1.0))),
        ]);
        log.read(&mut w, &mut edits);
        assert_eq!(
            w.result("P00"),
            Some(&RowResult::Failed(
                "Nessuna risposta dalla scheda".to_string()
            ))
        );
        assert_eq!(edits.get("P01"), None);
        assert_eq!(w.progress(), (2, 10));
    }

    #[test]
    fn a_parameter_the_board_no_longer_has_is_never_sent() {
        let mut edits = Edits::default();
        edits.set("BATT_CAPACITY", 5000.0);
        edits.set("BATT2_CAPACITY", 1000.0);
        let mut w = Writes::default();
        let board = |n: &str| n != "BATT2_CAPACITY";
        w.start(&edits, board);
        assert!(!w.is_writing("BATT2_CAPACITY"));
        let commands = w.pump(&edits, None, board);
        assert_eq!(
            commands,
            [Command::SetParam {
                name: "BATT_CAPACITY".to_string(),
                value: 5000.0
            }]
        );
        assert_eq!(w.progress(), (0, 1));
        // Sparito dopo l'inizio: esce dalla scrittura senza partire.
        let mut w = Writes::default();
        w.start(&edits, on_board);
        assert_eq!(w.pump(&edits, None, board).len(), 1);
        assert_eq!(w.progress(), (0, 1));
    }

    #[test]
    fn a_row_left_as_it_is_ignores_its_late_readback() {
        let (mut w, mut edits) = sent();
        let mut log = Log::of([(CAPACITY, Ok(WriteOutcome::Timeout))]);
        log.read(&mut w, &mut edits);
        // "Lascia com'è": la modifica e il suo esito non ci sono più.
        edits.remove(CAPACITY);
        w.forget(CAPACITY);
        log.push(CAPACITY, Ok(WriteOutcome::LateReadback(3300.0)));
        log.read(&mut w, &mut edits);
        assert_eq!(w.result(CAPACITY), None);
        assert!(edits.is_clean());
    }

    #[test]
    fn parameters_that_can_cut_the_link_are_known_by_name_and_prefix() {
        for name in [
            "MAV_SYSID",
            "MAV_GCS_SYSID",
            "MAV_GCS_SYSID_HI",
            "MAV_OPTIONS",
            "MAV1_OPTIONS",
            "MAV12_OPTIONS",
            "SERIAL0_BAUD",
            "SERIAL1_PROTOCOL",
            "SERIAL2_OPTIONS",
            "SERIAL_PASS1",
            "NET_ENABLE",
            "NET_P1_TYPE",
            "BRD_SER1_RTSCTS",
        ] {
            assert!(cuts_link(name), "{name}");
        }
        for name in [
            "BATT_CAPACITY",
            "MAV_TELEM_DELAY",
            "MAV1_PARAMS",
            "MAV_OPTIONSX",
            "BRD_SERIAL_NUM",
            "SERIALX",
            "NETX_ENABLE",
            "SYSID",
            "RC_SPEED",
        ] {
            assert!(!cuts_link(name), "{name}");
        }
    }

    #[test]
    fn parameters_that_can_cut_the_link_are_written_last() {
        let names = [
            "BATT_CAPACITY",
            "MAV_SYSID",
            "RC_SPEED",
            "SERIAL1_BAUD",
            "ATC_RAT_RLL_P",
        ];
        let order = write_order(names.iter().copied());
        assert_eq!(
            order,
            [
                "BATT_CAPACITY",
                "RC_SPEED",
                "ATC_RAT_RLL_P",
                "MAV_SYSID",
                "SERIAL1_BAUD"
            ]
        );
        let mut edits = Edits::default();
        for name in names {
            edits.set(name, 1.0);
        }
        let mut w = Writes::default();
        w.start(&edits, on_board);
        // Prima le altre, insieme; quelle che toccano il collegamento aspettano.
        assert_eq!(
            names_of(w.pump(&edits, None, on_board)),
            ["ATC_RAT_RLL_P", "BATT_CAPACITY", "RC_SPEED"]
        );
    }

    /// I nomi dei comandi mandati.
    fn names_of(commands: Vec<Command>) -> Vec<String> {
        commands
            .into_iter()
            .map(|c| match c {
                Command::SetParam { name, .. } => name,
                other => panic!("{other:?}"),
            })
            .collect()
    }

    /// Due modifiche normali e due che toccano il collegamento, in coda.
    fn link_queue() -> (Writes, Edits) {
        let mut edits = Edits::default();
        for name in ["BATT_CAPACITY", "MAV_SYSID", "RC_SPEED", "SERIAL1_PROTOCOL"] {
            edits.set(name, 2.0);
        }
        let mut w = Writes::default();
        w.start(&edits, on_board);
        (w, edits)
    }

    #[test]
    fn link_writes_leave_one_at_a_time_after_every_other_is_confirmed() {
        let (mut w, mut edits) = link_queue();
        let mut log = Log::default();
        // Giro 1: partono le due normali, nessuna di quelle del collegamento.
        assert_eq!(
            names_of(w.pump(&edits, None, on_board)),
            ["BATT_CAPACITY", "RC_SPEED"]
        );
        // Finché una delle normali è aperta, nessuna del collegamento parte.
        log.push("BATT_CAPACITY", Ok(WriteOutcome::Confirmed(2.0)));
        log.read(&mut w, &mut edits);
        assert!(w.pump(&edits, None, on_board).is_empty());
        assert!(w.is_writing("MAV_SYSID"));
        // Tutte confermate: parte la prima del collegamento, da sola.
        log.push("RC_SPEED", Ok(WriteOutcome::Confirmed(2.0)));
        log.read(&mut w, &mut edits);
        assert_eq!(names_of(w.pump(&edits, None, on_board)), ["MAV_SYSID"]);
        assert!(w.pump(&edits, None, on_board).is_empty());
        // Confermata: parte la seconda.
        log.push("MAV_SYSID", Ok(WriteOutcome::Confirmed(2.0)));
        log.read(&mut w, &mut edits);
        assert_eq!(
            names_of(w.pump(&edits, None, on_board)),
            ["SERIAL1_PROTOCOL"]
        );
        log.push("SERIAL1_PROTOCOL", Ok(WriteOutcome::Confirmed(2.0)));
        log.read(&mut w, &mut edits);
        assert!(edits.is_clean());
        assert!(!w.busy());
        assert_eq!(w.progress(), (4, 4));
    }

    #[test]
    fn link_writes_are_not_sent_after_an_earlier_write_failed() {
        let failures: [Result<WriteOutcome, WriteError>; 4] = [
            Ok(WriteOutcome::Mismatch {
                wanted: 2.0,
                got: 1.0,
            }),
            Ok(WriteOutcome::Interrupted),
            Err(WriteError::Armed),
            Err(WriteError::UnknownParam),
        ];
        for failure in failures {
            let (mut w, mut edits) = link_queue();
            w.pump(&edits, None, on_board);
            let log = Log::of([
                ("BATT_CAPACITY", failure),
                ("RC_SPEED", Ok(WriteOutcome::Confirmed(2.0))),
            ]);
            log.read(&mut w, &mut edits);
            assert!(w.pump(&edits, None, on_board).is_empty(), "{failure:?}");
            assert!(!w.busy(), "{failure:?}");
            for name in ["MAV_SYSID", "SERIAL1_PROTOCOL"] {
                assert_eq!(edits.get(name), Some(2.0), "{failure:?}");
                assert_eq!(
                    w.result(name),
                    Some(&RowResult::Failed(LINK_HELD.to_string())),
                    "{failure:?}"
                );
            }
            assert_eq!(w.progress(), (2, 2), "{failure:?}");
        }
        // Anche dopo il primo del collegamento: se non è confermato, il secondo
        // resta.
        let (mut w, mut edits) = link_queue();
        w.pump(&edits, None, on_board);
        let mut log = Log::of([
            ("BATT_CAPACITY", Ok(WriteOutcome::Confirmed(2.0))),
            ("RC_SPEED", Ok(WriteOutcome::Confirmed(2.0))),
        ]);
        log.read(&mut w, &mut edits);
        assert_eq!(names_of(w.pump(&edits, None, on_board)), ["MAV_SYSID"]);
        log.push(
            "MAV_SYSID",
            Ok(WriteOutcome::Mismatch {
                wanted: 2.0,
                got: 1.0,
            }),
        );
        log.read(&mut w, &mut edits);
        assert!(w.pump(&edits, None, on_board).is_empty());
        assert_eq!(
            w.result("SERIAL1_PROTOCOL"),
            Some(&RowResult::Failed(LINK_HELD.to_string()))
        );
    }

    #[test]
    fn the_halt_counts_the_same_unsent_writes_whether_the_link_or_the_timeout_comes_first() {
        const LOST: &str = "Scheda non collegata: impossibile scrivere";
        for lost_first in [true, false] {
            let (mut w, mut edits) = link_queue();
            w.pump(&edits, None, on_board);
            let mut log = Log::of([
                ("BATT_CAPACITY", Ok(WriteOutcome::Confirmed(2.0))),
                ("RC_SPEED", Ok(WriteOutcome::Confirmed(2.0))),
            ]);
            log.read(&mut w, &mut edits);
            assert_eq!(names_of(w.pump(&edits, None, on_board)), ["MAV_SYSID"]);
            // MAV_SYSID cambiato: il collegamento cade e la scrittura non ha
            // risposta. La pagina può vedere prima l'uno o prima l'altra.
            log.push("MAV_SYSID", Ok(WriteOutcome::Timeout));
            if lost_first {
                assert!(w.pump(&edits, Some(LOST), on_board).is_empty());
                log.read(&mut w, &mut edits);
            } else {
                log.read(&mut w, &mut edits);
                assert!(w.pump(&edits, Some(LOST), on_board).is_empty());
            }
            let halt = w.halt().expect("coda fermata").clone();
            assert_eq!(halt.name, "MAV_SYSID", "{lost_first}");
            assert_eq!(halt.not_sent, 1, "{lost_first}");
            assert_eq!(
                halt_text(&halt, w.written()),
                "Scrittura fermata a MAV_SYSID: nessuna risposta dalla scheda. Confermate \
                 2, non mandate 1: le modifiche non scritte restano. Per riprendere premi \
                 «Scrivi sulla scheda».",
                "{lost_first}"
            );
            assert_eq!(edits.get("SERIAL1_PROTOCOL"), Some(2.0), "{lost_first}");
        }
    }

    #[test]
    fn the_halt_notice_closes_when_no_edit_of_its_write_is_left() {
        let (mut w, mut edits) = queued(2);
        w.pump(&edits, None, on_board);
        let mut log = Log::of([
            ("P00", Ok(WriteOutcome::Timeout)),
            ("P01", Ok(WriteOutcome::Timeout)),
        ]);
        log.read(&mut w, &mut edits);
        assert!(w.halt().is_some());
        // La scheda risponde in ritardo con il valore voluto per una delle due: l'altra
        // resta da scrivere e l'avviso resta.
        log.push("P00", Ok(WriteOutcome::LateReadback(1.0)));
        log.read(&mut w, &mut edits);
        w.settle_halt(&edits);
        assert!(w.halt().is_some());
        // Anche per l'altra: nessuna modifica della scrittura fermata resta, e una
        // modifica nuova di un'altra riga non tiene in vita l'avviso.
        edits.set("ALTRO", 3.0);
        log.push("P01", Ok(WriteOutcome::LateReadback(1.0)));
        log.read(&mut w, &mut edits);
        assert_eq!(edits.get("P01"), None);
        w.settle_halt(&edits);
        assert_eq!(w.halt(), None);
    }

    #[test]
    fn annulla_after_a_halt_closes_its_notice() {
        let (mut w, mut edits) = queued(3);
        w.pump(&edits, None, on_board);
        let log = Log::of([("P00", Ok(WriteOutcome::Timeout))]);
        log.read(&mut w, &mut edits);
        assert!(w.halt().is_some());
        w.cancel();
        assert_eq!(w.halt(), None);
    }

    /// `n` modifiche P00, P01, … a 1, in coda.
    fn queued(n: usize) -> (Writes, Edits) {
        let mut edits = Edits::default();
        for i in 0..n {
            edits.set(&format!("P{i:02}"), 1.0);
        }
        let mut w = Writes::default();
        w.start(&edits, on_board);
        (w, edits)
    }

    #[test]
    fn the_queue_stops_at_the_first_timeout_and_says_what_was_not_sent() {
        let (mut w, mut edits) = queued(25);
        // Primo giro: le prime dieci partono.
        assert_eq!(w.pump(&edits, None, on_board).len(), MAX_OPEN);
        let mut log = Log::default();
        for i in 0..3 {
            log.push(&format!("P{i:02}"), Ok(WriteOutcome::Confirmed(1.0)));
        }
        log.read(&mut w, &mut edits);
        // Tre esiti, tre posti: partono P10, P11, P12.
        assert_eq!(w.pump(&edits, None, on_board).len(), 3);
        assert_eq!(w.halt(), None);
        // La scheda non risponde più: al primo Timeout la coda si ferma.
        log.push("P03", Ok(WriteOutcome::Timeout));
        log.read(&mut w, &mut edits);
        let halt = w.halt().expect("coda fermata").clone();
        assert_eq!(halt.name, "P03");
        assert_eq!(halt.why, "Nessuna risposta dalla scheda");
        assert_eq!(halt.not_sent, 12);
        assert!(w.pump(&edits, None, on_board).is_empty());
        assert!(!w.has_queue());
        // Le non mandate restano da scrivere, senza esito.
        assert_eq!(edits.get("P24"), Some(1.0));
        assert_eq!(w.result("P24"), None);
        assert_eq!(w.written(), 3);
        // Le scritture già mandate arrivano lo stesso: si contano, e un secondo
        // Timeout non cambia il punto in cui la coda si è fermata.
        log.push("P04", Ok(WriteOutcome::Confirmed(1.0)));
        log.push("P05", Ok(WriteOutcome::Timeout));
        log.read(&mut w, &mut edits);
        assert_eq!(w.written(), 4);
        assert_eq!(w.halt().map(|h| h.name.as_str()), Some("P03"));
        assert_eq!(
            halt_text(w.halt().unwrap(), w.written()),
            "Scrittura fermata a P03: nessuna risposta dalla scheda. Confermate 4, \
             non mandate 12: le modifiche non scritte restano. Per riprendere premi \
             «Scrivi sulla scheda»."
        );
        // Riprendere è una scrittura nuova, chiesta dall'utente: niente più fermo.
        w.start(&edits, on_board);
        assert_eq!(w.halt(), None);
        assert_eq!(w.written(), 0);
        assert!(!w.pump(&edits, None, on_board).is_empty());
    }

    #[test]
    fn a_timeout_with_nothing_left_in_the_queue_still_says_where_it_stopped() {
        let (mut w, mut edits) = queued(1);
        w.pump(&edits, None, on_board);
        let log = Log::of([("P00", Ok(WriteOutcome::Timeout))]);
        log.read(&mut w, &mut edits);
        let halt = w.halt().unwrap();
        assert_eq!(halt.not_sent, 0);
        assert_eq!(
            halt_text(halt, w.written()),
            "Scrittura fermata a P00: nessuna risposta dalla scheda. Confermate 0, \
             non mandate 0: le modifiche non scritte restano. Per riprendere premi \
             «Scrivi sulla scheda»."
        );
    }

    #[test]
    fn a_refusal_for_a_stale_heartbeat_stops_the_queue_and_others_do_not() {
        for (error, halts) in [
            (WriteError::NoFreshHeartbeat, true),
            (WriteError::NotConnected, true),
            (WriteError::Armed, false),
            (WriteError::UnknownParam, false),
            (WriteError::Busy, false),
        ] {
            let (mut w, mut edits) = queued(15);
            w.pump(&edits, None, on_board);
            let log = Log::of([("P00", Err(error))]);
            log.read(&mut w, &mut edits);
            assert_eq!(w.halt().is_some(), halts, "{error:?}");
            assert_eq!(w.has_queue(), !halts, "{error:?}");
        }
        // Un valore diverso e un'armata durante la scrittura non fermano la coda:
        // l'armata la ferma già il collegamento, con il suo motivo.
        for outcome in [
            WriteOutcome::Mismatch {
                wanted: 1.0,
                got: 2.0,
            },
            WriteOutcome::Interrupted,
        ] {
            let (mut w, mut edits) = queued(15);
            w.pump(&edits, None, on_board);
            let log = Log::of([("P00", Ok(outcome))]);
            log.read(&mut w, &mut edits);
            assert_eq!(w.halt(), None, "{outcome:?}");
            assert!(w.has_queue(), "{outcome:?}");
        }
    }

    #[test]
    fn closing_the_halt_notice_keeps_the_edits() {
        let (mut w, mut edits) = queued(12);
        w.pump(&edits, None, on_board);
        let log = Log::of([("P00", Ok(WriteOutcome::Timeout))]);
        log.read(&mut w, &mut edits);
        assert!(w.halt().is_some());
        w.dismiss_halt();
        assert_eq!(w.halt(), None);
        assert_eq!(edits.len(), 12);
    }

    #[test]
    fn forgetting_the_board_drops_everything_but_what_was_already_read() {
        let (mut w, mut edits) = sent();
        let mut log = Log::of([(CAPACITY, Ok(WriteOutcome::Timeout))]);
        log.read(&mut w, &mut edits);
        assert!(w.halt().is_some());
        w.forget_board();
        assert!(!w.busy());
        assert_eq!(w.result(CAPACITY), None);
        assert_eq!(w.halt(), None);
        assert_eq!(w.progress(), (0, 0));
        // La rilettura tardiva della scheda di prima non tocca più niente, e le voci
        // già lette non si rileggono.
        edits.set(CAPACITY, 5000.0);
        log.push(CAPACITY, Ok(WriteOutcome::LateReadback(5000.0)));
        log.read(&mut w, &mut edits);
        assert_eq!(edits.get(CAPACITY), Some(5000.0));
        assert_eq!(w.result(CAPACITY), None);
    }

    #[test]
    fn a_link_reset_forgets_the_open_writes() {
        let (mut w, edits) = sent();
        w.forget_open();
        assert!(!w.is_writing(CAPACITY));
        assert_eq!(w.result(CAPACITY), None);
        assert_eq!(edits.get(CAPACITY), Some(5000.0));
    }
}
