//! Lo stato delle modifiche della pagina (modifiche, valori non validi, scritture,
//! riga scelta) e quando si può scrivere.

use gc_core::link::{LinkState, Shared};
use gc_core::params::meta::MetaDb;
use gc_core::params::{Download, Param, ParamStore, WriteError};
use gc_core::profile::Profile;
use gc_core::text::it_num;

use super::edits::{check_value, locked, parse_value, Draft, Edits};
use super::table::RowView;
use super::writes::{write_text, Writes};

/// Le modifiche, i valori non validi, le scritture e la riga scelta.
#[derive(Default)]
pub struct Model {
    pub edits: Edits,
    pub writes: Writes,
    pub selected: Option<String>,
    /// Il file da cui vengono le modifiche, se sono state caricate da un file; torna
    /// `None` quando non resta nessuna modifica (`settle`).
    pub file: Option<String>,
}

impl Model {
    /// Quello che la tabella e il dettaglio mostrano per `p`.
    pub fn row<'a>(&'a self, p: &'a Param, meta: &'a MetaDb, profile: &'a Profile) -> RowView<'a> {
        RowView {
            p,
            meta: meta.get(&p.name),
            rec: profile.recommended_for(&p.name),
            edit: self.edits.get(&p.name),
            draft: self.edits.draft(&p.name),
            writing: self.writes.is_writing(&p.name),
            result: self.writes.result(&p.name),
            selected: self.selected.as_deref() == Some(p.name.as_str()),
        }
    }

    /// Senza modifiche né valori non validi non c'è più un file da cui vengono; senza
    /// le modifiche della scrittura fermata il suo avviso non vale più.
    pub fn settle(&mut self) {
        if self.edits.is_clean() {
            self.file = None;
        }
        self.writes.settle_halt(&self.edits);
    }

    /// Toglie modifiche, valori non validi, esiti e scritture in coda: la scheda a
    /// cui erano destinate non è più quella collegata. Restituisce quante modifiche
    /// (valide o no) sono state tolte.
    pub fn forget_board(&mut self) -> usize {
        let dropped = self.edits.count_all();
        self.edits.clear();
        self.writes.forget_board();
        self.file = None;
        dropped
    }

    /// Il testo che il campo di `p` mostra quando nessuno ci scrive.
    fn shown(&self, p: &Param) -> String {
        match (self.edits.draft(&p.name), self.edits.get(&p.name)) {
            (Some(draft), _) => draft.text.clone(),
            (None, Some(v)) => it_num(v),
            (None, None) => it_num(p.value),
        }
    }

    /// Il valore voluto per `p`, già letto: uguale alla scheda non è una modifica;
    /// non valido resta a schermo con il motivo e non si manda.
    fn want(&mut self, p: &Param, wanted: Result<f32, String>, text: String) {
        self.writes.forget(&p.name);
        match wanted {
            Ok(v) => self.edits.want(p, v),
            Err(error) => self.edits.set_draft(&p.name, Draft { text, error }),
        }
    }

    /// L'utente ha finito di scrivere nel campo di `name`. Un parametro di sola
    /// lettura o volatile non prende modifiche (il suo campo è spento).
    pub fn commit(&mut self, store: &ParamStore, meta: &MetaDb, name: &str, text: &str) {
        let Some(p) = store.get(name) else {
            return;
        };
        let text = text.trim();
        if locked(name, meta.get(name)) || self.writes.is_writing(name) || text == self.shown(p) {
            return;
        }
        self.want(p, parse_value(text, p), text.to_string());
    }

    /// Un valore scelto dal menu o il consigliato del profilo.
    pub fn choose(&mut self, store: &ParamStore, meta: &MetaDb, name: &str, v: f32) {
        let Some(p) = store.get(name) else {
            return;
        };
        if locked(name, meta.get(name)) || self.writes.is_writing(name) {
            return;
        }
        self.want(p, check_value(v, p.kind), it_num(v));
    }

    /// "Lascia com'è": resta il valore della scheda.
    pub fn keep(&mut self, name: &str) {
        self.edits.remove(name);
        self.writes.forget(name);
    }

    /// Toglie le modifiche dei parametri che la scheda non ha più.
    pub fn drop_orphans(&mut self, names: &[String]) {
        for name in names {
            self.keep(name);
        }
    }

    /// Che cosa farebbe Annulla adesso.
    pub fn cancel_meaning(&self) -> Cancel {
        if self.writes.busy() {
            if self.writes.has_queue() {
                Cancel::Stop
            } else {
                Cancel::Waiting
            }
        } else if self.edits.is_clean() {
            Cancel::Nothing
        } else {
            Cancel::Clear
        }
    }

    /// Annulla. Durante una scrittura ferma solo la coda: le modifiche non mandate
    /// restano da scrivere e le scritture già mandate aspettano il loro esito. A
    /// scrittura finita toglie modifiche, valori non validi ed esiti. Con solo
    /// scritture già mandate in attesa non c'è niente da fare.
    pub fn cancel(&mut self) {
        match self.cancel_meaning() {
            Cancel::Stop => self.writes.stop(),
            Cancel::Clear => {
                self.edits.clear();
                self.writes.cancel();
            }
            Cancel::Waiting | Cancel::Nothing => {}
        }
    }
}

/// Che cosa fa Annulla, e quindi se è acceso e che cosa dice il suo suggerimento.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Cancel {
    /// Ferma la coda della scrittura in corso.
    Stop,
    /// Toglie modifiche, valori non validi ed esiti.
    Clear,
    /// Restano solo scritture già mandate che aspettano la risposta della scheda:
    /// non c'è niente da fermare, Annulla è spento.
    Waiting,
    /// Niente da togliere: Annulla è spento.
    Nothing,
}

impl Cancel {
    pub fn enabled(self) -> bool {
        matches!(self, Cancel::Stop | Cancel::Clear)
    }

    /// Il suggerimento di Annulla, acceso o spento.
    pub fn hint(self) -> &'static str {
        match self {
            Cancel::Stop => {
                "Ferma la scrittura: le modifiche non ancora mandate restano da \
                 scrivere; quelle già mandate aspettano il loro esito, che si vede \
                 nella riga"
            }
            Cancel::Clear => "Toglie tutte le modifiche non scritte",
            Cancel::Waiting => {
                "In attesa delle risposte della scheda alle scritture già mandate: \
                 non c'è più niente da fermare"
            }
            Cancel::Nothing => "Nessuna modifica da togliere",
        }
    }
}

/// Lo stato del collegamento che decide se si può scrivere.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Link {
    pub connected: bool,
    /// Armato secondo l'ultimo heartbeat; falso senza collegamento.
    pub armed: bool,
    /// I parametri sono stati scaricati tutti.
    pub complete: bool,
    /// L'identità della scheda è confermata (`LinkStats::board` con l'UID arrivato,
    /// anche `NotReported`): finché non lo è, la scheda tornata può essere un'altra.
    pub confirmed: bool,
    /// Perché lo stato dello scaricamento non lascia scrivere; `None` se lo lascia.
    pub params: Option<&'static str>,
}

/// Perché, con questo stato dello scaricamento, non si scrive; `None` se si può.
/// Segue il collegamento (`ParamStore::begin_write`): durante la lettura rifiuta
/// (`Busy`); a lettura incompleta scrive i parametri ricevuti, che sono quelli in
/// tabella; senza parametri ogni scrittura sarebbe "parametro sconosciuto".
pub fn params_block(state: &Download) -> Option<&'static str> {
    match state {
        Download::Complete | Download::Incomplete { total: 1.., .. } => None,
        Download::Running { .. } => {
            Some("Lettura dei parametri in corso: si scrive quando è finita")
        }
        Download::Idle | Download::Incomplete { total: 0, .. } => {
            Some("Nessun parametro letto dalla scheda")
        }
        Download::Stale => Some("Parametri non aggiornati: collegamento perso"),
    }
}

/// Perché non si scrive finché l'identità della scheda non è confermata.
pub const UNCONFIRMED: &str = "Identità della scheda non ancora confermata";

impl Link {
    pub fn read(s: &Shared) -> Link {
        let connected = s.link.state == LinkState::Connected;
        Link {
            connected,
            armed: connected && s.vehicle.armed,
            complete: *s.params.state() == Download::Complete,
            confirmed: s.link.identity_confirmed,
            params: params_block(s.params.state()),
        }
    }

    /// Perché adesso non si può scrivere niente; `None` se si può.
    pub fn block(self) -> Option<String> {
        if !self.connected {
            Some(write_text(&Err(WriteError::NotConnected)))
        } else if self.armed {
            Some(write_text(&Err(WriteError::Armed)))
        } else if !self.confirmed {
            Some(UNCONFIRMED.to_string())
        } else {
            self.params.map(str::to_string)
        }
    }
}

/// Quello che la pagina ha in sospeso, per il pulsante "Scrivi sulla scheda".
#[derive(Debug, Clone, Copy, Default)]
pub struct Pending {
    /// Una scrittura è in coda o aspetta gli esiti.
    pub busy: bool,
    /// La finestra per caricare un file è aperta.
    pub loading: bool,
    /// Valori non validi a schermo.
    pub invalid: usize,
    /// Modifiche da scrivere.
    pub edits: usize,
}

/// Perché il pulsante "Scrivi sulla scheda" è spento; `None` se si può scrivere.
/// Il controllo dell'armato lo rifà comunque il collegamento, nel momento dell'invio.
pub fn write_block(link: Link, p: Pending) -> Option<String> {
    if let Some(reason) = link.block() {
        Some(reason)
    } else if p.busy {
        Some("Scrittura in corso".to_string())
    } else if p.loading {
        Some("Si sta scegliendo un file da caricare".to_string())
    } else if p.invalid > 0 {
        Some(match p.invalid {
            1 => "C'è un valore non valido da correggere".to_string(),
            n => format!("Ci sono {n} valori non validi da correggere"),
        })
    } else if p.edits == 0 {
        Some("Nessuna modifica da scrivere".to_string())
    } else {
        None
    }
}

#[cfg(test)]
mod tests {
    use mavlink::dialects::ardupilotmega::MavParamType;

    use super::*;
    use crate::pages::parametri::store_with;

    const CONNECTED: Link = Link {
        connected: true,
        armed: false,
        complete: true,
        confirmed: true,
        params: None,
    };

    fn pending(edits: usize) -> Pending {
        Pending {
            edits,
            ..Pending::default()
        }
    }

    #[test]
    fn write_waits_until_the_board_identity_is_confirmed() {
        use gc_core::link::{BoardIdentity, BoardUid};

        let mut s = Shared::default();
        s.link.state = LinkState::Connected;
        let board = |uid| {
            Some(BoardIdentity {
                system: 1,
                component: 1,
                uid,
            })
        };
        let reason = |s: &Shared| write_block(Link::read(s), pending(1));
        // Nessuna scheda seguita, o tornata e non ancora riconosciuta: non si scrive.
        for b in [None, board(BoardUid::Unknown)] {
            s.link.board = b;
            s.link.identity_confirmed = false;
            assert!(!Link::read(&s).confirmed);
            assert_eq!(Link::read(&s).block().as_deref(), Some(UNCONFIRMED));
        }
        // L'UID arrivato, anche quando la scheda non ne dà uno: si scrive (con i
        // parametri letti).
        let known = BoardUid::Known {
            uid: 7,
            uid2: [0; 18],
        };
        for uid in [BoardUid::NotReported, known] {
            s.link.board = board(uid);
            // Un UID noto non basta: conta l'identità dimostrata dal worker
            // (orologio verificato, nessun riavvio tenuto).
            s.link.identity_confirmed = false;
            assert!(!Link::read(&s).confirmed);
            assert_eq!(Link::read(&s).block().as_deref(), Some(UNCONFIRMED));
            s.link.identity_confirmed = true;
            assert!(Link::read(&s).confirmed);
            assert_ne!(reason(&s).as_deref(), Some(UNCONFIRMED));
            assert_eq!(
                Link::read(&s).block().as_deref(),
                params_block(s.params.state())
            );
        }
        // Scollegata o armata dice prima quel motivo.
        s.link.board = None;
        s.link.state = LinkState::Lost;
        assert_eq!(
            reason(&s).as_deref(),
            Some("Scheda non collegata: impossibile scrivere")
        );
    }

    #[test]
    fn write_is_off_with_the_reason_when_armed_unplugged_or_without_edits() {
        assert_eq!(write_block(CONNECTED, pending(2)), None);
        let armed = Link {
            armed: true,
            ..CONNECTED
        };
        assert_eq!(
            write_block(armed, pending(2)).as_deref(),
            Some("Il drone è armato: disarma prima di scrivere")
        );
        let unplugged = Link {
            connected: false,
            ..CONNECTED
        };
        assert_eq!(
            write_block(unplugged, pending(2)).as_deref(),
            Some("Scheda non collegata: impossibile scrivere")
        );
        assert_eq!(
            write_block(CONNECTED, pending(0)).as_deref(),
            Some("Nessuna modifica da scrivere")
        );
        let reading = Link {
            complete: false,
            params: params_block(&Download::Running {
                received: 3,
                total: 10,
            }),
            ..CONNECTED
        };
        assert_eq!(
            write_block(reading, pending(2)).as_deref(),
            Some("Lettura dei parametri in corso: si scrive quando è finita")
        );
        let busy = Pending {
            busy: true,
            ..pending(2)
        };
        assert!(write_block(CONNECTED, busy).is_some());
        let loading = Pending {
            loading: true,
            ..pending(2)
        };
        assert_eq!(
            write_block(CONNECTED, loading).as_deref(),
            Some("Si sta scegliendo un file da caricare")
        );
        let invalid = Pending {
            invalid: 1,
            ..pending(2)
        };
        assert_eq!(
            write_block(CONNECTED, invalid).as_deref(),
            Some("C'è un valore non valido da correggere")
        );
        assert_eq!(armed.block(), write_block(armed, pending(2)));
        assert_eq!(CONNECTED.block(), None);
    }

    fn typed_store() -> ParamStore {
        store_with(&[
            ("BATT_CAPACITY", 3300.0, MavParamType::MAV_PARAM_TYPE_INT32),
            ("BATT_CRT_VOLT", 0.0, MavParamType::MAV_PARAM_TYPE_REAL32),
        ])
    }

    #[test]
    fn a_typed_value_becomes_an_edit_and_the_board_value_removes_it() {
        let store = typed_store();
        let meta = MetaDb::embedded();
        let mut model = Model::default();
        model.commit(&store, meta, "BATT_CRT_VOLT", "10,2");
        assert_eq!(model.edits.get("BATT_CRT_VOLT"), Some(10.2));
        model.commit(&store, meta, "BATT_CRT_VOLT", "0");
        assert!(model.edits.is_clean());
        // Lasciare il campo senza cambiare il testo non crea modifiche.
        model.commit(&store, meta, "BATT_CRT_VOLT", " 0 ");
        assert!(model.edits.is_clean());
    }

    #[test]
    fn a_decimal_in_an_integer_field_is_never_an_edit() {
        let store = typed_store();
        let meta = MetaDb::embedded();
        let mut model = Model::default();
        model.commit(&store, meta, "BATT_CAPACITY", "5000,5");
        assert_eq!(model.edits.len(), 0);
        let draft = model.edits.draft("BATT_CAPACITY").unwrap();
        assert_eq!(draft.text, "5000,5");
        assert_eq!(
            draft.error,
            "Solo numeri interi: la scheda taglierebbe i decimali"
        );
        // Con un valore non valido a schermo "Scrivi" è spento, e nulla parte.
        let invalid = Pending {
            invalid: 1,
            ..pending(0)
        };
        assert!(write_block(CONNECTED, invalid).is_some());
        model.writes.start(&model.edits, |_| true);
        assert!(model.writes.pump(&model.edits, None, |_| true).is_empty());
        // Il numero intero corregge il campo e diventa la modifica.
        model.commit(&store, meta, "BATT_CAPACITY", "5000");
        assert!(model.edits.draft("BATT_CAPACITY").is_none());
        assert_eq!(model.edits.get("BATT_CAPACITY"), Some(5000.0));
    }

    #[test]
    fn the_recommended_value_and_keep_change_only_the_edits() {
        let store = typed_store();
        let meta = MetaDb::embedded();
        let mut model = Model::default();
        model.choose(&store, meta, "BATT_CRT_VOLT", 10.2);
        assert_eq!(model.edits.get("BATT_CRT_VOLT"), Some(10.2));
        model.keep("BATT_CRT_VOLT");
        assert!(model.edits.is_clean());
    }

    #[test]
    fn cancel_during_a_write_only_stops_the_queue() {
        let store = typed_store();
        let meta = MetaDb::embedded();
        let mut model = Model::default();
        model.choose(&store, meta, "BATT_CAPACITY", 5000.0);
        model.choose(&store, meta, "BATT_CRT_VOLT", 10.2);
        model.writes.start(&model.edits, |_| true);
        assert_eq!(model.writes.pump(&model.edits, None, |_| true).len(), 2);
        model.cancel();
        // Mandate: restano seguite e le modifiche restano.
        assert!(model.writes.busy());
        assert!(model.writes.is_writing("BATT_CAPACITY"));
        assert_eq!(model.edits.len(), 2);
        // A scrittura finita Annulla toglie tutto.
        model.writes.forget_open();
        model.cancel();
        assert!(model.edits.is_clean());
    }

    #[test]
    fn annulla_is_off_while_only_sent_writes_wait() {
        let store = typed_store();
        let meta = MetaDb::embedded();
        let mut model = Model::default();
        assert_eq!(model.cancel_meaning(), Cancel::Nothing);
        model.choose(&store, meta, "BATT_CAPACITY", 5000.0);
        model.choose(&store, meta, "BATT_CRT_VOLT", 10.2);
        assert_eq!(model.cancel_meaning(), Cancel::Clear);
        model.writes.start(&model.edits, |_| true);
        // In coda e non ancora mandate: Annulla ferma la coda.
        assert_eq!(model.cancel_meaning(), Cancel::Stop);
        assert!(Cancel::Stop.enabled());
        assert_eq!(model.writes.pump(&model.edits, None, |_| true).len(), 2);
        // Tutte mandate: si aspetta la scheda, Annulla è spento e non fa niente.
        assert_eq!(model.cancel_meaning(), Cancel::Waiting);
        assert!(!Cancel::Waiting.enabled());
        assert!(Cancel::Waiting
            .hint()
            .starts_with("In attesa delle risposte"));
        model.cancel();
        assert!(model.writes.is_writing("BATT_CAPACITY"));
        assert_eq!(model.edits.len(), 2);
        // Finita senza esito: le modifiche restano e Annulla le toglie.
        model.writes.forget_open();
        assert_eq!(model.cancel_meaning(), Cancel::Clear);
        model.cancel();
        assert_eq!(model.cancel_meaning(), Cancel::Nothing);
    }

    #[test]
    fn writing_follows_what_the_link_accepts_for_each_download_state() {
        // Il collegamento rifiuta solo durante la lettura (`Busy`); a lettura
        // incompleta scrive i parametri ricevuti; senza parametri non c'è niente da
        // scrivere.
        assert_eq!(params_block(&Download::Complete), None);
        let incomplete = Download::Incomplete {
            received: 980,
            total: 1000,
        };
        assert_eq!(params_block(&incomplete), None);
        let running = Download::Running {
            received: 300,
            total: 1000,
        };
        assert_eq!(
            params_block(&running),
            Some("Lettura dei parametri in corso: si scrive quando è finita")
        );
        let nothing = Download::Incomplete {
            received: 0,
            total: 0,
        };
        for state in [Download::Idle, nothing] {
            assert_eq!(
                params_block(&state),
                Some("Nessun parametro letto dalla scheda"),
                "{state:?}"
            );
        }
        assert_eq!(
            params_block(&Download::Stale),
            Some("Parametri non aggiornati: collegamento perso")
        );
        // Collegato, disarmato e lettura incompleta: si scrive.
        let link = Link {
            complete: false,
            params: params_block(&incomplete),
            ..CONNECTED
        };
        assert_eq!(write_block(link, pending(1)), None);
    }

    fn locked_store() -> ParamStore {
        store_with(&[
            ("STAT_BOOTCNT", 15.0, MavParamType::MAV_PARAM_TYPE_INT16),
            ("BARO1_DEVID", 721_154.0, MavParamType::MAV_PARAM_TYPE_INT32),
            (
                "BARO1_GND_PRESS",
                98_607.4,
                MavParamType::MAV_PARAM_TYPE_REAL32,
            ),
            ("BATT_CAPACITY", 3300.0, MavParamType::MAV_PARAM_TYPE_INT32),
        ])
    }

    #[test]
    fn read_only_and_volatile_parameters_take_no_edit() {
        let store = locked_store();
        let meta = MetaDb::embedded();
        let mut model = Model::default();
        model.commit(&store, meta, "STAT_BOOTCNT", "0");
        model.choose(&store, meta, "BARO1_DEVID", 1.0);
        model.commit(&store, meta, "BARO1_GND_PRESS", "100000");
        assert!(model.edits.is_clean());
        // Un parametro normale accanto prende la modifica.
        model.commit(&store, meta, "BATT_CAPACITY", "5000");
        assert_eq!(model.edits.get("BATT_CAPACITY"), Some(5000.0));
    }

    #[test]
    fn a_value_outside_the_metadata_range_is_an_edit_with_its_warning_line() {
        let store = store_with(&[("RC_SPEED", 490.0, MavParamType::MAV_PARAM_TYPE_INT16)]);
        let meta = MetaDb::embedded();
        let mut model = Model::default();
        let p = store.get("RC_SPEED").unwrap();
        let prof = Profile::embedded();
        let message = |model: &Model| model.row(p, meta, &prof).message().is_some();
        assert!(!message(&model));
        model.choose(&store, meta, "RC_SPEED", 1600.0);
        assert_eq!(model.edits.get("RC_SPEED"), Some(1600.0));
        assert!(model.edits.draft("RC_SPEED").is_none());
        // La riga ha sotto l'avviso, e si può scrivere.
        assert!(message(&model));
        assert_eq!(write_block(CONNECTED, pending(1)), None);
        model.commit(&store, meta, "RC_SPEED", "400");
        assert!(!message(&model));
    }

    #[test]
    fn forgetting_the_board_drops_edits_results_and_the_file_and_counts_them() {
        let store = typed_store();
        let meta = MetaDb::embedded();
        let mut model = Model {
            file: Some("prova.parm".to_string()),
            ..Model::default()
        };
        model.choose(&store, meta, "BATT_CAPACITY", 5000.0);
        model.commit(&store, meta, "BATT_CRT_VOLT", "abc");
        model.writes.start(&model.edits, |_| true);
        assert!(model.writes.busy());
        assert_eq!(model.forget_board(), 2);
        assert!(model.edits.is_clean());
        assert!(!model.writes.busy());
        assert_eq!(model.file, None);
        assert_eq!(model.forget_board(), 0);
    }

    #[test]
    fn the_file_of_the_edits_is_forgotten_when_no_edit_is_left() {
        let mut model = Model {
            file: Some("prova.parm".to_string()),
            ..Model::default()
        };
        model.edits.set("BATT_CAPACITY", 5000.0);
        model.settle();
        assert_eq!(model.file.as_deref(), Some("prova.parm"));
        model.edits.clear();
        model.settle();
        assert_eq!(model.file, None);
    }

    #[test]
    fn orphan_edits_can_be_dropped() {
        let mut model = Model::default();
        model.edits.set("BATT2_CAPACITY", 1000.0);
        model.edits.set("BATT_CAPACITY", 5000.0);
        let store = typed_store();
        let orphans = model.edits.orphans(&store);
        assert_eq!(orphans, ["BATT2_CAPACITY"]);
        model.drop_orphans(&orphans);
        assert_eq!(model.edits.names().collect::<Vec<_>>(), ["BATT_CAPACITY"]);
    }
}
