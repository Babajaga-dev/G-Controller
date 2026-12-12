//! Il registro di debug dal lato dell'app (`gc_core::sim::DebugLog`): quello che il
//! simulatore non vede da solo, cioè il joypad, il supervisore e il collegamento.
//! Esiste solo mentre il collegamento è il simulatore: `GcApp::logic` lo chiama a ogni
//! giro con il veicolo finto, e senza veicolo finto non scrive niente. Solo cambi di
//! stato e avvisi nuovi, mai un valore a ogni giro.

use std::collections::HashMap;
use std::time::Instant;

use gc_core::pilot::runtime::{PilotHandle, PilotStatus};
use gc_core::pilot::safety::SafetyState;
use gc_core::pilot::{Activation, CommandId, CommandResult, PadHealth};
use gc_core::sim::{DebugLog, FakeVehicle};

/// L'ora locale `hh:mm:ss.mmm` delle righe del registro.
pub(crate) fn local_clock() -> String {
    chrono::Local::now().format("%H:%M:%S%.3f").to_string()
}

/// Quanti avvisi si ripetono nella riga della disattivazione del joypad.
const RECENT_NOTICES: usize = 4;

/// Le grandezze del pilota seguite, in forma da confrontare: a ogni giro si confronta
/// questa con quella di prima e si scrive (e si formatta) solo quello che è cambiato.
#[derive(Clone, PartialEq)]
struct Seen {
    activation: Option<Activation>,
    state: SafetyState,
    health: PadHealth,
    stream_blocked: Option<String>,
    neutral_hold: Option<String>,
    fault: Option<String>,
    mapping_changed: bool,
    reader_error: Option<String>,
}

impl Seen {
    fn of(s: &PilotStatus) -> Seen {
        Seen {
            activation: s.activation,
            state: s.state,
            health: s.health,
            stream_blocked: s.stream_blocked.clone(),
            neutral_hold: s.neutral_hold.clone(),
            fault: s.fault.clone(),
            mapping_changed: s.mapping_changed,
            reader_error: s.reader_error.clone(),
        }
    }
}

/// Quello che il giro di prima ha visto, per scrivere solo i cambiamenti.
#[derive(Default)]
pub(crate) struct SimWatch {
    /// Il registro a cui si scrive adesso: un altro (un veicolo finto nuovo) azzera
    /// tutto e riparte dall'intestazione.
    log: Option<DebugLog>,
    seen: Option<Seen>,
    /// I comandi al veicolo, per numero, con l'ultimo esito scritto.
    commands: HashMap<CommandId, (u8, Option<CommandResult>)>,
    /// L'ora dell'ultimo avviso già scritto.
    notice_at: Option<Instant>,
    board_changes: Option<u32>,
}

impl SimWatch {
    /// Un giro: con il veicolo finto scrive i cambiamenti di attivazione del joypad,
    /// di stato del supervisore, del flusso, i comandi con il loro esito, gli avvisi
    /// nuovi e il cambio di scheda rilevato dal collegamento (`board_changes` si legge
    /// solo se il registro c'è). Senza veicolo finto (un altro collegamento) dimentica
    /// tutto e stacca il pilota dal registro; con un veicolo finto nuovo (un altro
    /// registro) riparte da capo e riaggancia il pilota.
    pub(crate) fn observe(
        &mut self,
        sim: Option<&FakeVehicle>,
        pilot: &PilotHandle,
        s: &PilotStatus,
        board_changes: impl FnOnce() -> u32,
    ) {
        let log = sim.and_then(FakeVehicle::debug_log);
        let same = match (&self.log, &log) {
            (Some(old), Some(new)) => old.same(new),
            (None, None) => true,
            _ => false,
        };
        if !same {
            *self = SimWatch::default();
            pilot.set_debug_log(log.clone());
        }
        let Some(log) = log else {
            return;
        };
        if self.log.is_none() {
            self.log = Some(log.clone());
            log.event(&format!(
                "app G-Controller {}: il collegamento è il simulatore",
                env!("CARGO_PKG_VERSION")
            ));
        }
        // Gli avvisi prima delle attivazioni: l'avviso di un giro dice perché, e la
        // riga della disattivazione che segue li ripete insieme ai blocchi.
        for (at, text) in &s.notices {
            if self.notice_at.is_none_or(|seen| *at > seen) {
                log.event(&format!("avviso: {text}"));
                self.notice_at = Some(*at);
            }
        }
        let now = Seen::of(s);
        if self.seen.as_ref() != Some(&now) {
            let old = self.seen.replace(now.clone());
            self.log_changes(&log, old.as_ref(), &now, s);
        }
        for c in &s.commands {
            let state = (c.attempts, c.result);
            if self.commands.get(&c.id) != Some(&state) {
                log.event(&format!(
                    "comando al veicolo {:?} {:?}: invii {}, esito {:?}",
                    c.id, c.cmd, c.attempts, c.result
                ));
                self.commands.insert(c.id, state);
            }
        }
        let now = board_changes();
        if self.board_changes.is_some_and(|before| before != now) {
            log.event(&format!(
                "cambio di scheda rilevato dal collegamento (conteggio {now})"
            ));
        }
        self.board_changes = Some(now);
    }

    /// Le grandezze cambiate fra `old` (`None`: la prima volta) e `now`, a parole.
    fn log_changes(&self, log: &DebugLog, old: Option<&Seen>, now: &Seen, s: &PilotStatus) {
        let was = |f: fn(&Seen) -> bool| old.is_none_or(|o| f(o) != f(now));
        if old.is_some_and(|o| o.activation.is_some()) && now.activation.is_none() {
            let recent: Vec<&str> = s
                .notices
                .iter()
                .rev()
                .take(RECENT_NOTICES)
                .map(|(_, t)| t.as_str())
                .collect();
            log.event(&format!(
                "joypad non più attivato: avvisi recenti {recent:?}; mappa cambiata {}; blocchi del volo {:?}; salute del joypad {:?}",
                s.mapping_changed, s.flight_blockers, s.health
            ));
        }
        if old.is_none_or(|o| o.activation != now.activation) {
            log.event(&format!("attivazione del joypad: {:?}", now.activation));
        }
        if old.is_none_or(|o| o.state != now.state) {
            log.event(&format!("stato del supervisore: {:?}", now.state));
        }
        if old.is_none_or(|o| o.health != now.health) {
            log.event(&format!("joypad (salute): {:?}", now.health));
        }
        if old.is_none_or(|o| o.stream_blocked != now.stream_blocked) {
            log.event(&format!(
                "flusso del joypad bloccato: {:?}",
                now.stream_blocked
            ));
        }
        if old.is_none_or(|o| o.neutral_hold != now.neutral_hold) {
            log.event(&format!("levette tenute neutre: {:?}", now.neutral_hold));
        }
        if old.is_none_or(|o| o.fault != now.fault) {
            log.event(&format!("errore interno del pilota: {:?}", now.fault));
        }
        if was(|o| o.mapping_changed) {
            log.event(&format!(
                "mappa del joypad cambiata con la scheda armata: {}",
                now.mapping_changed
            ));
        }
        if old.is_none_or(|o| o.reader_error != now.reader_error) {
            log.event(&format!(
                "errore del lettore del joypad: {:?}",
                now.reader_error
            ));
        }
    }
}
