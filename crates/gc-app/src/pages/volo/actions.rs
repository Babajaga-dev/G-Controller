//! Il riquadro fisso «Azioni di volo» sotto gli strumenti (piano del volo, task 32 e 36):
//! il selettore «Modo», «Arma», «Decolla» con la quota, «Atterra» e «Disarma», con e
//! senza il simulatore; con il simulatore, in cima, la frase che dice che quella parte non
//! arriva a un drone vero e il menu dei guasti finti.
//!
//! Il disegno non manda niente: restituisce le richieste (`Request`), che `Page::ui` passa
//! alla maniglia del pilota (`Intent`) o al finto (`simpanel::apply`). Le stesse richieste
//! valgono con il drone vero e con il simulatore: il finto riceve gli stessi comandi
//! MAVLink.
//!
//! Dall'alto (`DESIGN.md`, «Azioni di volo»; `Joypad_Sicurezza.md`, «Azioni della schermata
//! di volo»): la riga dell'ultimo comando, le due righe del modo della scheda e dei motivi,
//! la riga dei modi e, in fondo, la riga dei comandi: «Arma», la quota, «Decolla» a
//! sinistra, «Atterra» e «Disarma» a destra. La riga dei comandi sta sempre sul fondo del
//! riquadro, che sta sul fondo della finestra: «Atterra» e «Disarma» non si spostano mai
//! quando qualcosa compare o cambia sopra di loro. Le regole dei pulsanti:
//! - un modo è un clic del puntatore (non Spazio o Invio) su uno dei modi del joypad senza
//!   Land, che è «Atterra» (`PilotStatus::screen_modes`) e parte dalla maniglia del pilota
//!   come i modi della fascia e «Atterra» (`Intent::ScreenMode`), anche quello che la scheda
//!   ha già: nessuna conferma, mai un armamento o un disarmo, e annulla «Arma» e «Decolla» in
//!   corso. Il selettore è acceso con il collegamento vivo e dove il gesto del modo del
//!   joypad varrebbe (`PilotStatus::screen_mode_blocker`, controllato anche all'invio); il
//!   modo segnato è quello dell'HEARTBEAT, e il modo chiesto si dice a parole finché la
//!   scheda non lo conferma (`PilotStatus::mode_confirmed`);
//! - «Arma» e «Decolla» si tengono premuti `HOLD_FOR` (`flight::actions::Hold`) e sono
//!   accesi solo se il supervisore del pilota li prende (`PilotStatus::screen_arm_blocker`,
//!   `screen_takeoff_blocker`, gli stessi controlli dell'intento): joypad attivato per il
//!   volo e in comando, il cancello dei controlli prima del volo, la scheda disarmata per
//!   armare, armata e a terra (HEARTBEAT) per decollare;
//! - «Disarma» e «Atterra» sono un clic del puntatore, accesi con il collegamento vivo e la
//!   scheda armata o d'armamento non noto, che vale come armata
//!   (`flight::actions::disarm_offer`, `land_offer`);
//! - ogni pulsante passa dalla guardia del clic (`banner::ClickGuard`): comparso, acceso o
//!   spostato da poco, la pressione non vale e lo si dice a parole;
//! - una tenuta vale solo con il puntatore sul pulsante: uscire annulla, e un giro senza
//!   il riquadro la azzera;
//! - un pulsante spento dice perché, a parole; l'ultimo comando di queste azioni ha il suo
//!   esito (dagli ACK, `CommandRecord`), in un posto solo. Una riga che non ci sta si dice
//!   con meno parole (`fit`), mai tagliata;
//! - con il simulatore, i valori dei parametri che il finto non modella
//!   (`gc_core::sim::not_modelled`) hanno la loro riga nella parte del simulatore;
//! - con un joypad scelto e non attivato per il volo, sopra i motivi c'è la riga
//!   dell'attivazione (richiesta del proprietario, 08/12/2026): «Attiva il joypad per il
//!   volo», o «Passa all'attivazione per il volo» con il joypad attivato per la prova al
//!   banco, e accanto il motivo vero quando è spento, l'effetto da confermare (la domanda
//!   è nella pagina Joypad → Volo, dove il clic porta) o il passaggio fermato. Che cosa
//!   offre e che cosa manda lo decide il pezzo comune con la pagina Joypad
//!   (`joypad::activation`): gli stessi intenti, blocchi e conferme. La riga si aggiunge in
//!   alto: la riga dei comandi, i modi e i motivi restano dove sono, e «Disarma» non si
//!   sposta né si copre.
//!
//! Quando lo spazio non basta (`forms`) cede prima la riga dei modi, che diventa il menu
//! «Modo» nella riga dei comandi, dopo «Decolla», poi la parte del simulatore, poi la riga
//! dell'attivazione, poi l'intero riquadro (`flight::layout::page_with_actions`); la parte
//! del drone vero non cede mai a pezzi.

use std::time::Duration;

use eframe::egui::{
    self, pos2, vec2, Button, CornerRadius, DragValue, PointerButton, Rect, Response, RichText,
    Stroke, StrokeKind, Ui,
};
use gc_core::flight::actions::{
    disarm_offer, land_offer, takeoff_alt, BoardFacts, Hold, HoldStep, LINK_NOT_ALIVE,
    TAKEOFF_ALT_MAX_M, TAKEOFF_ALT_MIN_M,
};
use gc_core::link::CommandRecord;
use gc_core::modes::copter_mode_name;
use gc_core::pilot::{
    CommandId, CommandResult, FlightMode, Intent, Refusal, VehicleCommand, GUIDED_MODE,
    NOT_REPEATED,
};
use gc_core::sim::{DebugLog, NotModelled};

use super::simpanel::{SimAction, SimToggles, LINK_PAUSE, NOTE};
use crate::banner::{ClickGuard, REFUSED};
use crate::fmt;
use crate::pages::joypad::activation::{stop_short, Offer, SWITCH_STOPPED};
use crate::pages::joypad::flight::SWITCH_TO_FLIGHT;
use crate::theme::{Face, Tokens};

pub(crate) const ARM: &str = "Arma";
pub(crate) const DISARM: &str = "Disarma";
pub(crate) const TAKE_OFF: &str = "Decolla";
pub(crate) const LAND: &str = "Atterra";
/// Il menu dei modi nella forma bassa, e il nome del selettore nei motivi.
pub(crate) const MODE: &str = "Modo";
/// La parola del campo della quota, davanti al numero.
pub(crate) const ALT_PREFIX: &str = "Quota ";
/// Il pulsante del menu dei guasti finti.
pub(crate) const FAULTS: &str = "Guasti finti";
/// La parola di un pulsante da tenere premuto, al posto del motivo quando è acceso.
pub(crate) const HOLD_HINT: &str = "tieni premuto 1,5 s";
/// L'inizio della riga dei valori che il finto non modella.
pub(crate) const UNMODELLED: &str = "Il finto non modella";
/// Il selettore senza modi: la mappa dei pulsanti del joypad non ne ha.
pub(crate) const NO_MODES: &str = "nessun modo sui pulsanti del joypad (pagina Joypad)";
/// Il pulsante della riga dell'attivazione con il joypad non attivato.
pub(crate) const QUICK_ACTIVATE: &str = "Attiva il joypad per il volo";
/// Accanto al pulsante con un effetto da confermare: il clic porta alla domanda.
pub(crate) const CONFIRM_THERE: &str = "si conferma nella pagina Joypad";
/// La forma più corta del motivo di un pulsante spento della riga dell'attivazione.
pub(crate) const QUICK_WHY_THERE: &str = "spento: il motivo è nella pagina Joypad → Volo";

/// I margini del riquadro, l'altezza di una riga di pulsanti, lo spazio fra le righe e
/// l'altezza di una riga di testo.
const PAD_X: f32 = 12.0;
const PAD_Y: f32 = 6.0;
pub(crate) const BUTTON_H: f32 = 32.0;
const ROW_GAP: f32 = 4.0;
pub(crate) const LINE_H: f32 = 16.0;
/// Le righe del modo della scheda e dei motivi.
const REASON_LINES: f32 = 2.0;
/// Lo spazio fra due pulsanti della stessa riga.
const ITEM_GAP: f32 = 8.0;
/// L'altezza della riga dell'attivazione, con lo spazio sotto.
const QUICK_H: f32 = BUTTON_H + ROW_GAP;
/// Lo spazio sopra e sotto il filetto fra la parte del simulatore e quella del drone.
const SIM_SEP: f32 = 2.0 * ROW_GAP + 1.0;
/// La dimensione dei testi del riquadro.
const TEXT: f32 = 12.5;
/// L'altezza della riga dei valori che il finto non modella, con lo spazio sotto.
const UNMODELLED_H: f32 = LINE_H + ROW_GAP;
/// L'altezza della barra della tenuta, in fondo al pulsante.
const HOLD_BAR: f32 = 3.0;

/// L'altezza della parte del drone vero nella forma bassa: la riga dell'ultimo comando, le
/// due righe dei motivi e la riga dei comandi con il menu «Modo». Fissa: la cornice non
/// salta quando i motivi cambiano. La riga dei modi aggiunge `BUTTON_H + ROW_GAP` per riga.
pub(crate) const REAL_MIN_H: f32 = 2.0 * PAD_Y + (REASON_LINES + 1.0) * LINE_H + ROW_GAP + BUTTON_H;

/// Le sagome del riquadro, nell'ordine in cui si provano.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Shape {
    /// Con il simulatore: la sua parte e la riga dei modi.
    SimRow,
    /// Con il simulatore: la sua parte e il menu «Modo».
    SimMenu,
    /// Solo la parte del drone, con la riga dei modi (anche con il simulatore, se lo
    /// spazio non basta).
    Row,
    /// Solo la parte del drone, con il menu «Modo».
    Menu,
}

/// Una forma del riquadro: la sagoma e, se c'è, la riga dell'attivazione.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct Form {
    pub(crate) shape: Shape,
    pub(crate) quick: bool,
}

impl Form {
    /// La sagoma senza la riga dell'attivazione.
    pub(crate) const fn plain(shape: Shape) -> Form {
        Form {
            shape,
            quick: false,
        }
    }

    pub(crate) fn sim(self) -> bool {
        matches!(self.shape, Shape::SimRow | Shape::SimMenu)
    }

    fn mode_row(self) -> bool {
        matches!(self.shape, Shape::SimRow | Shape::Row)
    }
}

/// Quello che una pressione del riquadro chiede.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) enum Request {
    Pilot(Intent),
    Sim(SimAction),
    /// Il pulsante della riga dell'attivazione: che cosa fa lo decide la pagina con il
    /// pezzo comune (`joypad::activation`), sullo stato del pilota di questo giro.
    Quick,
}

/// La riga dell'attivazione: che cosa offre il pulsante e, se il passaggio dalla prova al
/// banco si è fermato, il perché.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Quick {
    pub(crate) offer: Offer,
    pub(crate) stopped: Option<String>,
}

/// I fatti del riquadro, letti una volta per quadro (`volo::Status::screen`).
#[derive(Debug, Clone)]
pub(crate) struct Screen {
    /// Perché «Arma» e «Decolla» non passerebbero dal supervisore (`None`: passano).
    pub(crate) arm_blocker: Option<String>,
    pub(crate) takeoff_blocker: Option<String>,
    /// Perché il selettore «Modo» non varrebbe (`None`: vale).
    pub(crate) mode_blocker: Option<String>,
    /// I modi del selettore: quelli dei pulsanti del joypad in uso.
    pub(crate) modes: Vec<FlightMode>,
    /// L'ultimo comando delle azioni di volo, con il suo esito.
    pub(crate) last: Option<CommandRecord>,
    /// L'ultimo cambio di modo confermato dall'HEARTBEAT (`PilotStatus::mode_confirmed`):
    /// da lì non si dice più «chiesto» né «in attesa» (task 36, I3).
    pub(crate) confirmed: Option<CommandId>,
    /// Il joypad è attivato per la prova al banco: le levette arrivano alla scheda, e i
    /// pulsanti che vogliono l'attivazione per il volo lo dicono così, non «non attivato».
    pub(crate) bench: bool,
    /// La riga dell'attivazione: solo con un joypad scelto e non attivato per il volo.
    pub(crate) quick: Option<Quick>,
}

impl Screen {
    /// Senza il pilota (le prove della pagina, il primo quadro): spenti, con il motivo.
    pub(crate) fn unknown(why: &str) -> Screen {
        Screen {
            arm_blocker: Some(why.into()),
            takeoff_blocker: Some(why.into()),
            mode_blocker: Some(why.into()),
            modes: Vec::new(),
            last: None,
            confirmed: None,
            bench: false,
            quick: None,
        }
    }
}

/// Quello che il riquadro tiene fra un quadro e l'altro.
#[derive(Debug, Default)]
pub(crate) struct Memory {
    guard: ClickGuard,
    arm: Hold,
    takeoff: Hold,
    /// Il quadro dell'ultimo disegno (`Context::cumulative_frame_nr`): un giro senza il
    /// riquadro azzera le tenute.
    drawn: Option<u64>,
    pub(crate) toggles: SimToggles,
    /// Il registro di debug del simulatore, se il collegamento è lui (`set_log`), e
    /// l'ultimo stato scritto di ogni pulsante.
    log: Option<DebugLog>,
    buttons: [Option<(bool, Option<String>)>; 5],
}

impl Memory {
    /// Il registro di debug di questo giro (`FakeVehicle::debug_log`): con `None`
    /// (un'altra scheda) niente si scrive e i pulsanti ripartono da capo.
    pub(crate) fn set_log(&mut self, log: Option<DebugLog>) {
        let same = match (&self.log, &log) {
            (Some(old), Some(new)) => old.same(new),
            (None, None) => true,
            _ => false,
        };
        if !same {
            // Un altro registro (o nessuno): i pulsanti si riscrivono da capo.
            self.buttons = Default::default();
            self.log = log;
        }
    }

    /// Scrive i pulsanti che da un disegno all'altro sono cambiati, acceso o spento con
    /// il motivo: Modo, Arma, Decolla, Atterra, Disarma, con i loro motivi di adesso.
    fn log_buttons(&mut self, states: [(&str, bool, Option<&str>); 5]) {
        let Some(log) = &self.log else {
            return;
        };
        for ((name, on, why), last) in states.into_iter().zip(self.buttons.iter_mut()) {
            // Si confronta prima, senza formattare: il testo si compone solo al cambio.
            let unchanged = last
                .as_ref()
                .is_some_and(|(was, text)| *was == on && text.as_deref() == why);
            if unchanged {
                continue;
            }
            let now = match (on, why) {
                (true, Some(note)) => format!("acceso ({note})"),
                (true, None) => "acceso".to_string(),
                (false, Some(why)) => format!("spento: {why}"),
                (false, None) => "spento".to_string(),
            };
            log.event(&format!("pulsante {name}: {now}"));
            *last = Some((on, why.map(str::to_string)));
        }
    }
}

/// Un comando delle azioni di volo, da chiunque sia partito: Arm, disarmo, un modo, il
/// Guided e il decollo.
fn ours(c: &VehicleCommand) -> bool {
    matches!(
        c,
        VehicleCommand::Arm
            | VehicleCommand::Disarm
            | VehicleCommand::Guided
            | VehicleCommand::Takeoff { .. }
            | VehicleCommand::SetMode(_)
    )
}

/// L'ultimo comando delle azioni di volo fra `commands` (dal più vecchio), da chiunque
/// sia partito (il joypad, la fascia, questo riquadro).
pub(crate) fn last_command(commands: &[CommandRecord]) -> Option<CommandRecord> {
    commands.iter().rev().find(|c| ours(&c.cmd)).cloned()
}

/// Il nome di un comando delle azioni di volo.
fn command_words(c: &VehicleCommand) -> String {
    match c {
        VehicleCommand::Arm => ARM.into(),
        VehicleCommand::Disarm => DISARM.into(),
        VehicleCommand::Guided => "Modo Guided".into(),
        VehicleCommand::Takeoff { alt_m, .. } => {
            format!("Decollo a {} m", fmt::num(Some(f64::from(*alt_m)), 1))
        }
        VehicleCommand::SetMode(m) => format!("Modo {}", m.name()),
        VehicleCommand::ForceDisarm => "Spegni i motori".into(),
        VehicleCommand::Aux { function, .. } => format!("Funzione ausiliaria {function}"),
    }
}

/// Il modo che `r` chiede, se è un cambio di modo: il numero e il nome.
fn asked_mode(r: &CommandRecord) -> Option<(u32, &'static str)> {
    match r.cmd {
        VehicleCommand::SetMode(m) => Some((m.number(), m.name())),
        VehicleCommand::Guided => Some((GUIDED_MODE, "Guided")),
        _ => None,
    }
}

/// Il modo della scheda a parole, dall'HEARTBEAT fresco: «Scheda in Loiter», «Scheda in
/// modo 30» per un numero senza nome, «Modo della scheda: —» senza HEARTBEAT fresco. Se
/// l'ultimo comando delle azioni è un cambio di modo che la scheda non ha ancora né
/// confermato con l'HEARTBEAT né rifiutato, il modo chiesto segue («, chiesto AltHold»):
/// il selettore segna solo il modo vero, mai quello chiesto. Con meno parole (`short`):
/// «In Loiter», «Modo —».
pub(crate) fn mode_words(
    board: &BoardFacts,
    last: Option<&CommandRecord>,
    confirmed: Option<CommandId>,
    short: bool,
) -> String {
    let now = match (board.mode(), short) {
        (Some(n), false) => match copter_mode_name(n) {
            Some(name) => format!("Scheda in {name}"),
            None => format!("Scheda in modo {n}"),
        },
        (Some(n), true) => match copter_mode_name(n) {
            Some(name) => format!("In {name}"),
            None => format!("In modo {n}"),
        },
        (None, false) => "Modo della scheda: —".to_string(),
        (None, true) => "Modo —".to_string(),
    };
    let asked = last
        .filter(|r| matches!(r.result, None | Some(CommandResult::Accepted)))
        .filter(|r| Some(r.id) != confirmed)
        .and_then(asked_mode)
        .filter(|(n, _)| board.mode() != Some(*n));
    match asked {
        Some((_, name)) => format!("{now}, chiesto {name}"),
        None => now,
    }
}

/// La riga dell'ultimo comando, dalla più lunga alla più corta (`fit` sceglie la prima che
/// ci sta): il comando e il suo esito dagli ACK. Un modo accettato resta «in attesa
/// dell'HEARTBEAT» finché il modo dell'HEARTBEAT fresco non lo dice. Il motivo di un
/// rifiuto lo dice la scheda solo nei suoi messaggi (`AP_Arming::check_failed` per l'Arm,
/// «PreArm:»/«Arm:»; `Copter::mode_change_failed` per i modi, «Mode change to … failed»);
/// il disarmo in volo è rifiutato senza messaggio (`AP_Arming_Copter::disarm`, il disarmo
/// da GCS solo con `land_complete`). Un decollo rifiutato con l'HEARTBEAT che dice in volo
/// lo dice: la risposta può essere quella di un invio ripetuto, dopo un primo accettato e
/// perso. Le forme corte lasciano il nome del `MAV_RESULT` (resta nei messaggi), poi
/// «Ultimo comando» diventa «Ultimo».
pub(crate) fn outcome_lines(
    r: &CommandRecord,
    board: &BoardFacts,
    confirmed: Option<CommandId>,
) -> Vec<String> {
    let waiting =
        Some(r.id) != confirmed && asked_mode(r).is_some_and(|(n, _)| board.mode() != Some(n));
    let rejected = |name: &str| {
        let what = if name.is_empty() {
            "rifiutato".to_string()
        } else {
            format!("rifiutato ({name})")
        };
        match r.cmd {
            // La scheda che si crede in volo (al banco: ESC staccati o senza eliche, nessuna
            // spinta) rifiuta il disarmo normale; «Spegni i motori» è il disarmo forzato.
            VehicleCommand::Disarm => {
                format!("{what}, in volo non disarma: a terra usa «Spegni i motori»")
            }
            VehicleCommand::Takeoff { .. } if board.on_ground() == Some(false) => {
                format!("{what}; la scheda risulta in volo")
            }
            VehicleCommand::Takeoff { .. } => what,
            _ => format!("{what}, motivo nei messaggi"),
        }
    };
    // Un decollo chiuso senza la risposta, con l'HEARTBEAT in volo: il primo invio può
    // essere arrivato.
    let unanswered = |what: &str| match r.cmd {
        VehicleCommand::Takeoff { .. } if board.on_ground() == Some(false) => {
            format!("{what}; la scheda risulta in volo")
        }
        _ => what.to_string(),
    };
    let how = |named: bool| match r.result {
        None => "in corso".to_string(),
        Some(CommandResult::Accepted) if waiting => "accettato, in attesa dell'HEARTBEAT".into(),
        Some(CommandResult::Accepted) => "accettato".into(),
        Some(CommandResult::Rejected(m)) if named => {
            let name = format!("{m:?}");
            rejected(name.strip_prefix("MAV_RESULT_").unwrap_or(&name))
        }
        Some(CommandResult::Rejected(_)) => rejected(""),
        Some(CommandResult::NoAck) => unanswered("nessuna risposta dalla scheda"),
        Some(CommandResult::NotRepeated) if named => unanswered(NOT_REPEATED),
        Some(CommandResult::NotRepeated) => unanswered("non ripetuto fuori da Guided"),
        Some(CommandResult::Superseded) => "sostituito da un comando più nuovo".into(),
        Some(CommandResult::NotSent) => "non mandato: collegamento non vivo".into(),
        Some(CommandResult::Refused(
            why @ (Refusal::TakeoffAfter(_)
            | Refusal::TakeoffWithoutGuided
            | Refusal::TakeoffNotInGuided),
        )) if named => why.reason().into(),
        Some(CommandResult::Refused(
            Refusal::TakeoffAfter(_) | Refusal::TakeoffWithoutGuided | Refusal::TakeoffNotInGuided,
        )) => "annullato, non partito".into(),
        Some(CommandResult::Refused(_)) => "non mandato da G-Controller (pagina Joypad)".into(),
    };
    let what = command_words(&r.cmd);
    vec![
        format!("Ultimo comando: {what}: {}", how(true)),
        format!("Ultimo comando: {what}: {}", how(false)),
        format!("Ultimo: {what}: {}", how(false)),
    ]
}

/// Perché il selettore «Modo» è spento, a parole; `None` se è acceso: il collegamento
/// vivo, il controllo del gesto del modo del joypad (`Screen::mode_blocker`) e almeno un
/// modo sui pulsanti del joypad.
pub(crate) fn mode_off<'a>(board: &BoardFacts, screen: &'a Screen) -> Option<&'a str> {
    if !board.link_up {
        Some(LINK_NOT_ALIVE)
    } else if let Some(why) = screen.mode_blocker.as_deref() {
        Some(why)
    } else if screen.modes.is_empty() {
        Some(NO_MODES)
    } else {
        None
    }
}

/// Il modo della scheda (`mode_words`) e i motivi dei pulsanti in due righe, dalla forma
/// più lunga alla più corta (`fit`): per «Arma» e «Decolla» il motivo o, accesi,
/// `HOLD_HINT` (per «Decolla» con la quota `alt_m` a cui sale); per il selettore, «Atterra»
/// e «Disarma» il motivo quando sono spenti, e per gli ultimi due la parola quando sono
/// accesi con l'armamento non noto. Pulsanti con le stesse parole e tutti accesi o tutti
/// spenti stanno insieme («Modo, Arma e Decolla: …»): un acceso non finisce mai fra i
/// motivi di uno spento. Le forme corte dicono i motivi lunghi con meno parole
/// (`short_reason`, poi `tiny_reason` e il modo della scheda con meno parole), e non danno
/// mai a un acceso le parole di uno spento. Con la riga dell'attivazione da mostrare
/// (`Screen::quick`) e la forma senza la riga (`row` falso: non c'è posto), il motivo
/// «joypad non attivato per il volo» dice in ogni forma dove si attiva (`NOT_FLYING_THERE`,
/// `BENCH_THERE`).
pub(crate) fn reasons(board: &BoardFacts, screen: &Screen, alt_m: f32, row: bool) -> Vec<String> {
    let there = screen.quick.is_some() && !row;
    let alt = fmt::num(Some(f64::from(alt_m)), 1);
    let takeoff_on = format!("{HOLD_HINT}: sale a {alt} m");
    let takeoff_tiny = format!("{HOLD_TINY}, sale a {alt} m");
    // Il motivo o la parola, e se il pulsante è acceso.
    let word = |o: Result<Option<&'static str>, &'static str>| match o {
        Ok(note) => (note, true),
        Err(why) => (Some(why), false),
    };
    let mode = mode_off(board, screen);
    [0, 1, 2]
        .into_iter()
        .map(|level| {
            let (arm_on, takeoff_on) = if level < 2 {
                (HOLD_HINT, takeoff_on.as_str())
            } else {
                (HOLD_TINY, takeoff_tiny.as_str())
            };
            let arm = screen.arm_blocker.as_deref().unwrap_or(arm_on);
            let takeoff = screen.takeoff_blocker.as_deref().unwrap_or(takeoff_on);
            let entries: [(&str, (Option<&str>, bool)); 5] = [
                (MODE, (mode, mode.is_none())),
                (ARM, (Some(arm), screen.arm_blocker.is_none())),
                (TAKE_OFF, (Some(takeoff), screen.takeoff_blocker.is_none())),
                (LAND, word(land_offer(board))),
                (DISARM, word(disarm_offer(board))),
            ];
            let head = mode_words(board, screen.last.as_ref(), screen.confirmed, level == 2);
            let not_flying = gc_core::pilot::safety::SCREEN_NOT_FLYING;
            let mut groups: Vec<(Vec<&str>, &str, bool)> = Vec::new();
            for (name, (why, on)) in entries {
                let Some(why) = why else { continue };
                let why = match level {
                    _ if screen.bench && why == not_flying => {
                        let forms = if there { BENCH_THERE } else { BENCH_NOT_FLYING };
                        forms.get(level).copied().unwrap_or(why)
                    }
                    _ if there && why == not_flying => {
                        NOT_FLYING_THERE.get(level).copied().unwrap_or(why)
                    }
                    0 => why,
                    1 => short_reason(why),
                    _ => tiny_reason(short_reason(why)),
                };
                match groups.iter_mut().find(|(_, w, o)| *w == why && *o == on) {
                    Some((names, _, _)) => names.push(name),
                    None => groups.push((vec![name], why, on)),
                }
            }
            std::iter::once(head.clone())
                .chain(
                    groups
                        .into_iter()
                        .map(|(names, why, _)| format!("{}: {why}", join_names(&names))),
                )
                .collect::<Vec<_>>()
                .join(" · ")
        })
        .collect()
}

/// «Joypad non attivato per il volo» con il joypad attivato per la prova al banco, nelle tre
/// forme di `reasons`: le levette arrivano alla scheda, ma «Modo», «Arma» e «Decolla»
/// vogliono l'attivazione per il volo, e si dice dove si fa.
pub(crate) const BENCH_NOT_FLYING: [&str; 3] = [
    "attivato per la prova al banco, serve quella per il volo (Joypad e modi → Volo)",
    "attivato al banco, serve quella per il volo",
    "attivato al banco",
];

/// «Joypad non attivato per il volo» con la riga dell'attivazione che non ci sta, nelle tre
/// forme di `reasons`: il motivo dice dove si attiva (I-2 della ri-revisione).
pub(crate) const NOT_FLYING_THERE: [&str; 3] = [
    "joypad non attivato per il volo (Joypad e modi → Volo)",
    "non attivato (Joypad e modi → Volo)",
    "non attivato (Joypad → Volo)",
];

/// Come `BENCH_NOT_FLYING`, con la riga dell'attivazione che non ci sta: ogni forma dice
/// dove si attiva per il volo.
pub(crate) const BENCH_THERE: [&str; 3] = [
    "attivato per la prova al banco, serve quella per il volo (Joypad e modi → Volo)",
    "attivato al banco, serve il volo (Joypad e modi → Volo)",
    "attivato al banco (Joypad → Volo)",
];

/// Un motivo lungo con meno parole, per la forma corta di `reasons`; gli altri restano.
fn short_reason(why: &str) -> &str {
    use gc_core::flight::actions::{ARMED_UNKNOWN_AS_ARMED, GROUND_FAILSAFE, NOTHING_TO_LAND};
    use gc_core::pilot::runtime::{PILOT_STARTING, PILOT_STOPPED, SCREEN_OVERRIDES_CLEARED};
    use gc_core::pilot::safety::{
        SCREEN_ARM_BLOCKED, SCREEN_ARM_PENDING, SCREEN_RESUME_FIRST, SCREEN_TAKEOFF_PENDING,
    };
    match why {
        w if w == SCREEN_ARM_BLOCKED => "controlli non superati",
        w if w == SCREEN_ARM_PENDING => "Arm in attesa",
        w if w == SCREEN_RESUME_FIRST => "riprendi dal joypad",
        w if w == SCREEN_TAKEOFF_PENDING => "decollo già chiesto",
        w if w == SCREEN_OVERRIDES_CLEARED => "levette scartate dalla scheda",
        w if w == NOTHING_TO_LAND => "disarmato",
        w if w == ARMED_UNKNOWN_AS_ARMED => "armamento ignoto, vale armato",
        w if w == GROUND_FAILSAFE => "failsafe attivo",
        w if w == PILOT_STARTING => "pilota in avvio",
        w if w == PILOT_STOPPED => "pilota fermo",
        w if w == NO_MODES => "nessun modo sui pulsanti",
        w => w,
    }
}

/// La tenuta con meno parole, per la forma più corta di `reasons`.
const HOLD_TINY: &str = "tieni 1,5 s";

/// Un motivo già corto (`short_reason`) con ancora meno parole, per la forma più corta di
/// `reasons`; gli altri restano.
fn tiny_reason(why: &str) -> &str {
    use gc_core::pilot::safety::SCREEN_NOT_FLYING;
    match why {
        w if w == SCREEN_NOT_FLYING => "joypad non attivato",
        "armamento ignoto, vale armato" => "ignoto, vale armato",
        "levette scartate dalla scheda" => "levette scartate",
        "nessun modo sui pulsanti" => "nessun modo",
        w => w,
    }
}

/// Il primo dei `candidates` (dal più lungo) che sta in `lines` righe larghe `width` nel
/// carattere `font`; l'ultimo se nessuno ci sta (le prove vogliono che ci stia sempre).
fn fit(ui: &Ui, candidates: Vec<String>, font: egui::FontId, width: f32, lines: usize) -> String {
    let n = candidates.len();
    for (i, c) in candidates.into_iter().enumerate() {
        let rows = ui
            .painter()
            .layout(c.clone(), font.clone(), egui::Color32::WHITE, width)
            .rows
            .len();
        if rows <= lines || i + 1 == n {
            return c;
        }
    }
    String::new()
}

/// «Arma», «Arma e Decolla», «Arma, Decolla e Atterra».
fn join_names(names: &[&str]) -> String {
    match names {
        [] => String::new(),
        [one] => (*one).to_string(),
        [rest @ .., last] => format!("{} e {last}", rest.join(", ")),
    }
}

/// Le forme del riquadro con le loro altezze, nell'ordine in cui si provano, per una
/// colonna larga `width` e i modi `modes` del selettore: con il simulatore prima quelle
/// con la sua parte (con la riga dei modi, poi con il menu), poi quelle del solo drone;
/// senza modi solo quelle con il menu, spento. Con valori che il finto non modella
/// la parte del simulatore ha sempre la riga in più: ci sia o no qualcosa da scrivere,
/// il riquadro non cambia altezza quando i parametri arrivano. Con la riga
/// dell'attivazione (`quick`) ogni forma la prova prima con la riga (alta `QUICK_H` in
/// più) e poi senza, e la parte del simulatore viene prima della riga: con il simulatore le
/// sue forme con la riga, poi le sue senza, poi quelle del solo drone con la riga, per
/// ultima la più bassa senza. La riga cede prima della parte del simulatore e prima
/// dell'intero riquadro (m2-6 della ri-revisione).
pub(crate) fn forms(
    ui: &Ui,
    width: f32,
    simulated: bool,
    modes: &[FlightMode],
    quick: bool,
) -> Vec<(Form, f32)> {
    let inner = width - 2.0 * PAD_X;
    let rows = mode_rows(ui, modes, inner).len() as f32;
    let row = REAL_MIN_H + rows * (BUTTON_H + ROW_GAP);
    let sim = compact_height(ui, inner) + UNMODELLED_H + SIM_SEP;
    let mut shapes = Vec::new();
    if simulated {
        if rows > 0.0 {
            shapes.push((Shape::SimRow, row + sim));
        }
        shapes.push((Shape::SimMenu, REAL_MIN_H + sim));
    }
    if rows > 0.0 {
        shapes.push((Shape::Row, row));
    }
    shapes.push((Shape::Menu, REAL_MIN_H));
    if !quick {
        return shapes
            .into_iter()
            .map(|(shape, h)| (Form::plain(shape), h))
            .collect();
    }
    let with = |(shape, h): (Shape, f32)| (Form { shape, quick: true }, h + QUICK_H);
    let (sims, drone): (Vec<_>, Vec<_>) = shapes
        .into_iter()
        .partition(|(shape, _)| Form::plain(*shape).sim());
    let mut out: Vec<(Form, f32)> = sims.iter().copied().map(with).collect();
    out.extend(sims.into_iter().map(|(shape, h)| (Form::plain(shape), h)));
    out.extend(drone.into_iter().map(with));
    out.push((Form::plain(Shape::Menu), REAL_MIN_H));
    out
}

/// Il testo del pulsante della riga dell'attivazione.
pub(crate) fn quick_label(offer: &Offer) -> &'static str {
    match offer {
        Offer::Activate { .. } => QUICK_ACTIVATE,
        Offer::Switch { .. } => SWITCH_TO_FLIGHT,
    }
}

/// Il pulsante della riga dell'attivazione è acceso: senza un blocco del runtime.
pub(crate) fn quick_on(offer: &Offer) -> bool {
    match offer {
        Offer::Activate { blocker, .. } | Offer::Switch { blocker } => blocker.is_none(),
    }
}

/// Le parole accanto al pulsante della riga dell'attivazione, dalla forma più lunga alla
/// più corta (`fit`): il passaggio fermato, il motivo vero del pulsante spento o l'effetto
/// da confermare con dove si conferma; vuote con il pulsante acceso e niente da dire.
pub(crate) fn quick_lines(q: &Quick) -> Vec<String> {
    if let Some(why) = &q.stopped {
        let mut out = vec![format!("{SWITCH_STOPPED}: {why}")];
        if let Some(short) = stop_short(why) {
            out.push(format!("{SWITCH_STOPPED}: {short}"));
        }
        out.push(SWITCH_STOPPED.to_string());
        return out;
    }
    match &q.offer {
        Offer::Activate {
            blocker: Some(why), ..
        }
        | Offer::Switch { blocker: Some(why) } => vec![why.clone(), QUICK_WHY_THERE.to_string()],
        Offer::Activate {
            effect: Some(e), ..
        } => vec![
            format!("{}: {CONFIRM_THERE}", e.text()),
            format!("Scheda armata o di stato ignoto: {CONFIRM_THERE}"),
            format!("Effetto da confermare: {CONFIRM_THERE}"),
        ],
        _ => Vec::new(),
    }
}

/// Il pulsante e le parole della riga dell'attivazione nella riga `at`.
fn quick_row(ui: &mut Ui, t: &Tokens, at: Rect, q: &Quick, mem: &mut Memory) -> bool {
    let label = quick_label(&q.offer);
    let on = quick_on(&q.offer);
    let w = button_width(ui, label);
    let place = Rect::from_min_size(at.min, vec2(w, BUTTON_H));
    let r = button(ui, place, label, on, false);
    let pressed = mem.guard.take(
        ui,
        QUICK_KEY,
        r.rect,
        on,
        r.clicked_by(PointerButton::Primary),
    );
    let lines = quick_lines(q);
    if !lines.is_empty() {
        let words = Rect::from_min_max(
            pos2(place.right() + ITEM_GAP, at.top()),
            pos2(at.right(), at.top() + REASON_LINES * LINE_H),
        );
        let said = fit(
            ui,
            lines,
            Face::Body.font(TEXT),
            words.width(),
            REASON_LINES as usize,
        );
        text_in(ui, t, words, &said, false);
    }
    pressed
}

/// La chiave della guardia del pulsante della riga dell'attivazione.
const QUICK_KEY: &str = "attivazione-per-il-volo";

/// La riga dei valori che il finto non modella, dalla più lunga alla più corta (`fit`):
/// ogni valore con quello con cui il finto si comporta, poi i soli nomi, poi il loro
/// numero. Vuota senza valori.
pub(crate) fn unmodelled_lines(list: &[NotModelled]) -> Vec<String> {
    if list.is_empty() {
        return Vec::new();
    }
    let value = |v: f32| {
        let v = f64::from(v);
        fmt::num(Some(v), if v.fract() == 0.0 { 0 } else { 2 })
    };
    let full = list
        .iter()
        .map(|n| format!("{} = {} (come con {})", n.name, value(n.value), n.acts_as))
        .collect::<Vec<_>>()
        .join(" · ");
    let names = list.iter().map(|n| n.name).collect::<Vec<_>>().join(", ");
    let count = match list.len() {
        1 => "1 valore dei parametri".to_string(),
        n => format!("{n} valori dei parametri"),
    };
    vec![
        format!("{UNMODELLED}: {full}"),
        format!("{UNMODELLED}: {names}"),
        format!("{UNMODELLED} {count}"),
    ]
}

/// La larghezza di un pulsante con il testo `text` nel carattere dei pulsanti.
fn button_width(ui: &Ui, text: &str) -> f32 {
    let w = ui
        .painter()
        .layout_no_wrap(
            text.to_string(),
            Face::Semibold.font(13.0),
            egui::Color32::WHITE,
        )
        .size()
        .x;
    w + 2.0 * ui.spacing().button_padding.x
}

/// Le righe di elementi larghi `widths`, a capo fra un elemento e l'altro, in una
/// larghezza `inner`: per ognuno l'indice e la distanza dal bordo sinistro.
fn wrap_rows(widths: &[f32], inner: f32) -> Vec<Vec<(usize, f32)>> {
    let mut rows: Vec<Vec<(usize, f32)>> = Vec::new();
    let mut x = 0.0;
    for (i, &w) in widths.iter().enumerate() {
        match rows.last_mut() {
            Some(row) if x + ITEM_GAP + w <= inner => {
                row.push((i, x + ITEM_GAP));
                x += ITEM_GAP + w;
            }
            _ => {
                rows.push(vec![(i, 0.0)]);
                x = w;
            }
        }
    }
    rows
}

/// Le righe dei pulsanti dei modi `modes` nella larghezza `inner`.
fn mode_rows(ui: &Ui, modes: &[FlightMode], inner: f32) -> Vec<Vec<(usize, f32)>> {
    let widths: Vec<f32> = modes.iter().map(|m| button_width(ui, m.name())).collect();
    wrap_rows(&widths, inner)
}

/// La frase e il menu sulla stessa riga se ci stanno, altrimenti la frase sopra.
fn compact_one_row(ui: &Ui, inner: f32) -> bool {
    note_width(ui) + ITEM_GAP + button_width(ui, &faults_label(9)) <= inner
}

fn compact_height(ui: &Ui, inner: f32) -> f32 {
    if compact_one_row(ui, inner) {
        BUTTON_H
    } else {
        LINE_H + ROW_GAP + BUTTON_H
    }
}

fn note_width(ui: &Ui) -> f32 {
    ui.painter()
        .layout_no_wrap(
            NOTE.to_string(),
            Face::Body.font(TEXT),
            egui::Color32::WHITE,
        )
        .size()
        .x
}

/// Il testo del menu dei guasti: quanti sono accesi.
pub(crate) fn faults_label(on: usize) -> String {
    match on {
        0 => format!("{FAULTS}: nessuno"),
        1 => format!("{FAULTS}: 1 acceso"),
        n => format!("{FAULTS}: {n} accesi"),
    }
}

/// I fatti di un disegno del riquadro.
pub(crate) struct View<'a> {
    pub(crate) board: BoardFacts,
    pub(crate) screen: &'a Screen,
    /// L'ora dei giri dell'interfaccia (`InputState::time`), per la tenuta.
    pub(crate) now: Duration,
    /// Con il simulatore, i valori dei parametri letti dal finto che il finto non modella
    /// (`gc_core::sim::not_modelled`); vuoto senza il simulatore.
    pub(crate) unmodelled: &'a [NotModelled],
}

/// Dove stanno le parti della riga dei comandi: «Arma», la quota, «Decolla» e il menu «Modo»
/// (solo nelle forme con il menu, dopo «Decolla»: comparendo non sposta niente) da
/// sinistra, «Atterra» e «Disarma» da destra.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Slots {
    pub(crate) menu: Option<Rect>,
    pub(crate) arm: Rect,
    pub(crate) alt: Rect,
    pub(crate) takeoff: Rect,
    pub(crate) land: Rect,
    pub(crate) disarm: Rect,
}

/// La riga dei comandi del riquadro `rect`: sul fondo, dentro i margini.
pub(crate) fn command_row(rect: Rect) -> Rect {
    Rect::from_min_max(
        pos2(rect.left() + PAD_X, rect.bottom() - PAD_Y - BUTTON_H),
        pos2(rect.right() - PAD_X, rect.bottom() - PAD_Y),
    )
}

/// I posti della riga dei comandi `row`, con il menu se `menu`.
pub(crate) fn slots(ui: &Ui, row: Rect, menu: bool) -> Slots {
    let mut x = row.left();
    let mut next = |w: f32| {
        let r = Rect::from_min_size(pos2(x, row.top()), vec2(w, BUTTON_H));
        x += w + ITEM_GAP;
        r
    };
    let arm = next(button_width(ui, ARM));
    let alt = next(alt_field_width(ui));
    let takeoff = next(button_width(ui, TAKE_OFF));
    let menu = menu.then(|| next(button_width(ui, MODE)));
    let disarm_w = button_width(ui, DISARM);
    let disarm = Rect::from_min_size(
        pos2(row.right() - disarm_w, row.top()),
        vec2(disarm_w, BUTTON_H),
    );
    let land_w = button_width(ui, LAND);
    let land = Rect::from_min_size(
        pos2(disarm.left() - ITEM_GAP - land_w, row.top()),
        vec2(land_w, BUTTON_H),
    );
    Slots {
        menu,
        arm,
        alt,
        takeoff,
        land,
        disarm,
    }
}

/// La chiave della guardia del clic del modo `m` (riga o menu).
fn mode_key(m: FlightMode) -> String {
    format!("{MODE} {}", m.name())
}

/// Disegna il riquadro nella forma `form` nel rettangolo `rect` e restituisce le richieste
/// di questo quadro. `alt` è la quota del decollo delle preferenze: il campo la cambia.
pub(crate) fn draw_actions(
    ui: &mut Ui,
    t: &Tokens,
    rect: Rect,
    form: Form,
    v: &View,
    mem: &mut Memory,
    alt: &mut f32,
) -> Vec<Request> {
    let mut out = Vec::new();
    ui.painter().rect(
        rect,
        CornerRadius::same(6),
        t.panel,
        Stroke::new(1.0, t.line),
        StrokeKind::Inside,
    );
    let inner = Rect::from_min_max(rect.min + vec2(PAD_X, PAD_Y), rect.max - vec2(PAD_X, PAD_Y));
    // Un giro senza il riquadro (finestra bassa, fascia del joypad, un'altra pagina): le
    // tenute ripartono da capo, e un pulsante ancora giù al ritorno non vale.
    let frame = ui.ctx().cumulative_frame_nr();
    if mem.drawn.is_some_and(|f| f.saturating_add(1) < frame) {
        mem.arm = Hold::default();
        mem.takeoff = Hold::default();
    }
    mem.drawn = Some(frame);
    mem.guard.begin(ui);
    let pressed_now = ui.input(|i| i.pointer.any_pressed());
    let arm_on = v.screen.arm_blocker.is_none();
    let takeoff_on = v.screen.takeoff_blocker.is_none() && takeoff_alt(*alt).is_some();
    let disarm_on = disarm_offer(&v.board).is_ok();
    let land_on = land_offer(&v.board).is_ok();
    let mode_on = mode_off(&v.board, v.screen).is_none();
    let board_mode = v.board.mode();
    mem.log_buttons([
        (MODE, mode_on, mode_off(&v.board, v.screen)),
        (ARM, arm_on, v.screen.arm_blocker.as_deref()),
        (TAKE_OFF, takeoff_on, v.screen.takeoff_blocker.as_deref()),
        (LAND, land_on, land_offer(&v.board).err()),
        (DISARM, disarm_on, disarm_offer(&v.board).err()),
    ]);
    // La riga dei comandi sul fondo, sopra di lei i modi, sopra ancora i testi.
    let row = command_row(rect);
    let s = slots(ui, row, !form.mode_row());
    let mut held = false;
    // «Arma» e «Decolla»: la tenuta.
    for (key, at, on, intent) in [
        (ARM, s.arm, arm_on, Intent::Arm),
        (
            TAKE_OFF,
            s.takeoff,
            takeoff_on,
            Intent::GuidedTakeoff {
                alt_dm: (*alt * 10.0).round() as u16,
            },
        ),
    ] {
        let r = button(ui, at, key, on, true);
        // Premuto e con il puntatore sopra: uscire dal pulsante annulla la tenuta.
        let pressed = r.is_pointer_button_down_on() && r.contains_pointer();
        let began = mem.guard.take(ui, key, r.rect, on, pressed && pressed_now);
        let hold = if key == ARM {
            &mut mem.arm
        } else {
            &mut mem.takeoff
        };
        match hold.step(v.now, pressed, on, began) {
            HoldStep::Fire => out.push(Request::Pilot(intent)),
            HoldStep::Progress(p) => {
                held = true;
                let bar = Rect::from_min_size(
                    pos2(r.rect.left() + 1.0, r.rect.bottom() - HOLD_BAR - 1.0),
                    vec2((r.rect.width() - 2.0) * p.clamp(0.0, 1.0), HOLD_BAR),
                );
                ui.painter().rect_filled(bar, CornerRadius::same(1), t.acc);
            }
            HoldStep::Idle => {}
        }
    }
    // «Atterra» e «Disarma»: un clic del puntatore, con la guardia; Spazio o Invio sul
    // pulsante che ha il fuoco non valgono.
    for (key, at, on, intent) in [
        (LAND, s.land, land_on, Intent::SetMode(FlightMode::Land)),
        (DISARM, s.disarm, disarm_on, Intent::Disarm),
    ] {
        let r = button(ui, at, key, on, false);
        if mem
            .guard
            .take(ui, key, r.rect, on, r.clicked_by(PointerButton::Primary))
        {
            out.push(Request::Pilot(intent));
        }
    }
    alt_field(ui, s.alt, alt);
    if held {
        ui.ctx().request_repaint();
    }
    // Il selettore: ogni clic manda il suo modo, anche quello che la scheda ha già (un
    // comando diretto annulla «Arma» e «Decolla» in corso, come il gesto del joypad; la
    // scheda risponde subito accettato, `Copter::set_mode`).
    let modes = &v.screen.modes;
    let mut text_bottom = row.top() - ROW_GAP;
    if form.mode_row() {
        let rows = mode_rows(ui, modes, inner.width());
        let top = row.top() - rows.len() as f32 * (BUTTON_H + ROW_GAP);
        for (k, line) in rows.into_iter().enumerate() {
            let y = top + k as f32 * (BUTTON_H + ROW_GAP);
            for (i, x) in line {
                let Some(&m) = modes.get(i) else { continue };
                let at = Rect::from_min_size(
                    pos2(inner.left() + x, y),
                    vec2(button_width(ui, m.name()), BUTTON_H),
                );
                let r = mode_button(ui, at, m, board_mode, mode_on);
                let clicked = r.clicked_by(PointerButton::Primary);
                if mem.guard.take(ui, &mode_key(m), r.rect, mode_on, clicked) {
                    out.push(Request::Pilot(Intent::ScreenMode(m)));
                }
            }
        }
        text_bottom = top - ROW_GAP;
    } else if let Some(at) = s.menu {
        let mut child = ui.new_child(egui::UiBuilder::new().max_rect(at));
        let guard = &mut mem.guard;
        child.add_enabled_ui(mode_on, |ui| {
            ui.menu_button(RichText::new(MODE).font(Face::Semibold.font(13.0)), |ui| {
                for &m in modes {
                    let r = mode_item(ui, m, board_mode);
                    let clicked = r.clicked_by(PointerButton::Primary);
                    if guard.take(ui, &mode_key(m), r.rect, mode_on, clicked) {
                        out.push(Request::Pilot(Intent::ScreenMode(m)));
                        ui.close();
                    }
                }
            });
        });
    }
    // Il modo della scheda e i motivi, sopra di loro l'ultimo comando (o il clic non preso).
    let words = Rect::from_min_max(
        pos2(inner.left(), text_bottom - REASON_LINES * LINE_H),
        pos2(inner.right(), text_bottom),
    );
    let said = fit(
        ui,
        reasons(&v.board, v.screen, *alt, form.quick),
        Face::Body.font(TEXT),
        words.width(),
        REASON_LINES as usize,
    );
    text_in(ui, t, words, &said, false);
    // La riga dell'attivazione, sopra i motivi: niente sotto di lei si sposta.
    let mut top = words.top();
    if let Some(q) = v.screen.quick.as_ref().filter(|_| form.quick) {
        let at = Rect::from_min_max(
            pos2(inner.left(), top - QUICK_H),
            pos2(inner.right(), top - ROW_GAP),
        );
        if quick_row(ui, t, at, q, mem) {
            out.push(Request::Quick);
        }
        top = at.top();
    }
    let refused = [ARM, DISARM, TAKE_OFF, LAND, QUICK_KEY]
        .iter()
        .any(|k| mem.guard.says_refused(ui, k))
        || modes
            .iter()
            .any(|m| mem.guard.says_refused(ui, &mode_key(*m)));
    let last = if refused {
        Some(REFUSED.to_string())
    } else {
        v.screen.last.as_ref().map(|r| {
            fit(
                ui,
                outcome_lines(r, &v.board, v.screen.confirmed),
                Face::Body.font(TEXT),
                inner.width(),
                1,
            )
        })
    };
    let line = Rect::from_min_size(
        pos2(inner.left(), top - LINE_H),
        vec2(inner.width(), LINE_H),
    );
    if let Some(last) = last {
        text_in(ui, t, line, &last, refused);
    }
    if form.sim() {
        let y = line.top() - ROW_GAP;
        ui.painter()
            .hline(inner.x_range(), y, Stroke::new(1.0, t.line));
        let part = Rect::from_min_max(inner.min, pos2(inner.right(), y - ROW_GAP));
        let unmodelled = unmodelled_lines(v.unmodelled);
        // Il posto della riga c'è sempre, anche vuoto: gli altri comandi non si spostano
        // quando i parametri arrivano.
        let at = Rect::from_min_max(pos2(part.left(), part.bottom() - LINE_H), part.max);
        if !unmodelled.is_empty() {
            let said = fit(ui, unmodelled, Face::Body.font(TEXT), at.width(), 1);
            text_in(ui, t, at, &said, false);
        }
        let part = Rect::from_min_max(part.min, pos2(part.right(), at.top() - ROW_GAP));
        out.extend(
            sim_part(ui, t, part, &mut mem.toggles)
                .into_iter()
                .map(Request::Sim),
        );
    }
    out
}

/// Un pulsante del riquadro, acceso o spento, nel posto `at`. Uno da tenere (`hold`)
/// sente anche il trascinamento: con il solo clic egui lascia il pulsante dopo 0,8 s di
/// pressione, e la tenuta di 1,5 s non arriverebbe mai.
fn button(ui: &mut Ui, at: Rect, label: &str, on: bool, hold: bool) -> Response {
    let b = Button::new(RichText::new(label).font(Face::Semibold.font(13.0)))
        .min_size(vec2(at.width(), BUTTON_H));
    let b = if hold {
        b.sense(egui::Sense::click_and_drag())
    } else {
        b
    };
    ui.put(at, |ui: &mut Ui| ui.add_enabled(on, b))
}

/// Un pulsante della riga dei modi nel posto `at`: segnato (`selected` di egui) solo il
/// modo dell'HEARTBEAT fresco `board_mode`, mai quello chiesto; a parole lo dice
/// `mode_words`.
fn mode_button(
    ui: &mut Ui,
    at: Rect,
    m: FlightMode,
    board_mode: Option<u32>,
    on: bool,
) -> Response {
    let b = Button::new(RichText::new(m.name()).font(Face::Semibold.font(13.0)))
        .selected(board_mode == Some(m.number()))
        .min_size(vec2(at.width(), BUTTON_H));
    ui.put(at, |ui: &mut Ui| ui.add_enabled(on, b))
}

/// Una voce del menu «Modo», segnata come `mode_button`.
fn mode_item(ui: &mut Ui, m: FlightMode, board_mode: Option<u32>) -> Response {
    ui.add(
        Button::new(RichText::new(m.name()).font(Face::Semibold.font(13.0)))
            .selected(board_mode == Some(m.number())),
    )
}

/// La larghezza del campo della quota: il testo più largo che può avere.
fn alt_field_width(ui: &Ui) -> f32 {
    button_width(ui, &alt_text(TAKEOFF_ALT_MAX_M.into()))
}

/// Il testo del campo della quota.
fn alt_text(v: f64) -> String {
    format!("{ALT_PREFIX}{} m", fmt::num(Some(v), 1))
}

/// Il campo della quota del decollo: da `TAKEOFF_ALT_MIN_M` a `TAKEOFF_ALT_MAX_M`, un
/// decimale, la virgola. Si trascina o si scrive; fuori dai limiti torna nei limiti. Il
/// cursore è la mano (aperta, chiusa mentre si trascina), non la freccia del
/// ridimensionamento che egui dà ai suoi campi numerici: quella è solo dei due divisori
/// (DESIGN.md, «Divisori trascinabili»).
fn alt_field(ui: &mut Ui, at: Rect, alt: &mut f32) {
    let mut v = f64::from(*alt);
    let field = DragValue::new(&mut v)
        .range(f64::from(TAKEOFF_ALT_MIN_M)..=f64::from(TAKEOFF_ALT_MAX_M))
        .speed(0.1)
        .min_decimals(1)
        .max_decimals(1)
        .custom_formatter(|n, _| alt_text(n))
        .custom_parser(parse_alt);
    let response = ui.put(at, field);
    if response.dragged() {
        ui.set_cursor_icon(egui::CursorIcon::Grabbing);
    } else {
        response.on_hover_cursor(egui::CursorIcon::Grab);
    }
    *alt = takeoff_alt(v as f32).unwrap_or(*alt);
}

/// Un numero scritto nel campo: con la virgola o il punto, con o senza le parole.
pub(crate) fn parse_alt(s: &str) -> Option<f64> {
    let s = s.trim();
    let s = s.strip_prefix(ALT_PREFIX.trim()).unwrap_or(s).trim();
    let s = s.strip_suffix('m').unwrap_or(s).trim();
    s.replace(',', ".")
        .parse::<f64>()
        .ok()
        .filter(|v| v.is_finite())
}

/// Un testo del riquadro in `rect`, a capo fra le parole e ritagliato a `rect`.
fn text_in(ui: &Ui, t: &Tokens, rect: Rect, text: &str, warn: bool) {
    let color = if warn { t.tx } else { t.tx2 };
    let font = if warn {
        Face::Semibold.font(TEXT)
    } else {
        Face::Body.font(TEXT)
    };
    let g = ui
        .painter()
        .layout(text.to_string(), font, color, rect.width());
    ui.painter_at(rect).galley(rect.min, g, color);
}

/// La parte del simulatore in `part`: la frase e il menu dei guasti finti, sulla stessa
/// riga se ci stanno, altrimenti la frase sopra.
fn sim_part(ui: &mut Ui, t: &Tokens, part: Rect, toggles: &mut SimToggles) -> Vec<SimAction> {
    let mut out = Vec::new();
    let one_row = compact_one_row(ui, part.width());
    let note_rect = if one_row {
        Rect::from_min_size(
            pos2(part.left(), part.top() + (BUTTON_H - LINE_H) / 2.0),
            vec2(note_width(ui) + 1.0, LINE_H),
        )
    } else {
        Rect::from_min_size(part.min, vec2(part.width(), LINE_H))
    };
    text_in(ui, t, note_rect, NOTE, false);
    let label = faults_label(toggles.count());
    let w = button_width(ui, &label);
    let at = if one_row {
        Rect::from_min_size(pos2(part.right() - w, part.top()), vec2(w, BUTTON_H))
    } else {
        Rect::from_min_size(
            pos2(part.left(), part.top() + LINE_H + ROW_GAP),
            vec2(w, BUTTON_H),
        )
    };
    let mut ui = ui.new_child(egui::UiBuilder::new().max_rect(at));
    ui.menu_button(RichText::new(label).font(Face::Semibold.font(13.0)), |ui| {
        out.extend(sim_items(ui, toggles));
    });
    out
}

/// I guasti finti in colonna (il menu della parte del simulatore).
pub(crate) fn sim_items(ui: &mut Ui, toggles: &mut SimToggles) -> Vec<SimAction> {
    let mut out = Vec::new();
    for (label, on, action) in toggles.switches() {
        if ui.checkbox(on, label).changed() {
            out.push(action(*on));
        }
    }
    if ui.button(LINK_PAUSE).clicked() {
        out.push(SimAction::DropLink);
    }
    out
}

#[cfg(test)]
pub(crate) mod tests {
    use eframe::egui::{Event, PointerButton, Pos2};
    use gc_core::flight::actions::{
        ALREADY_DISARMED, ALREADY_LANDING, ARMED_UNKNOWN_AS_ARMED, GROUND_BOOTING, GROUND_FAILSAFE,
        GROUND_UNKNOWN, HOLD_FOR, LINK_NOT_ALIVE, NOTHING_TO_LAND,
    };
    use gc_core::pilot::runtime::{
        PILOT_STARTING, PILOT_STOPPED, SCREEN_CALIBRATING, SCREEN_OVERRIDES_CLEARED,
    };
    use gc_core::pilot::safety::{
        SCREEN_ALREADY_ARMED, SCREEN_ARMED_UNKNOWN, SCREEN_ARM_BLOCKED, SCREEN_ARM_PENDING,
        SCREEN_DRY_RUN, SCREEN_NOT_FLYING, SCREEN_NOT_IN_COMMAND, SCREEN_RESUME_FIRST,
        SCREEN_TAKEOFF_ARM_FIRST, SCREEN_TAKEOFF_FLYING, SCREEN_TAKEOFF_PENDING,
    };
    use gc_core::pilot::{CommandId, Interruption};
    use mavlink::dialects::ardupilotmega::MavResult;

    use super::*;
    use crate::testkit::{self, Chrome, SCALES, SIZES};
    use crate::theme::{tokens, ThemeKind};

    /// Collegato; con l'HEARTBEAT fresco (`fresh`) a terra (STANDBY).
    fn board(fresh: bool, armed: Option<bool>, mode: Option<u32>) -> BoardFacts {
        BoardFacts {
            link_up: true,
            armed,
            mode,
            system_status: fresh.then_some(3),
        }
    }

    /// Armata e in volo (ACTIVE), nel modo `mode`.
    fn flying(mode: u32) -> BoardFacts {
        BoardFacts {
            system_status: Some(4),
            ..board(true, Some(true), Some(mode))
        }
    }

    /// L'ultimo comando `cmd` con l'esito `result`.
    fn last(cmd: VehicleCommand, result: Option<CommandResult>) -> CommandRecord {
        record(cmd, result)
    }

    /// I modi dei pulsanti predefiniti del joypad, nell'ordine del selettore.
    fn joypad_modes() -> Vec<FlightMode> {
        gc_core::pilot::config::PadConfig::defaults("g", "n")
            .buttons
            .screen_modes()
    }

    /// Tutti gli esiti: in corso, accettato, ogni `MavResult` di rifiuto, ogni esito
    /// senza risposta e ogni rifiuto di G-Controller.
    fn every_result() -> Vec<Option<CommandResult>> {
        use MavResult::*;
        let mut out = vec![
            None,
            Some(CommandResult::Accepted),
            Some(CommandResult::NoAck),
            Some(CommandResult::NotRepeated),
            Some(CommandResult::Superseded),
            Some(CommandResult::NotSent),
        ];
        for r in [
            MAV_RESULT_TEMPORARILY_REJECTED,
            MAV_RESULT_DENIED,
            MAV_RESULT_UNSUPPORTED,
            MAV_RESULT_FAILED,
            MAV_RESULT_IN_PROGRESS,
            MAV_RESULT_CANCELLED,
            MAV_RESULT_COMMAND_LONG_ONLY,
            MAV_RESULT_COMMAND_INT_ONLY,
            MAV_RESULT_COMMAND_UNSUPPORTED_MAV_FRAME,
            MAV_RESULT_NOT_IN_CONTROL,
        ] {
            out.push(Some(CommandResult::Rejected(r)));
        }
        for r in [
            Refusal::BenchSilence,
            Refusal::KillPending,
            Refusal::BoardUnconfirmed,
            Refusal::TakeoffAfter(Interruption::Mode),
            Refusal::TakeoffAfter(Interruption::Land),
            Refusal::TakeoffAfter(Interruption::Arm),
            Refusal::TakeoffAfter(Interruption::Disarm),
            Refusal::TakeoffAfter(Interruption::Kill),
            Refusal::TakeoffAfter(Interruption::Aux),
            Refusal::TakeoffWithoutGuided,
            Refusal::TakeoffNotInGuided,
        ] {
            out.push(Some(CommandResult::Refused(r)));
        }
        out
    }

    /// I comandi delle azioni di volo.
    const OURS: [VehicleCommand; 8] = [
        VehicleCommand::Arm,
        VehicleCommand::Disarm,
        VehicleCommand::Guided,
        VehicleCommand::Takeoff {
            alt_m: 20.0,
            after_guided: false,
        },
        VehicleCommand::Takeoff {
            alt_m: 20.0,
            after_guided: true,
        },
        VehicleCommand::SetMode(FlightMode::Land),
        VehicleCommand::SetMode(FlightMode::SmartRtl),
        VehicleCommand::SetMode(FlightMode::AltHold),
    ];

    /// Ogni motivo che «Arma» e «Decolla» possono avere (`None`: accesi).
    fn screen_reasons() -> Vec<Option<&'static str>> {
        vec![
            None,
            Some(PILOT_STARTING),
            Some(PILOT_STOPPED),
            Some(SCREEN_CALIBRATING),
            Some(SCREEN_OVERRIDES_CLEARED),
            Some(SCREEN_NOT_FLYING),
            Some(SCREEN_DRY_RUN),
            Some(SCREEN_RESUME_FIRST),
            Some(SCREEN_ARM_PENDING),
            Some(SCREEN_ALREADY_ARMED),
            Some(SCREEN_ARMED_UNKNOWN),
            Some(SCREEN_ARM_BLOCKED),
            Some(SCREEN_TAKEOFF_ARM_FIRST),
            Some(SCREEN_TAKEOFF_FLYING),
            Some(SCREEN_TAKEOFF_PENDING),
            Some(SCREEN_NOT_IN_COMMAND),
            Some(GROUND_FAILSAFE),
            Some(GROUND_BOOTING),
            Some(GROUND_UNKNOWN),
        ]
    }

    /// Ogni stato della scheda per il selettore, «Disarma» e «Atterra» (26: il nome di modo
    /// più lungo, Heli_Autorotate).
    fn every_board() -> Vec<BoardFacts> {
        vec![
            board(true, Some(false), Some(5)),
            flying(5),
            flying(9),
            flying(26),
            board(false, None, None),
            BoardFacts {
                link_up: false,
                ..board(false, None, None)
            },
        ]
    }

    fn screen(arm: Option<&str>, takeoff: Option<&str>) -> Screen {
        Screen {
            arm_blocker: arm.map(str::to_string),
            takeoff_blocker: takeoff.map(str::to_string),
            mode_blocker: None,
            modes: joypad_modes(),
            last: None,
            confirmed: None,
            bench: false,
            quick: None,
        }
    }

    /// Ogni motivo che il selettore può avere dal pilota (`None`: acceso).
    fn mode_reasons() -> Vec<Option<&'static str>> {
        vec![
            None,
            Some(PILOT_STARTING),
            Some(PILOT_STOPPED),
            Some(SCREEN_NOT_FLYING),
            Some(SCREEN_DRY_RUN),
            Some(SCREEN_RESUME_FIRST),
        ]
    }

    fn record(cmd: VehicleCommand, result: Option<CommandResult>) -> CommandRecord {
        CommandRecord {
            id: CommandId(7),
            cmd,
            attempts: 1,
            result,
            answered_at: None,
        }
    }

    /// `HOLD_HINT` dice la tenuta vera.
    #[test]
    fn the_hold_hint_says_the_hold_time() {
        let secs = fmt::num(Some(HOLD_FOR.as_secs_f64()), 1);
        assert_eq!(HOLD_HINT, format!("tieni premuto {secs} s"));
        assert_eq!(HOLD_TINY, format!("tieni {secs} s"));
    }

    /// Ogni pulsante spento ha le sue parole; «Arma» acceso dice la tenuta, «Decolla»
    /// acceso anche la quota a cui sale (m9); «Disarma» e «Atterra» accesi con l'armamento
    /// non noto lo dicono (I3); le stesse parole stanno insieme. In testa il modo della
    /// scheda (task 36), e i nomi nell'ordine dei pulsanti.
    #[test]
    fn every_off_button_says_why() {
        let full = |b: &BoardFacts, s: &Screen, alt: f32| reasons(b, s, alt, true)[0].clone();
        let r = full(
            &board(true, Some(false), Some(5)),
            &screen(None, Some("prima arma")),
            2.5,
        );
        assert_eq!(
            r,
            format!(
                "Scheda in Loiter · Arma: {HOLD_HINT} · Decolla: prima arma · Atterra: \
                 {NOTHING_TO_LAND} · Disarma: {ALREADY_DISARMED}"
            )
        );
        let r = full(
            &board(false, Some(true), Some(5)),
            &Screen {
                mode_blocker: Some(SCREEN_NOT_FLYING.into()),
                ..screen(Some(SCREEN_NOT_FLYING), Some(SCREEN_NOT_FLYING))
            },
            2.5,
        );
        assert_eq!(
            r,
            format!(
                "Modo della scheda: — · Modo, Arma e Decolla: {SCREEN_NOT_FLYING} · Atterra e \
                 Disarma: {ARMED_UNKNOWN_AS_ARMED}"
            )
        );
        // Armata a terra: tutto acceso tranne «Arma» (già armato); «Decolla» dice la
        // quota, il selettore, «Disarma» e «Atterra» non dicono niente, sono un clic.
        let r = full(
            &board(true, Some(true), Some(5)),
            &screen(Some("già armato"), None),
            20.0,
        );
        assert_eq!(
            r,
            format!("Scheda in Loiter · Arma: già armato · Decolla: {HOLD_HINT}: sale a 20,0 m")
        );
        // Senza collegamento vivo il selettore è spento come «Disarma» e «Atterra».
        let down = BoardFacts {
            link_up: false,
            ..board(false, None, None)
        };
        let r = full(&down, &screen(Some("x"), Some("x")), 2.0);
        assert_eq!(
            r,
            format!(
                "Modo della scheda: — · Modo, Atterra e Disarma: {LINK_NOT_ALIVE} · Arma e \
                 Decolla: x"
            )
        );
        let r = full(&flying(9), &screen(Some("x"), Some("x")), 2.0);
        assert_eq!(
            r,
            format!("Scheda in Land · Arma e Decolla: x · Atterra: {ALREADY_LANDING}")
        );
        // Senza modi sui pulsanti del joypad.
        let none = Screen {
            modes: Vec::new(),
            ..screen(None, None)
        };
        assert_eq!(
            full(&flying(5), &none, 2.0),
            format!(
                "Scheda in Loiter · Modo: {NO_MODES} · Arma: {HOLD_HINT} · Decolla: \
                 {HOLD_HINT}: sale a 2,0 m"
            )
        );
    }

    /// Task 36: il modo della scheda a parole è quello dell'HEARTBEAT fresco, mai quello
    /// chiesto; il modo chiesto si aggiunge finché la scheda non lo conferma, e sparisce
    /// quando lo rifiuta, non risponde o lo conferma. Ignoto: «—».
    #[test]
    fn the_mode_words_are_the_heartbeat_mode() {
        let alt_hold = |result| record(VehicleCommand::SetMode(FlightMode::AltHold), result);
        let b = board(true, Some(false), Some(0));
        assert_eq!(mode_words(&b, None, None, false), "Scheda in Stabilize");
        assert_eq!(
            mode_words(&b, Some(&alt_hold(None)), None, false),
            "Scheda in Stabilize, chiesto AltHold"
        );
        assert_eq!(
            mode_words(
                &b,
                Some(&alt_hold(Some(CommandResult::Accepted))),
                None,
                false
            ),
            "Scheda in Stabilize, chiesto AltHold"
        );
        for done in [
            Some(CommandResult::Rejected(MavResult::MAV_RESULT_FAILED)),
            Some(CommandResult::NoAck),
            Some(CommandResult::Superseded),
            Some(CommandResult::NotSent),
        ] {
            assert_eq!(
                mode_words(&b, Some(&alt_hold(done)), None, false),
                "Scheda in Stabilize"
            );
        }
        let there = board(true, Some(false), Some(2));
        assert_eq!(
            mode_words(
                &there,
                Some(&alt_hold(Some(CommandResult::Accepted))),
                None,
                false
            ),
            "Scheda in AltHold"
        );
        assert_eq!(
            mode_words(
                &board(false, Some(false), Some(2)),
                Some(&alt_hold(None)),
                None,
                false
            ),
            "Modo della scheda: —, chiesto AltHold"
        );
        assert_eq!(
            mode_words(&board(true, None, Some(99)), None, None, false),
            "Scheda in modo 99"
        );
        assert_eq!(
            mode_words(&b, Some(&record(VehicleCommand::Arm, None)), None, false),
            "Scheda in Stabilize"
        );
        // Giro 1, I3: confermato dall'HEARTBEAT e poi la scheda cambia modo da sola (un
        // failsafe): il modo vero, senza «chiesto» né «in attesa».
        let done = alt_hold(Some(CommandResult::Accepted));
        let rtl = board(true, Some(true), Some(6));
        assert_eq!(
            mode_words(&rtl, Some(&done), Some(done.id), false),
            "Scheda in RTL"
        );
        assert_eq!(
            outcome_lines(&done, &rtl, Some(done.id))[0],
            "Ultimo comando: Modo AltHold: accettato"
        );
        assert_eq!(
            outcome_lines(&done, &rtl, None)[0],
            "Ultimo comando: Modo AltHold: accettato, in attesa dell'HEARTBEAT"
        );
    }

    /// Ri-revisione del task 32, N3: in tutte e due le forme un gruppo di pulsanti con le
    /// stesse parole è tutto acceso o tutto spento, e le parole di un gruppo acceso non
    /// sono mai quelle di un gruppo spento: «armamento non noto» di «Arma» e «Decolla»
    /// spenti non si confonde con la parola di «Disarma» e «Atterra» accesi.
    #[test]
    fn no_group_mixes_on_and_off_buttons() {
        let mut checked = 0;
        for arm in screen_reasons() {
            for takeoff in screen_reasons() {
                for (b, mode) in every_board()
                    .into_iter()
                    .flat_map(|b| mode_reasons().into_iter().map(move |m| (b, m)))
                {
                    let s = Screen {
                        mode_blocker: mode.map(str::to_string),
                        ..screen(arm, takeoff)
                    };
                    let on = |name: &str| match name {
                        MODE => mode_off(&b, &s).is_none(),
                        ARM => s.arm_blocker.is_none(),
                        TAKE_OFF => s.takeoff_blocker.is_none(),
                        DISARM => disarm_offer(&b).is_ok(),
                        LAND => land_offer(&b).is_ok(),
                        other => panic!("pulsante sconosciuto «{other}»"),
                    };
                    for line in reasons(&b, &s, 2.0, true) {
                        let mut words: Vec<(&str, bool)> = Vec::new();
                        for group in line.split(" · ").skip(1) {
                            let (names, why) = group.split_once(": ").expect("nomi: motivo");
                            let states: Vec<bool> = names
                                .split(", ")
                                .flat_map(|n| n.split(" e "))
                                .map(on)
                                .collect();
                            assert!(
                                states.iter().all(|x| *x == states[0]),
                                "«{group}» mescola acceso e spento"
                            );
                            assert!(
                                !words.iter().any(|(w, st)| *w == why && *st != states[0]),
                                "«{line}»: le stesse parole per acceso e spento"
                            );
                            words.push((why, states[0]));
                            checked += 1;
                        }
                    }
                }
            }
        }
        assert!(checked > 1000, "{checked}");
    }

    #[test]
    fn the_outcome_line_comes_from_the_ack() {
        let line = |cmd, result, mode| {
            outcome_lines(&last(cmd, result), &board(true, Some(true), mode), None)[0].clone()
        };
        assert_eq!(
            line(VehicleCommand::Arm, None, Some(5)),
            "Ultimo comando: Arma: in corso"
        );
        assert_eq!(
            line(
                VehicleCommand::Guided,
                Some(CommandResult::Accepted),
                Some(5)
            ),
            "Ultimo comando: Modo Guided: accettato, in attesa dell'HEARTBEAT"
        );
        assert_eq!(
            line(
                VehicleCommand::Guided,
                Some(CommandResult::Accepted),
                Some(4)
            ),
            "Ultimo comando: Modo Guided: accettato"
        );
        assert_eq!(
            line(
                VehicleCommand::Disarm,
                Some(CommandResult::Rejected(MavResult::MAV_RESULT_FAILED)),
                Some(5)
            ),
            "Ultimo comando: Disarma: rifiutato (FAILED), in volo non disarma: a terra usa \
             «Spegni i motori»"
        );
        assert_eq!(
            line(
                VehicleCommand::Takeoff {
                    alt_m: 2.0,
                    after_guided: false,
                },
                Some(CommandResult::NoAck),
                Some(4)
            ),
            "Ultimo comando: Decollo a 2,0 m: nessuna risposta dalla scheda"
        );
        assert_eq!(
            line(
                VehicleCommand::Arm,
                Some(CommandResult::Refused(Refusal::BoardUnconfirmed)),
                None
            ),
            "Ultimo comando: Arma: non mandato da G-Controller (pagina Joypad)"
        );
        // L'ultimo delle azioni di volo, un modo compreso (task 36), non «Spegni i motori».
        let all = [
            record(
                VehicleCommand::Takeoff {
                    alt_m: 2.0,
                    after_guided: false,
                },
                None,
            ),
            record(VehicleCommand::SetMode(FlightMode::Loiter), None),
            record(VehicleCommand::ForceDisarm, None),
        ];
        assert_eq!(
            last_command(&all).map(|r| r.cmd),
            Some(VehicleCommand::SetMode(FlightMode::Loiter))
        );
    }

    /// Revisione del task 32, m4: un Land accettato seguito da un modo del joypad non
    /// resta «in attesa dell'HEARTBEAT»: l'ultimo è il modo del joypad (task 36: ogni modo è
    /// delle azioni); un decollo rifiutato con l'HEARTBEAT in volo lo dice.
    #[test]
    fn the_outcome_line_never_says_something_false() {
        let land = VehicleCommand::SetMode(FlightMode::Land);
        let all = [
            record(land, Some(CommandResult::Accepted)),
            record(
                VehicleCommand::SetMode(FlightMode::Loiter),
                Some(CommandResult::Accepted),
            ),
        ];
        let l = last_command(&all).expect("il Loiter");
        assert_eq!(
            outcome_lines(&l, &flying(5), None)[0],
            "Ultimo comando: Modo Loiter: accettato"
        );
        let alone = last_command(&all[..1]).expect("il Land");
        assert_eq!(
            outcome_lines(&alone, &flying(5), None)[0],
            "Ultimo comando: Modo Land: accettato, in attesa dell'HEARTBEAT"
        );
        let refused = last(
            VehicleCommand::Takeoff {
                alt_m: 2.0,
                after_guided: false,
            },
            Some(CommandResult::Rejected(MavResult::MAV_RESULT_FAILED)),
        );
        assert_eq!(
            outcome_lines(&refused, &flying(4), None)[0],
            "Ultimo comando: Decollo a 2,0 m: rifiutato (FAILED); la scheda risulta in volo"
        );
        assert_eq!(
            outcome_lines(&refused, &board(true, Some(true), Some(4)), None)[0],
            "Ultimo comando: Decollo a 2,0 m: rifiutato (FAILED)"
        );
        // Ri-revisione del task 32, N2: un decollo senza risposta con l'HEARTBEAT in volo
        // lo dice, e quello non ripetuto fuori da Guided non è «sostituito».
        let screen_takeoff = VehicleCommand::Takeoff {
            alt_m: 2.0,
            after_guided: true,
        };
        let unanswered = last(screen_takeoff, Some(CommandResult::NoAck));
        assert_eq!(
            outcome_lines(&unanswered, &flying(5), None)[0],
            "Ultimo comando: Decollo a 2,0 m: nessuna risposta dalla scheda; la scheda risulta \
             in volo"
        );
        let not_repeated = last(screen_takeoff, Some(CommandResult::NotRepeated));
        assert_eq!(
            outcome_lines(&not_repeated, &board(true, Some(true), Some(5)), None)[0],
            format!("Ultimo comando: Decollo a 2,0 m: {NOT_REPEATED}")
        );
        // N1: il decollo annullato dal worker dice perché.
        let cancelled = last(
            screen_takeoff,
            Some(CommandResult::Refused(Refusal::TakeoffAfter(
                Interruption::Mode,
            ))),
        );
        assert_eq!(
            outcome_lines(&cancelled, &board(true, Some(true), Some(5)), None)[0],
            "Ultimo comando: Decollo a 2,0 m: decollo annullato, dopo il Guided è stato \
             chiesto un altro modo"
        );
    }

    /// La larghezza utile della colonna più stretta (540 meno i margini).
    const NARROWEST: f32 = 540.0 - 2.0 * PAD_X;

    /// Revisione del task 32, m7: ogni riga del riquadro, con ogni comando, ogni esito,
    /// ogni combinazione di motivi e la quota più larga, ha una forma che sta nelle sue
    /// righe alla colonna più stretta, alle quattro scale: `fit` non arriva mai al ritaglio.
    /// La riga più lunga di prima (il Guided rifiutato con il frame) non ci stava.
    #[test]
    fn every_line_has_a_form_that_fits() {
        for ppp in SCALES {
            let ctx = testkit::context(ThemeKind::Dark, ppp);
            let mut checked = 0;
            let mut too_long = 0;
            testkit::draw_fixed(&ctx, SIZES[1], Chrome::FLIGHT, |ui| {
                let font = Face::Body.font(TEXT);
                let rows = |text: &str| {
                    ui.painter()
                        .layout(
                            text.to_string(),
                            font.clone(),
                            egui::Color32::WHITE,
                            NARROWEST,
                        )
                        .rows
                        .len()
                };
                for cmd in OURS {
                    for result in every_result() {
                        for b in every_board() {
                            let lines = outcome_lines(&record(cmd, result), &b, None);
                            if rows(&lines[0]) > 1 {
                                too_long += 1;
                            }
                            let said = fit(ui, lines, font.clone(), NARROWEST, 1);
                            assert_eq!(rows(&said), 1, "{ppp}: «{said}»");
                            checked += 1;
                        }
                    }
                }
                let asked = record(VehicleCommand::SetMode(FlightMode::SmartRtl), None);
                for arm in screen_reasons() {
                    for takeoff in screen_reasons() {
                        for (((b, mode), bench), there) in every_board()
                            .into_iter()
                            .flat_map(|b| mode_reasons().into_iter().map(move |m| (b, m)))
                            .flat_map(|x| [(x, false), (x, true)])
                            .flat_map(|x| [(x, false), (x, true)])
                        {
                            // La riga dell'attivazione c'è solo senza l'attivazione per il
                            // volo: allora «Arma» e «Decolla» hanno il motivo comune del
                            // supervisore o uno del runtime prima di lui, il selettore il
                            // comune o il pilota fermo/in avvio (`screen_block`,
                            // `screen_common_refusal`).
                            let off = [
                                Some(SCREEN_NOT_FLYING),
                                Some(SCREEN_OVERRIDES_CLEARED),
                                Some(SCREEN_CALIBRATING),
                                Some(PILOT_STARTING),
                                Some(PILOT_STOPPED),
                            ];
                            let off_mode = [
                                Some(SCREEN_NOT_FLYING),
                                Some(PILOT_STARTING),
                                Some(PILOT_STOPPED),
                            ];
                            if there
                                && !(off.contains(&arm)
                                    && off.contains(&takeoff)
                                    && off_mode.contains(&mode))
                            {
                                continue;
                            }
                            // Con la prova al banco attivata il motivo dei pulsanti che
                            // vogliono il volo ha le sue parole (lavoro D).
                            let s = Screen {
                                mode_blocker: mode.map(str::to_string),
                                last: Some(asked.clone()),
                                bench,
                                // I-2 della ri-revisione: la riga dell'attivazione da
                                // mostrare e che non ci sta, con il rimando nei motivi.
                                quick: there.then_some(Quick {
                                    offer: Offer::Activate {
                                        blocker: None,
                                        effect: None,
                                    },
                                    stopped: None,
                                }),
                                ..screen(arm, takeoff)
                            };
                            let said = fit(
                                ui,
                                reasons(&b, &s, TAKEOFF_ALT_MAX_M, false),
                                font.clone(),
                                NARROWEST,
                                REASON_LINES as usize,
                            );
                            assert!(rows(&said) <= REASON_LINES as usize, "{ppp}: «{said}»");
                            checked += 1;
                        }
                    }
                }
            });
            assert!(checked > 1000, "{checked}");
            assert!(
                too_long > 0,
                "nessuna riga lunga: la prova non prova niente"
            );
        }
    }

    #[test]
    fn the_altitude_field_reads_a_comma() {
        assert_eq!(parse_alt("2,5"), Some(2.5));
        assert_eq!(parse_alt("Quota 3,0 m"), Some(3.0));
        assert_eq!(parse_alt("4.5"), Some(4.5));
        assert_eq!(parse_alt("alto"), None);
        assert_eq!(alt_text(2.0), "Quota 2,0 m");
    }

    /// I casi del riquadro: i testi più larghi che può avere, accesi e spenti, con e
    /// senza simulatore.
    fn cases() -> Vec<(&'static str, BoardFacts, Screen, bool)> {
        let widest_last = Some(last(
            VehicleCommand::Guided,
            Some(CommandResult::Rejected(
                MavResult::MAV_RESULT_COMMAND_UNSUPPORTED_MAV_FRAME,
            )),
        ));
        let asked = Some(last(VehicleCommand::SetMode(FlightMode::SmartRtl), None));
        let mut out = vec![
            (
                "senza pilota",
                board(false, None, None),
                Screen::unknown(PILOT_STARTING),
                false,
            ),
            (
                "motivi più larghi",
                board(false, Some(true), Some(5)),
                Screen {
                    last: widest_last.clone(),
                    ..screen(Some(SCREEN_ARM_BLOCKED), Some(SCREEN_TAKEOFF_PENDING))
                },
                false,
            ),
            (
                "motivi larghi diversi",
                board(true, Some(false), Some(9)),
                Screen {
                    last: widest_last.clone(),
                    ..screen(Some(SCREEN_ARM_PENDING), Some(SCREEN_RESUME_FIRST))
                },
                true,
            ),
            (
                "tutto acceso",
                board(true, Some(true), Some(4)),
                Screen {
                    last: Some(last(
                        VehicleCommand::Takeoff {
                            alt_m: 20.0,
                            after_guided: false,
                        },
                        Some(CommandResult::Accepted),
                    )),
                    ..screen(Some(SCREEN_ARMED_UNKNOWN), None)
                },
                true,
            ),
            (
                "quattro motivi lunghi diversi",
                board(true, Some(false), Some(5)),
                Screen {
                    last: widest_last.clone(),
                    ..screen(Some(SCREEN_OVERRIDES_CLEARED), Some(GROUND_FAILSAFE))
                },
                true,
            ),
            (
                "armamento non noto",
                board(false, Some(true), Some(9)),
                Screen {
                    last: widest_last.clone(),
                    mode_blocker: Some(PILOT_STOPPED.into()),
                    ..screen(Some(PILOT_STOPPED), Some(PILOT_STOPPED))
                },
                false,
            ),
            (
                "tutti i modi, uno chiesto",
                flying(26),
                Screen {
                    last: asked.clone(),
                    modes: FlightMode::ALL.to_vec(),
                    ..screen(Some(SCREEN_ALREADY_ARMED), Some(SCREEN_TAKEOFF_FLYING))
                },
                true,
            ),
            (
                "nessun modo",
                board(true, Some(false), Some(0)),
                Screen {
                    modes: Vec::new(),
                    ..screen(Some(SCREEN_ARM_BLOCKED), Some(SCREEN_TAKEOFF_ARM_FIRST))
                },
                true,
            ),
        ];
        let not_flying = |quick: Quick| Screen {
            mode_blocker: Some(SCREEN_NOT_FLYING.into()),
            last: widest_last.clone(),
            quick: Some(quick),
            ..screen(Some(SCREEN_NOT_FLYING), Some(SCREEN_NOT_FLYING))
        };
        for (name, quick, simulated) in quick_cases() {
            out.push((
                name,
                board(false, None, Some(5)),
                not_flying(quick),
                simulated,
            ));
        }
        out
    }

    /// Le righe dell'attivazione più larghe: ogni offerta, accesa e spenta con il motivo più
    /// lungo, con l'effetto più lungo e con il passaggio fermato.
    pub(crate) fn quick_cases() -> Vec<(&'static str, Quick, bool)> {
        use crate::pages::joypad::activation::SWITCH_CONFIRM;
        use gc_core::pilot::safety::DEACTIVATE_UNKNOWN;
        let quick = |offer| Quick {
            offer,
            stopped: None,
        };
        vec![
            (
                "attivazione libera",
                quick(Offer::Activate {
                    blocker: None,
                    effect: None,
                }),
                false,
            ),
            (
                "attivazione spenta",
                quick(Offer::Activate {
                    blocker: Some(gc_core::pilot::safety::PAD_NOT_ALIVE.into()),
                    effect: None,
                }),
                true,
            ),
            (
                "attivazione con effetto",
                quick(Offer::Activate {
                    blocker: None,
                    effect: Some(crate::pages::joypad::flight::tests::EFFECT),
                }),
                true,
            ),
            (
                "passaggio spento",
                quick(Offer::Switch {
                    blocker: Some(format!(
                        "Il passaggio comincia da «Disattiva»: {DEACTIVATE_UNKNOWN}"
                    )),
                }),
                false,
            ),
            (
                "passaggio fermato",
                Quick {
                    offer: Offer::Switch { blocker: None },
                    stopped: Some(SWITCH_CONFIRM.into()),
                },
                true,
            ),
        ]
    }

    /// La riga dell'attivazione: ogni forma delle sue parole ha una forma che sta nelle due
    /// righe accanto al pulsante più largo, alla colonna più stretta e alle quattro scale.
    #[test]
    fn every_quick_line_has_a_form_that_fits() {
        for ppp in SCALES {
            let ctx = testkit::context(ThemeKind::Dark, ppp);
            testkit::draw_fixed(&ctx, SIZES[1], Chrome::FLIGHT, |ui| {
                let font = Face::Body.font(TEXT);
                let width = NARROWEST - button_width(ui, SWITCH_TO_FLIGHT) - ITEM_GAP;
                assert!(button_width(ui, SWITCH_TO_FLIGHT) >= button_width(ui, QUICK_ACTIVATE));
                for (name, q, _) in quick_cases() {
                    let lines = quick_lines(&q);
                    // m2-1 della ri-revisione: le parole di uno spento mai accanto a un
                    // acceso, in nessuna forma.
                    if quick_on(&q.offer) {
                        for l in &lines {
                            assert!(!l.contains(QUICK_WHY_THERE), "{name}: «{l}»");
                        }
                    }
                    let said = fit(ui, lines, font.clone(), width, REASON_LINES as usize);
                    let rows = ui
                        .painter()
                        .layout(said.clone(), font.clone(), egui::Color32::WHITE, width)
                        .rows
                        .len();
                    assert!(rows <= REASON_LINES as usize, "{ppp}, {name}: «{said}»");
                }
            });
        }
    }

    /// La riga dell'attivazione: il pulsante acceso è un clic con la guardia e chiede
    /// `Request::Quick`; spento non chiede niente e dice il motivo; senza la riga nella
    /// forma il pulsante non c'è. «Disarma» resta acceso e nello stesso posto.
    #[test]
    fn the_quick_button_is_a_guarded_click() {
        let free = Quick {
            offer: Offer::Activate {
                blocker: None,
                effect: None,
            },
            stopped: None,
        };
        let screen_with = |q: Quick| Screen {
            mode_blocker: Some(SCREEN_NOT_FLYING.into()),
            quick: Some(q),
            ..screen(Some(SCREEN_NOT_FLYING), Some(SCREEN_NOT_FLYING))
        };
        let mut r = Rig::new(board(true, Some(true), Some(5)), screen_with(free));
        r.form = Form {
            shape: Shape::Menu,
            quick: true,
        };
        r.at = Rect::from_min_size(pos2(100.0, 300.0), vec2(540.0, REAL_MIN_H + QUICK_H));
        let disarm = r.centre(DISARM);
        let at = r.centre(QUICK_ACTIVATE);
        assert!(at.y < disarm.y - BUTTON_H, "sopra la riga dei comandi");
        r.frame(vec![Event::PointerMoved(at)]);
        r.wait(1.0);
        let (asked, _) = r.frame(vec![button_event(at, true), button_event(at, false)]);
        assert_eq!(asked, [Request::Quick]);
        // Spento con il motivo: nessuna richiesta, il motivo a parole.
        r.screen = screen_with(Quick {
            offer: Offer::Activate {
                blocker: Some(gc_core::pilot::safety::PAD_NOT_ALIVE.into()),
                effect: None,
            },
            stopped: None,
        });
        r.wait(1.0);
        let (asked, texts) = r.frame(vec![button_event(at, true), button_event(at, false)]);
        assert!(asked.is_empty());
        assert!(texts
            .iter()
            .any(|d| d.text == gc_core::pilot::safety::PAD_NOT_ALIVE));
        // «Disarma» nello stesso posto e acceso (scheda armata): il clic vale.
        assert_eq!(r.centre(DISARM), disarm);
        r.frame(vec![Event::PointerMoved(disarm)]);
        r.wait(1.0);
        let (asked, _) = r.frame(vec![
            button_event(disarm, true),
            button_event(disarm, false),
        ]);
        assert_eq!(asked, [Request::Pilot(Intent::Disarm)]);
        // Senza la riga nella forma il pulsante non c'è, e «Disarma» non si sposta.
        r.form = Form::plain(Shape::Menu);
        r.at = Rect::from_min_size(pos2(100.0, 300.0 + QUICK_H), vec2(540.0, REAL_MIN_H));
        let (_, texts) = r.frame(Vec::new());
        assert!(!texts.iter().any(|d| d.text == QUICK_ACTIVATE));
        assert_eq!(r.centre(DISARM), disarm);
    }

    /// Ogni caso nelle forme che ci stanno, alla colonna più stretta (540) e più larga,
    /// nei due temi e alle quattro scale: nessun testo tagliato, sovrapposto o fuori dal
    /// riquadro (`testkit::check` sul pezzo del riquadro), e il riquadro è alto quanto la
    /// sua forma dice. I modi stanno nella loro riga o nel menu «Modo»; «Atterra» e
    /// «Disarma» stanno nello stesso posto in ogni forma, in fondo a destra (task 36), e la
    /// riga dei comandi non si sovrappone mai.
    #[test]
    fn every_actions_state_draws_clean() {
        for kind in [ThemeKind::Dark, ThemeKind::Light] {
            let t = tokens(kind);
            for ppp in SCALES {
                let ctx = testkit::context(kind, ppp);
                for width in [540.0, 760.0] {
                    for ((name, b, s, simulated), fake) in cases()
                        .into_iter()
                        .flat_map(|c| [(c.clone(), false), (c, true)])
                    {
                        let fake = fake && simulated;
                        let unmodelled = if fake { long_unmodelled() } else { Vec::new() };
                        let mut measured = Vec::new();
                        let mut places = Vec::new();
                        testkit::draw_fixed(&ctx, SIZES[1], Chrome::FLIGHT, |ui| {
                            measured = forms(ui, width, simulated, &s.modes, s.quick.is_some());
                        });
                        for (form, h) in measured.clone() {
                            let case = testkit::case(
                                SIZES[1],
                                kind,
                                ppp,
                                &format!("{name}, {form:?}, {width}"),
                            );
                            let mut mem = Memory::default();
                            let mut alt = 20.0;
                            let mut at = Rect::NOTHING;
                            let mut row = None;
                            let shot = testkit::draw_fixed(&ctx, SIZES[1], Chrome::FLIGHT, |ui| {
                                at = Rect::from_min_size(ui.max_rect().min, vec2(width, h));
                                row = Some(slots(ui, command_row(at), !form.mode_row()));
                                let v = View {
                                    board: b,
                                    screen: &s,
                                    now: Duration::ZERO,
                                    unmodelled: &unmodelled,
                                };
                                draw_actions(ui, &t, at, form, &v, &mut mem, &mut alt);
                            });
                            let part = shot.cut(at);
                            testkit::check(&part, &case);
                            for d in &part.texts {
                                assert!(
                                    at.expand(0.5).contains_rect(d.rect),
                                    "{case}: «{}» fuori",
                                    d.text
                                );
                            }
                            for word in [ARM, DISARM, TAKE_OFF, LAND] {
                                assert!(
                                    part.texts.iter().any(|d| d.text == word),
                                    "{case}: manca {word}"
                                );
                            }
                            assert!(
                                part.texts.iter().any(|d| d.text == "Quota 20,0 m"),
                                "{case}: manca la quota"
                            );
                            let sim_note = part.texts.iter().any(|d| d.text == NOTE);
                            assert_eq!(sim_note, form.sim(), "{case}");
                            let said = part.texts.iter().any(|d| d.text.starts_with(UNMODELLED));
                            assert_eq!(said, fake && form.sim(), "{case}");
                            let has = |w: &str| part.texts.iter().any(|d| d.text == w);
                            for m in &s.modes {
                                assert_eq!(has(m.name()), form.mode_row(), "{case}: {m:?}");
                            }
                            assert_eq!(has(MODE), !form.mode_row(), "{case}: il menu");
                            if let Some(q) = &s.quick {
                                assert_eq!(
                                    has(quick_label(&q.offer)),
                                    form.quick,
                                    "{case}: la riga dell'attivazione"
                                );
                            }
                            let row = row.unwrap_or_else(|| panic!("{case}: niente"));
                            let corner = |r: Rect| r.max - at.max;
                            places.push((corner(row.land), corner(row.disarm)));
                            let left = [row.menu, Some(row.arm), Some(row.alt), Some(row.takeoff)];
                            let end = left.iter().flatten().map(|r| r.right()).fold(0.0, f32::max);
                            assert!(end + ITEM_GAP <= row.land.left() + 0.01, "{case}: riga");
                            assert!(
                                row.land.right() + ITEM_GAP <= row.disarm.left() + 0.01,
                                "{case}: Atterra e Disarma"
                            );
                        }
                        assert!(
                            places.windows(2).all(|w| w[0] == w[1]),
                            "{name}: Atterra e Disarma si spostano: {places:?}"
                        );
                        let n = if s.modes.is_empty() { 1 } else { 2 };
                        // Con la riga: le forme del simulatore con e senza, quelle del drone
                        // con, e la più bassa senza.
                        let n = match (simulated, s.quick.is_some()) {
                            (false, false) => n,
                            (true, false) => 2 * n,
                            (false, true) => n + 1,
                            (true, true) => 3 * n + 1,
                        };
                        assert_eq!(measured.len(), n);
                    }
                }
            }
        }
    }

    /// Tutti i valori di prova che il finto non modella: la riga più lunga.
    fn long_unmodelled() -> Vec<NotModelled> {
        let params: std::collections::HashMap<String, f32> = [
            ("FS_THR_ENABLE", 5.0),
            ("FS_EKF_ACTION", 2.0),
            ("BATT_FS_LOW_ACT", 7.0),
            ("WP_SPD", 0.0),
            ("RTL_ALT_FINAL_M", 5.0),
            ("BATT_CRT_VOLT", 10.0),
            ("FS_OPTIONS", 64.0),
            ("FENCE_ENABLE", 1.0),
        ]
        .into_iter()
        .map(|(n, v)| (n.to_string(), v))
        .collect();
        gc_core::sim::not_modelled(&params)
    }

    /// La riga dei valori non modellati: ogni valore con il suo «come con», poi i nomi,
    /// poi il numero; niente senza valori.
    #[test]
    fn the_unmodelled_line_says_value_and_behaviour() {
        assert!(unmodelled_lines(&[]).is_empty());
        let one = [NotModelled {
            name: "FS_THR_ENABLE",
            value: 5.0,
            acts_as: "FS_THR_ENABLE: RTL".into(),
        }];
        assert_eq!(
            unmodelled_lines(&one),
            [
                "Il finto non modella: FS_THR_ENABLE = 5 (come con FS_THR_ENABLE: RTL)",
                "Il finto non modella: FS_THR_ENABLE",
                "Il finto non modella 1 valore dei parametri",
            ]
        );
        assert_eq!(
            unmodelled_lines(&long_unmodelled())
                .last()
                .map(String::as_str),
            Some("Il finto non modella 8 valori dei parametri")
        );
    }

    /// Un giro del riquadro con gli eventi dati, all'ora `time` (secondi): le richieste.
    struct Rig {
        ctx: egui::Context,
        mem: Memory,
        alt: f32,
        board: BoardFacts,
        screen: Screen,
        time: f64,
        at: Rect,
        form: Form,
    }

    impl Rig {
        fn new(board: BoardFacts, screen: Screen) -> Rig {
            Rig {
                ctx: testkit::context(ThemeKind::Dark, 1.0),
                mem: Memory::default(),
                alt: 2.5,
                board,
                screen,
                time: 0.0,
                at: Rect::from_min_size(
                    pos2(100.0, 100.0),
                    vec2(540.0, REAL_MIN_H + BUTTON_H + ROW_GAP),
                ),
                form: Form::plain(Shape::Row),
            }
        }

        fn frame(&mut self, events: Vec<Event>) -> (Vec<Request>, Vec<testkit::Drawn>) {
            self.time += 1.0 / 60.0;
            let t = tokens(ThemeKind::Dark);
            let input = egui::RawInput {
                screen_rect: Some(Rect::from_min_size(Pos2::ZERO, vec2(1000.0, 640.0))),
                time: Some(self.time),
                events,
                ..Default::default()
            };
            let mut asked = Vec::new();
            let (at, board, form) = (self.at, self.board, self.form);
            let (mem, alt, screen) = (&mut self.mem, &mut self.alt, &self.screen);
            let now = Duration::from_secs_f64(self.time);
            let mut out = self.ctx.run_ui(input, |ui| {
                let v = View {
                    board,
                    screen,
                    now,
                    unmodelled: &[],
                };
                asked = draw_actions(ui, &t, at, form, &v, mem, alt);
            });
            out.textures_delta.clear();
            (asked, testkit::shapes(&out.shapes).texts)
        }

        /// Un giro senza il riquadro (un'altra pagina, la fascia del joypad).
        fn frame_without(&mut self, events: Vec<Event>) {
            self.time += 1.0 / 60.0;
            let input = egui::RawInput {
                screen_rect: Some(Rect::from_min_size(Pos2::ZERO, vec2(1000.0, 640.0))),
                time: Some(self.time),
                events,
                ..Default::default()
            };
            let mut out = self.ctx.run_ui(input, |_| {});
            out.textures_delta.clear();
        }

        /// Fermo per `secs` secondi con il puntatore fermo (premuto o no).
        fn wait(&mut self, secs: f64) -> Vec<Request> {
            let mut all = Vec::new();
            let end = self.time + secs;
            while self.time < end {
                all.extend(self.frame(Vec::new()).0);
            }
            all
        }

        fn centre(&mut self, word: &str) -> Pos2 {
            let (_, texts) = self.frame(Vec::new());
            texts
                .iter()
                .find(|d| d.text == word)
                .map(|d| d.rect.center())
                .unwrap_or_else(|| panic!("manca «{word}»"))
        }
    }

    fn button_event(at: Pos2, pressed: bool) -> Event {
        Event::PointerButton {
            pos: at,
            button: PointerButton::Primary,
            pressed,
            modifiers: Default::default(),
        }
    }

    /// «Arma» parte solo tenuto `HOLD_FOR`, una volta; lasciato prima non parte; spento
    /// non parte mai. Il puntatore arriva e aspetta oltre la guardia prima di premere.
    #[test]
    fn arm_needs_the_whole_hold() {
        let mut r = Rig::new(
            board(true, Some(false), Some(5)),
            screen(None, Some("prima arma")),
        );
        let arm = r.centre(ARM);
        r.frame(vec![Event::PointerMoved(arm)]);
        r.wait(1.0);
        r.frame(vec![button_event(arm, true)]);
        let early = r.wait(1.2);
        assert!(early.is_empty(), "{early:?}");
        r.frame(vec![button_event(arm, false)]);
        assert!(r.wait(2.0).is_empty(), "lasciato prima: niente");
        r.frame(vec![button_event(arm, true)]);
        let asked = r.wait(1.7);
        assert_eq!(asked, [Request::Pilot(Intent::Arm)]);
        r.frame(vec![button_event(arm, false)]);
        // Spento: niente, anche tenuto.
        r.screen.arm_blocker = Some(SCREEN_NOT_FLYING.into());
        r.wait(1.0);
        r.frame(vec![button_event(arm, true)]);
        assert!(r.wait(2.0).is_empty());
        r.frame(vec![button_event(arm, false)]);
    }

    /// Revisione del task 32, m5: uscire dal pulsante tenuto annulla la tenuta, e
    /// tornarci sopra con il tasto ancora giù non la riprende.
    #[test]
    fn sliding_off_a_held_button_cancels_it() {
        let mut r = Rig::new(
            board(true, Some(false), Some(5)),
            screen(None, Some("prima arma")),
        );
        let arm = r.centre(ARM);
        r.frame(vec![Event::PointerMoved(arm)]);
        r.wait(1.0);
        r.frame(vec![button_event(arm, true)]);
        r.wait(0.5);
        let away = arm + vec2(0.0, 200.0);
        r.frame(vec![Event::PointerMoved(away)]);
        let off = r.wait(1.5);
        assert!(off.is_empty(), "fuori dal pulsante: {off:?}");
        r.frame(vec![Event::PointerMoved(arm)]);
        let back = r.wait(2.0);
        assert!(back.is_empty(), "tornato sopra: {back:?}");
        r.frame(vec![button_event(arm, false)]);
    }

    /// Revisione del task 32, m6: una tenuta cominciata e poi un tratto senza il riquadro
    /// non parte al ritorno, anche con il tasto ancora giù.
    #[test]
    fn a_hold_does_not_survive_frames_without_the_panel() {
        let mut r = Rig::new(
            board(true, Some(false), Some(5)),
            screen(None, Some("prima arma")),
        );
        let arm = r.centre(ARM);
        r.frame(vec![Event::PointerMoved(arm)]);
        r.wait(1.0);
        r.frame(vec![button_event(arm, true)]);
        r.wait(1.0);
        for _ in 0..3 {
            r.frame_without(Vec::new());
        }
        let after = r.wait(2.0);
        assert!(after.is_empty(), "{after:?}");
        r.frame(vec![button_event(arm, false)]);
    }

    /// Revisione del task 32, m10: «Disarma» e «Atterra» non partono da tastiera (Spazio
    /// o Invio sul pulsante con il fuoco), solo dal clic del puntatore.
    #[test]
    fn disarm_and_land_ignore_the_keyboard() {
        let mut r = Rig::new(flying(5), screen(Some("già armato"), None));
        r.wait(1.0);
        let key = |k: egui::Key, pressed: bool| Event::Key {
            key: k,
            physical_key: None,
            pressed,
            repeat: false,
            modifiers: Default::default(),
        };
        let mut asked = Vec::new();
        for _ in 0..8 {
            r.frame(vec![key(egui::Key::Tab, true), key(egui::Key::Tab, false)]);
            for k in [egui::Key::Space, egui::Key::Enter] {
                asked.extend(r.frame(vec![key(k, true)]).0);
                asked.extend(r.frame(vec![key(k, false)]).0);
            }
            asked.extend(r.wait(0.5));
        }
        assert!(
            !asked.iter().any(|a| matches!(
                a,
                Request::Pilot(Intent::Disarm | Intent::SetMode(_) | Intent::ScreenMode(_))
            )),
            "{asked:?}"
        );
    }

    /// Task 36: i modi del selettore non partono da tastiera: il fuoco passa su ognuno
    /// (Tab) e Spazio non manda niente.
    #[test]
    fn the_modes_ignore_the_keyboard() {
        let mut r = Rig::new(board(true, Some(false), Some(0)), screen(None, None));
        r.wait(1.0);
        let key = |k: egui::Key, pressed: bool| Event::Key {
            key: k,
            physical_key: None,
            pressed,
            repeat: false,
            modifiers: Default::default(),
        };
        let mut asked = Vec::new();
        for _ in 0..16 {
            r.frame(vec![key(egui::Key::Tab, true), key(egui::Key::Tab, false)]);
            asked.extend(r.frame(vec![key(egui::Key::Space, true)]).0);
            asked.extend(r.frame(vec![key(egui::Key::Space, false)]).0);
            asked.extend(r.wait(0.5));
        }
        assert!(
            !asked
                .iter()
                .any(|a| matches!(a, Request::Pilot(Intent::ScreenMode(_)))),
            "{asked:?}"
        );
    }

    /// Task 36: un modo del selettore è un clic del puntatore, con la guardia: acceso sotto
    /// il puntatore fermo, il clic subito non vale e lo si dice; poi vale, una volta, solo
    /// il cambio di modo (mai un Arm o un disarmo). Anche il modo che la scheda ha già si
    /// manda (giro 1, I1: annulla «Arma» e «Decolla» in corso, come il gesto del joypad;
    /// `pilot_runtime::a_click_on_the_current_mode_cancels_decolla`); spento non manda niente.
    #[test]
    fn a_mode_is_one_guarded_click() {
        let mut r = Rig::new(
            board(true, Some(false), Some(0)),
            Screen {
                mode_blocker: Some(SCREEN_NOT_FLYING.into()),
                ..screen(Some(SCREEN_NOT_FLYING), Some(SCREEN_NOT_FLYING))
            },
        );
        let alt_hold = r.centre(FlightMode::AltHold.name());
        r.frame(vec![Event::PointerMoved(alt_hold)]);
        r.wait(1.0);
        // Spento: niente.
        let (asked, _) = r.frame(vec![
            button_event(alt_hold, true),
            button_event(alt_hold, false),
        ]);
        assert!(asked.is_empty(), "{asked:?}");
        // Si attiva il joypad: il selettore si accende sotto il puntatore.
        r.screen.mode_blocker = None;
        r.frame(Vec::new());
        let (asked, _) = r.frame(vec![
            button_event(alt_hold, true),
            button_event(alt_hold, false),
        ]);
        assert!(asked.is_empty(), "{asked:?}");
        let (_, texts) = r.frame(Vec::new());
        assert!(texts.iter().any(|d| d.text == REFUSED), "il clic non preso");
        r.wait(0.5);
        let (asked, _) = r.frame(vec![
            button_event(alt_hold, true),
            button_event(alt_hold, false),
        ]);
        assert_eq!(
            asked,
            [Request::Pilot(Intent::ScreenMode(FlightMode::AltHold))]
        );
        // La scheda è in AltHold: lo stesso clic manda di nuovo AltHold.
        r.board = board(true, Some(true), Some(2));
        r.wait(0.5);
        let (asked, _) = r.frame(vec![
            button_event(alt_hold, true),
            button_event(alt_hold, false),
        ]);
        assert_eq!(
            asked,
            [Request::Pilot(Intent::ScreenMode(FlightMode::AltHold))]
        );
        // Senza collegamento vivo: spento.
        r.board = BoardFacts {
            link_up: false,
            ..board(false, None, None)
        };
        let loiter = r.centre(FlightMode::Loiter.name());
        r.frame(vec![Event::PointerMoved(loiter)]);
        r.wait(0.5);
        let (asked, _) = r.frame(vec![
            button_event(loiter, true),
            button_event(loiter, false),
        ]);
        assert!(asked.is_empty(), "{asked:?}");
    }

    /// Task 36: nella forma bassa i modi stanno nel menu «Modo» della riga dei comandi; una
    /// voce manda il suo modo, con la guardia del clic come la riga.
    #[test]
    fn the_mode_menu_sends_the_mode() {
        let mut r = Rig::new(board(true, Some(false), Some(0)), screen(None, None));
        r.form = Form::plain(Shape::Menu);
        r.at = Rect::from_min_size(pos2(100.0, 300.0), vec2(540.0, REAL_MIN_H));
        let menu = r.centre(MODE);
        r.frame(vec![Event::PointerMoved(menu)]);
        r.wait(1.0);
        r.frame(vec![button_event(menu, true), button_event(menu, false)]);
        let loiter = r.centre(FlightMode::Loiter.name());
        r.frame(vec![Event::PointerMoved(loiter)]);
        let mut asked = r.wait(0.5);
        asked.extend(
            r.frame(vec![
                button_event(loiter, true),
                button_event(loiter, false),
            ])
            .0,
        );
        assert_eq!(
            asked,
            [Request::Pilot(Intent::ScreenMode(FlightMode::Loiter))]
        );
    }

    /// Task 36, giro 1 (m5): il menu «Modo» aperto non copre «Atterra» né «Disarma», e
    /// comparendo non sposta «Arma» e «Decolla» (m3: sta dopo «Decolla»).
    #[test]
    fn the_open_mode_menu_leaves_land_and_disarm_free() {
        let mut r = Rig::new(board(true, Some(true), Some(0)), screen(None, None));
        r.form = Form::plain(Shape::Menu);
        r.at = Rect::from_min_size(pos2(100.0, 300.0), vec2(540.0, REAL_MIN_H));
        let (row_arm, row_takeoff) = (r.centre(ARM), r.centre(TAKE_OFF));
        r.form = Form::plain(Shape::Row);
        r.at = Rect::from_min_size(
            pos2(100.0, 300.0 - BUTTON_H - ROW_GAP),
            vec2(540.0, REAL_MIN_H + BUTTON_H + ROW_GAP),
        );
        assert_eq!((r.centre(ARM), r.centre(TAKE_OFF)), (row_arm, row_takeoff));
        r.form = Form::plain(Shape::Menu);
        r.at = Rect::from_min_size(pos2(100.0, 300.0), vec2(540.0, REAL_MIN_H));
        let menu = r.centre(MODE);
        assert!(menu.x > row_takeoff.x, "il menu sta dopo «Decolla»");
        r.frame(vec![Event::PointerMoved(menu)]);
        r.wait(1.0);
        r.frame(vec![button_event(menu, true), button_event(menu, false)]);
        let (_, texts) = r.frame(Vec::new());
        // Il pulsante intorno alla sua parola: il margine dei pulsanti e l'altezza della riga.
        let button = |word: &str| {
            texts
                .iter()
                .find(|d| d.text == word)
                .map(|d| {
                    d.rect
                        .expand2(vec2(14.0, (BUTTON_H - d.rect.height()) / 2.0))
                })
                .unwrap_or_else(|| panic!("manca «{word}»"))
        };
        let items: Vec<Rect> = texts
            .iter()
            .filter(|d| r.screen.modes.iter().any(|m| m.name() == d.text))
            .map(|d| d.rect)
            .collect();
        assert_eq!(items.len(), r.screen.modes.len(), "il menu non è aperto");
        // Le voci con i margini del menu (8 px tutto attorno, più del margine di egui).
        let popup = items
            .iter()
            .fold(Rect::NOTHING, |a, b| a.union(*b))
            .expand(8.0);
        for (name, b) in [(LAND, button(LAND)), (DISARM, button(DISARM))] {
            assert!(
                !popup.intersects(b),
                "il menu copre «{name}»: {popup:?} {b:?}"
            );
        }
    }

    /// «Decolla» tenuto manda la quota del campo in decimetri.
    #[test]
    fn takeoff_sends_the_field_altitude() {
        let mut r = Rig::new(
            board(true, Some(true), Some(5)),
            screen(Some("già armato"), None),
        );
        r.alt = 7.5;
        let at = r.centre(TAKE_OFF);
        r.frame(vec![Event::PointerMoved(at)]);
        r.wait(1.0);
        r.frame(vec![button_event(at, true)]);
        let asked = r.wait(1.7);
        assert_eq!(
            asked,
            [Request::Pilot(Intent::GuidedTakeoff { alt_dm: 75 })]
        );
    }

    /// «Disarma» e «Atterra» sono un clic; comparso sotto il puntatore fermo (si accende
    /// mentre il puntatore ci sta sopra), il clic subito non vale e lo si dice a parole.
    #[test]
    fn disarm_and_land_are_guarded_clicks() {
        let mut r = Rig::new(board(true, Some(false), Some(5)), screen(None, None));
        let land = r.centre(LAND);
        r.frame(vec![Event::PointerMoved(land)]);
        r.wait(1.0);
        // Si arma: «Atterra» si accende sotto il puntatore.
        r.board = board(true, Some(true), Some(5));
        r.frame(Vec::new());
        let (asked, _) = r.frame(vec![button_event(land, true), button_event(land, false)]);
        assert!(asked.is_empty());
        let (_, texts) = r.frame(Vec::new());
        assert!(
            texts.iter().any(|d| d.text == REFUSED),
            "le parole del clic non preso"
        );
        r.wait(0.5);
        let (asked, _) = r.frame(vec![button_event(land, true), button_event(land, false)]);
        assert_eq!(asked, [Request::Pilot(Intent::SetMode(FlightMode::Land))]);
        let disarm = r.centre(DISARM);
        r.frame(vec![Event::PointerMoved(disarm)]);
        r.wait(0.5);
        let (asked, _) = r.frame(vec![
            button_event(disarm, true),
            button_event(disarm, false),
        ]);
        assert_eq!(asked, [Request::Pilot(Intent::Disarm)]);
        // Revisione del task 32, I3: l'HEARTBEAT scade (armamento non noto) e i due
        // restano accesi, senza la guardia del pulsante appena acceso: il clic vale.
        r.board = board(false, Some(true), Some(5));
        let (asked, texts) = r.frame(vec![
            button_event(disarm, true),
            button_event(disarm, false),
        ]);
        assert_eq!(asked, [Request::Pilot(Intent::Disarm)]);
        assert!(
            texts
                .iter()
                .any(|d| d.text.contains(ARMED_UNKNOWN_AS_ARMED)),
            "la parola dell'armamento non noto"
        );
        r.frame(vec![Event::PointerMoved(land)]);
        let (asked, _) = r.frame(vec![button_event(land, true), button_event(land, false)]);
        assert_eq!(asked, [Request::Pilot(Intent::SetMode(FlightMode::Land))]);
    }

    /// Il menu dei guasti e le caselle chiedono al finto la loro azione.
    #[test]
    fn the_fault_items_ask_the_fake() {
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let mut toggles = SimToggles::default();
        let run = |events: Vec<Event>, toggles: &mut SimToggles| {
            let input = egui::RawInput {
                screen_rect: Some(Rect::from_min_size(Pos2::ZERO, vec2(1000.0, 640.0))),
                events,
                ..Default::default()
            };
            let mut asked = Vec::new();
            let mut out = ctx.run_ui(input, |ui| asked = sim_items(ui, toggles));
            out.textures_delta.clear();
            (asked, testkit::shapes(&out.shapes).texts)
        };
        let (_, texts) = run(Vec::new(), &mut toggles);
        let at = |w: &str| {
            texts
                .iter()
                .find(|d| d.text == w)
                .map(|d| d.rect.center())
                .unwrap_or_else(|| panic!("manca {w}"))
        };
        let click = |p| {
            vec![
                Event::PointerMoved(p),
                button_event(p, true),
                button_event(p, false),
            ]
        };
        let gps = at(super::super::simpanel::GPS_LOST);
        let pause = at(LINK_PAUSE);
        let (asked, _) = run(click(gps), &mut toggles);
        assert_eq!(asked, [SimAction::GpsLost(true)]);
        assert_eq!(toggles.count(), 1);
        assert_eq!(faults_label(toggles.count()), "Guasti finti: 1 acceso");
        let (asked, _) = run(click(pause), &mut toggles);
        assert_eq!(asked, [SimAction::DropLink]);
    }

    /// Lavoro D: con il joypad attivato per la prova al banco le levette arrivano alla
    /// scheda; i pulsanti che vogliono l'attivazione per il volo non dicono «non attivato»
    /// ma «attivato per la prova al banco» e dove si attiva per il volo. Senza attivazione
    /// restano le parole del runtime.
    #[test]
    fn the_bench_activation_is_named_in_the_reasons() {
        use gc_core::pilot::safety::SCREEN_NOT_FLYING;
        let b = board(true, Some(false), Some(2));
        let off = Screen {
            mode_blocker: Some(SCREEN_NOT_FLYING.into()),
            ..screen(Some(SCREEN_NOT_FLYING), Some(SCREEN_NOT_FLYING))
        };
        let lines = reasons(&b, &off, 1.0, true);
        assert!(lines[0].contains(&format!("Modo, Arma e Decolla: {SCREEN_NOT_FLYING}")));
        let bench = Screen { bench: true, ..off };
        let lines = reasons(&b, &bench, 1.0, true);
        for (line, words) in lines.iter().zip(BENCH_NOT_FLYING) {
            assert!(
                line.contains(&format!("Modo, Arma e Decolla: {words}")),
                "{line}"
            );
            assert!(!line.contains("non attivato"), "{line}");
        }
    }
}
