//! Procedura di perdita (livello 2 della spec): macchina a stati pura, provata con il tempo virtuale.
//!
//! Nessun thread e nessun I/O: `Supervisor::tick` riceve i fatti dell'istante e restituisce
//! cosa mandare alla scheda. In `Lost`, `Fallback` e `AwaitResume`, `since` è l'istante
//! della perdita del joypad, o dell'attivazione su una scheda armata o di stato ignoto:
//! il conto alla rovescia parte da lì e non si riavvia quando il joypad ricompare.

use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

use super::{
    returning, Action, Activation, AuxPosition, CommandId, CommandResult, FlightMode, Intent,
    Interruption, ManualControl, PadHealth, VehicleCommand, ARM_PENDING, FALLBACK_AFTER,
    FALLBACK_RETRY, GUIDED_MODE, NOT_REPEATED, PAD_HICCUP_GRACE, PILOT_MODES, RESUME_RAMP,
    RUMBLE_EVERY, TAKEOFF_GUIDED_WAIT,
};
use crate::flight::actions::{ground_unknown_words, on_ground, takeoff_alt};

/// Cosa si è chiesto alla scheda allo scadere dell'attesa.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FallbackKind {
    Rtl,
    Land,
    /// La scheda era già in un rientro o in un atterraggio: non si è cambiato niente.
    AlreadyReturning,
}

impl FallbackKind {
    /// Il modo da chiedere alla scheda, se ce n'è uno.
    fn mode(self) -> Option<FlightMode> {
        match self {
            FallbackKind::Rtl => Some(FlightMode::Rtl),
            FallbackKind::Land => Some(FlightMode::Land),
            FallbackKind::AlreadyReturning => None,
        }
    }
}

/// Il ripiego per la scheda `v`: la scheda già in un rientro o in un atterraggio non si
/// tocca, poi RTL con il GPS buono (fix 3D e casa), altrimenti Land. Lo usano l'attesa,
/// allo scadere, e il ripiego annunciato (`Supervisor::planned_fallback`): una regola sola.
pub fn fallback_for(v: &VehicleFacts) -> FallbackKind {
    if v.mode.is_some_and(returning) {
        FallbackKind::AlreadyReturning
    } else if v.gps_good {
        FallbackKind::Rtl
    } else {
        FallbackKind::Land
    }
}

/// Stato della procedura; la parola a schermo è `word()`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SafetyState {
    /// Joypad non attivato: niente flusso.
    Off,
    /// Attivato, scheda disarmata.
    Ready,
    /// Scheda armata, levette vive.
    Command,
    /// Joypad perso: levette neutre, conto alla rovescia in corso.
    Lost { since: Instant },
    /// Ripiego chiesto alla scheda.
    Fallback { since: Instant, kind: FallbackKind },
    /// Il joypad c'è ma il pilota non ha ripreso il comando: dopo una perdita, o dopo
    /// un'attivazione con la scheda armata. `kind` è `None` finché il ripiego non è stato chiesto.
    AwaitResume {
        since: Instant,
        kind: Option<FallbackKind>,
    },
    /// Ripresa del comando: le levette tornano vive da neutro.
    Ramp { start: Instant },
}

impl SafetyState {
    /// La parola che compare a schermo.
    pub fn word(&self) -> &'static str {
        match self {
            SafetyState::Off => "Spento",
            SafetyState::Ready => "Pronto",
            SafetyState::Command => "Comando",
            SafetyState::Lost { .. } => "Perso",
            SafetyState::Fallback { .. } => "Ripiego",
            SafetyState::AwaitResume { .. } => "Attesa ripresa",
            SafetyState::Ramp { .. } => "Rampa",
        }
    }
}

/// Fatti sulla scheda, tutti da MAVLink.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VehicleFacts {
    /// Collegamento `Connected`.
    pub link_up: bool,
    /// `None`: HEARTBEAT più vecchio di 1,5 s, cioè stato ignoto (vale come armata).
    pub armed: Option<bool>,
    /// `custom_mode` dell'ultimo HEARTBEAT.
    pub mode: Option<u32>,
    /// Fix 3D e home valida.
    pub gps_good: bool,
    /// Quota del decollo (`PILOT_TKO_ALT_M`), se c'è.
    pub takeoff_alt_m: Option<f32>,
    /// Il `system_status` dell'HEARTBEAT fresco, come `armed` (`None` con l'armamento
    /// ignoto): dice se è a terra (`VehicleFacts::on_ground`) e, se non lo dice, perché.
    pub system_status: Option<u8>,
}

impl VehicleFacts {
    /// A terra secondo il `system_status` (`flight::actions::on_ground`); `None`: non si
    /// sa.
    pub fn on_ground(&self) -> Option<bool> {
        on_ground(self.system_status)
    }
}

/// Tutto ciò che serve a un `tick`.
pub struct SafetyInputs<'a> {
    pub now: Instant,
    pub health: PadHealth,
    /// Levette già sagomate, pronte per MANUAL_CONTROL.
    pub shaped: ManualControl,
    /// Levette al centro.
    pub centred: bool,
    pub vehicle: VehicleFacts,
    pub actions: &'a [Action],
    pub intents: &'a [Intent],
    pub outcomes: &'a [(CommandId, CommandResult)],
    pub flight_blockers: &'a [String],
    pub bench_blockers: &'a [String],
    pub arm_blockers: &'a [String],
    /// Gli stessi blocchi dell'armamento senza quello delle levette al centro: valgono
    /// per l'armamento fuori centro della prova al banco, che salta solo quel controllo.
    pub arm_blockers_except_sticks: &'a [String],
    pub aux_allowed: &'a [u16],
}

/// Cosa fare in questo istante.
#[derive(Debug, Clone, PartialEq)]
pub struct SafetyOutput {
    /// MANUAL_CONTROL da mandare; `None` solo se il flusso può tacere.
    pub manual: Option<ManualControl>,
    pub commands: Vec<(CommandId, VehicleCommand)>,
    pub rumble: bool,
    pub notices: Vec<String>,
}

/// La macchina a stati della sicurezza.
pub struct Supervisor {
    state: SafetyState,
    activation: Option<Activation>,
    dry_run: bool,
    /// Il prossimo numero dei comandi: condiviso con chi manda comandi senza passare dal
    /// supervisore (i comandi diretti dello schermo, vedi `runtime`), così due
    /// comandi non hanno mai lo stesso numero.
    ids: Arc<AtomicU32>,
    /// Comando RTL del ripiego, finché se ne aspetta l'esito.
    rtl_id: Option<CommandId>,
    /// Comando Land del ripiego, finché se ne aspetta l'esito.
    land_id: Option<CommandId>,
    /// Ultimo invio del comando del ripiego.
    fallback_sent: Option<Instant>,
    /// Il comando del ripiego non è riuscito e va mandato di nuovo.
    fallback_retry: bool,
    /// Ultimo fallimento del ripiego già detto con un avviso: un nuovo invio che fallisce
    /// allo stesso modo non ripete l'avviso.
    fallback_noticed: Option<(FallbackKind, CommandResult)>,
    /// Comando Loiter della perdita, finché se ne aspetta l'esito.
    loiter_id: Option<CommandId>,
    /// Arm mandato dal supervisore, con l'istante dell'invio: finché un esito non lo
    /// smentisce o non passa `ARM_PENDING`, la scheda può essere armata anche se
    /// l'HEARTBEAT dice ancora il contrario.
    arm_pending: Option<(CommandId, Instant)>,
    last_rumble: Option<Instant>,
    /// Il ripiego che l'attesa sceglierebbe con i fatti della scheda dell'ultimo passo
    /// (`fallback_for`), `None` con il collegamento non `Connected`: la fascia lo mostra
    /// con il conto alla rovescia (`planned_fallback`).
    planned: Option<FallbackKind>,
    /// Il decollo chiesto dalla schermata di volo, fra Guided e NAV_TAKEOFF.
    takeoff: Option<ScreenTakeoff>,
    /// L'inizio del singhiozzo del joypad in corso in Comando o Rampa (`PAD_HICCUP_GRACE`).
    hiccup: Option<Instant>,
}

/// Un decollo dallo schermo in corso: il Guided mandato (`guided`) con l'istante
/// dell'ordine, la quota, e se la scheda l'ha già accettato. NAV_TAKEOFF parte solo con
/// l'ACK accettato e l'HEARTBEAT in Guided: un Guided perso (UDP) e rimandato non deve
/// arrivare dopo un NAV_TAKEOFF, che in AltHold o Loiter sarebbe un altro decollo.
#[derive(Debug, Clone, Copy, PartialEq)]
struct ScreenTakeoff {
    guided: CommandId,
    alt_m: f32,
    since: Instant,
    accepted: bool,
    /// Il runtime non ha mandato il Guided (`Supervisor::hold_guided`): un comando diretto
    /// arrivato dopo la lettura gli sta davanti, e la scheda non l'ha mai ricevuto.
    held: bool,
}

impl Default for Supervisor {
    fn default() -> Self {
        Self::new()
    }
}

/// L'inizio dell'avviso di «Arma fuori centro» (prova al banco, passo 2) rifiutato, seguito
/// da «: » e dal motivo: la scheda «Prova al banco» lo mostra accanto al pulsante del passo.
pub const BENCH_ARM_REFUSED: &str = "Armamento fuori centro rifiutato";
/// Il motivo di «Attiva» che non vale: il joypad è già attivato.
pub const ALREADY_ACTIVE: &str = "Il joypad è già attivato";
/// Il motivo di «Attiva» che non vale: il joypad non dà il segnale di vita.
pub const PAD_NOT_ALIVE: &str = "Non si attiva: il joypad non dà il segnale di vita";
/// I motivi di «Disattiva» che non vale.
pub const NOT_ACTIVE: &str = "Il joypad non è attivato";
pub const DEACTIVATE_ARM_PENDING: &str =
    "Non si disattiva: l'Arm appena mandato può aver armato la scheda";
pub const DEACTIVATE_ARMED: &str = "Non si disattiva con la scheda armata";
pub const DEACTIVATE_UNKNOWN: &str =
    "Non si disattiva: lo stato d'armamento non è noto e vale come armata";
/// I motivi della prova a secco che non si accende.
pub const DRY_RUN_NOT_IDLE: &str = "la prova a secco parte solo a joypad spento o pronto";
pub const DRY_RUN_NOT_DISARMED: &str =
    "la prova a secco parte solo con la scheda disarmata o scollegata";

/// I motivi di «Arma» e «Decolla» della schermata di volo che non passano
/// (`Supervisor::screen_arm_refusal`, `Supervisor::screen_takeoff_refusal`): corti, perché
/// stanno accanto ai pulsanti; il dettaglio dei controlli è nella pagina del joypad.
pub const SCREEN_NOT_FLYING: &str = "joypad non attivato per il volo";
pub const SCREEN_DRY_RUN: &str = "prova a secco in corso";
pub const SCREEN_RESUME_FIRST: &str = "prima riprendi il comando dal joypad";
pub const SCREEN_ARM_PENDING: &str = "Arm appena mandato, si aspetta la scheda";
pub const SCREEN_ALREADY_ARMED: &str = "già armato";
pub const SCREEN_ARMED_UNKNOWN: &str = "armamento non noto";
pub const SCREEN_ARM_BLOCKED: &str = "controlli prima del volo non superati (pagina Joypad)";
pub const SCREEN_TAKEOFF_ARM_FIRST: &str = "prima arma";
pub const SCREEN_TAKEOFF_FLYING: &str = "già in volo";
pub const SCREEN_NOT_IN_COMMAND: &str = "il joypad non ha il comando";
pub const SCREEN_TAKEOFF_PENDING: &str = "decollo già chiesto, si aspetta la scheda";
/// L'avviso di un «Decolla» con la quota fuori dai limiti del campo.
pub const SCREEN_TAKEOFF_ALT: &str = "Decollo rifiutato: quota fuori dai limiti";
/// La coda dell'avviso di un decollo annullato dopo il Guided accettato: la scheda resta
/// in Guided, a terra, e il modo lo sceglie il pilota.
pub const SCREEN_STAYS_GUIDED: &str =
    "la scheda resta in Guided: scegli un modo dal joypad o premi «Atterra»";
/// La coda dello stesso avviso con la scheda disarmata (dopo «Disarma», «Spegni i motori»
/// o un disarmo letto dall'HEARTBEAT): «Atterra» della pagina è spento, e non si consiglia.
pub const SCREEN_STAYS_GUIDED_DISARMED: &str =
    "la scheda resta in Guided, disarmata: scegli un modo dal joypad prima di armare di nuovo";
/// La coda dell'avviso di un decollo fatto cadere da un disarmo o da «Spegni i motori» con
/// il Guided partito ma senza risposta: il primo invio può essere arrivato alla scheda.
pub const SCREEN_MAY_BE_GUIDED_DISARMED: &str =
    "la scheda può essere in Guided, disarmata: scegli un modo dal joypad prima di armare di nuovo";
/// L'inizio dell'avviso di un decollo dallo schermo fatto cadere da un comando diretto del
/// pilota (un modo, «Atterra», il disarmo, «Spegni i motori») premuto dopo «Decolla»;
/// segue quale (`Interruption::words`).
pub const SCREEN_TAKEOFF_OVERRIDDEN: &str = "Decollo annullato: dopo «Decolla» hai chiesto";

/// Perché un'attivazione non vale (`Supervisor::activate`): lo stesso controllo per
/// l'intento e per il motivo pubblicato prima del clic.
enum NoActivation<'a> {
    Active,
    Blocked(&'a [String]),
    NotAlive,
}

impl NoActivation<'_> {
    /// L'avviso dell'intento rifiutato.
    fn notice(&self) -> String {
        match self {
            NoActivation::Active => ALREADY_ACTIVE.into(),
            NoActivation::Blocked(b) => format!("Non si attiva: {}", b.join("; ")),
            NoActivation::NotAlive => PAD_NOT_ALIVE.into(),
        }
    }

    /// Il motivo accanto al pulsante: il primo blocco.
    fn first(&self) -> String {
        match self {
            NoActivation::Blocked(b) => b.first().cloned().unwrap_or_default(),
            other => other.notice(),
        }
    }
}

/// Il motivo dell'attivazione rifiutata perché l'effetto confermato dal pilota non è più
/// quello di adesso (la scheda armata da un'altra parte, il modo o il GPS cambiati fra la
/// domanda e il giro dell'intento): non si manda niente che il pilota non ha confermato.
pub const EFFECT_CHANGED: &str =
    "Non si attiva: l'effetto dell'attivazione è cambiato; rileggilo e premi di nuovo";

/// Quello che l'ingresso con la scheda armata o d'armamento ignoto fa oltre a far partire
/// il flusso (punto 6 di Joypad_Sicurezza.md): l'attivazione, e la scheda armata senza
/// un Arm di G-Controller a joypad pronto. La stessa misura decide i comandi
/// (`Supervisor::enter_armed`) e le parole dette prima del clic (`text`), e viaggia
/// nell'intento come l'effetto confermato (`Intent::Activate`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ArmedEntry {
    /// Chiede anche Loiter (`asks_loiter`, mai con il modo ignoto).
    pub loiter: bool,
    /// Il ripiego allo scadere di `FALLBACK_AFTER` senza ripresa, con i fatti di adesso
    /// (`fallback_for`, la stessa regola dell'attesa allo scadere).
    pub fallback: FallbackKind,
}

impl ArmedEntry {
    /// Le parole dell'effetto prima del clic.
    pub fn text(&self) -> String {
        format!("Scheda armata o di stato ignoto: {}", self.sends())
    }

    /// I comandi, adesso e allo scadere dell'attesa, a parole.
    fn sends(&self) -> String {
        let now = if self.loiter {
            "Loiter e un disarmo normale"
        } else {
            "un disarmo normale"
        };
        let then = match self.fallback {
            FallbackKind::Rtl => "chiede RTL (Land se il GPS non è più buono o se RTL non riesce)",
            FallbackKind::Land => "chiede Land (RTL se il GPS torna buono)",
            FallbackKind::AlreadyReturning => {
                "lascia continuare il modo in corso (RTL o Land se cambia)"
            }
        };
        format!(
            "chiede {now} (la scheda lo accetta solo a terra) e tiene le levette al centro. \
             Senza «Riprendi il comando» entro {} s {then}",
            FALLBACK_AFTER.as_secs()
        )
    }
}

/// L'ingresso con la scheda armata o d'armamento ignoto (`armed != Some(false)`), con i
/// fatti della vista `i`; `None` con la scheda disarmata. L'unica copia della regola.
fn armed_entry(i: &SafetyInputs) -> Option<ArmedEntry> {
    (i.vehicle.armed != Some(false)).then(|| ArmedEntry {
        loiter: asks_loiter(i.vehicle.mode, LoiterIfModeUnknown::No),
        fallback: fallback_for(&i.vehicle),
    })
}

/// Se l'ingresso nella procedura di perdita chiede Loiter quando il modo è ignoto.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum LoiterIfModeUnknown {
    /// Perdita del joypad: il modo ignoto non è un rientro noto, si chiede Loiter.
    Yes,
    /// Attivazione su scheda armata o di stato ignoto: dopo un riavvio in volo la scheda
    /// può essere nel suo failsafe (RTL o Land), e un Loiter alla cieca lo fermerebbe.
    /// Solo il disarmo normale, che la scheda accetta a terra e rifiuta in volo.
    No,
}

/// L'ingresso nella procedura di perdita chiede Loiter con il modo `mode`. Un rientro o
/// un atterraggio continua, e Brake aspetta il ripiego. Anche in Loiter si chiede
/// Loiter: è innocuo e l'esito dice se la scheda lo tiene. Con il modo ignoto decide chi
/// chiama: vedi `LoiterIfModeUnknown`.
fn asks_loiter(mode: Option<u32>, unknown: LoiterIfModeUnknown) -> bool {
    match mode {
        None => unknown == LoiterIfModeUnknown::Yes,
        Some(m) => !returning(m) && m != FlightMode::Brake.number(),
    }
}

/// Esito che chiede una reazione per un cambio di modo della procedura (Loiter, RTL,
/// Land): rifiutato dalla scheda, senza risposta, mai partito o fermato da G-Controller
/// (silenzio della prova al banco, identità della scheda non confermata). Per l'Arm vale
/// `arm_ineffective`.
fn failed(result: CommandResult) -> bool {
    matches!(
        result,
        CommandResult::Rejected(_)
            | CommandResult::NoAck
            | CommandResult::NotRepeated
            | CommandResult::NotSent
            | CommandResult::Refused(_)
    )
}

/// Il comando non è mai arrivato alla scheda: collegamento non vivo, o fermato da
/// G-Controller con un motivo. Un ripiego così non dice niente della scheda: si rimanda
/// lo stesso, finché il motivo non cade.
fn never_reached(result: CommandResult) -> bool {
    matches!(result, CommandResult::NotSent | CommandResult::Refused(_))
}

/// Esito che dice con certezza che l'Arm non ha armato: rifiutato dalla scheda, o mai
/// partito (collegamento non vivo, o fermato da G-Controller: silenzio della prova al
/// banco, identità della scheda non confermata). `NoAck` no, perché anche gli ACK si
/// perdono: l'Arm in attesa scade con `ARM_PENDING`.
fn arm_ineffective(result: CommandResult) -> bool {
    matches!(
        result,
        CommandResult::Rejected(_) | CommandResult::NotSent | CommandResult::Refused(_)
    )
}

/// L'HEARTBEAT fresco dice Guided: la scheda resta in Guided anche se il decollo cade,
/// con l'ACK del Guided perso o mai arrivato (ri-revisione del task 32, N6).
fn in_guided(i: &SafetyInputs) -> bool {
    i.vehicle.mode == Some(GUIDED_MODE) && i.vehicle.system_status.is_some()
}

/// La coda dell'avviso di un decollo annullato con la scheda che resta in Guided: con la
/// scheda letta disarmata «Atterra» della pagina è spento, e non si consiglia (task 32,
/// giro 4, m2).
fn stays_guided(i: &SafetyInputs) -> &'static str {
    if i.vehicle.armed == Some(false) {
        SCREEN_STAYS_GUIDED_DISARMED
    } else {
        SCREEN_STAYS_GUIDED
    }
}

/// Come è fallito un comando, per gli avvisi. Un comando fermato da G-Controller dice il
/// suo motivo: non è mai un collegamento non vivo.
fn failure_words(result: CommandResult) -> String {
    match result {
        CommandResult::Rejected(_) => "rifiutato dalla scheda".into(),
        CommandResult::NoAck => "senza risposta dalla scheda".into(),
        CommandResult::NotRepeated => NOT_REPEATED.into(),
        CommandResult::Refused(r) => format!("rifiutato da G-Controller: {}", r.reason()),
        _ => "non partito, collegamento non vivo".into(),
    }
}

/// Il prossimo numero di comando da `ids`, da 1: lo 0 non si usa mai, nemmeno dopo il giro
/// dei numeri.
pub fn next_command_id(ids: &AtomicU32) -> CommandId {
    loop {
        let id = ids.fetch_add(1, Ordering::SeqCst);
        if id != 0 {
            return CommandId(id);
        }
    }
}

impl Supervisor {
    pub fn new() -> Self {
        Self::with_ids(Arc::new(AtomicU32::new(1)))
    }

    /// Un supervisore che prende i numeri dei comandi da `ids`, condivisi.
    pub fn with_ids(ids: Arc<AtomicU32>) -> Self {
        Self {
            state: SafetyState::Off,
            activation: None,
            dry_run: false,
            ids,
            rtl_id: None,
            land_id: None,
            fallback_sent: None,
            fallback_retry: false,
            fallback_noticed: None,
            loiter_id: None,
            arm_pending: None,
            last_rumble: None,
            planned: None,
            takeoff: None,
            hiccup: None,
        }
    }

    pub fn state(&self) -> &SafetyState {
        &self.state
    }

    /// Come è stato attivato il joypad, se lo è.
    pub fn activation(&self) -> Option<Activation> {
        self.activation
    }

    /// Prova a secco in corso: i gesti del joypad non fanno niente e il flusso tace.
    pub fn dry_run(&self) -> bool {
        self.dry_run
    }

    /// Un Arm mandato dal supervisore aspetta ancora la conferma (`ARM_PENDING`): la
    /// scheda può essere armata anche se l'HEARTBEAT la dice disarmata. Il runtime la
    /// conta come armata per i cambi della configurazione.
    pub fn arm_pending(&self) -> bool {
        self.arm_pending.is_some()
    }

    /// Tempo che manca al ripiego, finché il pilota non riprende il comando.
    pub fn countdown(&self, now: Instant) -> Option<Duration> {
        match self.state {
            SafetyState::Lost { since } | SafetyState::AwaitResume { since, kind: None } => {
                Some(FALLBACK_AFTER.saturating_sub(now.saturating_duration_since(since)))
            }
            _ => None,
        }
    }

    /// Il ripiego che partirà allo scadere del conto alla rovescia, se si sa: scelto da
    /// `fallback_for` con gli stessi fatti della scheda che userà l'attesa, all'ultimo
    /// passo. `None` fuori dall'attesa (nessun conto) e con il collegamento non
    /// `Connected`: i fatti della scheda sono vecchi e la scelta di allora non si sa.
    pub fn planned_fallback(&self) -> Option<FallbackKind> {
        match self.state {
            SafetyState::Lost { .. } | SafetyState::AwaitResume { kind: None, .. } => self.planned,
            _ => None,
        }
    }

    /// Un passo della procedura, nell'ordine fissato dalla spec.
    pub fn tick(&mut self, raw: &SafetyInputs) -> SafetyOutput {
        let mut out = SafetyOutput {
            manual: None,
            commands: Vec::new(),
            rumble: false,
            notices: Vec::new(),
        };
        self.apply_outcomes(raw, &mut out);
        self.apply_intents(raw, &mut out);
        let i = &self.view(raw);
        self.follow_board(i, &mut out);
        self.follow_health(i, &mut out);
        self.settle_dry_run(i, &mut out);
        self.apply_actions(i, &mut out);
        self.apply_timing(i, &mut out);
        self.advance_takeoff(i, &mut out);
        let i = &self.view(raw);
        self.planned = i.vehicle.link_up.then(|| fallback_for(&i.vehicle));
        out.manual = self.stream(i);
        self.periodic_rumble(i.now, &mut out);
        out
    }

    /// Gli ingressi come li vede la procedura: con un Arm in attesa, una scheda che
    /// l'HEARTBEAT dà disarmata ha uno stato ignoto (vale come armata).
    fn view<'a>(&self, raw: &SafetyInputs<'a>) -> SafetyInputs<'a> {
        let mut vehicle = raw.vehicle;
        if self.arm_pending.is_some() && vehicle.armed == Some(false) {
            vehicle.armed = None;
        }
        SafetyInputs { vehicle, ..*raw }
    }

    fn push(&mut self, out: &mut SafetyOutput, c: VehicleCommand) -> CommandId {
        let id = next_command_id(&self.ids);
        out.commands.push((id, c));
        id
    }

    /// `id` è un comando della procedura di perdita (Loiter della perdita, RTL o Land del
    /// ripiego) di cui si aspetta l'esito: i suoi fallimenti li dice il supervisore.
    pub fn procedure_command(&self, id: CommandId) -> bool {
        [self.loiter_id, self.rtl_id, self.land_id].contains(&Some(id))
    }

    /// La scheda seguita si è rivelata un'altra (cambio di UID o di sistema): il joypad si
    /// spegne qualunque sia lo stato d'armamento. La scheda nuova non è passata dal
    /// cancello, e il flusso verso il drone di prima è comunque perso: lì agisce il suo
    /// failsafe radio (livello 3 della spec). Il runtime lo dice al pilota.
    pub fn board_changed(&mut self) {
        self.switch_off();
    }

    /// Il joypad si spegne subito, qualunque sia lo stato d'armamento: il runtime lo
    /// chiede quando il joypad finto si trova con un collegamento che non è il simulatore
    /// (`RuntimeOptions::fake_pad`), dove il suo flusso non deve mai arrivare.
    pub fn switch_off_now(&mut self) {
        self.switch_off();
    }

    /// Il ripiego chiesto, mentre il pilota non ha ripreso il comando.
    fn fallback_kind(&self) -> Option<FallbackKind> {
        match self.state {
            SafetyState::Fallback { kind, .. }
            | SafetyState::AwaitResume {
                kind: Some(kind), ..
            } => Some(kind),
            _ => None,
        }
    }

    fn set_fallback_kind(&mut self, kind: FallbackKind) {
        match &mut self.state {
            SafetyState::Fallback { kind: k, .. }
            | SafetyState::AwaitResume { kind: Some(k), .. } => *k = kind,
            _ => {}
        }
    }

    /// Manda il comando del ripiego `kind` e ne segue l'esito.
    fn issue_fallback(&mut self, kind: FallbackKind, now: Instant, out: &mut SafetyOutput) {
        let Some(mode) = kind.mode() else {
            return;
        };
        let id = self.push(out, VehicleCommand::SetMode(mode));
        match kind {
            FallbackKind::Rtl => self.rtl_id = Some(id),
            _ => self.land_id = Some(id),
        }
        self.fallback_sent = Some(now);
        self.fallback_retry = false;
    }

    /// Dimentica i comandi del ripiego: la procedura è finita o il pilota ha ripreso.
    fn forget_fallback(&mut self) {
        self.rtl_id = None;
        self.land_id = None;
        self.fallback_sent = None;
        self.fallback_retry = false;
        self.fallback_noticed = None;
    }

    // Passo 1: esiti dei comandi del ripiego, della perdita e dell'armamento.
    fn apply_outcomes(&mut self, i: &SafetyInputs, out: &mut SafetyOutput) {
        if self
            .arm_pending
            .is_some_and(|(_, sent)| i.now.saturating_duration_since(sent) >= ARM_PENDING)
        {
            self.arm_pending = None;
        }
        for &(id, result) in i.outcomes {
            if arm_ineffective(result) && self.arm_pending.is_some_and(|(arm, _)| arm == id) {
                self.arm_pending = None;
            }
            if let Some(t) = self.takeoff.as_mut().filter(|t| t.guided == id) {
                if result == CommandResult::Accepted {
                    t.accepted = true;
                } else {
                    self.takeoff = None;
                    let how = match result {
                        CommandResult::Superseded => "sostituito da un altro modo".into(),
                        other => failure_words(other),
                    };
                    out.notices.push(if in_guided(i) {
                        format!("Decollo annullato: Guided {how}; {}", stays_guided(i))
                    } else {
                        format!("Decollo annullato: Guided {how}")
                    });
                }
            }
            if !failed(result) {
                continue;
            }
            if self.loiter_id == Some(id) {
                self.loiter_id = None;
                out.notices.push(match result {
                    CommandResult::Rejected(_) => {
                        "Loiter rifiutato dalla scheda, resta nel modo attuale".into()
                    }
                    CommandResult::NoAck => {
                        "Loiter rifiutato: la scheda non ha risposto, resta nel modo attuale".into()
                    }
                    CommandResult::Refused(_) => format!(
                        "Loiter {}: la scheda resta nel modo attuale",
                        failure_words(result)
                    ),
                    _ => "Loiter non partito (collegamento non vivo): la scheda resta nel modo attuale"
                        .into(),
                });
            }
            if self.rtl_id == Some(id) {
                self.rtl_id = None;
                self.fallback_failed(FallbackKind::Rtl, result, i, out);
            }
            if self.land_id == Some(id) {
                self.land_id = None;
                self.fallback_failed(FallbackKind::Land, result, i, out);
            }
        }
    }

    /// Il comando del ripiego `asked` non ha avuto effetto. Conta solo mentre quel ripiego
    /// è in corso: dopo la ripresa il pilota ha deciso.
    fn fallback_failed(
        &mut self,
        asked: FallbackKind,
        result: CommandResult,
        i: &SafetyInputs,
        out: &mut SafetyOutput,
    ) {
        if self.fallback_kind() != Some(asked) {
            return;
        }
        let name = match asked {
            FallbackKind::Rtl => "RTL",
            _ => "Land",
        };
        let how = failure_words(result);
        if i.vehicle.mode.is_some_and(returning) {
            // La scheda rientra o atterra già (per esempio un ACK perso): si lascia fare.
            out.notices.push(format!(
                "{name} {how}, ma la scheda è già in un rientro o in un atterraggio"
            ));
            return;
        }
        if asked == FallbackKind::Rtl && !never_reached(result) {
            // L'ultima parola è della scheda: RTL rifiutato o senza risposta, si atterra.
            self.set_fallback_kind(FallbackKind::Land);
            self.issue_fallback(FallbackKind::Land, i.now, out);
            out.notices.push(format!("{name} {how}: chiesto Land"));
        } else {
            self.fallback_retry = true;
            // Un avviso al primo fallimento e quando l'esito cambia, non a ogni nuovo invio.
            if self.fallback_noticed != Some((asked, result)) {
                self.fallback_noticed = Some((asked, result));
                out.notices.push(format!("{name} {how}: si riprova"));
            }
        }
    }

    // Passo 2: intenti dallo schermo. La vista si ricalcola a ogni intento, perché un
    // intento (l'armamento fuori centro) può lasciare un Arm in attesa.
    fn apply_intents(&mut self, raw: &SafetyInputs, out: &mut SafetyOutput) {
        for intent in raw.intents {
            let i = &self.view(raw);
            match *intent {
                Intent::Activate(k, confirmed) => self.activate(k, confirmed, i, out),
                Intent::Deactivate => match self.deactivate_refusal(i) {
                    None => self.switch_off(),
                    Some(why) => out.notices.push(why.into()),
                },
                Intent::Kill => {
                    self.takeoff = None;
                    self.push(out, VehicleCommand::ForceDisarm);
                }
                Intent::SetMode(m) => {
                    self.takeoff = None;
                    self.push(out, VehicleCommand::SetMode(m));
                }
                // Parte dalla maniglia (`PilotHandle::send`), mai da qui: come `SetMode`, il
                // giro la vede come comando diretto (`Msg::Sent`).
                Intent::ScreenMode(_) => {}
                Intent::Disarm => {
                    self.takeoff = None;
                    self.push(out, VehicleCommand::Disarm);
                }
                Intent::Arm => match self.screen_arm_refusal_in(i) {
                    None => self.send_arm(i.now, out),
                    Some(why) => out.notices.push(format!("Arma rifiutato: {why}")),
                },
                Intent::GuidedTakeoff { alt_dm } => self.screen_takeoff(alt_dm, i, out),
                Intent::Resume => self.resume(i, out),
                Intent::DryRun(false) => self.dry_run = false,
                Intent::DryRun(true) => match self.dry_run_refusal(i) {
                    None => self.dry_run = true,
                    Some(why) => out.notices.push(format!("Prova a secco rifiutata: {why}")),
                },
                Intent::BenchArmOffCentre => self.bench_arm_off_centre(i, out),
                // Cose del runtime: non toccano la procedura.
                Intent::ConfirmPropsOff(_)
                | Intent::BenchStopStream
                | Intent::BenchMuteAll
                | Intent::BenchStallReader
                | Intent::ConfigChanged => {}
            }
        }
    }

    /// Perché l'attivazione `k` non vale con gli ingressi `i` (già nella vista).
    fn activation_refusal<'a>(
        &self,
        k: Activation,
        i: &SafetyInputs<'a>,
    ) -> Option<NoActivation<'a>> {
        let blockers = match k {
            Activation::Flight => i.flight_blockers,
            Activation::Bench => i.bench_blockers,
        };
        if self.state != SafetyState::Off {
            Some(NoActivation::Active)
        } else if !blockers.is_empty() {
            Some(NoActivation::Blocked(blockers))
        } else if i.health != PadHealth::Alive {
            Some(NoActivation::NotAlive)
        } else {
            None
        }
    }

    /// Perché «Disattiva» non vale con gli ingressi `i` (già nella vista): lo stesso
    /// controllo per l'intento e per il motivo pubblicato prima del clic.
    fn deactivate_refusal(&self, i: &SafetyInputs) -> Option<&'static str> {
        if self.activation.is_none() {
            return Some(NOT_ACTIVE);
        }
        if self.arm_pending.is_some() {
            return Some(DEACTIVATE_ARM_PENDING);
        }
        match i.vehicle.armed {
            Some(false) => None,
            Some(true) => Some(DEACTIVATE_ARMED),
            None => Some(DEACTIVATE_UNKNOWN),
        }
    }

    /// Perché la prova a secco non si accende: solo a joypad spento o pronto, con la scheda
    /// letta disarmata o senza collegamento.
    fn dry_run_refusal(&self, i: &SafetyInputs) -> Option<&'static str> {
        if !matches!(self.state, SafetyState::Off | SafetyState::Ready) {
            Some(DRY_RUN_NOT_IDLE)
        } else if i.vehicle.link_up && i.vehicle.armed != Some(false) {
            Some(DRY_RUN_NOT_DISARMED)
        } else {
            None
        }
    }

    /// Perché la prova a secco adesso non si accenderebbe, a parole: lo stesso controllo
    /// dell'intento `DryRun(true)`; `None` se si accende.
    pub fn dry_run_blocker(&self, raw: &SafetyInputs) -> Option<&'static str> {
        self.dry_run_refusal(&self.view(raw))
    }

    /// Il pilota ha mandato un comando dalla maniglia (`what`: un modo, il Land, il disarmo,
    /// «Spegni i motori»): il decollo dallo schermo in attesa di Guided cade, con l'avviso
    /// da dire (`None` senza un decollo in attesa). Il comando del pilota arriva alla scheda
    /// dopo ogni Guided partito (`runtime`, invii): un modo o il Land la portano fuori da
    /// Guided. Un disarmo o «Spegni i motori» chiudono nel worker il Guided ancora aperto,
    /// che non si ripete più; con il Guided già accettato o l'HEARTBEAT fresco in Guided
    /// (`guided`) la scheda resta in Guided, disarmata, e con il Guided partito senza
    /// risposta può esserlo, perché il primo invio può esserle arrivato: l'avviso lo dice
    /// con che cosa fare, senza «Atterra», spento a scheda disarmata. Con il Guided
    /// trattenuto dal runtime (`hold_guided`) la scheda non l'ha ricevuto (task 32, giro 3,
    /// M2; giro 4, m2 e m3).
    pub fn drop_screen_takeoff(&mut self, what: Interruption, guided: bool) -> Option<String> {
        let t = self.takeoff.take()?;
        let words = format!("{SCREEN_TAKEOFF_OVERRIDDEN} {}", what.words());
        let tail = match what {
            Interruption::Mode | Interruption::Land => None,
            Interruption::Disarm | Interruption::Kill => {
                if t.accepted || guided {
                    Some(SCREEN_STAYS_GUIDED_DISARMED)
                } else if !t.held {
                    Some(SCREEN_MAY_BE_GUIDED_DISARMED)
                } else {
                    None
                }
            }
            // Non arrivano dalla maniglia; se arrivassero, la scheda resterebbe armata.
            Interruption::Arm | Interruption::Aux => {
                (t.accepted || guided).then_some(SCREEN_STAYS_GUIDED)
            }
        };
        Some(match tail {
            Some(tail) => format!("{words}; {tail}"),
            None => words,
        })
    }

    /// Il Guided `id` del decollo dallo schermo non è partito (il runtime l'ha trattenuto
    /// per un comando diretto arrivato dopo la lettura): la scheda non l'ha ricevuto.
    pub fn hold_guided(&mut self, id: CommandId) {
        if let Some(t) = self.takeoff.as_mut().filter(|t| t.guided == id) {
            t.held = true;
        }
    }

    /// Perché «Arma» della schermata di volo adesso non varrebbe, a parole; `None` se
    /// l'intento passa. Lo stesso controllo dell'intento (`Intent::Arm`): il runtime lo
    /// pubblica dopo ogni giro, prima del clic.
    pub fn screen_arm_refusal(&self, raw: &SafetyInputs) -> Option<&'static str> {
        self.screen_arm_refusal_in(&self.view(raw))
    }

    /// Perché «Decolla» della schermata di volo adesso non varrebbe, a parole (la quota
    /// la controlla l'intento); `None` se passa.
    pub fn screen_takeoff_refusal(&self, raw: &SafetyInputs) -> Option<&'static str> {
        self.screen_takeoff_refusal_in(&self.view(raw))
    }

    /// Perché il selettore «Modo» della schermata di volo adesso non varrebbe, a parole;
    /// `None` se un modo dallo schermo vale (task 36). È il controllo del gesto del modo
    /// del joypad (passo 5: attivato, fuori dalla prova a secco, comando in mano, non da
    /// riprendere), stretto come «Arma» e «Decolla» all'attivazione per il volo. Il modo
    /// parte poi dalla maniglia (`PilotHandle::send`, `Intent::SetMode`) come i modi della
    /// fascia e «Atterra»: questo motivo spegne il selettore, non è un cancello del comando.
    pub fn screen_mode_refusal(&self) -> Option<&'static str> {
        self.screen_common_refusal()
    }

    /// Il joypad prende i comandi dello schermo che avviano i motori solo attivato per il
    /// volo, fuori dalla prova a secco e con il comando in mano (non da riprendere).
    fn screen_common_refusal(&self) -> Option<&'static str> {
        if self.activation != Some(Activation::Flight) {
            Some(SCREEN_NOT_FLYING)
        } else if self.dry_run {
            Some(SCREEN_DRY_RUN)
        } else if matches!(
            self.state,
            SafetyState::Lost { .. }
                | SafetyState::Fallback { .. }
                | SafetyState::AwaitResume { .. }
        ) {
            Some(SCREEN_RESUME_FIRST)
        } else {
            None
        }
    }

    /// «Arma»: il ramo dell'armamento di «Arma / disarma» del joypad, con i suoi blocchi
    /// (`arm_blockers`, i controlli prima del volo) e l'Arm in attesa.
    fn screen_arm_refusal_in(&self, i: &SafetyInputs) -> Option<&'static str> {
        if let Some(why) = self.screen_common_refusal() {
            return Some(why);
        }
        if self.arm_pending.is_some() {
            return Some(SCREEN_ARM_PENDING);
        }
        match i.vehicle.armed {
            None => Some(SCREEN_ARMED_UNKNOWN),
            Some(true) => Some(SCREEN_ALREADY_ARMED),
            Some(false) if !i.arm_blockers.is_empty() => Some(SCREEN_ARM_BLOCKED),
            Some(false) => None,
        }
    }

    /// «Decolla»: joypad in comando (`Command` o `Ramp`, vivo: lo stesso controllo di
    /// `advance_takeoff`), scheda armata e a terra, nessun decollo già chiesto. Mai un
    /// Arm: da disarmata si arma prima, con «Arma». Il suolo non noto dice perché
    /// (`flight::actions::ground_unknown_words`: un failsafe, l'avvio della scheda).
    fn screen_takeoff_refusal_in(&self, i: &SafetyInputs) -> Option<&'static str> {
        if let Some(why) = self.screen_common_refusal() {
            return Some(why);
        }
        if self.takeoff.is_some() {
            return Some(SCREEN_TAKEOFF_PENDING);
        }
        match (i.vehicle.armed, i.vehicle.on_ground()) {
            (None, _) => Some(SCREEN_ARMED_UNKNOWN),
            (Some(false), _) => Some(SCREEN_TAKEOFF_ARM_FIRST),
            (Some(true), None) => Some(ground_unknown_words(i.vehicle.system_status)),
            (Some(true), Some(false)) => Some(SCREEN_TAKEOFF_FLYING),
            (Some(true), Some(true)) if !self.in_command(i) => Some(SCREEN_NOT_IN_COMMAND),
            (Some(true), Some(true)) => None,
        }
    }

    /// Il joypad ha il comando per il decollo dallo schermo: attivato per il volo, fuori
    /// dalla prova a secco, in `Command` o `Ramp` e vivo.
    fn in_command(&self, i: &SafetyInputs) -> bool {
        self.activation == Some(Activation::Flight)
            && !self.dry_run
            && matches!(self.state, SafetyState::Command | SafetyState::Ramp { .. })
            && i.health == PadHealth::Alive
    }

    /// Il decollo dallo schermo alla quota `alt_dm` (decimetri): Guided adesso,
    /// NAV_TAKEOFF quando la scheda lo conferma (`advance_takeoff`).
    fn screen_takeoff(&mut self, alt_dm: u16, i: &SafetyInputs, out: &mut SafetyOutput) {
        let Some(alt_m) = takeoff_alt(f32::from(alt_dm) / 10.0) else {
            out.notices.push(SCREEN_TAKEOFF_ALT.into());
            return;
        };
        if let Some(why) = self.screen_takeoff_refusal_in(i) {
            out.notices.push(format!("Decolla rifiutato: {why}"));
            return;
        }
        let guided = self.push(out, VehicleCommand::Guided);
        self.takeoff = Some(ScreenTakeoff {
            guided,
            alt_m,
            since: i.now,
            accepted: false,
            held: false,
        });
    }

    /// Il decollo dallo schermo dopo il Guided: cade se il pilota non ha più il comando,
    /// se la scheda non è più armata e a terra o se Guided non arriva entro
    /// `TAKEOFF_GUIDED_WAIT`; parte con l'ACK accettato e l'HEARTBEAT in Guided.
    fn advance_takeoff(&mut self, i: &SafetyInputs, out: &mut SafetyOutput) {
        let Some(t) = self.takeoff else {
            return;
        };
        let why = if !self.in_command(i) {
            Some("il joypad non ha più il comando")
        } else if i.vehicle.armed != Some(true) {
            Some("la scheda non risulta armata")
        } else if i.vehicle.on_ground() != Some(true) {
            Some("la scheda non risulta a terra")
        } else if t.accepted && i.vehicle.mode == Some(GUIDED_MODE) {
            self.takeoff = None;
            self.push(
                out,
                VehicleCommand::Takeoff {
                    alt_m: t.alt_m,
                    after_guided: true,
                },
            );
            return;
        } else if i.now.saturating_duration_since(t.since) >= TAKEOFF_GUIDED_WAIT {
            Some(if in_guided(i) {
                "Guided senza risposta dalla scheda"
            } else {
                "la scheda non è passata in Guided"
            })
        } else {
            None
        };
        if let Some(why) = why {
            self.takeoff = None;
            out.notices.push(if t.accepted || in_guided(i) {
                format!("Decollo annullato: {why}; {}", stays_guided(i))
            } else {
                format!("Decollo annullato: {why}")
            });
        }
    }

    /// Perché l'attivazione `k` adesso non varrebbe, a parole (il primo blocco); `None`
    /// se l'intento passa. Lo stesso controllo dell'intento: il runtime lo pubblica dopo
    /// ogni giro, prima del clic.
    pub fn activate_blocker(&self, k: Activation, raw: &SafetyInputs) -> Option<String> {
        self.activation_refusal(k, &self.view(raw))
            .map(|r| r.first())
    }

    /// Quello che l'attivazione `k` farebbe oltre a far partire il flusso (`ArmedEntry`,
    /// con le sue parole): solo con la scheda armata o d'armamento ignoto. `None` senza
    /// effetto o con l'attivazione che non vale. La pagina lo rimanda nell'intento come
    /// l'effetto confermato.
    pub fn activate_effect(&self, k: Activation, raw: &SafetyInputs) -> Option<ArmedEntry> {
        let i = &self.view(raw);
        if self.activation_refusal(k, i).is_some() {
            return None;
        }
        armed_entry(i)
    }

    /// Perché «Disattiva» adesso non varrebbe, a parole; `None` se l'intento passa.
    pub fn deactivate_blocker(&self, raw: &SafetyInputs) -> Option<&'static str> {
        self.deactivate_refusal(&self.view(raw))
    }

    /// L'attivazione `k` con l'effetto `confirmed` che il pilota ha visto e confermato
    /// (`None`: nessun effetto detto). Se l'effetto di adesso è un altro non si manda
    /// niente: lo dice `EFFECT_CHANGED`.
    fn activate(
        &mut self,
        k: Activation,
        confirmed: Option<ArmedEntry>,
        i: &SafetyInputs,
        out: &mut SafetyOutput,
    ) {
        if let Some(no) = self.activation_refusal(k, i) {
            out.notices.push(no.notice());
            return;
        }
        let entry = armed_entry(i);
        if entry != confirmed {
            out.notices.push(EFFECT_CHANGED.into());
            return;
        }
        self.activation = Some(k);
        match entry {
            // Scheda armata o di stato ignoto, per esempio dopo un riavvio di G-Controller
            // in volo: è come un joypad tornato dopo una perdita. Stessi comandi d'ingresso
            // della perdita, salvo il Loiter a modo ignoto (`LoiterIfModeUnknown::No`), e le
            // levette tornano vive solo con il gesto e al centro.
            Some(e) => {
                self.enter_armed(e, i, out);
                out.notices.push(format!("Joypad attivato. {}", e.text()));
            }
            None => self.state = SafetyState::Ready,
        }
    }

    /// L'ingresso `e` con la scheda armata o d'armamento ignoto: l'attesa della ripresa,
    /// con il conto alla rovescia del ripiego da adesso, e i comandi d'ingresso di `e`.
    fn enter_armed(&mut self, e: ArmedEntry, i: &SafetyInputs, out: &mut SafetyOutput) {
        self.begin_loss(
            SafetyState::AwaitResume {
                since: i.now,
                kind: None,
            },
            e.loiter,
            i,
            out,
        );
    }

    // Armamento con una levetta fuori centro: è la prova 2 al banco, che la scheda deve
    // rifiutare. Salta solo il controllo delle levette al centro; ogni altro blocco
    // dell'armamento vale. Solo al banco, fuori dalla prova a secco, a joypad pronto e
    // vivo, a scheda disarmata e con le levette davvero fuori centro.
    fn bench_arm_off_centre(&mut self, i: &SafetyInputs, out: &mut SafetyOutput) {
        let refusal =
            if self.activation != Some(Activation::Bench) || self.state != SafetyState::Ready {
                Some("solo con il joypad attivato al banco e pronto".to_string())
            } else if self.dry_run {
                Some("prova a secco in corso".into())
            } else if i.vehicle.armed != Some(false) {
                Some("la scheda non risulta disarmata".into())
            } else if i.health != PadHealth::Alive {
                Some("il joypad non dà il segnale di vita".into())
            } else if i.centred {
                Some("le levette sono al centro".into())
            } else if !i.arm_blockers_except_sticks.is_empty() {
                Some(i.arm_blockers_except_sticks.join("; "))
            } else {
                None
            };
        match refusal {
            Some(why) => out.notices.push(format!("{BENCH_ARM_REFUSED}: {why}")),
            None => self.send_arm(i.now, out),
        }
    }

    /// L'Arm `id` non è partito (il runtime l'ha trattenuto per un comando diretto arrivato
    /// dopo la lettura): non si aspetta più il suo esito.
    pub fn forget_arm(&mut self, id: CommandId) {
        if self.arm_pending.is_some_and(|(arm, _)| arm == id) {
            self.arm_pending = None;
        }
    }

    fn send_arm(&mut self, now: Instant, out: &mut SafetyOutput) {
        let id = self.push(out, VehicleCommand::Arm);
        self.arm_pending = Some((id, now));
    }

    fn switch_off(&mut self) {
        self.state = SafetyState::Off;
        self.activation = None;
        self.dry_run = false;
        self.forget_fallback();
        self.loiter_id = None;
        self.arm_pending = None;
        self.takeoff = None;
        self.hiccup = None;
    }

    // «Riprendi il comando»: solo da AwaitResume, a joypad vivo e con le levette al centro.
    fn resume(&mut self, i: &SafetyInputs, out: &mut SafetyOutput) {
        if !matches!(self.state, SafetyState::AwaitResume { .. }) {
            return;
        }
        if i.health != PadHealth::Alive {
            out.notices
                .push("Il joypad non dà il segnale di vita: comando non ripreso".into());
        } else if !i.centred {
            out.notices.push("Levette non al centro".into());
        } else {
            self.state = SafetyState::Ramp { start: i.now };
            self.forget_fallback();
        }
    }

    // Passo 3: la scheda decide fra Pronto e le altre fasi.
    fn follow_board(&mut self, i: &SafetyInputs, out: &mut SafetyOutput) {
        let armed = i.vehicle.armed;
        // L'Arm in attesa è il nostro: deciso prima di dimenticarlo.
        let ours = self.arm_pending.is_some();
        if armed == Some(true) {
            // L'HEARTBEAT dice armata: l'Arm non va più seguito.
            self.arm_pending = None;
        }
        match (armed, self.state) {
            (
                Some(false),
                SafetyState::Command
                | SafetyState::Lost { .. }
                | SafetyState::Fallback { .. }
                | SafetyState::AwaitResume { .. }
                | SafetyState::Ramp { .. },
            ) => {
                self.state = SafetyState::Ready;
                self.forget_fallback();
                self.loiter_id = None;
            }
            (Some(true), SafetyState::Ready) => {
                if !ours {
                    // Armata senza un Arm di G-Controller (un'altra stazione, il timone
                    // della scheda, un Arm la cui attesa è scaduta): come un'attivazione su
                    // una scheda armata (spec, livello 2, punto 6). Levette neutre, gli
                    // stessi comandi d'ingresso, e il comando solo con il gesto al centro.
                    if let Some(e) = armed_entry(i) {
                        self.enter_armed(e, i, out);
                        out.notices.push(format!(
                            "Scheda armata senza un Arm di G-Controller: {}",
                            e.sends()
                        ));
                    }
                } else if i.health == PadHealth::Alive {
                    self.state = SafetyState::Command;
                } else {
                    self.enter_lost(i, out);
                }
            }
            _ => {}
        }
    }

    // Passo 4: la salute del joypad.
    fn follow_health(&mut self, i: &SafetyInputs, out: &mut SafetyOutput) {
        let alive = i.health == PadHealth::Alive;
        if !matches!(self.state, SafetyState::Command | SafetyState::Ramp { .. }) {
            self.hiccup = None;
        }
        match self.state {
            SafetyState::Command | SafetyState::Ramp { .. } if !alive => {
                // Un singhiozzo (fotografia vecchia o muta) entro `PAD_HICCUP_GRACE` non è
                // una perdita: flusso neutro e si aspetta (`stream`).
                // Solo in volo con il joypad attivato per il volo: a terra (e al banco, che
                // misura la perdita) il disarmo subito non costa niente.
                let hiccup = matches!(i.health, PadHealth::Stale | PadHealth::Silent)
                    && self.activation == Some(Activation::Flight)
                    && i.vehicle.on_ground() != Some(true);
                let since = *self.hiccup.get_or_insert(i.now);
                if !hiccup || i.now.saturating_duration_since(since) >= PAD_HICCUP_GRACE {
                    self.hiccup = None;
                    self.enter_lost(i, out);
                }
            }
            SafetyState::Command | SafetyState::Ramp { .. } if self.hiccup.is_some() => {
                // Il joypad è tornato da solo: il comando riparte dal neutro con la rampa.
                self.hiccup = None;
                self.state = SafetyState::Ramp { start: i.now };
            }
            // In Pronto con lo stato ignoto (anche dopo un Arm) la scheda può essere armata.
            SafetyState::Ready if !alive && i.vehicle.armed != Some(false) => {
                self.enter_lost(i, out)
            }
            SafetyState::Lost { since } if alive => {
                self.state = SafetyState::AwaitResume { since, kind: None };
            }
            SafetyState::Fallback { since, kind } if alive => {
                self.state = SafetyState::AwaitResume {
                    since,
                    kind: Some(kind),
                };
            }
            SafetyState::AwaitResume { since, kind } if !alive => {
                self.state = match kind {
                    None => SafetyState::Lost { since },
                    Some(kind) => SafetyState::Fallback { since, kind },
                };
            }
            _ => {}
        }
    }

    /// Perdita del joypad con la scheda non disarmata.
    fn enter_lost(&mut self, i: &SafetyInputs, out: &mut SafetyOutput) {
        self.begin_loss(
            SafetyState::Lost { since: i.now },
            asks_loiter(i.vehicle.mode, LoiterIfModeUnknown::Yes),
            i,
            out,
        );
    }

    /// Ingresso nella procedura di perdita, nello stato `state` (Perso, o Attesa ripresa
    /// per un'attivazione su scheda armata): neutro, Loiter se `ask_loiter`, disarmo,
    /// vibrazione.
    fn begin_loss(
        &mut self,
        state: SafetyState,
        ask_loiter: bool,
        i: &SafetyInputs,
        out: &mut SafetyOutput,
    ) {
        self.state = state;
        self.forget_fallback();
        self.loiter_id = None;
        if ask_loiter {
            self.loiter_id = Some(self.push(out, VehicleCommand::SetMode(FlightMode::Loiter)));
        }
        if i.vehicle.armed != Some(false) {
            // Il disarmo normale (MAV_CMD_COMPONENT_ARM_DISARM, param2 = 0, senza 21196),
            // mai quello forzato: ArduCopter lo rifiuta in volo in ogni modo di volo.
            // Verificato su ArduPilot master (da4c631, 03/12/2026):
            // `GCS_MAVLINK::handle_command_component_arm_disarm` (GCS_Common.cpp; il
            // COMMAND_LONG ci arriva da `try_command_long_as_command_int`) chiama
            // `disarm(Method::MAVLINK, do_disarm_checks = !forced)`, con `forced` solo per
            // param2 = 21196; `AP_Arming_Copter::disarm` (AP_Arming_Copter.cpp) rende false
            // con `do_disarm_checks && method_is_GCS(method) && !copter.ap.land_complete`,
            // un controllo che non guarda il modo di volo. ArduCopter non sostituisce il
            // gestore (GCS_MAVLink_Copter.cpp).
            self.push(out, VehicleCommand::Disarm);
        }
        out.rumble = true;
        self.last_rumble = Some(i.now);
    }

    // La prova a secco vale solo in Spento o Pronto, a scheda disarmata o scollegata.
    fn settle_dry_run(&mut self, i: &SafetyInputs, out: &mut SafetyOutput) {
        if !self.dry_run {
            return;
        }
        let idle = matches!(self.state, SafetyState::Off | SafetyState::Ready);
        if !idle || (i.vehicle.link_up && i.vehicle.armed != Some(false)) {
            self.dry_run = false;
            out.notices
                .push("Prova a secco finita: la scheda non risulta disarmata".into());
        }
    }

    // Passo 5: azioni del joypad.
    fn apply_actions(&mut self, i: &SafetyInputs, out: &mut SafetyOutput) {
        if self.state == SafetyState::Off || self.dry_run {
            return;
        }
        let must_resume = matches!(
            self.state,
            SafetyState::Lost { .. }
                | SafetyState::Fallback { .. }
                | SafetyState::AwaitResume { .. }
        );
        for action in i.actions {
            // Fra Guided e NAV_TAKEOFF decide il pilota: ogni sua azione di volo ferma il
            // decollo dallo schermo.
            if !matches!(action, Action::DriveToggle | Action::Aux { .. }) {
                self.takeoff = None;
            }
            match action {
                Action::Kill => {
                    self.push(out, VehicleCommand::ForceDisarm);
                }
                Action::Resume => self.resume(i, out),
                // Il disarmo si deve sempre poter dare, anche prima di riprendere il
                // comando (decisione del proprietario, 07/12/2026): «Arma / disarma» passa
                // anche qui, e da qui può solo disarmare (`arm_disarm`).
                Action::ArmDisarm => self.arm_disarm(i, out),
                _ if must_resume => out.notices.push("Prima riprendi il comando".into()),
                Action::Mode(m) => {
                    self.push(out, VehicleCommand::SetMode(*m));
                }
                Action::Takeoff => self.takeoff(i, out),
                Action::Aux { function, position } => {
                    self.aux(*function, *position, i.aux_allowed, out)
                }
                // Lo gestisce il runtime.
                Action::DriveToggle => {}
            }
        }
    }

    /// «Arma / disarma». Arma solo con la scheda letta disarmata, che a questo punto vuol
    /// dire Pronto (`follow_board` riporta in Pronto ogni fase su una scheda disarmata), e
    /// senza blocchi dell'armamento. Con la scheda armata o di stato ignoto (anche con il
    /// nostro Arm in attesa, `view`) manda il disarmo normale in ogni fase, prima della
    /// ripresa del comando compresa: il disarmo si deve sempre poter dare (decisione del
    /// proprietario, 07/12/2026). È MAV_CMD_COMPONENT_ARM_DISARM con param2 = 0, mai il
    /// 21196 di «Spegni i motori»: in volo la scheda lo rifiuta (`begin_loss`), a terra
    /// ferma i motori. Su una scheda già disarmata non fa niente.
    fn arm_disarm(&mut self, i: &SafetyInputs, out: &mut SafetyOutput) {
        match i.vehicle.armed {
            Some(false) if i.arm_blockers.is_empty() => self.send_arm(i.now, out),
            Some(false) => out
                .notices
                .push(format!("Non si arma: {}", i.arm_blockers.join("; "))),
            Some(true) | None => {
                self.push(out, VehicleCommand::Disarm);
            }
        }
    }

    fn takeoff(&mut self, i: &SafetyInputs, out: &mut SafetyOutput) {
        let v = &i.vehicle;
        let in_pilot_mode = v.mode.is_some_and(|m| PILOT_MODES.contains(&m));
        let alt_m = v.takeoff_alt_m.filter(|a| a.is_finite() && *a > 0.0);
        match (v.armed, in_pilot_mode, alt_m) {
            (Some(true), true, Some(alt_m)) => {
                self.push(
                    out,
                    VehicleCommand::Takeoff {
                        alt_m,
                        after_guided: false,
                    },
                );
            }
            (Some(true), true, None) => out
                .notices
                .push("Decollo non disponibile: quota del decollo non impostata".into()),
            (Some(true), false, _) => out
                .notices
                .push("Decollo solo in AltHold, Loiter o PosHold".into()),
            _ => out.notices.push("Decollo solo con la scheda armata".into()),
        }
    }

    fn aux(
        &mut self,
        function: u16,
        position: AuxPosition,
        allowed: &[u16],
        out: &mut SafetyOutput,
    ) {
        if allowed.contains(&function) {
            self.push(out, VehicleCommand::Aux { function, position });
        } else {
            out.notices
                .push(format!("Funzione ausiliaria {function} non permessa"));
        }
    }

    // Passo 6: tempi.
    fn apply_timing(&mut self, i: &SafetyInputs, out: &mut SafetyOutput) {
        match self.state {
            SafetyState::Lost { since } | SafetyState::AwaitResume { since, kind: None }
                if i.now.saturating_duration_since(since) >= FALLBACK_AFTER =>
            {
                let kind = fallback_for(&i.vehicle);
                self.issue_fallback(kind, i.now, out);
                self.state = if matches!(self.state, SafetyState::Lost { .. }) {
                    SafetyState::Fallback { since, kind }
                } else {
                    SafetyState::AwaitResume {
                        since,
                        kind: Some(kind),
                    }
                };
            }
            SafetyState::Ramp { start }
                if i.now.saturating_duration_since(start) >= RESUME_RAMP =>
            {
                self.state = SafetyState::Command;
            }
            _ => {}
        }
        self.retry_fallback(i, out);
    }

    // Il comando del ripiego non riuscito si rimanda, al più uno ogni `FALLBACK_RETRY`,
    // finché il ripiego è in corso e la scheda non rientra o atterra già.
    fn retry_fallback(&mut self, i: &SafetyInputs, out: &mut SafetyOutput) {
        if !self.fallback_retry {
            return;
        }
        let Some(kind) = self.fallback_kind().filter(|k| k.mode().is_some()) else {
            self.fallback_retry = false;
            return;
        };
        if i.vehicle.mode.is_some_and(returning) {
            self.fallback_retry = false;
        } else if self
            .fallback_sent
            .is_none_or(|t| i.now.saturating_duration_since(t) >= FALLBACK_RETRY)
        {
            self.issue_fallback(kind, i.now, out);
        }
    }

    // Passo 7: uscita. Il flusso non tace mai se la scheda può essere armata; la prova a
    // secco, che tace, vale solo a scheda disarmata o scollegata.
    fn stream(&self, i: &SafetyInputs) -> Option<ManualControl> {
        if self.dry_run {
            return None;
        }
        let alive = i.health == PadHealth::Alive;
        match self.state {
            SafetyState::Off => None,
            SafetyState::Ready => match i.vehicle.armed {
                Some(false) => alive.then_some(i.shaped),
                _ => Some(if alive {
                    i.shaped
                } else {
                    ManualControl::NEUTRAL
                }),
            },
            // Durante un singhiozzo del joypad (`PAD_HICCUP_GRACE`) le levette sono vecchie.
            SafetyState::Command | SafetyState::Ramp { .. } if !alive => {
                Some(ManualControl::NEUTRAL)
            }
            SafetyState::Command => Some(i.shaped),
            SafetyState::Lost { .. }
            | SafetyState::Fallback { .. }
            | SafetyState::AwaitResume { .. } => Some(ManualControl::NEUTRAL),
            SafetyState::Ramp { start } => Some(ramp(i.shaped, i.now, start)),
        }
    }

    // Vibrazione ogni `RUMBLE_EVERY` mentre il joypad è perso o in attesa di ripresa.
    fn periodic_rumble(&mut self, now: Instant, out: &mut SafetyOutput) {
        if !matches!(
            self.state,
            SafetyState::Lost { .. } | SafetyState::AwaitResume { .. }
        ) {
            return;
        }
        let due = self
            .last_rumble
            .is_none_or(|t| now.saturating_duration_since(t) >= RUMBLE_EVERY);
        if due {
            out.rumble = true;
            self.last_rumble = Some(now);
        }
    }
}

/// Ogni asse va da neutro al valore sagomato in `RESUME_RAMP`.
fn ramp(shaped: ManualControl, now: Instant, start: Instant) -> ManualControl {
    let k = (now.saturating_duration_since(start).as_secs_f64() / RESUME_RAMP.as_secs_f64())
        .clamp(0.0, 1.0);
    let n = ManualControl::NEUTRAL;
    let axis = |neutral: i16, value: i16| {
        i32::from(neutral) + (f64::from(i32::from(value) - i32::from(neutral)) * k).round() as i32
    };
    ManualControl::new(
        axis(n.x(), shaped.x()),
        axis(n.y(), shaped.y()),
        axis(n.z(), shaped.z()),
        axis(n.r(), shaped.r()),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::flight::actions::{GROUND_BOOTING, GROUND_FAILSAFE, GROUND_UNKNOWN};
    use crate::pilot::{
        AuxPosition, FlightMode, Interruption, Refusal, ARM_PENDING, FALLBACK_AFTER,
        FALLBACK_RETRY, RESUME_RAMP,
    };
    use mavlink::dialects::ardupilotmega::MavResult;

    fn shaped() -> ManualControl {
        ManualControl::new(100, -200, 700, 300)
    }

    /// Un istante dell'input: i valori predefiniti sono quelli «sani».
    struct Case {
        now: Instant,
        health: PadHealth,
        shaped: ManualControl,
        centred: bool,
        vehicle: VehicleFacts,
        actions: Vec<Action>,
        intents: Vec<Intent>,
        outcomes: Vec<(CommandId, CommandResult)>,
        flight_blockers: Vec<String>,
        bench_blockers: Vec<String>,
        arm_blockers: Vec<String>,
        arm_blockers_except_sticks: Vec<String>,
        aux_allowed: Vec<u16>,
    }

    impl Case {
        fn at(base: Instant, ms: u64) -> Self {
            Case {
                now: base + Duration::from_millis(ms),
                health: PadHealth::Alive,
                shaped: shaped(),
                centred: true,
                vehicle: VehicleFacts {
                    link_up: true,
                    armed: Some(false),
                    mode: Some(2),
                    gps_good: true,
                    takeoff_alt_m: Some(10.0),
                    system_status: Some(3),
                },
                actions: vec![],
                intents: vec![],
                outcomes: vec![],
                flight_blockers: vec![],
                bench_blockers: vec![],
                arm_blockers: vec![],
                arm_blockers_except_sticks: vec![],
                aux_allowed: vec![],
            }
        }
        fn health(mut self, h: PadHealth) -> Self {
            self.health = h;
            self
        }
        fn armed(mut self, a: Option<bool>) -> Self {
            self.vehicle.armed = a;
            self
        }
        fn mode(mut self, m: Option<u32>) -> Self {
            self.vehicle.mode = m;
            self
        }
        /// A terra (STANDBY), in volo (ACTIVE) o non si sa (nessun `system_status`).
        fn ground(mut self, g: Option<bool>) -> Self {
            self.vehicle.system_status = g.map(|g| if g { 3 } else { 4 });
            self
        }
        fn system_status(mut self, st: Option<u8>) -> Self {
            self.vehicle.system_status = st;
            self
        }
        fn gps(mut self, g: bool) -> Self {
            self.vehicle.gps_good = g;
            self
        }
        fn link(mut self, l: bool) -> Self {
            self.vehicle.link_up = l;
            self
        }
        fn centred(mut self, c: bool) -> Self {
            self.centred = c;
            self
        }
        fn action(mut self, a: Action) -> Self {
            self.actions.push(a);
            self
        }
        fn intent(mut self, i: Intent) -> Self {
            self.intents.push(i);
            self
        }
        /// L'attivazione `k` confermata con l'effetto che `s` pubblica con questi ingressi:
        /// quello che la pagina rimanda dopo la domanda.
        fn activate_seen(self, k: Activation, s: &Supervisor) -> Self {
            let seen = s.activate_effect(k, &self.inputs());
            self.intent(Intent::Activate(k, seen))
        }
        fn clone_with_intent(&self, i: Intent) -> Self {
            Case {
                actions: self.actions.clone(),
                intents: vec![i],
                outcomes: self.outcomes.clone(),
                flight_blockers: self.flight_blockers.clone(),
                bench_blockers: self.bench_blockers.clone(),
                arm_blockers: self.arm_blockers.clone(),
                arm_blockers_except_sticks: self.arm_blockers_except_sticks.clone(),
                aux_allowed: self.aux_allowed.clone(),
                ..*self
            }
        }
        fn outcome(mut self, id: CommandId, r: CommandResult) -> Self {
            self.outcomes.push((id, r));
            self
        }
        fn run(&self, s: &mut Supervisor) -> SafetyOutput {
            s.tick(&self.inputs())
        }
        fn inputs(&self) -> SafetyInputs<'_> {
            SafetyInputs {
                now: self.now,
                health: self.health,
                shaped: self.shaped,
                centred: self.centred,
                vehicle: self.vehicle,
                actions: &self.actions,
                intents: &self.intents,
                outcomes: &self.outcomes,
                flight_blockers: &self.flight_blockers,
                bench_blockers: &self.bench_blockers,
                arm_blockers: &self.arm_blockers,
                arm_blockers_except_sticks: &self.arm_blockers_except_sticks,
                aux_allowed: &self.aux_allowed,
            }
        }
    }

    fn cmds(o: &SafetyOutput) -> Vec<VehicleCommand> {
        o.commands.iter().map(|(_, c)| *c).collect()
    }

    fn has_notice(o: &SafetyOutput, needle: &str) -> bool {
        o.notices.iter().any(|n| n.contains(needle))
    }

    /// Supervisore in `Ready` (volo), scheda disarmata.
    fn ready(base: Instant) -> Supervisor {
        let mut s = Supervisor::new();
        Case::at(base, 0)
            .intent(Intent::Activate(Activation::Flight, None))
            .run(&mut s);
        assert_eq!(*s.state(), SafetyState::Ready);
        s
    }

    /// Supervisore in `Command`: armata dal nostro Arm (il comando n. 1) in AltHold, joypad
    /// vivo, a t = 0.
    fn command(base: Instant) -> Supervisor {
        let mut s = ready(base);
        let o = Case::at(base, 0).action(Action::ArmDisarm).run(&mut s);
        assert_eq!(cmds(&o), vec![VehicleCommand::Arm]);
        Case::at(base, 0).armed(Some(true)).run(&mut s);
        assert_eq!(*s.state(), SafetyState::Command);
        s
    }

    /// Porta il supervisore in `Lost` a t0 = base con il joypad scollegato (una perdita
    /// che non aspetta `PAD_HICCUP_GRACE`).
    fn lost(base: Instant, mode: Option<u32>) -> (Supervisor, SafetyOutput) {
        let mut s = command(base);
        let o = lost_case(base, 0, mode).run(&mut s);
        (s, o)
    }

    fn lost_case(base: Instant, ms: u64, mode: Option<u32>) -> Case {
        Case::at(base, ms)
            .armed(Some(true))
            .mode(mode)
            .health(PadHealth::Disconnected)
    }

    /// Joypad di nuovo vivo, scheda armata in Loiter.
    fn back(base: Instant, ms: u64) -> Case {
        Case::at(base, ms).armed(Some(true)).mode(Some(5))
    }

    fn awaiting(base: Instant) -> Supervisor {
        let (mut s, _) = lost(base, Some(2));
        back(base, 1000).run(&mut s);
        assert!(matches!(s.state(), SafetyState::AwaitResume { .. }));
        s
    }

    #[test]
    fn words_are_the_screen_words() {
        let t = Instant::now();
        let words = [
            (SafetyState::Off, "Spento"),
            (SafetyState::Ready, "Pronto"),
            (SafetyState::Command, "Comando"),
            (SafetyState::Lost { since: t }, "Perso"),
            (
                SafetyState::Fallback {
                    since: t,
                    kind: FallbackKind::Rtl,
                },
                "Ripiego",
            ),
            (
                SafetyState::AwaitResume {
                    since: t,
                    kind: None,
                },
                "Attesa ripresa",
            ),
            (SafetyState::Ramp { start: t }, "Rampa"),
        ];
        for (s, w) in words {
            assert_eq!(s.word(), w);
        }
    }

    #[test]
    fn off_sends_nothing() {
        let base = Instant::now();
        let mut s = Supervisor::new();
        for armed in [Some(false), Some(true), None] {
            let o = Case::at(base, 0).armed(armed).run(&mut s);
            assert_eq!(o.manual, None);
            assert!(o.commands.is_empty() && !o.rumble && o.notices.is_empty());
            assert_eq!(*s.state(), SafetyState::Off);
        }
        assert_eq!(s.activation(), None);
        assert_eq!(s.countdown(base), None);
    }

    #[test]
    fn activate_needs_no_blockers_and_live_pad() {
        let base = Instant::now();
        let mut s = Supervisor::new();
        let mut c = Case::at(base, 0).intent(Intent::Activate(Activation::Flight, None));
        c.flight_blockers = vec!["Prova al banco".into()];
        let o = c.run(&mut s);
        assert_eq!(*s.state(), SafetyState::Off);
        assert!(has_notice(&o, "Prova al banco"));
        assert_eq!(o.manual, None);

        let o = Case::at(base, 20)
            .health(PadHealth::Silent)
            .intent(Intent::Activate(Activation::Flight, None))
            .run(&mut s);
        assert_eq!(*s.state(), SafetyState::Off);
        assert!(!o.notices.is_empty());

        let o = Case::at(base, 40)
            .intent(Intent::Activate(Activation::Flight, None))
            .run(&mut s);
        assert_eq!(*s.state(), SafetyState::Ready);
        assert_eq!(s.activation(), Some(Activation::Flight));
        assert_eq!(o.manual, Some(shaped()));
    }

    #[test]
    fn bench_activation_uses_the_bench_blockers() {
        let base = Instant::now();
        let mut s = Supervisor::new();
        let mut c = Case::at(base, 0).intent(Intent::Activate(Activation::Bench, None));
        c.flight_blockers = vec!["Solo volo".into()];
        c.run(&mut s);
        assert_eq!(*s.state(), SafetyState::Ready);
        assert_eq!(s.activation(), Some(Activation::Bench));

        let mut s = Supervisor::new();
        let mut c = Case::at(base, 0).intent(Intent::Activate(Activation::Bench, None));
        c.bench_blockers = vec!["Banco".into()];
        let o = c.run(&mut s);
        assert_eq!(*s.state(), SafetyState::Off);
        assert!(has_notice(&o, "Banco"));
    }

    #[test]
    fn activate_when_already_active_is_refused_with_a_notice() {
        let base = Instant::now();
        let mut s = ready(base);
        let o = Case::at(base, 20)
            .intent(Intent::Activate(Activation::Bench, None))
            .run(&mut s);
        assert_eq!(s.activation(), Some(Activation::Flight));
        assert!(!o.notices.is_empty());
    }

    #[test]
    fn ready_with_silent_pad_and_disarmed_board_stops_the_stream() {
        let base = Instant::now();
        let mut s = ready(base);
        let o = Case::at(base, 20)
            .armed(Some(false))
            .health(PadHealth::Silent)
            .run(&mut s);
        assert_eq!(o.manual, None);
        assert_eq!(*s.state(), SafetyState::Ready);
    }

    #[test]
    fn stale_heartbeat_never_stops_the_stream() {
        let base = Instant::now();
        let mut s = ready(base);
        let o = Case::at(base, 20).armed(None).run(&mut s);
        assert_eq!(o.manual, Some(shaped()));
        assert_eq!(*s.state(), SafetyState::Ready);
        let o = Case::at(base, 40)
            .armed(None)
            .health(PadHealth::Silent)
            .run(&mut s);
        assert_eq!(o.manual, Some(ManualControl::NEUTRAL));

        let mut s = command(base);
        let o = Case::at(base, 20).armed(None).run(&mut s);
        assert_eq!(*s.state(), SafetyState::Command);
        assert_eq!(o.manual, Some(shaped()));
    }

    #[test]
    fn our_arm_moves_ready_to_command() {
        let base = Instant::now();
        let mut s = ready(base);
        Case::at(base, 20).action(Action::ArmDisarm).run(&mut s);
        let o = Case::at(base, 40).armed(Some(true)).run(&mut s);
        assert_eq!(*s.state(), SafetyState::Command);
        assert_eq!(o.manual, Some(shaped()));
    }

    /// Revisione A del task 18, I1: in Pronto, una scheda armata da fuori (un'altra
    /// stazione, il timone) con il pilota che tiene la levetta su non dà le levette vive:
    /// neutro, i comandi d'ingresso, e la ripresa solo con il gesto al centro.
    #[test]
    fn a_foreign_arm_in_ready_waits_for_the_resume_gesture() {
        let base = Instant::now();
        let mut s = ready(base);
        let o = Case::at(base, 20)
            .armed(Some(true))
            .centred(false)
            .run(&mut s);
        assert_eq!(
            *s.state(),
            SafetyState::AwaitResume {
                since: base + Duration::from_millis(20),
                kind: None
            }
        );
        assert_eq!(o.manual, Some(ManualControl::NEUTRAL));
        assert_eq!(
            cmds(&o),
            vec![
                VehicleCommand::SetMode(FlightMode::Loiter),
                VehicleCommand::Disarm
            ]
        );
        assert!(has_notice(&o, "senza un Arm di G-Controller"));
        // Anche un Arm nostro scaduto prima dell'HEARTBEAT armato vale come uno di fuori.
        let mut s = ready(base);
        Case::at(base, 20).action(Action::ArmDisarm).run(&mut s);
        let late = 20 + ARM_PENDING.as_millis() as u64;
        Case::at(base, late).run(&mut s);
        let o = Case::at(base, late + 20).armed(Some(true)).run(&mut s);
        assert!(matches!(s.state(), SafetyState::AwaitResume { .. }));
        assert_eq!(o.manual, Some(ManualControl::NEUTRAL));
    }

    #[test]
    fn board_changed_switches_off_in_any_state() {
        let base = Instant::now();
        for mut s in [ready(base), command(base), awaiting(base)] {
            s.board_changed();
            assert_eq!(*s.state(), SafetyState::Off);
            assert_eq!(s.activation(), None);
            assert!(!s.arm_pending());
            let o = Case::at(base, 2000).armed(Some(true)).run(&mut s);
            assert_eq!(o.manual, None);
        }
    }

    #[test]
    fn procedure_commands_are_known() {
        let base = Instant::now();
        let (s, o) = lost(base, Some(2));
        let loiter = id_of(&o, VehicleCommand::SetMode(FlightMode::Loiter));
        let disarm = id_of(&o, VehicleCommand::Disarm);
        assert!(s.procedure_command(loiter));
        assert!(!s.procedure_command(disarm));
    }

    #[test]
    fn armed_board_with_dead_pad_goes_straight_to_lost_with_the_loss_commands() {
        let base = Instant::now();
        let mut s = ready(base);
        let o = lost_case(base, 20, Some(2)).run(&mut s);
        assert_eq!(
            *s.state(),
            SafetyState::Lost {
                since: base + Duration::from_millis(20)
            }
        );
        assert_eq!(
            cmds(&o),
            vec![
                VehicleCommand::SetMode(FlightMode::Loiter),
                VehicleCommand::Disarm
            ]
        );
        assert_eq!(o.manual, Some(ManualControl::NEUTRAL));
        assert!(o.rumble);
    }

    #[test]
    fn loss_in_althold_sends_neutral_loiter_and_disarm() {
        let base = Instant::now();
        let (s, o) = lost(base, Some(2));
        assert_eq!(*s.state(), SafetyState::Lost { since: base });
        assert_eq!(o.manual, Some(ManualControl::NEUTRAL));
        assert_eq!(
            cmds(&o),
            vec![
                VehicleCommand::SetMode(FlightMode::Loiter),
                VehicleCommand::Disarm
            ]
        );
        assert!(o.rumble);
    }

    #[test]
    fn command_ids_grow_from_one() {
        let base = Instant::now();
        let (mut s, o) = lost(base, Some(2));
        let mut ids: Vec<u32> = o.commands.iter().map(|(id, _)| id.0).collect();
        let o = lost_case(base, 5000, Some(5)).run(&mut s);
        ids.extend(o.commands.iter().map(|(id, _)| id.0));
        // L'1 è l'Arm di `command`.
        assert_eq!(ids, vec![2, 3, 4]);
    }

    #[test]
    fn shared_ids_never_repeat_and_skip_zero() {
        let ids = Arc::new(AtomicU32::new(u32::MAX));
        assert_eq!(next_command_id(&ids), CommandId(u32::MAX));
        assert_eq!(next_command_id(&ids), CommandId(1));
        let mut s = Supervisor::with_ids(Arc::clone(&ids));
        let o = Case::at(Instant::now(), 0).intent(Intent::Kill).run(&mut s);
        assert_eq!(o.commands[0].0, CommandId(2));
        assert_eq!(next_command_id(&ids), CommandId(3));
    }

    #[test]
    fn loss_with_unknown_mode_requests_loiter() {
        let base = Instant::now();
        let (_, o) = lost(base, None);
        assert_eq!(
            cmds(&o),
            vec![
                VehicleCommand::SetMode(FlightMode::Loiter),
                VehicleCommand::Disarm
            ]
        );
        let (_, o) = lost(base, Some(0));
        assert_eq!(cmds(&o)[0], VehicleCommand::SetMode(FlightMode::Loiter));
    }

    #[test]
    fn loss_in_loiter_asks_loiter_again() {
        // La richiesta è innocua se la scheda è già in Loiter, e la conferma con l'esito.
        let base = Instant::now();
        let (_, o) = lost(base, Some(5));
        assert_eq!(
            cmds(&o),
            vec![
                VehicleCommand::SetMode(FlightMode::Loiter),
                VehicleCommand::Disarm
            ]
        );
    }

    /// In Pronto con lo stato d'armamento ignoto un joypad muto è una perdita: il comando
    /// torna solo con il gesto e le levette al centro.
    #[test]
    fn ready_with_unknown_armed_state_and_dead_pad_is_a_loss() {
        let base = Instant::now();
        let mut s = ready(base);
        let o = Case::at(base, 20)
            .armed(None)
            .health(PadHealth::Silent)
            .run(&mut s);
        assert_eq!(
            *s.state(),
            SafetyState::Lost {
                since: base + Duration::from_millis(20)
            }
        );
        assert_eq!(o.manual, Some(ManualControl::NEUTRAL));
        assert_eq!(
            cmds(&o),
            vec![
                VehicleCommand::SetMode(FlightMode::Loiter),
                VehicleCommand::Disarm
            ]
        );
        assert!(o.rumble);
        let o = Case::at(base, 40).armed(None).run(&mut s);
        assert!(matches!(s.state(), SafetyState::AwaitResume { .. }));
        assert_eq!(o.manual, Some(ManualControl::NEUTRAL));
        Case::at(base, 60)
            .armed(None)
            .action(Action::Resume)
            .run(&mut s);
        assert!(matches!(s.state(), SafetyState::Ramp { .. }));
    }

    /// Dopo un Arm mandato dal supervisore l'HEARTBEAT può dire ancora «disarmata»:
    /// finché l'Arm può valere, un joypad muto in Pronto è una perdita.
    #[test]
    fn dead_pad_after_an_arm_is_a_loss() {
        let base = Instant::now();
        for armed in [Some(false), None] {
            let mut s = ready(base);
            let o = Case::at(base, 20).action(Action::ArmDisarm).run(&mut s);
            assert_eq!(cmds(&o), vec![VehicleCommand::Arm]);
            let o = Case::at(base, 40)
                .armed(armed)
                .health(PadHealth::Silent)
                .run(&mut s);
            assert_eq!(
                *s.state(),
                SafetyState::Lost {
                    since: base + Duration::from_millis(40)
                },
                "{armed:?}"
            );
            assert_eq!(o.manual, Some(ManualControl::NEUTRAL));
            assert!(cmds(&o).contains(&VehicleCommand::Disarm));
            // L'HEARTBEAT in ritardo non chiude la procedura finché l'Arm può valere.
            let o = Case::at(base, 60).health(PadHealth::Silent).run(&mut s);
            assert!(matches!(s.state(), SafetyState::Lost { .. }));
            assert_eq!(o.manual, Some(ManualControl::NEUTRAL));
            // Il joypad torna: serve il gesto.
            let o = Case::at(base, 80).run(&mut s);
            assert!(matches!(s.state(), SafetyState::AwaitResume { .. }));
            assert_eq!(o.manual, Some(ManualControl::NEUTRAL));
            // Passato ARM_PENDING con la scheda disarmata, la procedura finisce.
            let end = 20 + ARM_PENDING.as_millis() as u64;
            Case::at(base, end).run(&mut s);
            assert_eq!(*s.state(), SafetyState::Ready);
        }
    }

    /// Tre ACK persi non vogliono dire che l'Arm non ha armato: NoAck e Superseded
    /// lasciano l'Arm in attesa fino a `ARM_PENDING`.
    #[test]
    fn an_unanswered_or_superseded_arm_stays_pending_until_it_expires() {
        let base = Instant::now();
        for result in [CommandResult::NoAck, CommandResult::Superseded] {
            let mut s = ready(base);
            let o = Case::at(base, 20).action(Action::ArmDisarm).run(&mut s);
            let arm_id = o.commands[0].0;
            let o = Case::at(base, 1300)
                .outcome(arm_id, result)
                .health(PadHealth::Silent)
                .run(&mut s);
            assert!(
                matches!(s.state(), SafetyState::Lost { .. }),
                "{result:?}: {:?}",
                s.state()
            );
            assert!(cmds(&o).contains(&VehicleCommand::Disarm));
            assert_eq!(o.manual, Some(ManualControl::NEUTRAL));
            // Scaduto ARM_PENDING con la scheda disarmata, la procedura finisce.
            Case::at(base, 20 + ARM_PENDING.as_millis() as u64).run(&mut s);
            assert_eq!(*s.state(), SafetyState::Ready);
        }
    }

    #[test]
    fn a_rejected_unsent_or_expired_arm_restores_the_disarmed_rules() {
        let base = Instant::now();
        for result in [
            CommandResult::Rejected(MavResult::MAV_RESULT_DENIED),
            CommandResult::NotSent,
            CommandResult::Refused(Refusal::BoardUnconfirmed),
            CommandResult::Refused(Refusal::BenchSilence),
        ] {
            let mut s = ready(base);
            let o = Case::at(base, 20).action(Action::ArmDisarm).run(&mut s);
            let arm_id = o.commands[0].0;
            let o = Case::at(base, 40)
                .outcome(arm_id, result)
                .health(PadHealth::Silent)
                .run(&mut s);
            assert_eq!(*s.state(), SafetyState::Ready, "{result:?}");
            assert_eq!(o.manual, None);
            assert!(o.commands.is_empty());
        }
        // Senza esito: fino a ARM_PENDING è una perdita, dopo no.
        let end = 20 + ARM_PENDING.as_millis() as u64;
        let mut s = ready(base);
        Case::at(base, 20).action(Action::ArmDisarm).run(&mut s);
        Case::at(base, end - 1)
            .health(PadHealth::Silent)
            .run(&mut s);
        assert!(matches!(s.state(), SafetyState::Lost { .. }));
        let mut s = ready(base);
        Case::at(base, 20).action(Action::ArmDisarm).run(&mut s);
        let o = Case::at(base, end).health(PadHealth::Silent).run(&mut s);
        assert_eq!(*s.state(), SafetyState::Ready);
        assert_eq!(o.manual, None);
    }

    /// Attivare il joypad su una scheda armata (o di stato ignoto), per esempio dopo un
    /// riavvio di G-Controller in volo, non dà le levette vive: serve il gesto.
    #[test]
    fn activating_on_an_armed_board_waits_for_the_resume_gesture() {
        let base = Instant::now();
        for armed in [Some(true), None] {
            let mut s = Supervisor::new();
            let o = Case::at(base, 0)
                .armed(armed)
                .activate_seen(Activation::Flight, &s)
                .run(&mut s);
            assert_eq!(
                *s.state(),
                SafetyState::AwaitResume {
                    since: base,
                    kind: None
                },
                "{armed:?}"
            );
            assert_eq!(s.activation(), Some(Activation::Flight));
            assert!(has_notice(
                &o,
                "Joypad attivato. Scheda armata o di stato ignoto: chiede Loiter e un disarmo normale"
            ));
            assert!(has_notice(&o, "«Riprendi il comando»"));
            // Gli stessi comandi d'ingresso di una perdita: Loiter e disarmo normale.
            assert_eq!(
                cmds(&o),
                vec![
                    VehicleCommand::SetMode(FlightMode::Loiter),
                    VehicleCommand::Disarm
                ]
            );
            assert!(o.rumble);
            assert_eq!(o.manual, Some(ManualControl::NEUTRAL));
            let o = Case::at(base, 20)
                .armed(armed)
                .centred(false)
                .action(Action::Resume)
                .run(&mut s);
            assert!(has_notice(&o, "Levette non al centro"));
            assert_eq!(o.manual, Some(ManualControl::NEUTRAL));
            Case::at(base, 40)
                .armed(armed)
                .action(Action::Resume)
                .run(&mut s);
            assert!(matches!(s.state(), SafetyState::Ramp { .. }));
        }
    }

    #[test]
    fn activating_on_an_armed_board_follows_the_loss_procedure() {
        let base = Instant::now();
        // In rientro: nessun Loiter, solo il disarmo normale.
        let mut s = Supervisor::new();
        let o = Case::at(base, 0)
            .armed(Some(true))
            .mode(Some(6))
            .activate_seen(Activation::Flight, &s)
            .run(&mut s);
        assert_eq!(cmds(&o), vec![VehicleCommand::Disarm]);
        assert!(has_notice(
            &o,
            "chiede un disarmo normale (la scheda lo accetta solo a terra)"
        ));
        // Modo ignoto: dopo un riavvio in volo la scheda può essere nel suo failsafe
        // (RTL o Land). Niente Loiter alla cieca, solo il disarmo; il conto alla rovescia
        // corre come sempre.
        for armed in [Some(true), None] {
            let mut s = Supervisor::new();
            let o = Case::at(base, 0)
                .armed(armed)
                .mode(None)
                .activate_seen(Activation::Flight, &s)
                .run(&mut s);
            assert_eq!(cmds(&o), vec![VehicleCommand::Disarm], "{armed:?}");
            assert!(has_notice(&o, "chiede un disarmo normale"));
            assert!(!o.notices.iter().any(|n| n.contains("Loiter")));
            let o = Case::at(base, 5000).armed(armed).mode(None).run(&mut s);
            assert_eq!(cmds(&o), vec![VehicleCommand::SetMode(FlightMode::Rtl)]);
        }
        // Nella perdita invece il modo ignoto chiede Loiter, come prima.
        let mut s = ready(base);
        let o = Case::at(base, 20)
            .armed(None)
            .mode(None)
            .health(PadHealth::Silent)
            .run(&mut s);
        assert_eq!(
            cmds(&o),
            vec![
                VehicleCommand::SetMode(FlightMode::Loiter),
                VehicleCommand::Disarm
            ]
        );
        // In AltHold: Loiter e disarmo, poi il joypad tace e a 5 s parte il ripiego.
        let mut s = Supervisor::new();
        Case::at(base, 0)
            .armed(Some(true))
            .activate_seen(Activation::Flight, &s)
            .run(&mut s);
        let o = lost_case(base, 1000, Some(5)).run(&mut s);
        assert_eq!(*s.state(), SafetyState::Lost { since: base });
        assert!(o.commands.is_empty());
        let o = lost_case(base, 5000, Some(5)).run(&mut s);
        assert_eq!(cmds(&o), vec![VehicleCommand::SetMode(FlightMode::Rtl)]);
        assert_eq!(
            *s.state(),
            SafetyState::Fallback {
                since: base,
                kind: FallbackKind::Rtl
            }
        );
    }

    #[test]
    fn deactivate_is_refused_while_an_arm_is_pending() {
        let base = Instant::now();
        let mut s = Supervisor::new();
        Case::at(base, 0)
            .intent(Intent::Activate(Activation::Bench, None))
            .run(&mut s);
        let o = Case::at(base, 20)
            .centred(false)
            .intent(Intent::BenchArmOffCentre)
            .intent(Intent::Deactivate)
            .run(&mut s);
        assert_eq!(cmds(&o), vec![VehicleCommand::Arm]);
        assert_eq!(*s.state(), SafetyState::Ready);
        assert_eq!(s.activation(), Some(Activation::Bench));
        assert!(has_notice(&o, "Arm"));
        // E nei tick dopo, finché l'Arm può valere.
        let o = Case::at(base, 40).intent(Intent::Deactivate).run(&mut s);
        assert_eq!(*s.state(), SafetyState::Ready);
        assert!(has_notice(&o, "Arm"));
        Case::at(base, 60).health(PadHealth::Silent).run(&mut s);
        assert!(matches!(s.state(), SafetyState::Lost { .. }));
    }

    /// La vista si ricalcola a ogni intento: dopo l'Arm fuori centro, nello stesso tick,
    /// la prova a secco vede la scheda forse armata e si rifiuta subito.
    #[test]
    fn each_intent_sees_the_arm_sent_by_the_previous_one() {
        let base = Instant::now();
        let mut s = Supervisor::new();
        Case::at(base, 0)
            .intent(Intent::Activate(Activation::Bench, None))
            .run(&mut s);
        let o = Case::at(base, 20)
            .centred(false)
            .intent(Intent::BenchArmOffCentre)
            .intent(Intent::DryRun(true))
            .run(&mut s);
        assert_eq!(cmds(&o), vec![VehicleCommand::Arm]);
        assert!(has_notice(&o, "Prova a secco rifiutata"));
        assert!(!s.dry_run());
    }

    /// Decisione del proprietario (07/12/2026): il disarmo si deve sempre poter dare. Con
    /// il nostro Arm in attesa la scheda vale come armata: il gesto manda il disarmo
    /// normale, mai un altro Arm né quello forzato, e l'attesa resta (la scheda vale ancora
    /// come armata finché l'HEARTBEAT o i 3 s non dicono altro).
    #[test]
    fn disarm_gesture_passes_while_an_arm_is_pending() {
        let base = Instant::now();
        let mut s = ready(base);
        let o = Case::at(base, 20).action(Action::ArmDisarm).run(&mut s);
        assert_eq!(cmds(&o), vec![VehicleCommand::Arm]);
        let o = Case::at(base, 40).action(Action::ArmDisarm).run(&mut s);
        assert_eq!(cmds(&o), vec![VehicleCommand::Disarm]);
        assert!(o.notices.is_empty(), "{:?}", o.notices);
        assert!(s.arm_pending());
        // Anche con lo stato ignoto, non solo con l'HEARTBEAT che dice disarmata.
        let o = Case::at(base, 60)
            .armed(None)
            .action(Action::ArmDisarm)
            .run(&mut s);
        assert_eq!(cmds(&o), vec![VehicleCommand::Disarm]);
    }

    /// Il gesto che il runtime lascia passare perché con l'Arm in attesa può solo
    /// disarmare (override scartati, calibrazione) arriva nel giro in cui l'attesa si
    /// chiude, per il rifiuto della scheda o per i 3 s, con la scheda letta disarmata: arma
    /// solo senza blocchi, e con i blocchi del runtime dà «Non si arma» e nessun comando.
    #[test]
    fn a_gesture_in_the_tick_the_arm_wait_closes_obeys_the_arm_blockers() {
        let base = Instant::now();
        let ms = ARM_PENDING.as_millis() as u64;
        for refused in [true, false] {
            let mut s = ready(base);
            let o = Case::at(base, 20).action(Action::ArmDisarm).run(&mut s);
            let (arm, _) = o.commands[0];
            assert!(s.arm_pending());
            let mut c = if refused {
                Case::at(base, 40)
                    .outcome(arm, CommandResult::Rejected(MavResult::MAV_RESULT_DENIED))
            } else {
                Case::at(base, 20 + ms)
            }
            .action(Action::ArmDisarm);
            c.arm_blockers = vec!["Calibrazione in corso".into()];
            let o = c.run(&mut s);
            assert!(!s.arm_pending(), "rifiuto {refused}");
            assert!(o.commands.is_empty(), "rifiuto {refused}: {:?}", cmds(&o));
            assert!(has_notice(&o, "Non si arma: Calibrazione in corso"));
        }
    }

    /// Il disarmo si deve sempre poter dare anche prima di riprendere il comando: in
    /// Perso, Ripiego e Attesa ripresa il gesto manda il disarmo normale (la scheda lo
    /// rifiuta in volo), con la scheda armata o di stato ignoto. Mai un Arm, mai il disarmo
    /// forzato, e lo stato non cambia: il comando torna solo con «Riprendi il comando».
    #[test]
    fn disarm_gesture_passes_while_resume_is_pending() {
        let base = Instant::now();
        for armed in [Some(true), None] {
            // Perso.
            let (mut s, _) = lost(base, Some(2));
            let o = lost_case(base, 20, Some(5))
                .armed(armed)
                .action(Action::ArmDisarm)
                .run(&mut s);
            assert_eq!(cmds(&o), vec![VehicleCommand::Disarm], "Perso {armed:?}");
            assert!(!has_notice(&o, "Prima riprendi il comando"));
            assert_eq!(*s.state(), SafetyState::Lost { since: base });

            // Ripiego.
            let (mut s, _) = lost(base, Some(2));
            lost_case(base, 5000, Some(5)).run(&mut s);
            assert!(matches!(s.state(), SafetyState::Fallback { .. }));
            let o = lost_case(base, 5020, Some(6))
                .armed(armed)
                .action(Action::ArmDisarm)
                .run(&mut s);
            assert_eq!(cmds(&o), vec![VehicleCommand::Disarm], "Ripiego {armed:?}");
            assert!(matches!(s.state(), SafetyState::Fallback { .. }));

            // Attesa ripresa.
            let mut s = awaiting(base);
            let o = back(base, 1020)
                .armed(armed)
                .action(Action::ArmDisarm)
                .run(&mut s);
            assert_eq!(
                cmds(&o),
                vec![VehicleCommand::Disarm],
                "Attesa ripresa {armed:?}"
            );
            assert!(matches!(s.state(), SafetyState::AwaitResume { .. }));
        }
    }

    #[test]
    fn retry_notices_only_when_the_outcome_changes() {
        let base = Instant::now();
        let (mut s, _) = lost(base, Some(2));
        let land = |ms| lost_case(base, ms, Some(5)).gps(false);
        let o = land(5000).run(&mut s);
        let mut id = o.commands[0].0;
        let mut step = |ms, result, notice: bool, s: &mut Supervisor| {
            let o = land(ms).outcome(id, result).run(s);
            assert_eq!(has_notice(&o, "Land"), notice, "{ms} {result:?}");
            let o = if o.commands.is_empty() {
                land(ms + 1000).run(s)
            } else {
                o
            };
            id = o.commands[0].0;
        };
        step(6200, CommandResult::NoAck, true, &mut s);
        step(8400, CommandResult::NoAck, false, &mut s);
        step(10600, CommandResult::NoAck, false, &mut s);
        step(12800, CommandResult::NotSent, true, &mut s);
        step(15000, CommandResult::NotSent, false, &mut s);
        step(17200, CommandResult::NoAck, true, &mut s);
    }

    #[test]
    fn resume_needs_a_live_pad() {
        let base = Instant::now();
        let mut s = awaiting(base);
        let o = back(base, 1020)
            .health(PadHealth::Silent)
            .intent(Intent::Resume)
            .run(&mut s);
        assert!(has_notice(&o, "segnale di vita"));
        assert_eq!(*s.state(), SafetyState::Lost { since: base });
        assert!(o.commands.is_empty());
        assert_eq!(o.manual, Some(ManualControl::NEUTRAL));
    }

    #[test]
    fn arm_disarm_with_unknown_state_disarms_out_of_ready() {
        let base = Instant::now();
        let mut s = command(base);
        let o = Case::at(base, 20)
            .armed(None)
            .action(Action::ArmDisarm)
            .run(&mut s);
        assert_eq!(cmds(&o), vec![VehicleCommand::Disarm]);
        let mut s = awaiting(base);
        back(base, 1020).action(Action::Resume).run(&mut s);
        let o = back(base, 1040)
            .armed(None)
            .action(Action::ArmDisarm)
            .run(&mut s);
        assert!(matches!(s.state(), SafetyState::Ramp { .. }));
        assert_eq!(cmds(&o), vec![VehicleCommand::Disarm]);
    }

    #[test]
    fn takeoff_needs_a_positive_finite_altitude() {
        let base = Instant::now();
        let mut s = command(base);
        for alt_m in [0.0, -5.0, f32::NAN, f32::INFINITY] {
            let mut c = Case::at(base, 20).armed(Some(true)).action(Action::Takeoff);
            c.vehicle.takeoff_alt_m = Some(alt_m);
            let o = c.run(&mut s);
            assert!(o.commands.is_empty(), "{alt_m}");
            assert!(has_notice(&o, "quota del decollo non impostata"));
        }
    }

    #[test]
    fn loss_in_every_returning_mode_changes_nothing() {
        for m in [6, 9, 21, 27] {
            let base = Instant::now();
            let (_, o) = lost(base, Some(m));
            assert_eq!(cmds(&o), vec![VehicleCommand::Disarm], "modo {m}");
        }
    }

    #[test]
    fn board_disarming_at_the_loss_instant_sends_nothing() {
        let base = Instant::now();
        let mut s = command(base);
        let o = Case::at(base, 20)
            .armed(Some(false))
            .health(PadHealth::Silent)
            .run(&mut s);
        assert_eq!(*s.state(), SafetyState::Ready);
        assert!(o.commands.is_empty());
        assert_eq!(o.manual, None);
    }

    #[test]
    fn loss_in_rtl_changes_nothing() {
        let base = Instant::now();
        let (mut s, o) = lost(base, Some(6));
        assert_eq!(cmds(&o), vec![VehicleCommand::Disarm]);
        let o = lost_case(base, 5000, Some(6)).run(&mut s);
        assert!(o.commands.is_empty());
        assert_eq!(
            *s.state(),
            SafetyState::Fallback {
                since: base,
                kind: FallbackKind::AlreadyReturning
            }
        );
    }

    #[test]
    fn loss_in_brake_waits_then_falls_back() {
        let base = Instant::now();
        let (mut s, o) = lost(base, Some(17));
        assert_eq!(cmds(&o), vec![VehicleCommand::Disarm]);
        let o = lost_case(base, 5000, Some(17)).run(&mut s);
        assert_eq!(cmds(&o), vec![VehicleCommand::SetMode(FlightMode::Rtl)]);
    }

    #[test]
    fn fallback_at_five_seconds_rtl_with_good_gps() {
        let base = Instant::now();
        let (mut s, _) = lost(base, Some(2));
        let o = lost_case(base, 4990, Some(5)).run(&mut s);
        assert!(o.commands.is_empty());
        assert_eq!(*s.state(), SafetyState::Lost { since: base });
        let o = lost_case(base, 5000, Some(5)).run(&mut s);
        assert_eq!(cmds(&o), vec![VehicleCommand::SetMode(FlightMode::Rtl)]);
        assert_eq!(
            *s.state(),
            SafetyState::Fallback {
                since: base,
                kind: FallbackKind::Rtl
            }
        );
        assert_eq!(o.manual, Some(ManualControl::NEUTRAL));
        // Una volta sola.
        let o = lost_case(base, 5020, Some(6)).run(&mut s);
        assert!(o.commands.is_empty());
        assert_eq!(FALLBACK_AFTER, Duration::from_secs(5));
    }

    #[test]
    fn fallback_land_without_gps() {
        let base = Instant::now();
        let (mut s, _) = lost(base, Some(2));
        let o = lost_case(base, 5000, Some(5)).gps(false).run(&mut s);
        assert_eq!(cmds(&o), vec![VehicleCommand::SetMode(FlightMode::Land)]);
        assert_eq!(
            *s.state(),
            SafetyState::Fallback {
                since: base,
                kind: FallbackKind::Land
            }
        );
    }

    #[test]
    fn rtl_rejected_then_land() {
        let base = Instant::now();
        let (mut s, _) = lost(base, Some(2));
        let o = lost_case(base, 5000, Some(5)).run(&mut s);
        let rtl_id = o.commands[0].0;
        let o = lost_case(base, 5020, Some(5))
            .outcome(
                rtl_id,
                CommandResult::Rejected(MavResult::MAV_RESULT_FAILED),
            )
            .run(&mut s);
        assert_eq!(cmds(&o), vec![VehicleCommand::SetMode(FlightMode::Land)]);
        assert_eq!(
            *s.state(),
            SafetyState::Fallback {
                since: base,
                kind: FallbackKind::Land
            }
        );
        // Il Land non si ripete finché non fallisce.
        let land_id = o.commands[0].0;
        let o = lost_case(base, 5040, Some(5)).run(&mut s);
        assert!(o.commands.is_empty());
        // Il Land non è partito: avviso, e di nuovo a un secondo dall'invio.
        let o = lost_case(base, 5060, Some(5))
            .outcome(land_id, CommandResult::NotSent)
            .run(&mut s);
        assert!(has_notice(&o, "Land"));
        assert!(o.commands.is_empty());
        let o = lost_case(base, 6020, Some(5)).run(&mut s);
        assert_eq!(cmds(&o), vec![VehicleCommand::SetMode(FlightMode::Land)]);
    }

    #[test]
    fn rtl_failure_with_the_board_already_returning_keeps_the_return() {
        let base = Instant::now();
        for result in [
            CommandResult::NoAck,
            CommandResult::Rejected(MavResult::MAV_RESULT_FAILED),
            CommandResult::NotSent,
        ] {
            let (mut s, _) = lost(base, Some(2));
            let o = lost_case(base, 5000, Some(5)).run(&mut s);
            let rtl_id = o.commands[0].0;
            let o = lost_case(base, 6200, Some(6))
                .outcome(rtl_id, result)
                .run(&mut s);
            assert!(o.commands.is_empty(), "{result:?}");
            assert_eq!(
                *s.state(),
                SafetyState::Fallback {
                    since: base,
                    kind: FallbackKind::Rtl
                }
            );
            assert!(lost_case(base, 8000, Some(6))
                .run(&mut s)
                .commands
                .is_empty());
        }
    }

    #[test]
    fn rtl_not_sent_is_sent_again_once_a_second() {
        let base = Instant::now();
        let (mut s, _) = lost(base, Some(2));
        let o = lost_case(base, 5000, Some(5)).run(&mut s);
        let rtl_id = o.commands[0].0;
        let o = lost_case(base, 5020, Some(5))
            .outcome(rtl_id, CommandResult::NotSent)
            .run(&mut s);
        assert!(has_notice(&o, "RTL"));
        assert!(o.commands.is_empty());
        let retry = 5000 + FALLBACK_RETRY.as_millis() as u64;
        assert!(lost_case(base, retry - 20, Some(5))
            .run(&mut s)
            .commands
            .is_empty());
        let o = lost_case(base, retry, Some(5)).run(&mut s);
        assert_eq!(cmds(&o), vec![VehicleCommand::SetMode(FlightMode::Rtl)]);
        assert_eq!(
            *s.state(),
            SafetyState::Fallback {
                since: base,
                kind: FallbackKind::Rtl
            }
        );
        // Il nuovo invio si segue come il primo: rifiutato, si chiede Land.
        let again = o.commands[0].0;
        let o = lost_case(base, retry + 20, Some(5))
            .outcome(again, CommandResult::Rejected(MavResult::MAV_RESULT_FAILED))
            .run(&mut s);
        assert_eq!(cmds(&o), vec![VehicleCommand::SetMode(FlightMode::Land)]);
    }

    #[test]
    fn retry_stops_when_the_board_starts_returning_meanwhile() {
        let base = Instant::now();
        let (mut s, _) = lost(base, Some(2));
        let o = lost_case(base, 5000, Some(5)).run(&mut s);
        let rtl_id = o.commands[0].0;
        lost_case(base, 5020, Some(5))
            .outcome(rtl_id, CommandResult::NotSent)
            .run(&mut s);
        // Prima del nuovo invio l'HEARTBEAT dice RTL: il nuovo invio non serve più.
        assert!(lost_case(base, 6000, Some(6))
            .run(&mut s)
            .commands
            .is_empty());
        assert!(lost_case(base, 7000, Some(5))
            .run(&mut s)
            .commands
            .is_empty());
    }

    #[test]
    fn land_failure_is_sent_again_until_the_board_lands() {
        let base = Instant::now();
        let (mut s, _) = lost(base, Some(2));
        let o = lost_case(base, 5000, Some(5)).gps(false).run(&mut s);
        let land_id = o.commands[0].0;
        let o = lost_case(base, 6200, Some(5))
            .gps(false)
            .outcome(land_id, CommandResult::NoAck)
            .run(&mut s);
        assert!(has_notice(&o, "Land"));
        assert_eq!(cmds(&o), vec![VehicleCommand::SetMode(FlightMode::Land)]);
        let again = o.commands[0].0;
        let o = lost_case(base, 6220, Some(5))
            .gps(false)
            .outcome(again, CommandResult::Rejected(MavResult::MAV_RESULT_FAILED))
            .run(&mut s);
        assert!(has_notice(&o, "Land"));
        assert!(o.commands.is_empty(), "al massimo uno al secondo");
        let o = lost_case(base, 7200, Some(5)).gps(false).run(&mut s);
        assert_eq!(cmds(&o), vec![VehicleCommand::SetMode(FlightMode::Land)]);
        let third = o.commands[0].0;
        // Non partito, ma intanto la scheda atterra: basta così.
        lost_case(base, 7220, Some(9))
            .gps(false)
            .outcome(third, CommandResult::NotSent)
            .run(&mut s);
        assert!(lost_case(base, 9000, Some(9))
            .gps(false)
            .run(&mut s)
            .commands
            .is_empty());
        assert_eq!(
            *s.state(),
            SafetyState::Fallback {
                since: base,
                kind: FallbackKind::Land
            }
        );
    }

    #[test]
    fn fallback_retry_works_while_awaiting_resume_and_stops_on_resume() {
        let base = Instant::now();
        let (mut s, _) = lost(base, Some(2));
        back(base, 1000).run(&mut s);
        let o = back(base, 5000).gps(false).run(&mut s);
        let land_id = o.commands[0].0;
        let o = back(base, 6200)
            .gps(false)
            .outcome(land_id, CommandResult::NoAck)
            .run(&mut s);
        assert_eq!(cmds(&o), vec![VehicleCommand::SetMode(FlightMode::Land)]);
        let again = o.commands[0].0;
        back(base, 6220)
            .gps(false)
            .outcome(again, CommandResult::NoAck)
            .run(&mut s);
        back(base, 6240).action(Action::Resume).run(&mut s);
        assert!(matches!(s.state(), SafetyState::Ramp { .. }));
        assert!(back(base, 7400).run(&mut s).commands.is_empty());
    }

    #[test]
    fn rtl_no_ack_then_land() {
        let base = Instant::now();
        let (mut s, _) = lost(base, Some(2));
        let o = lost_case(base, 5000, Some(5)).run(&mut s);
        let rtl_id = o.commands[0].0;
        let o = lost_case(base, 5400, Some(5))
            .outcome(rtl_id, CommandResult::NoAck)
            .run(&mut s);
        assert_eq!(cmds(&o), vec![VehicleCommand::SetMode(FlightMode::Land)]);
    }

    #[test]
    fn rtl_rejected_while_awaiting_resume_also_lands() {
        let base = Instant::now();
        let (mut s, _) = lost(base, Some(2));
        back(base, 1000).run(&mut s);
        let o = back(base, 5000).run(&mut s);
        let rtl_id = o.commands[0].0;
        let o = back(base, 5020)
            .outcome(
                rtl_id,
                CommandResult::Rejected(MavResult::MAV_RESULT_DENIED),
            )
            .run(&mut s);
        assert_eq!(cmds(&o), vec![VehicleCommand::SetMode(FlightMode::Land)]);
        assert_eq!(
            *s.state(),
            SafetyState::AwaitResume {
                since: base,
                kind: Some(FallbackKind::Land)
            }
        );
    }

    #[test]
    fn accepted_or_unrelated_outcomes_do_nothing() {
        let base = Instant::now();
        let (mut s, _) = lost(base, Some(2));
        let o = lost_case(base, 5000, Some(5)).run(&mut s);
        let rtl_id = o.commands[0].0;
        let o = lost_case(base, 5020, Some(5))
            .outcome(rtl_id, CommandResult::Accepted)
            .outcome(CommandId(999), CommandResult::NoAck)
            .outcome(
                CommandId(999),
                CommandResult::Rejected(MavResult::MAV_RESULT_DENIED),
            )
            .run(&mut s);
        assert!(o.commands.is_empty());
        assert!(o.notices.is_empty());
    }

    #[test]
    fn late_rtl_failure_after_resume_does_nothing() {
        let base = Instant::now();
        let (mut s, _) = lost(base, Some(2));
        let o = lost_case(base, 5000, Some(5)).run(&mut s);
        let rtl_id = o.commands[0].0;
        let rtl = |ms| Case::at(base, ms).armed(Some(true)).mode(Some(6));
        rtl(5100).run(&mut s);
        rtl(5120).action(Action::Resume).run(&mut s);
        assert!(matches!(s.state(), SafetyState::Ramp { .. }));
        let o = rtl(5140).outcome(rtl_id, CommandResult::NoAck).run(&mut s);
        assert!(o.commands.is_empty());
    }

    #[test]
    fn already_in_land_at_five_seconds_does_nothing() {
        let base = Instant::now();
        let (mut s, _) = lost(base, Some(2));
        let o = lost_case(base, 5000, Some(9)).run(&mut s);
        assert!(o.commands.is_empty());
        assert_eq!(
            *s.state(),
            SafetyState::Fallback {
                since: base,
                kind: FallbackKind::AlreadyReturning
            }
        );
    }

    #[test]
    fn loiter_rejected_keeps_mode_and_notices() {
        let base = Instant::now();
        let (mut s, o) = lost(base, Some(2));
        let loiter_id = o.commands[0].0;
        let o = lost_case(base, 20, Some(2))
            .outcome(
                loiter_id,
                CommandResult::Rejected(MavResult::MAV_RESULT_DENIED),
            )
            .run(&mut s);
        assert!(has_notice(&o, "Loiter rifiutato"));
        assert!(o.commands.is_empty());
        assert_eq!(o.manual, Some(ManualControl::NEUTRAL));

        let (mut s, o) = lost(base, Some(2));
        let loiter_id = o.commands[0].0;
        let o = lost_case(base, 400, Some(2))
            .outcome(loiter_id, CommandResult::NoAck)
            .run(&mut s);
        assert!(has_notice(&o, "Loiter rifiutato"));
        assert!(o.commands.is_empty());
    }

    #[test]
    fn pad_back_does_not_give_control_back() {
        let base = Instant::now();
        let (mut s, _) = lost(base, Some(2));
        let o = back(base, 2000).run(&mut s);
        assert_eq!(
            *s.state(),
            SafetyState::AwaitResume {
                since: base,
                kind: None
            }
        );
        assert_eq!(o.manual, Some(ManualControl::NEUTRAL));
        let o = back(base, 5000).run(&mut s);
        assert_eq!(cmds(&o), vec![VehicleCommand::SetMode(FlightMode::Rtl)]);
        assert_eq!(
            *s.state(),
            SafetyState::AwaitResume {
                since: base,
                kind: Some(FallbackKind::Rtl)
            }
        );
        assert_eq!(o.manual, Some(ManualControl::NEUTRAL));
    }

    #[test]
    fn pad_lost_again_while_awaiting_resume_goes_back() {
        let base = Instant::now();
        let (mut s, _) = lost(base, Some(2));
        back(base, 1000).run(&mut s);
        let o = lost_case(base, 1020, Some(5)).run(&mut s);
        assert_eq!(*s.state(), SafetyState::Lost { since: base });
        assert!(o.commands.is_empty());

        back(base, 5000).run(&mut s);
        let o = lost_case(base, 5020, Some(6)).run(&mut s);
        assert_eq!(
            *s.state(),
            SafetyState::Fallback {
                since: base,
                kind: FallbackKind::Rtl
            }
        );
        assert!(o.commands.is_empty());
        assert_eq!(o.manual, Some(ManualControl::NEUTRAL));
    }

    #[test]
    fn only_resume_kill_and_disarm_before_resuming() {
        let base = Instant::now();
        let (mut s, _) = lost(base, Some(2));
        let o = lost_case(base, 20, Some(5))
            .action(Action::Mode(FlightMode::AltHold))
            .run(&mut s);
        assert!(o.commands.is_empty());
        assert!(has_notice(&o, "Prima riprendi il comando"));

        back(base, 40).run(&mut s);
        let o = back(base, 60)
            .action(Action::Mode(FlightMode::AltHold))
            .action(Action::Takeoff)
            .run(&mut s);
        assert!(o.commands.is_empty());
        assert!(has_notice(&o, "Prima riprendi il comando"));
        // «Arma / disarma» con la scheda armata disarma (il disarmo normale).
        let o = back(base, 70).action(Action::ArmDisarm).run(&mut s);
        assert_eq!(cmds(&o), vec![VehicleCommand::Disarm]);
        let o = back(base, 80).action(Action::Kill).run(&mut s);
        assert_eq!(cmds(&o), vec![VehicleCommand::ForceDisarm]);
    }

    #[test]
    fn kill_works_in_lost_and_fallback_too() {
        let base = Instant::now();
        let (mut s, _) = lost(base, Some(2));
        let o = lost_case(base, 20, Some(5))
            .action(Action::Kill)
            .run(&mut s);
        assert_eq!(cmds(&o), vec![VehicleCommand::ForceDisarm]);
        lost_case(base, 5000, Some(5)).run(&mut s);
        let o = lost_case(base, 5020, Some(6))
            .action(Action::Kill)
            .run(&mut s);
        assert_eq!(cmds(&o), vec![VehicleCommand::ForceDisarm]);
    }

    #[test]
    fn resume_needs_centred_sticks() {
        let base = Instant::now();
        let mut s = awaiting(base);
        let before = *s.state();
        let o = back(base, 1020)
            .centred(false)
            .action(Action::Resume)
            .run(&mut s);
        assert!(has_notice(&o, "Levette non al centro"));
        assert_eq!(*s.state(), before);
        assert_eq!(o.manual, Some(ManualControl::NEUTRAL));
    }

    #[test]
    fn resume_ramps_from_neutral_in_400_ms() {
        let base = Instant::now();
        let mut s = awaiting(base);
        let start = 1020;
        let mut step = |ms: u64, resume: bool| {
            let mut case = back(base, start + ms);
            case.shaped = ManualControl::new(1000, 0, 500, 0);
            if resume {
                case = case.action(Action::Resume);
            }
            case.run(&mut s)
        };
        assert_eq!(step(0, true).manual.map(|m| m.x()), Some(0));
        assert_eq!(step(200, false).manual.map(|m| m.x()), Some(500));
        assert_eq!(step(400, false).manual.map(|m| m.x()), Some(1000));
        assert_eq!(*s.state(), SafetyState::Command);
        assert_eq!(RESUME_RAMP, Duration::from_millis(400));
    }

    #[test]
    fn ramp_scales_every_axis_around_neutral() {
        let base = Instant::now();
        let mut s = awaiting(base);
        back(base, 1020).action(Action::Resume).run(&mut s);
        // k = 0,25: x 25, y −50, z 500 + 50, r 75.
        let m = back(base, 1120).run(&mut s).manual.unwrap();
        assert_eq!((m.x(), m.y(), m.z(), m.r()), (25, -50, 550, 75));
    }

    #[test]
    fn ramp_with_dead_pad_goes_back_to_lost() {
        let base = Instant::now();
        let mut s = awaiting(base);
        back(base, 1020).action(Action::Resume).run(&mut s);
        let o = back(base, 1100).health(PadHealth::Disconnected).run(&mut s);
        assert_eq!(
            *s.state(),
            SafetyState::Lost {
                since: base + Duration::from_millis(1100)
            }
        );
        assert_eq!(o.manual, Some(ManualControl::NEUTRAL));
        assert!(o.rumble);
        assert!(!o.commands.is_empty());
    }

    #[test]
    fn resume_from_screen_works_like_the_action() {
        let base = Instant::now();
        let mut s = awaiting(base);
        back(base, 1020).intent(Intent::Resume).run(&mut s);
        assert!(matches!(s.state(), SafetyState::Ramp { .. }));

        let mut s = awaiting(base);
        let o = back(base, 1020)
            .centred(false)
            .intent(Intent::Resume)
            .run(&mut s);
        assert!(has_notice(&o, "Levette non al centro"));
    }

    #[test]
    fn resume_outside_await_resume_is_ignored() {
        let base = Instant::now();
        let mut s = command(base);
        let o = Case::at(base, 20)
            .armed(Some(true))
            .action(Action::Resume)
            .run(&mut s);
        assert_eq!(*s.state(), SafetyState::Command);
        assert!(o.commands.is_empty());
    }

    #[test]
    fn countdown_stops_only_on_resume() {
        let base = Instant::now();
        let (mut s, _) = lost(base, Some(2));
        let at = |ms| base + Duration::from_millis(ms);
        assert_eq!(s.countdown(at(0)), Some(FALLBACK_AFTER));
        assert_eq!(s.countdown(at(3000)), Some(Duration::from_secs(2)));
        assert_eq!(s.countdown(at(9000)), Some(Duration::ZERO));
        // Il joypad torna: il conto continua.
        back(base, 2000).run(&mut s);
        assert_eq!(s.countdown(at(3000)), Some(Duration::from_secs(2)));
        // Riprende a t0 + 3 s.
        back(base, 3000).action(Action::Resume).run(&mut s);
        assert_eq!(s.countdown(at(3000)), None);
        let o = back(base, 5000).run(&mut s);
        assert!(o.commands.is_empty());
        assert_eq!(*s.state(), SafetyState::Command);
    }

    /// Il ripiego annunciato è quello che l'attesa sceglie allo scadere, con gli stessi
    /// fatti: RTL con il GPS buono, Land senza, niente in un rientro; con il collegamento
    /// giù non si sa (`None`), e dopo il ripiego non c'è più.
    #[test]
    fn the_planned_fallback_is_the_one_the_timeout_sends() {
        let base = Instant::now();
        for (gps, mode, want) in [
            (true, Some(2), FallbackKind::Rtl),
            (false, Some(2), FallbackKind::Land),
            (true, Some(6), FallbackKind::AlreadyReturning),
        ] {
            let (mut s, _) = lost(base, Some(2));
            lost_case(base, 100, mode).gps(gps).run(&mut s);
            assert_eq!(s.planned_fallback(), Some(want), "{gps} {mode:?}");
            lost_case(base, 4900, mode).gps(gps).link(false).run(&mut s);
            assert_eq!(s.planned_fallback(), None, "collegamento giù");
            lost_case(base, 4950, mode).gps(gps).run(&mut s);
            assert_eq!(s.planned_fallback(), Some(want));
            lost_case(base, 5000, mode).gps(gps).run(&mut s);
            match s.state() {
                SafetyState::Fallback { kind, .. } => assert_eq!(*kind, want),
                other => panic!("{other:?}"),
            }
            assert_eq!(s.planned_fallback(), None, "dopo il ripiego");
        }
        assert_eq!(command(base).planned_fallback(), None, "fuori dall'attesa");
    }

    #[test]
    fn countdown_is_none_after_fallback() {
        let base = Instant::now();
        let (mut s, _) = lost(base, Some(2));
        lost_case(base, 5000, Some(5)).run(&mut s);
        assert_eq!(s.countdown(base + Duration::from_millis(5000)), None);
    }

    #[test]
    fn disarm_ends_the_procedure() {
        let base = Instant::now();
        let (mut s, _) = lost(base, Some(2));
        let o = lost_case(base, 100, Some(2)).armed(Some(false)).run(&mut s);
        assert_eq!(*s.state(), SafetyState::Ready);
        assert_eq!(o.manual, None);
        // Anche dal ripiego, dall'attesa, dalla rampa e dal comando.
        let (mut s, _) = lost(base, Some(2));
        lost_case(base, 5000, Some(5)).run(&mut s);
        Case::at(base, 5100).run(&mut s);
        assert_eq!(*s.state(), SafetyState::Ready);
        let mut s = awaiting(base);
        Case::at(base, 1100).run(&mut s);
        assert_eq!(*s.state(), SafetyState::Ready);
        let mut s = awaiting(base);
        back(base, 1020).action(Action::Resume).run(&mut s);
        Case::at(base, 1100).run(&mut s);
        assert_eq!(*s.state(), SafetyState::Ready);
        let mut s = command(base);
        Case::at(base, 100).run(&mut s);
        assert_eq!(*s.state(), SafetyState::Ready);
    }

    /// Revisione del task 20, I2: i motivi pubblicati prima del clic sono quelli che
    /// l'intento trova, nello stesso ordine.
    #[test]
    fn the_published_reasons_are_the_intent_checks() {
        let base = Instant::now();
        let mut s = Supervisor::new();
        let mut c = Case::at(base, 0);
        c.flight_blockers = vec!["primo".into(), "secondo".into()];
        assert_eq!(
            s.activate_blocker(Activation::Flight, &c.inputs())
                .as_deref(),
            Some("primo")
        );
        assert_eq!(s.activate_effect(Activation::Flight, &c.inputs()), None);
        let o = c
            .clone_with_intent(Intent::Activate(Activation::Flight, None))
            .run(&mut s);
        assert!(has_notice(&o, "Non si attiva: primo; secondo"));
        let silent = Case::at(base, 0).health(PadHealth::Silent);
        assert_eq!(
            s.activate_blocker(Activation::Flight, &silent.inputs())
                .as_deref(),
            Some(PAD_NOT_ALIVE)
        );
        let c = Case::at(base, 0);
        assert_eq!(s.activate_blocker(Activation::Flight, &c.inputs()), None);
        assert_eq!(s.deactivate_blocker(&c.inputs()), Some(NOT_ACTIVE));
        let s = ready(base);
        assert_eq!(
            s.activate_blocker(Activation::Flight, &c.inputs())
                .as_deref(),
            Some(ALREADY_ACTIVE)
        );
        assert_eq!(s.deactivate_blocker(&c.inputs()), None);
        assert_eq!(
            s.deactivate_blocker(&Case::at(base, 0).armed(None).inputs()),
            Some(DEACTIVATE_UNKNOWN)
        );
        let s = command(base);
        assert_eq!(
            s.deactivate_blocker(&Case::at(base, 0).armed(Some(true)).inputs()),
            Some(DEACTIVATE_ARMED)
        );
        // L'Arm del comando n. 1 è ancora in attesa: la scheda disarmata vale ignota.
        let mut s = ready(base);
        Case::at(base, 0).action(Action::ArmDisarm).run(&mut s);
        assert_eq!(
            s.deactivate_blocker(&Case::at(base, 10).inputs()),
            Some(DEACTIVATE_ARM_PENDING)
        );
    }

    /// Revisione del task 20, I2: con la scheda armata o d'armamento ignoto l'attivazione
    /// ha un effetto, detto prima del clic con i comandi che l'intento manda davvero.
    #[test]
    fn the_activation_effect_names_the_commands_it_sends() {
        let base = Instant::now();
        for (armed, mode, loiter) in [
            (Some(true), Some(FlightMode::AltHold.number()), true),
            (None, Some(FlightMode::AltHold.number()), true),
            (Some(true), None, false),
            (Some(true), Some(FlightMode::Rtl.number()), false),
        ] {
            let mut s = Supervisor::new();
            let c = Case::at(base, 0).armed(armed).mode(mode);
            let seen = s.activate_effect(Activation::Flight, &c.inputs());
            let effect = seen.map(|e| e.text()).unwrap_or_default();
            assert!(
                effect.starts_with("Scheda armata o di stato ignoto"),
                "{effect}"
            );
            assert_eq!(effect.contains("Loiter e un disarmo"), loiter, "{effect}");
            let o = c
                .clone_with_intent(Intent::Activate(Activation::Flight, seen))
                .run(&mut s);
            assert_eq!(
                cmds(&o).contains(&VehicleCommand::SetMode(FlightMode::Loiter)),
                loiter,
                "{armed:?} {mode:?}"
            );
            assert!(cmds(&o).contains(&VehicleCommand::Disarm));
            // Attivato: nessun effetto, l'attivazione non vale più.
            assert_eq!(s.activate_effect(Activation::Flight, &c.inputs()), None);
        }
        let s = Supervisor::new();
        assert_eq!(
            s.activate_effect(Activation::Flight, &Case::at(base, 0).inputs()),
            None,
            "scheda disarmata: nessun effetto"
        );
    }

    /// Revisione 2 del task 20, I1: l'effetto detto prima del clic dice anche il ripiego
    /// dopo `FALLBACK_AFTER`, ed è quello che l'attesa manda davvero allo scadere.
    #[test]
    fn the_activation_effect_names_the_fallback_it_sends() {
        let base = Instant::now();
        let after = FALLBACK_AFTER.as_millis() as u64;
        let althold = Some(FlightMode::AltHold.number());
        let rtl = Some(FlightMode::Rtl.number());
        for (mode, gps, said, sent) in [
            (althold, true, "entro 5 s chiede RTL", Some(FlightMode::Rtl)),
            (
                althold,
                false,
                "entro 5 s chiede Land",
                Some(FlightMode::Land),
            ),
            (rtl, true, "entro 5 s lascia continuare", None),
        ] {
            let mut s = Supervisor::new();
            let c = Case::at(base, 0).armed(Some(true)).mode(mode).gps(gps);
            let seen = s.activate_effect(Activation::Flight, &c.inputs());
            let effect = seen.map(|e| e.text()).unwrap_or_default();
            assert!(effect.contains(said), "{effect}");
            let o = c
                .clone_with_intent(Intent::Activate(Activation::Flight, seen))
                .run(&mut s);
            assert!(cmds(&o).contains(&VehicleCommand::Disarm));
            let o = Case::at(base, after)
                .armed(Some(true))
                .mode(mode)
                .gps(gps)
                .run(&mut s);
            assert_eq!(
                cmds(&o),
                sent.map(VehicleCommand::SetMode)
                    .into_iter()
                    .collect::<Vec<_>>(),
                "{mode:?} {gps}"
            );
        }
    }

    /// Revisione 2 del task 20, m2: «Disattiva» a joypad non attivato è rifiutato con lo
    /// stesso motivo pubblicato, anche a scheda disarmata.
    #[test]
    fn deactivate_when_not_active_says_so() {
        let base = Instant::now();
        let mut s = Supervisor::new();
        let o = Case::at(base, 0).intent(Intent::Deactivate).run(&mut s);
        assert!(has_notice(&o, NOT_ACTIVE), "{:?}", o.notices);
        assert_eq!(
            s.deactivate_blocker(&Case::at(base, 0).inputs()),
            Some(NOT_ACTIVE)
        );
    }

    /// Revisione 2 del task 20, I2: l'intento porta l'effetto confermato; se al giro
    /// dell'intento l'effetto è un altro, nessun comando e il motivo.
    #[test]
    fn an_activation_with_a_changed_effect_sends_nothing() {
        let base = Instant::now();
        let althold = Some(FlightMode::AltHold.number());
        let rtl_entry = |loiter| ArmedEntry {
            loiter,
            fallback: FallbackKind::Rtl,
        };
        for (armed, mode, gps, confirmed) in [
            // (a) nessun effetto visto, la scheda armata da un'altra parte nel frattempo.
            (Some(true), althold, true, None),
            (None, althold, true, None),
            // (b) confermato senza Loiter (la scheda era in RTL), ora in AltHold.
            (Some(true), althold, true, Some(rtl_entry(false))),
            // Il GPS perso fra la domanda e il giro: il ripiego confermato non vale più.
            (Some(true), althold, false, Some(rtl_entry(true))),
            // Confermato un effetto, la scheda disarmata nel frattempo.
            (Some(false), althold, true, Some(rtl_entry(true))),
        ] {
            let mut s = Supervisor::new();
            let o = Case::at(base, 0)
                .armed(armed)
                .mode(mode)
                .gps(gps)
                .intent(Intent::Activate(Activation::Flight, confirmed))
                .run(&mut s);
            let case = format!("{armed:?} {mode:?} {gps} {confirmed:?}");
            assert!(o.commands.is_empty(), "{case}: {:?}", cmds(&o));
            assert!(has_notice(&o, EFFECT_CHANGED), "{case}: {:?}", o.notices);
            assert_eq!(*s.state(), SafetyState::Off, "{case}");
            assert_eq!(s.activation(), None, "{case}");
        }
        // Lo stesso effetto confermato: passa.
        let mut s = Supervisor::new();
        let o = Case::at(base, 0)
            .armed(Some(true))
            .mode(althold)
            .intent(Intent::Activate(Activation::Flight, Some(rtl_entry(true))))
            .run(&mut s);
        assert_eq!(
            cmds(&o),
            vec![
                VehicleCommand::SetMode(FlightMode::Loiter),
                VehicleCommand::Disarm
            ]
        );
        assert!(has_notice(&o, &rtl_entry(true).text()));
    }

    #[test]
    fn deactivate_refused_while_armed() {
        let base = Instant::now();
        let mut s = command(base);
        for armed in [Some(true), None] {
            let o = Case::at(base, 20)
                .armed(armed)
                .intent(Intent::Deactivate)
                .run(&mut s);
            assert_eq!(*s.state(), SafetyState::Command);
            let want = match armed {
                Some(true) => DEACTIVATE_ARMED,
                _ => DEACTIVATE_UNKNOWN,
            };
            assert!(has_notice(&o, want), "{armed:?}: {:?}", o.notices);
        }
        let mut s = ready(base);
        let o = Case::at(base, 20).intent(Intent::Deactivate).run(&mut s);
        assert_eq!(*s.state(), SafetyState::Off);
        assert_eq!(s.activation(), None);
        assert_eq!(o.manual, None);
    }

    #[test]
    fn kill_and_modes_from_screen_work_when_off() {
        let base = Instant::now();
        let mut s = Supervisor::new();
        let o = Case::at(base, 0)
            .armed(Some(true))
            .intent(Intent::Kill)
            .intent(Intent::SetMode(FlightMode::Rtl))
            .run(&mut s);
        assert_eq!(
            cmds(&o),
            vec![
                VehicleCommand::ForceDisarm,
                VehicleCommand::SetMode(FlightMode::Rtl)
            ]
        );
        assert_eq!(*s.state(), SafetyState::Off);
        assert_eq!(o.manual, None);
    }

    #[test]
    fn arm_action_needs_no_arm_blockers() {
        let base = Instant::now();
        let mut s = ready(base);
        let mut c = Case::at(base, 20).action(Action::ArmDisarm);
        c.arm_blockers = vec!["Batteria del joypad".into()];
        let o = c.run(&mut s);
        assert!(o.commands.is_empty());
        assert!(has_notice(&o, "Batteria del joypad"));
        let o = Case::at(base, 40).action(Action::ArmDisarm).run(&mut s);
        assert_eq!(cmds(&o), vec![VehicleCommand::Arm]);

        let mut s = command(base);
        let o = Case::at(base, 20)
            .armed(Some(true))
            .action(Action::ArmDisarm)
            .run(&mut s);
        assert_eq!(cmds(&o), vec![VehicleCommand::Disarm]);

        // Armamento ignoto in Pronto: mai un Arm, il disarmo normale (decisione del
        // proprietario, 07/12/2026: il disarmo si deve sempre poter dare).
        let mut s = ready(base);
        let o = Case::at(base, 20)
            .armed(None)
            .action(Action::ArmDisarm)
            .run(&mut s);
        assert_eq!(cmds(&o), vec![VehicleCommand::Disarm]);
        assert_eq!(*s.state(), SafetyState::Ready);
    }

    /// Il gesto arma solo in Pronto con la scheda letta disarmata: una scheda che
    /// l'HEARTBEAT dà disarmata riporta ogni fase in Pronto prima delle azioni, e da Perso
    /// il gesto non arma senza passare dai blocchi dell'armamento.
    #[test]
    fn the_gesture_arms_only_through_ready_and_its_blockers() {
        let base = Instant::now();
        let (mut s, _) = lost(base, Some(2));
        let mut c = lost_case(base, 20, Some(5))
            .armed(Some(false))
            .action(Action::ArmDisarm);
        c.arm_blockers = vec!["Joypad vivo".into()];
        let o = c.run(&mut s);
        assert_eq!(*s.state(), SafetyState::Ready);
        assert!(o.commands.is_empty(), "{:?}", cmds(&o));
        assert!(has_notice(&o, "Non si arma: Joypad vivo"));
    }

    #[test]
    fn gestures_ignored_when_off_or_dry_run() {
        let base = Instant::now();
        let mut s = Supervisor::new();
        let o = Case::at(base, 0)
            .action(Action::Kill)
            .action(Action::ArmDisarm)
            .action(Action::Mode(FlightMode::Loiter))
            .run(&mut s);
        assert!(o.commands.is_empty() && o.notices.is_empty());

        let mut s = ready(base);
        Case::at(base, 20).intent(Intent::DryRun(true)).run(&mut s);
        assert!(s.dry_run());
        let o = Case::at(base, 40)
            .action(Action::Kill)
            .action(Action::ArmDisarm)
            .action(Action::Mode(FlightMode::Loiter))
            .run(&mut s);
        assert!(o.commands.is_empty());
        // I pulsanti a schermo restano vivi.
        let o = Case::at(base, 60).intent(Intent::Kill).run(&mut s);
        assert_eq!(cmds(&o), vec![VehicleCommand::ForceDisarm]);
    }

    #[test]
    fn dry_run_rules() {
        let base = Instant::now();
        // Fuori da Spento e Pronto non si accende, neanche col collegamento giù.
        let mut s = command(base);
        let o = Case::at(base, 20)
            .armed(Some(true))
            .intent(Intent::DryRun(true))
            .run(&mut s);
        assert!(!s.dry_run(), "non si accende con la scheda armata");
        assert!(!o.notices.is_empty());
        let o = Case::at(base, 40)
            .armed(None)
            .link(false)
            .intent(Intent::DryRun(true))
            .run(&mut s);
        assert!(!s.dry_run(), "non si accende in Comando");
        assert!(!o.notices.is_empty());
        // In Pronto con lo stato ignoto a collegamento vivo: rifiutata.
        let mut s = ready(base);
        let o = Case::at(base, 20)
            .armed(None)
            .intent(Intent::DryRun(true))
            .run(&mut s);
        assert!(!s.dry_run(), "stato d'armamento ignoto");
        assert!(!o.notices.is_empty());

        // Da Spento e da Pronto a scheda disarmata: accesa, e il flusso tace.
        let mut s = Supervisor::new();
        Case::at(base, 0).intent(Intent::DryRun(true)).run(&mut s);
        assert!(s.dry_run());
        let o = Case::at(base, 20)
            .intent(Intent::Activate(Activation::Flight, None))
            .run(&mut s);
        assert_eq!(*s.state(), SafetyState::Ready);
        assert!(s.dry_run());
        assert_eq!(o.manual, None);
        Case::at(base, 40).intent(Intent::DryRun(false)).run(&mut s);
        assert!(!s.dry_run());
        assert_eq!(Case::at(base, 60).run(&mut s).manual, Some(shaped()));

        // Si spegne quando la scheda arma o il suo stato diventa ignoto a collegamento vivo.
        for armed in [Some(true), None] {
            let mut s = ready(base);
            Case::at(base, 20).intent(Intent::DryRun(true)).run(&mut s);
            assert!(s.dry_run());
            let o = Case::at(base, 40).armed(armed).run(&mut s);
            assert!(!s.dry_run(), "{armed:?}");
            assert!(o.manual.is_some());
        }

        // Col collegamento giù si accende anche a stato ignoto, e si spegne fuori da Pronto.
        let mut s = ready(base);
        Case::at(base, 20)
            .armed(None)
            .link(false)
            .intent(Intent::DryRun(true))
            .run(&mut s);
        assert!(s.dry_run());
        let o = Case::at(base, 40)
            .armed(None)
            .link(false)
            .health(PadHealth::Silent)
            .run(&mut s);
        assert!(matches!(s.state(), SafetyState::Lost { .. }));
        assert!(!s.dry_run());
        assert_eq!(o.manual, Some(ManualControl::NEUTRAL));
        // Anche attivando su una scheda di stato ignoto.
        let mut s = Supervisor::new();
        Case::at(base, 0)
            .armed(None)
            .link(false)
            .intent(Intent::DryRun(true))
            .run(&mut s);
        assert!(s.dry_run());
        Case::at(base, 20)
            .armed(None)
            .link(false)
            .activate_seen(Activation::Bench, &s)
            .run(&mut s);
        assert!(matches!(s.state(), SafetyState::AwaitResume { .. }));
        assert!(!s.dry_run());
    }

    /// Il motivo della prova a secco che non si accende si legge prima del clic, ed è lo
    /// stesso controllo dell'intento: joypad fuori da Spento e Pronto, scheda non
    /// disarmata a collegamento vivo.
    #[test]
    fn dry_run_blocker_says_why_before_the_intent() {
        let base = Instant::now();
        let s = command(base);
        assert_eq!(
            s.dry_run_blocker(&Case::at(base, 20).inputs()),
            Some(DRY_RUN_NOT_IDLE)
        );
        let s = ready(base);
        for armed in [Some(true), None] {
            assert_eq!(
                s.dry_run_blocker(&Case::at(base, 20).armed(armed).inputs()),
                Some(DRY_RUN_NOT_DISARMED),
                "{armed:?}"
            );
        }
        assert_eq!(s.dry_run_blocker(&Case::at(base, 20).inputs()), None);
        assert_eq!(
            s.dry_run_blocker(&Case::at(base, 20).armed(None).link(false).inputs()),
            None
        );
        let mut s = ready(base);
        let o = Case::at(base, 20)
            .armed(Some(true))
            .intent(Intent::DryRun(true))
            .run(&mut s);
        let refused = format!("Prova a secco rifiutata: {DRY_RUN_NOT_DISARMED}");
        assert!(o.notices.contains(&refused), "{:?}", o.notices);
    }

    #[test]
    fn a_short_hiccup_is_not_a_loss_and_the_command_comes_back_with_the_ramp() {
        let base = Instant::now();
        for health in [PadHealth::Stale, PadHealth::Silent] {
            let mut s = command(base);
            let o = Case::at(base, 20)
                .armed(Some(true))
                .ground(Some(false))
                .health(health)
                .run(&mut s);
            assert_eq!(*s.state(), SafetyState::Command, "{health:?}");
            assert_eq!(o.manual, Some(ManualControl::NEUTRAL), "{health:?}");
            assert!(o.commands.is_empty(), "{health:?}");
            assert!(!o.rumble, "{health:?}");
            let o = Case::at(base, 400)
                .armed(Some(true))
                .ground(Some(false))
                .health(health)
                .run(&mut s);
            assert_eq!(*s.state(), SafetyState::Command, "{health:?}");
            assert!(o.commands.is_empty(), "{health:?}");
            Case::at(base, 450)
                .armed(Some(true))
                .ground(Some(false))
                .run(&mut s);
            assert_eq!(
                *s.state(),
                SafetyState::Ramp {
                    start: base + Duration::from_millis(450)
                },
                "{health:?}"
            );
        }
    }

    #[test]
    fn a_hiccup_longer_than_the_grace_is_a_loss() {
        let base = Instant::now();
        for health in [PadHealth::Stale, PadHealth::Silent] {
            let mut s = command(base);
            Case::at(base, 20)
                .armed(Some(true))
                .ground(Some(false))
                .health(health)
                .run(&mut s);
            let end = 20 + PAD_HICCUP_GRACE.as_millis() as u64;
            let o = Case::at(base, end)
                .armed(Some(true))
                .ground(Some(false))
                .mode(Some(2))
                .health(health)
                .run(&mut s);
            assert_eq!(
                *s.state(),
                SafetyState::Lost {
                    since: base + Duration::from_millis(end)
                },
                "{health:?}"
            );
            assert_eq!(
                cmds(&o),
                vec![
                    VehicleCommand::SetMode(FlightMode::Loiter),
                    VehicleCommand::Disarm
                ],
                "{health:?}"
            );
        }
    }

    #[test]
    fn a_hiccup_that_turns_into_a_disconnection_is_a_loss_at_once() {
        let base = Instant::now();
        let mut s = command(base);
        Case::at(base, 20)
            .armed(Some(true))
            .ground(Some(false))
            .health(PadHealth::Stale)
            .run(&mut s);
        Case::at(base, 40)
            .armed(Some(true))
            .ground(Some(false))
            .health(PadHealth::Disconnected)
            .run(&mut s);
        assert_eq!(
            *s.state(),
            SafetyState::Lost {
                since: base + Duration::from_millis(40)
            }
        );
    }

    #[test]
    fn a_new_hiccup_after_the_pad_came_back_gets_the_whole_grace() {
        let base = Instant::now();
        let mut s = command(base);
        let stale = |ms| {
            Case::at(base, ms)
                .armed(Some(true))
                .ground(Some(false))
                .health(PadHealth::Stale)
        };
        stale(20).run(&mut s);
        Case::at(base, 400)
            .armed(Some(true))
            .ground(Some(false))
            .run(&mut s);
        stale(600).run(&mut s);
        stale(1000).run(&mut s);
        assert!(
            matches!(s.state(), SafetyState::Command | SafetyState::Ramp { .. }),
            "{:?}",
            s.state()
        );
    }

    #[test]
    fn on_the_ground_a_stale_or_silent_pad_is_still_a_loss_at_once() {
        let base = Instant::now();
        for health in [PadHealth::Stale, PadHealth::Silent] {
            let mut s = command(base);
            Case::at(base, 20)
                .armed(Some(true))
                .ground(Some(true))
                .health(health)
                .run(&mut s);
            assert_eq!(
                *s.state(),
                SafetyState::Lost {
                    since: base + Duration::from_millis(20)
                },
                "{health:?}"
            );
        }
    }

    #[test]
    fn a_disconnected_or_absent_pad_is_a_loss_at_once() {
        let base = Instant::now();
        for health in [PadHealth::Disconnected, PadHealth::Absent] {
            let mut s = command(base);
            Case::at(base, 20)
                .armed(Some(true))
                .health(health)
                .run(&mut s);
            assert_eq!(
                *s.state(),
                SafetyState::Lost {
                    since: base + Duration::from_millis(20)
                },
                "{health:?}"
            );
        }
    }

    #[test]
    fn bench_arm_off_centre_only_in_bench_activation() {
        let base = Instant::now();
        let bench = || {
            let mut s = Supervisor::new();
            Case::at(base, 0)
                .intent(Intent::Activate(Activation::Bench, None))
                .run(&mut s);
            s
        };
        let off_centre = |ms| {
            let mut c = Case::at(base, ms)
                .centred(false)
                .intent(Intent::BenchArmOffCentre);
            c.arm_blockers = vec!["Levette non al centro".into()];
            c
        };
        let refused = |o: &SafetyOutput| {
            assert!(!cmds(o).contains(&VehicleCommand::Arm));
            assert!(!o.notices.is_empty());
        };
        // Spento e attivazione di volo: rifiutato.
        refused(&off_centre(0).run(&mut Supervisor::new()));
        refused(&off_centre(20).run(&mut ready(base)));
        // Attivazione al banco: parte con il solo blocco delle levette.
        let o = off_centre(20).run(&mut bench());
        assert_eq!(cmds(&o), vec![VehicleCommand::Arm]);
        // Ogni altro blocco dell'armamento vale anche qui.
        let mut c = off_centre(20);
        c.arm_blockers.push("Batteria del joypad".into());
        c.arm_blockers_except_sticks = vec!["Batteria del joypad".into()];
        let o = c.run(&mut bench());
        refused(&o);
        assert!(has_notice(&o, "Batteria del joypad"));
        // In prova a secco: rifiutato.
        let mut s = bench();
        Case::at(base, 10).intent(Intent::DryRun(true)).run(&mut s);
        assert!(s.dry_run());
        refused(&off_centre(20).run(&mut s));
        // Levette al centro o joypad muto: rifiutato.
        refused(&off_centre(20).centred(true).run(&mut bench()));
        refused(&off_centre(20).health(PadHealth::Silent).run(&mut bench()));
        // Con la scheda armata o di stato ignoto: rifiutato.
        for armed in [Some(true), None] {
            refused(&off_centre(20).armed(armed).run(&mut bench()));
        }
        // Dopo questo Arm un joypad muto è una perdita.
        let mut s = bench();
        off_centre(20).run(&mut s);
        Case::at(base, 40).health(PadHealth::Silent).run(&mut s);
        assert!(matches!(s.state(), SafetyState::Lost { .. }));
    }

    #[test]
    fn aux_only_from_the_profile_list() {
        let base = Instant::now();
        let mut s = ready(base);
        let aux = Action::Aux {
            function: 300,
            position: AuxPosition::High,
        };
        let o = Case::at(base, 20).action(aux.clone()).run(&mut s);
        assert!(o.commands.is_empty());
        let mut c = Case::at(base, 40).action(aux);
        c.aux_allowed = vec![300];
        let o = c.run(&mut s);
        assert_eq!(
            cmds(&o),
            vec![VehicleCommand::Aux {
                function: 300,
                position: AuxPosition::High
            }]
        );
    }

    #[test]
    fn mode_and_takeoff_actions() {
        let base = Instant::now();
        let mut s = command(base);
        let armed = |ms| Case::at(base, ms).armed(Some(true));
        let o = armed(20)
            .action(Action::Mode(FlightMode::PosHold))
            .run(&mut s);
        assert_eq!(cmds(&o), vec![VehicleCommand::SetMode(FlightMode::PosHold)]);
        let o = armed(40).action(Action::Takeoff).run(&mut s);
        assert_eq!(
            cmds(&o),
            vec![VehicleCommand::Takeoff {
                alt_m: 10.0,
                after_guided: false,
            }]
        );
        // Modo fuori da PILOT_MODES, quota assente, scheda disarmata: avviso e niente.
        let o = armed(60).mode(Some(6)).action(Action::Takeoff).run(&mut s);
        assert!(o.commands.is_empty() && !o.notices.is_empty());
        let mut c = armed(80).action(Action::Takeoff);
        c.vehicle.takeoff_alt_m = None;
        let o = c.run(&mut s);
        assert!(o.commands.is_empty() && !o.notices.is_empty());
        let mut s = ready(base);
        let o = Case::at(base, 20).action(Action::Takeoff).run(&mut s);
        assert!(o.commands.is_empty() && !o.notices.is_empty());
    }

    #[test]
    fn drive_toggle_is_not_handled_here() {
        let base = Instant::now();
        let mut s = command(base);
        let o = Case::at(base, 20)
            .armed(Some(true))
            .action(Action::DriveToggle)
            .run(&mut s);
        assert!(o.commands.is_empty() && o.notices.is_empty());
    }

    #[test]
    fn rumble_every_two_seconds_while_lost_and_awaiting() {
        let base = Instant::now();
        let (mut s, o) = lost(base, Some(2));
        assert!(o.rumble);
        assert!(!lost_case(base, 1000, Some(5)).run(&mut s).rumble);
        assert!(lost_case(base, 2000, Some(5)).run(&mut s).rumble);
        assert!(!lost_case(base, 3000, Some(5)).run(&mut s).rumble);
        // In attesa di ripresa vale lo stesso.
        assert!(back(base, 4000).run(&mut s).rumble);
        assert!(!back(base, 4020).run(&mut s).rumble);
    }

    /// Sequenze pseudo-casuali senza panico, con le invarianti della procedura:
    /// - attivo e con la scheda non disarmata il flusso c'è sempre, salvo la prova a secco,
    ///   che vale solo in Spento o Pronto a scheda disarmata o a collegamento giù, e tace;
    /// - in perdita il flusso è neutro;
    /// - dopo una perdita le levette tornano vive solo dopo «Riprendi il comando» con il
    ///   joypad vivo e le levette al centro, o quando la scheda disarma.
    #[test]
    fn invariants_hold_on_any_input() {
        let base = Instant::now();
        let mut seed: u64 = 0x9E37_79B9_7F4A_7C15;
        let mut next = move || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            seed
        };
        let healths = [
            PadHealth::Alive,
            PadHealth::Alive,
            PadHealth::Silent,
            PadHealth::Stale,
            PadHealth::Disconnected,
            PadHealth::Absent,
        ];
        let armeds = [Some(false), Some(true), None];
        let modes = [None, Some(0), Some(2), Some(5), Some(6), Some(9), Some(17)];
        let results = [
            CommandResult::Accepted,
            CommandResult::Rejected(MavResult::MAV_RESULT_FAILED),
            CommandResult::NoAck,
            CommandResult::NotSent,
            CommandResult::Superseded,
        ];
        let altitudes = [None, Some(0.0), Some(f32::NAN), Some(10.0)];
        for _ in 0..40 {
            let mut s = Supervisor::new();
            let mut ms = 0u64;
            let mut issued: Vec<CommandId> = Vec::new();
            let mut must_resume = false;
            for _ in 0..400 {
                ms += 20 + next() % 700;
                let mut c = Case::at(base, ms)
                    .health(healths[(next() % 6) as usize])
                    .armed(armeds[(next() % 3) as usize])
                    .mode(modes[(next() % 7) as usize])
                    .gps(next() % 2 == 0)
                    .centred(next() % 2 == 0)
                    .link(next() % 4 != 0);
                c.vehicle.takeoff_alt_m = altitudes[(next() % 4) as usize];
                match next() % 14 {
                    0 => c = c.activate_seen(Activation::Flight, &s),
                    1 => c = c.intent(Intent::Deactivate),
                    2 => c = c.action(Action::Resume),
                    3 => c = c.action(Action::ArmDisarm),
                    4 => c = c.intent(Intent::DryRun(next() % 2 == 0)),
                    5 => c = c.action(Action::Mode(FlightMode::Loiter)),
                    6 => c = c.intent(Intent::Activate(Activation::Bench, None)),
                    7 => c = c.intent(Intent::BenchArmOffCentre),
                    8 => c = c.action(Action::Kill),
                    9 => c = c.intent(Intent::Kill),
                    10 => c = c.intent(Intent::Resume),
                    11 => c = c.action(Action::Takeoff),
                    _ => {}
                }
                if !issued.is_empty() && next() % 3 == 0 {
                    let id = issued[(next() % issued.len() as u64) as usize];
                    c = c.outcome(id, results[(next() % 5) as usize]);
                }
                let asked_resume =
                    c.actions.contains(&Action::Resume) || c.intents.contains(&Intent::Resume);
                let (armed, link_up, centred) = (c.vehicle.armed, c.vehicle.link_up, c.centred);
                let alive = c.health == PadHealth::Alive;
                let o = c.run(&mut s);
                issued.extend(o.commands.iter().map(|(id, _)| *id));
                let state = *s.state();

                if s.dry_run() {
                    assert!(matches!(state, SafetyState::Off | SafetyState::Ready));
                    assert!(
                        !link_up || armed == Some(false),
                        "prova a secco con {armed:?}"
                    );
                    assert_eq!(o.manual, None);
                } else if state != SafetyState::Off && armed != Some(false) {
                    assert!(o.manual.is_some(), "flusso fermo con {state:?}");
                }
                let in_loss = matches!(
                    state,
                    SafetyState::Lost { .. }
                        | SafetyState::Fallback { .. }
                        | SafetyState::AwaitResume { .. }
                );
                if in_loss {
                    assert_eq!(o.manual, Some(ManualControl::NEUTRAL));
                }
                if matches!(state, SafetyState::Off | SafetyState::Ready) {
                    // La scheda ha disarmato: la procedura è finita.
                    must_resume = false;
                }
                if must_resume && matches!(state, SafetyState::Ramp { .. } | SafetyState::Command) {
                    assert!(
                        asked_resume && centred && alive,
                        "levette vive senza la ripresa: {state:?}"
                    );
                    must_resume = false;
                }
                if must_resume {
                    assert!(
                        o.manual.is_none_or(|m| m == ManualControl::NEUTRAL),
                        "levette vive prima della ripresa: {state:?}"
                    );
                }
                if in_loss {
                    must_resume = true;
                }
            }
        }
    }

    /// L'id del comando `c` in `o`.
    fn id_of(o: &SafetyOutput, c: VehicleCommand) -> CommandId {
        o.commands
            .iter()
            .find(|(_, x)| *x == c)
            .map(|(id, _)| *id)
            .unwrap_or_else(|| panic!("{c:?} non mandato: {:?}", o.commands))
    }

    #[test]
    fn a_mode_refused_by_the_gcs_is_a_failure_with_its_reason() {
        const LOITER: VehicleCommand = VehicleCommand::SetMode(FlightMode::Loiter);
        const RTL: VehicleCommand = VehicleCommand::SetMode(FlightMode::Rtl);
        const LAND: VehicleCommand = VehicleCommand::SetMode(FlightMode::Land);
        for refusal in [Refusal::BoardUnconfirmed, Refusal::BenchSilence] {
            let refused = CommandResult::Refused(refusal);
            let why = format!("rifiutato da G-Controller: {}", refusal.reason());
            for gps in [true, false] {
                let base = Instant::now();
                let (mut s, o) = lost(base, Some(2));
                let at = |ms| lost_case(base, ms, Some(2)).gps(gps);
                // Loiter rifiutato da G-Controller: avviso con il motivo, id tolto.
                let loiter = id_of(&o, LOITER);
                let o = at(20).outcome(loiter, refused).run(&mut s);
                assert!(has_notice(&o, &why), "{refusal:?}: {:?}", o.notices);
                assert!(!has_notice(&o, "collegamento non vivo"), "{:?}", o.notices);
                let o = at(40).outcome(loiter, refused).run(&mut s);
                assert!(o.notices.is_empty(), "id non tolto: {:?}", o.notices);
                // Il ripiego a 5 s, rifiutato da G-Controller: non si passa a Land, si
                // rimanda come un comando mai partito, al più una volta al secondo.
                let (asked, other) = if gps { (RTL, LAND) } else { (LAND, RTL) };
                let o = at(5000).run(&mut s);
                let first = id_of(&o, asked);
                let o = at(5020).outcome(first, refused).run(&mut s);
                assert!(
                    has_notice(&o, &why),
                    "{refusal:?}, GPS {gps}: {:?}",
                    o.notices
                );
                assert!(!cmds(&o).contains(&other), "{:?}", o.commands);
                let o = at(5500).run(&mut s);
                assert!(!cmds(&o).contains(&asked), "prima di 1 s: {:?}", o.commands);
                let o = at(6000).run(&mut s);
                let second = id_of(&o, asked);
                assert_ne!(second, first);
                // L'id vecchio è tolto: il suo esito non fa più niente.
                let o = at(6020).outcome(first, refused).run(&mut s);
                assert!(o.commands.is_empty() && o.notices.is_empty(), "{o:?}");
                // Lo stesso esito di nuovo: si rimanda, senza un avviso nuovo.
                let o = at(6040).outcome(second, refused).run(&mut s);
                assert!(o.notices.is_empty(), "{:?}", o.notices);
                let o = at(7040).run(&mut s);
                id_of(&o, asked);
                assert!(matches!(s.state(), SafetyState::Fallback { .. }));
            }
        }
    }

    #[test]
    fn failure_words_never_calls_a_refusal_a_dead_link() {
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
            let w = failure_words(CommandResult::Refused(r));
            assert_eq!(w, format!("rifiutato da G-Controller: {}", r.reason()));
            assert!(!w.contains("collegamento"), "{w}");
        }
        assert_eq!(
            failure_words(CommandResult::NotSent),
            "non partito, collegamento non vivo"
        );
        assert_eq!(
            failure_words(CommandResult::Rejected(MavResult::MAV_RESULT_DENIED)),
            "rifiutato dalla scheda"
        );
        assert_eq!(
            failure_words(CommandResult::NoAck),
            "senza risposta dalla scheda"
        );
    }

    // Le azioni della schermata di volo (task 32 del piano del volo).

    /// «Arma» dallo schermo passa dallo stesso cancello del gesto: joypad attivato per il
    /// volo e pronto, scheda disarmata, nessun blocco dell'armamento; e il suo Arm è del
    /// supervisore (`arm_pending`), come quello del gesto.
    #[test]
    fn the_screen_arm_goes_through_the_joypad_gate() {
        let base = Instant::now();
        // Joypad spento: niente Arm, con il perché, prima e dopo il clic.
        let mut s = Supervisor::new();
        let c = Case::at(base, 0).intent(Intent::Arm);
        assert_eq!(s.screen_arm_refusal(&c.inputs()), Some(SCREEN_NOT_FLYING));
        let o = c.run(&mut s);
        assert!(cmds(&o).is_empty());
        assert!(has_notice(&o, SCREEN_NOT_FLYING), "{:?}", o.notices);
        // Attivato al banco: neppure.
        let mut bench = Supervisor::new();
        Case::at(base, 0)
            .intent(Intent::Activate(Activation::Bench, None))
            .run(&mut bench);
        let o = Case::at(base, 20).intent(Intent::Arm).run(&mut bench);
        assert!(cmds(&o).is_empty());
        // Un blocco dell'armamento: niente, con la parola dello schermo.
        let mut s = ready(base);
        let mut c = Case::at(base, 20).intent(Intent::Arm);
        c.arm_blockers = vec!["Batteria del joypad".into()];
        assert_eq!(s.screen_arm_refusal(&c.inputs()), Some(SCREEN_ARM_BLOCKED));
        assert!(cmds(&c.run(&mut s)).is_empty());
        // Tutto a posto: l'Arm (1, 0), seguito come il nostro.
        let c = Case::at(base, 40).intent(Intent::Arm);
        assert_eq!(s.screen_arm_refusal(&c.inputs()), None);
        let o = c.run(&mut s);
        assert_eq!(cmds(&o), vec![VehicleCommand::Arm]);
        assert!(s.arm_pending());
        // Con l'Arm in attesa, un secondo «Arma» non parte.
        let o = Case::at(base, 60).intent(Intent::Arm).run(&mut s);
        assert!(cmds(&o).is_empty());
        // Armata: «già armato».
        Case::at(base, 80).armed(Some(true)).run(&mut s);
        let c = Case::at(base, 100).armed(Some(true)).intent(Intent::Arm);
        assert_eq!(
            s.screen_arm_refusal(&c.inputs()),
            Some(SCREEN_ALREADY_ARMED)
        );
        assert!(cmds(&c.run(&mut s)).is_empty());
        // Ignoto: niente.
        let mut s = ready(base);
        let c = Case::at(base, 20).armed(None).intent(Intent::Arm);
        assert_eq!(
            s.screen_arm_refusal(&c.inputs()),
            Some(SCREEN_ARMED_UNKNOWN)
        );
        assert!(cmds(&c.run(&mut s)).is_empty());
    }

    /// «Disarma» dallo schermo è il disarmo normale (0, 0) in ogni stato, mai quello
    /// forzato: in volo lo rifiuta la scheda.
    #[test]
    fn the_screen_disarm_is_the_normal_disarm() {
        let base = Instant::now();
        for (mut s, armed) in [
            (Supervisor::new(), Some(true)),
            (ready(base), Some(false)),
            (command(base), Some(true)),
        ] {
            let o = Case::at(base, 20)
                .armed(armed)
                .intent(Intent::Disarm)
                .run(&mut s);
            assert_eq!(cmds(&o), vec![VehicleCommand::Disarm]);
        }
    }

    /// Un decollo dallo schermo in `Command` a terra: Guided, poi NAV_TAKEOFF alla quota
    /// scritta solo dopo l'ACK accettato E l'HEARTBEAT in Guided; una volta sola.
    #[test]
    fn the_screen_takeoff_asks_guided_then_takes_off() {
        let base = Instant::now();
        let mut s = command(base);
        let c = Case::at(base, 20)
            .armed(Some(true))
            .intent(Intent::GuidedTakeoff { alt_dm: 25 });
        assert_eq!(s.screen_takeoff_refusal(&c.inputs()), None);
        let o = c.run(&mut s);
        assert_eq!(cmds(&o), vec![VehicleCommand::Guided]);
        let guided = o.commands[0].0;
        // Accettato ma l'HEARTBEAT dice ancora AltHold: si aspetta.
        let o = Case::at(base, 40)
            .armed(Some(true))
            .outcome(guided, CommandResult::Accepted)
            .run(&mut s);
        assert!(cmds(&o).is_empty());
        let busy = Case::at(base, 50).armed(Some(true));
        assert_eq!(
            s.screen_takeoff_refusal(&busy.inputs()),
            Some(SCREEN_TAKEOFF_PENDING)
        );
        let o = Case::at(base, 60)
            .armed(Some(true))
            .mode(Some(4))
            .run(&mut s);
        assert_eq!(
            cmds(&o),
            vec![VehicleCommand::Takeoff {
                alt_m: 2.5,
                after_guided: true,
            }]
        );
        let o = Case::at(base, 80)
            .armed(Some(true))
            .mode(Some(4))
            .run(&mut s);
        assert!(cmds(&o).is_empty());
    }

    /// L'HEARTBEAT in Guided senza l'ACK accettato non basta: il decollo aspetta l'esito.
    #[test]
    fn the_screen_takeoff_waits_for_the_guided_ack() {
        let base = Instant::now();
        let mut s = command(base);
        Case::at(base, 20)
            .armed(Some(true))
            .intent(Intent::GuidedTakeoff { alt_dm: 20 })
            .run(&mut s);
        let o = Case::at(base, 40)
            .armed(Some(true))
            .mode(Some(4))
            .run(&mut s);
        assert!(cmds(&o).is_empty());
    }

    /// Il decollo dallo schermo non parte: joypad non attivato per il volo, scheda non
    /// armata o d'armamento ignoto, in volo o con il suolo ignoto, quota fuori dai limiti,
    /// prova a secco, joypad da riprendere. Mai un Arm, mai un modo.
    #[test]
    fn the_screen_takeoff_refusals() {
        let base = Instant::now();
        let refusal = |s: &Supervisor, c: &Case| s.screen_takeoff_refusal(&c.inputs());
        let off = Supervisor::new();
        let c = Case::at(base, 0).armed(Some(true));
        assert_eq!(refusal(&off, &c), Some(SCREEN_NOT_FLYING));
        let r = ready(base);
        assert_eq!(
            refusal(&r, &Case::at(base, 20)),
            Some(SCREEN_TAKEOFF_ARM_FIRST)
        );
        let s = command(base);
        let armed = |ms| Case::at(base, ms).armed(Some(true));
        assert_eq!(
            refusal(&s, &armed(20).ground(Some(false))),
            Some(SCREEN_TAKEOFF_FLYING)
        );
        assert_eq!(refusal(&s, &armed(20).ground(None)), Some(GROUND_UNKNOWN));
        // Revisione del task 32, m8: con un failsafe (CRITICAL) o all'avvio (BOOT) il
        // motivo dice quello, non solo «non si sa se è a terra».
        assert_eq!(
            refusal(&s, &armed(20).system_status(Some(5))),
            Some(GROUND_FAILSAFE)
        );
        assert_eq!(
            refusal(&s, &armed(20).system_status(Some(1))),
            Some(GROUND_BOOTING)
        );
        assert_eq!(
            refusal(&s, &Case::at(base, 20).armed(None)),
            Some(SCREEN_ARMED_UNKNOWN)
        );
        let a = awaiting(base);
        assert_eq!(refusal(&a, &back(base, 1100)), Some(SCREEN_RESUME_FIRST));
        for (mut s, c) in [
            (Supervisor::new(), armed(20)),
            (ready(base), Case::at(base, 20)),
            (command(base), armed(20).ground(Some(false))),
            (command(base), armed(20).ground(None)),
            (awaiting(base), back(base, 1100)),
        ] {
            let o = c.intent(Intent::GuidedTakeoff { alt_dm: 20 }).run(&mut s);
            assert!(
                !cmds(&o).iter().any(|c| matches!(
                    c,
                    VehicleCommand::Guided | VehicleCommand::Takeoff { .. } | VehicleCommand::Arm
                )),
                "{:?}",
                cmds(&o)
            );
        }
        // Quota fuori dai limiti del campo (0,9 m e 20,1 m): niente.
        for alt_dm in [9, 201] {
            let mut s = command(base);
            let o = armed(20)
                .intent(Intent::GuidedTakeoff { alt_dm })
                .run(&mut s);
            assert!(cmds(&o).is_empty(), "{alt_dm}");
            assert!(has_notice(&o, SCREEN_TAKEOFF_ALT), "{:?}", o.notices);
        }
    }

    /// Guided rifiutato, senza risposta o non confermato dall'HEARTBEAT entro
    /// `TAKEOFF_GUIDED_WAIT`: il decollo cade con l'avviso, e un Guided arrivato dopo non
    /// fa partire niente.
    #[test]
    fn a_screen_takeoff_without_guided_is_dropped() {
        let base = Instant::now();
        for result in [
            CommandResult::Rejected(MavResult::MAV_RESULT_FAILED),
            CommandResult::NoAck,
            CommandResult::Refused(Refusal::BoardUnconfirmed),
        ] {
            let mut s = command(base);
            let o = Case::at(base, 20)
                .armed(Some(true))
                .intent(Intent::GuidedTakeoff { alt_dm: 20 })
                .run(&mut s);
            let guided = o.commands[0].0;
            let o = Case::at(base, 40)
                .armed(Some(true))
                .outcome(guided, result)
                .run(&mut s);
            assert!(has_notice(&o, "Decollo annullato"), "{:?}", o.notices);
            let o = Case::at(base, 60)
                .armed(Some(true))
                .mode(Some(4))
                .run(&mut s);
            assert!(cmds(&o).is_empty(), "{result:?}");
        }
        let mut s = command(base);
        let o = Case::at(base, 20)
            .armed(Some(true))
            .intent(Intent::GuidedTakeoff { alt_dm: 20 })
            .run(&mut s);
        let guided = o.commands[0].0;
        Case::at(base, 40)
            .armed(Some(true))
            .outcome(guided, CommandResult::Accepted)
            .run(&mut s);
        let late = 20 + TAKEOFF_GUIDED_WAIT.as_millis() as u64;
        let o = Case::at(base, late).armed(Some(true)).run(&mut s);
        assert!(has_notice(&o, "Decollo annullato"), "{:?}", o.notices);
        let o = Case::at(base, late + 20)
            .armed(Some(true))
            .mode(Some(4))
            .run(&mut s);
        assert!(cmds(&o).is_empty());
    }

    /// Task 36: il selettore «Modo» della schermata di volo vale dove il joypad cambia il
    /// modo con il suo gesto (passo 5: joypad attivato, fuori dalla prova a secco, comando
    /// in mano), ma solo attivato per il volo, come «Arma» e «Decolla»: nella prova al banco
    /// il gesto cambia il modo, lo schermo no. Per ogni caso il gesto del modo e il motivo
    /// del selettore dicono la stessa cosa, salvo il banco, dove lo schermo è più stretto.
    #[test]
    fn the_screen_mode_goes_where_the_joypad_mode_goes() {
        let base = Instant::now();
        let mut bench = Supervisor::new();
        Case::at(base, 0)
            .intent(Intent::Activate(Activation::Bench, None))
            .run(&mut bench);
        let mut dry = ready(base);
        Case::at(base, 10)
            .intent(Intent::DryRun(true))
            .run(&mut dry);
        assert!(dry.dry_run());
        let cases = [
            (
                "spento",
                Supervisor::new(),
                Case::at(base, 20),
                Some(SCREEN_NOT_FLYING),
            ),
            ("banco", bench, Case::at(base, 20), Some(SCREEN_NOT_FLYING)),
            ("a secco", dry, Case::at(base, 20), Some(SCREEN_DRY_RUN)),
            ("pronto", ready(base), Case::at(base, 20), None),
            (
                "comando",
                command(base),
                Case::at(base, 20).armed(Some(true)),
                None,
            ),
            (
                "da riprendere",
                awaiting(base),
                back(base, 1100),
                Some(SCREEN_RESUME_FIRST),
            ),
        ];
        for (name, mut s, c, want) in cases {
            assert_eq!(s.screen_mode_refusal(), want, "{name}");
            let o = c.action(Action::Mode(FlightMode::AltHold)).run(&mut s);
            let gesture = cmds(&o).contains(&VehicleCommand::SetMode(FlightMode::AltHold));
            // Al banco il gesto cambia il modo e lo schermo no: la differenza è voluta.
            let gesture_goes = want.is_none() || name == "banco";
            assert_eq!(gesture, gesture_goes, "{name}: {:?}", cmds(&o));
        }
    }

    /// Revisione del task 32, m1: il controllo di «Decolla» è quello dell'avanzamento.
    /// Nel giro in cui l'HEARTBEAT dice armata per un Arm non nostro (il supervisore è
    /// ancora Pronto) o in cui il joypad smette di dare segni di vita, un «Decolla» in
    /// coda non manda Guided.
    #[test]
    fn the_screen_takeoff_wants_the_pilot_in_command() {
        let base = Instant::now();
        let mut s = ready(base);
        let c = Case::at(base, 20)
            .armed(Some(true))
            .intent(Intent::GuidedTakeoff { alt_dm: 20 });
        assert_eq!(
            s.screen_takeoff_refusal(&c.inputs()),
            Some(SCREEN_NOT_IN_COMMAND)
        );
        let o = c.run(&mut s);
        assert!(
            !cmds(&o).contains(&VehicleCommand::Guided),
            "{:?}",
            cmds(&o)
        );
        let mut s = command(base);
        let o = Case::at(base, 20)
            .armed(Some(true))
            .health(PadHealth::Silent)
            .intent(Intent::GuidedTakeoff { alt_dm: 20 })
            .run(&mut s);
        assert!(
            !cmds(&o).contains(&VehicleCommand::Guided),
            "{:?}",
            cmds(&o)
        );
    }

    /// Revisione del task 32, m3: un decollo annullato dopo il Guided accettato dice che
    /// la scheda resta in Guided; annullato prima dell'accettazione no.
    #[test]
    fn a_takeoff_dropped_after_guided_says_the_board_stays_guided() {
        let base = Instant::now();
        let mut s = command(base);
        let o = Case::at(base, 20)
            .armed(Some(true))
            .intent(Intent::GuidedTakeoff { alt_dm: 20 })
            .run(&mut s);
        let guided = o.commands[0].0;
        Case::at(base, 40)
            .armed(Some(true))
            .outcome(guided, CommandResult::Accepted)
            .run(&mut s);
        let o = Case::at(base, 60)
            .armed(Some(true))
            .ground(Some(false))
            .run(&mut s);
        assert!(has_notice(&o, SCREEN_STAYS_GUIDED), "{:?}", o.notices);
        let mut s = command(base);
        Case::at(base, 20)
            .armed(Some(true))
            .intent(Intent::GuidedTakeoff { alt_dm: 20 })
            .run(&mut s);
        let o = Case::at(base, 40)
            .armed(Some(true))
            .ground(Some(false))
            .run(&mut s);
        assert!(has_notice(&o, "Decollo annullato"), "{:?}", o.notices);
        assert!(!has_notice(&o, SCREEN_STAYS_GUIDED), "{:?}", o.notices);
    }

    /// Task 32, giro 4 (m2): con la scheda disarmata «Atterra» della pagina è spento. Il
    /// decollo annullato dopo il Guided accettato perché la scheda si è disarmata dice che
    /// resta in Guided, disarmata, senza consigliare «Atterra».
    #[test]
    fn a_takeoff_dropped_disarmed_does_not_advise_land() {
        let base = Instant::now();
        let mut s = command(base);
        let o = Case::at(base, 20)
            .armed(Some(true))
            .intent(Intent::GuidedTakeoff { alt_dm: 20 })
            .run(&mut s);
        let guided = o.commands[0].0;
        Case::at(base, 40)
            .armed(Some(true))
            .outcome(guided, CommandResult::Accepted)
            .run(&mut s);
        let o = Case::at(base, 60).armed(Some(false)).run(&mut s);
        assert!(
            has_notice(&o, SCREEN_STAYS_GUIDED_DISARMED),
            "{:?}",
            o.notices
        );
        assert!(!has_notice(&o, "Atterra"), "{:?}", o.notices);
        for tail in [SCREEN_STAYS_GUIDED_DISARMED, SCREEN_MAY_BE_GUIDED_DISARMED] {
            assert!(!tail.contains("Atterra"), "{tail}");
        }
    }

    /// Task 32, giri 3 e 4 (m2, m3): il decollo fatto cadere da un comando diretto. Un modo
    /// o il Land scelgono il modo: nessuna coda. Un disarmo o «Spegni i motori»: con il
    /// Guided accettato o l'HEARTBEAT in Guided la scheda resta in Guided, disarmata; con il
    /// Guided partito senza risposta può esserlo; con il Guided trattenuto dal runtime
    /// (`hold_guided`) non è partito, e la scheda non ci va.
    #[test]
    fn a_direct_command_says_where_the_board_may_stay() {
        let base = Instant::now();
        let cases = [
            (Interruption::Mode, true, false, false, None),
            (Interruption::Land, false, true, false, None),
            (
                Interruption::Disarm,
                true,
                false,
                false,
                Some(SCREEN_STAYS_GUIDED_DISARMED),
            ),
            (
                Interruption::Kill,
                false,
                true,
                false,
                Some(SCREEN_STAYS_GUIDED_DISARMED),
            ),
            (
                Interruption::Disarm,
                false,
                false,
                false,
                Some(SCREEN_MAY_BE_GUIDED_DISARMED),
            ),
            (
                Interruption::Kill,
                false,
                false,
                false,
                Some(SCREEN_MAY_BE_GUIDED_DISARMED),
            ),
            (Interruption::Disarm, false, false, true, None),
            (Interruption::Kill, false, false, true, None),
        ];
        for (what, accepted, guided, held, tail) in cases {
            let mut s = command(base);
            let o = Case::at(base, 20)
                .armed(Some(true))
                .intent(Intent::GuidedTakeoff { alt_dm: 20 })
                .run(&mut s);
            let id = o.commands[0].0;
            if held {
                s.hold_guided(id);
            }
            if accepted {
                Case::at(base, 40)
                    .armed(Some(true))
                    .outcome(id, CommandResult::Accepted)
                    .run(&mut s);
            }
            let notice = s.drop_screen_takeoff(what, guided);
            let notice = notice.unwrap_or_else(|| panic!("{what:?}: nessun avviso"));
            assert!(notice.starts_with(SCREEN_TAKEOFF_OVERRIDDEN), "{notice}");
            for t in [
                SCREEN_STAYS_GUIDED,
                SCREEN_STAYS_GUIDED_DISARMED,
                SCREEN_MAY_BE_GUIDED_DISARMED,
            ] {
                assert_eq!(notice.contains(t), tail == Some(t), "{what:?}: {notice}");
            }
            assert_eq!(s.drop_screen_takeoff(what, guided), None, "{what:?}");
        }
    }

    /// Ri-revisione del task 32, N6: il Guided senza risposta (gli ACK persi) con
    /// l'HEARTBEAT fresco in Guided, o l'attesa scaduta con l'HEARTBEAT in Guided e il
    /// Guided ancora senza esito: l'avviso dice che la scheda resta in Guided e che cosa
    /// fare. Con l'HEARTBEAT in un altro modo, o non fresco, no.
    #[test]
    fn a_guided_without_answer_seen_in_guided_says_the_board_stays_guided() {
        let base = Instant::now();
        for (mode, status, stays) in [
            (Some(GUIDED_MODE), Some(3), true),
            (Some(2), Some(3), false),
            (Some(GUIDED_MODE), None, false),
        ] {
            let mut s = command(base);
            let o = Case::at(base, 20)
                .armed(Some(true))
                .intent(Intent::GuidedTakeoff { alt_dm: 20 })
                .run(&mut s);
            let guided = o.commands[0].0;
            let o = Case::at(base, 40)
                .armed(Some(true))
                .mode(mode)
                .system_status(status)
                .outcome(guided, CommandResult::NoAck)
                .run(&mut s);
            assert!(has_notice(&o, "Decollo annullato"), "{:?}", o.notices);
            assert_eq!(
                has_notice(&o, SCREEN_STAYS_GUIDED),
                stays,
                "{mode:?} {status:?}: {:?}",
                o.notices
            );
        }
        let mut s = command(base);
        Case::at(base, 20)
            .armed(Some(true))
            .intent(Intent::GuidedTakeoff { alt_dm: 20 })
            .run(&mut s);
        let late = TAKEOFF_GUIDED_WAIT.as_millis() as u64 + 40;
        let o = Case::at(base, late)
            .armed(Some(true))
            .mode(Some(GUIDED_MODE))
            .run(&mut s);
        assert!(has_notice(&o, "Decollo annullato"), "{:?}", o.notices);
        assert!(has_notice(&o, SCREEN_STAYS_GUIDED), "{:?}", o.notices);
        assert!(SCREEN_STAYS_GUIDED.contains("Atterra"));
    }

    /// Fra Guided e NAV_TAKEOFF decide il pilota: un modo dal joypad o dallo schermo,
    /// «Arma / disarma», «Disarma», «Spegni i motori», la scheda che si disarma o non
    /// risulta più a terra, il joypad perso: il decollo cade.
    #[test]
    fn anything_the_pilot_does_cancels_the_screen_takeoff() {
        let base = Instant::now();
        let start = |s: &mut Supervisor| {
            let o = Case::at(base, 20)
                .armed(Some(true))
                .intent(Intent::GuidedTakeoff { alt_dm: 20 })
                .run(s);
            let guided = o.commands[0].0;
            Case::at(base, 40)
                .armed(Some(true))
                .outcome(guided, CommandResult::Accepted)
                .run(s);
        };
        let armed = |ms| Case::at(base, ms).armed(Some(true));
        let cancels: Vec<Case> = vec![
            armed(60).action(Action::Mode(FlightMode::Loiter)),
            armed(60).intent(Intent::SetMode(FlightMode::Loiter)),
            armed(60).intent(Intent::Disarm),
            armed(60).intent(Intent::Kill),
            armed(60).action(Action::ArmDisarm),
            armed(60).ground(Some(false)),
            armed(60).ground(None),
            Case::at(base, 60).armed(Some(false)),
            Case::at(base, 60).armed(None),
            armed(60).health(PadHealth::Silent),
        ];
        for (n, c) in cancels.into_iter().enumerate() {
            let mut s = command(base);
            start(&mut s);
            c.run(&mut s);
            let o = Case::at(base, 80)
                .armed(Some(true))
                .mode(Some(4))
                .run(&mut s);
            assert!(
                !cmds(&o)
                    .iter()
                    .any(|c| matches!(c, VehicleCommand::Takeoff { .. })),
                "caso {n}: {:?}",
                cmds(&o)
            );
        }
    }
}
