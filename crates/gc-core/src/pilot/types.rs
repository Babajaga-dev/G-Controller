//! Vocabolario del pilota: joypad, levette, comandi e azioni.
//!
//! Solo tipi e funzioni pure: nessun thread, nessuna libreria del joypad.

use std::time::{Duration, Instant};

use mavlink::dialects::ardupilotmega::{
    MavCmd, MavMessage, MavResult, COMMAND_LONG_DATA, MANUAL_CONTROL_DATA,
};
use serde::{Deserialize, Serialize};

use super::safety::ArmedEntry;
use super::{LIFE_SILENCE, SNAPSHOT_MAX_AGE};
use crate::modes::copter_mode_name;

/// Numero di assi del joypad.
pub const AXES: usize = 6;

/// Assi come li dà SDL: levette −1..1 (y in alto negativa), grilletti 0..1.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub enum PadAxis {
    LeftX,
    LeftY,
    RightX,
    RightY,
    LeftTrigger,
    RightTrigger,
}

impl PadAxis {
    pub const ALL: [PadAxis; AXES] = [
        PadAxis::LeftX,
        PadAxis::LeftY,
        PadAxis::RightX,
        PadAxis::RightY,
        PadAxis::LeftTrigger,
        PadAxis::RightTrigger,
    ];

    /// Posizione dell'asse in `PadReading::axes`.
    pub fn index(self) -> usize {
        self as usize
    }

    /// Vero per le quattro levette, falso per i grilletti.
    pub fn is_stick(self) -> bool {
        !matches!(self, PadAxis::LeftTrigger | PadAxis::RightTrigger)
    }
}

/// Pulsanti del gamepad standard di SDL3; `LeftTrigger` e `RightTrigger` sono virtuali
/// (grilletto premuto oltre 0,6, lasciato sotto 0,4: lo decide il lettore).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub enum PadButton {
    South,
    East,
    West,
    North,
    Back,
    Guide,
    Start,
    LeftStick,
    RightStick,
    LeftShoulder,
    RightShoulder,
    DpadUp,
    DpadDown,
    DpadLeft,
    DpadRight,
    Misc1,
    Touchpad,
    LeftTrigger,
    RightTrigger,
}

impl PadButton {
    pub const ALL: [PadButton; 19] = [
        PadButton::South,
        PadButton::East,
        PadButton::West,
        PadButton::North,
        PadButton::Back,
        PadButton::Guide,
        PadButton::Start,
        PadButton::LeftStick,
        PadButton::RightStick,
        PadButton::LeftShoulder,
        PadButton::RightShoulder,
        PadButton::DpadUp,
        PadButton::DpadDown,
        PadButton::DpadLeft,
        PadButton::DpadRight,
        PadButton::Misc1,
        PadButton::Touchpad,
        PadButton::LeftTrigger,
        PadButton::RightTrigger,
    ];

    /// Bit del pulsante nella maschera `PadReading::buttons`.
    pub fn bit(self) -> u32 {
        1 << (self as u32)
    }
}

/// Aspetto del joypad, per le icone.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PadStyle {
    Xbox,
    PlayStation,
    /// Switch Pro e Joy-Con: i pulsanti hanno le scritte Nintendo, con B in basso e A a
    /// destra (SDL li chiama per posizione).
    Nintendo,
}

/// Collegamento del joypad al PC.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PadBus {
    Wired,
    Wireless,
    Unknown,
}

/// Identità di un joypad collegato.
#[derive(Debug, Clone, PartialEq)]
pub struct PadInfo {
    pub guid: String,
    pub name: String,
    pub style: PadStyle,
    pub bus: PadBus,
    pub sensors: bool,
    /// La mappa che SDL usa ora per il joypad (`SDL_GetGamepadMapping`), byte per byte;
    /// vuota se SDL non la dà o se non è testo UTF-8 valido (il motivo lo dice l'avviso della
    /// sorgente, `PadPoll.notice`). Entra nell'impronta della prova al banco
    /// ([`super::config::fingerprint`]) com'è, mai riordinata: vuota, la prova non si
    /// registra e non vale.
    pub sdl_mapping: String,
}

/// Batteria del joypad.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PadBattery {
    /// Il livello non è noto.
    Unknown,
    /// Joypad via cavo, senza batteria.
    NoBattery,
    Percent {
        pct: u8,
        charging: bool,
    },
}

/// Una lettura del joypad scelto.
#[derive(Debug, Clone, PartialEq)]
pub struct PadReading {
    pub info: PadInfo,
    pub axes: [f32; AXES],
    pub buttons: u32,
    pub battery: PadBattery,
    /// Segnali di vita dall'ultima poll.
    pub life: u32,
}

/// Esito di una poll del lettore.
#[derive(Debug, Clone, PartialEq)]
pub struct PadPoll {
    pub pads: Vec<PadInfo>,
    pub selected: Option<PadReading>,
    pub disconnected: bool,
    pub notice: Option<String>,
}

/// Sorgente di joypad: SDL nel programma vero, un finto nei test e in `--sim`.
pub trait PadInput: Send {
    fn poll(&mut self) -> PadPoll;
    fn select(&mut self, guid: Option<&str>);
    fn rumble(&mut self, low: f32, high: f32, d: Duration);
}

/// Costruisce la sorgente dentro il thread che la userà.
pub type PadFactory = Box<dyn FnOnce() -> Result<Box<dyn PadInput>, String> + Send>;

/// Stato del joypad condiviso dal lettore con il thread del pilota.
#[derive(Debug, Clone, PartialEq)]
pub struct PadSnapshot {
    pub pad: Option<PadInfo>,
    pub taken_at: Instant,
    pub life_at: Option<Instant>,
    pub life_hz: f32,
    pub axes: [f32; AXES],
    pub buttons: u32,
    pub battery: PadBattery,
    pub disconnected_at: Option<Instant>,
    /// Due joypad con lo stesso GUID collegati.
    pub twins: bool,
}

/// Cambio di stato di un pulsante.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ButtonEdge {
    pub button: PadButton,
    pub pressed: bool,
    pub at: Instant,
}

/// Salute del joypad, dalla più grave alla migliore.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PadHealth {
    Absent,
    Disconnected,
    Stale,
    Silent,
    Alive,
}

/// Giudica la fotografia: assente, scollegata, vecchia, muta o viva (in quest'ordine).
pub fn pad_health(s: Option<&PadSnapshot>, now: Instant) -> PadHealth {
    let Some(s) = s.filter(|s| s.pad.is_some()) else {
        return PadHealth::Absent;
    };
    if s.disconnected_at.is_some() {
        return PadHealth::Disconnected;
    }
    if now.saturating_duration_since(s.taken_at) > SNAPSHOT_MAX_AGE {
        return PadHealth::Stale;
    }
    match s.life_at {
        Some(t) if now.saturating_duration_since(t) <= LIFE_SILENCE => PadHealth::Alive,
        _ => PadHealth::Silent,
    }
}

/// Posizione delle levette, da −1 a 1 (salita positiva verso l'alto).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Sticks {
    pub pitch: f32,
    pub roll: f32,
    pub climb: f32,
    pub yaw: f32,
}

/// Valori di MANUAL_CONTROL già nei limiti: x, y, r in ±1000, z in 0..=1000 con 500 a riposo.
/// I campi sono privati: non si costruisce un valore fuori limite.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ManualControl {
    x: i16,
    y: i16,
    z: i16,
    r: i16,
}

impl ManualControl {
    /// Tutto fermo: la salita a metà corsa.
    pub const NEUTRAL: ManualControl = ManualControl {
        x: 0,
        y: 0,
        z: 500,
        r: 0,
    };

    /// Porta x, y, r in ±1000 e z in 0..=1000.
    pub fn new(x: i32, y: i32, z: i32, r: i32) -> Self {
        // I limiti stanno in i16: il cast dopo il clamp non perde nulla.
        Self {
            x: x.clamp(-1000, 1000) as i16,
            y: y.clamp(-1000, 1000) as i16,
            z: z.clamp(0, 1000) as i16,
            r: r.clamp(-1000, 1000) as i16,
        }
    }

    pub fn x(&self) -> i16 {
        self.x
    }

    pub fn y(&self) -> i16 {
        self.y
    }

    pub fn z(&self) -> i16 {
        self.z
    }

    pub fn r(&self) -> i16 {
        self.r
    }

    /// MANUAL_CONTROL per la scheda: tutti e quattro gli assi, nessun pulsante, nessuna estensione.
    pub fn to_message(&self, target_system: u8) -> MavMessage {
        MavMessage::MANUAL_CONTROL(MANUAL_CONTROL_DATA {
            x: self.x,
            y: self.y,
            z: self.z,
            r: self.r,
            target: target_system,
            ..MANUAL_CONTROL_DATA::DEFAULT
        })
    }
}

/// Risposta delle levette: Normale o Cine (più morbida su rollio, beccheggio e imbardata).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DriveMode {
    Normal,
    Cine,
}

/// Modi di volo che il pilota può chiedere.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub enum FlightMode {
    AltHold,
    Loiter,
    Rtl,
    Land,
    PosHold,
    Brake,
    SmartRtl,
}

impl FlightMode {
    pub const ALL: [FlightMode; 7] = [
        FlightMode::AltHold,
        FlightMode::Loiter,
        FlightMode::Rtl,
        FlightMode::Land,
        FlightMode::PosHold,
        FlightMode::Brake,
        FlightMode::SmartRtl,
    ];

    /// Numero del modo in ArduCopter.
    pub const fn number(self) -> u32 {
        match self {
            FlightMode::AltHold => 2,
            FlightMode::Loiter => 5,
            FlightMode::Rtl => 6,
            FlightMode::Land => 9,
            FlightMode::PosHold => 16,
            FlightMode::Brake => 17,
            FlightMode::SmartRtl => 21,
        }
    }

    pub fn from_number(n: u32) -> Option<FlightMode> {
        FlightMode::ALL.into_iter().find(|m| m.number() == n)
    }

    /// Nome del modo, quello di ArduCopter.
    pub fn name(self) -> &'static str {
        copter_mode_name(self.number()).expect("ogni FlightMode ha un nome in modes.rs")
    }
}

/// Vero se il modo è un rientro o un atterraggio, che il pilota non deve disturbare:
/// RTL 6, Land 9, SmartRTL 21, Auto_RTL 27.
pub fn returning(mode: u32) -> bool {
    matches!(mode, 6 | 9 | 21 | 27)
}

/// Posizione di una funzione ausiliaria (param2 0, 1, 2).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub enum AuxPosition {
    Low,
    Middle,
    High,
}

/// Azione che un gesto può chiedere.
#[derive(Debug, Clone, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub enum Action {
    ArmDisarm,
    Kill,
    Resume,
    Mode(FlightMode),
    DriveToggle,
    Takeoff,
    Aux {
        function: u16,
        position: AuxPosition,
    },
}

/// Quanto è pericolosa un'azione: decide il gesto che la richiede.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum RiskClass {
    Critical,
    High,
    Medium,
    Low,
}

impl Action {
    pub fn class(&self) -> RiskClass {
        match self {
            Action::Kill => RiskClass::Critical,
            Action::ArmDisarm
            | Action::Resume
            | Action::Takeoff
            | Action::Mode(FlightMode::Rtl | FlightMode::Land | FlightMode::SmartRtl) => {
                RiskClass::High
            }
            Action::Mode(_) | Action::DriveToggle => RiskClass::Medium,
            Action::Aux { .. } => RiskClass::Low,
        }
    }

    /// Nome in italiano, per l'interfaccia.
    pub fn name(&self) -> String {
        match self {
            Action::ArmDisarm => "Arma / disarma".into(),
            Action::Kill => "Spegni i motori".into(),
            Action::Resume => "Riprendi il comando".into(),
            Action::Mode(m) => format!("Modo {}", m.name()),
            Action::DriveToggle => "Cine / Normale".into(),
            Action::Takeoff => "Decollo".into(),
            Action::Aux { function, position } => {
                let p = match position {
                    AuxPosition::Low => "basso",
                    AuxPosition::Middle => "centro",
                    AuxPosition::High => "alto",
                };
                format!("Funzione {function} ({p})")
            }
        }
    }
}

/// Famiglia di un gesto.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GestureKind {
    Press,
    DoublePress,
    Hold,
    Combo,
}

/// Gesto sui pulsanti del joypad.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum Gesture {
    Press(PadButton),
    DoublePress(PadButton),
    Hold(PadButton),
    Combo(PadButton, PadButton),
}

impl Gesture {
    pub fn kind(&self) -> GestureKind {
        match self {
            Gesture::Press(_) => GestureKind::Press,
            Gesture::DoublePress(_) => GestureKind::DoublePress,
            Gesture::Hold(_) => GestureKind::Hold,
            Gesture::Combo(..) => GestureKind::Combo,
        }
    }

    /// Pulsanti coinvolti, nell'ordine del gesto.
    pub fn buttons(&self) -> Vec<PadButton> {
        match *self {
            Gesture::Press(b) | Gesture::DoublePress(b) | Gesture::Hold(b) => vec![b],
            Gesture::Combo(a, b) => vec![a, b],
        }
    }
}

/// Un'azione legata a un gesto.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Binding {
    pub action: Action,
    pub gesture: Gesture,
}

/// Mappa dei pulsanti.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ButtonMap {
    pub bindings: Vec<Binding>,
}

impl ButtonMap {
    /// I modi di volo che la mappa offre su un pulsante, nell'ordine di `FlightMode::ALL` e
    /// senza ripetizioni: sono anche i modi del selettore «Modo» della schermata di volo
    /// (task 36 del piano del volo), una lista sola con il joypad.
    pub fn modes(&self) -> Vec<FlightMode> {
        FlightMode::ALL
            .into_iter()
            .filter(|m| self.bindings.iter().any(|b| b.action == Action::Mode(*m)))
            .collect()
    }

    /// I modi del selettore «Modo» della schermata di volo: quelli di `modes` senza Land,
    /// che la schermata ha già nel suo pulsante «Atterra» (task 36, m2: un comando solo per
    /// la stessa cosa).
    pub fn screen_modes(&self) -> Vec<FlightMode> {
        let mut out = self.modes();
        out.retain(|m| *m != FlightMode::Land);
        out
    }
}

/// Comando che il pilota manda alla scheda con COMMAND_LONG.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum VehicleCommand {
    SetMode(FlightMode),
    /// Il modo Guided (4, `Mode::Number::GUIDED` in `ArduCopter/mode.h`), solo per il
    /// decollo dallo schermo (`Intent::GuidedTakeoff`): non è un `FlightMode`, perché il
    /// joypad non lo offre su nessun pulsante.
    Guided,
    Arm,
    Disarm,
    /// Spegne i motori anche in volo (param2 21196): solo dietro il gesto critico
    /// o il pulsante a schermo con conferma.
    ForceDisarm,
    /// NAV_TAKEOFF alla quota `alt_m` sopra casa. `after_guided`: il decollo dallo schermo,
    /// che segue il Guided accettato; il worker non lo manda se dopo quel Guided ha aperto un
    /// altro comando (`Refusal::TakeoffAfter`) e lo ripete solo con l'HEARTBEAT in Guided.
    /// Senza, il gesto «Decollo» nel modo del pilota: si ripete come ogni comando.
    Takeoff {
        alt_m: f32,
        after_guided: bool,
    },
    Aux {
        function: u16,
        position: AuxPosition,
    },
}

/// Il numero del modo Guided in ArduCopter (`Mode::Number::GUIDED`, `ArduCopter/mode.h`).
pub const GUIDED_MODE: u32 = 4;

/// Param2 di COMPONENT_ARM_DISARM che forza lo spegnimento dei motori.
const FORCE_DISARM_MAGIC: f32 = 21196.0;

impl VehicleCommand {
    pub fn mav_cmd(&self) -> MavCmd {
        match self {
            VehicleCommand::SetMode(_) | VehicleCommand::Guided => MavCmd::MAV_CMD_DO_SET_MODE,
            VehicleCommand::Arm | VehicleCommand::Disarm | VehicleCommand::ForceDisarm => {
                MavCmd::MAV_CMD_COMPONENT_ARM_DISARM
            }
            VehicleCommand::Takeoff { .. } => MavCmd::MAV_CMD_NAV_TAKEOFF,
            VehicleCommand::Aux { .. } => MavCmd::MAV_CMD_DO_AUX_FUNCTION,
        }
    }

    /// COMMAND_LONG per `target` (sistema, componente) con il contatore `confirmation`.
    pub fn to_command_long(&self, target: (u8, u8), confirmation: u8) -> MavMessage {
        let mut d = COMMAND_LONG_DATA {
            command: self.mav_cmd(),
            target_system: target.0,
            target_component: target.1,
            confirmation,
            ..COMMAND_LONG_DATA::DEFAULT
        };
        match *self {
            VehicleCommand::SetMode(m) => {
                d.param1 = 1.0;
                d.param2 = m.number() as f32;
            }
            VehicleCommand::Guided => {
                d.param1 = 1.0;
                d.param2 = GUIDED_MODE as f32;
            }
            VehicleCommand::Arm => d.param1 = 1.0,
            VehicleCommand::Disarm => {}
            VehicleCommand::ForceDisarm => d.param2 = FORCE_DISARM_MAGIC,
            VehicleCommand::Takeoff { alt_m, .. } => {
                d.param3 = 1.0;
                d.param7 = alt_m;
            }
            VehicleCommand::Aux { function, position } => {
                d.param1 = f32::from(function);
                d.param2 = match position {
                    AuxPosition::Low => 0.0,
                    AuxPosition::Middle => 1.0,
                    AuxPosition::High => 2.0,
                };
            }
        }
        MavMessage::COMMAND_LONG(d)
    }
}

/// Numero con cui il pilota segue un comando.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct CommandId(pub u32);

/// Come è finito un comando.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum CommandResult {
    Accepted,
    Rejected(MavResult),
    /// Nessuna risposta dopo tutti i tentativi.
    NoAck,
    /// Sostituito da un comando più recente.
    Superseded,
    /// Il decollo dallo schermo senza risposta, non ripetuto: l'HEARTBEAT non dice più
    /// Guided (`VehicleCommand::Takeoff` con `after_guided`).
    NotRepeated,
    /// Mai partito (collegamento non vivo).
    NotSent,
    /// Mai partito: G-Controller l'ha rifiutato, con il motivo.
    Refused(Refusal),
}

/// Le parole di `CommandResult::NotRepeated`.
pub const NOT_REPEATED: &str = "senza risposta, non ripetuto: la scheda non risulta in Guided";

/// Perché G-Controller non manda un comando.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Refusal {
    /// «Silenzia tutto» della prova al banco in corso.
    BenchSilence,
    /// «Spegni i motori» aspetta ancora la risposta: armare o disarmare non lo
    /// sostituisce.
    KillPending,
    /// L'identità della scheda non è dimostrata (`LinkStats::identity_confirmed`
    /// falso): un comando che può far partire i motori non va a una scheda di
    /// cui non si sa chi è (vedi `Worker::command_route`).
    BoardUnconfirmed,
    /// Il decollo dallo schermo (`VehicleCommand::Takeoff` con `after_guided`): dopo
    /// l'ultimo Guided il worker ha aperto un altro comando, che sul filo lo precede. In
    /// Loiter, AltHold o PosHold la scheda decollerebbe: non parte (ri-revisione del task
    /// 32, N1).
    TakeoffAfter(Interruption),
    /// Il decollo dallo schermo senza l'ultimo Guided accettato dalla scheda.
    TakeoffWithoutGuided,
    /// Il decollo dallo schermo con l'ultimo HEARTBEAT che non dice Guided: la scheda ha
    /// cambiato modo da sola (un failsafe) o per un'altra sorgente (un'altra GCS, il
    /// radiocomando), e in Loiter, AltHold o PosHold decollerebbe (task 32, giro 3, M1).
    TakeoffNotInGuided,
}

impl Refusal {
    /// Il motivo, per l'interfaccia.
    pub fn reason(self) -> &'static str {
        match self {
            Refusal::BenchSilence => "silenzio della prova al banco",
            Refusal::KillPending => "«Spegni i motori» aspetta ancora la risposta della scheda",
            Refusal::BoardUnconfirmed => {
                "identità della scheda non ancora confermata: aspetta la sua risposta o ricollegati"
            }
            Refusal::TakeoffAfter(Interruption::Mode) => {
                "decollo annullato, dopo il Guided è stato chiesto un altro modo"
            }
            Refusal::TakeoffAfter(Interruption::Land) => {
                "decollo annullato, dopo il Guided è stato chiesto il Land"
            }
            Refusal::TakeoffAfter(Interruption::Arm) => {
                "decollo annullato, dopo il Guided è stato chiesto un Arm"
            }
            Refusal::TakeoffAfter(Interruption::Disarm) => {
                "decollo annullato, dopo il Guided è stato chiesto il disarmo"
            }
            Refusal::TakeoffAfter(Interruption::Kill) => {
                "decollo annullato, dopo il Guided è stato chiesto «Spegni i motori»"
            }
            Refusal::TakeoffAfter(Interruption::Aux) => {
                "decollo annullato, dopo il Guided è stata chiesta una funzione ausiliaria"
            }
            Refusal::TakeoffWithoutGuided => {
                "decollo annullato, il Guided non risulta accettato dalla scheda"
            }
            Refusal::TakeoffNotInGuided => "decollo annullato, la scheda non risulta in Guided",
        }
    }
}

/// Il primo comando aperto nel worker dopo l'ultimo Guided (`Refusal::TakeoffAfter`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Interruption {
    /// Un modo diverso da Land (dal joypad, dalla fascia, dallo schermo).
    Mode,
    /// Il Land («Atterra», il gesto, la fascia).
    Land,
    Arm,
    Disarm,
    /// «Spegni i motori».
    Kill,
    /// Una funzione ausiliaria.
    Aux,
}

impl Interruption {
    /// Il comando, a parole, per gli avvisi (`SCREEN_TAKEOFF_OVERRIDDEN`).
    pub fn words(self) -> &'static str {
        match self {
            Interruption::Mode => "un altro modo",
            Interruption::Land => "il Land",
            Interruption::Arm => "un Arm",
            Interruption::Disarm => "il disarmo",
            Interruption::Kill => "«Spegni i motori»",
            Interruption::Aux => "una funzione ausiliaria",
        }
    }

    /// Che cosa vuol dire `cmd` per un decollo dallo schermo che aspetta dopo il Guided;
    /// `None` per il Guided, che ricomincia, e per i decolli.
    pub fn of(cmd: &VehicleCommand) -> Option<Interruption> {
        match cmd {
            VehicleCommand::SetMode(FlightMode::Land) => Some(Interruption::Land),
            VehicleCommand::SetMode(_) => Some(Interruption::Mode),
            VehicleCommand::Arm => Some(Interruption::Arm),
            VehicleCommand::Disarm => Some(Interruption::Disarm),
            VehicleCommand::ForceDisarm => Some(Interruption::Kill),
            VehicleCommand::Aux { .. } => Some(Interruption::Aux),
            VehicleCommand::Guided | VehicleCommand::Takeoff { .. } => None,
        }
    }
}

/// Come si attiva il joypad.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Activation {
    Flight,
    Bench,
}

/// Richieste dell'interfaccia al thread del pilota.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Intent {
    /// L'attivazione, con l'effetto che il pilota ha visto e confermato prima del clic
    /// (`PilotStatus::activate_effect`; `None`: nessun effetto detto). Il supervisore la
    /// rifiuta se l'effetto del giro dell'intento è un altro (`safety::EFFECT_CHANGED`).
    Activate(Activation, Option<ArmedEntry>),
    Deactivate,
    Resume,
    Kill,
    SetMode(FlightMode),
    /// Un modo del selettore «Modo» della schermata di volo (task 36): parte dalla maniglia
    /// come `SetMode` (la strada dei comandi diretti), ma solo se il selettore vale adesso
    /// (`Supervisor::screen_mode_refusal`, controllato sotto il lucchetto dei comandi
    /// diretti con l'ultimo giro); altrimenti non parte e un avviso lo dice.
    ScreenMode(FlightMode),
    /// «Arma» della schermata di volo: lo stesso armamento del gesto del joypad, dallo
    /// stesso cancello (`Supervisor::screen_arm_refusal`).
    Arm,
    /// «Disarma» della schermata di volo: il disarmo normale (0, 0), che la scheda
    /// rifiuta in volo. Parte dalla maniglia, come «Spegni i motori».
    Disarm,
    /// «Decolla» della schermata di volo alla quota `alt_dm` (decimetri sopra casa): il
    /// supervisore manda Guided e, confermato, NAV_TAKEOFF
    /// (`Supervisor::screen_takeoff_refusal`).
    GuidedTakeoff {
        alt_dm: u16,
    },
    DryRun(bool),
    ConfirmPropsOff(bool),
    BenchStopStream,
    BenchMuteAll,
    BenchStallReader,
    BenchArmOffCentre,
    ConfigChanged,
}

#[cfg(test)]
mod tests {
    use super::*;

    fn params(m: &MavMessage) -> (f32, f32, f32, f32, MavCmd, u8, u8, u8) {
        match m {
            MavMessage::COMMAND_LONG(d) => (
                d.param1,
                d.param2,
                d.param3,
                d.param7,
                d.command,
                d.confirmation,
                d.target_system,
                d.target_component,
            ),
            other => panic!("non è un COMMAND_LONG: {other:?}"),
        }
    }

    #[test]
    fn manual_control_clamps_and_never_sends_int16_max() {
        let m = ManualControl::new(2000, -2000, -5, i16::MAX as i32);
        assert_eq!((m.x(), m.y(), m.z(), m.r()), (1000, -1000, 0, 1000));
        let n = ManualControl::NEUTRAL;
        assert_eq!((n.x(), n.y(), n.z(), n.r()), (0, 0, 500, 0));
        assert_eq!(ManualControl::new(0, 0, 5000, 0).z(), 1000);
    }

    #[test]
    fn manual_control_message_targets_the_board() {
        match ManualControl::new(1, 2, 3, 4).to_message(7) {
            MavMessage::MANUAL_CONTROL(d) => {
                assert_eq!(d.target, 7);
                assert_eq!((d.x, d.y, d.z, d.r), (1, 2, 3, 4));
                assert_eq!((d.buttons, d.buttons2, d.enabled_extensions), (0, 0, 0));
            }
            other => panic!("messaggio inatteso: {other:?}"),
        }
    }

    #[test]
    fn vehicle_commands_encode_as_arducopter_expects() {
        let c = 3;
        let t = (1, 1);
        let casi = [
            (
                VehicleCommand::SetMode(FlightMode::Loiter),
                MavCmd::MAV_CMD_DO_SET_MODE,
                1.0,
                5.0,
                0.0,
                0.0,
            ),
            (
                VehicleCommand::Guided,
                MavCmd::MAV_CMD_DO_SET_MODE,
                1.0,
                4.0,
                0.0,
                0.0,
            ),
            (
                VehicleCommand::Arm,
                MavCmd::MAV_CMD_COMPONENT_ARM_DISARM,
                1.0,
                0.0,
                0.0,
                0.0,
            ),
            (
                VehicleCommand::Disarm,
                MavCmd::MAV_CMD_COMPONENT_ARM_DISARM,
                0.0,
                0.0,
                0.0,
                0.0,
            ),
            (
                VehicleCommand::ForceDisarm,
                MavCmd::MAV_CMD_COMPONENT_ARM_DISARM,
                0.0,
                21196.0,
                0.0,
                0.0,
            ),
            (
                VehicleCommand::Takeoff {
                    alt_m: 1.5,
                    after_guided: false,
                },
                MavCmd::MAV_CMD_NAV_TAKEOFF,
                0.0,
                0.0,
                1.0,
                1.5,
            ),
            (
                VehicleCommand::Aux {
                    function: 9,
                    position: AuxPosition::High,
                },
                MavCmd::MAV_CMD_DO_AUX_FUNCTION,
                9.0,
                2.0,
                0.0,
                0.0,
            ),
        ];
        for (cmd, mav, p1, p2, p3, p7) in casi {
            let m = cmd.to_command_long(t, c);
            assert_eq!(cmd.mav_cmd(), mav, "{cmd:?}");
            assert_eq!(params(&m), (p1, p2, p3, p7, mav, c, 1, 1), "{cmd:?}");
        }
    }

    #[test]
    fn no_command_carries_2989() {
        // 2989 è il valore di forzatura dell'armamento in param2: gli ingressi che
        // portano 2989 in altri campi (quota del decollo, funzione ausiliaria) non
        // devono arrivare a param2.
        let mut tutti = vec![
            VehicleCommand::Arm,
            VehicleCommand::Disarm,
            VehicleCommand::ForceDisarm,
            VehicleCommand::Takeoff {
                alt_m: 2989.0,
                after_guided: false,
            },
        ];
        tutti.extend(FlightMode::ALL.map(VehicleCommand::SetMode));
        for position in [AuxPosition::Low, AuxPosition::Middle, AuxPosition::High] {
            tutti.push(VehicleCommand::Aux {
                function: 2989,
                position,
            });
        }
        for cmd in tutti {
            assert_ne!(params(&cmd.to_command_long((1, 1), 0)).1, 2989.0, "{cmd:?}");
        }
    }

    #[test]
    fn pad_health_order() {
        let t0 = Instant::now() + Duration::from_secs(10);
        let ms = Duration::from_millis;
        let mut s = PadSnapshot {
            pad: Some(PadInfo {
                guid: "g".into(),
                name: "n".into(),
                style: PadStyle::Xbox,
                bus: PadBus::Wired,
                sensors: false,
                sdl_mapping: "m".into(),
            }),
            taken_at: t0,
            life_at: Some(t0),
            life_hz: 100.0,
            axes: [0.0; AXES],
            buttons: 0,
            battery: PadBattery::Unknown,
            disconnected_at: None,
            twins: false,
        };
        assert_eq!(pad_health(None, t0), PadHealth::Absent);
        assert_eq!(pad_health(Some(&s), t0), PadHealth::Alive);
        s.taken_at = t0 - ms(100);
        s.life_at = Some(t0 - ms(100));
        assert_eq!(pad_health(Some(&s), t0), PadHealth::Alive);
        s.taken_at = t0 - ms(101);
        assert_eq!(pad_health(Some(&s), t0), PadHealth::Stale);
        s.taken_at = t0;
        s.life_at = Some(t0 - ms(150));
        assert_eq!(pad_health(Some(&s), t0), PadHealth::Alive);
        s.life_at = Some(t0 - ms(151));
        assert_eq!(pad_health(Some(&s), t0), PadHealth::Silent);
        s.life_at = None;
        assert_eq!(pad_health(Some(&s), t0), PadHealth::Silent);
        s.life_at = Some(t0);
        s.disconnected_at = Some(t0);
        assert_eq!(pad_health(Some(&s), t0), PadHealth::Disconnected);
        s.disconnected_at = None;
        s.pad = None;
        assert_eq!(pad_health(Some(&s), t0), PadHealth::Absent);
    }

    #[test]
    fn action_classes() {
        use RiskClass::*;
        assert_eq!(Action::Kill.class(), Critical);
        for a in [
            Action::ArmDisarm,
            Action::Resume,
            Action::Takeoff,
            Action::Mode(FlightMode::Rtl),
            Action::Mode(FlightMode::Land),
            Action::Mode(FlightMode::SmartRtl),
        ] {
            assert_eq!(a.class(), High, "{a:?}");
        }
        for a in [
            Action::Mode(FlightMode::AltHold),
            Action::Mode(FlightMode::Loiter),
            Action::Mode(FlightMode::PosHold),
            Action::Mode(FlightMode::Brake),
            Action::DriveToggle,
        ] {
            assert_eq!(a.class(), Medium, "{a:?}");
        }
        assert_eq!(
            Action::Aux {
                function: 9,
                position: AuxPosition::Low
            }
            .class(),
            Low
        );
    }

    #[test]
    fn button_bits_are_distinct() {
        let mut maschera = 0u32;
        for b in PadButton::ALL {
            assert_eq!(maschera & b.bit(), 0, "{b:?}");
            maschera |= b.bit();
        }
        assert_eq!(maschera.count_ones(), 19);
    }

    #[test]
    fn returning_modes() {
        for m in [6, 9, 21, 27] {
            assert!(returning(m), "{m}");
        }
        for m in [2, 5, 16, 17] {
            assert!(!returning(m), "{m}");
        }
    }

    #[test]
    fn flight_modes_round_trip_and_have_names() {
        for m in FlightMode::ALL {
            assert_eq!(FlightMode::from_number(m.number()), Some(m));
        }
        assert_eq!(FlightMode::from_number(0), None);
        let nomi = [
            "AltHold",
            "Loiter",
            "RTL",
            "Land",
            "PosHold",
            "Brake",
            "Smart_RTL",
        ];
        assert_eq!(FlightMode::ALL.len(), nomi.len());
        for (m, nome) in FlightMode::ALL.into_iter().zip(nomi) {
            assert_eq!(m.name(), nome);
        }
    }

    #[test]
    fn pilot_modes_match_flight_modes() {
        let numeri =
            [FlightMode::AltHold, FlightMode::Loiter, FlightMode::PosHold].map(FlightMode::number);
        assert_eq!(crate::pilot::PILOT_MODES, numeri);
    }

    #[test]
    fn action_names_are_in_italian() {
        let casi = [
            (Action::ArmDisarm, "Arma / disarma"),
            (Action::Kill, "Spegni i motori"),
            (Action::Resume, "Riprendi il comando"),
            (Action::Mode(FlightMode::Loiter), "Modo Loiter"),
            (Action::DriveToggle, "Cine / Normale"),
            (Action::Takeoff, "Decollo"),
            (
                Action::Aux {
                    function: 9,
                    position: AuxPosition::High,
                },
                "Funzione 9 (alto)",
            ),
            (
                Action::Aux {
                    function: 10,
                    position: AuxPosition::Low,
                },
                "Funzione 10 (basso)",
            ),
            (
                Action::Aux {
                    function: 11,
                    position: AuxPosition::Middle,
                },
                "Funzione 11 (centro)",
            ),
        ];
        for (azione, nome) in casi {
            assert_eq!(azione.name(), nome);
        }
    }

    #[test]
    fn gestures_list_their_buttons() {
        use PadButton::*;
        assert_eq!(Gesture::Press(South).kind(), GestureKind::Press);
        assert_eq!(Gesture::Combo(Back, Start).kind(), GestureKind::Combo);
        assert_eq!(Gesture::Combo(Back, Start).buttons(), vec![Back, Start]);
        assert_eq!(Gesture::Hold(North).buttons(), vec![North]);
        assert_eq!(Gesture::DoublePress(East).kind(), GestureKind::DoublePress);
    }

    #[test]
    fn aux_action_refuses_unknown_fields() {
        // Il lettore TOML rifiuta già da sé le chiavi sconosciute nelle varianti struttura:
        // con serde_json si vede l'attributo `deny_unknown_fields` di `Action` da solo.
        let buona = r#"{"Aux":{"function":9,"position":"High"}}"#;
        assert_eq!(
            serde_json::from_str::<Action>(buona).expect("azione"),
            Action::Aux {
                function: 9,
                position: AuxPosition::High
            }
        );
        let in_piu = r#"{"Aux":{"function":9,"position":"High","extra":1}}"#;
        let e = serde_json::from_str::<Action>(in_piu).expect_err("chiave in più");
        assert!(e.to_string().contains("extra"), "{e}");
    }

    #[test]
    fn axes_index_matches_all() {
        for (i, a) in PadAxis::ALL.iter().enumerate() {
            assert_eq!(a.index(), i);
        }
        assert!(PadAxis::RightY.is_stick());
        assert!(!PadAxis::LeftTrigger.is_stick());
    }
}
