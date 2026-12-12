//! Motori: Quad X, comando di prova e di stop, parametri RC e
//! registro della calibrazione degli ESC.
//!
//! Solo calcoli e dati, senza I/O: il file del registro sta in
//! `calib::esc_register`.
//!
//! La scheda gira con ArduCopter V4.8.0-dev, una build del fork del
//! proprietario (FC_Raspy); i fatti del firmware sono letti su ArduPilot
//! `master` a monte. Ogni fatto cita il file da cui viene: «master
//! (4.8.0-dev), letto il 01/12/2026». Dove è scritto «uguale in Copter-4.7.3»
//! anche il file della versione stabile è stato riletto lo stesso giorno.
//!
//! Gli assi sono quelli del corpo, come in `pose`: X avanti, Y destra, Z giù.
//! L'angolo di un motore è quello di `AP_MotorsMatrix`: gradi dal muso,
//! positivi verso destra (in senso orario visto dall'alto).
//!
//! Il verso (CCW, CW) è quello che il firmware si aspetta, visto dall'alto: il
//! fattore d'imbardata della tabella del telaio (`AP_MOTORS_MATRIX_YAW_FACTOR_CCW`
//! = 1, `_CW` = −1, libraries/AP_Motors/AP_MotorsMatrix.h, master (4.8.0-dev),
//! letto il 01/12/2026). Il verso in cui gira davvero ciascun motore di questo
//! drone non è un dato della scheda: lo conferma l'operatore al banco, senza
//! eliche.
//!
//! Un parametro non letto non si indovina mai: la mappa, il controllo RC e il
//! confronto con il registro rispondono «non letto», nominando i parametri.

use std::fmt;

use serde::{Deserialize, Serialize};

use crate::checks::ParamLookup;
use crate::params::same_value;
use crate::text::it_num;

/// Il `SERVOn_FUNCTION` di MotorN vale questo + N, da Motor1 = 33 a
/// Motor8 = 40 (`k_motor1` … `k_motor8`, libraries/SRV_Channel/SRV_Channel.h,
/// master (4.8.0-dev), letto il 01/12/2026).
const SERVO_FUNCTION_MOTOR0: f32 = 32.0;

/// Le uscite SERVO1…SERVO16, che la scheda elenca sempre. Questa scheda (Linux,
/// `HAL_PROGRAM_SIZE_LIMIT_KB` 4096 in libraries/AP_HAL/board/linux.h) ha
/// `NUM_SERVO_CHANNELS` = 32 (libraries/SRV_Channel/SRV_Channel_config.h), e
/// SERVO17…SERVO32 compaiono nell'elenco solo con `SERVO_32_ENABLE` diverso da
/// 0: il parametro porta `AP_PARAM_FLAG_ENABLE` (libraries/SRV_Channel/SRV_Channels.cpp,
/// libraries/AP_Param/AP_Param.cpp); master (4.8.0-dev), letti dalla revisione
/// del task 9 il 01/12/2026. Il dump della scheda del 18/11 ha `SERVO_32_ENABLE` 0.
const SERVO_OUTPUTS_BASE: u8 = 16;
/// Vedi [`SERVO_OUTPUTS_BASE`].
const SERVO_OUTPUTS_MAX: u8 = 32;

/// Limite del firmware al timeout della prova motori, in secondi
/// (`MOTOR_TEST_TIMEOUT_SEC` = 600, applicato come `MIN(timeout_sec, 600)`,
/// ArduCopter/motor_test.cpp, master (4.8.0-dev), letto il 01/12/2026; uguale
/// in Copter-4.7.3). `MIN` è `a < b ? a : b`: un timeout NaN diventa 600 s per
/// motore, e un timeout negativo finisce in un `uint32_t`, che non è definito.
/// Per questo il tempo passa sempre da [`SequenceSeconds`].
pub const MOTOR_TEST_TIMEOUT_MAX_S: f32 = 600.0;

/// Il timeout più corto di un comando di prova, in secondi (scelta della
/// procedura, decisione 6 del piano).
pub const SEQUENCE_SECONDS_MIN: f32 = 1.0;

/// Il timeout più lungo di un comando di prova, in secondi (scelta della
/// procedura, decisione 6 del piano). Durante la prova il firmware spegne i
/// failsafe del gas e della GCS e solo il timeout la ferma: un motore non gira
/// più di 3 s dopo l'ultimo comando anche se G-Controller si chiude.
pub const SEQUENCE_SECONDS_MAX: f32 = 3.0;

const _: () = assert!(SEQUENCE_SECONDS_MAX <= MOTOR_TEST_TIMEOUT_MAX_S);
const _: () = assert!(SEQUENCE_SECONDS_MIN <= SEQUENCE_SECONDS_MAX);

/// Il passo della sequenza in multipli del timeout T: ogni motore gira per T,
/// le uscite restano al minimo finché sono passati 1,5 · T dalla sua partenza,
/// poi parte il motore dopo; dopo l'ultimo la prova finisce subito
/// (`motor_test_output`, `motor_test_timeout_ms*1.5`, ArduCopter/motor_test.cpp,
/// master (4.8.0-dev), letto il 01/12/2026; uguale in Copter-4.7.3).
pub const MOTOR_TEST_STEP_FACTOR: f32 = 1.5;

/// Il gas in percentuale più alto che il firmware accetta: oltre, il PWM resta
/// 0 e la prova si ferma (`motor_test_throttle_value <= 100`,
/// ArduCopter/motor_test.cpp, master (4.8.0-dev), letto il 01/12/2026).
pub const MOTOR_TEST_PERCENT_MAX: f32 = 100.0;

/// Fuori da [`MOTOR_TEST_PWM_MIN`, `MOTOR_TEST_PWM_MAX`] µs la prova motori si
/// ferma (`RC_Channel::RC_MIN_LIMIT_PWM` = 800 e `RC_MAX_LIMIT_PWM` = 2200,
/// libraries/RC_Channel/RC_Channel.h; il controllo è in `motor_test_output`,
/// ArduCopter/motor_test.cpp; master (4.8.0-dev), letti il 01/12/2026).
pub const MOTOR_TEST_PWM_MIN: u16 = 800;
/// Vedi [`MOTOR_TEST_PWM_MIN`].
pub const MOTOR_TEST_PWM_MAX: u16 = 2200;

/// `MOTOR_TEST_THROTTLE_PERCENT` e `MOTOR_TEST_THROTTLE_PWM`, il `param2` di
/// `MAV_CMD_DO_MOTOR_TEST` (MAVLink `common.xml`, enum
/// `MOTOR_TEST_THROTTLE_TYPE`).
pub const MOTOR_TEST_THROTTLE_PERCENT: u8 = 0;
/// Vedi [`MOTOR_TEST_THROTTLE_PERCENT`].
pub const MOTOR_TEST_THROTTLE_PWM: u8 = 1;

/// `MOTOR_TEST_ORDER_SEQUENCE`, il `param6` (MAVLink `common.xml`). ArduCopter
/// non lo legge (`handle_MAV_CMD_DO_MOTOR_TEST`,
/// ArduCopter/GCS_MAVLink_Copter.cpp, master (4.8.0-dev), letto il 01/12/2026):
/// il `param1` è sempre il numero nella sequenza di prova. G-Controller manda
/// comunque il valore che ArduCopter presume.
pub const MOTOR_TEST_ORDER_SEQUENCE: u8 = 1;

/// Tetto del gas della prova motori in percentuale (scelta della procedura):
/// senza eliche basta a vedere partire e girare ogni motore, e un errore di
/// comando non porta mai un motore oltre un quinto della corsa.
pub const THROTTLE_CAP_PCT: f32 = 20.0;

/// `RCn_MIN` dei canali di rollio, beccheggio, gas e imbardata non deve
/// superare questo valore, e `RCn_MAX` non deve stare sotto
/// [`RC_CALIB_MAX_LIMIT_PWM`] (`RC_CALIB_MIN_LIMIT_PWM` = 1300 e
/// `RC_CALIB_MAX_LIMIT_PWM` = 1700, libraries/RC_Channel/RC_Channel.h;
/// confronto in `AP_Arming::rc_checks_copter_sub`,
/// libraries/AP_Arming/AP_Arming.cpp; master (4.8.0-dev), letti il 01/12/2026;
/// il confronto è uguale in Copter-4.7.3).
pub const RC_CALIB_MIN_LIMIT_PWM: f32 = 1300.0;
/// Vedi [`RC_CALIB_MIN_LIMIT_PWM`].
pub const RC_CALIB_MAX_LIMIT_PWM: f32 = 1700.0;

/// I canali RC del firmware (`NUM_RC_CHANNELS` = 16,
/// libraries/RC_Channel/RC_Channel.h, master (4.8.0-dev), letto il 01/12/2026);
/// `RCMAP_*` va da 1 a 16 (@Range, libraries/AP_RCMapper/AP_RCMapper.cpp).
pub const RC_CHANNELS: u8 = 16;

/// Il `MOT_PWM_TYPE` più alto che il firmware conosce: 0 Normal … 2
/// OneShot125 … 9 PWMAngle (@Values, libraries/AP_Motors/AP_MotorsMulticopter.cpp,
/// master (4.8.0-dev), letto il 01/12/2026).
const MOT_PWM_TYPE_MAX: f32 = 9.0;

/// Le lettere della prova motori, nell'ordine di prova del firmware: sono il
/// `param1` di `MAV_CMD_DO_MOTOR_TEST` (A = 1 … D = 4), che ArduCopter
/// confronta con l'ordine di prova della tabella del telaio
/// (`AP_MotorsMatrix::_output_test_seq`, `_test_order[i] == motor_seq`,
/// libraries/AP_Motors/AP_MotorsMatrix.cpp, master (4.8.0-dev), letto il
/// 01/12/2026). Sul Quad X vanno in senso orario dal motore anteriore destro.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Letter {
    A,
    B,
    C,
    D,
}

impl Letter {
    pub const ALL: [Letter; 4] = [Letter::A, Letter::B, Letter::C, Letter::D];

    /// Il numero nella sequenza di prova, da 1 a 4.
    pub fn seq(self) -> u8 {
        match self {
            Letter::A => 1,
            Letter::B => 2,
            Letter::C => 3,
            Letter::D => 4,
        }
    }

    /// La posizione in [`Letter::ALL`] e in [`QuadMap::slots`], da 0 a 3.
    pub fn index(self) -> usize {
        usize::from(self.seq() - 1)
    }

    pub fn name(self) -> &'static str {
        match self {
            Letter::A => "A",
            Letter::B => "B",
            Letter::C => "C",
            Letter::D => "D",
        }
    }
}

/// Il verso di rotazione atteso, visto dall'alto.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Spin {
    Ccw,
    Cw,
}

impl Spin {
    pub fn name(self) -> &'static str {
        match self {
            Spin::Ccw => "CCW",
            Spin::Cw => "CW",
        }
    }
}

/// Un motore del Quad X.
#[derive(Debug, Clone, PartialEq)]
pub struct MotorSlot {
    pub letter: Letter,
    /// Il numero del motore del firmware (MotorN, `SERVOn_FUNCTION` = 32 + N).
    pub motor: u8,
    /// Le uscite n con `SERVOn_FUNCTION` = 32 + `motor`, in ordine, fra tutte
    /// quelle lette: di solito una. Nessuna è un motore senza uscita, più di
    /// una un motore su più uscite: la mappa si disegna lo stesso, ma una prova
    /// parte solo con un'uscita per motore ([`QuadMap::start_outputs`]).
    pub outputs: Vec<u8>,
    pub position: &'static str,
    pub spin: Spin,
    /// Gradi dal muso, positivi verso destra.
    pub angle_deg: f32,
}

impl MotorSlot {
    /// L'uscita del motore, se è una sola.
    pub fn output(&self) -> Option<u8> {
        match self.outputs.as_slice() {
            [n] => Some(*n),
            _ => None,
        }
    }

    /// "A · OUT1 · CCW"; "A · senza uscita · CCW" se nessuna uscita ha la
    /// funzione del motore; "A · OUT1+OUT5 · CCW" se ne ha più di una.
    /// Un'uscita non letta non arriva mai qui: la mappa si rifiuta
    /// ([`MapError::UnreadOutputs`]).
    pub fn label(&self) -> String {
        let out = if self.outputs.is_empty() {
            "senza uscita".to_string()
        } else {
            out_list(&self.outputs, "+")
        };
        format!("{} · {out} · {}", self.letter.name(), self.spin.name())
    }
}

/// "OUT4, OUT16" (o con un altro separatore).
fn out_list(outputs: &[u8], sep: &str) -> String {
    let list: Vec<String> = outputs.iter().map(|n| format!("OUT{n}")).collect();
    list.join(sep)
}

/// I quattro motori, in ordine di lettera (`slots[letter.index()]`).
#[derive(Debug, Clone, PartialEq)]
pub struct QuadMap {
    pub slots: [MotorSlot; 4],
}

impl QuadMap {
    /// Le uscite di A, B, C e D per avviare una prova (sequenza, motore
    /// singolo, ESC al massimo, rampa): ogni motore deve avere una e una sola
    /// uscita. Con un motore senza uscita il firmware accetta la prova lo
    /// stesso (`AP_Motors::motor_test_checks` non guarda il telaio, "not all
    /// the outputs have to be assigned"; libraries/AP_Motors/AP_Motors_Class.cpp,
    /// master (4.8.0-dev), letto dalla revisione del task 9 il 01/12/2026),
    /// arma con i failsafe spenti e quella lettera non fa girare niente; con un
    /// motore su più uscite una lettera fa girare più motori.
    pub fn start_outputs(&self) -> Result<[u8; 4], StartError> {
        let one = |s: &MotorSlot| match s.outputs.as_slice() {
            [n] => Ok(*n),
            [] => Err(StartError::MotorWithoutOutput {
                letter: s.letter,
                motor: s.motor,
            }),
            many => Err(StartError::MotorOnSeveralOutputs {
                letter: s.letter,
                motor: s.motor,
                outputs: many.to_vec(),
            }),
        };
        let [a, b, c, d] = &self.slots;
        Ok([one(a)?, one(b)?, one(c)?, one(d)?])
    }
}

/// Perché una prova motori non parte con questa mappa (la mappa si disegna
/// lo stesso).
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum StartError {
    /// Nessuna uscita ha la funzione del motore.
    MotorWithoutOutput { letter: Letter, motor: u8 },
    /// Il motore è su più uscite.
    MotorOnSeveralOutputs {
        letter: Letter,
        motor: u8,
        outputs: Vec<u8>,
    },
}

impl fmt::Display for StartError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            StartError::MotorWithoutOutput { letter, motor } => write!(
                f,
                "Il motore {} non ha un'uscita: nessun SERVOn_FUNCTION vale {}.",
                letter.name(),
                it_num(SERVO_FUNCTION_MOTOR0 + f32::from(*motor))
            ),
            StartError::MotorOnSeveralOutputs {
                letter, outputs, ..
            } => write!(
                f,
                "Il motore {} è su più uscite ({}): una lettera farebbe girare più motori.",
                letter.name(),
                out_list(outputs, ", ")
            ),
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub enum MapError {
    /// `FRAME_CLASS` e `FRAME_TYPE` letti non sono 1 e 1.
    NotQuadX { class: f32, kind: f32 },
    /// Il parametro non è stato letto.
    Missing(&'static str),
    /// Queste uscite non hanno `SERVOn_FUNCTION` letto: il firmware fa girare
    /// ogni uscita con la funzione di un motore, quindi senza leggerle tutte la
    /// mappa non si può dire completa.
    UnreadOutputs(Vec<u8>),
}

impl fmt::Display for MapError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            MapError::NotQuadX { class, kind } => write!(
                f,
                "FRAME_CLASS {} e FRAME_TYPE {}: la pagina conosce solo il Quad X (1 e 1)",
                it_num(*class),
                it_num(*kind)
            ),
            MapError::Missing(name) => write!(f, "{name} non letto"),
            MapError::UnreadOutputs(outputs) => write!(
                f,
                "Uscite non lette ({}): {}",
                outputs.len(),
                unread_runs(outputs).join(", ")
            ),
        }
    }
}

/// Le uscite non lette in parole, nell'ordine dato: tre o più consecutive
/// diventano "da SERVO1_FUNCTION a SERVO32_FUNCTION", le altre si elencano. Così
/// il motivo più lungo (32 uscite) resta una riga e non si accorcia mai.
fn unread_runs(outputs: &[u8]) -> Vec<String> {
    let name = |n: u8| format!("SERVO{n}_FUNCTION");
    let mut parts = Vec::new();
    let mut i = 0;
    while i < outputs.len() {
        let mut j = i;
        while j + 1 < outputs.len() && outputs[j].checked_add(1) == Some(outputs[j + 1]) {
            j += 1;
        }
        if j >= i + 2 {
            parts.push(format!("da {} a {}", name(outputs[i]), name(outputs[j])));
        } else {
            parts.extend(outputs[i..=j].iter().map(|n| name(*n)));
        }
        i = j + 1;
    }
    parts
}

/// Una riga del Quad X: lettera, motore, angolo, verso, posizione.
type QuadRow = (Letter, u8, f32, Spin, &'static str);

/// Il Quad X del firmware (`FRAME_CLASS` 1, `FRAME_TYPE` 1), in ordine di
/// lettera. Viene da `AP_MotorsMatrix::setup_quad_matrix`, caso
/// `MOTOR_FRAME_TYPE_X` (libraries/AP_Motors/AP_MotorsMatrix.cpp, master
/// (4.8.0-dev), letto il 01/12/2026; uguale in Copter-4.7.3), che elenca
/// {angolo, fattore d'imbardata, ordine di prova} con il numero del motore
/// uguale all'indice + 1: Motor1 {45, CCW, 1}, Motor2 {−135, CCW, 3},
/// Motor3 {−45, CW, 4}, Motor4 {135, CW, 2}. `add_motor` dà rollio =
/// cos(angolo + 90°) e beccheggio = cos(angolo): 45° è avanti a destra.
const QUAD_X: [QuadRow; 4] = [
    (Letter::A, 1, 45.0, Spin::Ccw, "anteriore destro"),
    (Letter::B, 4, 135.0, Spin::Cw, "posteriore destro"),
    (Letter::C, 2, -135.0, Spin::Ccw, "posteriore sinistro"),
    (Letter::D, 3, -45.0, Spin::Cw, "anteriore sinistro"),
];

/// Le uscite non lette, secondo `SERVO_32_ENABLE` letto (vedi
/// [`SERVO_OUTPUTS_BASE`]):
/// - 0: SERVO17…32 sono nascoste, bastano SERVO1…16; se una di SERVO17…32 è
///   letta lo stesso, devono esserlo tutte;
/// - ogni altro valore, NaN compreso: servono tutte e 32;
/// - non letto: non si sa quante uscite elenca la scheda, e la mappa si rifiuta.
fn unread_outputs(p: &dyn ParamLookup) -> Result<Vec<u8>, MapError> {
    let enable = p
        .value("SERVO_32_ENABLE")
        .ok_or(MapError::Missing("SERVO_32_ENABLE"))?;
    let read = |n: &u8| p.value(&format!("SERVO{n}_FUNCTION")).is_some();
    let mut unread: Vec<u8> = (1..=SERVO_OUTPUTS_BASE).filter(|n| !read(n)).collect();
    let high: Vec<u8> = (SERVO_OUTPUTS_BASE + 1..=SERVO_OUTPUTS_MAX).collect();
    if enable != 0.0 || high.iter().any(read) {
        unread.extend(high.iter().filter(|n| !read(n)));
    }
    Ok(unread)
}

/// La mappa del Quad X dai parametri: `FRAME_CLASS` e `FRAME_TYPE` devono
/// valere 1 (Quad e X, @Values di ArduCopter/Parameters.cpp, master
/// (4.8.0-dev), letto il 01/12/2026), e le uscite di ogni motore vengono da
/// `SERVOn_FUNCTION`. Il firmware fa girare **ogni** uscita che ha la funzione
/// di un motore (`SRV_Channels::set_output_pwm`, libraries/SRV_Channel/
/// SRV_Channel_aux.cpp): per questo la mappa si dà solo con tutte le uscite
/// elencate lette. Un motore senza uscita o su più uscite si disegna, e
/// [`QuadMap::start_outputs`] impedisce la prova.
pub fn quad_map(p: &dyn ParamLookup) -> Result<QuadMap, MapError> {
    let class = p
        .value("FRAME_CLASS")
        .ok_or(MapError::Missing("FRAME_CLASS"))?;
    let kind = p
        .value("FRAME_TYPE")
        .ok_or(MapError::Missing("FRAME_TYPE"))?;
    if class != 1.0 || kind != 1.0 {
        return Err(MapError::NotQuadX { class, kind });
    }
    let unread = unread_outputs(p)?;
    if !unread.is_empty() {
        return Err(MapError::UnreadOutputs(unread));
    }
    let slot = |(letter, motor, angle_deg, spin, position): QuadRow| {
        let function = SERVO_FUNCTION_MOTOR0 + f32::from(motor);
        MotorSlot {
            letter,
            motor,
            outputs: (1..=SERVO_OUTPUTS_MAX)
                .filter(|n| p.value(&format!("SERVO{n}_FUNCTION")) == Some(function))
                .collect(),
            position,
            spin,
            angle_deg,
        }
    };
    Ok(QuadMap {
        slots: QUAD_X.map(slot),
    })
}

/// Perché un tempo per motore, una sequenza o un comando non vanno.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SequenceError {
    /// NaN o infinito: il firmware lo prenderebbe per 600 s per motore.
    NotANumber,
    /// Zero o negativo.
    NotPositive,
    /// Sotto [`SEQUENCE_SECONDS_MIN`].
    TooShort,
    /// Sopra [`SEQUENCE_SECONDS_MAX`].
    TooLong,
    /// Nessun motore.
    NoMotors,
    /// La sequenza andrebbe oltre D: da `first` si provano al massimo `max`
    /// motori.
    PastD { first: Letter, max: u8 },
    /// Gas fuori da 0-[`THROTTLE_CAP_PCT`] % o PWM fuori da
    /// [`MOTOR_TEST_PWM_MIN`]-[`MOTOR_TEST_PWM_MAX`] µs.
    ThrottleOutOfRange,
}

impl fmt::Display for SequenceError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            SequenceError::NotANumber => write!(f, "Il tempo per motore non è un numero."),
            SequenceError::NotPositive => {
                write!(f, "Il tempo per motore deve essere maggiore di 0 s.")
            }
            SequenceError::TooShort => write!(
                f,
                "Il tempo per motore deve essere almeno {} s.",
                it_num(SEQUENCE_SECONDS_MIN)
            ),
            SequenceError::TooLong => write!(
                f,
                "Il tempo per motore non può superare {} s: durante la prova i failsafe \
                 sono spenti e solo il tempo la ferma.",
                it_num(SEQUENCE_SECONDS_MAX)
            ),
            SequenceError::NoMotors => write!(f, "Serve almeno un motore."),
            SequenceError::PastD { first, max } => write!(
                f,
                "Da {} si provano al massimo {max} motori, fino a D.",
                first.name()
            ),
            SequenceError::ThrottleOutOfRange => write!(
                f,
                "Il gas va da 0 a {} % (scelta della procedura) o da {} a {} µs \
                 (limite del firmware).",
                it_num(THROTTLE_CAP_PCT),
                MOTOR_TEST_PWM_MIN,
                MOTOR_TEST_PWM_MAX
            ),
        }
    }
}

/// Il tempo per motore T, già controllato: finito, maggiore di 0 e fra
/// [`SEQUENCE_SECONDS_MIN`] e [`SEQUENCE_SECONDS_MAX`]. È l'unico tempo che
/// [`MotorTestCommand::new`] accetta: un numero non controllato non arriva mai
/// al comando.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SequenceSeconds(f32);

impl SequenceSeconds {
    pub fn new(seconds: f32) -> Result<SequenceSeconds, SequenceError> {
        if !seconds.is_finite() {
            Err(SequenceError::NotANumber)
        } else if seconds <= 0.0 {
            Err(SequenceError::NotPositive)
        } else if seconds < SEQUENCE_SECONDS_MIN {
            Err(SequenceError::TooShort)
        } else if seconds > SEQUENCE_SECONDS_MAX {
            Err(SequenceError::TooLong)
        } else {
            Ok(SequenceSeconds(seconds))
        }
    }

    pub fn get(self) -> f32 {
        self.0
    }
}

/// `count` motori da `first`: da 1 ai motori fino a D. Oltre, il firmware
/// terrebbe la scheda armata per finestre in cui nessun motore gira
/// (`motor_test_seq` cresce oltre 4).
fn check_count(first: Letter, count: u8) -> Result<(), SequenceError> {
    let max = 5 - first.seq();
    if count == 0 {
        Err(SequenceError::NoMotors)
    } else if count > max {
        Err(SequenceError::PastD { first, max })
    } else {
        Ok(())
    }
}

/// Il gas di un comando della prova motori.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Throttle {
    /// Percentuale ([`MOTOR_TEST_THROTTLE_PERCENT`]), da 0 a [`THROTTLE_CAP_PCT`].
    Percent(f32),
    /// PWM in µs ([`MOTOR_TEST_THROTTLE_PWM`]), da [`MOTOR_TEST_PWM_MIN`] a
    /// [`MOTOR_TEST_PWM_MAX`].
    Pwm(u16),
}

/// I sette parametri di un `MAV_CMD_DO_MOTOR_TEST`, come li legge ArduCopter
/// (`handle_MAV_CMD_DO_MOTOR_TEST`, ArduCopter/GCS_MAVLink_Copter.cpp, master
/// (4.8.0-dev), letto il 01/12/2026). Si costruisce solo con
/// [`MotorTestCommand::new`], che vuole un [`SequenceSeconds`], o con
/// [`stop_command`]: nessun timeout non controllato.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MotorTestCommand {
    seq: u8,
    throttle_type: u8,
    throttle: f32,
    timeout_s: f32,
    count: u8,
}

impl MotorTestCommand {
    /// Un comando che fa girare `count` motori da `first`, ognuno per `t`,
    /// con il gas `throttle`. Rifiuta un gas fuori dai limiti e un `count` che
    /// va oltre D.
    pub fn new(
        first: Letter,
        throttle: Throttle,
        t: SequenceSeconds,
        count: u8,
    ) -> Result<MotorTestCommand, SequenceError> {
        check_count(first, count)?;
        let (throttle_type, value) = match throttle {
            Throttle::Percent(pct) if (0.0..=THROTTLE_CAP_PCT).contains(&pct) => {
                (MOTOR_TEST_THROTTLE_PERCENT, pct)
            }
            Throttle::Pwm(pwm) if (MOTOR_TEST_PWM_MIN..=MOTOR_TEST_PWM_MAX).contains(&pwm) => {
                (MOTOR_TEST_THROTTLE_PWM, f32::from(pwm))
            }
            _ => return Err(SequenceError::ThrottleOutOfRange),
        };
        Ok(MotorTestCommand {
            seq: first.seq(),
            throttle_type,
            throttle: value,
            timeout_s: t.get(),
            count,
        })
    }

    /// `param1`: il numero nella sequenza di prova (la lettera).
    pub fn seq(&self) -> u8 {
        self.seq
    }

    /// `param2`: [`MOTOR_TEST_THROTTLE_PERCENT`] o [`MOTOR_TEST_THROTTLE_PWM`].
    pub fn throttle_type(&self) -> u8 {
        self.throttle_type
    }

    /// `param3`: gas in percentuale o PWM in µs.
    pub fn throttle(&self) -> f32 {
        self.throttle
    }

    /// `param4`: timeout in secondi.
    pub fn timeout_s(&self) -> f32 {
        self.timeout_s
    }

    /// `param5`: motori in sequenza.
    pub fn count(&self) -> u8 {
        self.count
    }

    /// `param1` … `param7`: `param6` è [`MOTOR_TEST_ORDER_SEQUENCE`] (ArduCopter
    /// non lo legge), `param7` vuoto.
    pub fn params(&self) -> [f32; 7] {
        [
            f32::from(self.seq),
            f32::from(self.throttle_type),
            self.throttle,
            self.timeout_s,
            f32::from(self.count),
            f32::from(MOTOR_TEST_ORDER_SEQUENCE),
            0.0,
        ]
    }
}

/// Il comando di STOP, l'unico modo di fermare una prova motori in corso:
/// [1, 0, 0, 0, 1, 1, 0], cioè gas 0 % con timeout 0 e un motore
/// (`mavlink_motor_test_start` e `motor_test_output`, ArduCopter/motor_test.cpp;
/// `handle_MAV_CMD_DO_MOTOR_TEST`, ArduCopter/GCS_MAVLink_Copter.cpp; master
/// (4.8.0-dev), letti il 01/12/2026 e riletti dalla revisione del task 9).
///
/// Con una prova in corso i controlli si saltano, il comando riscrive tempi e
/// valori (timeout `MIN(0, 600)` = 0, un motore) e risponde sempre ACCEPTED; al
/// giro dopo il tempo è scaduto e non c'è un motore successivo, quindi
/// `motor_test_stop`: disarmo, failsafe rimessi, "finished motor test". Vale per
/// un motore singolo, per la pausa di una sequenza e per un motore a metà
/// sequenza; il segnale del motore cade entro due giri. Che cosa deve valere
/// ogni campo:
/// - `param4` timeout: esattamente 0 (negativo finisce in un `uint32_t`, che
///   non è definito; NaN diventa 600 s);
/// - `param5` motori: 0 o 1 (0 diventa 1; oltre 1 la prova consuma un giro per
///   ogni motore rimasto prima di fermarsi);
/// - `param2` tipo: 0 o 1, mai 3 (3 avvia la calibrazione della bussola per
///   motore); 0 è il migliore, vedi sotto;
/// - `param1` e `param3`: non usati prima dello stop; `param6` e `param7` non
///   letti.
///
/// Senza una prova in corso lo stesso comando è una richiesta di avvio: con la
/// CompassMot in corso TEMPORARILY_REJECTED; con il tipo 0 gira il controllo
/// RC, e se i parametri RC non passano la risposta è FAILED con "Motor Test: RC
/// not calibrated" e niente si arma; altrimenti una prova di durata zero
/// (armamento per un giro al minimo, "starting motor test" e "finished motor
/// test"), che non comanda nessun motore. Una risposta diversa da ACCEPTED è
/// quindi la prova che non c'era una prova in corso, non un allarme.
///
/// Non lo sostituisce niente: un DISARM MAVLink non ferma la prova (la prova
/// arma i motori senza passare dall'armamento, e il disarmo risponde ACCEPTED
/// senza fare niente), e la perdita del collegamento nemmeno (i failsafe del
/// gas e della GCS sono spenti, e solo il timeout T chiude la prova).
pub fn stop_command() -> MotorTestCommand {
    MotorTestCommand {
        seq: 1,
        throttle_type: MOTOR_TEST_THROTTLE_PERCENT,
        throttle: 0.0,
        timeout_s: 0.0,
        count: 1,
    }
}

/// Il PWM che il firmware manda con il gas `pct` % fra `min` e `max` (per
/// ArduCopter `MOT_PWM_MIN` e `MOT_PWM_MAX`): `min + (max − min) · pct ·
/// 0,01` in float, troncato come il cast a `int16_t` (`motor_test_output`,
/// ArduCopter/motor_test.cpp, master (4.8.0-dev), letto il 01/12/2026; uguale
/// in Copter-4.7.3). `None` quando il firmware non manderebbe niente o
/// fermerebbe la prova: `pct` fuori da 0-100 o NaN (il firmware accetta solo
/// ≤ 100; sotto 0 G-Controller non chiede mai), o un risultato fuori da
/// [`MOTOR_TEST_PWM_MIN`]-[`MOTOR_TEST_PWM_MAX`].
pub fn percent_to_pwm(pct: f32, min: u16, max: u16) -> Option<u16> {
    if !(0.0..=MOTOR_TEST_PERCENT_MAX).contains(&pct) {
        return None;
    }
    let span = (i32::from(max) - i32::from(min)) as f32;
    let pwm = to_pwm(f32::from(min) + span * pct * 1e-2);
    (MOTOR_TEST_PWM_MIN..=MOTOR_TEST_PWM_MAX)
        .contains(&pwm)
        .then_some(pwm)
}

/// Un PWM in float troncato verso lo zero, come la conversione a intero del C,
/// dentro l'intervallo di `u16`.
fn to_pwm(pwm: f32) -> u16 {
    // `as` da f32 a i32 tronca e satura; NaN dà 0.
    (pwm as i32).clamp(0, i32::from(u16::MAX)) as u16
}

/// L'esito del controllo dei parametri RC.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum RcCheck {
    Ok,
    /// I motivi del rifiuto: "RC3_MIN 1350 > 1300", "RC5_TRIM 900 < RC5_MIN
    /// 1100" e simili, una volta sola ciascuno.
    Refused(Vec<String>),
    /// Parametri non letti: finché ne manca uno, la risposta è «non letto».
    /// `refused` porta i rifiuti già certi, calcolati solo da valori letti: i
    /// controlli del firmware sono tutti da passare, quindi un rifiuto certo
    /// resta tale qualunque sia il valore dei parametri mancanti.
    Unread {
        unread: Vec<String>,
        refused: Vec<String>,
    },
}

/// Le funzioni dei canali, nell'ordine di `rc_checks_copter_sub`.
const RCMAP: [&str; 4] = ["RCMAP_ROLL", "RCMAP_PITCH", "RCMAP_THROTTLE", "RCMAP_YAW"];

/// Il controllo dei parametri RC che ArduCopter fa prima di una prova motori
/// in percentuale (`mavlink_motor_control_check` con `check_rc` per ogni tipo
/// di gas tranne il PWM, ArduCopter/motor_test.cpp, e da lì
/// `AP_Arming_Copter::rc_calibration_checks`, ArduCopter/AP_Arming_Copter.cpp;
/// master (4.8.0-dev), letti il 01/12/2026):
/// - per i canali di `RCMAP_ROLL`, `RCMAP_PITCH`, `RCMAP_THROTTLE` e
///   `RCMAP_YAW`, `RCn_MIN` ≤ 1300 e `RCn_MAX` ≥ 1700
///   (`AP_Arming::rc_checks_copter_sub`);
/// - per ogni canale da 1 a 16, `RCn_MIN` ≤ `RCn_TRIM` ≤ `RCn_MAX`
///   (`AP_Arming::rc_calibration_checks`).
///
/// ArduCopter ha sempre questi parametri: uno mancante è uno non letto, e
/// allora la risposta è [`RcCheck::Unread`], mai un valore presunto, con i
/// rifiuti già certi. È più severo del firmware, mai meno: il firmware salta i
/// limiti 1300/1700 se `ARMING_CHECK` esclude l'RC, e il confronto con il trim
/// per i canali oltre quelli ricevuti e senza override. Un `RCMAP_*` fuori da
/// 1-16 è un rifiuto.
pub fn rc_params_ok(p: &dyn ParamLookup) -> RcCheck {
    let mut unread: Vec<String> = Vec::new();
    let mut read = |name: String| {
        let v = p.value(&name);
        if v.is_none() {
            unread.push(name);
        }
        v
    };
    let mut refused: Vec<String> = Vec::new();
    let mut push = |m: String| {
        if !refused.contains(&m) {
            refused.push(m);
        }
    };
    let maps: Vec<(&str, Option<f32>)> = RCMAP.iter().map(|m| (*m, read(m.to_string()))).collect();
    let channels: Vec<[Option<f32>; 3]> = (1..=RC_CHANNELS)
        .map(|ch| {
            [
                read(format!("RC{ch}_MIN")),
                read(format!("RC{ch}_TRIM")),
                read(format!("RC{ch}_MAX")),
            ]
        })
        .collect();
    for (map, v) in maps {
        let Some(v) = v else { continue };
        let Some(ch) = rc_channel(v) else {
            push(format!("{map} {} fuori da 1-{RC_CHANNELS}", it_num(v)));
            continue;
        };
        let [min, _, max] = channels[usize::from(ch - 1)];
        if let Some(min) = min.filter(|m| !at_most(*m, RC_CALIB_MIN_LIMIT_PWM)) {
            push(format!(
                "RC{ch}_MIN {} > {}",
                it_num(min),
                it_num(RC_CALIB_MIN_LIMIT_PWM)
            ));
        }
        if let Some(max) = max.filter(|m| !at_most(RC_CALIB_MAX_LIMIT_PWM, *m)) {
            push(format!(
                "RC{ch}_MAX {} < {}",
                it_num(max),
                it_num(RC_CALIB_MAX_LIMIT_PWM)
            ));
        }
    }
    for (ch, [min, trim, max]) in (1..=RC_CHANNELS).zip(channels) {
        if let (Some(min), Some(trim)) = (min, trim) {
            if !at_most(min, trim) {
                push(format!(
                    "RC{ch}_TRIM {} < RC{ch}_MIN {}",
                    it_num(trim),
                    it_num(min)
                ));
            }
        }
        if let (Some(trim), Some(max)) = (trim, max) {
            if !at_most(trim, max) {
                push(format!(
                    "RC{ch}_TRIM {} > RC{ch}_MAX {}",
                    it_num(trim),
                    it_num(max)
                ));
            }
        }
    }
    if !unread.is_empty() {
        RcCheck::Unread { unread, refused }
    } else if !refused.is_empty() {
        RcCheck::Refused(refused)
    } else {
        RcCheck::Ok
    }
}

/// `a ≤ b`; falso se uno dei due è NaN, così un NaN non passa mai un controllo.
fn at_most(a: f32, b: f32) -> bool {
    a <= b
}

/// Un numero intero (anche negativo o zero).
fn is_integer(v: f32) -> bool {
    v.is_finite() && v.fract() == 0.0
}

/// Il canale di un `RCMAP_*`: un intero da 1 a [`RC_CHANNELS`].
fn rc_channel(v: f32) -> Option<u8> {
    (is_integer(v) && (1.0..=f32::from(RC_CHANNELS)).contains(&v)).then_some(v as u8)
}

/// Una calibrazione degli ESC riuscita, con i parametri con cui è stata fatta
/// e la scheda su cui è stata fatta. Gli ESC imparano il minimo e il massimo
/// nel protocollo di volo: cambiare uno di questi parametri vuol dire
/// ricalibrare (`Docs/Calibrazione_ESC.md`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct EscRecord {
    pub mot_pwm_type: f32,
    pub rc_speed: f32,
    pub mot_pwm_min: f32,
    pub mot_pwm_max: f32,
    /// La data della calibrazione, `AAAA-MM-GG`.
    pub date: String,
    /// La scheda della calibrazione (`calib::esc_register::board_key`). Una
    /// voce senza scheda (scritta prima che il registro la tenesse) non è di
    /// nessuna scheda: non dice mai «non serve».
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub board: Option<String>,
}

/// Perché una voce del registro non si costruisce dai parametri.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum EscRecordError {
    /// Questi parametri non sono letti.
    Unread(Vec<&'static str>),
    /// La voce non passa [`EscRecord::check`], con il motivo.
    Invalid(String),
}

impl fmt::Display for EscRecordError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            EscRecordError::Unread(names) => {
                write!(f, "parametri non letti: {}", names.join(", "))
            }
            EscRecordError::Invalid(e) => write!(f, "voce non valida: {e}"),
        }
    }
}

/// I caratteri più lunghi della scheda di una voce: i 18 byte di `uid2` di
/// AUTOPILOT_VERSION in esadecimale.
pub const BOARD_KEY_MAX: usize = 36;

/// I parametri che una calibrazione degli ESC fissa, nell'ordine dei messaggi.
const ESC_PARAMS: [&str; 4] = ["MOT_PWM_TYPE", "RC_SPEED", "MOT_PWM_MIN", "MOT_PWM_MAX"];

impl EscRecord {
    /// La calibrazione appena fatta con i parametri attuali, la data
    /// `AAAA-MM-GG` e la scheda `board`. Dice perché non si costruisce: i
    /// parametri non letti, per nome, o il motivo per cui la voce non passa
    /// [`EscRecord::check`].
    pub fn from_params(
        p: &dyn ParamLookup,
        date: &str,
        board: &str,
    ) -> Result<EscRecord, EscRecordError> {
        let unread: Vec<&'static str> = ESC_PARAMS
            .into_iter()
            .filter(|name| p.value(name).is_none())
            .collect();
        if !unread.is_empty() {
            return Err(EscRecordError::Unread(unread));
        }
        let value = |name: &str| p.value(name).unwrap_or(f32::NAN);
        let r = EscRecord {
            mot_pwm_type: value("MOT_PWM_TYPE"),
            rc_speed: value("RC_SPEED"),
            mot_pwm_min: value("MOT_PWM_MIN"),
            mot_pwm_max: value("MOT_PWM_MAX"),
            date: date.to_string(),
            board: Some(board.to_string()),
        };
        r.check().map_err(EscRecordError::Invalid)?;
        Ok(r)
    }

    /// Una voce valida:
    /// - `MOT_PWM_TYPE` intero da 0 a 9 (@Values,
    ///   libraries/AP_Motors/AP_MotorsMulticopter.cpp);
    /// - `RC_SPEED` intero maggiore di 0;
    /// - `MOT_PWM_MIN` e `MOT_PWM_MAX` interi, con MIN ≥ 1 e MIN < MAX come
    ///   vuole il firmware per armare (`check_mot_pwm_params`, stesso file;
    ///   master (4.8.0-dev), letti il 01/12/2026);
    /// - la data, `AAAA-MM-GG`, è un giorno del calendario;
    /// - la scheda, se c'è, è un UID in esadecimale (cifre e A-F maiuscole, da
    ///   1 a `BOARD_KEY_MAX` caratteri).
    pub fn check(&self) -> Result<(), String> {
        for (name, v) in ESC_PARAMS.iter().zip(self.values()) {
            if !is_integer(v) {
                return Err(format!("{name} {} non è un intero", it_num(v)));
            }
        }
        if !(0.0..=MOT_PWM_TYPE_MAX).contains(&self.mot_pwm_type) {
            return Err(format!(
                "MOT_PWM_TYPE {} fuori da 0-{}",
                it_num(self.mot_pwm_type),
                it_num(MOT_PWM_TYPE_MAX)
            ));
        }
        if self.rc_speed < 1.0 {
            return Err(format!("RC_SPEED {} non positivo", it_num(self.rc_speed)));
        }
        if !(self.mot_pwm_min >= 1.0 && self.mot_pwm_min < self.mot_pwm_max) {
            return Err(format!(
                "MOT_PWM_MIN {} e MOT_PWM_MAX {}: serve 1 ≤ MIN < MAX",
                it_num(self.mot_pwm_min),
                it_num(self.mot_pwm_max)
            ));
        }
        if !is_iso_date(&self.date) {
            return Err(format!("data «{}» non nel formato AAAA-MM-GG", self.date));
        }
        if let Some(board) = &self.board {
            let hex = board
                .bytes()
                .all(|c| c.is_ascii_digit() || (b'A'..=b'F').contains(&c));
            if board.is_empty() || board.len() > BOARD_KEY_MAX || !hex {
                return Err(format!("scheda «{board}» non è un UID in esadecimale"));
            }
        }
        Ok(())
    }

    /// I valori nell'ordine di `ESC_PARAMS`.
    fn values(&self) -> [f32; 4] {
        [
            self.mot_pwm_type,
            self.rc_speed,
            self.mot_pwm_min,
            self.mot_pwm_max,
        ]
    }
}

/// `AAAA-MM-GG` con un giorno che esiste, dall'anno 1 (anni bisestili
/// compresi).
fn is_iso_date(s: &str) -> bool {
    let b = s.as_bytes();
    let digits = |r: std::ops::Range<usize>| b[r].iter().all(u8::is_ascii_digit);
    if b.len() != 10 || b[4] != b'-' || b[7] != b'-' {
        return false;
    }
    if !(digits(0..4) && digits(5..7) && digits(8..10)) {
        return false;
    }
    let (Ok(y), Ok(m), Ok(d)) = (
        s[0..4].parse::<u32>(),
        s[5..7].parse::<u32>(),
        s[8..10].parse::<u32>(),
    ) else {
        return false;
    };
    if y == 0 {
        return false;
    }
    let leap = (y % 4 == 0 && y % 100 != 0) || y % 400 == 0;
    let days = match m {
        1 | 3 | 5 | 7 | 8 | 10 | 12 => 31,
        4 | 6 | 9 | 11 => 30,
        2 if leap => 29,
        2 => 28,
        _ => return false,
    };
    (1..=days).contains(&d)
}

/// Serve calibrare gli ESC?
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum EscNeed {
    /// Nessuna calibrazione registrata.
    NoRecord,
    /// Questi parametri non sono letti: non si può dire.
    Unread(Vec<&'static str>),
    /// I parametri cambiati dall'ultima calibrazione: "MOT_PWM_TYPE da 0 a 2".
    Changed(Vec<String>),
    UpToDate,
}

/// Confronta l'ultima calibrazione registrata con i parametri attuali:
/// `MOT_PWM_TYPE` e `RC_SPEED` (il protocollo), e anche `MOT_PWM_MIN` e
/// `MOT_PWM_MAX` (gli estremi che gli ESC hanno imparato: con un minimo più
/// alto di quello imparato, gli ESC vedrebbero gas anche da disarmati). Il
/// confronto è quello di `params::same_value` con il tipo del parametro.
pub fn esc_need(record: Option<&EscRecord>, p: &dyn ParamLookup) -> EscNeed {
    let Some(record) = record else {
        return EscNeed::NoRecord;
    };
    let mut unread = Vec::new();
    let mut changed = Vec::new();
    for (name, was) in ESC_PARAMS.into_iter().zip(record.values()) {
        match (p.value(name), p.kind(name)) {
            (Some(now), Some(kind)) => {
                if !same_value(was, now, kind) {
                    changed.push(format!("{name} da {} a {}", it_num(was), it_num(now)));
                }
            }
            _ => unread.push(name),
        }
    }
    if !unread.is_empty() {
        EscNeed::Unread(unread)
    } else if !changed.is_empty() {
        EscNeed::Changed(changed)
    } else {
        EscNeed::UpToDate
    }
}

/// Il PWM dei motori armati al minimo: `MOT_PWM_MIN + MOT_SPIN_ARM ·
/// (MOT_PWM_MAX − MOT_PWM_MIN)`, in float e troncato come il ritorno
/// `int16_t` di `AP_MotorsMulticopter::output_to_pwm`
/// (libraries/AP_Motors/AP_MotorsMulticopter.cpp, master (4.8.0-dev), letto il
/// 01/12/2026). `None` se un parametro non è letto, se `MOT_PWM_MIN` e
/// `MOT_PWM_MAX` non passano `check_mot_pwm_params` (MIN ≥ 1, MIN < MAX) o se
/// `MOT_SPIN_ARM` non è una frazione da 0 a 1.
pub fn spin_arm_pwm(p: &dyn ParamLookup) -> Option<u16> {
    let min = p.value("MOT_PWM_MIN")?;
    let max = p.value("MOT_PWM_MAX")?;
    let arm = p.value("MOT_SPIN_ARM")?;
    if !(min >= 1.0 && min < max && max.is_finite() && (0.0..=1.0).contains(&arm)) {
        return None;
    }
    Some(to_pwm(min + (max - min) * arm))
}

#[cfg(test)]
mod tests {
    use std::collections::HashMap;

    use super::*;
    use crate::sim::{baseline_params, bench_params};

    type Params = HashMap<String, f32>;

    fn baseline() -> Params {
        baseline_params().into_iter().collect()
    }

    fn bench() -> Params {
        bench_params().into_iter().collect()
    }

    fn with(mut p: Params, changes: &[(&str, f32)]) -> Params {
        for (name, value) in changes {
            p.insert((*name).to_string(), *value);
        }
        p
    }

    fn without(mut p: Params, names: &[&str]) -> Params {
        for name in names {
            assert!(p.remove(*name).is_some(), "{name} manca già");
        }
        p
    }

    fn outputs(m: &QuadMap) -> Vec<Option<u8>> {
        m.slots.iter().map(|s| s.output()).collect()
    }

    /// I motivi del rifiuto; panico se la risposta non è un rifiuto.
    fn refused(p: &Params) -> Vec<String> {
        match rc_params_ok(p) {
            RcCheck::Refused(e) => e,
            other => panic!("atteso un rifiuto, non {other:?}"),
        }
    }

    /// I parametri non letti e i rifiuti già certi; panico se la risposta non
    /// è «non letto».
    fn unread(p: &Params) -> (Vec<String>, Vec<String>) {
        match rc_params_ok(p) {
            RcCheck::Unread { unread, refused } => (unread, refused),
            other => panic!("atteso «non letto», non {other:?}"),
        }
    }

    /// Solo i parametri non letti, senza rifiuti certi.
    fn only_unread(p: &Params) -> Vec<String> {
        let (unread, refused) = unread(p);
        assert!(refused.is_empty(), "{refused:?}");
        unread
    }

    /// La scheda delle voci delle prove: un `uid2` di 18 byte in esadecimale.
    const BOARD: &str = "3A1F00C2B7D94E6A5C0812FE34AB7790D1E2";

    fn record(pwm_type: f32, speed: f32, min: f32, max: f32) -> EscRecord {
        EscRecord {
            mot_pwm_type: pwm_type,
            rc_speed: speed,
            mot_pwm_min: min,
            mot_pwm_max: max,
            date: "2026-12-01".to_string(),
            board: Some(BOARD.to_string()),
        }
    }

    fn secs(s: f32) -> SequenceSeconds {
        SequenceSeconds::new(s).expect("tempo valido")
    }

    #[test]
    fn letters_follow_the_test_order() {
        let seqs: Vec<u8> = Letter::ALL.iter().map(|l| l.seq()).collect();
        let idx: Vec<usize> = Letter::ALL.iter().map(|l| l.index()).collect();
        assert_eq!(seqs, [1, 2, 3, 4]);
        assert_eq!(idx, [0, 1, 2, 3]);
    }

    #[test]
    fn baseline_quad_x() {
        // Baseline: FRAME_CLASS 1, FRAME_TYPE 1, SERVO1..4_FUNCTION = 33..36, cioè
        // Motor1 su OUT1, Motor2 su OUT2, Motor3 su OUT3, Motor4 su OUT4. Le lettere sono
        // A = Motor1, B = Motor4, C = Motor2, D = Motor3: uscite 1, 4, 2, 3.
        let m = quad_map(&baseline()).expect("quad X");
        assert_eq!(outputs(&m), [Some(1), Some(4), Some(2), Some(3)]);
        assert_eq!(m.slots[0].label(), "A · OUT1 · CCW");
        assert_eq!(m.slots[1].label(), "B · OUT4 · CW");
        assert_eq!(m.slots[2].label(), "C · OUT2 · CCW");
        assert_eq!(m.slots[3].label(), "D · OUT3 · CW");
        let p = with(baseline(), &[("FRAME_CLASS", 2.0)]);
        assert_eq!(
            quad_map(&p),
            Err(MapError::NotQuadX {
                class: 2.0,
                kind: 1.0
            })
        );
    }

    #[test]
    fn quad_x_matches_the_firmware_table() {
        // Tabella di AP_MotorsMatrix::setup_quad_matrix per MOTOR_FRAME_TYPE_X, nell'ordine
        // del firmware (indice = numero del motore − 1): {angolo, fattore d'imbardata,
        // ordine di prova}
        //   Motor1 {   45, CCW, 1 }
        //   Motor2 { -135, CCW, 3 }
        //   Motor3 {  -45, CW,  4 }
        //   Motor4 {  135, CW,  2 }
        // Messi in ordine di prova (la lettera): A = Motor1 45° CCW, B = Motor4 135° CW,
        // C = Motor2 −135° CCW, D = Motor3 −45° CW.
        // add_motor dà roll = cos(angolo + 90°) = −sin(angolo) e pitch = cos(angolo):
        // roll < 0 è il lato destro (Y positiva), pitch > 0 il davanti (X positiva):
        //   45°  → roll −0,71, pitch +0,71: anteriore destro;
        //   135° → roll −0,71, pitch −0,71: posteriore destro;
        //   −135° → roll +0,71, pitch −0,71: posteriore sinistro;
        //   −45° → roll +0,71, pitch +0,71: anteriore sinistro.
        let expected = [
            (Letter::A, 1, 45.0, Spin::Ccw, "anteriore destro"),
            (Letter::B, 4, 135.0, Spin::Cw, "posteriore destro"),
            (Letter::C, 2, -135.0, Spin::Ccw, "posteriore sinistro"),
            (Letter::D, 3, -45.0, Spin::Cw, "anteriore sinistro"),
        ];
        let m = quad_map(&baseline()).expect("quad X");
        for (slot, (letter, motor, angle, spin, position)) in m.slots.iter().zip(expected) {
            assert_eq!(slot.letter, letter);
            assert_eq!(slot.motor, motor, "{letter:?}");
            assert_eq!(slot.angle_deg, angle, "{letter:?}");
            assert_eq!(slot.spin, spin, "{letter:?}");
            assert_eq!(slot.position, position, "{letter:?}");
            // La posizione scritta e l'angolo dicono la stessa cosa.
            let a = slot.angle_deg.to_radians();
            let (right, front) = (a.sin() > 0.0, a.cos() > 0.0);
            assert_eq!(slot.position.ends_with("destro"), right, "{letter:?}");
            assert_eq!(slot.position.starts_with("anteriore"), front, "{letter:?}");
        }
        // Diagonali opposte, stesso verso; lettere vicine, verso opposto.
        assert_eq!(m.slots[0].spin, m.slots[2].spin);
        assert_eq!(m.slots[1].spin, m.slots[3].spin);
        assert_ne!(m.slots[0].spin, m.slots[1].spin);
    }

    #[test]
    fn other_frames_are_refused() {
        for (class, kind) in [(1.0, 0.0), (1.0, 12.0), (0.0, 1.0), (f32::NAN, 1.0)] {
            let p = with(baseline(), &[("FRAME_CLASS", class), ("FRAME_TYPE", kind)]);
            assert!(
                matches!(quad_map(&p), Err(MapError::NotQuadX { .. })),
                "{class} {kind}"
            );
        }
        let p = without(baseline(), &["FRAME_CLASS"]);
        assert_eq!(quad_map(&p), Err(MapError::Missing("FRAME_CLASS")));
        let p = without(baseline(), &["FRAME_TYPE"]);
        assert_eq!(quad_map(&p), Err(MapError::Missing("FRAME_TYPE")));
    }

    #[test]
    fn map_errors_read_well() {
        let e = MapError::NotQuadX {
            class: 2.0,
            kind: 1.0,
        };
        assert_eq!(
            e.to_string(),
            "FRAME_CLASS 2 e FRAME_TYPE 1: la pagina conosce solo il Quad X (1 e 1)"
        );
        assert_eq!(
            MapError::Missing("FRAME_TYPE").to_string(),
            "FRAME_TYPE non letto"
        );
        assert_eq!(
            MapError::Missing("SERVO_32_ENABLE").to_string(),
            "SERVO_32_ENABLE non letto"
        );
        assert_eq!(
            MapError::UnreadOutputs(vec![5, 17]).to_string(),
            "Uscite non lette (2): SERVO5_FUNCTION, SERVO17_FUNCTION"
        );
        // Tre o più consecutive si dicono «da … a …»; due consecutive no.
        let all: Vec<u8> = (1..=32).collect();
        assert_eq!(
            MapError::UnreadOutputs(all).to_string(),
            "Uscite non lette (32): da SERVO1_FUNCTION a SERVO32_FUNCTION"
        );
        assert_eq!(
            MapError::UnreadOutputs(vec![1, 2, 3, 5, 6, 9, 10, 11, 12]).to_string(),
            "Uscite non lette (9): da SERVO1_FUNCTION a SERVO3_FUNCTION, \
             SERVO5_FUNCTION, SERVO6_FUNCTION, da SERVO9_FUNCTION a SERVO12_FUNCTION"
        );
    }

    #[test]
    fn outputs_come_from_servo_functions() {
        // Motor1 su OUT2 e Motor2 su OUT1: A va su OUT2, C su OUT1.
        let p = with(
            baseline(),
            &[("SERVO1_FUNCTION", 34.0), ("SERVO2_FUNCTION", 33.0)],
        );
        let m = quad_map(&p).expect("quad X");
        assert_eq!(outputs(&m), [Some(2), Some(4), Some(1), Some(3)]);
        assert_eq!(m.start_outputs(), Ok([2, 4, 1, 3]));
        assert_eq!(
            quad_map(&baseline()).expect("quad X").start_outputs(),
            Ok([1, 4, 2, 3])
        );
    }

    #[test]
    fn several_outputs_are_drawn_but_never_started() {
        // Motor4 anche su OUT16: la mappa c'è, B porta le due uscite, la prova no.
        let p = with(baseline(), &[("SERVO16_FUNCTION", 36.0)]);
        let m = quad_map(&p).expect("quad X");
        assert_eq!(m.slots[1].outputs, [4, 16]);
        assert_eq!(m.slots[1].output(), None);
        assert_eq!(m.slots[1].label(), "B · OUT4+OUT16 · CW");
        let e = m.start_outputs().expect_err("rifiutato");
        assert_eq!(
            e,
            StartError::MotorOnSeveralOutputs {
                letter: Letter::B,
                motor: 4,
                outputs: vec![4, 16]
            }
        );
        assert_eq!(
            e.to_string(),
            "Il motore B è su più uscite (OUT4, OUT16): una lettera farebbe girare più motori."
        );
    }

    /// La baseline con `SERVO_32_ENABLE` 1 e SERVO17…32_FUNCTION letti a 0.
    fn with_32_outputs() -> Params {
        let mut p = with(baseline(), &[("SERVO_32_ENABLE", 1.0)]);
        for n in 17..=32 {
            p.insert(format!("SERVO{n}_FUNCTION"), 0.0);
        }
        p
    }

    #[test]
    fn outputs_beyond_16_count_when_read() {
        let p = with(
            with_32_outputs(),
            &[("SERVO4_FUNCTION", 0.0), ("SERVO32_FUNCTION", 36.0)],
        );
        assert_eq!(quad_map(&p).expect("quad X").slots[1].output(), Some(32));
        let p = with(with_32_outputs(), &[("SERVO17_FUNCTION", 33.0)]);
        let m = quad_map(&p).expect("quad X");
        assert_eq!(m.slots[0].outputs, [1, 17]);
        assert!(m.start_outputs().is_err());
    }

    #[test]
    fn servo_32_enable_decides_the_outputs() {
        // La baseline ha SERVO_32_ENABLE 0 e SERVO1…16: completa.
        assert_eq!(baseline().get("SERVO_32_ENABLE"), Some(&0.0));
        assert!(quad_map(&baseline()).is_ok());
        // Non letto: non si sa quante uscite ci sono.
        let p = without(baseline(), &["SERVO_32_ENABLE"]);
        assert_eq!(quad_map(&p), Err(MapError::Missing("SERVO_32_ENABLE")));
        // A 1 con lo scaricamento fermo prima di SERVO17: rifiutato.
        let p = with(baseline(), &[("SERVO_32_ENABLE", 1.0)]);
        let all_high: Vec<u8> = (17..=32).collect();
        assert_eq!(quad_map(&p), Err(MapError::UnreadOutputs(all_high)));
        // A 1 con tutte e 32 lette: completa.
        assert!(quad_map(&with_32_outputs()).is_ok());
        // A 1 con una di SERVO17…32 mancante.
        let p = without(with_32_outputs(), &["SERVO25_FUNCTION"]);
        assert_eq!(quad_map(&p), Err(MapError::UnreadOutputs(vec![25])));
        // Un valore diverso da 0 o NaN vale come acceso: servono tutte e 32.
        for v in [2.0, f32::NAN] {
            let p = with(baseline(), &[("SERVO_32_ENABLE", v)]);
            assert!(
                matches!(quad_map(&p), Err(MapError::UnreadOutputs(_))),
                "{v}"
            );
        }
    }

    #[test]
    fn unread_outputs_refuse_the_map() {
        // Una delle prime 16 non letta, anche se non è un motore: rifiutato.
        let p = without(baseline(), &["SERVO4_FUNCTION"]);
        assert_eq!(quad_map(&p), Err(MapError::UnreadOutputs(vec![4])));
        let p = without(baseline(), &["SERVO9_FUNCTION", "SERVO16_FUNCTION"]);
        assert_eq!(quad_map(&p), Err(MapError::UnreadOutputs(vec![9, 16])));
        // A 0 SERVO17…32 sono nascoste; se una è letta lo stesso, servono tutte.
        let p = with(baseline(), &[("SERVO20_FUNCTION", 36.0)]);
        let expected: Vec<u8> = (17..=32).filter(|n| *n != 20).collect();
        assert_eq!(quad_map(&p), Err(MapError::UnreadOutputs(expected)));
    }

    #[test]
    fn unassigned_motor_is_drawn_but_never_started() {
        // Tutte le uscite lette, nessuna con la funzione di Motor4 (36): B è senza uscita.
        let p = with(baseline(), &[("SERVO4_FUNCTION", 0.0)]);
        let m = quad_map(&p).expect("quad X");
        assert_eq!(m.slots[1].output(), None);
        assert!(m.slots[1].outputs.is_empty());
        assert_eq!(m.slots[1].label(), "B · senza uscita · CW");
        let e = m.start_outputs().expect_err("rifiutato");
        assert_eq!(
            e,
            StartError::MotorWithoutOutput {
                letter: Letter::B,
                motor: 4
            }
        );
        assert_eq!(
            e.to_string(),
            "Il motore B non ha un'uscita: nessun SERVOn_FUNCTION vale 36."
        );
        let p = with(baseline(), &[("SERVO1_FUNCTION", 0.0)]);
        let m = quad_map(&p).expect("quad X");
        assert_eq!(m.slots[0].label(), "A · senza uscita · CCW");
        assert_eq!(
            m.start_outputs(),
            Err(StartError::MotorWithoutOutput {
                letter: Letter::A,
                motor: 1
            })
        );
    }

    #[test]
    fn sequence_seconds_limits() {
        assert_eq!(SequenceSeconds::new(1.0).map(SequenceSeconds::get), Ok(1.0));
        assert_eq!(SequenceSeconds::new(3.0).map(SequenceSeconds::get), Ok(3.0));
        assert_eq!(SequenceSeconds::new(0.999), Err(SequenceError::TooShort));
        assert_eq!(SequenceSeconds::new(3.001), Err(SequenceError::TooLong));
        assert_eq!(SequenceSeconds::new(600.0), Err(SequenceError::TooLong));
        assert_eq!(SequenceSeconds::new(0.0), Err(SequenceError::NotPositive));
        assert_eq!(SequenceSeconds::new(-1.0), Err(SequenceError::NotPositive));
        assert_eq!(
            SequenceSeconds::new(f32::MIN_POSITIVE),
            Err(SequenceError::TooShort)
        );
        for t in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
            assert_eq!(
                SequenceSeconds::new(t),
                Err(SequenceError::NotANumber),
                "{t}"
            );
        }
        assert_eq!(
            SequenceError::TooLong.to_string(),
            "Il tempo per motore non può superare 3 s: durante la prova i failsafe sono \
             spenti e solo il tempo la ferma."
        );
        assert_eq!(
            SequenceError::NotPositive.to_string(),
            "Il tempo per motore deve essere maggiore di 0 s."
        );
    }

    #[test]
    fn stop_is_percent_zero_with_timeout_zero() {
        let stop = stop_command();
        assert_eq!(stop.params(), [1.0, 0.0, 0.0, 0.0, 1.0, 1.0, 0.0]);
        assert_eq!(stop.throttle_type(), MOTOR_TEST_THROTTLE_PERCENT);
        assert_eq!(stop.timeout_s(), 0.0);
        assert_eq!(stop.count(), 1);
    }

    #[test]
    fn commands_take_only_checked_values() {
        // La sequenza del banco: [1, 0, 10, 3, 4, 1, 0].
        let c = MotorTestCommand::new(Letter::A, Throttle::Percent(10.0), secs(3.0), 4)
            .expect("comando");
        assert_eq!(c.params(), [1.0, 0.0, 10.0, 3.0, 4.0, 1.0, 0.0]);
        assert_eq!((c.seq(), c.count(), c.throttle()), (1, 4, 10.0));
        // Il modo PWM: [3, 1, 1100, 2, 1, 1, 0] per C da solo.
        let c =
            MotorTestCommand::new(Letter::C, Throttle::Pwm(1100), secs(2.0), 1).expect("comando");
        assert_eq!(c.params(), [3.0, 1.0, 1100.0, 2.0, 1.0, 1.0, 0.0]);
        // Il gas: 0 e 20 % passano, 20,01 %, −0,01 % e NaN no; 800 e 2200 µs
        // passano, 799 e 2201 no.
        let throttle = |t| MotorTestCommand::new(Letter::A, t, secs(1.0), 1);
        for ok in [
            Throttle::Percent(0.0),
            Throttle::Percent(THROTTLE_CAP_PCT),
            Throttle::Pwm(800),
            Throttle::Pwm(2200),
        ] {
            assert!(throttle(ok).is_ok(), "{ok:?}");
        }
        for bad in [
            Throttle::Percent(20.01),
            Throttle::Percent(-0.01),
            Throttle::Percent(f32::NAN),
            Throttle::Pwm(799),
            Throttle::Pwm(2201),
        ] {
            assert_eq!(
                throttle(bad),
                Err(SequenceError::ThrottleOutOfRange),
                "{bad:?}"
            );
        }
        // I motori: come la sequenza, mai oltre D e mai 0.
        let count = |first, n| MotorTestCommand::new(first, Throttle::Percent(5.0), secs(1.0), n);
        assert!(count(Letter::B, 3).is_ok());
        assert_eq!(
            count(Letter::B, 4),
            Err(SequenceError::PastD {
                first: Letter::B,
                max: 3
            })
        );
        assert_eq!(count(Letter::A, 0), Err(SequenceError::NoMotors));
        assert_eq!(
            SequenceError::ThrottleOutOfRange.to_string(),
            "Il gas va da 0 a 20 % (scelta della procedura) o da 800 a 2200 µs (limite del firmware)."
        );
    }

    #[test]
    fn percent_to_pwm_at_ten_percent() {
        assert_eq!(percent_to_pwm(10.0, 1000, 2000), Some(1100));
    }

    #[test]
    fn percent_to_pwm_edges() {
        assert_eq!(percent_to_pwm(0.0, 1000, 2000), Some(1000));
        assert_eq!(percent_to_pwm(100.0, 1000, 2000), Some(2000));
        assert_eq!(percent_to_pwm(THROTTLE_CAP_PCT, 1000, 2000), Some(1200));
        // Fuori da 0-100, o NaN: il firmware non manda niente.
        assert_eq!(percent_to_pwm(100.01, 1000, 2000), None);
        assert_eq!(percent_to_pwm(-0.01, 1000, 2000), None);
        assert_eq!(percent_to_pwm(f32::NAN, 1000, 2000), None);
        // Il firmware tronca: 1100 + 800 · 0,15 = 1220; 1100 + 800 · 0,0999 = 1179,92 → 1179.
        assert_eq!(percent_to_pwm(15.0, 1100, 1900), Some(1220));
        assert_eq!(percent_to_pwm(9.99, 1100, 1900), Some(1179));
        // MAX sotto MIN: la stessa formula, a scendere: 2000 − 1000 · 0,1 = 1900.
        assert_eq!(percent_to_pwm(10.0, 2000, 1000), Some(1900));
        // Fuori da 800-2200 la prova si ferma: 800 e 2200 passano, 799 e 2201 no.
        assert_eq!(percent_to_pwm(0.0, 800, 2000), Some(800));
        assert_eq!(percent_to_pwm(0.0, 799, 2000), None);
        assert_eq!(percent_to_pwm(100.0, 1000, 2200), Some(2200));
        assert_eq!(percent_to_pwm(100.0, 1000, 2201), None);
    }

    #[test]
    fn rc_params() {
        assert_eq!(rc_params_ok(&baseline()), RcCheck::Ok);
        let e = refused(&with(baseline(), &[("RC3_MIN", 1350.0)]));
        assert!(e.iter().any(|m| m.contains("RC3_MIN 1350 > 1300")), "{e:?}");
        let e = refused(&with(baseline(), &[("RC5_TRIM", 900.0)]));
        assert!(
            e.iter().any(|m| m.contains("RC5_TRIM 900 < RC5_MIN 1100")),
            "{e:?}"
        );
    }

    #[test]
    fn rc_limits_on_both_sides() {
        assert_eq!(
            rc_params_ok(&with(baseline(), &[("RC1_MIN", 1300.0)])),
            RcCheck::Ok
        );
        assert_eq!(
            refused(&with(baseline(), &[("RC1_MIN", 1301.0)])),
            ["RC1_MIN 1301 > 1300"]
        );
        assert_eq!(
            rc_params_ok(&with(baseline(), &[("RC4_MAX", 1700.0)])),
            RcCheck::Ok
        );
        assert_eq!(
            refused(&with(baseline(), &[("RC4_MAX", 1699.0)])),
            ["RC4_MAX 1699 < 1700"]
        );
        // Il trim uguale al minimo o al massimo passa.
        let p = with(baseline(), &[("RC6_TRIM", 1100.0), ("RC7_TRIM", 1900.0)]);
        assert_eq!(rc_params_ok(&p), RcCheck::Ok);
        assert_eq!(
            refused(&with(baseline(), &[("RC7_TRIM", 1901.0)])),
            ["RC7_TRIM 1901 > RC7_MAX 1900"]
        );
        // Anche il canale 16, l'ultimo.
        assert_eq!(
            refused(&with(baseline(), &[("RC16_TRIM", 1099.0)])),
            ["RC16_TRIM 1099 < RC16_MIN 1100"]
        );
        // Un minimo NaN non passa né il limite né il confronto con il trim.
        assert_eq!(
            refused(&with(baseline(), &[("RC2_MIN", f32::NAN)])),
            ["RC2_MIN — > 1300", "RC2_TRIM 1500 < RC2_MIN —"]
        );
    }

    #[test]
    fn rc_channels_follow_rcmap() {
        // Il gas sul canale 5: si guarda RC5_MIN, non più RC3_MIN.
        let p = with(
            baseline(),
            &[
                ("RCMAP_THROTTLE", 5.0),
                ("RC3_MIN", 1400.0),
                ("RC3_TRIM", 1500.0),
                ("RC5_MIN", 1350.0),
            ],
        );
        assert_eq!(refused(&p), ["RC5_MIN 1350 > 1300"]);
        // RCMAP a 1 e a 16, i due estremi validi.
        let p = with(baseline(), &[("RCMAP_ROLL", 16.0), ("RCMAP_YAW", 1.0)]);
        assert_eq!(rc_params_ok(&p), RcCheck::Ok);
        let p = with(baseline(), &[("RCMAP_ROLL", 16.0), ("RC16_MIN", 1350.0)]);
        assert_eq!(refused(&p), ["RC16_MIN 1350 > 1300"]);
        // Un RCMAP fuori da 1-16 non si indovina.
        for v in [0.0, 17.0, 2.5, f32::NAN] {
            let p = with(baseline(), &[("RCMAP_YAW", v)]);
            let e = refused(&p);
            assert_eq!(e.len(), 1, "{v}: {e:?}");
            assert!(e[0].starts_with("RCMAP_YAW "), "{e:?}");
            assert!(e[0].ends_with("fuori da 1-16"), "{e:?}");
        }
        // Due funzioni sullo stesso canale: un solo messaggio.
        let p = with(baseline(), &[("RCMAP_YAW", 3.0), ("RC3_MIN", 1350.0)]);
        assert_eq!(refused(&p), ["RC3_MIN 1350 > 1300"]);
    }

    #[test]
    fn rc_unread_is_never_ok() {
        // Un RCMAP non letto non si presume 1-4.
        let p = without(baseline(), &["RCMAP_ROLL", "RCMAP_PITCH"]);
        assert_eq!(only_unread(&p), ["RCMAP_ROLL", "RCMAP_PITCH"]);
        assert_eq!(only_unread(&without(baseline(), &["RC3_MIN"])), ["RC3_MIN"]);
        assert_eq!(only_unread(&without(baseline(), &["RC2_MAX"])), ["RC2_MAX"]);
        // Un trim non letto, di un canale dei comandi o di un altro.
        assert_eq!(
            only_unread(&without(baseline(), &["RC3_TRIM"])),
            ["RC3_TRIM"]
        );
        let p = with(without(baseline(), &["RC9_TRIM"]), &[("RC9_MIN", 1600.0)]);
        assert_eq!(only_unread(&p), ["RC9_TRIM"]);
        // Niente letto: tutti i nomi, prima le funzioni.
        let all = only_unread(&Params::new());
        assert_eq!(all.len(), 4 + 16 * 3);
        assert_eq!(all[0], "RCMAP_ROLL");
        assert_eq!(all[4], "RC1_MIN");
        assert_eq!(all[51], "RC16_MAX");
    }

    #[test]
    fn rc_unread_keeps_certain_refusals() {
        // RC12_MAX non letto e RC3_MIN 1350: tutti e due.
        let p = with(without(baseline(), &["RC12_MAX"]), &[("RC3_MIN", 1350.0)]);
        assert_eq!(
            unread(&p),
            (
                vec!["RC12_MAX".to_string()],
                vec!["RC3_MIN 1350 > 1300".to_string()]
            )
        );
        // Il trim si confronta con il valore letto anche se l'altro manca.
        let p = with(without(baseline(), &["RC6_MAX"]), &[("RC6_MIN", 1600.0)]);
        assert_eq!(
            unread(&p),
            (
                vec!["RC6_MAX".to_string()],
                vec!["RC6_TRIM 1500 < RC6_MIN 1600".to_string()]
            )
        );
        // Un RCMAP non letto: i limiti 1300/1700 di quel canale non si sanno;
        // un RCMAP letto fuori da 1-16 è un rifiuto certo.
        let p = with(
            without(baseline(), &["RCMAP_THROTTLE"]),
            &[("RC3_MIN", 1350.0), ("RCMAP_YAW", 0.0)],
        );
        assert_eq!(
            unread(&p),
            (
                vec!["RCMAP_THROTTLE".to_string()],
                vec!["RCMAP_YAW 0 fuori da 1-16".to_string()]
            )
        );
    }

    #[test]
    fn esc_need() {
        let bench = bench();
        assert_eq!(super::esc_need(None, &bench), EscNeed::NoRecord);
        let r = record(2.0, 1600.0, 1000.0, 2000.0);
        assert_eq!(super::esc_need(Some(&r), &bench), EscNeed::UpToDate);
        let r = record(0.0, 1600.0, 1000.0, 2000.0);
        assert_eq!(
            super::esc_need(Some(&r), &bench),
            EscNeed::Changed(vec!["MOT_PWM_TYPE da 0 a 2".to_string()])
        );
    }

    #[test]
    fn esc_need_watches_speed_and_range() {
        let bench = bench();
        let r = record(0.0, 490.0, 1100.0, 1900.0);
        assert_eq!(
            super::esc_need(Some(&r), &bench),
            EscNeed::Changed(vec![
                "MOT_PWM_TYPE da 0 a 2".to_string(),
                "RC_SPEED da 490 a 1600".to_string(),
                "MOT_PWM_MIN da 1100 a 1000".to_string(),
                "MOT_PWM_MAX da 1900 a 2000".to_string(),
            ])
        );
        let r = record(2.0, 1600.0, 1000.0, 2000.0);
        let p = without(bench, &["RC_SPEED", "MOT_PWM_MAX"]);
        assert_eq!(
            super::esc_need(Some(&r), &p),
            EscNeed::Unread(vec!["RC_SPEED", "MOT_PWM_MAX"])
        );
        // Senza registro conta prima il registro.
        assert_eq!(super::esc_need(None, &p), EscNeed::NoRecord);
    }

    #[test]
    fn spin_arm_pwm_of_the_baseline() {
        assert_eq!(spin_arm_pwm(&baseline()), Some(1100));
    }

    #[test]
    fn spin_arm_pwm_edges() {
        assert_eq!(
            spin_arm_pwm(&with(baseline(), &[("MOT_SPIN_ARM", 0.0)])),
            Some(1000)
        );
        assert_eq!(
            spin_arm_pwm(&with(baseline(), &[("MOT_SPIN_ARM", 1.0)])),
            Some(2000)
        );
        for arm in [-0.01, 1.01, f32::NAN] {
            let p = with(baseline(), &[("MOT_SPIN_ARM", arm)]);
            assert_eq!(spin_arm_pwm(&p), None, "{arm}");
        }
        // Gli stessi limiti di check_mot_pwm_params: MIN ≥ 1 e MIN < MAX.
        let p = with(baseline(), &[("MOT_PWM_MIN", 1.0), ("MOT_PWM_MAX", 1001.0)]);
        assert_eq!(spin_arm_pwm(&p), Some(101));
        assert_eq!(
            spin_arm_pwm(&with(baseline(), &[("MOT_PWM_MIN", 0.0)])),
            None
        );
        let p = with(baseline(), &[("MOT_PWM_MIN", 2000.0)]);
        assert_eq!(spin_arm_pwm(&p), None);
        for name in ["MOT_PWM_MIN", "MOT_PWM_MAX", "MOT_SPIN_ARM"] {
            assert_eq!(spin_arm_pwm(&without(baseline(), &[name])), None, "{name}");
        }
    }

    #[test]
    fn esc_record_round_trips_in_json() {
        let r = record(2.0, 1600.0, 1000.0, 2000.0);
        let text = serde_json::to_string(&r).expect("json");
        let back: EscRecord = serde_json::from_str(&text).expect("json");
        assert_eq!(back, r);
        // Un campo in più o in meno non si legge.
        let extra = text.replacen('{', "{\"altro\":1,", 1);
        assert!(serde_json::from_str::<EscRecord>(&extra).is_err());
        assert!(serde_json::from_str::<EscRecord>("{\"mot_pwm_type\":2}").is_err());
    }

    #[test]
    fn esc_record_from_params() {
        let r = EscRecord::from_params(&bench(), "2026-12-01", BOARD).expect("record");
        assert_eq!(r, record(2.0, 1600.0, 1000.0, 2000.0));
        assert_eq!(r.check(), Ok(()));
        // Non letto e non valido sono due risposte diverse, con il motivo.
        let p = without(bench(), &["RC_SPEED", "MOT_PWM_MAX"]);
        let e = EscRecord::from_params(&p, "2026-12-01", BOARD).expect_err("non letti");
        assert_eq!(e, EscRecordError::Unread(vec!["RC_SPEED", "MOT_PWM_MAX"]));
        assert_eq!(e.to_string(), "parametri non letti: RC_SPEED, MOT_PWM_MAX");
        let e = EscRecord::from_params(&bench(), "01/12/2026", BOARD).expect_err("data");
        assert!(
            matches!(&e, EscRecordError::Invalid(m) if m.contains("AAAA-MM-GG")),
            "{e:?}"
        );
        assert!(e.to_string().starts_with("voce non valida: "), "{e}");
        let p = with(bench(), &[("MOT_PWM_MIN", 2000.0)]);
        let e = EscRecord::from_params(&p, "2026-12-01", BOARD).expect_err("min");
        assert!(
            matches!(&e, EscRecordError::Invalid(m) if m.contains("MOT_PWM_MIN")),
            "{e:?}"
        );
    }

    #[test]
    fn esc_record_checks_on_both_sides() {
        let ok = |r: EscRecord| r.check().is_ok();
        // MOT_PWM_TYPE intero da 0 a 9.
        assert!(ok(record(0.0, 1600.0, 1000.0, 2000.0)));
        assert!(ok(record(9.0, 1600.0, 1000.0, 2000.0)));
        assert!(!ok(record(10.0, 1600.0, 1000.0, 2000.0)));
        assert!(!ok(record(-1.0, 1600.0, 1000.0, 2000.0)));
        assert!(!ok(record(2.5, 1600.0, 1000.0, 2000.0)));
        // RC_SPEED intero maggiore di 0.
        assert!(ok(record(2.0, 1.0, 1000.0, 2000.0)));
        assert!(!ok(record(2.0, 0.0, 1000.0, 2000.0)));
        assert!(!ok(record(2.0, 1600.5, 1000.0, 2000.0)));
        assert!(!ok(record(2.0, f32::INFINITY, 1000.0, 2000.0)));
        // 1 ≤ MIN < MAX, interi.
        assert!(ok(record(2.0, 1600.0, 1.0, 2000.0)));
        assert!(!ok(record(2.0, 1600.0, 0.0, 2000.0)));
        assert!(ok(record(2.0, 1600.0, 1999.0, 2000.0)));
        assert!(!ok(record(2.0, 1600.0, 2000.0, 2000.0)));
        assert!(!ok(record(2.0, 1600.0, 1000.5, 2000.0)));
        // La data: AAAA-MM-GG di un giorno che esiste.
        let dated = |d: &str| EscRecord {
            date: d.to_string(),
            ..record(2.0, 1600.0, 1000.0, 2000.0)
        };
        for d in [
            "2026-12-01",
            "2028-02-29",
            "2000-02-29",
            "2026-01-31",
            "0001-01-01",
        ] {
            assert!(ok(dated(d)), "{d}");
        }
        for d in [
            "",
            " ",
            "2026-02-29",
            "1900-02-29",
            "2026-13-01",
            "2026-00-10",
            "2026-04-31",
            "2026-12-00",
            "01/12/2026",
            "2026-1-01",
            "2026-12-01 ",
            "+026-12-01",
            "0000-01-01",
            "0000-02-29",
        ] {
            assert!(!ok(dated(d)), "{d:?}");
        }
        // La scheda: un UID in esadecimale maiuscolo, o nessuna (una voce
        // scritta prima che il registro la tenesse).
        let board = |b: Option<&str>| EscRecord {
            board: b.map(str::to_string),
            ..record(2.0, 1600.0, 1000.0, 2000.0)
        };
        assert!(ok(board(None)));
        assert!(ok(board(Some("00000000000000AB"))));
        for b in ["", "3a1f", "3A1F 00", "G1", &"A".repeat(BOARD_KEY_MAX + 1)] {
            assert!(!ok(board(Some(b))), "{b:?}");
        }
    }
}
