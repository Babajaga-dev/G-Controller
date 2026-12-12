//! Cancello dei parametri, controlli prima del volo ed eco della scheda.
//!
//! Logica pura sui valori che la scheda ha mandato (HEARTBEAT, PARAM_VALUE, RC_CHANNELS) e
//! su quelli che G-Controller calcola da essi: nessun thread, nessun orologio. Un parametro
//! che la scheda non dichiara, un valore non valido o uno stato ignoto fanno fallire la
//! voce: mai un Ok per difetto. Le soglie scelte da G-Controller portano nel testo la
//! scritta «scelta della procedura».

use std::sync::OnceLock;
use std::time::{Duration, Instant};

use crate::checks::{Doubt, ParamLookup};
use crate::modes::copter_mode_name;
use crate::text::it_num;

use super::board::{BoardModel, Ch, Channel};
use super::{
    Activation, ManualControl, PadBattery, PadHealth, ARMED_FRESH, BATTERY_ARM_MIN, ECHO_STABLE,
    ECHO_STILL_US, ECHO_TOLERANCE_US, FS_GCS_TIMEOUT_MAX_S, FS_THR_MARGIN_US, LIFE_SILENCE,
    LINK_LOSS_WARN, PILOT_MODES, RC_FS_TIMEOUT_MAX_S, RC_MAX_LOWEST, RC_MIN_HIGHEST,
    RC_PWM_HIGHEST, RC_PWM_LOWEST, SNAPSHOT_MAX_AGE,
};

/// Un parametro senza valore. Attraverso `ParamLookup` il cancello non distingue un
/// parametro non letto, uno in dubbio e uno che la scheda non dichiara: il testo è vero
/// in tutti e tre i casi. Chi sa di più (il pezzo del joypad in `checks`, che guarda i
/// tre stati prima del cancello) lo sostituisce con il caso preciso.
pub(crate) const NOT_READ: &str = "senza valore (non letto, in dubbio o assente sulla scheda)";
/// Più parametri senza valore, come `NOT_READ`.
pub(crate) const NOT_READ_MANY: &str = "senza valore (non letti, in dubbio o assenti sulla scheda)";
/// Un parametro senza valore, come `NOT_READ`, e la regola che solo lui verifica.
/// Contiene `NOT_READ`.
const NOT_VERIFIED: &str =
    "parametro senza valore (non letto, in dubbio o assente sulla scheda), non verificato";

/// `FS_THR_VALUE` più basso che la scheda accetta («Check FS_THR_VALUE» di
/// `AP_Arming_Copter::parameter_checks`), in µs.
const FS_THR_VALUE_LOWEST: i32 = 910;

/// Unità di MANUAL_CONTROL a fondo corsa su x, y e r.
const UNITS_FULL: i16 = 1000;
/// `control_in` di un canale d'angolo a fondo corsa (`ROLL_PITCH_YAW_INPUT_MAX`).
const ANGLE_FULL: i32 = 4500;

/// Requisito dei canali RC1-4, fatto una volta dalle costanti della procedura; sul gas
/// (`throttle`) anche il margine di `FS_THR_VALUE`.
fn rc_want(throttle: bool) -> &'static str {
    static ANGLE: OnceLock<String> = OnceLock::new();
    static THROTTLE: OnceLock<String> = OnceLock::new();
    let cell = if throttle { &THROTTLE } else { &ANGLE };
    cell.get_or_init(|| {
        let mut w = format!(
            "MIN fra {RC_PWM_LOWEST} e {RC_MIN_HIGHEST}, MAX fra {RC_MAX_LOWEST} e \
             {RC_PWM_HIGHEST} (scelta della procedura), TRIM = (MIN + MAX)/2, REVERSED 0, \
             DZ ≥ 0, ogni verso vivo"
        );
        if throttle {
            w.push_str(&format!(
                ", FS_THR_VALUE ≥ {FS_THR_VALUE_LOWEST} e < MIN − {FS_THR_MARGIN_US} \
                 (controllo della scheda)"
            ));
        }
        w
    })
}

/// Requisito dei tempi dei failsafe, fatto una volta dalle costanti della procedura.
fn timeouts_want() -> &'static str {
    static WANT: OnceLock<String> = OnceLock::new();
    WANT.get_or_init(|| {
        format!(
            "FS_GCS_TIMEOUT ≥ RC_FS_TIMEOUT e ≤ {} s, RC_FS_TIMEOUT > 0 e ≤ {} s \
             (scelta della procedura)",
            it_num(FS_GCS_TIMEOUT_MAX_S),
            it_num(RC_FS_TIMEOUT_MAX_S)
        )
    })
}

/// Una voce del cancello dei parametri: `read` è quello che la scheda ha mandato (o il
/// motivo del rifiuto, con i nomi dei parametri), `want` la regola.
#[derive(Debug, Clone, PartialEq)]
pub struct GateItem {
    pub id: &'static str,
    pub ok: bool,
    pub read: String,
    pub want: &'static str,
    /// Un parametro della voce letto ma in dubbio (`ParamLookup::doubt`), il più grave:
    /// con `Doubt::Uncertain` chi mostra la voce offre «Rileggi i parametri»
    /// (`Command::RequestParams`), con `Doubt::Writing` dice di aspettare la scheda.
    pub doubt: Option<Doubt>,
    /// Forma del testo, decisa da chi costruisce la voce.
    shape: Shape,
}

/// Come `GateItem::text` mette insieme id, lettura e requisito.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Shape {
    /// La lettura comincia con il nome di un parametro: fra id e lettura va «: ».
    named: bool,
    /// C'è un valore letto da confrontare con il requisito: si aggiunge «(serve …)». Un
    /// parametro senza valore non ha niente da confrontare.
    want: bool,
}

impl GateItem {
    /// «FS_GCS_ENABLE 0 (serve 1, RTL)»; «RC2: RC2_TRIM 1510 (serve …)» per le voci di più
    /// parametri; «MAV_GCS_SYSID senza valore (non letto, in dubbio o assente sulla scheda)».
    pub fn text(&self) -> String {
        let sep = if self.shape.named { ": " } else { " " };
        if self.shape.want {
            format!("{}{sep}{} (serve {})", self.id, self.read, self.want)
        } else {
            format!("{}{sep}{}", self.id, self.read)
        }
    }
}

/// Il testo di un parametro letto ma in dubbio (`ParamLookup::doubt`): mai «non letto».
/// Con una scrittura aperta si aspetta la scheda; con il valore incerto serve uno
/// scaricamento nuovo («Rileggi i parametri»).
fn doubt_words(d: Doubt) -> &'static str {
    match d {
        Doubt::Writing => "in dubbio: una sua scrittura è aperta, aspetta la risposta della scheda",
        Doubt::Uncertain => {
            "in dubbio: il valore della scheda è incerto, rileggi i parametri («Rileggi i parametri»)"
        }
    }
}

/// Il dubbio che pesa di più fra due: l'incerto chiede di rileggere, la scrittura aperta
/// si chiude da sola.
fn worse(a: Option<Doubt>, b: Option<Doubt>) -> Option<Doubt> {
    match (a, b) {
        (Some(Doubt::Uncertain), _) | (_, Some(Doubt::Uncertain)) => Some(Doubt::Uncertain),
        (Some(d), _) | (None, Some(d)) => Some(d),
        (None, None) => None,
    }
}

/// Lettura di un parametro intero.
enum Read {
    Missing,
    /// Letto, ma il valore non è noto adesso.
    Doubt(Doubt),
    /// Non finito, non intero o fuori dai 32 bit.
    Bad(f32),
    /// Un intero oltre 2²⁴ per una regola sui bit: il numero vero non si sa (vedi
    /// `read_bits`).
    Inexact(i64),
    Int(i64),
}

/// La scheda manda ogni parametro intero come `f32` per valore
/// (`MAV_PROTOCOL_CAPABILITY_PARAM_ENCODE_C_CAST`, `cast_to_float` in `GCS_Param.cpp`).
/// Il più grande intero a 32 bit senza segno, 4294967295 (`MAV_GCS_SYSID` su master 4.8.0-dev
/// è `uint32`), arriva come 2³²: è il limite in alto.
const UINT32_AS_FLOAT: f32 = 4_294_967_296.0;
/// Il più piccolo intero a 32 bit con segno, −2³¹, esatto in `f32`: il limite in basso.
const INT32_MIN_AS_FLOAT: f32 = -2_147_483_648.0;
/// 2²⁴: fino a qui ogni intero arriva esatto in `f32`; oltre, i bit bassi si perdono
/// nell'arrotondamento.
const FLOAT_EXACT_INT: i64 = 1 << 24;

/// Un intero a 32 bit, con o senza segno, come la scheda lo manda. Basta alle regole di
/// uguaglianza e di confronto: un valore oltre 2²⁴ arriva arrotondato, ma non diventa mai
/// uguale a uno dei valori piccoli che il cancello vuole, né entra in un intervallo piccolo,
/// quindi la voce fallisce chiusa e il testo mostra il numero arrivato.
fn read_int(p: &dyn ParamLookup, name: &str) -> Read {
    match p.value(name) {
        None => p.doubt(name).map_or(Read::Missing, Read::Doubt),
        // Dentro i 32 bit la conversione in `i64` è esatta.
        Some(v)
            if v.is_finite()
                && v.fract() == 0.0
                && (INT32_MIN_AS_FLOAT..=UINT32_AS_FLOAT).contains(&v) =>
        {
            Read::Int(v as i64)
        }
        Some(v) => Read::Bad(v),
    }
}

/// Un parametro letto per una regola sui suoi bit: oltre 2²⁴ in valore assoluto il `f32`
/// non dice più i bit bassi (268435472, bit 28 e bit 4, arriva come 268435456 con il bit 4
/// spento), e la regola non è verificabile.
fn read_bits(p: &dyn ParamLookup, name: &str) -> Read {
    match read_int(p, name) {
        Read::Int(n) if n.abs() > FLOAT_EXACT_INT => Read::Inexact(n),
        r => r,
    }
}

/// Testo di un intero oltre 2²⁴ per una regola sui bit.
fn inexact(n: i64) -> String {
    format!(
        "{} non valido: oltre {FLOAT_EXACT_INT} la scheda lo manda arrotondato, non verificato",
        it_int(n)
    )
}

/// Lettura di un tempo in secondi. Sono parametri `float` della scheda: il `f32` di
/// PARAM_VALUE è il valore stesso, e i confronti con i limiti non perdono niente.
enum Seconds {
    Missing,
    /// Letto, ma il valore non è noto adesso.
    Doubt(Doubt),
    /// Non finito.
    Bad,
    Value(f32),
}

fn read_seconds(p: &dyn ParamLookup, name: &str) -> Seconds {
    match p.value(name) {
        None => p.doubt(name).map_or(Seconds::Missing, Seconds::Doubt),
        Some(v) if v.is_finite() => Seconds::Value(v),
        Some(_) => Seconds::Bad,
    }
}

/// Intero con il meno tipografico.
fn it_int(n: i64) -> String {
    n.to_string().replace('-', "−")
}

/// Testo di un valore non valido.
fn bad(v: f32) -> String {
    if v.is_finite() {
        format!("{} non valido", it_num(v))
    } else {
        "non valido".into()
    }
}

fn bit(n: i64, b: u32) -> bool {
    (n >> b) & 1 == 1
}

/// Voce di un solo parametro intero, con una regola di uguaglianza o di confronto.
fn single(
    p: &dyn ParamLookup,
    id: &'static str,
    want: &'static str,
    rule: fn(i64) -> bool,
) -> GateItem {
    single_read(read_int(p, id), id, want, rule)
}

/// Voce di un solo parametro intero, con una regola sui bit (`read_bits`).
fn single_bits(
    p: &dyn ParamLookup,
    id: &'static str,
    want: &'static str,
    rule: fn(i64) -> bool,
) -> GateItem {
    single_read(read_bits(p, id), id, want, rule)
}

fn single_read(r: Read, id: &'static str, want: &'static str, rule: fn(i64) -> bool) -> GateItem {
    let mut doubt = None;
    let (ok, read, with_want) = match r {
        Read::Missing => (false, NOT_READ.to_string(), false),
        Read::Doubt(d) => {
            doubt = Some(d);
            (false, doubt_words(d).to_string(), false)
        }
        Read::Bad(v) => (false, bad(v), true),
        Read::Inexact(n) => (false, inexact(n), true),
        Read::Int(n) => (rule(n), it_int(n), true),
    };
    GateItem {
        id,
        ok,
        read,
        want,
        doubt,
        shape: Shape {
            named: false,
            want: with_want,
        },
    }
}

/// Voce di più parametri: raccoglie quelli che mancano e i problemi, con i nomi.
#[derive(Default)]
struct Group {
    missing: Vec<String>,
    /// I parametri letti ma in dubbio, con il perché.
    doubtful: Vec<(String, Doubt)>,
    problems: Vec<String>,
}

impl Group {
    fn int(&mut self, p: &dyn ParamLookup, name: &str) -> Option<i64> {
        match read_int(p, name) {
            Read::Missing => {
                self.missing.push(name.into());
                None
            }
            Read::Doubt(d) => {
                self.doubtful.push((name.into(), d));
                None
            }
            Read::Bad(v) => {
                self.problems.push(format!("{name} {}", bad(v)));
                None
            }
            Read::Inexact(n) => {
                self.problems.push(format!("{name} {}", inexact(n)));
                None
            }
            Read::Int(n) => Some(n),
        }
    }

    /// Un tempo in secondi (parametro `float`).
    fn seconds(&mut self, p: &dyn ParamLookup, name: &str) -> Option<f32> {
        match read_seconds(p, name) {
            Seconds::Missing => {
                self.missing.push(name.into());
                None
            }
            Seconds::Doubt(d) => {
                self.doubtful.push((name.into(), d));
                None
            }
            Seconds::Bad => {
                self.problems.push(format!("{name} non valido"));
                None
            }
            Seconds::Value(v) => Some(v),
        }
    }

    /// Un `AP_Int16` della scheda, convertito come in `board.rs`. Ogni intero a 16 bit è
    /// esatto in `f32`: i confronti e le uguaglianze dei canali valgono sul numero vero.
    fn int16(&mut self, p: &dyn ParamLookup, name: &str) -> Option<i32> {
        let n = self.int(p, name)?;
        match i16::try_from(n) {
            Ok(v) => Some(i32::from(v)),
            Err(_) => {
                self.problems
                    .push(format!("{name} {} non valido", it_int(n)));
                None
            }
        }
    }

    /// Chiude la voce: i parametri mancanti e quelli fuori regola insieme, con i nomi;
    /// `ok_read` se non c'è niente da dire.
    fn finish(self, id: &'static str, want: &'static str, ok_read: String) -> GateItem {
        let mut parts = Vec::new();
        if !self.missing.is_empty() {
            let tail = if self.missing.len() == 1 {
                NOT_READ
            } else {
                NOT_READ_MANY
            };
            parts.push(format!("{} {tail}", self.missing.join(", ")));
        }
        let mut doubt = None;
        for (name, d) in &self.doubtful {
            parts.push(format!("{name} {}", doubt_words(*d)));
            doubt = worse(doubt, Some(*d));
        }
        let wrong = !self.problems.is_empty();
        parts.extend(self.problems);
        let ok = parts.is_empty();
        let (read, shape) = if ok {
            (
                ok_read,
                Shape {
                    named: false,
                    want: true,
                },
            )
        } else {
            (
                parts.join(", "),
                Shape {
                    named: true,
                    want: wrong,
                },
            )
        };
        GateItem {
            id,
            ok,
            read,
            want,
            doubt,
            shape,
        }
    }
}

/// Dove un canale, nel modello della scheda, non arriva con i valori che il joypad manda.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Dead {
    /// Al centro l'uscita non è nulla.
    Rest,
    /// Il comando che porta il canale a `RCn_MIN` non dà l'uscita piena.
    Min,
    /// Il comando che porta il canale a `RCn_MAX` non dà l'uscita piena.
    Max,
}

/// Versi morti di un canale, con il modello di ArduCopter 4.7.3 (la catena è uguale su
/// master 4.8.0-dev). Il modello calcola
/// ogni canale da solo: gli altri tre ricevono gli stessi valori e non contano.
fn dead_directions(c: Channel, ch: Ch, thr_dz: i32) -> Vec<Dead> {
    let b = BoardModel {
        roll: c,
        pitch: c,
        throttle: c,
        yaw: c,
        thr_dz,
    };
    let mut dead = Vec::new();
    if ch == Ch::Throttle {
        // z 0 porta il gas a MIN e deve scendere; z 1000 a MAX e deve salire.
        if b.climb(ManualControl::NEUTRAL.z()) != 0 {
            dead.push(Dead::Rest);
        }
        if b.climb(0) != -1 {
            dead.push(Dead::Min);
        }
        if b.climb(UNITS_FULL) != 1 {
            dead.push(Dead::Max);
        }
    } else {
        let out = |v: i16| b.angle_in(ch, i32::from(b.pwm_channel(ch, v)));
        // Il beccheggio è invertito: x +1000 porta il canale a MIN.
        let (to_min, to_max) = if ch == Ch::Pitch {
            (UNITS_FULL, -UNITS_FULL)
        } else {
            (-UNITS_FULL, UNITS_FULL)
        };
        if out(0) != 0 {
            dead.push(Dead::Rest);
        }
        if out(to_min) != -ANGLE_FULL {
            dead.push(Dead::Min);
        }
        if out(to_max) != ANGLE_FULL {
            dead.push(Dead::Max);
        }
    }
    dead
}

/// Testo dei versi morti del canale `n`, con il nome dell'asse.
fn dead_text(dead: &[Dead], n: u8, axis: &str) -> String {
    let mut why = Vec::new();
    if dead.contains(&Dead::Rest) {
        why.push(format!("{axis} si muove già al centro"));
    }
    let ends: Vec<String> = dead
        .iter()
        .filter_map(|d| match d {
            Dead::Min => Some(format!("verso RC{n}_MIN")),
            Dead::Max => Some(format!("verso RC{n}_MAX")),
            Dead::Rest => None,
        })
        .collect();
    if !ends.is_empty() {
        why.push(format!("{axis} non risponde {}", ends.join(" e ")));
    }
    why.join(", ")
}

/// Voce di un canale del pilota: `RCn_MIN/MAX/TRIM/DZ/REVERSED` (e `THR_DZ` sul gas), i
/// versi morti nel modello della scheda e, sul gas, `FS_THR_VALUE`. Ogni regola si
/// controlla appena i suoi parametri sono letti: uno mancante non nasconde gli altri.
fn rc_channel(p: &dyn ParamLookup, n: u8, ch: Ch, id: &'static str, axis: &str) -> GateItem {
    let name = |f: &str| format!("RC{n}_{f}");
    let i = |v: i32| it_int(i64::from(v));
    let throttle = ch == Ch::Throttle;
    let mut g = Group::default();
    let min = g.int16(p, &name("MIN"));
    let max = g.int16(p, &name("MAX"));
    let trim = g.int16(p, &name("TRIM"));
    let dz = g.int16(p, &name("DZ"));
    let reversed = g.int(p, &name("REVERSED"));
    let thr_dz = if throttle {
        g.int16(p, "THR_DZ")
    } else {
        Some(0)
    };
    // Un PWM 0 per la scheda è «nessun override»: gli estremi restano nella corsa.
    if let Some(min) = min.filter(|m| !(RC_PWM_LOWEST..=RC_MIN_HIGHEST).contains(m)) {
        g.problems.push(format!("{} {}", name("MIN"), i(min)));
    }
    if let Some(max) = max.filter(|m| !(RC_MAX_LOWEST..=RC_PWM_HIGHEST).contains(m)) {
        g.problems.push(format!("{} {}", name("MAX"), i(max)));
    }
    // Il PWM che la scheda calcola per il centro: MIN + (MAX − MIN)/2, troncato.
    if let (Some(min), Some(max), Some(trim)) = (min, max, trim) {
        if trim != (min + max) / 2 {
            g.problems.push(format!("{} {}", name("TRIM"), i(trim)));
        }
    }
    if let Some(r) = reversed.filter(|&r| r != 0) {
        g.problems
            .push(format!("{} {}", name("REVERSED"), it_int(r)));
    }
    if let Some(dz) = dz.filter(|&dz| dz < 0) {
        g.problems.push(format!("{} {}", name("DZ"), i(dz)));
    }
    let mut ok_read = String::new();
    if let (Some(min), Some(max), Some(trim), Some(dz), Some(thr_dz)) = (min, max, trim, dz, thr_dz)
    {
        // I versi morti si attribuiscono alle zone morte solo con le regole del canale a
        // posto; FS_THR_VALUE, che non c'entra, si guarda dopo.
        if g.problems.is_empty() {
            let dead = dead_directions(Channel { min, max, trim, dz }, ch, thr_dz);
            if !dead.is_empty() {
                let cause = if throttle {
                    format!("{} {} e THR_DZ {}", name("DZ"), i(dz), i(thr_dz))
                } else {
                    format!("{} {}", name("DZ"), i(dz))
                };
                g.problems
                    .push(format!("{cause}: {}", dead_text(&dead, n, axis)));
            }
        }
        ok_read = format!(
            "MIN {}, MAX {}, TRIM {}, DZ {}, REVERSED 0",
            i(min),
            i(max),
            i(trim),
            i(dz)
        );
        if throttle {
            ok_read.push_str(&format!(", THR_DZ {}", i(thr_dz)));
        }
    }
    if throttle {
        let fs_thr = g.int16(p, "FS_THR_VALUE");
        // La discesa piena (z 0 → RC3_MIN) non deve mai far scattare il failsafe del gas, che
        // su master (4.8.0-dev) scatta con il gas uguale o sotto FS_THR_VALUE (`<=`; la
        // 4.7.3 solo sotto). FS_THR_VALUE < RC3_MIN − 10 lo garantisce con 10 µs di margine,
        // ed è il controllo della scheda stessa («Check FS_THR_VALUE»: rifiuta RC3_MIN ≤
        // FS_THR_VALUE + 10 e FS_THR_VALUE < 910, in `AP_Arming_Copter::parameter_checks`,
        // uguale nella 4.7.3).
        if let (Some(min), Some(fs_thr)) = (min, fs_thr) {
            if fs_thr >= min - FS_THR_MARGIN_US || fs_thr < FS_THR_VALUE_LOWEST {
                g.problems.push(format!("FS_THR_VALUE {}", i(fs_thr)));
            }
        }
        if let Some(fs_thr) = fs_thr {
            ok_read.push_str(&format!(", FS_THR_VALUE {}", i(fs_thr)));
        }
    }
    g.finish(id, rc_want(throttle), ok_read)
}

/// Il cancello di attivazione: le regole dei parametri della scheda che devono valere
/// prima che il joypad possa volare, nell'ordine.
pub fn gate(p: &dyn ParamLookup) -> Vec<GateItem> {
    let mut items = vec![
        single(p, "FS_THR_ENABLE", "1, RTL", |n| n == 1),
        single(p, "FS_GCS_ENABLE", "1, RTL", |n| n == 1),
        single_bits(p, "FS_OPTIONS", "bit 4 spento", |n| !bit(n, 4)),
    ];

    // Se il PC o il collegamento cadono, la scheda vola con le ultime levette fino al
    // failsafe: i due tempi hanno un massimo (scelta della procedura).
    let mut g = Group::default();
    let fs = g.seconds(p, "FS_GCS_TIMEOUT");
    let rc = g.seconds(p, "RC_FS_TIMEOUT");
    // Ogni regola appena i suoi tempi sono letti: uno mancante non nasconde l'altro.
    if let Some(rc) = rc.filter(|&rc| !(rc > 0.0 && rc <= RC_FS_TIMEOUT_MAX_S)) {
        g.problems.push(format!("RC_FS_TIMEOUT {} s", it_num(rc)));
    }
    if let Some(fs) = fs {
        let below_rc = rc.is_some_and(|rc| fs < rc);
        if below_rc || fs > FS_GCS_TIMEOUT_MAX_S {
            g.problems.push(format!("FS_GCS_TIMEOUT {} s", it_num(fs)));
        }
    }
    let ok_read = match (fs, rc) {
        (Some(fs), Some(rc)) => format!("{} s, RC_FS_TIMEOUT {} s", it_num(fs), it_num(rc)),
        _ => String::new(),
    };
    items.push(g.finish("FS_GCS_TIMEOUT", timeouts_want(), ok_read));

    // 0 spegne gli override, −1 li tiene per sempre.
    let mut doubt = None;
    let (ok, read, with_want) = match read_seconds(p, "RC_OVERRIDE_TIME") {
        Seconds::Missing => (false, NOT_READ.to_string(), false),
        Seconds::Doubt(d) => {
            doubt = Some(d);
            (false, doubt_words(d).to_string(), false)
        }
        Seconds::Bad => (false, "non valido".to_string(), true),
        Seconds::Value(v) => (v > 0.0, format!("{} s", it_num(v)), true),
    };
    items.push(GateItem {
        id: "RC_OVERRIDE_TIME",
        ok,
        read,
        want: "> 0",
        doubt,
        shape: Shape {
            named: false,
            want: with_want,
        },
    });

    items.extend([
        rc_options(p),
        single(p, "FLTMODE_CH", "0", |n| n == 0),
        single(p, "MAV_GCS_SYSID", "255", |n| n == 255),
        single_bits(p, "PILOT_THR_BHV", "bit 0 acceso", |n| bit(n, 0)),
    ]);

    let mut g = Group::default();
    for (name, want) in [
        ("RCMAP_ROLL", 1),
        ("RCMAP_PITCH", 2),
        ("RCMAP_THROTTLE", 3),
        ("RCMAP_YAW", 4),
    ] {
        if let Some(v) = g.int(p, name) {
            if v != want {
                g.problems.push(format!("{name} {}", it_int(v)));
            }
        }
    }
    items.push(g.finish(
        "RCMAP",
        "1, 2, 3, 4 (rollio, beccheggio, gas, imbardata)",
        "1, 2, 3, 4".into(),
    ));

    items.extend([
        rc_channel(p, 1, Ch::Roll, "RC1", "il rollio"),
        rc_channel(p, 2, Ch::Pitch, "RC2", "il beccheggio"),
        rc_channel(p, 3, Ch::Throttle, "RC3", "la salita"),
        rc_channel(p, 4, Ch::Yaw, "RC4", "l'imbardata"),
    ]);

    // 46 è «RC override enable»: con quella funzione un canale spegne gli override.
    let mut g = Group::default();
    for n in 1..=16 {
        let name = format!("RC{n}_OPTION");
        if let Some(v) = g.int(p, &name) {
            if (n <= 4 && v != 0) || v == 46 {
                g.problems.push(format!("{name} {}", it_int(v)));
            }
        }
    }
    items.push(g.finish(
        "RCn_OPTION",
        "RC1-4 a 0, nessun RCn a 46",
        "RC1-4 a 0, nessuno a 46".into(),
    ));

    items.push(single(p, "ARMING_SKIPCHK", "0", |n| n == 0));
    items.push(arming_rudder(p));
    items
}

/// Bit di `RC_OPTIONS` «Clear MAVLink overrides on any stick input» (`CLEAR_OVERRIDES_BY_RC`,
/// nuovo su master 4.8.0-dev).
const RC_OPTIONS_CLEAR_BY_RC: u32 = 14;

/// Voce di una regola che il cancello controlla solo leggendo il parametro: senza il
/// parametro, o con un valore non valido, la regola resta non verificata e blocca.
fn unverified(id: &'static str, want: &'static str, read: Read) -> Result<i64, GateItem> {
    let mut doubt = None;
    let (read, named, with_want) = match read {
        Read::Int(n) => return Ok(n),
        Read::Missing => (NOT_VERIFIED.to_string(), true, false),
        Read::Doubt(d) => {
            doubt = Some(d);
            (format!("{}, non verificato", doubt_words(d)), false, false)
        }
        Read::Bad(v) => (format!("{}: non verificato", bad(v)), false, true),
        Read::Inexact(n) => (inexact(n), false, true),
    };
    Err(GateItem {
        id,
        ok: false,
        read,
        want,
        doubt,
        shape: Shape {
            named,
            want: with_want,
        },
    })
}

/// Voce di un solo parametro intero con la lettura già fatta.
fn int_item(id: &'static str, want: &'static str, ok: bool, read: String) -> GateItem {
    GateItem {
        id,
        ok,
        read,
        want,
        doubt: None,
        shape: Shape {
            named: false,
            want: true,
        },
    }
}

/// La voce del cancello «Identità della scheda confermata» (`LinkStats::identity_confirmed`):
/// AUTOPILOT_VERSION ha dato l'UID e un HEARTBEAT dopo l'ha seguita. Senza, il worker
/// rifiuta l'inizio del flusso, l'Arm e il decollo (`Refusal::BoardUnconfirmed`), e il
/// joypad non si attiva. Non è un parametro: la aggiunge il runtime del pilota alle voci di
/// [`gate`].
pub fn identity_item(confirmed: bool) -> GateItem {
    GateItem {
        id: IDENTITY_ITEM,
        ok: confirmed,
        read: if confirmed { "sì" } else { IDENTITY_NOT_YET }.into(),
        want: "AUTOPILOT_VERSION con l'UID e un HEARTBEAT dopo",
        doubt: None,
        shape: Shape {
            named: true,
            want: !confirmed,
        },
    }
}

/// L'id della voce dell'identità della scheda.
pub const IDENTITY_ITEM: &str = "Identità della scheda confermata";

/// La lettura della voce dell'identità non ancora confermata: cosa fare, senza ripetere l'id.
pub const IDENTITY_NOT_YET: &str = "no: aspetta la risposta della scheda o ricollegati";

/// `RC_OPTIONS`: bit 0 acceso (la ricevente si ignora), bit 1 spento (gli override
/// valgono), bit 6 spento (la scheda controlla le levette neutre all'armamento) e bit 14
/// spento. Con il bit 14 acceso (`CLEAR_OVERRIDES_BY_RC`, nuovo su master 4.8.0-dev; nella
/// 4.7.3 il bit non esiste) una levetta di una radio fuori dal centro fa scartare alla
/// scheda ogni MANUAL_CONTROL, finché un interruttore della radio non riaccende gli
/// override (`RC_Channels::read_input`): senza ricevente il valore grezzo dei canali è 0,
/// fuori dal centro, e può succedere già al primo MANUAL_CONTROL (confidenza media: dipende
/// dalla `RCInput` della scheda). Il joypad non comanderebbe più
/// niente. Non letto, il bit 14 non è verificato e la voce blocca.
fn rc_options(p: &dyn ParamLookup) -> GateItem {
    const ID: &str = "RC_OPTIONS";
    const WANT: &str = "bit 0 acceso, bit 1, 6 e 14 spenti";
    let n = match unverified(ID, WANT, read_bits(p, ID)) {
        Ok(n) => n,
        Err(item) => return item,
    };
    if bit(n, RC_OPTIONS_CLEAR_BY_RC) {
        let read = format!(
            "{}: il bit 14 («Clear MAVLink overrides on any stick input») è acceso: senza \
             ricevente la scheda può scartare il joypad già al primo MANUAL_CONTROL, con una \
             radio appena se ne muove una levetta; spegnilo, togliendo 16384 dal valore",
            it_int(n)
        );
        return int_item(ID, WANT, false, read);
    }
    int_item(ID, WANT, bit(n, 0) && !bit(n, 1) && !bit(n, 6), it_int(n))
}

/// `ARMING_RUDDER` deve essere 0. Con ogni altro valore la levetta dell'imbardata tenuta a
/// destra 3 s arma la scheda (`AP_Arming::arm` rifiuta solo 0); con 2 (il valore di
/// fabbrica di Copter) tenuta a sinistra 3 s con il gas a zero la disarma, a terra e anche in
/// volo nei modi con il gas manuale (Stabilize, Acro, SystemId, Turtle:
/// `AP_Arming_Copter::disarm`). La scheda legge l'ingresso RC, che con il joypad è
/// l'override di MANUAL_CONTROL (`RC_Channels::rudder_arm_disarm_check`; master 4.8.0-dev
/// e 4.7.3 uguali). Con il joypad si arma e si disarma solo con il gesto e il comando di
/// G-Controller, mai con una combinazione delle levette. Non letto, non è verificato e la
/// voce blocca.
fn arming_rudder(p: &dyn ParamLookup) -> GateItem {
    const ID: &str = "ARMING_RUDDER";
    const WANT: &str = "0, l'armamento e il disarmo solo dai comandi di G-Controller";
    let n = match unverified(ID, WANT, read_int(p, ID)) {
        Ok(n) => n,
        Err(item) => return item,
    };
    let why = match n {
        0 => return int_item(ID, WANT, true, "0".into()),
        2 => {
            ": la levetta dell'imbardata tenuta a destra 3 s arma la scheda e, con il gas a \
               zero, a sinistra la disarma, a terra e anche in volo in Stabilize, Acro, \
               SystemId e Turtle, anche dal joypad; mettilo a 0"
        }
        _ => {
            ": la levetta dell'imbardata tenuta a destra 3 s arma la scheda, anche dal \
               joypad; mettilo a 0"
        }
    };
    int_item(ID, WANT, false, format!("{}{why}", it_int(n)))
}

/// Le voci dei controlli prima del volo, nell'ordine della spec.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CheckId {
    Heartbeat,
    BoardParams,
    BenchPass,
    PadAlive,
    PadBattery,
    Echo,
    Neutral,
    Mode,
    LossPolicy,
    Link,
    Install,
}

/// Voci che bloccano l'attivazione (1-4), solo quando sono `Fail`. La prova al banco blocca
/// solo al banco (eliche da confermare tolte); in volo è un avviso.
const ACTIVATION_CHECKS: [CheckId; 4] = [
    CheckId::Heartbeat,
    CheckId::BoardParams,
    CheckId::BenchPass,
    CheckId::PadAlive,
];

/// Voci che bloccano l'armamento (1-8 e 11), solo quando sono `Fail`, come sopra.
const ARM_CHECKS: [CheckId; 9] = [
    CheckId::Heartbeat,
    CheckId::BoardParams,
    CheckId::BenchPass,
    CheckId::PadAlive,
    CheckId::PadBattery,
    CheckId::Echo,
    CheckId::Neutral,
    CheckId::Mode,
    CheckId::Install,
];

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CheckState {
    Ok,
    Fail,
    Warn,
    Info,
}

/// Esito di un controllo: `source` dice da dove viene il dato.
#[derive(Debug, Clone, PartialEq)]
pub struct CheckItem {
    pub id: CheckId,
    pub state: CheckState,
    pub label: &'static str,
    pub detail: String,
    pub source: &'static str,
}

/// Prova al banco con il joypad scelto.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BenchState {
    Passed,
    NotPassed,
    NoPad,
}

/// Installazione: `--sim` non la controlla.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum InstallState {
    Sim,
    Real {
        sdl_ok: bool,
        pi_wifi_confirmed: bool,
    },
}

/// Confronto fra l'uscita di G-Controller e l'eco RC_CHANNELS della scheda.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum EchoVerdict {
    /// Non si può confrontare, con il motivo.
    Unknown(String),
    Ok,
    /// Il primo canale (1-4) fuori tolleranza.
    Mismatch {
        channel: u8,
        expected: u16,
        got: u16,
    },
}

impl Default for EchoVerdict {
    fn default() -> Self {
        EchoVerdict::Unknown("—".into())
    }
}

/// Dati dell'eco: l'ultima uscita, da quanto è ferma, RC_CHANNELS 1-4 e il modello.
#[derive(Debug, Clone, PartialEq)]
pub struct EchoInputs {
    pub sent: Option<ManualControl>,
    pub stable_for: Duration,
    pub rc: Option<[u16; 4]>,
    pub rc_fresh: bool,
    pub board: Option<BoardModel>,
}

/// Un canale dell'eco è giusto: RC_CHANNELS `got` entro `ECHO_TOLERANCE_US` dal PWM
/// `expected` del modello della scheda. È la regola di `echo_verdict`, canale per canale:
/// la scheda «Levette» la usa per la pastiglia di ogni riga.
pub fn echo_channel_ok(expected: u16, got: u16) -> bool {
    expected.abs_diff(got) <= ECHO_TOLERANCE_US
}

/// I motivi per cui l'eco non si confronta, uno per uno: con questi testi parla
/// `echo_verdict`.
pub const ECHO_NO_SENT: &str = "nessun MANUAL_CONTROL inviato";
pub const ECHO_NO_RC: &str = "nessun RC_CHANNELS dalla scheda";
pub const ECHO_STALE_RC: &str = "RC_CHANNELS non recente";
pub const ECHO_NO_MODEL: &str = "modello dei canali non noto: mancano parametri RC1-4 o THR_DZ";

/// Il motivo dell'eco senza confronto con l'uscita ferma da `stable_for`.
pub fn echo_settling_reason(stable_for: Duration) -> String {
    format!(
        "uscita ferma da {} ms: ne servono {} (scelta della procedura)",
        stable_for.as_millis(),
        ECHO_STABLE.as_millis()
    )
}

/// Tutti i motivi dell'eco senza confronto, il più lungo di quelli che dipendono da un
/// tempo (l'uscita ferma da un millisecondo meno del necessario).
pub fn echo_unknown_reasons() -> [String; 5] {
    [
        ECHO_NO_SENT.into(),
        ECHO_NO_RC.into(),
        ECHO_STALE_RC.into(),
        ECHO_NO_MODEL.into(),
        echo_settling_reason(ECHO_STABLE.saturating_sub(Duration::from_millis(1))),
    ]
}

/// L'uscita `mc` è ancora «ferma» per l'eco rispetto all'àncora `anchor`, l'uscita con cui
/// l'attesa di `ECHO_STABLE` è cominciata: il PWM che il modello della scheda `board` dà a
/// ogni canale (RC1-4, `BoardModel::pwm`) entro `ECHO_STILL_US` da quello dell'àncora.
/// MANUAL_CONTROL non ha campi oltre i quattro assi, che il PWM copre tutti. Senza modello
/// solo l'uscita identica resta ferma, come fino alla 0.3.3. Il confronto è con l'àncora e
/// non con l'uscita di prima: una deriva lenta esce appena supera la tolleranza, e l'attesa
/// riparte con l'uscita nuova come àncora (`EchoWindow`).
pub fn echo_still(anchor: ManualControl, mc: ManualControl, board: Option<&BoardModel>) -> bool {
    match board {
        Some(b) => b
            .pwm(&anchor)
            .into_iter()
            .zip(b.pwm(&mc))
            .all(|(a, m)| a.abs_diff(m) <= ECHO_STILL_US),
        None => anchor == mc,
    }
}

/// L'attesa dell'eco in corso: l'uscita con cui è cominciata (l'àncora), il modello della
/// scheda con cui si misura e l'istante d'inizio. Il runtime ne tiene una finché manda
/// MANUAL_CONTROL; senza invio non ce n'è, e il primo invio dopo ne comincia una nuova.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EchoWindow {
    anchor: ManualControl,
    board: Option<BoardModel>,
    since: Instant,
}

impl EchoWindow {
    /// L'attesa dopo l'invio di `mc` a `now` con il modello `board`: la stessa se c'era, con
    /// lo stesso modello, e l'uscita resta ferma (`echo_still`); altrimenti una nuova con `mc`
    /// come àncora. Un modello cambiato fa ripartire l'attesa: l'àncora si misurava con
    /// l'altro, e RC_CHANNELS può portare ancora il PWM dei parametri di prima.
    pub fn after_send(
        w: Option<EchoWindow>,
        mc: ManualControl,
        board: Option<BoardModel>,
        now: Instant,
    ) -> EchoWindow {
        match w {
            Some(w) if w.board == board && echo_still(w.anchor, mc, board.as_ref()) => w,
            _ => EchoWindow {
                anchor: mc,
                board,
                since: now,
            },
        }
    }

    /// Da quanto l'uscita è ferma a `now` con il modello `board` di adesso: zero senza attesa
    /// o con il modello cambiato dall'inizio dell'attesa (l'eco non si confronta finché la
    /// finestra non è ripartita con il modello nuovo e durata `ECHO_STABLE`).
    pub fn stable_for(
        w: Option<&EchoWindow>,
        board: Option<&BoardModel>,
        now: Instant,
    ) -> Duration {
        match w {
            Some(w) if w.board.as_ref() == board => now.saturating_duration_since(w.since),
            _ => Duration::ZERO,
        }
    }
}

/// Confronta RC_CHANNELS 1-4 con il PWM che il modello della scheda dà all'ultima uscita,
/// entro `ECHO_TOLERANCE_US`, solo con l'uscita ferma (`echo_still`) da almeno
/// `ECHO_STABLE`.
pub fn echo_verdict(i: &EchoInputs) -> EchoVerdict {
    let Some(sent) = i.sent else {
        return EchoVerdict::Unknown(ECHO_NO_SENT.into());
    };
    let Some(rc) = i.rc else {
        return EchoVerdict::Unknown(ECHO_NO_RC.into());
    };
    if !i.rc_fresh {
        return EchoVerdict::Unknown(ECHO_STALE_RC.into());
    }
    let Some(board) = &i.board else {
        return EchoVerdict::Unknown(ECHO_NO_MODEL.into());
    };
    if i.stable_for < ECHO_STABLE {
        return EchoVerdict::Unknown(echo_settling_reason(i.stable_for));
    }
    for (channel, (expected, got)) in (1u8..).zip(board.pwm(&sent).into_iter().zip(rc)) {
        if !echo_channel_ok(expected, got) {
            return EchoVerdict::Mismatch {
                channel,
                expected,
                got,
            };
        }
    }
    EchoVerdict::Ok
}

/// Tutto quello che i controlli leggono.
pub struct PreflightInputs<'a> {
    pub heartbeat_age: Option<Duration>,
    pub target: Option<(u8, u8)>,
    pub params_fresh: bool,
    pub params: &'a dyn ParamLookup,
    pub bench: BenchState,
    pub activation: Option<Activation>,
    pub props_off: bool,
    pub health: PadHealth,
    pub life_hz: f32,
    pub twins: bool,
    pub battery: Option<PadBattery>,
    pub echo: EchoVerdict,
    pub shaped: ManualControl,
    pub mode: Option<u32>,
    pub gps_good: bool,
    pub loss_percent: f32,
    pub install: InstallState,
}

impl PreflightInputs<'_> {
    /// HEARTBEAT entro `ARMED_FRESH`: solo allora i suoi campi valgono.
    fn heartbeat_fresh(&self) -> bool {
        matches!(self.heartbeat_age, Some(a) if a <= ARMED_FRESH)
    }

    /// Il modo dell'HEARTBEAT, solo se fresco.
    fn fresh_mode(&self) -> Option<u32> {
        self.mode.filter(|_| self.heartbeat_fresh())
    }
}

fn verdict(
    id: CheckId,
    ok: bool,
    label: &'static str,
    detail: String,
    source: &'static str,
) -> CheckItem {
    CheckItem {
        id,
        state: if ok { CheckState::Ok } else { CheckState::Fail },
        label,
        detail,
        source,
    }
}

fn heartbeat(i: &PreflightInputs) -> CheckItem {
    let (ok, detail) = match (i.heartbeat_age, i.target) {
        (None, _) => (false, "Nessun HEARTBEAT dalla scheda".to_string()),
        (Some(a), _) if a > ARMED_FRESH => (
            false,
            format!(
                "Ultimo HEARTBEAT {} ms fa: massimo {} ms (scelta della procedura)",
                a.as_millis(),
                ARMED_FRESH.as_millis()
            ),
        ),
        (Some(_), None) => (false, "Sistema della scheda non noto".to_string()),
        (Some(a), Some((s, c))) => (
            true,
            format!(
                "Ultimo {} ms fa, sistema {s}, componente {c}",
                a.as_millis()
            ),
        ),
    };
    verdict(
        CheckId::Heartbeat,
        ok,
        "HEARTBEAT della scheda",
        detail,
        "HEARTBEAT",
    )
}

fn board_params(i: &PreflightInputs) -> CheckItem {
    let (ok, detail) = if !i.params_fresh {
        (false, "Parametri da rileggere".to_string())
    } else {
        let g = gate(i.params);
        let bad: Vec<String> = g.iter().filter(|g| !g.ok).map(GateItem::text).collect();
        if bad.is_empty() {
            (true, format!("Cancello superato: {} voci", g.len()))
        } else {
            (false, format!("Da sistemare: {}", bad.join("; ")))
        }
    };
    verdict(
        CheckId::BoardParams,
        ok,
        "Parametri di sicurezza",
        detail,
        "PARAM_VALUE",
    )
}

/// La voce della prova al banco in volo quando la prova con questo joypad non è valida.
pub const BENCH_NOT_DONE: &str =
    "Non fatta (o da rifare) con questo joypad: consigliata prima del primo volo";
/// La voce della prova al banco con il joypad attivato per la prova, eliche confermate
/// tolte: un'informazione, non il via al volo.
pub const BENCH_ACTIVE: &str =
    "Attivato per la prova al banco, eliche tolte: per volare serve l'attivazione per il volo";
/// La voce della prova al banco in volo senza un joypad scelto.
pub const BENCH_NO_PAD: &str = "Nessun joypad scelto: la prova si fa con il joypad del volo";

/// Al banco contano solo le eliche tolte (la prova arma la scheda) e la conferma blocca;
/// confermata, la voce è un'informazione (`Info`) che dice che l'attivazione è per la prova;
/// in volo la prova superata con questo joypad è consigliata, mai obbligatoria: se manca la
/// voce è un avviso (`Warn`) che non blocca né l'attivazione né l'armamento.
fn bench_pass(i: &PreflightInputs, activation: Option<Activation>) -> CheckItem {
    let (state, detail) = match activation {
        Some(Activation::Bench) if i.props_off => (CheckState::Info, BENCH_ACTIVE),
        Some(Activation::Bench) => (
            CheckState::Fail,
            "Al banco: conferma che le eliche sono tolte",
        ),
        _ => match i.bench {
            BenchState::Passed => (CheckState::Ok, "Superata con questo joypad"),
            BenchState::NotPassed => (CheckState::Warn, BENCH_NOT_DONE),
            BenchState::NoPad => (CheckState::Warn, BENCH_NO_PAD),
        },
    };
    CheckItem {
        id: CheckId::BenchPass,
        state,
        label: "Prova al banco",
        detail: detail.into(),
        source: "configurazione di G-Controller",
    }
}

fn pad_alive(i: &PreflightInputs) -> CheckItem {
    let hz = if i.life_hz.is_finite() && i.life_hz >= 0.0 {
        format!("{} Hz", it_num(i.life_hz.round()))
    } else {
        "—".to_string()
    };
    let (ok, state) = if i.twins {
        (
            false,
            "Due joypad con lo stesso GUID collegati: scollegane uno".to_string(),
        )
    } else {
        match i.health {
            PadHealth::Alive => (true, "Vivo".to_string()),
            PadHealth::Absent => (false, "Nessun joypad".to_string()),
            PadHealth::Disconnected => (false, "Joypad scollegato".to_string()),
            PadHealth::Stale => (
                false,
                format!(
                    "Lettura ferma da oltre {} ms (scelta della procedura)",
                    SNAPSHOT_MAX_AGE.as_millis()
                ),
            ),
            PadHealth::Silent => (
                false,
                format!(
                    "Nessun segnale di vita da oltre {} ms (scelta della procedura)",
                    LIFE_SILENCE.as_millis()
                ),
            ),
        }
    };
    verdict(
        CheckId::PadAlive,
        ok,
        "Joypad vivo",
        format!("{state}; segnale di vita a {hz}"),
        "SDL3, orologio di G-Controller",
    )
}

fn pad_battery(i: &PreflightInputs) -> CheckItem {
    let (ok, detail) = match i.battery {
        None => (false, "Nessun joypad".to_string()),
        Some(PadBattery::NoBattery) => (true, "Via cavo, senza batteria".to_string()),
        Some(PadBattery::Unknown) => (false, "Livello non noto".to_string()),
        Some(PadBattery::Percent { pct, charging }) => {
            let ok = pct >= BATTERY_ARM_MIN;
            let mut d = format!("{pct} %");
            if charging {
                d.push_str(", in carica");
            }
            if !ok {
                d.push_str(&format!(
                    ": per armare serve almeno il {BATTERY_ARM_MIN} % (scelta della procedura)"
                ));
            }
            (ok, d)
        }
    };
    verdict(
        CheckId::PadBattery,
        ok,
        "Batteria del joypad",
        detail,
        "SDL_GetGamepadPowerInfo",
    )
}

fn echo(i: &PreflightInputs) -> CheckItem {
    let (ok, detail) = match &i.echo {
        EchoVerdict::Ok => (
            true,
            format!(
                "RC_CHANNELS 1-4 come l'uscita, entro ± {ECHO_TOLERANCE_US} µs \
                 (scelta della procedura)"
            ),
        ),
        EchoVerdict::Unknown(why) => (false, format!("Non verificata: {why}")),
        EchoVerdict::Mismatch {
            channel,
            expected,
            got,
        } => (
            false,
            format!(
                "Canale {channel} atteso {expected} µs, letto {got} µs: oltre ± \
                 {ECHO_TOLERANCE_US} µs (scelta della procedura)"
            ),
        ),
    };
    verdict(CheckId::Echo, ok, "Eco della scheda", detail, "RC_CHANNELS")
}

/// «x 0, y 0, z 500, r 0».
fn axes_text(m: ManualControl) -> String {
    let n = |v: i16| it_int(i64::from(v));
    format!(
        "x {}, y {}, z {}, r {}",
        n(m.x()),
        n(m.y()),
        n(m.z()),
        n(m.r())
    )
}

fn neutral(i: &PreflightInputs) -> CheckItem {
    let out = axes_text(i.shaped);
    let ok = i.shaped == ManualControl::NEUTRAL;
    let detail = if ok {
        format!("Uscita neutra: {out}")
    } else {
        format!("Uscita {out}: serve {}", axes_text(ManualControl::NEUTRAL))
    };
    verdict(
        CheckId::Neutral,
        ok,
        "Uscita neutra",
        detail,
        "catena di sagomatura",
    )
}

fn mode(i: &PreflightInputs) -> CheckItem {
    let (ok, detail) = match i.fresh_mode() {
        None => (
            false,
            "Modo non noto: HEARTBEAT assente o vecchio".to_string(),
        ),
        Some(m) => {
            let name = copter_mode_name(m)
                .map(str::to_string)
                .unwrap_or_else(|| format!("Modo {m}"));
            if PILOT_MODES.contains(&m) {
                (true, name)
            } else {
                (false, format!("{name}: serve {}", pilot_modes_text()))
            }
        }
    };
    verdict(
        CheckId::Mode,
        ok,
        "Modo di volo",
        detail,
        "custom_mode dell'HEARTBEAT",
    )
}

/// «AltHold, Loiter o PosHold», da `PILOT_MODES`.
fn pilot_modes_text() -> String {
    let names: Vec<String> = PILOT_MODES
        .iter()
        .map(|&m| {
            copter_mode_name(m)
                .map(str::to_string)
                .unwrap_or_else(|| format!("modo {m}"))
        })
        .collect();
    match names.split_last() {
        Some((last, rest)) if !rest.is_empty() => format!("{} o {last}", rest.join(", ")),
        Some((last, _)) => last.clone(),
        None => String::new(),
    }
}

fn loss(i: &PreflightInputs) -> CheckItem {
    CheckItem {
        id: CheckId::LossPolicy,
        state: CheckState::Info,
        label: "Politica in caso di perdita",
        detail: loss_policy(i.gps_good, i.fresh_mode()),
        source: "GPS_RAW_INT, HOME_POSITION",
    }
}

fn link(i: &PreflightInputs) -> CheckItem {
    let l = i.loss_percent;
    let (ok, detail) = if !i.heartbeat_fresh() {
        (
            false,
            format!(
                "Nessun HEARTBEAT negli ultimi {} ms (scelta della procedura): perdite non misurabili",
                ARMED_FRESH.as_millis()
            ),
        )
    } else if !(l.is_finite() && l >= 0.0) {
        (false, "Perdite non note".to_string())
    } else {
        // Si decide sul valore che si mostra, arrotondato a un decimale.
        let rounded = (l * 10.0).round() / 10.0;
        let shown = it_num(rounded);
        let limit = it_num(LINK_LOSS_WARN);
        if rounded < LINK_LOSS_WARN {
            (
                true,
                format!("Perdite {shown} %: sotto il {limit} % (scelta della procedura)"),
            )
        } else {
            (
                false,
                format!("Perdite {shown} %: dal {limit} % in su (scelta della procedura)"),
            )
        }
    };
    CheckItem {
        id: CheckId::Link,
        state: if ok { CheckState::Ok } else { CheckState::Warn },
        label: "Collegamento",
        detail,
        source: "MAVLink",
    }
}

fn install(i: &PreflightInputs) -> CheckItem {
    let (ok, detail) = match i.install {
        InstallState::Sim => (
            true,
            "SDL3 e Wi-Fi del Pi: non si controlla con --sim".to_string(),
        ),
        InstallState::Real {
            sdl_ok,
            pi_wifi_confirmed,
        } => {
            let mut missing = Vec::new();
            if !sdl_ok {
                missing.push("SDL3 non della versione attesa");
            }
            if !pi_wifi_confirmed {
                missing.push("Risparmio energetico del Wi-Fi del Pi da confermare spento");
            }
            if missing.is_empty() {
                (
                    true,
                    "SDL3 della versione attesa, Wi-Fi del Pi confermato".to_string(),
                )
            } else {
                (false, missing.join("; "))
            }
        }
    };
    verdict(CheckId::Install, ok, "Installazione", detail, "Pi, MSI")
}

fn items(i: &PreflightInputs, activation: Option<Activation>) -> Vec<CheckItem> {
    vec![
        heartbeat(i),
        board_params(i),
        bench_pass(i, activation),
        pad_alive(i),
        pad_battery(i),
        echo(i),
        neutral(i),
        mode(i),
        loss(i),
        link(i),
        install(i),
    ]
}

fn blocker(c: &CheckItem) -> String {
    format!("{}: {}", c.label, c.detail)
}

/// Le 11 voci dei controlli prima del volo, nell'ordine della spec.
pub fn preflight(i: &PreflightInputs) -> Vec<CheckItem> {
    items(i, i.activation)
}

/// Le voci 1-4 `Fail` con l'attivazione `kind`, anche prima di attivare: «label: detail».
/// Un avviso (`Warn`, `Info`) non blocca mai.
pub fn activation_blockers(i: &PreflightInputs, kind: Activation) -> Vec<String> {
    items(i, Some(kind))
        .iter()
        .filter(|c| ACTIVATION_CHECKS.contains(&c.id) && c.state == CheckState::Fail)
        .map(blocker)
        .collect()
}

/// Le voci 1-8 e 11 `Fail`: «label: detail». Un avviso non blocca mai.
pub fn arm_blockers(items: &[CheckItem]) -> Vec<String> {
    items
        .iter()
        .filter(|c| ARM_CHECKS.contains(&c.id) && c.state == CheckState::Fail)
        .map(blocker)
        .collect()
}

/// Cosa fa G-Controller se il joypad si perde: con il GPS buono Loiter e poi RTL,
/// altrimenti il modo attuale e poi Land.
pub fn loss_policy(gps_good: bool, mode: Option<u32>) -> String {
    if gps_good {
        return "Loiter, poi RTL".into();
    }
    match mode.and_then(copter_mode_name) {
        Some(name) => format!("{name}, poi Land"),
        None => "il modo attuale, poi Land".into(),
    }
}

#[cfg(test)]
mod tests {
    use std::collections::HashMap;

    use super::super::board::{Ch, Channel};
    use super::*;
    use crate::params::file::parse_param_file;

    const ID_DEL_CANCELLO: [&str; 17] = [
        "FS_THR_ENABLE",
        "FS_GCS_ENABLE",
        "FS_OPTIONS",
        "FS_GCS_TIMEOUT",
        "RC_OVERRIDE_TIME",
        "RC_OPTIONS",
        "FLTMODE_CH",
        "MAV_GCS_SYSID",
        "PILOT_THR_BHV",
        "RCMAP",
        "RC1",
        "RC2",
        "RC3",
        "RC4",
        "RCn_OPTION",
        "ARMING_SKIPCHK",
        "ARMING_RUDDER",
    ];

    fn ms(n: u64) -> Duration {
        Duration::from_millis(n)
    }

    /// Parametri letti dalla scheda il 18/11/2026.
    fn board_params() -> HashMap<String, f32> {
        parse_param_file(include_str!("../../data/params_2026-11-18.txt"))
            .expect("file dei parametri leggibile")
            .into_iter()
            .collect()
    }

    /// I parametri della scheda con i valori proposti.
    fn proposed() -> HashMap<String, f32> {
        with(&[])
    }

    fn with(changes: &[(&str, f32)]) -> HashMap<String, f32> {
        let mut p = board_params();
        for (n, v) in [
            ("FS_GCS_ENABLE", 1.0),
            ("FS_OPTIONS", 8.0),
            ("RC_OPTIONS", 33.0),
            ("FLTMODE_CH", 0.0),
            ("PILOT_THR_BHV", 1.0),
            ("ARMING_RUDDER", 0.0),
        ] {
            p.insert(n.into(), v);
        }
        for (n, v) in changes {
            p.insert((*n).into(), *v);
        }
        p
    }

    fn failing(p: &dyn ParamLookup) -> Vec<&'static str> {
        gate(p)
            .into_iter()
            .filter(|g| !g.ok)
            .map(|g| g.id)
            .collect()
    }

    fn item(p: &dyn ParamLookup, id: &str) -> GateItem {
        gate(p)
            .into_iter()
            .find(|g| g.id == id)
            .unwrap_or_else(|| panic!("voce {id} assente"))
    }

    /// Ogni parametro che il cancello legge, con la voce a cui appartiene.
    fn gate_params() -> Vec<(String, &'static str)> {
        let mut v: Vec<(String, &'static str)> = [
            "FS_THR_ENABLE",
            "FS_GCS_ENABLE",
            "FS_OPTIONS",
            "FS_GCS_TIMEOUT",
            "RC_OVERRIDE_TIME",
            "RC_OPTIONS",
            "FLTMODE_CH",
            "MAV_GCS_SYSID",
            "PILOT_THR_BHV",
            "ARMING_SKIPCHK",
            "ARMING_RUDDER",
        ]
        .into_iter()
        .map(|n| (n.to_string(), n))
        .collect();
        v.push(("RC_FS_TIMEOUT".into(), "FS_GCS_TIMEOUT"));
        for f in ["ROLL", "PITCH", "THROTTLE", "YAW"] {
            v.push((format!("RCMAP_{f}"), "RCMAP"));
        }
        for (n, id) in [(1, "RC1"), (2, "RC2"), (3, "RC3"), (4, "RC4")] {
            for f in ["MIN", "MAX", "TRIM", "DZ", "REVERSED"] {
                v.push((format!("RC{n}_{f}"), id));
            }
        }
        v.push(("THR_DZ".into(), "RC3"));
        v.push(("FS_THR_VALUE".into(), "RC3"));
        for n in 1..=16 {
            v.push((format!("RC{n}_OPTION"), "RCn_OPTION"));
        }
        v
    }

    #[test]
    fn gate_ids_in_order() {
        let ids: Vec<_> = gate(&proposed()).into_iter().map(|g| g.id).collect();
        assert_eq!(ids, ID_DEL_CANCELLO);
    }

    #[test]
    fn gate_on_board_params_fails_exactly_these() {
        assert_eq!(
            failing(&board_params()),
            [
                "FS_GCS_ENABLE",
                "FS_OPTIONS",
                "RC_OPTIONS",
                "FLTMODE_CH",
                "PILOT_THR_BHV",
                "ARMING_RUDDER"
            ]
        );
    }

    #[test]
    fn gate_passes_with_the_proposed_values() {
        let g = gate(&proposed());
        assert_eq!(g.len(), ID_DEL_CANCELLO.len());
        assert!(g.iter().all(|i| i.ok), "{g:?}");
    }

    #[test]
    fn gate_text_reads_value_and_requirement() {
        assert_eq!(
            item(&board_params(), "FS_GCS_ENABLE").text(),
            "FS_GCS_ENABLE 0 (serve 1, RTL)"
        );
        let g = item(&with(&[("RC2_TRIM", 1510.0)]), "RC2");
        assert!(
            g.text().starts_with("RC2: RC2_TRIM 1510 (serve "),
            "{}",
            g.text()
        );
    }

    #[test]
    fn a_32_bit_gcs_sysid_is_shown_as_its_number() {
        // Master (4.8.0-dev): MAV_GCS_SYSID è a 32 bit; oltre 2³¹ si legge il numero.
        for (v, shown) in [(3.0e9, "3000000000"), (4_294_967_295.0, "4294967296")] {
            let p = with(&[("MAV_GCS_SYSID", v)]);
            assert_eq!(failing(&p), ["MAV_GCS_SYSID"]);
            assert_eq!(
                item(&p, "MAV_GCS_SYSID").text(),
                format!("MAV_GCS_SYSID {shown} (serve 255)")
            );
        }
        // Oltre i 32 bit non è un valore della scheda.
        let p = with(&[("MAV_GCS_SYSID", 1.0e10)]);
        assert!(item(&p, "MAV_GCS_SYSID").text().contains("non valido"));
        // Sotto −2³¹ non è un intero a 32 bit.
        let p = with(&[("MAV_GCS_SYSID", -4.0e9)]);
        assert!(item(&p, "MAV_GCS_SYSID").text().contains("non valido"));
    }

    #[test]
    fn bit_rules_refuse_values_beyond_2_pow_24() {
        // Oltre 2²⁴ il `f32` di PARAM_VALUE perde i bit bassi: 268435472 (bit 28 e bit 4)
        // arriva come 268435456, bit 4 spento. Una regola sui bit non è verificabile.
        for id in ["FS_OPTIONS", "RC_OPTIONS", "PILOT_THR_BHV"] {
            for v in [268_435_456.0, 2_147_483_648.0, -268_435_456.0] {
                let p = with(&[(id, v)]);
                assert_eq!(failing(&p), [id], "{id} {v}");
                let t = item(&p, id).text();
                assert!(
                    t.contains("non valido") && t.contains("non verificato"),
                    "{t}"
                );
            }
        }
        assert_eq!(
            item(&with(&[("FS_OPTIONS", 268_435_456.0)]), "FS_OPTIONS").text(),
            "FS_OPTIONS 268435456 non valido: oltre 16777216 la scheda lo manda arrotondato, \
             non verificato (serve bit 4 spento)"
        );
        // 2²⁴ è ancora esatto e segue la regola; 2²⁴ + 16 (bit 4) no.
        assert!(failing(&with(&[("FS_OPTIONS", 16_777_216.0)])).is_empty());
        assert_eq!(
            failing(&with(&[("FS_OPTIONS", 16_777_232.0)])),
            ["FS_OPTIONS"]
        );
        // Le regole di uguaglianza restano chiuse anche oltre: il numero arrivato non è mai
        // quello voluto.
        assert_eq!(
            failing(&with(&[("ARMING_SKIPCHK", 268_435_456.0)])),
            ["ARMING_SKIPCHK"]
        );
    }

    #[test]
    fn gate_rule_edges() {
        let casi: [(&[(&str, f32)], &str); 10] = [
            (
                &[("FS_GCS_TIMEOUT", 0.5), ("RC_FS_TIMEOUT", 1.0)],
                "FS_GCS_TIMEOUT",
            ),
            (&[("RC_OVERRIDE_TIME", 0.0)], "RC_OVERRIDE_TIME"),
            (&[("RC_OPTIONS", 35.0)], "RC_OPTIONS"),
            (&[("RC_OPTIONS", 97.0)], "RC_OPTIONS"),
            (&[("RC2_TRIM", 1510.0)], "RC2"),
            (&[("RC1_REVERSED", 1.0)], "RC1"),
            (&[("RC7_OPTION", 46.0)], "RCn_OPTION"),
            (&[("RCMAP_YAW", 1.0)], "RCMAP"),
            (&[("FS_THR_ENABLE", 2.0)], "FS_THR_ENABLE"),
            (&[("ARMING_SKIPCHK", 1.0)], "ARMING_SKIPCHK"),
        ];
        for (changes, id) in casi {
            assert_eq!(failing(&with(changes)), [id], "{changes:?}");
        }
        let mut p = proposed();
        p.remove("MAV_GCS_SYSID");
        assert_eq!(failing(&p), ["MAV_GCS_SYSID"]);
        let t = item(&p, "MAV_GCS_SYSID").text();
        assert_eq!(
            t,
            "MAV_GCS_SYSID senza valore (non letto, in dubbio o assente sulla scheda)"
        );
        assert!(failing(&with(&[("PILOT_THR_BHV", 5.0)])).is_empty());
    }

    #[test]
    fn gate_more_edges() {
        let casi: [(&[(&str, f32)], &str); 12] = [
            // Proposti diversi da quelli della scheda, che passano lo stesso.
            (&[("FS_GCS_TIMEOUT", 1.0), ("RC_FS_TIMEOUT", 1.0)], ""),
            (&[("RC1_MIN", 1300.0), ("RC1_MAX", 1700.0)], ""),
            (&[("RC_OPTIONS", 1.0)], ""),
            // RC_OVERRIDE_TIME −1 tiene gli override per sempre.
            (&[("RC_OVERRIDE_TIME", -1.0)], "RC_OVERRIDE_TIME"),
            // Un failsafe radio senza tempo (scelta della procedura).
            (
                &[("FS_GCS_TIMEOUT", 0.0), ("RC_FS_TIMEOUT", 0.0)],
                "FS_GCS_TIMEOUT",
            ),
            (&[("RC1_MIN", 1301.0), ("RC1_TRIM", 1600.0)], "RC1"),
            (&[("RC4_MAX", 1699.0), ("RC4_TRIM", 1399.0)], "RC4"),
            (&[("RC2_OPTION", 31.0)], "RCn_OPTION"),
            (&[("RC16_OPTION", 46.0)], "RCn_OPTION"),
            (&[("FS_OPTIONS", 24.0)], "FS_OPTIONS"),
            (&[("RC_OPTIONS", 32.0)], "RC_OPTIONS"),
            (&[("RCMAP_ROLL", 2.0), ("RCMAP_PITCH", 1.0)], "RCMAP"),
        ];
        for (changes, id) in casi {
            let atteso: Vec<&str> = if id.is_empty() { vec![] } else { vec![id] };
            assert_eq!(failing(&with(changes)), atteso, "{changes:?}");
        }
    }

    #[test]
    fn rc_options_bit_14_blocks_activation() {
        // Bit 14 (master 4.8.0-dev): una levetta della radio mossa fa scartare il joypad.
        let p = with(&[("RC_OPTIONS", 33.0 + 16384.0)]);
        assert_eq!(failing(&p), ["RC_OPTIONS"]);
        assert_eq!(
            item(&p, "RC_OPTIONS").text(),
            "RC_OPTIONS 16417: il bit 14 («Clear MAVLink overrides on any stick input») è \
             acceso: senza ricevente la scheda può scartare il joypad già al primo \
             MANUAL_CONTROL, con una radio appena se ne muove una levetta; spegnilo, \
             togliendo 16384 dal valore (serve bit 0 acceso, bit 1, 6 e 14 spenti)"
        );
        let blockers = activation_blockers(&base(&p), Activation::Flight);
        assert!(
            blockers
                .iter()
                .any(|b| b.contains("RC_OPTIONS 16417: il bit 14")),
            "{blockers:?}"
        );
        // I bit vicini non contano: 13 e 15 accesi passano.
        assert!(failing(&with(&[("RC_OPTIONS", 33.0 + 8192.0 + 32768.0)])).is_empty());
        // Non letto: il bit 14 non è verificato, e blocca.
        let mut p = proposed();
        p.remove("RC_OPTIONS");
        assert_eq!(failing(&p), ["RC_OPTIONS"]);
        assert_eq!(
            item(&p, "RC_OPTIONS").text(),
            "RC_OPTIONS: parametro senza valore (non letto, in dubbio o assente sulla scheda), non verificato"
        );
        assert!(!activation_blockers(&base(&p), Activation::Flight).is_empty());
    }

    #[test]
    fn arming_rudder_must_be_zero() {
        // `rudder_arm_disarm_check` legge l'ingresso RC, cioè gli override del joypad.
        assert!(failing(&with(&[("ARMING_RUDDER", 0.0)])).is_empty());
        for (v, text) in [
            (
                1.0,
                "ARMING_RUDDER 1: la levetta dell'imbardata tenuta a destra 3 s arma la \
                 scheda, anche dal joypad; mettilo a 0",
            ),
            (
                2.0,
                "ARMING_RUDDER 2: la levetta dell'imbardata tenuta a destra 3 s arma la \
                 scheda e, con il gas a zero, a sinistra la disarma, a terra e anche in volo \
                 in Stabilize, Acro, SystemId e Turtle, anche dal joypad; mettilo a 0",
            ),
            // Ogni valore ≠ 0 arma come 1 (`AP_Arming::arm` rifiuta solo 0).
            (
                3.0,
                "ARMING_RUDDER 3: la levetta dell'imbardata tenuta a destra 3 s arma la \
                 scheda, anche dal joypad; mettilo a 0",
            ),
            (
                -1.0,
                "ARMING_RUDDER −1: la levetta dell'imbardata tenuta a destra 3 s arma la \
                 scheda, anche dal joypad; mettilo a 0",
            ),
        ] {
            let p = with(&[("ARMING_RUDDER", v)]);
            assert_eq!(failing(&p), ["ARMING_RUDDER"], "{v}");
            assert_eq!(
                item(&p, "ARMING_RUDDER").text(),
                format!(
                    "{text} (serve 0, l'armamento e il disarmo solo dai comandi di \
                     G-Controller)"
                )
            );
            let blockers = activation_blockers(&base(&p), Activation::Flight);
            assert!(
                blockers.iter().any(|b| b.contains("ARMING_RUDDER")),
                "{blockers:?}"
            );
        }
        let mut p = proposed();
        p.remove("ARMING_RUDDER");
        assert_eq!(
            item(&p, "ARMING_RUDDER").text(),
            "ARMING_RUDDER: parametro senza valore (non letto, in dubbio o assente sulla scheda), non verificato"
        );
        let t = item(&with(&[("ARMING_RUDDER", 0.5)]), "ARMING_RUDDER").text();
        assert!(
            t.starts_with("ARMING_RUDDER 0,5 non valido: non verificato"),
            "{t}"
        );
    }

    #[test]
    fn fs_thr_value_rule_keeps_full_descent_out_of_the_failsafe() {
        // Master (4.8.0-dev): failsafe con il gas uguale o sotto FS_THR_VALUE. z 0 dà
        // RC3_MIN: il cancello vuole FS_THR_VALUE < RC3_MIN − 10, quindi RC3_MIN supera
        // la soglia di almeno 11 µs e la discesa piena non la tocca mai.
        let base = proposed();
        let ok = |min: f32, fs: f32| {
            let mut p = base.clone();
            for (n, v) in [
                ("RC3_MIN", min),
                ("RC3_TRIM", ((min + 1900.0) / 2.0).floor()),
                ("FS_THR_VALUE", fs),
            ] {
                p.insert(n.into(), v);
            }
            failing(&p).is_empty()
        };
        // RC3_MIN 1100: 1089 passa (1100 > 1089 + 10), 1090 no (la scheda lo rifiuta).
        assert!(ok(1100.0, 1089.0));
        assert!(!ok(1100.0, 1090.0));
        // Al confine z 0 non è mai uguale alla soglia.
        assert!(ok(986.0, 975.0) && !ok(985.0, 975.0));
        // La scheda vuole anche FS_THR_VALUE ≥ 910.
        assert!(ok(1100.0, 910.0));
        assert!(!ok(1100.0, 909.0));
        let t = item(&with(&[("FS_THR_VALUE", 909.0)]), "RC3").text();
        assert!(t.contains("FS_THR_VALUE 909"), "{t}");
        assert!(t.contains("FS_THR_VALUE ≥ 910 e < MIN − 10"), "{t}");
        // Ogni valore che il cancello accetta lascia z 0 sopra la soglia.
        for min in [800, 920, 921, 986, 1100, 1300] {
            for fs in (900..min).step_by(3).chain(min - 12..min) {
                let accepted = fs >= 910 && fs < min - 10;
                assert_eq!(ok(min as f32, fs as f32), accepted, "{min} {fs}");
                if accepted {
                    assert!(min > fs, "z 0 dà {min}, soglia {fs}");
                }
            }
        }
    }

    #[test]
    fn gate_fails_each_missing_parameter() {
        for (name, id) in gate_params() {
            let mut p = proposed();
            assert!(p.remove(&name).is_some(), "{name} non è nel file");
            assert_eq!(failing(&p), [id], "{name}");
            let t = item(&p, id).text();
            assert!(t.contains(&name), "{name}: {t}");
            // Il testo è neutro: vero se il parametro non è letto, è in dubbio o è
            // assente. Le regole che solo quel parametro verifica dicono anche che non
            // sono verificate.
            let tail = if ["RC_OPTIONS", "ARMING_RUDDER"].contains(&id) {
                NOT_VERIFIED
            } else {
                NOT_READ
            };
            assert!(t.ends_with(tail), "{name}: {t}");
        }
    }

    #[test]
    fn gate_fails_each_nan_or_odd_parameter() {
        for (name, id) in gate_params() {
            for v in [f32::NAN, f32::INFINITY, 0.5] {
                // 0,5 va bene solo per i tempi in secondi, parametri float.
                let seconds = ["FS_GCS_TIMEOUT", "RC_FS_TIMEOUT", "RC_OVERRIDE_TIME"];
                if v == 0.5 && seconds.contains(&name.as_str()) {
                    continue;
                }
                let p = with(&[(&name, v)]);
                assert_eq!(failing(&p), [id], "{name} {v}");
                assert!(item(&p, id).text().contains(&name), "{name} {v}");
            }
        }
    }

    #[test]
    fn gate_refuses_negative_dead_zones() {
        for n in 1..=4 {
            let name = format!("RC{n}_DZ");
            let id = ID_DEL_CANCELLO[9 + n];
            let p = with(&[(&name, -1.0)]);
            assert_eq!(failing(&p), [id], "{name}");
            assert!(item(&p, id).read.contains(&format!("{name} −1")), "{name}");
        }
    }

    #[test]
    fn gate_blocks_dead_directions() {
        // Zona morta che arriva a MIN: il canale non risponde più a nessun comando.
        for n in [1, 2, 4] {
            let name = format!("RC{n}_DZ");
            let id = ID_DEL_CANCELLO[9 + n];
            let p = with(&[(&name, 400.0)]);
            assert_eq!(failing(&p), [id], "{name}");
            let r = item(&p, id).read;
            assert!(r.starts_with(&format!("{name} 400:")), "{r}");
            assert!(r.contains(&format!("RC{n}_MIN")), "{r}");
            assert!(r.contains(&format!("RC{n}_MAX")), "{r}");
        }
        // Con 399 la corsa resta viva.
        assert!(failing(&with(&[("RC1_DZ", 399.0)])).is_empty());
        // Salita: metà 200, banda −200..600, z 0 dà 0 e non scende.
        let p = with(&[("RC3_DZ", 300.0), ("THR_DZ", 400.0)]);
        assert_eq!(failing(&p), ["RC3"]);
        let r = item(&p, "RC3").read;
        assert!(r.starts_with("RC3_DZ 300 e THR_DZ 400:"), "{r}");
        assert!(r.contains("RC3_MIN") && !r.contains("RC3_MAX"), "{r}");
        // THR_DZ 400 da solo lascia salire e scendere.
        assert!(failing(&with(&[("THR_DZ", 400.0)])).is_empty());
    }

    #[test]
    fn dead_directions_include_rest() {
        // DZ −5: il centro dà già un'uscita.
        let c = Channel {
            min: 1100,
            max: 1900,
            trim: 1500,
            dz: -5,
        };
        assert_eq!(dead_directions(c, Ch::Yaw, 0), [Dead::Rest]);
        assert_eq!(dead_directions(c, Ch::Pitch, 0), [Dead::Rest]);
        let c = Channel { dz: 20, ..c };
        for ch in [Ch::Roll, Ch::Pitch, Ch::Throttle, Ch::Yaw] {
            assert!(dead_directions(c, ch, 100).is_empty(), "{ch:?}");
        }
        // DZ 400: trim_low a MIN e trim_high a MAX, nessun verso vivo.
        let c = Channel { dz: 400, ..c };
        assert_eq!(dead_directions(c, Ch::Roll, 0), [Dead::Min, Dead::Max]);
    }

    fn base(params: &dyn ParamLookup) -> PreflightInputs<'_> {
        PreflightInputs {
            heartbeat_age: Some(ms(300)),
            target: Some((1, 1)),
            params_fresh: true,
            params,
            bench: BenchState::Passed,
            activation: None,
            props_off: false,
            health: PadHealth::Alive,
            life_hz: 100.0,
            twins: false,
            battery: Some(PadBattery::Percent {
                pct: 80,
                charging: false,
            }),
            echo: EchoVerdict::Ok,
            shaped: ManualControl::NEUTRAL,
            mode: Some(2),
            gps_good: true,
            loss_percent: 0.0,
            install: InstallState::Real {
                sdl_ok: true,
                pi_wifi_confirmed: true,
            },
        }
    }

    fn state(i: &PreflightInputs, id: CheckId) -> CheckState {
        check(i, id).state
    }

    fn check(i: &PreflightInputs, id: CheckId) -> CheckItem {
        preflight(i)
            .into_iter()
            .find(|c| c.id == id)
            .unwrap_or_else(|| panic!("voce {id:?} assente"))
    }

    #[test]
    fn all_good_has_eleven_items_in_order() {
        let p = proposed();
        let i = base(&p);
        let items = preflight(&i);
        let ids: Vec<_> = items.iter().map(|c| c.id).collect();
        use CheckId::*;
        assert_eq!(
            ids,
            [
                Heartbeat,
                BoardParams,
                BenchPass,
                PadAlive,
                PadBattery,
                Echo,
                Neutral,
                Mode,
                LossPolicy,
                Link,
                Install
            ]
        );
        for c in &items {
            let atteso = if c.id == LossPolicy {
                CheckState::Info
            } else {
                CheckState::Ok
            };
            assert_eq!(c.state, atteso, "{c:?}");
            assert!(!c.label.is_empty() && !c.source.is_empty() && !c.detail.is_empty());
        }
        assert!(arm_blockers(&items).is_empty());
        assert!(activation_blockers(&i, Activation::Flight).is_empty());
    }

    #[test]
    fn heartbeat_needs_fresh_age_and_target() {
        let p = proposed();
        let mut i = base(&p);
        i.heartbeat_age = Some(ms(1500));
        assert_eq!(state(&i, CheckId::Heartbeat), CheckState::Ok);
        i.heartbeat_age = Some(ms(1501));
        assert_eq!(state(&i, CheckId::Heartbeat), CheckState::Fail);
        i.heartbeat_age = None;
        assert_eq!(state(&i, CheckId::Heartbeat), CheckState::Fail);
        let mut i = base(&p);
        i.target = None;
        assert_eq!(state(&i, CheckId::Heartbeat), CheckState::Fail);
    }

    #[test]
    fn stale_params_fail_check_2() {
        let p = proposed();
        let mut i = base(&p);
        i.params_fresh = false;
        let c = check(&i, CheckId::BoardParams);
        assert_eq!(c.state, CheckState::Fail);
        assert_eq!(c.detail, "Parametri da rileggere");
        assert!(activation_blockers(&i, Activation::Flight)
            .iter()
            .any(|b| b.ends_with("Parametri da rileggere")));
    }

    #[test]
    fn gate_failure_fails_check_2_with_the_texts() {
        let p = board_params();
        let c = check(&base(&p), CheckId::BoardParams);
        assert_eq!(c.state, CheckState::Fail);
        assert!(
            c.detail.contains("FS_GCS_ENABLE 0 (serve 1, RTL)"),
            "{}",
            c.detail
        );
        assert!(c.detail.contains("; "), "{}", c.detail);
    }

    #[test]
    fn bench_pass_follows_the_activation() {
        let p = proposed();
        let mut i = base(&p);
        // In volo la prova è consigliata, mai obbligatoria: non fatta è un avviso, detto a
        // parole, che non blocca né l'attivazione né l'armamento.
        for (bench, atteso, testo) in [
            (
                BenchState::Passed,
                CheckState::Ok,
                "Superata con questo joypad",
            ),
            (BenchState::NotPassed, CheckState::Warn, BENCH_NOT_DONE),
            (BenchState::NoPad, CheckState::Warn, BENCH_NO_PAD),
        ] {
            i.bench = bench;
            for a in [None, Some(Activation::Flight)] {
                i.activation = a;
                let c = check(&i, CheckId::BenchPass);
                assert_eq!(
                    (c.state, c.detail.as_str()),
                    (atteso, testo),
                    "{bench:?} {a:?}"
                );
                assert!(arm_blockers(&preflight(&i)).is_empty(), "{bench:?} {a:?}");
            }
            assert!(
                activation_blockers(&i, Activation::Flight).is_empty(),
                "{bench:?}"
            );
        }
        // Al banco contano solo le eliche tolte, anche con la prova già superata: lì la
        // scheda si arma e la conferma blocca attivazione e armamento. Confermate, la voce è
        // un'informazione che dice l'attivazione per la prova, mai un «Ok» da via al volo.
        i.activation = Some(Activation::Bench);
        for bench in [BenchState::Passed, BenchState::NotPassed] {
            i.bench = bench;
            i.props_off = false;
            assert_eq!(state(&i, CheckId::BenchPass), CheckState::Fail);
            assert!(!arm_blockers(&preflight(&i)).is_empty());
            assert!(!activation_blockers(&i, Activation::Bench).is_empty());
            i.props_off = true;
            let c = check(&i, CheckId::BenchPass);
            assert_eq!(
                (c.state, c.detail.as_str()),
                (CheckState::Info, BENCH_ACTIVE)
            );
            assert!(arm_blockers(&preflight(&i)).is_empty());
            assert!(activation_blockers(&i, Activation::Bench).is_empty());
        }
    }

    /// Un avviso (Warn o Info) non blocca mai: bloccano solo le voci Fail delle liste.
    #[test]
    fn only_failures_block() {
        let p = proposed();
        let mut i = base(&p);
        i.loss_percent = 50.0;
        assert_eq!(state(&i, CheckId::Link), CheckState::Warn);
        assert!(arm_blockers(&preflight(&i)).is_empty());
        assert!(activation_blockers(&i, Activation::Flight).is_empty());
    }

    #[test]
    fn two_pads_with_the_same_guid_block_activation() {
        let p = proposed();
        let mut i = base(&p);
        i.twins = true;
        assert_eq!(state(&i, CheckId::PadAlive), CheckState::Fail);
        assert!(!activation_blockers(&i, Activation::Flight).is_empty());
        assert!(!activation_blockers(&i, Activation::Bench).is_empty());
        assert!(!arm_blockers(&preflight(&i)).is_empty());
    }

    #[test]
    fn pad_alive_needs_alive_and_reports_hz() {
        let p = proposed();
        let mut i = base(&p);
        i.life_hz = 98.0;
        let c = check(&i, CheckId::PadAlive);
        assert_eq!(c.state, CheckState::Ok);
        assert!(c.detail.contains("98 Hz"), "{}", c.detail);
        for h in [
            PadHealth::Absent,
            PadHealth::Disconnected,
            PadHealth::Stale,
            PadHealth::Silent,
        ] {
            i.health = h;
            assert_eq!(state(&i, CheckId::PadAlive), CheckState::Fail, "{h:?}");
        }
    }

    #[test]
    fn battery_rules() {
        let p = proposed();
        let mut i = base(&p);
        let pct = |pct| {
            Some(PadBattery::Percent {
                pct,
                charging: false,
            })
        };
        for (b, atteso) in [
            (Some(PadBattery::NoBattery), CheckState::Ok),
            (pct(20), CheckState::Ok),
            (pct(19), CheckState::Fail),
            (Some(PadBattery::Unknown), CheckState::Fail),
            (None, CheckState::Fail),
        ] {
            i.battery = b;
            assert_eq!(state(&i, CheckId::PadBattery), atteso, "{b:?}");
        }
    }

    fn board() -> BoardModel {
        BoardModel::from_params(&board_params()).expect("modello completo")
    }

    fn echo(stable: u64, rc: [u16; 4], fresh: bool) -> EchoVerdict {
        echo_verdict(&EchoInputs {
            sent: Some(ManualControl::NEUTRAL),
            stable_for: ms(stable),
            rc: Some(rc),
            rc_fresh: fresh,
            board: Some(board()),
        })
    }

    #[test]
    fn echo_channel_ok_is_the_tolerance() {
        assert!(echo_channel_ok(1500, 1500));
        assert!(echo_channel_ok(1500, 1500 + ECHO_TOLERANCE_US));
        assert!(echo_channel_ok(1500, 1500 - ECHO_TOLERANCE_US));
        assert!(!echo_channel_ok(1500, 1500 + ECHO_TOLERANCE_US + 1));
        assert!(!echo_channel_ok(1500, 1500 - ECHO_TOLERANCE_US - 1));
    }

    #[test]
    fn echo_needs_stable_output_and_fresh_rc() {
        assert_eq!(echo(600, [1500, 1501, 1499, 1500], true), EchoVerdict::Ok);
        assert_eq!(
            echo(600, [1500, 1503, 1500, 1500], true),
            EchoVerdict::Mismatch {
                channel: 2,
                expected: 1500,
                got: 1503
            }
        );
        assert!(matches!(
            echo(300, [1500; 4], true),
            EchoVerdict::Unknown(_)
        ));
        assert!(matches!(
            echo(600, [1500; 4], false),
            EchoVerdict::Unknown(_)
        ));
        assert_eq!(echo(500, [1502, 1498, 1500, 1500], true), EchoVerdict::Ok);
        assert_eq!(
            echo(500, [1500, 1500, 1500, 1497], true),
            EchoVerdict::Mismatch {
                channel: 4,
                expected: 1500,
                got: 1497
            }
        );
    }

    /// Un modello con la stessa corsa `min`–`max` sui quattro canali.
    fn travel(min: i32, max: i32) -> BoardModel {
        let ch = Channel {
            min,
            max,
            trim: (min + max) / 2,
            dz: 20,
        };
        BoardModel {
            roll: ch,
            pitch: ch,
            throttle: ch,
            yaw: ch,
            thr_dz: 100,
        }
    }

    /// Le due corse delle prove della finestra: quella dei valori proposti e una larga.
    fn travels() -> [BoardModel; 2] {
        [travel(1100, 1900), travel(1000, 2000)]
    }

    /// `mc` con l'asse `axis` (0 x, 1 y, 2 z, 3 r) spostato di `d` unità.
    fn shifted(mc: ManualControl, axis: usize, d: i32) -> ManualControl {
        let mut v = [mc.x(), mc.y(), mc.z(), mc.r()].map(i32::from);
        if let Some(a) = v.get_mut(axis) {
            *a += d;
        }
        ManualControl::new(v[0], v[1], v[2], v[3])
    }

    /// Lo scarto più grande fra i PWM dei canali di due uscite.
    fn pwm_spread(b: &BoardModel, a: ManualControl, m: ManualControl) -> u16 {
        b.pwm(&a)
            .into_iter()
            .zip(b.pwm(&m))
            .map(|(p, q)| p.abs_diff(q))
            .max()
            .unwrap_or(0)
    }

    /// Le àncore delle prove: fuori centro e con fasi diverse del troncamento del PWM.
    const ANCHORS: [(i32, i32, i32, i32); 3] =
        [(41, 600, 500, -300), (-7, 13, 333, 1), (0, 0, 501, 0)];

    /// La finestra è in PWM: ogni canale entro `ECHO_STILL_US` dal PWM dell'àncora resta,
    /// oltre riparte; su ogni canale, salita compresa, e con le due corse.
    #[test]
    fn echo_still_is_within_one_microsecond_of_the_anchor_pwm() {
        for b in travels() {
            for (x, y, z, r) in ANCHORS {
                let anchor = ManualControl::new(x, y, z, r);
                assert!(echo_still(anchor, anchor, Some(&b)));
                for axis in 0..4 {
                    for d in -12..=12 {
                        let mc = shifted(anchor, axis, d);
                        assert_eq!(
                            echo_still(anchor, mc, Some(&b)),
                            pwm_spread(&b, anchor, mc) <= ECHO_STILL_US,
                            "{b:?} {anchor:?} asse {axis} {d}"
                        );
                    }
                }
            }
        }
        // I casi a mano con la corsa 1100–1900: un'unità di rollio è 0,4 µs, di salita 0,8 µs.
        let b = travel(1100, 1900);
        let anchor = ManualControl::new(0, 0, 500, 0);
        assert!(echo_still(anchor, shifted(anchor, 0, 1), Some(&b)));
        assert!(echo_still(anchor, shifted(anchor, 2, 1), Some(&b)));
        // 5 unità di beccheggio sono 2 µs, 3 di salita 2,4 µs: fuori.
        assert!(!echo_still(anchor, shifted(anchor, 0, 5), Some(&b)));
        assert!(!echo_still(anchor, shifted(anchor, 2, 3), Some(&b)));
        // Con la corsa 1000–2000 un'unità di salita è 1 µs: dentro; due sono 2 µs: fuori.
        let wide = travel(1000, 2000);
        assert!(echo_still(anchor, shifted(anchor, 2, 1), Some(&wide)));
        assert!(!echo_still(anchor, shifted(anchor, 2, 2), Some(&wide)));
    }

    /// Una deriva lenta, un'unità a giro: ogni passo resta vicino al precedente, ma la
    /// finestra riparte appena il PWM supera la tolleranza dall'àncora, e da lì non torna.
    #[test]
    fn a_slow_drift_leaves_the_window() {
        for b in travels() {
            for axis in 0..4 {
                let anchor = ManualControl::new(0, 0, 500, 0);
                let still: Vec<bool> = (1..=12)
                    .map(|k| echo_still(anchor, shifted(anchor, axis, k), Some(&b)))
                    .collect();
                let out = still.iter().position(|s| !s);
                assert!(out.is_some(), "{b:?} asse {axis}: la deriva non esce");
                let out = out.unwrap_or(0);
                assert!(
                    still[out..].iter().all(|s| !s),
                    "{b:?} asse {axis}: {still:?}"
                );
                for k in 1..=12 {
                    let (prev, now) = (shifted(anchor, axis, k - 1), shifted(anchor, axis, k));
                    assert!(echo_still(prev, now, Some(&b)), "un passo è fermo");
                }
            }
        }
    }

    /// Senza modello della scheda la finestra riparte a ogni uscita diversa, come fino alla
    /// 0.3.3.
    #[test]
    fn without_the_board_model_only_the_same_output_is_still() {
        let anchor = ManualControl::new(41, 600, 500, -300);
        assert!(echo_still(anchor, anchor, None));
        for axis in 0..4 {
            for d in [-1, 1] {
                assert!(
                    !echo_still(anchor, shifted(anchor, axis, d), None),
                    "{axis} {d}"
                );
            }
        }
    }

    /// Un tremolio di un'unità a ogni giro per 600 ms: l'attesa e da quanto è ferma, con il
    /// modello `board`.
    fn trembled(board: Option<BoardModel>) -> (EchoWindow, Duration) {
        let t0 = Instant::now();
        let a = ManualControl::new(41, 1000, 500, 0);
        let b = ManualControl::new(42, 1000, 500, 0);
        let mut w = None;
        for k in 0..=30u32 {
            let mc = if k % 2 == 0 { a } else { b };
            w = Some(EchoWindow::after_send(w, mc, board, t0 + ms(20) * k));
        }
        let w = w.unwrap_or_else(|| EchoWindow::after_send(None, a, board, t0));
        let end = t0 + ms(600);
        (w, EchoWindow::stable_for(Some(&w), board.as_ref(), end))
    }

    /// Con il modello il tremolio di un'unità resta nell'attesa; senza modello l'attesa
    /// riparte a ogni uscita diversa, come fino alla 0.3.3.
    #[test]
    fn the_window_keeps_a_one_unit_tremble_only_with_the_board_model() {
        assert_eq!(trembled(Some(travel(1100, 1900))).1, ms(600));
        assert_eq!(trembled(None).1, ms(0));
    }

    /// Un modello cambiato a finestra aperta la fa ripartire: da quanto è ferma vale zero
    /// subito, prima del prossimo invio, e il prossimo invio comincia un'attesa nuova.
    #[test]
    fn a_changed_board_model_restarts_the_window() {
        let old = travel(1100, 1900);
        let new = travel(1000, 2000);
        let (w, stable) = trembled(Some(old));
        assert_eq!(stable, ms(600));
        let t0 = Instant::now() + ms(600);
        assert_eq!(EchoWindow::stable_for(Some(&w), Some(&new), t0), ms(0));
        assert_eq!(EchoWindow::stable_for(Some(&w), None, t0), ms(0));
        let mc = ManualControl::new(41, 1000, 500, 0);
        let again = EchoWindow::after_send(Some(w), mc, Some(new), t0);
        assert_ne!(again, w);
        assert_eq!(
            EchoWindow::stable_for(Some(&again), Some(&new), t0 + ms(80)),
            ms(80)
        );
        // Senza attesa non c'è niente di fermo.
        assert_eq!(EchoWindow::stable_for(None, Some(&new), t0), ms(0));
    }

    /// Due uscite agli estremi della stessa finestra non danno mai «Mismatch» quando
    /// RC_CHANNELS porta l'una e l'ultima uscita è l'altra: su tutti e quattro i canali,
    /// salita compresa, con le due corse.
    #[test]
    fn two_outputs_of_one_window_never_give_a_mismatch() {
        for b in travels() {
            for (x, y, z, r) in ANCHORS {
                let anchor = ManualControl::new(x, y, z, r);
                // Gli estremi della finestra su ogni asse: ogni canale dipende da un asse.
                let ends: Vec<(i32, i32)> = (0..4)
                    .map(|axis| {
                        let inside: Vec<i32> = (-12..=12)
                            .filter(|&d| echo_still(anchor, shifted(anchor, axis, d), Some(&b)))
                            .collect();
                        (
                            inside.first().copied().unwrap_or(0),
                            inside.last().copied().unwrap_or(0),
                        )
                    })
                    .collect();
                let corners: Vec<ManualControl> = (0..16u8)
                    .map(|bits| {
                        let mut mc = anchor;
                        for (axis, &(lo, hi)) in ends.iter().enumerate() {
                            let d = if bits & (1 << axis) == 0 { lo } else { hi };
                            mc = shifted(mc, axis, d);
                        }
                        mc
                    })
                    .collect();
                for &sent in &corners {
                    assert!(echo_still(anchor, sent, Some(&b)), "{sent:?}");
                    for &seen in &corners {
                        let i = EchoInputs {
                            sent: Some(sent),
                            stable_for: ECHO_STABLE,
                            rc: Some(b.pwm(&seen)),
                            rc_fresh: true,
                            board: Some(b),
                        };
                        assert_eq!(
                            echo_verdict(&i),
                            EchoVerdict::Ok,
                            "{b:?} àncora {anchor:?}: mandata {sent:?}, letta {seen:?}"
                        );
                    }
                }
            }
        }
    }

    #[test]
    fn echo_follows_the_board_model() {
        // Uscita fuori centro: il confronto è con board.pwm, non con 1500.
        let mc = ManualControl::new(500, -1000, 750, 250);
        let i = EchoInputs {
            sent: Some(mc),
            stable_for: ms(600),
            rc: Some([1100, 1300, 1700, 1600]),
            rc_fresh: true,
            board: Some(board()),
        };
        assert_eq!(echo_verdict(&i), EchoVerdict::Ok);
        let i = EchoInputs {
            rc: Some([1500; 4]),
            ..i
        };
        assert_eq!(
            echo_verdict(&i),
            EchoVerdict::Mismatch {
                channel: 1,
                expected: 1100,
                got: 1500
            }
        );
    }

    #[test]
    fn echo_unknown_without_output_rc_or_board() {
        let ok = EchoInputs {
            sent: Some(ManualControl::NEUTRAL),
            stable_for: ms(600),
            rc: Some([1500; 4]),
            rc_fresh: true,
            board: Some(board()),
        };
        assert_eq!(echo_verdict(&ok), EchoVerdict::Ok);
        for i in [
            EchoInputs {
                sent: None,
                ..ok.clone()
            },
            EchoInputs {
                rc: None,
                ..ok.clone()
            },
            EchoInputs {
                board: None,
                ..ok.clone()
            },
        ] {
            assert!(matches!(echo_verdict(&i), EchoVerdict::Unknown(_)), "{i:?}");
        }
        assert_eq!(EchoVerdict::default(), EchoVerdict::Unknown("—".into()));
    }

    #[test]
    fn echo_check_is_ok_only_with_ok() {
        let p = proposed();
        let mut i = base(&p);
        assert_eq!(state(&i, CheckId::Echo), CheckState::Ok);
        i.echo = EchoVerdict::Unknown("x".into());
        assert_eq!(state(&i, CheckId::Echo), CheckState::Fail);
        i.echo = EchoVerdict::Mismatch {
            channel: 3,
            expected: 1500,
            got: 1510,
        };
        let c = check(&i, CheckId::Echo);
        assert_eq!(c.state, CheckState::Fail);
        assert!(c.detail.contains("Canale 3"), "{}", c.detail);
    }

    #[test]
    fn neutral_check() {
        let p = proposed();
        let mut i = base(&p);
        i.shaped = ManualControl::new(0, -1, 500, 0);
        let c = check(&i, CheckId::Neutral);
        assert_eq!(c.state, CheckState::Fail);
        assert!(c.detail.contains("y −1"), "{}", c.detail);
    }

    #[test]
    fn mode_check_accepts_only_pilot_modes() {
        let p = proposed();
        let mut i = base(&p);
        for (m, atteso) in [
            (Some(2), CheckState::Ok),
            (Some(5), CheckState::Ok),
            (Some(16), CheckState::Ok),
            (Some(0), CheckState::Fail),
            (Some(6), CheckState::Fail),
            (Some(99), CheckState::Fail),
            (None, CheckState::Fail),
        ] {
            i.mode = m;
            assert_eq!(state(&i, CheckId::Mode), atteso, "{m:?}");
        }
        // Il modo viene dall'HEARTBEAT: con l'HEARTBEAT vecchio non è noto.
        i.mode = Some(2);
        i.heartbeat_age = Some(ms(1501));
        assert_eq!(state(&i, CheckId::Mode), CheckState::Fail);
        i.heartbeat_age = None;
        assert_eq!(state(&i, CheckId::Mode), CheckState::Fail);
    }

    #[test]
    fn blockers_follow_the_activation() {
        let p = proposed();
        let mut i = base(&p);
        i.bench = BenchState::NotPassed;
        let b = activation_blockers(&i, Activation::Bench);
        assert!(b.iter().any(|b| b.starts_with("Prova al banco: ")), "{b:?}");
        assert!(activation_blockers(&i, Activation::Flight).is_empty());
        i.props_off = true;
        assert!(activation_blockers(&i, Activation::Bench).is_empty());
        // Il tipo chiesto conta anche con un'altra attivazione in corso.
        i.props_off = false;
        i.activation = Some(Activation::Flight);
        assert!(!activation_blockers(&i, Activation::Bench).is_empty());
        let mut i = base(&p);
        i.echo = EchoVerdict::Unknown("—".into());
        let a = arm_blockers(&preflight(&i));
        assert!(
            a.iter().any(|b| b.starts_with("Eco della scheda: ")),
            "{a:?}"
        );
        // L'eco non blocca l'attivazione: solo le voci 1-4.
        assert!(activation_blockers(&i, Activation::Flight).is_empty());
    }

    #[test]
    fn arm_blockers_skip_policy_and_link() {
        let p = proposed();
        let mut i = base(&p);
        i.loss_percent = 50.0;
        i.gps_good = false;
        let items = preflight(&i);
        assert_eq!(
            items
                .iter()
                .find(|c| c.id == CheckId::Link)
                .map(|c| c.state),
            Some(CheckState::Warn)
        );
        assert!(arm_blockers(&items).is_empty());
        i.battery = Some(PadBattery::Unknown);
        let a = arm_blockers(&preflight(&i));
        assert_eq!(a.len(), 1);
        assert!(a[0].starts_with("Batteria del joypad: "), "{a:?}");
    }

    #[test]
    fn link_check() {
        let p = proposed();
        let mut i = base(&p);
        for (loss, atteso) in [
            (4.9, CheckState::Ok),
            (5.0, CheckState::Warn),
            (f32::NAN, CheckState::Warn),
            (-1.0, CheckState::Warn),
        ] {
            i.loss_percent = loss;
            assert_eq!(state(&i, CheckId::Link), atteso, "{loss}");
        }
        i.loss_percent = 0.0;
        i.heartbeat_age = None;
        assert_eq!(state(&i, CheckId::Link), CheckState::Warn);
        assert!(check(&i, CheckId::Link)
            .detail
            .contains("scelta della procedura"));
    }

    #[test]
    fn loss_policy_text() {
        assert_eq!(loss_policy(true, Some(2)), "Loiter, poi RTL");
        assert_eq!(loss_policy(false, Some(2)), "AltHold, poi Land");
        assert_eq!(loss_policy(false, None), "il modo attuale, poi Land");
        assert_eq!(loss_policy(false, Some(99)), "il modo attuale, poi Land");
        let p = proposed();
        let mut i = base(&p);
        i.gps_good = false;
        let c = check(&i, CheckId::LossPolicy);
        assert_eq!(
            (c.state, c.detail.as_str()),
            (CheckState::Info, "AltHold, poi Land")
        );
        i.heartbeat_age = None;
        assert_eq!(
            check(&i, CheckId::LossPolicy).detail,
            "il modo attuale, poi Land"
        );
    }

    #[test]
    fn install_check_in_sim_does_not_block() {
        let p = proposed();
        let mut i = base(&p);
        i.install = InstallState::Sim;
        let c = check(&i, CheckId::Install);
        assert_eq!(c.state, CheckState::Ok);
        assert!(c.detail.contains("non si controlla con --sim"));
        assert!(arm_blockers(&preflight(&i)).is_empty());
        for (sdl_ok, pi_wifi_confirmed) in [(false, true), (true, false), (false, false)] {
            i.install = InstallState::Real {
                sdl_ok,
                pi_wifi_confirmed,
            };
            assert_eq!(state(&i, CheckId::Install), CheckState::Fail);
            assert!(!arm_blockers(&preflight(&i)).is_empty());
        }
    }

    fn expect_failing(casi: &[(&[(&str, f32)], &str)]) {
        for (changes, id) in casi {
            let atteso: Vec<&str> = if id.is_empty() { vec![] } else { vec![*id] };
            assert_eq!(failing(&with(changes)), atteso, "{changes:?}");
        }
    }

    #[test]
    fn gate_pins_every_rule() {
        expect_failing(&[
            (&[("MAV_GCS_SYSID", 250.0)], "MAV_GCS_SYSID"),
            (&[("MAV_GCS_SYSID", 1.0)], "MAV_GCS_SYSID"),
            (&[("FS_THR_ENABLE", 0.0)], "FS_THR_ENABLE"),
            (&[("FS_THR_ENABLE", 3.0)], "FS_THR_ENABLE"),
            (&[("FS_GCS_ENABLE", 5.0)], "FS_GCS_ENABLE"),
            (&[("FS_GCS_ENABLE", 2.0)], "FS_GCS_ENABLE"),
            (&[("PILOT_THR_BHV", 2.0)], "PILOT_THR_BHV"),
            (&[("PILOT_THR_BHV", 6.0)], "PILOT_THR_BHV"),
            (&[("RCMAP_ROLL", 3.0)], "RCMAP"),
            (&[("RCMAP_PITCH", 4.0)], "RCMAP"),
            (&[("RCMAP_THROTTLE", 1.0)], "RCMAP"),
            (&[("RCMAP_YAW", 2.0)], "RCMAP"),
            (&[("RC4_OPTION", 9.0)], "RCn_OPTION"),
            (&[("RC5_OPTION", 9.0)], ""),
            (&[("FS_OPTIONS", 0.0)], ""),
            (&[("FS_OPTIONS", 11.0)], ""),
            (&[("FLTMODE_CH", 1.0)], "FLTMODE_CH"),
        ]);
    }

    #[test]
    fn gate_failsafe_timeouts_are_bounded() {
        // (RC_FS_TIMEOUT, FS_GCS_TIMEOUT, voce Ok)
        for (rc, fs, ok) in [
            (1.0, 5.0, true),
            (2.0, 2.0, true),
            (0.1, 0.1, true),
            (2.1, 5.0, false),
            (0.0, 5.0, false),
            (-1.0, 5.0, false),
            (1.0, 5.1, false),
            (1.0, 0.9, false),
            (2.0, 1.9, false),
        ] {
            let p = with(&[("RC_FS_TIMEOUT", rc), ("FS_GCS_TIMEOUT", fs)]);
            let g = item(&p, "FS_GCS_TIMEOUT");
            assert_eq!(g.ok, ok, "{rc} {fs}: {}", g.text());
            assert_eq!(failing(&p).is_empty(), ok, "{rc} {fs}");
            assert!(g.text().contains("scelta della procedura"), "{}", g.text());
        }
        // Il testo nomina il parametro fuori regola.
        let r = item(&with(&[("RC_FS_TIMEOUT", 2.1)]), "FS_GCS_TIMEOUT").read;
        assert!(r.contains("RC_FS_TIMEOUT 2,1 s"), "{r}");
        let r = item(&with(&[("FS_GCS_TIMEOUT", 5.1)]), "FS_GCS_TIMEOUT").read;
        assert!(r.contains("FS_GCS_TIMEOUT 5,1 s"), "{r}");
    }

    #[test]
    fn gate_fs_thr_value_stays_below_rc3_min() {
        let mut p = proposed();
        p.remove("FS_THR_VALUE");
        assert_eq!(failing(&p), ["RC3"]);
        assert!(item(&p, "RC3").text().contains("FS_THR_VALUE"));
        for (v, ok) in [
            (1100.0, false),
            (1091.0, false),
            (1090.0, false),
            (1089.0, true),
            (975.0, true),
        ] {
            let p = with(&[("FS_THR_VALUE", v)]);
            assert_eq!(item(&p, "RC3").ok, ok, "{v}");
            assert_eq!(failing(&p).is_empty(), ok, "{v}");
        }
        let p = with(&[("FS_THR_VALUE", 1091.0)]);
        assert!(item(&p, "RC3").read.contains("FS_THR_VALUE 1091"));
        // Il limite segue RC3_MIN: 975 non sta sotto 985 − 10, sta sotto 986 − 10.
        let p = with(&[
            ("RC3_MIN", 985.0),
            ("RC3_TRIM", 1442.0),
            ("RC3_MAX", 1899.0),
        ]);
        assert_eq!(failing(&p), ["RC3"]);
        let p = with(&[("RC3_MIN", 986.0), ("RC3_TRIM", 1443.0)]);
        assert!(failing(&p).is_empty(), "{:?}", failing(&p));
        let g = item(&p, "RC3");
        assert!(g
            .want
            .contains("FS_THR_VALUE ≥ 910 e < MIN − 10 (controllo della scheda)"));
    }

    #[test]
    fn gate_rc_limits_stay_in_pwm_range() {
        expect_failing(&[
            (&[("RC1_MIN", 800.0), ("RC1_TRIM", 1350.0)], ""),
            (&[("RC1_MIN", 799.0), ("RC1_TRIM", 1349.0)], "RC1"),
            (&[("RC1_MAX", 2200.0), ("RC1_TRIM", 1650.0)], ""),
            (&[("RC1_MAX", 2201.0), ("RC1_TRIM", 1650.0)], "RC1"),
            (&[("RC2_MIN", 0.0), ("RC2_TRIM", 950.0)], "RC2"),
            (&[("RC2_MIN", -5.0), ("RC2_TRIM", 947.0)], "RC2"),
            (&[("RC4_MAX", 40000.0), ("RC4_TRIM", 20550.0)], "RC4"),
        ]);
        let r = item(&with(&[("RC2_MIN", -5.0), ("RC2_TRIM", 947.0)]), "RC2").read;
        assert_eq!(r, "RC2_MIN −5");
        let r = item(&with(&[("RC1_MAX", 2201.0), ("RC1_TRIM", 1650.0)]), "RC1").read;
        assert_eq!(r, "RC1_MAX 2201");
        let w = item(&proposed(), "RC1").want;
        for n in ["800", "1300", "1700", "2200", "scelta della procedura"] {
            assert!(w.contains(n), "{w}");
        }
    }

    #[test]
    fn gate_reports_missing_and_wrong_together() {
        let mut p = with(&[("RCMAP_YAW", 1.0)]);
        p.remove("RCMAP_ROLL");
        let g = item(&p, "RCMAP");
        assert!(!g.ok);
        assert!(g.read.contains("RCMAP_ROLL senza valore"), "{}", g.read);
        assert!(g.read.contains("RCMAP_YAW 1"), "{}", g.read);
        assert!(g.text().starts_with("RCMAP: "), "{}", g.text());
        assert!(
            g.text().ends_with(&format!("(serve {})", g.want)),
            "{}",
            g.text()
        );
    }

    #[test]
    fn gate_text_shapes() {
        let mut p = proposed();
        p.remove("RCMAP_YAW");
        assert_eq!(
            item(&p, "RCMAP").text(),
            "RCMAP: RCMAP_YAW senza valore (non letto, in dubbio o assente sulla scheda)"
        );
        let t = item(&proposed(), "RCMAP").text();
        assert!(t.starts_with("RCMAP 1, 2, 3, 4 (serve "), "{t}");
        let t = item(&with(&[("FS_GCS_TIMEOUT", 0.5)]), "FS_GCS_TIMEOUT").text();
        assert!(
            t.starts_with("FS_GCS_TIMEOUT: FS_GCS_TIMEOUT 0,5 s (serve "),
            "{t}"
        );
    }

    #[test]
    fn dead_text_wording() {
        assert_eq!(
            dead_text(&[Dead::Rest], 4, "l'imbardata"),
            "l'imbardata si muove già al centro"
        );
        assert_eq!(
            dead_text(&[Dead::Rest, Dead::Max], 1, "il rollio"),
            "il rollio si muove già al centro, il rollio non risponde verso RC1_MAX"
        );
        assert_eq!(
            dead_text(&[Dead::Min, Dead::Max], 2, "il beccheggio"),
            "il beccheggio non risponde verso RC2_MIN e verso RC2_MAX"
        );
    }

    #[test]
    fn link_decides_on_the_shown_value() {
        let p = proposed();
        let mut i = base(&p);
        i.loss_percent = 4.96;
        let c = check(&i, CheckId::Link);
        assert_eq!(c.state, CheckState::Warn);
        assert!(c.detail.starts_with("Perdite 5 %: dal 5 %"), "{}", c.detail);
        i.loss_percent = 4.94;
        let c = check(&i, CheckId::Link);
        assert_eq!(c.state, CheckState::Ok);
        assert!(
            c.detail.starts_with("Perdite 4,9 %: sotto il 5 %"),
            "{}",
            c.detail
        );
    }

    #[test]
    fn echo_mismatch_states_the_tolerance() {
        let p = proposed();
        let mut i = base(&p);
        i.echo = EchoVerdict::Mismatch {
            channel: 2,
            expected: 1500,
            got: 1503,
        };
        assert_eq!(
            check(&i, CheckId::Echo).detail,
            "Canale 2 atteso 1500 µs, letto 1503 µs: oltre ± 2 µs (scelta della procedura)"
        );
    }

    #[test]
    fn mode_and_neutral_texts() {
        let p = proposed();
        let mut i = base(&p);
        i.mode = Some(0);
        assert_eq!(
            check(&i, CheckId::Mode).detail,
            "Stabilize: serve AltHold, Loiter o PosHold"
        );
        i.shaped = ManualControl::new(0, 0, 600, 0);
        assert_eq!(
            check(&i, CheckId::Neutral).detail,
            "Uscita x 0, y 0, z 600, r 0: serve x 0, y 0, z 500, r 0"
        );
    }

    #[test]
    fn missing_parameter_does_not_hide_wrong_rc_values() {
        let mut p = with(&[("RC1_REVERSED", 1.0)]);
        p.remove("RC1_DZ");
        let r = item(&p, "RC1").read;
        assert!(r.contains("RC1_DZ senza valore"), "{r}");
        assert!(r.contains("RC1_REVERSED 1"), "{r}");
        // FS_THR_VALUE si controlla anche senza THR_DZ.
        let mut p = with(&[("FS_THR_VALUE", 1100.0)]);
        p.remove("THR_DZ");
        let r = item(&p, "RC3").read;
        assert!(r.contains("THR_DZ senza valore"), "{r}");
        assert!(r.contains("FS_THR_VALUE 1100"), "{r}");
    }

    #[test]
    fn missing_parameter_does_not_hide_wrong_timeouts() {
        let mut p = with(&[("FS_GCS_TIMEOUT", 9.0)]);
        p.remove("RC_FS_TIMEOUT");
        let r = item(&p, "FS_GCS_TIMEOUT").read;
        assert!(r.contains("RC_FS_TIMEOUT senza valore"), "{r}");
        assert!(r.contains("FS_GCS_TIMEOUT 9 s"), "{r}");
        let mut p = with(&[("RC_FS_TIMEOUT", 3.0)]);
        p.remove("FS_GCS_TIMEOUT");
        let r = item(&p, "FS_GCS_TIMEOUT").read;
        assert!(r.contains("FS_GCS_TIMEOUT senza valore"), "{r}");
        assert!(r.contains("RC_FS_TIMEOUT 3 s"), "{r}");
    }

    #[test]
    fn fs_thr_value_does_not_hide_dead_directions() {
        let p = with(&[
            ("RC3_DZ", 300.0),
            ("THR_DZ", 400.0),
            ("FS_THR_VALUE", 1100.0),
        ]);
        let r = item(&p, "RC3").read;
        assert!(r.contains("FS_THR_VALUE 1100"), "{r}");
        assert!(r.contains("RC3_DZ 300 e THR_DZ 400: "), "{r}");
    }

    /// I parametri proposti con alcuni nomi in dubbio: senza valore e con il perché, come
    /// `ParamStore` con una scrittura aperta o un valore incerto.
    struct Doubtful {
        params: HashMap<String, f32>,
        doubts: Vec<(&'static str, Doubt)>,
    }

    impl ParamLookup for Doubtful {
        fn value(&self, name: &str) -> Option<f32> {
            match self.doubt(name) {
                Some(_) => None,
                None => self.params.value(name),
            }
        }
        fn kind(&self, name: &str) -> Option<mavlink::dialects::ardupilotmega::MavParamType> {
            self.value(name).and_then(|_| self.params.kind(name))
        }
        fn all_read(&self) -> bool {
            true
        }
        fn doubt(&self, name: &str) -> Option<Doubt> {
            self.doubts
                .iter()
                .find(|(n, _)| *n == name)
                .map(|(_, d)| *d)
        }
    }

    #[test]
    fn a_value_in_doubt_reads_as_in_doubt_not_unread() {
        let p = Doubtful {
            params: proposed(),
            doubts: vec![
                ("FS_GCS_ENABLE", Doubt::Uncertain),
                ("RC_OVERRIDE_TIME", Doubt::Writing),
                ("RC_OPTIONS", Doubt::Writing),
                ("RC2_TRIM", Doubt::Writing),
                ("RC2_MIN", Doubt::Uncertain),
            ],
        };
        for (id, doubt) in [
            ("FS_GCS_ENABLE", Doubt::Uncertain),
            ("RC_OVERRIDE_TIME", Doubt::Writing),
            ("RC_OPTIONS", Doubt::Writing),
            ("RC2", Doubt::Uncertain),
        ] {
            let g = item(&p, id);
            assert!(!g.ok, "{id}");
            assert_eq!(g.doubt, Some(doubt), "{id}");
            let t = g.text();
            assert!(t.contains("in dubbio"), "{t}");
            assert!(!t.contains("non letto"), "{t}");
        }
        assert!(item(&p, "FS_GCS_ENABLE")
            .text()
            .contains("rileggi i parametri"));
        assert!(item(&p, "RC_OPTIONS")
            .text()
            .contains("aspetta la risposta della scheda"));
        let rc2 = item(&p, "RC2").text();
        assert!(
            rc2.contains("RC2_MIN in dubbio") && rc2.contains("RC2_TRIM in dubbio"),
            "{rc2}"
        );
        // Le altre voci non cambiano.
        assert_eq!(item(&p, "FS_THR_ENABLE").doubt, None);
        assert!(item(&p, "FS_THR_ENABLE").ok);
    }

    #[test]
    fn identity_item_follows_the_link() {
        let yes = identity_item(true);
        assert!(yes.ok);
        assert_eq!(yes.id, IDENTITY_ITEM);
        assert_eq!(yes.text(), "Identità della scheda confermata: sì");
        let no = identity_item(false);
        assert!(!no.ok);
        // Revisione B del task 18, m-13: il testo non ripete sé stesso.
        assert_eq!(
            no.text(),
            "Identità della scheda confermata: no: aspetta la risposta della scheda o \
             ricollegati (serve AUTOPILOT_VERSION con l'UID e un HEARTBEAT dopo)"
        );
        // Non è un parametro: il cancello dei parametri non la porta.
        assert!(gate(&proposed()).iter().all(|g| g.id != IDENTITY_ITEM));
    }
}
