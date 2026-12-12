//! Configurazione del joypad per GUID: mappa degli assi, calibrazione, curve, gesti ed esito
//! della prova al banco, in un file TOML per joypad (`<guid>.toml`); accanto,
//! `installazione.toml` tiene i fatti dell'installazione.
//!
//! Il file è il cancello. `shaping` porta in silenzio nei limiti ciò che riceve; la
//! configurazione invece rifiuta, con il motivo, zone morte ed expo fuori limite, grilletti
//! sulle levette, assi doppi, calibrazioni impossibili, mappe dei pulsanti con problemi e
//! numeri non finiti: ciò che si salva è ciò che si applica.
//!
//! Un file guasto, troncato, con chiavi sconosciute, di uno schema diverso o valido solo in
//! parte non si applica mai a metà: si rifiuta tutto, con il motivo, a ogni `load` e anche
//! dopo un riavvio, e `save` non lo sovrascrive. Si riparte dai valori predefiniti solo con
//! [`PadStore::set_aside_and_reset`], che l'interfaccia chiama su comando dell'utente: il file
//! va in una copia numerata che non sostituisce mai una copia più vecchia. Un file di uno
//! schema più recente non si mette mai da parte. Lo schema 1, quello di prima dei conti dei
//! tentativi della prova al banco, si legge ancora (la prova con i conti vuoti, che non vale
//! più e va rifatta: [`BenchPass::stale_reason`]) e si riscrive nello schema di adesso; così lo
//! schema 2, quello di prima dei passi superati salvati uno per uno ([`BenchSteps`]). I valori
//! predefiniti automatici valgono solo per il file che non c'è. Il file finisce con la tabella
//! `[fine]` (`completo = true`): un file tagliato, anche a un confine di tabella, si rifiuta. Le
//! scritture sono atomiche: un `.tmp` dal nome unico, portato sul disco, poi rinominato.
//!
//! L'archivio presume una sola istanza di G-Controller per cartella, e G-Controller non la
//! impone. Con due istanze: una che apre l'archivio mentre l'altra scrive le toglie il `.tmp`
//! (quel salvataggio fallisce con `Io`, il file vecchio resta intatto e riprovare funziona);
//! due salvataggi dello stesso joypad, vince l'ultimo; un salvataggio dell'altra istanza fra
//! la lettura e la rimozione della messa da parte va perso.
//!
//! La calibrazione è quella dell'asse fisico così come lo dà SDL (centro, minimo e massimo
//! grezzi di LeftX, LeftY, RightX e RightY, nell'ordine di `PadAxis`): l'inversione della
//! mappa si applica dopo.
//!
//! La prova al banco vale solo per il GUID su cui è salvata (il GUID di SDL comprende il bus),
//! con lo stesso [`SAFETY_REVISION`] e la stessa impronta ([`fingerprint`]): GUID del joypad,
//! mappa degli assi, gesti di «Spegni i motori», «Arma / disarma» e «Riprendi il comando», e la
//! mappa di SDL del joypad. Cambiarne uno annulla la prova; le curve e la calibrazione no (la
//! calibrazione è chiusa dal cancello: non può invertire, scambiare o spegnere un asse). `gc-core`
//! non dipende da SDL: chi chiama passa la mappa che dà `SDL_GetGamepadMapping` per il joypad in
//! uso, così un `gamecontrollerdb.txt` dell'utente che lo rimappa annulla la prova. Una mappa
//! vuota non vale: con quella la prova non si registra e non si riconosce.

use std::collections::{HashMap, HashSet};
use std::fmt;
use std::fs;
use std::io::{self, Write};
use std::path::{Path, PathBuf};
use std::sync::atomic::AtomicU64;

use serde::{Deserialize, Serialize};

use super::gestures::{default_map, validate, MapIssue};
use super::shaping::{
    AxisCal, AxisMap, Deadzone, ShapingConfig, DZ_INNER_MAX, DZ_INNER_MIN, DZ_OUTER_MAX,
    DZ_OUTER_MIN, EXPO_MAX,
};
use super::{Action, ButtonMap, Gesture, PadAxis, PadButton, SAFETY_REVISION};
use crate::fsutil;
use crate::text::it_num;

/// Versione dello schema del file di configurazione. Lo schema 2 (task 25) aggiunge i
/// conti dei tentativi alla prova al banco (`attempts`, obbligatori); lo schema 3 i passi
/// superati di una prova non finita (`steps`, facoltativi).
pub const SCHEMA: u32 = 3;

/// Lo schema di prima, che si legge ancora: è lo schema 2 senza i conti dei tentativi, e
/// la sua prova si legge con i conti vuoti (non registrati) e non vale più: va rifatta.
const SCHEMA_BEFORE_ATTEMPTS: u32 = 1;

/// Lo schema di prima dei passi salvati uno per uno, che si legge ancora: è lo schema 3 senza
/// `steps`.
const SCHEMA_BEFORE_STEPS: u32 = 2;

/// Corsa minima di ciascun lato di un asse calibrato, in unità grezze di SDL (mezza corsa
/// = 1) *(scelta della procedura)*. È un pavimento contro la calibrazione degenere (fatta
/// senza muovere la levetta: un tremolio diventerebbe un comando pieno), non una richiesta di
/// precisione: un joypad sano misura 0,9-1,0 per lato.
pub const CAL_MIN_TRAVEL: f32 = 0.5;

/// Distanza massima del centro calibrato dallo zero, in unità grezze di SDL (mezza corsa = 1)
/// *(scelta della procedura)*: un centro più lontano non è una calibrazione vera. Non è la zona
/// morta a rendere sicuro un centro sbagliato: con centro 0,25 e corsa 0,5 una levetta che
/// riposa a 0 dà 0,25 / 0,5 = 0,5 di comando dopo la calibrazione, oltre ogni zona morta. Lo
/// rende sicuro `centred` del supervisore, che non arma e non riprende il comando con le
/// levette fuori dal neutro.
pub const CAL_CENTER_MAX: f32 = 0.25;

/// File dei fatti dell'installazione, nella cartella dei joypad.
const INSTALL_FILE: &str = "installazione.toml";

/// Ultima tabella di ogni file di configurazione: senza, il file è incompleto.
const END_MARKER: &str = "\n[fine]\ncompleto = true";

/// Inizio della codifica dell'impronta, con la sua versione. Il numero sale di 1 a ogni
/// cambio della codifica in byte di [`imprint_bytes`], insieme a [`SAFETY_REVISION`]: le
/// prove salvate con la codifica vecchia decadono. Vale 1 dalla prima prova che si potrà
/// salvare.
const IMPRINT_FORMAT: &[u8] = b"G-Controller impronta 1\0";

/// Copie numerate al massimo per un GUID.
const BACKUP_MAX: u32 = 9999;

/// Nome della data della prova nei problemi.
const BENCH_DATE: &str = "data della prova al banco";

/// Una misura della prova al banco.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Measure {
    pub what: String,
    pub ms: u32,
}

/// I tentativi di un passo della prova al banco prima del suo superamento: quelli
/// scartati («Ripeti il passo») e i fallimenti. Un difetto intermittente lascia traccia.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct StepAttempts {
    /// Il titolo del passo.
    pub step: String,
    pub discarded: u32,
    pub failures: u32,
}

/// I dati della prova che vengono da chi l'ha condotta; revisione e impronta le mette
/// [`BenchPass::for_config`].
#[derive(Debug, Clone, PartialEq)]
pub struct PassFacts {
    pub date: String,
    pub gc_version: String,
    pub sdl_version: String,
    pub board: String,
    pub measures: Vec<Measure>,
    /// I tentativi per passo.
    pub attempts: Vec<StepAttempts>,
}

/// Esito della prova al banco superata. `safety_revision` e `fingerprint` non si scelgono:
/// li calcola [`BenchPass::for_config`] dalla configurazione e dalla mappa di SDL in uso.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BenchPass {
    pub date: String,
    pub gc_version: String,
    pub sdl_version: String,
    pub board: String,
    safety_revision: u32,
    /// Nel file, 16 cifre esadecimali minuscole: gli interi di TOML non portano un `u64`.
    #[serde(with = "hex16")]
    fingerprint: u64,
    pub measures: Vec<Measure>,
    /// I tentativi per passo; vuoti in una prova dello schema 1, che non li registrava.
    /// Nel file dello schema 2 ci sono sempre (lo controlla la lettura).
    #[serde(default)]
    pub attempts: Vec<StepAttempts>,
}

impl BenchPass {
    /// La prova superata con la configurazione `c` e la mappa di SDL `sdl_mapping` in uso:
    /// revisione [`SAFETY_REVISION`] e impronta [`fingerprint`]. Rifiuta una mappa vuota, una
    /// data che non è una data vera `AAAA-MM-GG` e una configurazione con problemi.
    pub fn for_config(
        c: &PadConfig,
        sdl_mapping: &str,
        facts: PassFacts,
    ) -> Result<BenchPass, ConfigError> {
        if sdl_mapping.trim().is_empty() {
            return Err(ConfigError::NoSdlMapping);
        }
        let mut issues = c.issues();
        if !date_ok(&facts.date) {
            issues.push(ConfigIssue::BadDate {
                what: BENCH_DATE,
                value: facts.date.clone(),
            });
        }
        if facts.attempts.is_empty() {
            issues.push(ConfigIssue::NoAttempts);
        }
        if !issues.is_empty() {
            return Err(ConfigError::Invalid(issues));
        }
        Ok(BenchPass {
            date: facts.date,
            gc_version: facts.gc_version,
            sdl_version: facts.sdl_version,
            board: facts.board,
            safety_revision: SAFETY_REVISION,
            fingerprint: fingerprint(c, sdl_mapping),
            measures: facts.measures,
            attempts: facts.attempts,
        })
    }

    pub fn safety_revision(&self) -> u32 {
        self.safety_revision
    }

    pub fn fingerprint(&self) -> u64 {
        self.fingerprint
    }

    /// Perché la prova salvata non vale più, se lo si sa senza la mappa di SDL: una prova
    /// senza i conti dei tentativi (dello schema 1, di prima della prova guidata) o di
    /// un'altra revisione di sicurezza. Va rifatta.
    pub fn stale_reason(&self) -> Option<&'static str> {
        if self.attempts.is_empty() {
            Some(BENCH_WITHOUT_ATTEMPTS)
        } else if self.safety_revision != SAFETY_REVISION {
            Some(BENCH_OTHER_REVISION)
        } else {
            None
        }
    }
}

/// Un passo della prova al banco superato: il suo titolo e le sue misure.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct StepPass {
    /// Il titolo del passo.
    pub step: String,
    pub measures: Vec<Measure>,
}

/// I passi superati di una prova al banco non ancora finita, con i tentativi per passo:
/// quello che la prova riprende alla riapertura di G-Controller (09/12/2026).
#[derive(Debug, Clone, PartialEq, Default)]
pub struct StepProgress {
    pub passed: Vec<StepPass>,
    pub attempts: Vec<StepAttempts>,
}

/// I passi superati salvati, con le stesse regole della prova intera: valgono solo per il
/// GUID del file, con lo stesso [`SAFETY_REVISION`] e la stessa impronta ([`fingerprint`]).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BenchSteps {
    safety_revision: u32,
    /// Nel file, 16 cifre esadecimali minuscole, come nella prova intera.
    #[serde(with = "hex16")]
    fingerprint: u64,
    pub passed: Vec<StepPass>,
    pub attempts: Vec<StepAttempts>,
}

impl BenchSteps {
    /// I passi di `progress` provati con l'impronta `fingerprint`, con la revisione di adesso.
    pub fn new(progress: StepProgress, fingerprint: u64) -> BenchSteps {
        BenchSteps {
            safety_revision: SAFETY_REVISION,
            fingerprint,
            passed: progress.passed,
            attempts: progress.attempts,
        }
    }

    /// I passi salvati, se valgono per l'impronta `fingerprint` di adesso e per questa
    /// revisione di sicurezza.
    pub fn progress_for(&self, fingerprint: u64) -> Option<StepProgress> {
        (self.safety_revision == SAFETY_REVISION && self.fingerprint == fingerprint).then(|| {
            StepProgress {
                passed: self.passed.clone(),
                attempts: self.attempts.clone(),
            }
        })
    }
}

/// La prova salvata senza i conti dei tentativi non vale.
pub const BENCH_WITHOUT_ATTEMPTS: &str =
    "la prova salvata è di prima della prova guidata (senza i conti dei tentativi): rifalla \
     se vuoi la prova valida";
/// La prova salvata con un'altra revisione di sicurezza non vale.
pub const BENCH_OTHER_REVISION: &str =
    "la prova salvata è di un'altra revisione di sicurezza di G-Controller: rifalla se vuoi \
     la prova valida";
/// La prova salvata con un'altra configurazione o un'altra mappa di SDL non vale.
pub const BENCH_OTHER_CONFIG: &str =
    "la prova salvata è di un'altra configurazione del joypad (assi, gesti o mappa di SDL): \
     rifalla se vuoi la prova valida";

/// Nessuna prova al banco salvata.
pub const BENCH_NONE: &str = "nessuna prova al banco salvata";
/// Senza la mappa di SDL la prova salvata non si confronta.
pub const BENCH_NO_MAPPING: &str =
    "SDL non dà la mappa del joypad: la prova salvata non si può confrontare";
/// La configurazione salvata ha problemi: nessuna prova vale finché non si correggono.
pub const BENCH_CONFIG_ISSUES: &str =
    "la configurazione del joypad ha dei problemi da correggere: finché ci sono, la prova \
     salvata non vale";

/// La prova salvata è stata smentita dopo il salvataggio (una voce della cronologia arrivata
/// in ritardo ha riaperto un passo superato): non vale più, anche se il file non si è potuto
/// cambiare (n3-1 della ri-revisione 3 del task 25). Lo dice il runtime
/// (`PilotHandle::withdraw_bench_pass`), non il file.
pub const BENCH_WITHDRAWN: &str =
    "la prova salvata è stata smentita da una voce arrivata in ritardo dopo il salvataggio: \
     rifalla se vuoi la prova valida";

/// Come [`BENCH_WITHDRAWN`], con la rimozione dal file non ancora riuscita (n4-3 della
/// ri-revisione 4 del task 25): il file può dirla ancora superata (non si è scritto) o no
/// (non si è letto), quindi al prossimo avvio potrebbe valere di nuovo. La pagina della prova
/// ritenta la rimozione finché non riesce.
pub const BENCH_WITHDRAWN_IN_FILE: &str =
    "la prova salvata è stata smentita da una voce arrivata in ritardo dopo il salvataggio: \
     rifalla se vuoi la prova valida. G-Controller non è riuscito a toglierla dal file della \
     configurazione e ritenta da solo: se lo chiudi prima che ci riesca, al prossimo avvio \
     potrebbe valere di nuovo";

/// L'impronta nel file: esattamente 16 cifre esadecimali minuscole.
mod hex16 {
    use serde::{de, Deserialize, Deserializer, Serializer};

    pub fn serialize<S: Serializer>(v: &u64, s: S) -> Result<S::Ok, S::Error> {
        s.serialize_str(&format!("{v:016x}"))
    }

    pub fn deserialize<'de, D: Deserializer<'de>>(d: D) -> Result<u64, D::Error> {
        let text = String::deserialize(d)?;
        let ok = text.len() == 16 && text.bytes().all(|b| matches!(b, b'0'..=b'9' | b'a'..=b'f'));
        let bad = || {
            de::Error::custom(format!(
                "impronta «{text}» non valida: servono 16 cifre esadecimali minuscole"
            ))
        };
        if !ok {
            return Err(bad());
        }
        u64::from_str_radix(&text, 16).map_err(|_| bad())
    }
}

/// Configurazione di un joypad.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PadConfig {
    pub schema: u32,
    pub guid: String,
    pub name: String,
    pub shaping: ShapingConfig,
    pub buttons: ButtonMap,
    pub bench: Option<BenchPass>,
    /// I passi superati di una prova non finita; la prova intera salvata li toglie.
    pub steps: Option<BenchSteps>,
}

impl PadConfig {
    /// Valori predefiniti, senza prova al banco.
    pub fn defaults(guid: &str, name: &str) -> PadConfig {
        PadConfig {
            schema: SCHEMA,
            guid: guid.to_string(),
            name: name.to_string(),
            shaping: ShapingConfig::default(),
            buttons: default_map(),
            bench: None,
            steps: None,
        }
    }

    /// Quello che il runtime applica: la forma dei comandi e i gesti. La prova al banco e
    /// i passi salvati non cambiano come il joypad comanda il drone.
    pub fn controls(&self) -> (&ShapingConfig, &ButtonMap) {
        (&self.shaping, &self.buttons)
    }

    /// Vero se la prova al banco c'è, ha i conti dei tentativi (una prova dello schema 1 non
    /// li ha e non vale più), lo stesso [`SAFETY_REVISION`] e la stessa impronta, calcolata
    /// con `sdl_mapping` (la mappa che SDL dà ora per il joypad, mai vuota), e se la
    /// configurazione è valida: [`PadConfig::bench_invalid`] senza un perché.
    pub fn bench_valid(&self, sdl_mapping: &str) -> bool {
        self.bench_invalid(sdl_mapping).is_none()
    }

    /// Perché la prova al banco non vale con la mappa di SDL `sdl_mapping`, a parole; `None`
    /// se vale.
    pub fn bench_invalid(&self, sdl_mapping: &str) -> Option<String> {
        let Some(p) = &self.bench else {
            return Some(BENCH_NONE.to_owned());
        };
        let why = if sdl_mapping.trim().is_empty() {
            BENCH_NO_MAPPING
        } else if let Some(stale) = p.stale_reason() {
            stale
        } else if p.fingerprint != fingerprint(self, sdl_mapping) {
            BENCH_OTHER_CONFIG
        } else if !self.issues().is_empty() {
            BENCH_CONFIG_ISSUES
        } else {
            return None;
        };
        Some(why.to_owned())
    }

    /// I problemi della configurazione; vuoto se si può salvare e applicare così com'è.
    pub fn issues(&self) -> Vec<ConfigIssue> {
        let mut out = Vec::new();
        if self.schema != SCHEMA {
            out.push(ConfigIssue::WrongSchema(self.schema));
        }
        map_issues(&self.shaping.map, &mut out);
        for (i, cal) in self.shaping.cal.iter().enumerate() {
            cal_issues(PadAxis::ALL[i], cal, &mut out);
        }
        let s = &self.shaping;
        for (command, curve) in [
            ("beccheggio", &s.pitch),
            ("rollio", &s.roll),
            ("imbardata", &s.yaw),
        ] {
            deadzone_issues(command, &curve.dz, &mut out);
            in_range(
                format!("{command}: expo in Normale"),
                curve.expo_normal,
                0.0,
                EXPO_MAX,
                &mut out,
            );
            in_range(
                format!("{command}: expo in Cine"),
                curve.expo_cine,
                0.0,
                EXPO_MAX,
                &mut out,
            );
        }
        deadzone_issues("salita", &s.climb, &mut out);
        if let Some(n) = s.rest_noise {
            // Il rumore è un modulo, in unità grezze di SDL: fra 0 e la corsa intera.
            in_range("rumore a riposo".into(), n, 0.0, 2.0, &mut out);
        }
        out.extend(
            validate(&self.buttons)
                .into_iter()
                .map(ConfigIssue::Buttons),
        );
        if let Some(p) = self.bench.as_ref().filter(|p| !date_ok(&p.date)) {
            out.push(ConfigIssue::BadDate {
                what: BENCH_DATE,
                value: p.date.clone(),
            });
        }
        out
    }
}

/// Nome dell'asse in italiano.
pub fn axis_name(a: PadAxis) -> &'static str {
    match a {
        PadAxis::LeftX => "levetta sinistra orizzontale",
        PadAxis::LeftY => "levetta sinistra verticale",
        PadAxis::RightX => "levetta destra orizzontale",
        PadAxis::RightY => "levetta destra verticale",
        PadAxis::LeftTrigger => "grilletto sinistro",
        PadAxis::RightTrigger => "grilletto destro",
    }
}

/// Assi delle levette distinti per i quattro comandi.
fn map_issues(map: &AxisMap, out: &mut Vec<ConfigIssue>) {
    let sources = [
        ("beccheggio", map.pitch.axis),
        ("rollio", map.roll.axis),
        ("salita", map.climb.axis),
        ("imbardata", map.yaw.axis),
    ];
    for &(command, axis) in &sources {
        if !axis.is_stick() {
            out.push(ConfigIssue::TriggerOnStick { command, axis });
        }
    }
    for (i, &(first, a)) in sources.iter().enumerate() {
        for &(second, b) in &sources[i + 1..] {
            if a == b {
                out.push(ConfigIssue::SameAxis {
                    first,
                    second,
                    axis: a,
                });
            }
        }
    }
}

/// Calibrazione finita, fra −1 e 1, con il centro fra gli estremi e vicino allo zero, e una
/// corsa sufficiente per lato: `calibrate` terrebbe fermo in silenzio un lato rovesciato.
fn cal_issues(axis: PadAxis, cal: &AxisCal, out: &mut Vec<ConfigIssue>) {
    let values = [cal.center, cal.min, cal.max];
    if !values.iter().all(|v| v.is_finite()) {
        out.push(ConfigIssue::NotFinite {
            what: format!("calibrazione della {}", axis_name(axis)),
        });
    } else if !values.iter().all(|v| (-1.0..=1.0).contains(v)) {
        out.push(ConfigIssue::CalOutOfRange(axis));
    } else if !(cal.min < cal.center && cal.center < cal.max) {
        out.push(ConfigIssue::CalOrder(axis));
    } else if cal.center.abs() > CAL_CENTER_MAX {
        out.push(ConfigIssue::CalCenter(axis));
    } else if cal.max - cal.center < CAL_MIN_TRAVEL || cal.center - cal.min < CAL_MIN_TRAVEL {
        out.push(ConfigIssue::CalTravel(axis));
    }
}

fn deadzone_issues(command: &str, dz: &Deadzone, out: &mut Vec<ConfigIssue>) {
    in_range(
        format!("{command}: zona morta interna"),
        dz.inner,
        DZ_INNER_MIN,
        DZ_INNER_MAX,
        out,
    );
    in_range(
        format!("{command}: zona morta esterna"),
        dz.outer,
        DZ_OUTER_MIN,
        DZ_OUTER_MAX,
        out,
    );
}

/// Un valore finito fra `min` e `max`, estremi compresi.
fn in_range(what: String, value: f32, min: f32, max: f32, out: &mut Vec<ConfigIssue>) {
    if !value.is_finite() {
        out.push(ConfigIssue::NotFinite { what });
    } else if !(min..=max).contains(&value) {
        out.push(ConfigIssue::OutOfRange {
            what,
            value,
            min,
            max,
        });
    }
}

/// Codice dell'asse nell'impronta: fisso, non dipende dall'ordine dell'enum.
fn axis_code(a: PadAxis) -> u8 {
    match a {
        PadAxis::LeftX => 1,
        PadAxis::LeftY => 2,
        PadAxis::RightX => 3,
        PadAxis::RightY => 4,
        PadAxis::LeftTrigger => 5,
        PadAxis::RightTrigger => 6,
    }
}

/// Codice del pulsante nell'impronta: fisso, non dipende dall'ordine dell'enum.
fn button_code(b: PadButton) -> u8 {
    match b {
        PadButton::South => 1,
        PadButton::East => 2,
        PadButton::West => 3,
        PadButton::North => 4,
        PadButton::Back => 5,
        PadButton::Guide => 6,
        PadButton::Start => 7,
        PadButton::LeftStick => 8,
        PadButton::RightStick => 9,
        PadButton::LeftShoulder => 10,
        PadButton::RightShoulder => 11,
        PadButton::DpadUp => 12,
        PadButton::DpadDown => 13,
        PadButton::DpadLeft => 14,
        PadButton::DpadRight => 15,
        PadButton::Misc1 => 16,
        PadButton::Touchpad => 17,
        PadButton::LeftTrigger => 18,
        PadButton::RightTrigger => 19,
    }
}

/// Codice delle azioni della prova; `None` per le altre, che non sono nell'impronta.
fn pass_action_code(a: &Action) -> Option<u8> {
    match a {
        Action::Kill => Some(1),
        Action::ArmDisarm => Some(2),
        Action::Resume => Some(3),
        _ => None,
    }
}

/// Un gesto in quattro byte: azione, famiglia, pulsanti. La combinazione ha i pulsanti in
/// ordine di codice, così `Combo(a, b)` e `Combo(b, a)` sono la stessa voce.
fn gesture_entry(action: u8, g: &Gesture) -> [u8; 4] {
    match *g {
        Gesture::Press(b) => [action, 1, button_code(b), 0],
        Gesture::DoublePress(b) => [action, 2, button_code(b), 0],
        Gesture::Hold(b) => [action, 3, button_code(b), 0],
        Gesture::Combo(a, b) => {
            let (x, y) = (button_code(a), button_code(b));
            [action, 4, x.min(y), x.max(y)]
        }
    }
}

/// La codifica canonica su cui si calcola l'impronta, scritta a mano e infallibile:
///
/// 1. [`IMPRINT_FORMAT`];
/// 2. `I`, lunghezza del GUID in 8 byte little-endian, i suoi byte: la prova vale per quel
///    joypad per costruzione, non solo perché il file porta il GUID;
/// 3. `S`, lunghezza della mappa di SDL in 8 byte little-endian, i suoi byte UTF-8;
/// 4. `A`, poi per beccheggio, rollio, salita e imbardata, in quest'ordine: codice del
///    comando (1-4), codice dell'asse ([`axis_code`]), inversione (0 o 1);
/// 5. `G`, numero dei gesti in 8 byte little-endian, poi i gesti delle azioni della prova
///    ([`gesture_entry`]) in ordine crescente: l'ordine della mappa non conta.
///
/// Niente virgola mobile. Cambiare la codifica annulla tutte le prove salvate: si fa solo
/// alzando [`SAFETY_REVISION`] e il numero di [`IMPRINT_FORMAT`].
fn imprint_bytes(c: &PadConfig, sdl_mapping: &str) -> Vec<u8> {
    let mut out = IMPRINT_FORMAT.to_vec();
    out.push(b'I');
    out.extend((c.guid.len() as u64).to_le_bytes());
    out.extend(c.guid.as_bytes());
    out.push(b'S');
    out.extend((sdl_mapping.len() as u64).to_le_bytes());
    out.extend(sdl_mapping.as_bytes());
    out.push(b'A');
    let m = &c.shaping.map;
    for (code, src) in [(1u8, m.pitch), (2, m.roll), (3, m.climb), (4, m.yaw)] {
        out.extend([code, axis_code(src.axis), u8::from(src.invert)]);
    }
    let mut entries: Vec<[u8; 4]> = c
        .buttons
        .bindings
        .iter()
        .filter_map(|b| pass_action_code(&b.action).map(|a| gesture_entry(a, &b.gesture)))
        .collect();
    entries.sort_unstable();
    out.push(b'G');
    out.extend((entries.len() as u64).to_le_bytes());
    for e in entries {
        out.extend(e);
    }
    out
}

/// Impronta della prova al banco: FNV-1a a 64 bit sulla codifica di [`imprint_bytes`] (GUID
/// del joypad, mappa di SDL del joypad, mappa degli assi, gesti di «Spegni i motori», «Arma /
/// disarma» e «Riprendi il comando»).
pub fn fingerprint(c: &PadConfig, sdl_mapping: &str) -> u64 {
    fnv1a(&imprint_bytes(c, sdl_mapping))
}

/// FNV-1a a 64 bit.
fn fnv1a(bytes: &[u8]) -> u64 {
    bytes.iter().fold(0xcbf2_9ce4_8422_2325, |h, &b| {
        (h ^ u64::from(b)).wrapping_mul(0x0000_0100_0000_01b3)
    })
}

/// Fatti dell'installazione che G-Controller non può leggere e che l'utente conferma.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct InstallFacts {
    /// Data della conferma del risparmio energetico del Wi-Fi spento sul Pi, `AAAA-MM-GG`.
    pub pi_wifi_powersave_off: Option<String>,
}

impl InstallFacts {
    /// I problemi dei fatti; vuoto se vanno bene.
    pub fn issues(&self) -> Vec<ConfigIssue> {
        match &self.pi_wifi_powersave_off {
            Some(d) if !date_ok(d) => vec![ConfigIssue::BadDate {
                what: "conferma del Wi-Fi del Pi",
                value: d.clone(),
            }],
            _ => Vec::new(),
        }
    }
}

/// Vero per una data vera nella forma `AAAA-MM-GG`.
fn date_ok(s: &str) -> bool {
    let b = s.as_bytes();
    if b.len() != 10 || b[4] != b'-' || b[7] != b'-' {
        return false;
    }
    let num = |r: std::ops::Range<usize>| -> Option<u32> {
        let part = s.get(r)?;
        if part.bytes().all(|c| c.is_ascii_digit()) {
            part.parse().ok()
        } else {
            None
        }
    };
    let (Some(y), Some(m), Some(d)) = (num(0..4), num(5..7), num(8..10)) else {
        return false;
    };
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

/// Un problema di una configurazione: una configurazione con problemi non si salva e non
/// si carica.
#[derive(Debug, Clone, PartialEq)]
pub enum ConfigIssue {
    /// Lo schema non è [`SCHEMA`].
    WrongSchema(u32),
    /// Un numero NaN o infinito.
    NotFinite { what: String },
    /// Un numero fuori dai limiti della procedura.
    OutOfRange {
        what: String,
        value: f32,
        min: f32,
        max: f32,
    },
    /// Un comando su un grilletto.
    TriggerOnStick {
        command: &'static str,
        axis: PadAxis,
    },
    /// Due comandi sullo stesso asse.
    SameAxis {
        first: &'static str,
        second: &'static str,
        axis: PadAxis,
    },
    /// Calibrazione fuori da −1…1.
    CalOutOfRange(PadAxis),
    /// Calibrazione con il centro non strettamente fra minimo e massimo.
    CalOrder(PadAxis),
    /// Calibrazione con il centro più lontano di [`CAL_CENTER_MAX`] dallo zero.
    CalCenter(PadAxis),
    /// Calibrazione con un lato più corto di [`CAL_MIN_TRAVEL`].
    CalTravel(PadAxis),
    /// Un problema della mappa dei pulsanti.
    Buttons(MapIssue),
    /// Una data che non è una data vera nella forma `AAAA-MM-GG`.
    BadDate { what: &'static str, value: String },
    /// Una prova al banco da salvare senza i conti dei tentativi per passo (m-7 del task 25):
    /// sarebbe subito non valida ([`BENCH_WITHOUT_ATTEMPTS`]).
    NoAttempts,
}

impl ConfigIssue {
    /// Il problema in italiano.
    pub fn text(&self) -> String {
        match self {
            ConfigIssue::WrongSchema(n) => format!("schema {n} non previsto (serve {SCHEMA})"),
            ConfigIssue::NotFinite { what } => format!("{what} non è un numero finito"),
            ConfigIssue::OutOfRange {
                what,
                value,
                min,
                max,
            } => format!(
                "{what} vale {}, fuori da {}…{}",
                it_num(*value),
                it_num(*min),
                it_num(*max)
            ),
            ConfigIssue::TriggerOnStick { command, axis } => {
                format!("{command}: il {} non può fare da levetta", axis_name(*axis))
            }
            ConfigIssue::SameAxis {
                first,
                second,
                axis,
            } => format!(
                "{first} e {second} usano lo stesso asse: {}",
                axis_name(*axis)
            ),
            ConfigIssue::CalOutOfRange(a) => format!(
                "calibrazione della {}: i valori stanno fra −1 e 1",
                axis_name(*a)
            ),
            ConfigIssue::CalOrder(a) => format!(
                "calibrazione della {}: il centro deve stare fra il minimo e il massimo",
                axis_name(*a)
            ),
            ConfigIssue::CalCenter(a) => format!(
                "calibrazione della {}: il centro deve stare entro ±{} (scelta della \
                 procedura); rifai la calibrazione con la levetta lasciata andare",
                axis_name(*a),
                it_num(CAL_CENTER_MAX)
            ),
            ConfigIssue::CalTravel(a) => format!(
                "calibrazione della {}: ogni lato deve avere almeno {} di corsa (scelta della \
                 procedura); rifai la calibrazione muovendo la levetta fino in fondo",
                axis_name(*a),
                it_num(CAL_MIN_TRAVEL)
            ),
            ConfigIssue::Buttons(i) => i.text(),
            ConfigIssue::BadDate { what, value } => {
                format!("{what}: «{value}» non è una data AAAA-MM-GG")
            }
            ConfigIssue::NoAttempts => {
                "la prova al banco non ha i conti dei tentativi per passo".to_owned()
            }
        }
    }
}

/// I problemi in una riga.
fn issues_text(issues: &[ConfigIssue]) -> String {
    issues
        .iter()
        .map(ConfigIssue::text)
        .collect::<Vec<_>>()
        .join("; ")
}

/// Errori della configurazione.
#[derive(Debug, Clone, PartialEq)]
pub enum ConfigError {
    /// Il GUID non è di 32 cifre esadecimali minuscole.
    BadGuid(String),
    /// Il file del joypad non si legge o non è valido: non se ne applica niente, a ogni
    /// `load`, finché l'utente non sceglie [`PadStore::set_aside_and_reset`]; `save` non lo
    /// sovrascrive.
    Unreadable { reason: String },
    /// Il file del joypad è di uno schema più recente: resta com'è e `save` non lo sovrascrive.
    NewerSchema(u32),
    /// `installazione.toml` non si legge o non è valido: nessuna conferma vale.
    InstallUnreadable { reason: String },
    /// Valori con problemi: non si scrive niente.
    Invalid(Vec<ConfigIssue>),
    /// La mappa di SDL del joypad è vuota: la prova non si registra.
    NoSdlMapping,
    /// La traduzione in TOML non è riuscita o non si rilegge identica: non si scrive niente.
    Encode(String),
    /// Errore del disco.
    Io(String),
    /// La scheda è armata o d'armamento ignoto: il runtime non cambia la configurazione.
    Armed,
    /// Il thread del pilota è fermo per un errore interno (`PilotStatus::fault`): lo stato
    /// d'armamento non si legge più, e la configurazione non si cambia.
    PilotStopped,
    /// Il joypad è attivato (volo o banco): la configurazione che il flusso usa non si
    /// cambia mentre si manda (`PilotHandle::save_config`).
    Active,
    /// La prova al banco non si registra, con il motivo (`bench::can_record_pass`: mai
    /// quella fatta con la SITL).
    NotRecordable(&'static str),
}

impl fmt::Display for ConfigError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            ConfigError::BadGuid(g) => write!(
                f,
                "GUID del joypad non valido: «{g}» (servono 32 cifre esadecimali minuscole)"
            ),
            ConfigError::Unreadable { reason } => write!(
                f,
                "configurazione del joypad illeggibile: {reason}. Il joypad resta spento e il \
                 file resta com'è finché non scegli «Riparti dai valori predefiniti», che lo \
                 conserva in una copia"
            ),
            ConfigError::NewerSchema(n) => write!(
                f,
                "configurazione del joypad scritta da una versione più recente di G-Controller \
                 (schema {n}, questa versione legge lo schema {SCHEMA}): il file resta com'è e \
                 non si sovrascrive"
            ),
            ConfigError::InstallUnreadable { reason } => write!(
                f,
                "fatti dell'installazione illeggibili: {reason}. Le conferme valgono come non \
                 date: confermale di nuovo"
            ),
            ConfigError::Invalid(issues) => {
                write!(f, "valori non validi: {}", issues_text(issues))
            }
            ConfigError::NoSdlMapping => write!(
                f,
                "il joypad non ha una mappa di SDL valida (il motivo è nell'avviso del lettore \
                 del joypad): la prova al banco non si registra e non si riconosce"
            ),
            ConfigError::Encode(e) => write!(
                f,
                "errore interno nella scrittura della configurazione: {e}; non si è scritto niente"
            ),
            ConfigError::Io(e) => write!(f, "errore del disco: {e}"),
            ConfigError::Armed => write!(
                f,
                "il drone è armato o il suo stato non è noto: disarma prima di cambiare la \
                 configurazione del joypad"
            ),
            ConfigError::PilotStopped => write!(
                f,
                "il thread del pilota è fermo per un errore interno: la configurazione del \
                 joypad non si cambia finché G-Controller non riparte"
            ),
            ConfigError::Active => write!(
                f,
                "il joypad è attivato: disattivalo per cambiare la configurazione"
            ),
            ConfigError::NotRecordable(why) => {
                write!(f, "la prova al banco non si registra: {why}")
            }
        }
    }
}

impl std::error::Error for ConfigError {}

/// Vero se il GUID è di 32 cifre esadecimali minuscole: solo così diventa un nome di file.
fn guid_ok(guid: &str) -> bool {
    guid.len() == 32 && guid.bytes().all(|b| matches!(b, b'0'..=b'9' | b'a'..=b'f'))
}

/// Dove stanno le configurazioni.
#[derive(Debug, Clone, PartialEq)]
enum Backend {
    /// Legge e scrive su disco.
    Disk(PathBuf),
    /// Legge dal disco, scrive in memoria (`--sim`).
    ReadOnly(PathBuf),
    /// Solo in memoria.
    Memory,
}

/// Perché un file di configurazione si rifiuta.
enum Refused {
    /// Schema più recente: il file resta com'è.
    Newer(u32),
    /// Illeggibile o non valido, con il motivo.
    Bad(String),
}

impl From<Refused> for ConfigError {
    fn from(r: Refused) -> ConfigError {
        match r {
            Refused::Newer(n) => ConfigError::NewerSchema(n),
            Refused::Bad(reason) => ConfigError::Unreadable { reason },
        }
    }
}

/// Archivio delle configurazioni dei joypad e dei fatti dell'installazione.
#[derive(Debug)]
pub struct PadStore {
    backend: Backend,
    /// Ciò che si è salvato in memoria (archivi in sola lettura o in memoria).
    pads: HashMap<String, PadConfig>,
    /// GUID il cui file su disco l'archivio in sola lettura non guarda più, dopo
    /// [`PadStore::set_aside_and_reset`].
    reset: HashSet<String>,
    install: Option<InstallFacts>,
}

impl PadStore {
    /// Legge e scrive nella cartella `dir`. All'apertura toglie gli avanzi dei `.tmp` di
    /// scritture interrotte di questo archivio (solo i nomi che fa [`write_atomic`]); uno che
    /// non si toglie resta e non dà fastidio, perché ogni scrittura prende un nome libero.
    ///
    /// Presume una sola istanza di G-Controller per cartella (vedi la documentazione del
    /// modulo): aperto mentre un'altra istanza scrive, le toglie il `.tmp`, e quel salvataggio
    /// fallisce con `Io` lasciando intatto il file vecchio.
    pub fn on_disk(dir: PathBuf) -> PadStore {
        remove_orphan_tmps(&dir);
        Self::with(Backend::Disk(dir))
    }

    /// Legge dalla cartella `dir`, scrive in memoria: il disco non cambia mai (`--sim`).
    pub fn read_only(dir: PathBuf) -> PadStore {
        Self::with(Backend::ReadOnly(dir))
    }

    /// Solo in memoria.
    pub fn in_memory() -> PadStore {
        Self::with(Backend::Memory)
    }

    fn with(backend: Backend) -> PadStore {
        PadStore {
            backend,
            pads: HashMap::new(),
            reset: HashSet::new(),
            install: None,
        }
    }

    /// `%APPDATA%\G-Controller\joypad`; `None` senza `APPDATA`.
    pub fn default_dir() -> Option<PathBuf> {
        std::env::var_os("APPDATA").map(|d| PathBuf::from(d).join("G-Controller").join("joypad"))
    }

    /// Il file del joypad `guid`, se l'archivio lo guarda.
    fn pad_file(&self, guid: &str) -> Option<PathBuf> {
        match &self.backend {
            Backend::Disk(d) => Some(d.join(format!("{guid}.toml"))),
            Backend::ReadOnly(d) if !self.reset.contains(guid) => {
                Some(d.join(format!("{guid}.toml")))
            }
            Backend::ReadOnly(_) | Backend::Memory => None,
        }
    }

    /// Ciò che il disco dice del joypad `guid`: `None` se il file non c'è.
    fn on_disk_config(&self, guid: &str) -> Result<Option<PadConfig>, ConfigError> {
        let Some(path) = self.pad_file(guid) else {
            return Ok(None);
        };
        let bytes = match fs::read(&path) {
            Ok(b) => b,
            Err(e) if e.kind() == io::ErrorKind::NotFound => return Ok(None),
            Err(e) => return Err(io_error(&path, &e)),
        };
        Ok(Some(decode(&bytes, guid)?))
    }

    /// La configurazione del joypad `guid`: i valori predefiniti, senza prova, solo se il file
    /// non c'è. Un file illeggibile o non valido dà `Unreadable` a ogni chiamata e non si
    /// tocca; uno di uno schema più recente dà `NewerSchema` e resta com'è.
    pub fn load(&mut self, guid: &str, name: &str) -> Result<PadConfig, ConfigError> {
        if !guid_ok(guid) {
            return Err(ConfigError::BadGuid(guid.to_string()));
        }
        if let Some(c) = self.pads.get(guid) {
            return Ok(c.clone());
        }
        Ok(self
            .on_disk_config(guid)?
            .unwrap_or_else(|| PadConfig::defaults(guid, name)))
    }

    /// Salva la configurazione, se è valida e se il file presente si può sostituire: uno
    /// illeggibile, di uno schema più recente o che non si riesce a leggere non si sovrascrive
    /// mai (prima [`PadStore::set_aside_and_reset`]). Su disco in modo atomico.
    pub fn save(&mut self, c: &PadConfig) -> Result<(), ConfigError> {
        if !guid_ok(&c.guid) {
            return Err(ConfigError::BadGuid(c.guid.clone()));
        }
        let issues = c.issues();
        if !issues.is_empty() {
            return Err(ConfigError::Invalid(issues));
        }
        self.on_disk_config(&c.guid)?;
        let Backend::Disk(dir) = &self.backend else {
            self.pads.insert(c.guid.clone(), c.clone());
            return Ok(());
        };
        let text = encode(c)?;
        write_atomic(dir, &format!("{}.toml", c.guid), &text, &TMP_COUNTER)
    }

    /// Riparte dai valori predefiniti per il joypad `guid`, su comando dell'utente: il file
    /// presente va in una copia numerata `<guid>.toml.<n>.bak` che non sostituisce mai una
    /// copia già presente, e il file sparisce. Dà il percorso della copia; `None` se non c'era
    /// un file o se l'archivio non scrive sul disco (in sola lettura il file resta, ma
    /// l'archivio non lo guarda più).
    ///
    /// Un file di uno schema più recente dà `NewerSchema` e non si tocca, in nessun archivio:
    /// lo rilegge la versione di G-Controller che l'ha scritto. Un file valido si mette da
    /// parte come uno illeggibile, prova al banco compresa (resta nella copia): è un comando
    /// esplicito, anche se l'interfaccia offre il pulsante solo per il file illeggibile.
    pub fn set_aside_and_reset(&mut self, guid: &str) -> Result<Option<PathBuf>, ConfigError> {
        if !guid_ok(guid) {
            return Err(ConfigError::BadGuid(guid.to_string()));
        }
        let present = match self.pad_file(guid) {
            None => None,
            Some(path) => match fs::read(&path) {
                Ok(bytes) => Some((path, bytes)),
                Err(e) if e.kind() == io::ErrorKind::NotFound => None,
                Err(e) => return Err(io_error(&path, &e)),
            },
        };
        if let Some((_, bytes)) = &present {
            if let Err(Refused::Newer(n)) = decode(bytes, guid) {
                return Err(ConfigError::NewerSchema(n));
            }
        }
        self.pads.remove(guid);
        let dir = match &self.backend {
            Backend::Disk(d) => d.clone(),
            Backend::ReadOnly(_) => {
                self.reset.insert(guid.to_string());
                return Ok(None);
            }
            Backend::Memory => return Ok(None),
        };
        let Some((path, bytes)) = present else {
            return Ok(None);
        };
        let backup = write_new_backup(&dir, guid, BACKUP_MAX, |f| {
            f.write_all(&bytes)?;
            f.sync_all()
        })?;
        fs::remove_file(&path).map_err(|e| {
            ConfigError::Io(format!(
                "{}: copia fatta in {}, ma il file non si toglie: {e}",
                path.display(),
                backup.display()
            ))
        })?;
        Ok(Some(backup))
    }

    /// I fatti dell'installazione: quelli predefiniti (niente confermato) se il file non c'è.
    /// Un file illeggibile, con chiavi sconosciute o con una data non vera dà
    /// `InstallUnreadable`: chi chiama lo considera «niente confermato» e mostra il motivo.
    pub fn install(&mut self) -> Result<InstallFacts, ConfigError> {
        if let Some(f) = &self.install {
            return Ok(f.clone());
        }
        let dir = match &self.backend {
            Backend::Disk(d) | Backend::ReadOnly(d) => d,
            Backend::Memory => return Ok(InstallFacts::default()),
        };
        let path = dir.join(INSTALL_FILE);
        let bytes = match fs::read(&path) {
            Ok(b) => b,
            Err(e) if e.kind() == io::ErrorKind::NotFound => return Ok(InstallFacts::default()),
            Err(e) => return Err(io_error(&path, &e)),
        };
        let bad = |reason: String| ConfigError::InstallUnreadable { reason };
        let text = std::str::from_utf8(&bytes)
            .map_err(|_| bad("il file non è testo UTF-8".into()))?
            .replace("\r\n", "\n");
        let f: InstallFacts = toml::from_str(&text).map_err(|e| bad(toml_reason(&text, &e)))?;
        let issues = f.issues();
        if !issues.is_empty() {
            return Err(bad(issues_text(&issues)));
        }
        Ok(f)
    }

    /// Salva i fatti dell'installazione, se la data è vera; su disco in modo atomico.
    pub fn save_install(&mut self, f: &InstallFacts) -> Result<(), ConfigError> {
        let issues = f.issues();
        if !issues.is_empty() {
            return Err(ConfigError::Invalid(issues));
        }
        let Backend::Disk(dir) = &self.backend else {
            self.install = Some(f.clone());
            return Ok(());
        };
        let text = toml::to_string(f).map_err(|e| ConfigError::Encode(e.to_string()))?;
        write_atomic(dir, INSTALL_FILE, &text, &TMP_COUNTER)
    }
}

/// Il testo del file di configurazione, con la tabella finale; si rilegge identico.
fn encode(c: &PadConfig) -> Result<String, ConfigError> {
    let body = toml::to_string(c).map_err(|e| ConfigError::Encode(e.to_string()))?;
    let text = format!("{}{END_MARKER}\n", body.trim_end());
    match decode(text.as_bytes(), &c.guid) {
        Ok(back) if back == *c => Ok(text),
        _ => Err(ConfigError::Encode(
            "la configurazione tradotta in TOML non si rilegge identica".into(),
        )),
    }
}

/// Legge un file di configurazione: tutto o niente.
fn decode(bytes: &[u8], guid: &str) -> Result<PadConfig, Refused> {
    let text = std::str::from_utf8(bytes)
        .map_err(|_| Refused::Bad("il file non è testo UTF-8".into()))?
        .replace("\r\n", "\n");
    // Prima lo schema, con una lettura che non conosce i campi: un file più recente può
    // averne altri, e va rifiutato come più recente, non come guasto.
    let table: toml::Table =
        toml::from_str(&text).map_err(|e| Refused::Bad(toml_reason(&text, &e)))?;
    let schema = match table.get("schema") {
        Some(toml::Value::Integer(n)) => *n,
        Some(_) => return Err(Refused::Bad("«schema» non è un numero intero".into())),
        None => return Err(Refused::Bad("manca «schema»".into())),
    };
    if schema > i64::from(SCHEMA) {
        return Err(Refused::Newer(u32::try_from(schema).unwrap_or(u32::MAX)));
    }
    let before_attempts = schema == i64::from(SCHEMA_BEFORE_ATTEMPTS);
    let before_steps = before_attempts || schema == i64::from(SCHEMA_BEFORE_STEPS);
    if schema < i64::from(SCHEMA_BEFORE_ATTEMPTS) {
        return Err(Refused::Bad(format!(
            "schema {schema} non previsto (serve {SCHEMA})"
        )));
    }
    let body = text.trim_end().strip_suffix(END_MARKER).ok_or_else(|| {
        Refused::Bad("il file è incompleto: non finisce con [fine] e «completo = true»".into())
    })?;
    // I conti dei tentativi della prova: obbligatori nello schema 2, assenti nell'1.
    let attempts = table
        .get("bench")
        .and_then(toml::Value::as_table)
        .map(|b| b.contains_key("attempts"));
    match (before_attempts, attempts) {
        (false, Some(false)) => {
            return Err(Refused::Bad(
                "la prova al banco non ha i conti dei tentativi («attempts»)".into(),
            ))
        }
        (true, Some(true)) => {
            return Err(Refused::Bad(format!(
                "«attempts» nella prova al banco di un file dello schema \
                 {SCHEMA_BEFORE_ATTEMPTS}, che non li ha"
            )))
        }
        _ => {}
    }
    if before_steps && table.contains_key("steps") {
        return Err(Refused::Bad(format!(
            "«steps» in un file dello schema {schema}, che non li ha"
        )));
    }
    let mut c: PadConfig = toml::from_str(body).map_err(|e| Refused::Bad(toml_reason(body, &e)))?;
    if before_steps {
        // Letto, vale come lo schema di adesso: `save` lo riscrive nello schema 3.
        c.schema = SCHEMA;
    }
    if c.guid != guid {
        return Err(Refused::Bad(format!(
            "il file è del joypad {}, non di {guid}",
            c.guid
        )));
    }
    let issues = c.issues();
    if !issues.is_empty() {
        return Err(Refused::Bad(issues_text(&issues)));
    }
    Ok(c)
}

/// L'errore del lettore TOML, con il numero di riga quando c'è; il messaggio del lettore
/// (in inglese) resta come dettaglio.
fn toml_reason(text: &str, e: &toml::de::Error) -> String {
    let detail = e.message().trim();
    match e.span() {
        Some(span) => {
            let line = text
                .get(..span.start)
                .map_or(0, |s| s.matches('\n').count())
                + 1;
            format!("errore alla riga {line} (dettaglio del lettore TOML: {detail})")
        }
        None => format!("contenuto non valido (dettaglio del lettore TOML: {detail})"),
    }
}

fn io_error(path: &Path, e: &io::Error) -> ConfigError {
    ConfigError::Io(format!("{}: {e}", path.display()))
}

/// Crea la prima copia `<guid>.toml.<n>.bak` che non c'è ancora (`n` fino a `max`), in modo
/// esclusivo: una copia già presente non si sostituisce mai. `write` la riempie e la porta sul
/// disco; se non ci riesce la copia a metà si toglie, così non resta una copia rotta accanto
/// a quelle buone.
fn write_new_backup(
    dir: &Path,
    guid: &str,
    max: u32,
    write: impl FnOnce(&mut fs::File) -> io::Result<()>,
) -> Result<PathBuf, ConfigError> {
    for n in 1..=max {
        let path = dir.join(format!("{guid}.toml.{n}.bak"));
        let file = fs::OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(&path);
        let mut file = match file {
            Ok(f) => f,
            Err(e) if e.kind() == io::ErrorKind::AlreadyExists => continue,
            Err(e) => return Err(io_error(&path, &e)),
        };
        let written = write(&mut file);
        drop(file);
        return match written {
            Ok(()) => Ok(path),
            Err(e) => {
                let _ = fs::remove_file(&path);
                Err(io_error(&path, &e))
            }
        };
    }
    Err(ConfigError::Io(format!(
        "{}: ci sono già {max} copie di {guid}.toml; toglile prima di ripartire",
        dir.display()
    )))
}

/// Contatore dei file temporanei di questo processo, che gli archivi passano a [write_atomic].
static TMP_COUNTER: AtomicU64 = AtomicU64::new(0);

/// Vero per i file di arrivo dei `.tmp` che fa [`write_atomic`] in questo archivio:
/// `<guid>.toml` o `installazione.toml`.
fn is_own_target(target: &str) -> bool {
    target == INSTALL_FILE || target.strip_suffix(".toml").is_some_and(guid_ok)
}

/// Toglie dalla cartella gli avanzi dei `.tmp` di [`write_atomic`] di questo archivio
/// ([`fsutil::remove_orphan_tmps`]); gli altri file restano.
fn remove_orphan_tmps(dir: &Path) {
    fsutil::remove_orphan_tmps(dir, is_own_target);
}

/// Scrive `text` in `<dir>/<name>` con [`crate::fsutil::write_atomic`]: chi legge trova il
/// file vecchio o quello nuovo, mai uno a metà, e due scritture non usano mai lo stesso
/// `.tmp`. `counter` dà i numeri dei `.tmp`: gli archivi passano [`TMP_COUNTER`], i test un
/// contatore loro.
fn write_atomic(
    dir: &Path,
    name: &str,
    text: &str,
    counter: &AtomicU64,
) -> Result<(), ConfigError> {
    fsutil::write_atomic(dir, name, text.as_bytes(), counter)
        .map_err(|e| ConfigError::Io(e.to_string()))
}

#[cfg(test)]
mod tests {
    use std::fs;
    use std::path::{Path, PathBuf};
    use std::sync::atomic::{AtomicU32, AtomicU64, Ordering};

    use crate::fsutil::TMP_ATTEMPTS;

    use super::*;
    use crate::pilot::shaping::{AxisCal, DZ_INNER_MAX, DZ_OUTER_MIN, EXPO_MAX};
    use crate::pilot::{AuxPosition, Binding, FlightMode};

    const G1: &str = "030000005e040000e002000000007801";
    const G2: &str = "050000005e040000e002000000007801";
    /// Una mappa di SDL come la dà `SDL_GetGamepadMapping`.
    const MAPPA: &str = "030000005e040000e002000000007801,Xbox Wireless Controller,\
                         a:b0,b:b1,back:b6,leftx:a0,lefty:a1,rightx:a3,righty:a4,platform:Windows,";

    static CONTATORE: AtomicU32 = AtomicU32::new(0);

    /// Cartella di prova sotto `temp_dir`, con il pid e un contatore nel nome; si toglie
    /// alla fine del test.
    struct Cartella(PathBuf);

    impl Cartella {
        fn nuova() -> Cartella {
            let n = CONTATORE.fetch_add(1, Ordering::SeqCst);
            let p =
                std::env::temp_dir().join(format!("gc-core-pad-config-{}-{n}", std::process::id()));
            let _ = fs::remove_dir_all(&p);
            fs::create_dir_all(&p).expect("cartella di prova");
            Cartella(p)
        }

        fn path(&self) -> PathBuf {
            self.0.clone()
        }

        fn file(&self, nome: &str) -> PathBuf {
            self.0.join(nome)
        }

        /// Nomi dei file nella cartella, in ordine.
        fn nomi(&self) -> Vec<String> {
            let mut v: Vec<String> = fs::read_dir(&self.0)
                .expect("lettura della cartella")
                .map(|e| e.expect("voce").file_name().to_string_lossy().into_owned())
                .collect();
            v.sort();
            v
        }

        fn scrivi(&self, nome: &str, testo: impl AsRef<[u8]>) {
            fs::write(self.file(nome), testo).expect("scrittura");
        }
    }

    impl Drop for Cartella {
        fn drop(&mut self) {
            let _ = fs::remove_dir_all(&self.0);
        }
    }

    fn toml_of(g: &str) -> String {
        format!("{g}.toml")
    }

    fn bak_of(g: &str, n: u32) -> String {
        format!("{g}.toml.{n}.bak")
    }

    fn fatti() -> PassFacts {
        PassFacts {
            date: "2026-12-01".into(),
            gc_version: "0.1.0".into(),
            sdl_version: "3.2.0".into(),
            board: "FC_RPi3".into(),
            measures: vec![
                Measure {
                    what: "silenzio".into(),
                    ms: 412,
                },
                Measure {
                    what: "spegni i motori".into(),
                    ms: 1_034,
                },
            ],
            attempts: vec![
                StepAttempts {
                    step: "Joypad spento".into(),
                    discarded: 2,
                    failures: 1,
                },
                StepAttempts {
                    step: "Spegni i motori".into(),
                    discarded: 0,
                    failures: 0,
                },
            ],
        }
    }

    /// Configurazione con valori non predefiniti e una prova valida.
    fn provata(guid: &str) -> PadConfig {
        let mut c = PadConfig::defaults(guid, "Xbox Wireless Controller");
        c.shaping.pitch.expo_normal = 0.45;
        c.shaping.yaw.dz.inner = 0.07;
        c.shaping.cal[1] = AxisCal {
            center: 0.031,
            min: -0.97,
            max: 0.99,
        };
        c.shaping.lowpass = true;
        c.bench = Some(BenchPass::for_config(&c, MAPPA, fatti()).expect("prova"));
        c
    }

    /// Una prova con l'impronta scelta dal test (solo il modulo la può costruire così).
    fn con_impronta(guid: &str, fp: u64) -> PadConfig {
        let mut c = provata(guid);
        if let Some(p) = c.bench.as_mut() {
            p.fingerprint = fp;
        }
        c
    }

    /// Il testo come lo scrive `save`, senza passare dal cancello.
    fn testo(c: &PadConfig) -> String {
        format!(
            "{}{END_MARKER}\n",
            toml::to_string(c).expect("TOML di prova").trim_end()
        )
    }

    fn unreadable(r: Result<PadConfig, ConfigError>) -> String {
        match r {
            Err(ConfigError::Unreadable { reason }) => reason,
            other => panic!("atteso Unreadable, avuto {other:?}"),
        }
    }

    fn invalid(r: Result<(), ConfigError>) -> Vec<ConfigIssue> {
        match r {
            Err(ConfigError::Invalid(v)) => v,
            other => panic!("atteso Invalid, avuto {other:?}"),
        }
    }

    fn read(p: &Path) -> Vec<u8> {
        fs::read(p).expect("lettura del file")
    }

    #[test]
    fn missing_file_gives_defaults_without_bench_pass() {
        let d = Cartella::nuova();
        let mut s = PadStore::on_disk(d.path());
        let c = s.load(G1, "Pad").expect("valori predefiniti");
        assert_eq!(c, PadConfig::defaults(G1, "Pad"));
        assert_eq!(c.bench, None);
        assert!(!c.bench_valid(MAPPA));
        assert!(c.issues().is_empty(), "{:?}", c.issues());
        assert!(d.nomi().is_empty(), "load non scrive: {:?}", d.nomi());
        // Neanche una cartella che non c'è è un errore.
        let mut s = PadStore::on_disk(d.file("manca"));
        assert_eq!(s.load(G1, "Pad"), Ok(PadConfig::defaults(G1, "Pad")));
    }

    #[test]
    fn save_then_load_roundtrip() {
        let d = Cartella::nuova();
        let c = provata(G1);
        let mut s = PadStore::on_disk(d.path());
        s.save(&c).expect("salvataggio");
        assert_eq!(d.nomi(), vec![toml_of(G1)], "niente file .tmp lasciati");
        assert_eq!(s.load(G1, "altro nome"), Ok(c.clone()));
        let letto = PadStore::on_disk(d.path())
            .load(G1, "altro nome")
            .expect("rilettura");
        assert_eq!(letto, c);
        assert!(letto.bench_valid(MAPPA));
    }

    #[test]
    fn fingerprints_of_every_size_survive_the_disk() {
        let d = Cartella::nuova();
        let mut s = PadStore::on_disk(d.path());
        let mut impronte = vec![0, 1, 1 << 63, u64::MAX, u64::MAX - 1, 0x0123_4567_89ab_cdef];
        // E impronte calcolate: mappe di SDL diverse e gesti diversi.
        for i in 0..16 {
            let mut c = provata(G1);
            if i % 2 == 1 {
                for b in c.buttons.bindings.iter_mut() {
                    if b.action == Action::Kill {
                        b.gesture = Gesture::Combo(PadButton::LeftStick, PadButton::RightStick);
                    }
                }
            }
            impronte.push(fingerprint(&c, &format!("{MAPPA}{i}")));
        }
        assert!(impronte.iter().any(|f| f >> 63 == 1), "serve il bit alto");
        for fp in impronte {
            let c = con_impronta(G1, fp);
            s.save(&c).expect("salvataggio");
            let scritto = String::from_utf8(read(&d.file(&toml_of(G1)))).expect("UTF-8");
            assert!(
                scritto.contains(&format!("fingerprint = \"{fp:016x}\"")),
                "{scritto}"
            );
            let letto = PadStore::on_disk(d.path())
                .load(G1, "Pad")
                .expect("rilettura");
            assert_eq!(letto.bench.map(|p| p.fingerprint()), Some(fp));
        }
    }

    #[test]
    fn malformed_fingerprints_are_refused() {
        let buono = testo(&con_impronta(G1, 0xabcdef0123456789));
        let giusto = "fingerprint = \"abcdef0123456789\"";
        assert!(buono.contains(giusto), "{buono}");
        let cattivi = [
            "fingerprint = \"abcdef012345678\"",
            "fingerprint = \"abcdef01234567890\"",
            "fingerprint = \"ABCDEF0123456789\"",
            "fingerprint = \"abcdef012345678g\"",
            "fingerprint = \"+bcdef0123456789\"",
            "fingerprint = \"\"",
            "fingerprint = 12",
        ];
        for cattivo in cattivi {
            let d = Cartella::nuova();
            d.scrivi(&toml_of(G1), buono.replace(giusto, cattivo));
            let reason = unreadable(PadStore::on_disk(d.path()).load(G1, "Pad"));
            assert!(reason.contains("riga"), "{cattivo}: {reason}");
        }
    }

    #[test]
    fn floats_are_written_short() {
        let d = Cartella::nuova();
        let mut s = PadStore::on_disk(d.path());
        s.save(&provata(G1)).expect("salvataggio");
        let scritto = String::from_utf8(read(&d.file(&toml_of(G1)))).expect("UTF-8");
        for atteso in [
            "expo_normal = 0.45",
            "inner = 0.07",
            "center = 0.031",
            "min = -0.97",
            "inner = 0.15",
        ] {
            assert!(
                scritto.contains(&format!("{atteso}\n")),
                "{atteso}: {scritto}"
            );
        }
        assert!(!scritto.contains("0.4499"), "{scritto}");
    }

    #[test]
    fn written_file_ends_with_the_marker() {
        let d = Cartella::nuova();
        let mut s = PadStore::on_disk(d.path());
        s.save(&provata(G1)).expect("salvataggio");
        let scritto = String::from_utf8(read(&d.file(&toml_of(G1)))).expect("UTF-8");
        assert!(
            scritto.ends_with("\n[fine]\ncompleto = true\n"),
            "{scritto}"
        );
        assert!(scritto.starts_with("schema = 3\n"), "{scritto}");
    }

    #[test]
    fn orphan_tmps_are_removed_at_open() {
        let d = Cartella::nuova();
        let pid = std::process::id();
        let avanzi = [
            format!("{G1}.toml.{pid}-7.tmp"),
            format!("{G2}.toml.1234-0.tmp"),
            "installazione.toml.99-3.tmp".to_string(),
        ];
        let altri = [
            format!("{G1}.toml.tmp"),
            format!("{G1}.toml.1.bak"),
            format!("{G1}.toml.x-1.tmp"),
            format!("{G1}.toml.12-.tmp"),
            "altro.toml.1-1.tmp".to_string(),
            "appunti.tmp".to_string(),
        ];
        for nome in avanzi.iter().chain(&altri) {
            d.scrivi(nome, "avanzo");
        }
        // Una cartella con il nome di un avanzo non si tocca.
        fs::create_dir(d.file(&format!("{G2}.toml.5-5.tmp"))).expect("cartella");
        // In sola lettura niente si toglie.
        PadStore::read_only(d.path());
        assert_eq!(d.nomi().len(), avanzi.len() + altri.len() + 1);
        PadStore::on_disk(d.path());
        let mut attesi: Vec<String> = altri.to_vec();
        attesi.push(format!("{G2}.toml.5-5.tmp"));
        attesi.sort();
        assert_eq!(d.nomi(), attesi);
    }

    #[test]
    fn tmp_name_collision_takes_the_next_name() {
        // I primi nomi che `write_atomic` prova sono già presi (per esempio dagli avanzi di un
        // processo con lo stesso pid): la scrittura prende il primo libero e non li tocca.
        let d = Cartella::nuova();
        let pid = std::process::id();
        let presi: Vec<String> = (0..8)
            .map(|n| format!("{}.{pid}-{n}.tmp", toml_of(G1)))
            .collect();
        for nome in &presi {
            d.scrivi(nome, "preso");
        }
        let contatore = AtomicU64::new(0);
        write_atomic(&d.path(), &toml_of(G1), "testo", &contatore).expect("scrittura");
        assert_eq!(read(&d.file(&toml_of(G1))), b"testo".to_vec());
        assert_eq!(
            contatore.load(Ordering::Relaxed),
            9,
            "otto presi, il nono libero"
        );
        for nome in &presi {
            assert_eq!(read(&d.file(nome)), b"preso".to_vec(), "{nome}");
        }
        assert_eq!(d.nomi().len(), presi.len() + 1);
    }

    #[test]
    fn tmp_names_run_out() {
        let d = Cartella::nuova();
        let pid = std::process::id();
        for n in 0..u64::from(TMP_ATTEMPTS) {
            d.scrivi(&format!("{}.{pid}-{n}.tmp", toml_of(G1)), "preso");
        }
        let contatore = AtomicU64::new(0);
        let r = write_atomic(&d.path(), &toml_of(G1), "testo", &contatore);
        assert!(
            matches!(&r, Err(ConfigError::Io(e)) if e.contains("nessun nome libero")),
            "{r:?}"
        );
        assert!(!d.file(&toml_of(G1)).exists(), "niente scritto");
        assert_eq!(d.nomi().len(), TMP_ATTEMPTS as usize);
    }

    #[test]
    fn unreadable_file_stays_refused_and_untouched() {
        let d = Cartella::nuova();
        let rotto = b"schema = 1\nguid = ".to_vec();
        d.scrivi(&toml_of(G1), &rotto);
        let mut s = PadStore::on_disk(d.path());
        for _ in 0..3 {
            let reason = unreadable(s.load(G1, "Pad"));
            assert!(reason.contains("riga 2"), "{reason}");
        }
        // Anche dopo un riavvio, e il file resta com'è.
        unreadable(PadStore::on_disk(d.path()).load(G1, "Pad"));
        assert_eq!(d.nomi(), vec![toml_of(G1)]);
        assert_eq!(read(&d.file(&toml_of(G1))), rotto);
        // `save` non lo sovrascrive.
        unreadable(
            s.save(&PadConfig::defaults(G1, "Pad"))
                .map(|()| PadConfig::defaults(G1, "Pad")),
        );
        assert_eq!(read(&d.file(&toml_of(G1))), rotto);
    }

    #[test]
    fn reset_sets_the_file_aside_and_restarts_from_defaults() {
        let d = Cartella::nuova();
        let mut s = PadStore::on_disk(d.path());
        d.scrivi(&toml_of(G1), "primo guasto");
        unreadable(s.load(G1, "Pad"));
        assert_eq!(s.set_aside_and_reset(G1), Ok(Some(d.file(&bak_of(G1, 1)))));
        assert_eq!(d.nomi(), vec![bak_of(G1, 1)]);
        assert_eq!(s.load(G1, "Pad"), Ok(PadConfig::defaults(G1, "Pad")));
        s.save(&PadConfig::defaults(G1, "Pad"))
            .expect("salvataggio");
        // Una seconda messa da parte non sostituisce la prima copia.
        d.scrivi(&toml_of(G1), "secondo guasto");
        assert_eq!(s.set_aside_and_reset(G1), Ok(Some(d.file(&bak_of(G1, 2)))));
        assert_eq!(read(&d.file(&bak_of(G1, 1))), b"primo guasto".to_vec());
        assert_eq!(read(&d.file(&bak_of(G1, 2))), b"secondo guasto".to_vec());
        // Una copia in mezzo che manca non fa sostituire quelle dopo.
        fs::remove_file(d.file(&bak_of(G1, 1))).expect("rimozione");
        d.scrivi(&toml_of(G1), "terzo guasto");
        assert_eq!(s.set_aside_and_reset(G1), Ok(Some(d.file(&bak_of(G1, 1)))));
        assert_eq!(read(&d.file(&bak_of(G1, 2))), b"secondo guasto".to_vec());
        // Senza file non c'è niente da mettere da parte.
        assert_eq!(s.set_aside_and_reset(G1), Ok(None));
        assert_eq!(
            s.set_aside_and_reset("../x"),
            Err(ConfigError::BadGuid("../x".into()))
        );
    }

    #[test]
    fn reset_refuses_a_newer_file() {
        let d = Cartella::nuova();
        d.scrivi(&toml_of(G1), "schema = 5\n");
        let mut s = PadStore::on_disk(d.path());
        assert_eq!(s.load(G1, "Pad"), Err(ConfigError::NewerSchema(5)));
        assert_eq!(s.set_aside_and_reset(G1), Err(ConfigError::NewerSchema(5)));
        assert_eq!(d.nomi(), vec![toml_of(G1)]);
        assert_eq!(read(&d.file(&toml_of(G1))), b"schema = 5\n".to_vec());
        assert_eq!(s.load(G1, "Pad"), Err(ConfigError::NewerSchema(5)));
        // Neanche l'archivio in sola lettura smette di guardarlo.
        let mut r = PadStore::read_only(d.path());
        assert_eq!(r.set_aside_and_reset(G1), Err(ConfigError::NewerSchema(5)));
        assert_eq!(r.load(G1, "Pad"), Err(ConfigError::NewerSchema(5)));
        assert_eq!(read(&d.file(&toml_of(G1))), b"schema = 5\n".to_vec());
    }

    #[test]
    fn reset_sets_aside_a_valid_file_with_its_pass() {
        let d = Cartella::nuova();
        let mut s = PadStore::on_disk(d.path());
        s.save(&provata(G1)).expect("salvataggio");
        let buono = read(&d.file(&toml_of(G1)));
        assert_eq!(s.set_aside_and_reset(G1), Ok(Some(d.file(&bak_of(G1, 1)))));
        assert_eq!(read(&d.file(&bak_of(G1, 1))), buono);
        assert_eq!(s.load(G1, "Pad"), Ok(PadConfig::defaults(G1, "Pad")));
    }

    #[test]
    fn backup_numbers_run_out() {
        let d = Cartella::nuova();
        d.scrivi(&bak_of(G1, 1), "uno");
        d.scrivi(&bak_of(G1, 2), "due");
        let r = write_new_backup(&d.path(), G1, 2, |f| f.write_all(b"tre"));
        assert!(
            matches!(&r, Err(ConfigError::Io(e)) if e.contains("2 copie")),
            "{r:?}"
        );
        assert_eq!(read(&d.file(&bak_of(G1, 1))), b"uno".to_vec());
        assert_eq!(read(&d.file(&bak_of(G1, 2))), b"due".to_vec());
        assert_eq!(d.nomi().len(), 2);
    }

    #[test]
    fn failed_backup_write_leaves_no_partial_copy() {
        let d = Cartella::nuova();
        let r = write_new_backup(&d.path(), G1, BACKUP_MAX, |f| {
            f.write_all(b"meta")?;
            Err(io::Error::other("disco pieno"))
        });
        assert!(
            matches!(&r, Err(ConfigError::Io(e)) if e.contains("disco pieno")),
            "{r:?}"
        );
        assert!(d.nomi().is_empty(), "{:?}", d.nomi());
    }

    /// Su Windows un file aperto senza la condivisione per la cancellazione non si toglie:
    /// la copia è fatta, l'originale resta, l'errore dice dove sono tutti e due.
    #[cfg(windows)]
    #[test]
    fn failed_remove_after_the_copy_keeps_both() {
        use std::os::windows::fs::OpenOptionsExt;
        /// Condivisione in sola lettura (`FILE_SHARE_READ`): niente cancellazione.
        const SOLO_LETTURA: u32 = 1;
        let d = Cartella::nuova();
        d.scrivi(&toml_of(G1), "guasto");
        let tenuto = fs::OpenOptions::new()
            .read(true)
            .share_mode(SOLO_LETTURA)
            .open(d.file(&toml_of(G1)))
            .expect("apertura");
        let mut s = PadStore::on_disk(d.path());
        let r = s.set_aside_and_reset(G1);
        drop(tenuto);
        assert!(
            matches!(&r, Err(ConfigError::Io(e)) if e.contains("copia fatta")),
            "{r:?}"
        );
        assert_eq!(read(&d.file(&toml_of(G1))), b"guasto".to_vec());
        assert_eq!(read(&d.file(&bak_of(G1, 1))), b"guasto".to_vec());
        // Il file è ancora lì e ancora rifiutato: il joypad resta spento.
        unreadable(s.load(G1, "Pad"));
    }

    #[test]
    fn bench_date_must_be_real() {
        let mut c = provata(G1);
        c.bench = None;
        for cattiva in ["", "oggi", "2026-02-30", "01/12/2026"] {
            let f = PassFacts {
                date: cattiva.into(),
                ..fatti()
            };
            match BenchPass::for_config(&c, MAPPA, f) {
                Err(ConfigError::Invalid(v)) => assert!(
                    v.contains(&ConfigIssue::BadDate {
                        what: BENCH_DATE,
                        value: cattiva.into(),
                    }),
                    "{v:?}"
                ),
                other => panic!("{cattiva}: {other:?}"),
            }
        }
        // Una data guasta scritta a mano nel file rende il file illeggibile.
        let buono = testo(&provata(G1));
        let d = Cartella::nuova();
        d.scrivi(
            &toml_of(G1),
            buono.replacen("date = \"2026-12-01\"", "date = \"ieri\"", 1),
        );
        let reason = unreadable(PadStore::on_disk(d.path()).load(G1, "Pad"));
        assert!(reason.contains("ieri"), "{reason}");
    }

    #[test]
    fn truncated_file_is_refused_whole() {
        let d = Cartella::nuova();
        let mut s = PadStore::on_disk(d.path());
        s.save(&provata(G1)).expect("salvataggio");
        let pieno = read(&d.file(&toml_of(G1)));
        let mezzo = &pieno[..pieno.len() / 2];
        d.scrivi(&toml_of(G1), mezzo);
        unreadable(s.load(G1, "Pad"));
        assert_eq!(read(&d.file(&toml_of(G1))), mezzo.to_vec());
    }

    #[test]
    fn clean_truncation_at_a_table_boundary_is_refused() {
        let pieno = testo(&provata(G1));
        // Tagli che lasciano un TOML valido: prima della prova, dopo una misura, prima
        // della tabella finale, dentro la tabella finale.
        let tagli = [
            pieno.find("\n[bench]").expect("[bench]"),
            pieno.rfind("\n[[bench.measures]]").expect("misure"),
            pieno.find(END_MARKER).expect("fine"),
            pieno.find("\ncompleto").expect("completo"),
        ];
        for taglio in tagli {
            let d = Cartella::nuova();
            let parte = &pieno[..taglio];
            assert!(toml::from_str::<toml::Table>(parte).is_ok(), "{parte}");
            d.scrivi(&toml_of(G1), parte);
            let reason = unreadable(PadStore::on_disk(d.path()).load(G1, "Pad"));
            assert!(reason.contains("incompleto"), "{reason}");
        }
        // La tabella finale con altro dentro, o non in fondo, non vale.
        for altro in [
            format!(
                "{}completo = true\naltro = 1\n",
                &pieno[..pieno.len() - "completo = true\n".len()]
            ),
            format!("{pieno}\n[dopo]\nx = 1\n"),
        ] {
            let d = Cartella::nuova();
            d.scrivi(&toml_of(G1), altro);
            unreadable(PadStore::on_disk(d.path()).load(G1, "Pad"));
        }
        // Le righe di Windows valgono.
        let d = Cartella::nuova();
        d.scrivi(&toml_of(G1), pieno.replace('\n', "\r\n"));
        assert_eq!(PadStore::on_disk(d.path()).load(G1, "Pad"), Ok(provata(G1)));
    }

    #[test]
    fn non_utf8_empty_and_duplicate_keys_are_refused() {
        let buono = testo(&provata(G1));
        let casi: [(Vec<u8>, &str); 4] = [
            (vec![0xff, 0xfe, 0x00, 0x41], "UTF-8"),
            (Vec::new(), "schema"),
            (b"\x20\x20\x20\n\n".to_vec(), "schema"),
            (
                buono
                    .replacen("lowpass = true", "lowpass = true\nlowpass = false", 1)
                    .into_bytes(),
                "riga",
            ),
        ];
        for (bytes, parola) in casi {
            let d = Cartella::nuova();
            d.scrivi(&toml_of(G1), &bytes);
            let reason = unreadable(PadStore::on_disk(d.path()).load(G1, "Pad"));
            assert!(reason.contains(parola), "{parola}: {reason}");
        }
    }

    #[test]
    fn non_finite_and_huge_numbers_in_the_file_are_refused() {
        let buono = testo(&provata(G1));
        let giusto = "expo_normal = 0.45";
        assert!(buono.contains(giusto));
        for (valore, parola) in [
            ("nan", "non è un numero finito"),
            ("inf", "non è un numero finito"),
            ("-inf", "non è un numero finito"),
            ("1e40", "non è un numero finito"),
            ("0.9", "fuori da"),
        ] {
            let d = Cartella::nuova();
            d.scrivi(
                &toml_of(G1),
                buono.replacen(giusto, &format!("expo_normal = {valore}"), 1),
            );
            let reason = unreadable(PadStore::on_disk(d.path()).load(G1, "Pad"));
            assert!(
                reason.contains("beccheggio: expo in Normale") && reason.contains(parola),
                "{valore}: {reason}"
            );
        }
    }

    #[test]
    fn partly_valid_file_is_refused_whole() {
        let d = Cartella::nuova();
        let mut c = provata(G1);
        c.shaping.pitch.dz.inner = 0.9;
        d.scrivi(&toml_of(G1), testo(&c));
        let reason = unreadable(PadStore::on_disk(d.path()).load(G1, "Pad"));
        assert!(reason.contains("zona morta interna"), "{reason}");
    }

    /// Aggiunge `extra = 1` nella tabella in fondo a `percorso` (chiavi, o indici di array).
    fn con_chiave_in_piu(v: &mut toml::Value, percorso: &[&str]) {
        let mut cur = v;
        for passo in percorso {
            cur = match passo.parse::<usize>() {
                Ok(i) => cur.get_mut(i),
                Err(_) => cur.get_mut(*passo),
            }
            .unwrap_or_else(|| panic!("passo {passo} di {percorso:?}"));
        }
        cur.as_table_mut()
            .unwrap_or_else(|| panic!("{percorso:?} non è una tabella"))
            .insert("extra".into(), toml::Value::Integer(1));
    }

    #[test]
    fn unknown_keys_are_refused_in_every_table() {
        let mut c = provata(G1);
        c.buttons.bindings.push(Binding {
            action: Action::Aux {
                function: 9,
                position: AuxPosition::High,
            },
            gesture: Gesture::DoublePress(PadButton::Misc1),
        });
        c.bench = Some(BenchPass::for_config(&c, MAPPA, fatti()).expect("prova"));
        let aux = (c.buttons.bindings.len() - 1).to_string();
        let percorsi: Vec<Vec<&str>> = vec![
            vec![],
            vec!["shaping"],
            vec!["shaping", "map"],
            vec!["shaping", "map", "pitch"],
            vec!["shaping", "cal", "0"],
            vec!["shaping", "pitch"],
            vec!["shaping", "pitch", "dz"],
            vec!["shaping", "climb"],
            vec!["buttons"],
            vec!["buttons", "bindings", "0"],
            vec!["buttons", "bindings", &aux, "action", "Aux"],
            vec!["bench"],
            vec!["bench", "measures", "0"],
        ];
        let base = toml::Value::try_from(&c).expect("valore TOML");
        // Il valore senza chiavi in più si legge: il test cambia solo la chiave.
        let d = Cartella::nuova();
        d.scrivi(
            &toml_of(G1),
            format!("{}{END_MARKER}\n", toml::to_string(&base).expect("TOML")),
        );
        assert_eq!(PadStore::on_disk(d.path()).load(G1, "Pad"), Ok(c.clone()));
        for percorso in percorsi {
            let mut v = base.clone();
            con_chiave_in_piu(&mut v, &percorso);
            let d = Cartella::nuova();
            d.scrivi(
                &toml_of(G1),
                format!("{}{END_MARKER}\n", toml::to_string(&v).expect("TOML")),
            );
            let reason = unreadable(PadStore::on_disk(d.path()).load(G1, "Pad"));
            assert!(reason.contains("extra"), "{percorso:?}: {reason}");
        }
    }

    #[test]
    fn file_of_another_guid_is_refused() {
        let d = Cartella::nuova();
        d.scrivi(&toml_of(G1), testo(&provata(G2)));
        let reason = unreadable(PadStore::on_disk(d.path()).load(G1, "Pad"));
        assert!(reason.contains(G2), "{reason}");
    }

    fn passi() -> StepProgress {
        StepProgress {
            passed: vec![StepPass {
                step: "Eco".into(),
                measures: vec![Measure {
                    what: "eco".into(),
                    ms: 120,
                }],
            }],
            attempts: vec![StepAttempts {
                step: "Eco".into(),
                discarded: 2,
                failures: 1,
            }],
        }
    }

    /// I passi superati salvati (09/12/2026): si rileggono identici e valgono solo con la
    /// stessa impronta e la stessa revisione di sicurezza, come la prova intera.
    #[test]
    fn saved_steps_follow_the_rules_of_the_whole_pass() {
        let mut c = provata(G1);
        let print = fingerprint(&c, MAPPA);
        c.steps = Some(BenchSteps::new(passi(), print));
        let d = Cartella::nuova();
        let mut s = PadStore::on_disk(d.path());
        s.save(&c).expect("salvataggio");
        let letto = s.load(G1, "Pad").expect("lettura");
        assert_eq!(letto, c);
        let steps = letto.steps.expect("passi salvati");
        assert_eq!(steps.progress_for(print), Some(passi()));
        assert_eq!(steps.progress_for(print ^ 1), None);
        let mut vecchia = steps.clone();
        vecchia.safety_revision = SAFETY_REVISION - 1;
        assert_eq!(vecchia.progress_for(print), None);
    }

    /// Lo schema 2 si legge ancora e si riscrive nello schema 3; lo schema 2 non ha i passi.
    #[test]
    fn schema_2_is_read_without_steps() {
        let senza = provata(G1);
        let d = Cartella::nuova();
        let mut s = PadStore::on_disk(d.path());
        let due = testo(&senza).replacen(&format!("schema = {SCHEMA}\n"), "schema = 2\n", 1);
        d.scrivi(&toml_of(G1), &due);
        let letto = s.load(G1, "Pad").expect("file dello schema 2");
        assert_eq!(letto, senza);
        let mut con = provata(G1);
        con.steps = Some(BenchSteps::new(passi(), fingerprint(&con, MAPPA)));
        let due = testo(&con).replacen(&format!("schema = {SCHEMA}\n"), "schema = 2\n", 1);
        d.scrivi(&toml_of(G1), &due);
        let reason = unreadable(s.load(G1, "Pad"));
        assert!(reason.contains("steps"), "{reason}");
    }

    #[test]
    fn older_or_malformed_schema_is_refused() {
        let buono = testo(&provata(G1));
        let casi = [
            buono.replacen("schema = 3", "schema = 0", 1),
            buono.replacen("schema = 3", "schema = -3", 1),
            buono.replacen("schema = 3", "schema = \"3\"", 1),
            buono.replacen("schema = 3\n", "", 1),
        ];
        for testo in casi {
            assert_ne!(testo, buono);
            let d = Cartella::nuova();
            d.scrivi(&toml_of(G1), &testo);
            let reason = unreadable(PadStore::on_disk(d.path()).load(G1, "Pad"));
            assert!(reason.contains("schema"), "{reason}");
        }
    }

    #[test]
    fn newer_schema_is_refused_and_never_overwritten() {
        let d = Cartella::nuova();
        let futuro = "schema = 4\nguid = \"x\"\ncampo_nuovo = true\n";
        d.scrivi(&toml_of(G1), futuro);
        let mut s = PadStore::on_disk(d.path());
        assert_eq!(s.load(G1, "Pad"), Err(ConfigError::NewerSchema(4)));
        assert_eq!(
            s.save(&provata(G1)),
            Err(ConfigError::NewerSchema(4)),
            "save non sovrascrive"
        );
        assert_eq!(d.nomi(), vec![toml_of(G1)]);
        assert_eq!(read(&d.file(&toml_of(G1))), futuro.as_bytes().to_vec());
        // Uno schema enorme si rifiuta come più recente, senza traboccare.
        d.scrivi(&toml_of(G1), "schema = 99999999999\n");
        assert_eq!(s.load(G1, "Pad"), Err(ConfigError::NewerSchema(u32::MAX)));
        assert_eq!(d.nomi(), vec![toml_of(G1)]);
    }

    #[test]
    fn bad_guid_is_refused() {
        let d = Cartella::nuova();
        let mut s = PadStore::on_disk(d.path());
        let maiuscole = G1.to_uppercase();
        let trentatre = format!("{G1}0");
        let cattivi = [
            "../x",
            "abc",
            "",
            trentatre.as_str(),
            maiuscole.as_str(),
            "030000005e040000e00200000000780g",
            "..\\030000005e040000e0020000000078",
        ];
        for g in cattivi {
            assert_eq!(
                s.load(g, "Pad"),
                Err(ConfigError::BadGuid(g.to_string())),
                "{g}"
            );
            assert_eq!(
                s.save(&PadConfig::defaults(g, "Pad")),
                Err(ConfigError::BadGuid(g.to_string())),
                "{g}"
            );
        }
        assert!(d.nomi().is_empty());
        assert!(s.load(G1, "Pad").is_ok());
        assert_eq!(s.save(&PadConfig::defaults(G1, "Pad")), Ok(()));
    }

    /// La prova salvata porta i conti dei tentativi per passo; un file dello schema di
    /// prima, senza i conti, si legge con i conti vuoti e la prova resta valida.
    #[test]
    fn pass_records_the_attempt_counts() {
        let c = provata(G1);
        let d = Cartella::nuova();
        let mut s = PadStore::on_disk(d.path());
        s.save(&c).expect("salvataggio");
        let letto = s.load(G1, "Pad").expect("lettura");
        assert_eq!(
            letto.bench.as_ref().map(|b| b.attempts.clone()),
            Some(fatti().attempts)
        );
        let scritto = String::from_utf8(read(&d.file(&toml_of(G1)))).expect("UTF-8");
        assert!(scritto.contains("[[bench.attempts]]"), "{scritto}");
        // Il file dello schema 1: la stessa prova senza i conti.
        let mut senza = c.clone();
        if let Some(b) = senza.bench.as_mut() {
            b.attempts.clear();
        }
        let nuovo = testo(&senza);
        assert!(nuovo.contains("attempts = []\n"), "{nuovo}");
        let vecchio = nuovo
            .replacen(&format!("schema = {SCHEMA}\n"), "schema = 1\n", 1)
            .replacen("attempts = []\n", "", 1);
        d.scrivi(&toml_of(G1), &vecchio);
        let letto = s.load(G1, "Pad").expect("file dello schema 1");
        assert_eq!(letto.schema, SCHEMA);
        assert_eq!(letto.bench.as_ref().map(|b| b.attempts.len()), Some(0));
        // I-3 della revisione del task 25: si legge, ma non vale più e va rifatta, anche
        // riscritta nello schema di adesso.
        assert!(!letto.bench_valid(MAPPA));
        assert_eq!(
            letto.bench.as_ref().and_then(BenchPass::stale_reason),
            Some(BENCH_WITHOUT_ATTEMPTS)
        );
        s.save(&letto).expect("riscrittura");
        let riscritto = s.load(G1, "Pad").expect("lettura");
        assert!(!riscritto.bench_valid(MAPPA));
        assert!(c.bench_valid(MAPPA));
        assert_eq!(c.bench.as_ref().and_then(BenchPass::stale_reason), None);
        // Lo schema nuovo vuole i conti; quello vecchio non li ha.
        let casi = [
            nuovo.replacen("attempts = []\n", "", 1),
            nuovo.replacen(&format!("schema = {SCHEMA}\n"), "schema = 1\n", 1),
        ];
        for t in casi {
            d.scrivi(&toml_of(G1), &t);
            let reason = unreadable(s.load(G1, "Pad"));
            assert!(reason.contains("attempts"), "{reason}");
        }
    }

    #[test]
    fn pass_is_built_from_the_config_and_mapping_in_use() {
        let mut c = provata(G1);
        c.bench = None;
        let p = BenchPass::for_config(&c, MAPPA, fatti()).expect("prova");
        assert_eq!(p.safety_revision(), SAFETY_REVISION);
        assert_eq!(p.fingerprint(), fingerprint(&c, MAPPA));
        assert_eq!((p.date.as_str(), p.measures.len()), ("2026-12-01", 2));
        for vuota in ["", " ", "\t\n"] {
            assert_eq!(
                BenchPass::for_config(&c, vuota, fatti()),
                Err(ConfigError::NoSdlMapping)
            );
        }
        let mut rotta = c.clone();
        rotta.shaping.roll.expo_normal = 2.0;
        assert!(matches!(
            BenchPass::for_config(&rotta, MAPPA, fatti()),
            Err(ConfigError::Invalid(_))
        ));
        // m-7: una prova senza i conti dei tentativi non vale e non si scrive.
        let senza = PassFacts {
            attempts: Vec::new(),
            ..fatti()
        };
        assert_eq!(
            BenchPass::for_config(&c, MAPPA, senza),
            Err(ConfigError::Invalid(vec![ConfigIssue::NoAttempts]))
        );
    }

    #[test]
    fn bench_pass_needs_same_revision_and_fingerprint() {
        let c = provata(G1);
        assert!(c.bench_valid(MAPPA));
        let mut senza = c.clone();
        senza.bench = None;
        assert!(!senza.bench_valid(MAPPA));
        let mut vecchia = c.clone();
        if let Some(p) = vecchia.bench.as_mut() {
            p.safety_revision = SAFETY_REVISION - 1;
        }
        assert!(!vecchia.bench_valid(MAPPA));
        assert_eq!(
            vecchia.bench.as_ref().and_then(BenchPass::stale_reason),
            Some(BENCH_OTHER_REVISION)
        );
        let mut altra = c.clone();
        if let Some(p) = altra.bench.as_mut() {
            p.fingerprint ^= 1;
        }
        assert!(!altra.bench_valid(MAPPA));
        // Una configurazione non valida non ha mai una prova valida.
        let mut rotta = c.clone();
        rotta.shaping.yaw.expo_cine = f32::NAN;
        assert!(!rotta.bench_valid(MAPPA));
    }

    /// Unione nella 0.2.7: la revisione 9 c'era su due linee per due cambi diversi (la
    /// cronologia con ogni voce arrivata e la prova al banco guidata), e l'unione è la 10.
    /// Un file salvato con la 9, di qualunque delle due, si rilegge ma la prova va rifatta.
    /// Le azioni della schermata di volo (task 32) portano la 11: anche una prova salvata
    /// con la 10 va rifatta. Il disarmo del gesto sempre possibile (07/12/2026) porta la 12:
    /// anche una prova salvata con la 11 va rifatta. La prova consigliata e non più
    /// obbligatoria (08/12/2026) porta la 13: anche una prova salvata con la 12 va rifatta.
    /// L'«uscita ferma» dell'eco con il tremolio ammesso (08/12/2026) porta la 14: anche una
    /// prova salvata con la 13 va rifatta. Il disarmo automatico contato intero dove la scheda
    /// non può dimezzarlo (09/12/2026) porta la 15: anche una prova salvata con la 14 va
    /// rifatta. Il passo 2 che scarta il tentativo rifiutato per motivi non di una levetta
    /// (09/12/2026) porta la 16: anche una prova salvata con la 15 va rifatta. Il disarmo
    /// automatico contato solo con la salita sotto il centro (10/12/2026) porta la 17: anche
    /// una prova salvata con la 16 va rifatta.
    #[test]
    fn a_bench_pass_saved_with_an_older_revision_must_be_redone() {
        assert_eq!(SAFETY_REVISION, 17);
        for old in [9, 10, 11, 12, 13, 14, 15, 16] {
            let mut c = provata(G1);
            if let Some(p) = c.bench.as_mut() {
                p.safety_revision = old;
            }
            let text = testo(&c);
            assert!(text.contains(&format!("safety_revision = {old}")), "{text}");
            let Ok(letta) = decode(text.as_bytes(), G1) else {
                panic!("il file non si rilegge");
            };
            assert!(!letta.bench_valid(MAPPA), "{old}");
        }
        let mut c = provata(G1);
        if let Some(p) = c.bench.as_mut() {
            p.safety_revision = 9;
        }
        let text = testo(&c);
        assert!(text.contains("safety_revision = 9"), "{text}");
        let Ok(letta) = decode(text.as_bytes(), G1) else {
            panic!("il file non si rilegge");
        };
        assert!(!letta.bench_valid(MAPPA));
        assert_eq!(
            letta.bench_invalid(MAPPA),
            Some(BENCH_OTHER_REVISION.to_owned())
        );
    }

    /// m-3 della ri-revisione del task 25: perché la prova non vale, detto per la causa
    /// vera; `None` se vale.
    #[test]
    fn bench_invalid_says_the_true_reason() {
        let c = provata(G1);
        assert_eq!(c.bench_invalid(MAPPA), None);
        let mut senza = c.clone();
        senza.bench = None;
        assert_eq!(senza.bench_invalid(MAPPA), Some(BENCH_NONE.to_owned()));
        assert_eq!(c.bench_invalid(" "), Some(BENCH_NO_MAPPING.to_owned()));
        let mut vecchia = c.clone();
        if let Some(p) = vecchia.bench.as_mut() {
            p.safety_revision = SAFETY_REVISION - 1;
        }
        assert_eq!(
            vecchia.bench_invalid(MAPPA),
            Some(BENCH_OTHER_REVISION.to_owned())
        );
        let mut altra = c.clone();
        if let Some(p) = altra.bench.as_mut() {
            p.fingerprint ^= 1;
        }
        assert_eq!(
            altra.bench_invalid(MAPPA),
            Some(BENCH_OTHER_CONFIG.to_owned())
        );
        // Una configurazione con problemi: non «un'altra configurazione».
        let mut rotta = c.clone();
        rotta.shaping.yaw.expo_cine = f32::NAN;
        let fp = fingerprint(&rotta, MAPPA);
        if let Some(p) = rotta.bench.as_mut() {
            p.fingerprint = fp;
        }
        assert_eq!(
            rotta.bench_invalid(MAPPA),
            Some(BENCH_CONFIG_ISSUES.to_owned())
        );
        for x in [&senza, &vecchia, &altra, &rotta] {
            assert!(!x.bench_valid(MAPPA));
        }
    }

    /// n-3 della ri-revisione 2 del task 25: i perché della prova che non vale, mostrati in
    /// «Volo», sono frasi senza spazi doppi (una riga spezzata senza `\` li lascia).
    #[test]
    fn bench_reasons_have_no_double_spaces() {
        for why in [
            BENCH_WITHOUT_ATTEMPTS,
            BENCH_OTHER_REVISION,
            BENCH_OTHER_CONFIG,
            BENCH_NONE,
            BENCH_NO_MAPPING,
            BENCH_CONFIG_ISSUES,
            BENCH_WITHDRAWN,
            BENCH_WITHDRAWN_IN_FILE,
        ] {
            assert!(!why.contains("  "), "{why:?}");
        }
    }

    #[test]
    fn blank_sdl_mapping_never_validates_a_pass() {
        // Anche una prova registrata (a mano) con la mappa vuota non vale.
        for vuota in ["", "  ", "\n"] {
            let mut c = provata(G1);
            let fp = fingerprint(&c, vuota);
            if let Some(p) = c.bench.as_mut() {
                p.fingerprint = fp;
            }
            assert!(!c.bench_valid(vuota), "{vuota:?}");
        }
    }

    #[test]
    fn changing_sdl_mapping_invalidates_bench_pass() {
        let c = provata(G1);
        let rimappata = MAPPA.replace("a:b0,b:b1", "a:b1,b:b0");
        assert_ne!(fingerprint(&c, MAPPA), fingerprint(&c, &rimappata));
        assert!(!c.bench_valid(&rimappata));
    }

    #[test]
    fn changing_kill_binding_invalidates_bench_pass() {
        let mut c = provata(G1);
        for b in c.buttons.bindings.iter_mut() {
            if b.action == Action::Kill {
                b.gesture = Gesture::Combo(PadButton::LeftStick, PadButton::RightStick);
            }
        }
        assert!(c.issues().is_empty(), "{:?}", c.issues());
        assert!(!c.bench_valid(MAPPA));
        for azione in [Action::ArmDisarm, Action::Resume] {
            let mut c = provata(G1);
            for b in c.buttons.bindings.iter_mut() {
                if b.action == azione {
                    b.gesture = Gesture::Hold(PadButton::Misc1);
                }
            }
            assert!(c.issues().is_empty(), "{azione:?}: {:?}", c.issues());
            assert!(!c.bench_valid(MAPPA), "{azione:?}");
        }
    }

    #[test]
    fn changing_axis_map_invalidates_bench_pass() {
        let mut inversa = provata(G1);
        inversa.shaping.map.pitch.invert = !inversa.shaping.map.pitch.invert;
        assert!(inversa.issues().is_empty());
        assert!(!inversa.bench_valid(MAPPA));
        let mut scambio = provata(G1);
        let m = &mut scambio.shaping.map;
        std::mem::swap(&mut m.roll.axis, &mut m.yaw.axis);
        assert!(scambio.issues().is_empty());
        assert!(!scambio.bench_valid(MAPPA));
    }

    #[test]
    fn changing_expo_keeps_bench_pass() {
        let mut c = provata(G1);
        c.shaping.pitch.expo_normal = 0.6;
        c.shaping.roll.expo_cine = 0.0;
        c.shaping.yaw.dz.inner = DZ_INNER_MAX;
        c.shaping.climb.outer = DZ_OUTER_MIN;
        c.shaping.lowpass = false;
        c.shaping.cal[0] = AxisCal {
            center: -0.02,
            min: -0.93,
            max: 0.96,
        };
        c.name = "altro nome".into();
        // I gesti delle altre azioni non fanno parte dell'impronta.
        for b in c.buttons.bindings.iter_mut() {
            if b.action == Action::Mode(FlightMode::Loiter) {
                b.gesture = Gesture::Press(PadButton::Misc1);
            }
        }
        assert!(c.issues().is_empty(), "{:?}", c.issues());
        assert!(c.bench_valid(MAPPA));
    }

    #[test]
    fn same_gestures_in_another_order_keep_the_fingerprint() {
        let c = provata(G1);
        let mut d = c.clone();
        d.buttons.bindings.reverse();
        for b in d.buttons.bindings.iter_mut() {
            if let Gesture::Combo(x, y) = b.gesture {
                b.gesture = Gesture::Combo(y, x);
            }
        }
        assert_ne!(c.buttons, d.buttons);
        assert_eq!(fingerprint(&c, MAPPA), fingerprint(&d, MAPPA));
        assert!(d.bench_valid(MAPPA));
    }

    #[test]
    fn fingerprint_encoding_is_pinned() {
        // Codifica e valore d'oro: se cambiano, tutte le prove salvate decadono, e si deve
        // alzare SAFETY_REVISION e il numero di IMPRINT_FORMAT.
        let c = PadConfig::defaults(G1, "Pad");
        let mut atteso = b"G-Controller impronta 1\0".to_vec();
        atteso.push(b'I');
        atteso.extend(32u64.to_le_bytes());
        atteso.extend(G1.as_bytes());
        atteso.push(b'S');
        atteso.extend((MAPPA.len() as u64).to_le_bytes());
        atteso.extend(MAPPA.as_bytes());
        atteso.push(b'A');
        // Beccheggio da RightY invertito, rollio da RightX, salita da LeftY invertito,
        // imbardata da LeftX.
        atteso.extend([1, 4, 1, 2, 3, 0, 3, 2, 1, 4, 1, 0]);
        atteso.push(b'G');
        atteso.extend(3u64.to_le_bytes());
        // Kill: Back + Start; Arma: LB + RB; Riprendi: A tenuto.
        atteso.extend([1, 4, 5, 7, 2, 4, 10, 11, 3, 3, 1, 0]);
        assert_eq!(imprint_bytes(&c, MAPPA), atteso);
        assert_eq!(fingerprint(&c, MAPPA), GOLDEN);
    }

    /// Impronta di `PadConfig::defaults(G1, …)` con `MAPPA`.
    const GOLDEN: u64 = 0x093e_eaa6_3156_5209;

    #[test]
    fn the_same_config_on_another_guid_has_another_fingerprint() {
        let mut altra = provata(G1);
        altra.guid = G2.into();
        assert_ne!(fingerprint(&provata(G1), MAPPA), fingerprint(&altra, MAPPA));
        assert!(!altra.bench_valid(MAPPA));
    }

    #[test]
    fn calibration_limits_on_both_sides() {
        let cal = |center, min, max| {
            let mut c = PadConfig::defaults(G1, "Pad");
            c.shaping.cal[2] = AxisCal { center, min, max };
            c.issues()
        };
        let asse = PadAxis::RightX;
        assert_eq!(cal(CAL_CENTER_MAX, -1.0, 1.0), vec![]);
        assert_eq!(cal(-CAL_CENTER_MAX, -1.0, 1.0), vec![]);
        assert_eq!(cal(0.26, -1.0, 1.0), vec![ConfigIssue::CalCenter(asse)]);
        assert_eq!(cal(-0.26, -1.0, 1.0), vec![ConfigIssue::CalCenter(asse)]);
        assert_eq!(cal(0.0, -CAL_MIN_TRAVEL, CAL_MIN_TRAVEL), vec![]);
        assert_eq!(cal(0.0, -1.0, 0.49), vec![ConfigIssue::CalTravel(asse)]);
        assert_eq!(cal(0.0, -0.49, 1.0), vec![ConfigIssue::CalTravel(asse)]);
        assert_eq!(cal(0.0, -1.0, 1.0), vec![]);
        assert_eq!(cal(0.0, -1.0, 1.01), vec![ConfigIssue::CalOutOfRange(asse)]);
        assert_eq!(cal(0.0, 0.0, 1.0), vec![ConfigIssue::CalOrder(asse)]);
    }

    #[test]
    fn bench_pass_is_per_guid() {
        let d = Cartella::nuova();
        let mut s = PadStore::on_disk(d.path());
        s.save(&provata(G1)).expect("salvataggio");
        let altro = s
            .load(G2, "Xbox Wireless Controller")
            .expect("valori predefiniti");
        assert_eq!(altro.bench, None);
        assert!(!altro.bench_valid(MAPPA));
        assert_eq!(altro.guid, G2);
        // La prova copiata su un altro GUID non si carica: il file dice di chi è.
        fs::copy(d.file(&toml_of(G1)), d.file(&toml_of(G2))).expect("copia");
        unreadable(s.load(G2, "Pad"));
    }

    #[test]
    fn read_only_store_never_writes() {
        let d = Cartella::nuova();
        let mut s = PadStore::read_only(d.path());
        let c = provata(G1);
        s.save(&c).expect("salvataggio in memoria");
        s.save_install(&InstallFacts {
            pi_wifi_powersave_off: Some("2026-12-01".into()),
        })
        .expect("salvataggio in memoria");
        assert!(d.nomi().is_empty(), "{:?}", d.nomi());
        assert_eq!(s.load(G1, "Pad"), Ok(c));
        assert_eq!(
            s.install().expect("fatti").pi_wifi_powersave_off.as_deref(),
            Some("2026-12-01")
        );
        // Legge dal disco ciò che non ha in memoria.
        let mut sul_disco = provata(G2);
        sul_disco.name = "dal disco".into();
        PadStore::on_disk(d.path())
            .save(&sul_disco)
            .expect("salvataggio");
        assert_eq!(s.load(G2, "Pad"), Ok(sul_disco));
        // Un file guasto si rifiuta a ogni load, resta dov'è, e save non lo copre.
        d.scrivi(&toml_of(G2), "guasto");
        unreadable(s.load(G2, "Pad"));
        unreadable(s.load(G2, "Pad"));
        unreadable(
            s.save(&PadConfig::defaults(G2, "Pad"))
                .map(|()| PadConfig::defaults(G2, "Pad")),
        );
        // Ripartire non tocca il disco: l'archivio smette di guardare il file.
        assert_eq!(s.set_aside_and_reset(G2), Ok(None));
        assert_eq!(s.load(G2, "Pad"), Ok(PadConfig::defaults(G2, "Pad")));
        s.save(&provata(G2)).expect("salvataggio in memoria");
        assert_eq!(s.load(G2, "Pad"), Ok(provata(G2)));
        assert_eq!(d.nomi(), vec![toml_of(G2)]);
        assert_eq!(read(&d.file(&toml_of(G2))), b"guasto".to_vec());
        // Un file di uno schema più recente pure si rifiuta.
        d.scrivi(&toml_of(G1), "schema = 7\n");
        let mut nuovo = PadStore::read_only(d.path());
        assert_eq!(nuovo.load(G1, "Pad"), Err(ConfigError::NewerSchema(7)));
    }

    #[test]
    fn in_memory_store_keeps_what_it_saves() {
        let mut s = PadStore::in_memory();
        assert_eq!(s.load(G1, "Pad"), Ok(PadConfig::defaults(G1, "Pad")));
        let c = provata(G1);
        s.save(&c).expect("salvataggio");
        assert_eq!(s.load(G1, "Pad"), Ok(c));
        assert_eq!(s.load(G2, "Pad"), Ok(PadConfig::defaults(G2, "Pad")));
        assert_eq!(s.set_aside_and_reset(G1), Ok(None));
        assert_eq!(s.load(G1, "Pad"), Ok(PadConfig::defaults(G1, "Pad")));
        assert_eq!(s.install(), Ok(InstallFacts::default()));
        let f = InstallFacts {
            pi_wifi_powersave_off: Some("2026-11-30".into()),
        };
        s.save_install(&f).expect("salvataggio");
        assert_eq!(s.install(), Ok(f));
        assert_eq!(
            s.save(&PadConfig::defaults("x", "Pad")),
            Err(ConfigError::BadGuid("x".into()))
        );
    }

    #[test]
    fn install_facts_roundtrip() {
        let d = Cartella::nuova();
        let mut s = PadStore::on_disk(d.path());
        assert_eq!(s.install(), Ok(InstallFacts::default()));
        let f = InstallFacts {
            pi_wifi_powersave_off: Some("2024-02-29".into()),
        };
        s.save_install(&f).expect("salvataggio");
        assert_eq!(d.nomi(), vec!["installazione.toml".to_string()]);
        assert_eq!(PadStore::on_disk(d.path()).install(), Ok(f));
        s.save_install(&InstallFacts::default())
            .expect("salvataggio");
        assert_eq!(
            PadStore::on_disk(d.path()).install(),
            Ok(InstallFacts::default())
        );
    }

    #[test]
    fn install_dates_must_be_real() {
        let mut s = PadStore::in_memory();
        for cattiva in [
            "",
            "ieri",
            "2026-02-29",
            "2026-13-01",
            "2026-00-10",
            "2026-04-31",
            "2026-1-01",
            "2026-01-001",
            "2026/01/01",
            "+026-01-01",
            "2100-02-29",
        ] {
            let f = InstallFacts {
                pi_wifi_powersave_off: Some(cattiva.into()),
            };
            assert_eq!(
                s.save_install(&f),
                Err(ConfigError::Invalid(vec![ConfigIssue::BadDate {
                    what: "conferma del Wi-Fi del Pi",
                    value: cattiva.into(),
                }])),
                "{cattiva}"
            );
        }
        for buona in ["2000-02-29", "2026-12-31", "2026-04-30"] {
            assert!(date_ok(buona), "{buona}");
        }
    }

    #[test]
    fn broken_install_file_reports_why() {
        for (testo, parola) in [
            ("pi_wifi_powersave_off = 3\n", "riga 1"),
            (
                "pi_wifi_powersave_off = \"2026-12-01\"\naltro = 1\n",
                "altro",
            ),
            ("pi_wifi_powersave_off = \"2026", "riga 1"),
            ("pi_wifi_powersave_off = \"domani\"\n", "domani"),
        ] {
            let d = Cartella::nuova();
            d.scrivi("installazione.toml", testo);
            match PadStore::on_disk(d.path()).install() {
                Err(ConfigError::InstallUnreadable { reason }) => {
                    assert!(reason.contains(parola), "{testo}: {reason}")
                }
                other => panic!("{testo}: {other:?}"),
            }
        }
    }

    #[test]
    fn disk_errors_are_io() {
        let d = Cartella::nuova();
        // La «cartella» è un file: il salvataggio non può riuscire.
        let finta = d.file("non-una-cartella");
        fs::write(&finta, "x").expect("scrittura");
        let mut s = PadStore::on_disk(finta.clone());
        assert!(matches!(
            s.save(&PadConfig::defaults(G1, "Pad")),
            Err(ConfigError::Io(_))
        ));
        assert!(matches!(
            s.save_install(&InstallFacts::default()),
            Err(ConfigError::Io(_))
        ));
        assert_eq!(read(&finta), b"x".to_vec());
        // Al posto del file c'è una cartella: load, save e la messa da parte danno Io e non
        // toccano niente.
        let d = Cartella::nuova();
        fs::create_dir(d.file(&toml_of(G1))).expect("cartella");
        let mut s = PadStore::on_disk(d.path());
        assert!(matches!(s.load(G1, "Pad"), Err(ConfigError::Io(_))));
        assert!(matches!(
            s.save(&PadConfig::defaults(G1, "Pad")),
            Err(ConfigError::Io(_))
        ));
        assert!(matches!(s.set_aside_and_reset(G1), Err(ConfigError::Io(_))));
        assert_eq!(d.nomi(), vec![toml_of(G1)]);
        // Una rinomina che non riesce lascia il file vecchio e nessun .tmp.
        fs::create_dir(d.file("installazione.toml")).expect("cartella");
        assert!(matches!(
            s.save_install(&InstallFacts::default()),
            Err(ConfigError::Io(_))
        ));
        assert!(matches!(s.install(), Err(ConfigError::Io(_))));
        assert_eq!(
            d.nomi(),
            vec![toml_of(G1), "installazione.toml".to_string()]
        );
    }

    #[test]
    fn save_refuses_invalid_config_and_writes_nothing() {
        use ConfigIssue::*;
        let d = Cartella::nuova();
        let mut s = PadStore::on_disk(d.path());
        let base = || PadConfig::defaults(G1, "Pad");
        let mut casi: Vec<(PadConfig, ConfigIssue)> = Vec::new();

        let mut c = base();
        c.shaping.pitch.dz.inner = 0.3;
        casi.push((
            c,
            OutOfRange {
                what: "beccheggio: zona morta interna".into(),
                value: 0.3,
                min: 0.05,
                max: 0.25,
            },
        ));
        let mut c = base();
        c.shaping.climb.outer = 0.01;
        casi.push((
            c,
            OutOfRange {
                what: "salita: zona morta esterna".into(),
                value: 0.01,
                min: 0.02,
                max: 0.05,
            },
        ));
        let mut c = base();
        c.shaping.roll.expo_normal = 0.8;
        casi.push((
            c,
            OutOfRange {
                what: "rollio: expo in Normale".into(),
                value: 0.8,
                min: 0.0,
                max: EXPO_MAX,
            },
        ));
        let mut c = base();
        c.shaping.yaw.expo_cine = -0.1;
        casi.push((
            c,
            OutOfRange {
                what: "imbardata: expo in Cine".into(),
                value: -0.1,
                min: 0.0,
                max: EXPO_MAX,
            },
        ));
        let mut c = base();
        c.shaping.yaw.expo_cine = f32::NAN;
        casi.push((
            c,
            NotFinite {
                what: "imbardata: expo in Cine".into(),
            },
        ));
        let mut c = base();
        c.shaping.pitch.dz.outer = f32::INFINITY;
        casi.push((
            c,
            NotFinite {
                what: "beccheggio: zona morta esterna".into(),
            },
        ));
        let mut c = base();
        c.shaping.cal[2].min = f32::NEG_INFINITY;
        casi.push((
            c,
            NotFinite {
                what: "calibrazione della levetta destra orizzontale".into(),
            },
        ));
        let mut c = base();
        c.shaping.cal[0].center = f32::NAN;
        casi.push((
            c,
            NotFinite {
                what: "calibrazione della levetta sinistra orizzontale".into(),
            },
        ));
        let mut c = base();
        c.shaping.map.climb.axis = PadAxis::LeftTrigger;
        casi.push((
            c,
            TriggerOnStick {
                command: "salita",
                axis: PadAxis::LeftTrigger,
            },
        ));
        let mut c = base();
        c.shaping.map.yaw.axis = PadAxis::RightX;
        casi.push((
            c,
            SameAxis {
                first: "rollio",
                second: "imbardata",
                axis: PadAxis::RightX,
            },
        ));
        let mut c = base();
        c.shaping.cal[3] = AxisCal {
            center: 0.5,
            min: -1.0,
            max: 0.4,
        };
        casi.push((c, CalOrder(PadAxis::RightY)));
        let mut c = base();
        c.shaping.cal[1] = AxisCal {
            center: 0.0,
            min: -1.0,
            max: 0.02,
        };
        casi.push((c, CalTravel(PadAxis::LeftY)));
        let mut c = base();
        c.shaping.cal[1] = AxisCal {
            center: 0.4,
            min: -1.0,
            max: 1.0,
        };
        casi.push((c, CalCenter(PadAxis::LeftY)));
        let mut c = base();
        c.shaping.cal[1] = AxisCal {
            center: 0.0,
            min: -1.5,
            max: 1.0,
        };
        casi.push((c, CalOutOfRange(PadAxis::LeftY)));
        let mut c = base();
        c.buttons.bindings.retain(|b| b.action != Action::Kill);
        casi.push((c, Buttons(MapIssue::MissingRequired(Action::Kill))));
        let mut c = base();
        c.schema = 0;
        casi.push((c, WrongSchema(0)));

        for (c, atteso) in casi {
            let problemi = invalid(s.save(&c));
            assert!(problemi.contains(&atteso), "{atteso:?} non in {problemi:?}");
            assert_eq!(c.issues(), problemi);
            assert!(!atteso.text().is_empty());
        }
        assert!(d.nomi().is_empty(), "{:?}", d.nomi());
        // Lo stesso per l'archivio in memoria.
        let mut c = base();
        c.shaping.map.pitch.axis = PadAxis::RightTrigger;
        invalid(PadStore::in_memory().save(&c));
    }

    #[test]
    fn issue_texts_are_in_italian() {
        let casi = [
            (
                ConfigIssue::OutOfRange {
                    what: "beccheggio: zona morta interna".into(),
                    value: 0.3,
                    min: 0.05,
                    max: 0.25,
                },
                "beccheggio: zona morta interna vale 0,3, fuori da 0,05…0,25",
            ),
            (
                ConfigIssue::NotFinite {
                    what: "rollio: expo in Cine".into(),
                },
                "rollio: expo in Cine non è un numero finito",
            ),
            (
                ConfigIssue::TriggerOnStick {
                    command: "salita",
                    axis: PadAxis::LeftTrigger,
                },
                "salita: il grilletto sinistro non può fare da levetta",
            ),
            (
                ConfigIssue::SameAxis {
                    first: "rollio",
                    second: "imbardata",
                    axis: PadAxis::RightX,
                },
                "rollio e imbardata usano lo stesso asse: levetta destra orizzontale",
            ),
            (
                ConfigIssue::WrongSchema(0),
                "schema 0 non previsto (serve 3)",
            ),
            (
                ConfigIssue::BadDate {
                    what: "conferma del Wi-Fi del Pi",
                    value: "ieri".into(),
                },
                "conferma del Wi-Fi del Pi: «ieri» non è una data AAAA-MM-GG",
            ),
        ];
        for (problema, testo) in casi {
            assert_eq!(problema.text(), testo);
        }
        for p in [
            ConfigIssue::CalCenter(PadAxis::LeftX),
            ConfigIssue::CalTravel(PadAxis::LeftX),
        ] {
            assert!(p.text().contains("scelta della procedura"), "{}", p.text());
        }
        let e = ConfigError::Invalid(vec![ConfigIssue::WrongSchema(0)]).to_string();
        assert!(e.contains("non validi") && e.contains("schema 0"), "{e}");
        let e = ConfigError::BadGuid("../x".into()).to_string();
        assert!(e.contains("GUID") && e.contains("../x"), "{e}");
        let e = ConfigError::NewerSchema(2).to_string();
        assert!(
            e.contains("più recente") && e.contains("non si sovrascrive"),
            "{e}"
        );
        let e = ConfigError::Unreadable {
            reason: "guasto".into(),
        }
        .to_string();
        assert!(
            e.contains("guasto") && e.contains("Riparti dai valori predefiniti"),
            "{e}"
        );
        let e = ConfigError::InstallUnreadable {
            reason: "guasto".into(),
        }
        .to_string();
        assert!(e.contains("guasto") && e.contains("confermale"), "{e}");
        assert!(ConfigError::NoSdlMapping.to_string().contains("mappa"));
        assert!(ConfigError::Encode("x".into())
            .to_string()
            .contains("errore interno"));
        assert!(ConfigError::Armed
            .to_string()
            .starts_with("il drone è armato"));
        assert!(ConfigError::Io("disco pieno".into())
            .to_string()
            .contains("disco pieno"));
        // Il dettaglio del lettore resta, dentro un testo italiano con la riga.
        let reason = toml_reason(
            "a = \n",
            &toml::from_str::<toml::Table>("a = \n").unwrap_err(),
        );
        assert!(
            reason.starts_with("errore alla riga 1 (dettaglio del lettore TOML: "),
            "{reason}"
        );
    }

    #[test]
    fn fnv1a_matches_the_reference_vectors() {
        assert_eq!(fnv1a(b""), 0xcbf2_9ce4_8422_2325);
        assert_eq!(fnv1a(b"a"), 0xaf63_dc4c_8601_ec8c);
        assert_eq!(fnv1a(b"foobar"), 0x8594_4171_f739_67e8);
    }

    #[test]
    fn fingerprint_tells_apart_every_action_and_gesture() {
        let azioni = [Action::Kill, Action::ArmDisarm, Action::Resume];
        let gesti = [
            Gesture::Press(PadButton::South),
            Gesture::DoublePress(PadButton::South),
            Gesture::Hold(PadButton::South),
            Gesture::Combo(PadButton::South, PadButton::Start),
            Gesture::Hold(PadButton::RightTrigger),
        ];
        let mut viste = std::collections::HashSet::new();
        for a in &azioni {
            for g in gesti {
                let mut c = PadConfig::defaults(G1, "Pad");
                c.buttons.bindings = vec![Binding {
                    action: a.clone(),
                    gesture: g,
                }];
                viste.insert(fingerprint(&c, MAPPA));
            }
        }
        assert_eq!(viste.len(), azioni.len() * gesti.len());
        // Ogni asse e ogni pulsante ha un codice suo.
        let assi: std::collections::HashSet<u8> = PadAxis::ALL.into_iter().map(axis_code).collect();
        assert_eq!(assi.len(), PadAxis::ALL.len());
        let pulsanti: std::collections::HashSet<u8> =
            PadButton::ALL.into_iter().map(button_code).collect();
        assert_eq!(pulsanti.len(), PadButton::ALL.len());
        assert!(!pulsanti.contains(&0), "0 vuol dire «nessun pulsante»");
    }

    #[test]
    fn default_dir_is_under_appdata() {
        // Solo il percorso: il test non tocca la cartella.
        match std::env::var_os("APPDATA") {
            Some(appdata) => assert_eq!(
                PadStore::default_dir(),
                Some(PathBuf::from(appdata).join("G-Controller").join("joypad"))
            ),
            None => assert_eq!(PadStore::default_dir(), None),
        }
    }

    #[test]
    fn rest_noise_is_optional_and_checked() {
        let g = "0123456789abcdef0123456789abcdef";
        let c = PadConfig::defaults(g, "Pad");
        assert_eq!(c.shaping.rest_noise, None);
        // Senza misura il file resta quello di prima: nessuna chiave nuova.
        let text = encode(&c).expect("codifica");
        assert!(!text.contains("rest_noise"), "{text}");
        assert_eq!(decode(text.as_bytes(), g).ok(), Some(c.clone()));
        let mut measured = c.clone();
        measured.shaping.rest_noise = Some(0.08);
        let text = encode(&measured).expect("codifica");
        assert_eq!(decode(text.as_bytes(), g).ok(), Some(measured.clone()));
        // L'impronta non lo porta.
        assert_eq!(fingerprint(&measured, "m"), fingerprint(&c, "m"));
        for bad in [f32::NAN, -0.1, 2.5] {
            let mut x = c.clone();
            x.shaping.rest_noise = Some(bad);
            assert_eq!(x.issues().len(), 1, "{bad}");
        }
    }
}
