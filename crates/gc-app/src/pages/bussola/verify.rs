//! La verifica della bussola, con i soli dati di questa scheda, in due modi
//! (`Mode`).
//!
//! Dopo il riavvio che segue un «Accetta» (spec, Bussola › Dopo la
//! calibrazione) si legge solo quello che è di questo avvio: la sezione
//! compare quando il riavvio è partito dopo l'«Accetta», e la tabella c'è
//! solo a collegamento vivo, con l'identità della scheda confermata, la scheda
//! tornata (`RebootTrack::back`), un avvio nuovo provato dal suo orologio
//! (`calib_ui::boot_after`) e i parametri di nuovo `Complete`: a ogni ritorno
//! il worker butta i parametri e li riscarica, quindi uno scaricamento
//! completo è di questo avvio. Prima, «Non ancora verificabile» con quello che
//! manca, mai un verdetto su valori vecchi.
//!
//! Dal pulsante «Verifica la bussola», prima di una calibrazione, si controlla
//! quella già salvata sulla scheda senza rifarla: collegamento, identità e
//! parametri scaricati per intero, poi le stesse righe tranne il confronto con
//! il rapporto accettato, che in questa sessione non c'è.
//!
//! Due provenienze, separate come in `calc::mag_check`: in cima il verdetto
//! della scheda (i suoi PreArm sulla bussola, «nessun PreArm ricevuto» se non
//! ne è arrivato nessuno, mai «Ok»), poi i calcoli di G-Controller: i
//! parametri riletti contro il rapporto accettato (`save_check` sui parametri
//! di questo avvio), il campo contro la fascia dell'armamento, l'accordo fra
//! le bussole, l'inclinazione misurata, il giro lento e la prua camminando, e
//! accanto i valori del modello WMM2025 (`super::model_field`): intensità e
//! inclinazione attese, con |ΔI| contro la tolleranza della procedura.
//! Un limite del firmware fuori è un verdetto rosso; una tolleranza della
//! procedura fuori è un consiglio (ambra).

use std::collections::BTreeMap;

use eframe::egui::Ui;
use gc_core::calc::compass::{orientation_checked, orientation_words, MagReport};
use gc_core::calc::mag_check::{
    arming_field, consistency, measured_inclination_deg, HeadingCheck, MagPrearm, SpinCheck,
    SpinStats, ARMING_FIELD_MG, COMPUTED_SOURCE, CONSISTENCY, POST_CAL,
};
use gc_core::calc::wmm::{self, inclination_check, MagneticField, OutOfModel};
use gc_core::calc::V3;
use gc_core::calib::mag::{
    compared_values, orient_param, save_check, SaveCheck, SaveVerdict, SAVED_PARAMS,
};
use gc_core::checks::{Doubt, ParamLookup};
use gc_core::params::Download;

use super::report::{compasses, exact};
use super::{limits_of, model_field, Actions, Column, MagSnapshot, MODEL_SOURCE};
use crate::calib_ui::{
    action_button, body_panel, boot_after, chip_line, text, Boot, TagKind, IDENTITY_WAIT,
};
use crate::fmt::{num, MISSING};
use crate::table::{table, Columns, Row, Verdict};
use crate::theme::Tokens;
use crate::widgets::{self, Icon};

/// Il titolo della sezione dopo il riavvio.
pub const TITLE: &str = "Verifica dopo il riavvio";
/// Il titolo della sezione sulla calibrazione già salvata.
pub const SAVED_TITLE: &str = "Calibrazione salvata";
/// Il pannello e il pulsante che aprono la verifica della calibrazione già
/// salvata, e quello che la chiude.
pub const CHECK_TITLE: &str = "Verifica della bussola";
pub const CHECK: &str = "Verifica la bussola";
pub const CLOSE: &str = "Chiudi la verifica";
/// Che cosa fa la verifica della calibrazione già salvata.
pub const CHECK_NOTE: &str = "Controlla la calibrazione già salvata sulla scheda senza rifarla: \
                              i PreArm della scheda, il campo contro la fascia dell'armamento, \
                              l'inclinazione contro il modello WMM2025, il giro lento e la prua \
                              camminando. Il modello e la prua chiedono il fix GPS 3D. Nessun \
                              comando alla scheda.";
/// Perché il pulsante della verifica è spento.
pub const OFFLINE: &str = "Serve la scheda collegata";
/// La parola della pastiglia quando la verifica non si può ancora fare.
pub const NOT_YET: &str = "Non ancora verificabile";
/// Il valore di un dato che non c'è.
pub const NOT_READ: &str = "non letto";
/// Il valore di un parametro letto ma non noto adesso (`Doubt`).
pub const IN_DOUBT: &str = "in dubbio";
/// La riga del verdetto senza PreArm sulla bussola.
pub const NO_PREARM: &str = "nessun PreArm ricevuto";
/// Il controllo della riga del verdetto.
pub const VERDICT: &str = "Verdetto della scheda";
/// Il collegamento è caduto dopo il ritorno della scheda.
pub const LINK_LOST: &str =
    "Collegamento perso: la verifica riprende quando la scheda torna e i suoi parametri sono riletti.";
/// Perché un PreArm sulla bussola può mancare anche con un problema
/// (`MagPrearm`, master).
pub const WHY_NO_PREARM: [&str; 4] = [
    "la scheda si ferma al primo controllo fallito;",
    "senza la bussola principale usata per la prua, o con il bit della bussola di \
     ARMING_SKIPCHK, i controlli della bussola non si fanno;",
    "i PreArm si mostrano solo ogni 30 s;",
    "con il drone armato i PreArm non arrivano.",
];
const WHY_NO_PREARM_HEAD: &str =
    "Nessun PreArm non vuol dire «ok»: un testo può mancare anche con un problema, perché";

/// Il giro lento e i suoi pulsanti.
pub const SPIN_TITLE: &str = "Giro lento";
pub const SPIN: &str = "Gira lentamente il drone";
/// La prua camminando e i suoi pulsanti.
pub const WALK_TITLE: &str = "Prua camminando";
pub const WALK: &str = "Cammina dritto";
/// Chiude una raccolta (giro lento o prua).
pub const DONE: &str = "Fine";

/// I controlli per bussola: calibrazione salvata, uso, orientamento.
struct CompassLabels {
    saved: &'static str,
    used: &'static str,
    orient: &'static str,
}

const LABELS: [CompassLabels; 3] = [
    CompassLabels {
        saved: "Bussola 0: calibrazione",
        used: "Bussola 0: uso per la prua",
        orient: "Bussola 0: orientamento",
    },
    CompassLabels {
        saved: "Bussola 1: calibrazione",
        used: "Bussola 1: uso per la prua",
        orient: "Bussola 1: orientamento",
    },
    CompassLabels {
        saved: "Bussola 2: calibrazione",
        used: "Bussola 2: uso per la prua",
        orient: "Bussola 2: orientamento",
    },
];

/// `COMPASS_USE*` per priorità: `_use_for_yaw` è indicizzato per `Priority`
/// (`AP_Compass.h`, `AP_Compass.cpp`, master); offset, ID e orientamento sono
/// per istanza.
const USE_PARAMS: [&str; 3] = ["COMPASS_USE", "COMPASS_USE2", "COMPASS_USE3"];

const FIELD_0: &str = "Campo della bussola 0";
const FIELD_1: &str = "Campo della bussola 1";
const AGREEMENT: &str = "Accordo fra le bussole 0 e 1";
const AGREEMENT_2: &str = "Accordo con la bussola 2";
const INCLINATION: &str = "Inclinazione misurata";
const MODEL_B: &str = "Intensità del modello";
const MODEL_I: &str = "Inclinazione attesa";
const DELTA_I: &str = "Differenza d'inclinazione";
/// Senza fix 3D il modello non si chiama.
pub const NEEDS_FIX: &str = "Serve il fix GPS 3D";
const SAMPLES: &str = "Campioni";
const B_SPREAD: &str = "Dispersione di |B|";
const I_SPREAD: &str = "Dispersione dell'inclinazione";
const HEADING: &str = "Prua contro rotta GPS";

fn row(
    check: &'static str,
    value: impl Into<String>,
    source: impl Into<String>,
    verdict: Option<Verdict>,
) -> Row {
    Row {
        check,
        value: value.into(),
        source: source.into(),
        hint: None,
        verdict,
    }
}

/// Un numero con il segno sempre scritto: "+60,0", "−2,5", "0,0".
fn signed(v: f64, decimals: usize) -> String {
    let n = num(Some(v), decimals);
    if v > 0.0 && n.chars().any(|c| c.is_ascii_digit() && c != '0') {
        format!("+{n}")
    } else {
        n
    }
}

/// Il riavvio è partito dopo l'ultimo «Accetta»: la verifica lo riguarda.
pub fn after_accept(s: &MagSnapshot) -> bool {
    match (s.mag.accept, s.reboot.sent_at) {
        (Some(a), Some(r)) => r >= a.sent_at,
        _ => false,
    }
}

/// Da dove parte la verifica.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mode {
    /// Dopo il riavvio che segue un «Accetta»: anche i parametri di questo
    /// avvio contro il rapporto accettato.
    AfterReboot,
    /// Dal pulsante «Verifica la bussola», sulla calibrazione già salvata:
    /// senza un rapporto di questa sessione da confrontare.
    Saved,
}

impl Mode {
    pub fn title(self) -> &'static str {
        match self {
            Mode::AfterReboot => TITLE,
            Mode::Saved => SAVED_TITLE,
        }
    }

    fn note(self) -> &'static str {
        match self {
            Mode::AfterReboot => "dati di questo avvio della scheda",
            Mode::Saved => "dati di adesso della scheda",
        }
    }

    /// Quando valgono i PreArm della tabella, in parole.
    fn when(self) -> &'static str {
        match self {
            Mode::AfterReboot => "dopo il riavvio",
            Mode::Saved => "in questo momento",
        }
    }

    /// Perché la verifica non si può ancora fare; `None` quando si può.
    pub fn waiting(self, s: &MagSnapshot) -> Option<String> {
        if !s.board.connected {
            return Some(LINK_LOST.to_string());
        }
        if !s.board.identity_confirmed {
            return Some(format!(
                "{IDENTITY_WAIT}. La verifica legge solo i dati di questa scheda."
            ));
        }
        if self == Mode::AfterReboot {
            if let Some(why) = reboot_wait(s) {
                return Some(why);
            }
        }
        self.download_wait(s.download.as_ref())
    }

    /// Che cosa manca allo scaricamento dei parametri; `None` quando è
    /// completo.
    fn download_wait(self, d: Option<&Download>) -> Option<String> {
        let after = self == Mode::AfterReboot;
        match d {
            Some(Download::Complete) => None,
            Some(Download::Running { received, total }) => Some(if after {
                format!("Aspetto i parametri riletti dopo il riavvio: {received} di {total}.")
            } else {
                format!("Aspetto i parametri della scheda: {received} di {total}.")
            }),
            Some(Download::Incomplete { received, total }) => Some(format!(
                "Lo scaricamento dei parametri{} è finito con dei valori mancanti \
                 ({received} di {total}): rileggi i parametri.",
                if after { " dopo il riavvio" } else { "" }
            )),
            Some(Download::Idle | Download::Stale) | None => Some(
                if after {
                    "Aspetto che riparta lo scaricamento dei parametri dopo il riavvio."
                } else {
                    "Aspetto lo scaricamento dei parametri della scheda."
                }
                .to_string(),
            ),
        }
    }
}

/// Che cosa manca perché il riavvio dopo l'«Accetta» sia provato: la scheda
/// tornata e un avvio nuovo secondo il suo orologio.
fn reboot_wait(s: &MagSnapshot) -> Option<String> {
    if !s.reboot.back {
        return Some("Riavvio mandato: aspetto che la scheda torni.".to_string());
    }
    match boot_after(s.reboot.sent_at, s.board_clock) {
        Boot::Proven => None,
        Boot::Unknown => Some(
            "Riavvio non provato: la scheda è tornata, e il suo orologio non dice ancora se \
             è ripartita dopo il comando. Aspetto ATTITUDE o SCALED_IMU2."
                .to_string(),
        ),
        Boot::NotRebooted {
            board_ms,
            since_command_ms,
        } => Some(format!(
            "Riavvio non avvenuto: l'orologio della scheda dice che è accesa da {} s, e il \
             comando di riavvio era partito {} s prima di quel dato. Riavvia la FC di nuovo.",
            num(Some(board_ms as f64 / 1000.0), 1),
            num(Some(since_command_ms as f64 / 1000.0), 1)
        )),
    }
}

/// Le righe del verdetto: i PreArm della scheda sulla bussola fra quelli
/// attuali (`prearm`), una volta per tipo, con il testo della scheda. Senza
/// nessuno, «nessun PreArm ricevuto» senza esito: non vuol dire «ok».
pub fn verdict_rows(prearm: &[String], prearm_ok: Option<bool>, mode: Mode) -> Vec<Row> {
    let when = mode.when();
    let mut seen: Vec<MagPrearm> = Vec::new();
    let mut rows = Vec::new();
    for line in prearm {
        let Some(kind) = MagPrearm::from_statustext(line) else {
            continue;
        };
        if seen.contains(&kind) {
            continue;
        }
        seen.push(kind);
        let said = line
            .strip_prefix("PreArm: ")
            .or_else(|| line.strip_prefix("Arm: "))
            .unwrap_or(line);
        let verdict = match kind {
            MagPrearm::CalibrationRunning => Verdict::Warn("In corso"),
            MagPrearm::RequiresReboot | MagPrearm::OrderChanged => Verdict::Warn("Riavvio"),
            MagPrearm::NotCalibrated => Verdict::Bad("Da calibrare"),
            MagPrearm::NotHealthy => Verdict::Bad("Guasta"),
            MagPrearm::NotFound => Verdict::Bad("Assente"),
            MagPrearm::OffsetsTooHigh => Verdict::Bad("Offset alti"),
            MagPrearm::FieldRange | MagPrearm::EarthField => Verdict::Bad("Campo"),
            MagPrearm::Inconsistent => Verdict::Bad("Incoerenti"),
        };
        rows.push(row(
            VERDICT,
            said,
            format!(
                "{} Dai PreArm della scheda, {when} (la scheda conta le bussole da 1).",
                kind.sentence()
            ),
            Some(verdict),
        ));
    }
    if rows.is_empty() {
        let source = if prearm_ok == Some(true) {
            format!(
                "La scheda segnala i controlli d'armamento superati (SYS_STATUS) e nessun \
                 PreArm sulla bussola {when}. Non vuol dire «ok»: vedi sotto la tabella."
            )
        } else {
            format!(
                "Dai PreArm della scheda, {when}: nessuno sulla bussola, e il primo giro di \
                 PreArm può arrivare più tardi. Non vuol dire «ok»: vedi sotto la tabella."
            )
        };
        rows.push(row(VERDICT, NO_PREARM, source, None));
    }
    rows
}

/// I valori di `SAVED_PARAMS` di questo avvio, come li ha la scheda.
fn after_reboot(p: &dyn ParamLookup) -> BTreeMap<String, f32> {
    SAVED_PARAMS
        .iter()
        .filter_map(|n| p.value(n).map(|v| (n.to_string(), v)))
        .collect()
}

/// Perché `name` non ha un valore: un dubbio è «in dubbio», mai «non letto».
fn unknown(p: &dyn ParamLookup, name: &str) -> (&'static str, String) {
    match p.doubt(name) {
        Some(Doubt::Writing) => (
            IN_DOUBT,
            format!("{name} in dubbio: scrittura in corso, aspetta la risposta della scheda"),
        ),
        Some(Doubt::Uncertain) => (
            IN_DOUBT,
            format!("{name} in dubbio: valore incerto sulla scheda, rileggi i parametri"),
        ),
        None => (NOT_READ, format!("{name} non letto: assente sulla scheda")),
    }
}

/// La riga della calibrazione salvata: i parametri di questo avvio contro il
/// rapporto accettato (`save_check`), con ogni valore diverso accanto al suo.
fn saved_row(label: &'static str, r: &MagReport, p: &dyn ParamLookup, check: &SaveCheck) -> Row {
    let from = format!(
        "parametri riletti dopo il riavvio contro il rapporto accettato · {COMPUTED_SOURCE}"
    );
    match &check.verdict {
        SaveVerdict::Saved => {
            let skipped = if check.skipped.is_empty() {
                String::new()
            } else {
                format!(
                    " · non presenti in questo firmware: {}",
                    check.skipped.join(", ")
                )
            };
            row(
                label,
                "uguale al rapporto",
                format!(
                    "offset, diagonale, fuori diagonale e scala dell'istanza {}, con l'ID del \
                     sensore · {from}{skipped}",
                    check.instance.map_or(0, |i| i + 1)
                ),
                Some(Verdict::Ok),
            )
        }
        SaveVerdict::Differs(names) => {
            let values = check
                .instance
                .map(|i| compared_values(r, i))
                .unwrap_or_default();
            let pairs: Vec<String> = names
                .iter()
                .map(|n| {
                    let want = values.iter().find(|(m, _)| m == n).map(|(_, v)| *v);
                    format!("{n} {} (rapporto {})", exact(p.value(n)), exact(want))
                })
                .collect();
            row(
                label,
                match names.len() {
                    1 => "1 diverso".to_string(),
                    n => format!("{n} diversi"),
                },
                format!(
                    "La scheda non tiene la calibrazione accettata: {} · {from}",
                    pairs.join("; ")
                ),
                Some(Verdict::Bad("Diversa")),
            )
        }
        SaveVerdict::NotReread(names) => {
            let (word, why) = names
                .first()
                .map_or((NOT_READ, String::new()), |n| unknown(p, n));
            row(label, word, format!("{why} · {from}"), None)
        }
        SaveVerdict::NoInstance => row(
            label,
            "ID non trovato",
            format!(
                "Nessun COMPASS_DEV_ID* di questo avvio è uguale all'ID della bussola nel suo \
                 COMPASS_PRIOn_ID: la scheda non tiene la calibrazione accettata · {from}"
            ),
            Some(Verdict::Bad("Diversa")),
        ),
    }
}

/// L'uso per la prua della bussola della priorità `priority`
/// (`COMPASS_USE*`).
fn used_row(label: &'static str, priority: u8, p: &dyn ParamLookup) -> Row {
    let Some(name) = USE_PARAMS.get(usize::from(priority)) else {
        return row(
            label,
            NOT_READ,
            "priorità senza COMPASS_USE*: non si sa quale sia",
            None,
        );
    };
    match p.value(name) {
        Some(v) if v != 0.0 => row(
            label,
            format!("{name} = {}", exact(Some(v))),
            "parametro letto dopo il riavvio: la scheda usa questa bussola per la prua",
            Some(Verdict::Ok),
        ),
        Some(v) => row(
            label,
            format!("{name} = {}", exact(Some(v))),
            "parametro letto dopo il riavvio: la scheda non usa questa bussola per la prua; \
             calibrata, ma esclusa (consiglio di G-Controller: rimettila a 1 se ti serve)",
            Some(Verdict::Warn("Non usata")),
        ),
        None => {
            let (word, why) = unknown(p, name);
            row(label, word, why, None)
        }
    }
}

/// L'orientamento dell'istanza dopo il riavvio. Il firmware lo scrive solo
/// per una bussola esterna con `COMPASS_AUTO_ROT` ≥ 2 e il controllo
/// dell'orientamento fatto (`_accept_calibration`, master): solo allora c'è
/// un valore atteso, quello trovato nel rapporto; altrimenti la riga dice il
/// valore senza esito.
fn orient_row(
    label: &'static str,
    r: &MagReport,
    instance: Option<u8>,
    p: &dyn ParamLookup,
    s: &MagSnapshot,
) -> Row {
    let Some(name) = instance.and_then(orient_param) else {
        return row(label, NOT_READ, "istanza non trovata", None);
    };
    let Some(v) = p.value(name) else {
        let (word, why) = unknown(p, name);
        return row(label, word, why, None);
    };
    let now = v as u8;
    let limits = limits_of(&s.slots(), r, &s.params);
    let written = orientation_checked(r, &limits)
        && limits.external == Some(true)
        && limits.auto_rot.is_some_and(|a| a >= 2)
        && r.new_orientation != r.old_orientation;
    if !written {
        return row(
            label,
            orientation_words(now),
            format!("{name} letto dopo il riavvio · l'«Accetta» non la cambia per questa bussola"),
            None,
        );
    }
    let ok = now == r.new_orientation;
    row(
        label,
        orientation_words(now),
        format!(
            "{name} letto dopo il riavvio contro la rotazione trovata nel rapporto («{}») · \
             {COMPUTED_SOURCE}",
            orientation_words(r.new_orientation)
        ),
        Some(if ok {
            Verdict::Ok
        } else {
            Verdict::Bad("Diverso")
        }),
    )
}

/// Le righe di ogni bussola del rapporto accettato, giudicate sui parametri
/// di questo avvio.
pub fn compass_rows(s: &MagSnapshot) -> Vec<Row> {
    let after = after_reboot(&s.params);
    let mut rows = Vec::new();
    for id in compasses(s.mag.mask) {
        let (Some(r), Some(labels)) = (s.mag.reports.get(&id), LABELS.get(usize::from(id))) else {
            continue;
        };
        let check = save_check(r, &s.params, &after);
        rows.push(saved_row(labels.saved, r, &s.params, &check));
        rows.push(used_row(labels.used, id, &s.params));
        rows.push(orient_row(labels.orient, r, check.instance, &s.params, s));
    }
    rows
}

fn to_v3(f: [f32; 3]) -> V3 {
    f.map(f64::from)
}

/// Perché la scheda non giudica la bussola della priorità `priority`: o non
/// la usa per la prua (`COMPASS_USE*` 0: `compass_checks` e
/// `Compass::consistent` la saltano, master), o il parametro non è letto.
fn not_judged(priority: u8, used: Option<bool>) -> String {
    let name = USE_PARAMS
        .get(usize::from(priority))
        .copied()
        .unwrap_or("COMPASS_USE*");
    match used {
        Some(false) => format!(
            "la scheda non usa la bussola {priority} per la prua ({name} = 0) e non la controlla"
        ),
        _ => format!("{name} non letto: non si sa se la scheda usa la bussola {priority}"),
    }
}

/// Il campo della bussola 0 contro la fascia dell'armamento, il campo della
/// bussola 1, il loro accordo (solo con una seconda bussola nell'elenco; la
/// terza non si controlla e lo dice) e l'inclinazione misurata. Un verdetto
/// solo per le bussole che la scheda usa per la prua (`COMPASS_USE*` letto e
/// non 0): le altre la scheda non le controlla, e la pagina non è più severa.
pub fn live_rows(s: &MagSnapshot) -> Vec<Row> {
    let slots = s.slots();
    let used = |priority: u8| {
        slots
            .iter()
            .find(|sl| sl.priority == priority)
            .and_then(|sl| sl.used)
    };
    let mut rows = Vec::new();
    let band = format!(
        "fascia dell'armamento {}–{} mG (limite del firmware)",
        num(Some(ARMING_FIELD_MG.0), 0),
        num(Some(ARMING_FIELD_MG.1), 0)
    );
    rows.push(match s.field {
        Some(f) => {
            let (len, ok) = arming_field(to_v3(f));
            let value = format!("{} mG", num(Some(len), 0));
            if used(0) == Some(true) {
                row(
                    FIELD_0,
                    value,
                    format!("RAW_IMU · {band} · {COMPUTED_SOURCE}"),
                    Some(if ok {
                        Verdict::Ok
                    } else {
                        Verdict::Bad("Fuori")
                    }),
                )
            } else {
                row(
                    FIELD_0,
                    value,
                    format!(
                        "RAW_IMU · {}; senza esito, e con COMPASS_USE = 0 la bussola principale \
                         della scheda non è più la priorità 0 di RAW_IMU",
                        not_judged(0, used(0))
                    ),
                    None,
                )
            }
        }
        None => row(FIELD_0, NOT_READ, "RAW_IMU senza bussola o scaduto", None),
    });
    let model = model_field(s);
    rows.push(model_b_row(model));
    if s.slots().iter().any(|sl| sl.priority == 1) {
        rows.push(match s.field2 {
            Some(f) => row(
                FIELD_1,
                format!("{} mG", num(Some(arming_field(to_v3(f)).0), 0)),
                "SCALED_IMU2 · senza esito: la scheda giudica la fascia solo sulla bussola 0",
                None,
            ),
            None => row(
                FIELD_1,
                NOT_READ,
                "SCALED_IMU2 senza bussola o scaduto",
                None,
            ),
        });
        let unjudged = [0u8, 1]
            .into_iter()
            .find(|&p| used(p) != Some(true))
            .map(|p| not_judged(p, used(p)));
        rows.push(match (s.field, s.field2) {
            (Some(a), Some(b)) => {
                let c = consistency(to_v3(a), to_v3(b));
                let deg = |v: Option<f64>| {
                    v.map_or_else(|| NOT_READ.to_string(), |d| format!("{}°", num(Some(d), 0)))
                };
                row(
                    AGREEMENT,
                    format!(
                        "{} · prua {} · Δ {} mG",
                        deg(c.xyz_deg),
                        deg(c.xy_deg),
                        num(Some(c.xy_length_mg), 0)
                    ),
                    match &unjudged {
                        Some(why) => format!("{why}: la scheda non ne controlla l'accordo"),
                        None => format!(
                            "angolo fra i campi ≤ {}°, sul piano ≤ {}°, differenza sul piano ≤ \
                             {} mG (limiti del firmware, «Compasses inconsistent») · \
                             {COMPUTED_SOURCE}",
                            num(Some(CONSISTENCY.xyz_deg), 0),
                            num(Some(CONSISTENCY.xy_deg), 0),
                            num(Some(CONSISTENCY.xy_length_mg), 0)
                        ),
                    },
                    unjudged.is_none().then(|| {
                        if c.ok() {
                            Verdict::Ok
                        } else {
                            Verdict::Bad("Incoerenti")
                        }
                    }),
                )
            }
            _ => row(
                AGREEMENT,
                NOT_READ,
                "serve il campo di tutte e due le bussole (RAW_IMU e SCALED_IMU2)",
                None,
            ),
        });
    }
    if slots.iter().any(|sl| sl.priority == 2) {
        rows.push(row(
            AGREEMENT_2,
            "non controllato",
            "SCALED_IMU3 non chiesto: i dati della bussola 2 non arrivano, quindi G-Controller \
             non ne controlla l'accordo; conta solo il PreArm «Compasses inconsistent» della \
             scheda (riga «Verdetto della scheda»)",
            None,
        ));
    }
    let incl = match (s.field, s.attitude) {
        (Some(f), Some(a)) => {
            measured_inclination_deg(to_v3(f), f64::from(a.roll), f64::from(a.pitch))
        }
        _ => None,
    };
    rows.push(match incl {
        Some(i) => row(
            INCLINATION,
            format!("{}°", signed(i, 1)),
            "RAW_IMU con rollio e beccheggio di ATTITUDE, positiva verso il basso · senza \
             esito: è un'indicazione, nessuna soglia",
            None,
        ),
        None => row(
            INCLINATION,
            NOT_READ,
            "servono RAW_IMU con la bussola e ATTITUDE",
            None,
        ),
    });
    rows.extend(model_i_rows(model, incl));
    rows
}

/// Le raccolte della pagina: il giro lento e la prua camminando. Ognuna
/// parte con il suo pulsante, che la ricomincia da zero, e finisce con
/// «Fine»; un campione conta una volta (l'istante della scheda del suo
/// messaggio).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Checks {
    pub spin: SpinCheck,
    pub spinning: bool,
    spin_last: Option<u64>,
    pub walk: HeadingCheck,
    pub walking: bool,
    walk_last: Option<u64>,
}

/// Quello che i pulsanti delle raccolte chiedono.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CheckAction {
    SpinStart,
    SpinStop,
    WalkStart,
    WalkStop,
}

impl Checks {
    pub fn apply(&mut self, a: CheckAction) {
        match a {
            CheckAction::SpinStart => {
                self.spin = SpinCheck::default();
                self.spin_last = None;
                self.spinning = true;
            }
            CheckAction::SpinStop => self.spinning = false,
            CheckAction::WalkStart => {
                self.walk = HeadingCheck::default();
                self.walk_last = None;
                self.walking = true;
            }
            CheckAction::WalkStop => self.walking = false,
        }
    }

    /// I campioni nuovi di `s`: il campo di RAW_IMU con l'assetto per il giro
    /// lento, la prua di ATTITUDE con la rotta di GPS_RAW_INT (solo con il
    /// fix 3D) per la prua.
    pub fn feed(&mut self, s: &MagSnapshot) {
        if self.spinning {
            if let (Some(f), Some(a), Some(at)) = (s.field, s.attitude, s.imu_ms) {
                if self.spin_last != Some(at) {
                    self.spin_last = Some(at);
                    self.spin
                        .push(to_v3(f), f64::from(a.roll), f64::from(a.pitch));
                }
            }
        }
        if self.walking && s.gps_fix.is_some_and(|f| f >= 3) {
            if let (Some(c), Some(a)) = (s.course, s.attitude) {
                if let (Some(cog), Some(speed)) = (c.cog_deg, c.speed_m_s) {
                    if self.walk_last != Some(c.at_ms) {
                        self.walk_last = Some(c.at_ms);
                        self.walk.push(
                            f64::from(a.yaw).to_degrees(),
                            f64::from(cog),
                            f64::from(speed),
                        );
                    }
                }
            }
        }
    }
}

/// Il giudizio del core sul modello per la tabella: «sbagliato» solo dove la
/// scheda rifiuterebbe, una tolleranza della procedura fuori è un consiglio.
fn model_verdict(v: wmm::Verdict) -> Verdict {
    match v {
        wmm::Verdict::Ok => Verdict::Ok,
        wmm::Verdict::Advice => Verdict::Warn("Oltre"),
        wmm::Verdict::Wrong => Verdict::Bad("Fuori"),
    }
}

/// Perché il modello non c'è, in parole: senza fix 3D (`None`) o fuori dal
/// modello (`Some(e)`, «modello scaduto» e gli altri motivi).
fn no_model(out: Option<OutOfModel>) -> String {
    let why = out.map_or(NEEDS_FIX, OutOfModel::text);
    format!("{why} · modello WMM2025 (NOAA)")
}

/// La fonte di un valore del modello, con la zona polare se c'è.
fn model_source(f: &MagneticField, more: &str) -> String {
    let zone = f
        .zone
        .text()
        .map_or_else(String::new, |z| format!(" · {z}"));
    format!("{MODEL_SOURCE}{more}{zone}")
}

/// L'intensità del modello accanto a quella misurata: nessun giudizio.
fn model_b_row(model: Option<Result<MagneticField, OutOfModel>>) -> Row {
    match model {
        Some(Ok(f)) => row(
            MODEL_B,
            format!("{} mG", num(Some(f.total_mgauss()), 0)),
            model_source(
                &f,
                "; coincide quasi per costruzione con il campo misurato (scale_factor porta il \
                 raggio all'intensità attesa), quindi non è un controllo",
            ),
            None,
        ),
        Some(Err(e)) => row(MODEL_B, MISSING, no_model(Some(e)), None),
        None => row(MODEL_B, MISSING, no_model(None), None),
    }
}

/// L'inclinazione attesa e la differenza dalla misurata `measured` contro
/// `POST_CAL.inclination_deg` (tolleranza della procedura).
fn model_i_rows(
    model: Option<Result<MagneticField, OutOfModel>>,
    measured: Option<f64>,
) -> [Row; 2] {
    let tol = format!(
        "|ΔI| ≤ {}° ({})",
        num(Some(POST_CAL.inclination_deg), 0),
        TagKind::Tolerance.text()
    );
    let f = match model {
        Some(Ok(f)) => f,
        missing => {
            let why = no_model(missing.and_then(Result::err));
            return [
                row(MODEL_I, MISSING, why.clone(), None),
                row(DELTA_I, MISSING, format!("{why} · {tol}"), None),
            ];
        }
    };
    [
        row(
            MODEL_I,
            format!("{}°", signed(f.inclination_deg, 1)),
            model_source(&f, ", positiva verso il basso"),
            None,
        ),
        match measured {
            Some(m) => row(
                DELTA_I,
                format!("{}°", signed(m - f.inclination_deg, 1)),
                format!("misurata meno attesa · {tol} · {COMPUTED_SOURCE}"),
                Some(model_verdict(inclination_check(&f, m).verdict)),
            ),
            None => row(
                DELTA_I,
                MISSING,
                format!("serve l'inclinazione misurata · {tol}"),
                None,
            ),
        },
    ]
}

/// Una tolleranza della procedura fuori è un consiglio, non un errore.
fn tolerance(ok: bool) -> Verdict {
    if ok {
        Verdict::Ok
    } else {
        Verdict::Warn("Oltre")
    }
}

/// Le righe del giro lento.
pub fn spin_rows(stats: Option<SpinStats>) -> Vec<Row> {
    let tag = TagKind::Tolerance.text();
    let Some(st) = stats else {
        return vec![row(SAMPLES, "0", "RAW_IMU con ATTITUDE", None)];
    };
    let judged = st.enough();
    let few = if judged {
        String::new()
    } else {
        format!(
            " · senza esito sotto {} campioni ({})",
            POST_CAL.spin_samples,
            TagKind::Choice.text()
        )
    };
    vec![
        row(
            SAMPLES,
            st.samples.to_string(),
            format!(
                "RAW_IMU con ATTITUDE · |B| medio {} mG",
                num(Some(st.b_mean_mg), 0)
            ),
            None,
        ),
        row(
            B_SPREAD,
            format!("{} %", num(Some(st.b_spread_pct), 1)),
            format!(
                "(max − min) / media ≤ {} % ({tag}) · {COMPUTED_SOURCE}{few}",
                num(Some(POST_CAL.b_spread_pct), 0)
            ),
            judged.then(|| tolerance(st.b_ok())),
        ),
        row(
            I_SPREAD,
            format!("{}°", num(Some(st.i_spread_deg), 1)),
            format!(
                "max − min ≤ {}° ({tag}), media {}° · {COMPUTED_SOURCE}{few}",
                num(Some(POST_CAL.i_spread_deg), 0),
                signed(st.i_mean_deg, 1)
            ),
            judged.then(|| tolerance(st.i_ok())),
        ),
    ]
}

/// Le righe della prua camminando.
pub fn walk_rows(walk: &HeadingCheck) -> Vec<Row> {
    let tag = TagKind::Tolerance.text();
    let n = walk.samples();
    let judged = n >= POST_CAL.walk_samples;
    let few = if judged {
        String::new()
    } else {
        format!(
            " · senza esito sotto {} campioni ({})",
            POST_CAL.walk_samples,
            TagKind::Choice.text()
        )
    };
    let mean = walk.mean_error_deg();
    vec![
        row(
            SAMPLES,
            n.to_string(),
            format!(
                "GPS_RAW_INT con il fix 3D ad almeno {} m/s ({tag})",
                num(Some(POST_CAL.walk_speed_m_s), 0)
            ),
            None,
        ),
        row(
            HEADING,
            mean.map_or_else(|| NOT_READ.to_string(), |e| format!("{}°", signed(e, 1))),
            format!(
                "media della prua dell'EKF della scheda (ATTITUDE, che usa la bussola) − rotta \
                 (GPS_RAW_INT), |errore| ≤ {}° ({tag}) · \
                 {COMPUTED_SOURCE}{few}",
                num(Some(POST_CAL.heading_deg), 0)
            ),
            mean.filter(|_| judged)
                .map(|e| tolerance(e.abs() <= POST_CAL.heading_deg)),
        ),
    ]
}

/// Una raccolta in un pannello: la spiegazione e il pulsante (`head`), poi
/// la tabella di quello che ha raccolto dal pulsante a «Fine».
fn collect_panel(ui: &mut Ui, t: &Tokens, title: &str, rows: &[Row], head: impl FnOnce(&mut Ui)) {
    widgets::titled_panel(
        ui,
        t,
        title,
        "dal pulsante a «Fine»",
        |_| {},
        |ui| {
            widgets::panel_body(ui, 16, |ui| {
                ui.spacing_mut().item_spacing.y = 10.0;
                head(ui);
            });
            let columns = Columns::new(ui, t, rows.iter());
            table(ui, t, columns, rows);
        },
    );
}

/// La sezione della verifica nel modo `mode`: la tabella quando si può fare,
/// altrimenti che cosa manca; sotto, il giro lento e la prua camminando. Il
/// confronto con il rapporto accettato c'è solo dopo il riavvio.
pub(super) fn verify_panel(ui: &mut Ui, c: &Column, mode: Mode, out: &mut Actions) {
    let Column { t, s, .. } = *c;
    if let Some(why) = mode.waiting(s) {
        body_panel(ui, t, mode.title(), |ui| {
            chip_line(ui, t, (Icon::Half, t.warn, "Non ancora"), NOT_YET);
            text(ui, t, &why, false);
        });
        return;
    }
    let mut rows = verdict_rows(&s.prearm, s.prearm_ok, mode);
    let none_heard = rows.iter().all(|r| r.verdict.is_none());
    if mode == Mode::AfterReboot {
        rows.extend(compass_rows(s));
    }
    rows.extend(live_rows(s));
    widgets::titled_panel(
        ui,
        t,
        mode.title(),
        mode.note(),
        |_| {},
        |ui| {
            let columns = Columns::new(ui, t, rows.iter());
            table(ui, t, columns, &rows);
            if none_heard {
                ui.add_space(10.0);
                widgets::panel_body(ui, 14, |ui| {
                    ui.spacing_mut().item_spacing.y = 4.0;
                    text(ui, t, WHY_NO_PREARM_HEAD, false);
                    for why in WHY_NO_PREARM {
                        text(ui, t, &format!("· {why}"), false);
                    }
                });
            }
        },
    );
    let checks = c.collect;
    collect_panel(ui, t, SPIN_TITLE, &spin_rows(checks.spin.stats()), |ui| {
        text(
            ui,
            t,
            "Gira il drone piano in tutte le direzioni, lontano dal metallo: con la bussola ben \
             calibrata |B| e l'inclinazione restano quasi fermi. Nessun comando alla scheda.",
            false,
        );
        collect_button(
            ui,
            t,
            checks.spinning,
            SPIN,
            out,
            CheckAction::SpinStart,
            CheckAction::SpinStop,
        );
    });
    collect_panel(ui, t, WALK_TITLE, &walk_rows(&checks.walk), |ui| {
        text(
            ui,
            t,
            "All'aperto con il fix GPS 3D, cammina dritto a passo svelto con il drone in piano e \
             il muso avanti: la prua della scheda deve seguire la rotta del GPS.",
            false,
        );
        if checks.walking && !s.gps_fix.is_some_and(|f| f >= 3) {
            chip_line(
                ui,
                t,
                (Icon::Alert, t.warn, "Attenzione"),
                "Serve il fix GPS 3D",
            );
        }
        collect_button(
            ui,
            t,
            checks.walking,
            WALK,
            out,
            CheckAction::WalkStart,
            CheckAction::WalkStop,
        );
    });
}

/// Il pulsante che avvia una raccolta o, a raccolta in corso, «Fine».
fn collect_button(
    ui: &mut Ui,
    t: &Tokens,
    running: bool,
    label: &str,
    out: &mut Actions,
    start: CheckAction,
    stop: CheckAction,
) {
    if running {
        if action_button(ui, t, DONE, None, true, None) {
            out.checks.push(stop);
        }
    } else if action_button(ui, t, label, None, false, None) {
        out.checks.push(start);
    }
}

/// Il pannello che apre e chiude la verifica della calibrazione già salvata
/// (`Mode::Saved`), prima di una calibrazione; spento senza la scheda
/// collegata. Dà il nuovo stato quando il pulsante è premuto.
pub(super) fn check_entry(ui: &mut Ui, t: &Tokens, s: &MagSnapshot, open: bool) -> Option<bool> {
    let mut pressed = None;
    body_panel(ui, t, CHECK_TITLE, |ui| {
        text(ui, t, CHECK_NOTE, false);
        if open {
            if action_button(ui, t, CLOSE, None, false, None) {
                pressed = Some(false);
            }
        } else {
            let blocked = (!s.board.connected).then_some(OFFLINE);
            if action_button(ui, t, CHECK, None, false, blocked) {
                pressed = Some(true);
            }
        }
    });
    pressed
}
