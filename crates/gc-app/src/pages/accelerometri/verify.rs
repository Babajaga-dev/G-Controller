//! La verifica dopo il riavvio che segue una calibrazione delle sei pose
//! riuscita (spec, Accelerometri › Dopo la calibrazione).
//!
//! Si legge solo quello che è di questo avvio di questa scheda: la sezione
//! compare quando la scheda è tornata dopo il riavvio (`RebootTrack::back` o
//! `AccelView::restarted_after_success`), e la tabella c'è solo a
//! collegamento vivo, con l'identità della scheda confermata, un avvio nuovo
//! provato dall'orologio della scheda (`boot`) e i parametri di nuovo
//! `Complete`: a ogni ritorno il worker butta i parametri e li riscarica,
//! quindi uno scaricamento completo è di questo avvio. Prima, «Non ancora
//! verificabile» con quello che manca, mai un verdetto su valori vecchi.
//!
//! Due provenienze, separate come in `calc::accel_check`: in cima il verdetto
//! della scheda (i suoi PreArm, «nessun PreArm ricevuto» se non ne è arrivato
//! nessuno, mai «Ok»), poi i calcoli di G-Controller (`COMPUTED_SOURCE`), che
//! non sono mai l'Ok della calibrazione. Un valore che manca è «non letto», uno
//! in dubbio (`ParamLookup::doubt`) «in dubbio», con il motivo; mai un valore
//! predefinito.
//!
//! «Rifai le sei pose» non manda niente alla scheda: segue RAW_IMU e
//! SCALED_IMU2 (dopo il riavvio portano valori calibrati) con un `PoseMonitor`
//! e segna «Letta» una posa ferma 1,3 s con tutte e due le IMU entro la
//! tolleranza di `accel_check::VERIFY`.

use eframe::egui::Ui;
use gc_core::calc::accel_check::{
    arming_accel_difference, offsets_within_firmware, partial_param_check, read_vector,
    scales_within_firmware, verify_reading, within_arming_threshold, within_range, AccelPrearm,
    AccelSlot, CaltempRecord, PartialCheck, PrearmHeard, ACCEL_SLOTS, AXES, CALTEMP_UNSET,
    COMPUTED_SOURCE, CONSISTENCY_HOLD_MS, GRAVITY_MSS, PARTIAL_CHECK_LABEL, SCALE_MAX, SCALE_MIN,
    VERIFY,
};
use gc_core::calc::pose::{AccelPose, ImuSample, PoseMonitor, PoseVerdict, HOLD, PROCEDURE};
use gc_core::calc::V3;
use gc_core::checks::{Doubt, ParamLookup};
use gc_core::link::Gcs;
use gc_core::params::meta::MetaDb;
use gc_core::params::Download;
use gc_core::vehicle::{Attitude, Imu, StatusText};

use super::conditions::{IDENTITY_WAIT, IMU_NAMES};
use super::stage::{drawing, stage_height, strip, TileState, TileWords};
use super::{body_panel, chip_line, reboot_block, text, AccelSnapshot, Actions, RebootAt};
use crate::calib_ui::{action_button, ParamCopy, TagKind};
use crate::fmt::num;
use crate::table::{table, Columns, Row, Verdict};
use crate::widgets::{self, Icon};

/// Il titolo della sezione.
pub const TITLE: &str = "Verifica dopo il riavvio";
/// La parola della pastiglia quando la verifica non si può ancora fare.
pub const NOT_YET: &str = "Non ancora verificabile";
/// Il valore di un parametro o di un dato che non c'è.
pub const NOT_READ: &str = "non letto";
/// Il valore di un parametro letto ma non noto adesso (`Doubt`).
pub const IN_DOUBT: &str = "in dubbio";
/// La riga del verdetto quando la scheda non ha mandato nessun PreArm sugli
/// accelerometri dopo il riavvio.
pub const NO_PREARM: &str = "nessun PreArm ricevuto";
/// Il controllo della riga del verdetto.
pub const VERDICT: &str = "Verdetto della scheda";
/// Il controllo parziale dai parametri.
pub const PARTIAL: &str = "Controllo parziale dai parametri";
/// La differenza fra le IMU con la formula dell'armamento.
pub const DIFFERENCE: &str = "Differenza fra le IMU";
/// Rollio e beccheggio di ATTITUDE.
pub const ATTITUDE: &str = "Rollio e beccheggio";
/// Il collegamento è caduto dopo il ritorno della scheda.
pub const LINK_LOST: &str =
    "Collegamento perso: la verifica riprende quando la scheda torna e i suoi parametri sono riletti.";
/// Il titolo del pannello delle pose rifatte e i suoi pulsanti.
pub const REDO_TITLE: &str = "Le sei pose dopo il riavvio";
pub const REDO: &str = "Rifai le sei pose";
pub const REDO_STOP: &str = "Smetti di rifare le pose";
/// Il pulsante della rilettura dei parametri, lo stesso della Panoramica.
pub const REREAD: &str = "Rileggi i parametri";
/// Che cosa vuol dire «Rifai le sei pose», con le soglie di `HOLD` e `VERIFY`.
fn redo_note() -> String {
    format!(
        "Nessun comando alla scheda: G-Controller legge RAW_IMU e SCALED_IMU2, che dopo il \
         riavvio portano i valori calibrati. Una posa è «Letta» quando resta ferma {} s con \
         tutte e due le IMU entro {}° e {} mG dal valore atteso ({}).",
        num(Some(HOLD.as_secs_f64()), 1),
        num(Some(VERIFY.angle_deg), 0),
        num(Some(VERIFY.norm_mg), 0),
        TagKind::Tolerance.text()
    )
}
/// Le parole delle tessere delle pose rifatte.
const READ_WORDS: TileWords = TileWords {
    done: "Letta",
    now: "In corso",
    todo: "Da leggere",
};
/// Tutte e sei le pose lette.
pub const ALL_READ: &str = "Tutte e sei le pose lette: ogni IMU legge ±1000 mG sull'asse giusto.";
/// L'altezza del disegno della posa rifatta: proporzioni della pagina, fra 200
/// e 300 px (la sezione sta sotto la tabella, il disegno non serve grande).
const REDO_STAGE_MIN: f32 = 200.0;
const REDO_STAGE_MAX: f32 = 300.0;

/// Perché un PreArm sugli accelerometri può mancare anche con un problema
/// (`AccelPrearm`, master 4.8.0-dev).
pub const WHY_NO_PREARM: [&str; 5] = [
    "la scheda si ferma al primo controllo fallito, e «Gyros not healthy», «Gyros not \
     calibrated» e «Accels not healthy» vengono prima;",
    "il bit INS di ARMING_SKIPCHK salta questi controlli;",
    "i PreArm si mostrano solo ogni 30 s, e mai con DISABLE_PREARM_DISPLAY di ARMING_OPTIONS;",
    "il firmware master toglie il controllo della coerenza con \
     AP_ARMING_IMU_CONSISTENCY_CHECK_TIME_MS a 0;",
    "con il drone armato i PreArm non arrivano.",
];
const WHY_NO_PREARM_HEAD: &str =
    "Nessun PreArm non vuol dire «ok»: un testo può mancare anche con un problema, perché";

/// La soglia della differenza fra le IMU all'armamento.
const ACCTHRESH: &str = "ARMING_ACCTHRESH";

/// I controlli di un'IMU nella tabella.
struct ImuLabels {
    offsets_fw: &'static str,
    offsets_meta: &'static str,
    scales: &'static str,
    caltemp: &'static str,
}

const LABELS: [ImuLabels; 2] = [
    ImuLabels {
        offsets_fw: "IMU 1: offset entro 1 g",
        offsets_meta: "IMU 1: offset entro i metadati",
        scales: "IMU 1: scale",
        caltemp: "IMU 1: temperatura di calibrazione",
    },
    ImuLabels {
        offsets_fw: "IMU 2: offset entro 1 g",
        offsets_meta: "IMU 2: offset entro i metadati",
        scales: "IMU 2: scale",
        caltemp: "IMU 2: temperatura di calibrazione",
    },
];

/// I nomi che la verifica legge: quelli degli slot di `accel_check` e
/// `ARMING_ACCTHRESH`.
fn names() -> Vec<String> {
    let mut out = vec![ACCTHRESH.to_string()];
    for slot in ACCEL_SLOTS {
        out.push(slot.id.to_string());
        out.push(slot.caltemp.to_string());
        for axis in AXES {
            out.push(format!("{}{axis}", slot.offs_prefix));
            out.push(format!("{}{axis}", slot.scal_prefix));
        }
    }
    out
}

impl ParamCopy {
    /// La copia dei soli parametri che la verifica legge.
    pub fn read(p: &dyn ParamLookup) -> ParamCopy {
        ParamCopy::of(p, names())
    }
}

/// Perché `name` non ha un valore: la parola della colonna dei valori e la
/// frase. Un dubbio è «in dubbio», mai «non letto».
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
        None if p.all_read() => (NOT_READ, format!("{name} non letto: assente sulla scheda")),
        None => (
            NOT_READ,
            format!("{name} non letto: non ancora arrivato dalla scheda"),
        ),
    }
}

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

fn unknown_row(check: &'static str, p: &dyn ParamLookup, name: &str) -> Row {
    let (word, why) = unknown(p, name);
    row(check, word, why, None)
}

/// Tre valori con `decimals` decimali, separati da " · ".
fn triple(v: [f32; 3], decimals: usize) -> String {
    v.iter()
        .map(|x| num(Some(f64::from(*x)), decimals))
        .collect::<Vec<_>>()
        .join(" · ")
}

/// L'esito di un confronto con un limite.
fn limit(ok: bool) -> Verdict {
    if ok {
        Verdict::Ok
    } else {
        Verdict::Bad("Fuori")
    }
}

/// Le righe di un'IMU: offset contro 1 g e contro i metadati, scale contro
/// 0,8-1,2, la temperatura di calibrazione accanto a quella attuale.
fn imu_rows(
    p: &dyn ParamLookup,
    meta: &MetaDb,
    slot: &AccelSlot,
    labels: &ImuLabels,
    message: &str,
    temp: Option<f32>,
) -> Vec<Row> {
    let (offs, scal, caltemp) = (slot.offs_prefix, slot.scal_prefix, slot.caltemp);
    let mut rows = Vec::new();
    match read_vector(p, offs) {
        Ok(v) => {
            let value = format!("{} m/s²", triple(v, 3));
            rows.push(row(
                labels.offsets_fw,
                value.clone(),
                format!(
                    "limite del firmware ±{} m/s² (1 g) · {COMPUTED_SOURCE}",
                    num(Some(f64::from(GRAVITY_MSS)), 5)
                ),
                Some(limit(offsets_within_firmware(v))),
            ));
            let x = format!("{offs}X");
            rows.push(match meta.get(&x).and_then(|m| m.range) {
                Some(range) => row(
                    labels.offsets_meta,
                    value,
                    format!(
                        "intervallo dei metadati da {} a {} m/s² · {COMPUTED_SOURCE}",
                        num(Some(range.0), 1),
                        num(Some(range.1), 1)
                    ),
                    Some(limit(within_range(v, range))),
                ),
                None => row(
                    labels.offsets_meta,
                    value,
                    format!("intervallo dei metadati di {x} non noto: nessun confronto"),
                    None,
                ),
            });
        }
        Err(name) => {
            rows.push(unknown_row(labels.offsets_fw, p, &name));
            rows.push(unknown_row(labels.offsets_meta, p, &name));
        }
    }
    rows.push(match read_vector(p, scal) {
        Ok(v) => row(
            labels.scales,
            triple(v, 3),
            format!(
                "limite del firmware da {} a {} · {COMPUTED_SOURCE}",
                num(Some(f64::from(SCALE_MIN)), 1),
                num(Some(f64::from(SCALE_MAX)), 1)
            ),
            Some(limit(scales_within_firmware(v))),
        ),
        Err(name) => unknown_row(labels.scales, p, &name),
    });
    rows.push(caltemp_row(p, caltemp, labels.caltemp, message, temp));
    rows
}

/// `INS_ACCn_CALTEMP` con la frase di `CaltempRecord` e la temperatura
/// attuale dell'IMU. Senza esito: la temperatura non dice se la calibrazione
/// è buona.
fn caltemp_row(
    p: &dyn ParamLookup,
    name: &str,
    label: &'static str,
    message: &str,
    temp: Option<f32>,
) -> Row {
    let now = match temp {
        Some(t) => format!(
            "Temperatura attuale: {} °C ({message}).",
            num(Some(f64::from(t)), 1)
        ),
        None => format!("Temperatura attuale non letta: nessun campione recente di {message}."),
    };
    match p.value(name) {
        Some(v) => {
            let record = CaltempRecord::from_param(Some(v));
            let value = match record {
                CaltempRecord::Recorded(t) => format!("{} °C", num(Some(f64::from(t)), 1)),
                CaltempRecord::NotRecorded => num(Some(f64::from(CALTEMP_UNSET)), 0),
                CaltempRecord::Unread => NOT_READ.to_string(),
            };
            row(label, value, format!("{} {now}", record.sentence()), None)
        }
        None => {
            let (word, why) = unknown(p, name);
            row(label, word, format!("{why}. {now}"), None)
        }
    }
}

/// Il controllo parziale (`partial_param_check`): mai il verdetto, lo dice la
/// sua etichetta.
fn partial_row(p: &dyn ParamLookup) -> Row {
    match partial_param_check(p) {
        PartialCheck::Unread { missing } => {
            let (word, why) = unknown(p, &missing);
            row(
                PARTIAL,
                word,
                format!("{PARTIAL_CHECK_LABEL} Controllo non fatto: {why}."),
                None,
            )
        }
        found @ PartialCheck::Findings(_) => {
            let sentences = found.sentences();
            let value = match sentences.len() {
                1 => "1 problema".to_string(),
                n => format!("{n} problemi"),
            };
            row(
                PARTIAL,
                value,
                format!(
                    "{PARTIAL_CHECK_LABEL} {} · {COMPUTED_SOURCE}",
                    sentences.join(" ")
                ),
                Some(Verdict::Bad("Problemi")),
            )
        }
        clean @ PartialCheck::NoFindingInReadParams => row(
            PARTIAL,
            "nessun problema",
            format!(
                "{PARTIAL_CHECK_LABEL} {} · {COMPUTED_SOURCE}",
                clean.sentences().join(" ")
            ),
            Some(Verdict::Ok),
        ),
    }
}

/// La differenza fra le IMU dal vivo (m/s²) con la formula dell'armamento,
/// contro `ARMING_ACCTHRESH` letto dalla scheda: senza soglia nessun confronto,
/// mai con il valore predefinito.
fn difference_row(p: &dyn ParamLookup, imu_ms2: [Option<V3>; 2]) -> Row {
    let note = format!(
        "numero istantaneo: la scheda vuole le IMU entro la soglia per {} s di fila",
        CONSISTENCY_HOLD_MS / 1000
    );
    let [Some(a1), Some(a2)] = imu_ms2 else {
        let missing: Vec<String> = imu_ms2
            .iter()
            .zip(IMU_NAMES)
            .filter(|(v, _)| v.is_none())
            .map(|(_, (name, message))| format!("{name} ({message})"))
            .collect();
        return row(
            DIFFERENCE,
            NOT_READ,
            format!(
                "Nessun campione recente da {}: la differenza vuole tutte e due le IMU.",
                missing.join(" e ")
            ),
            None,
        );
    };
    let d = arming_accel_difference(a1, a2);
    let value = format!("{} m/s²", num(Some(d), 2));
    match p.value(ACCTHRESH) {
        Some(threshold) => {
            let threshold = f64::from(threshold);
            row(
                DIFFERENCE,
                value,
                format!(
                    "formula dell'armamento contro {ACCTHRESH} {} m/s², letto dalla scheda · \
                     {note} · {COMPUTED_SOURCE}",
                    num(Some(threshold), 2)
                ),
                Some(if within_arming_threshold(d, threshold) {
                    Verdict::Ok
                } else {
                    Verdict::Bad("Oltre")
                }),
            )
        }
        None => {
            let (_, why) = unknown(p, ACCTHRESH);
            row(
                DIFFERENCE,
                value,
                format!(
                    "formula dell'armamento; nessun confronto, mai con un valore predefinito: \
                     {why} · {note} · {COMPUTED_SOURCE}"
                ),
                None,
            )
        }
    }
}

/// Le righe calcolate da G-Controller (`COMPUTED_SOURCE`) sui parametri riletti
/// dopo il riavvio e sulle IMU dal vivo: per ogni IMU offset contro 1 g e
/// contro i metadati, scale contro 0,8-1,2, la temperatura di calibrazione
/// accanto a quella attuale (`temps`, °C); il controllo parziale; la
/// differenza fra le IMU (`imu_ms2`, m/s²) contro `ARMING_ACCTHRESH`. Nessuna
/// è il verdetto della calibrazione.
pub fn verify_rows(
    params: &dyn ParamLookup,
    meta: &MetaDb,
    imu_ms2: [Option<V3>; 2],
    temps: [Option<f32>; 2],
) -> Vec<Row> {
    let mut rows = Vec::new();
    for (((slot, labels), (_, message)), temp) in
        ACCEL_SLOTS.iter().zip(&LABELS).zip(IMU_NAMES).zip(temps)
    {
        rows.extend(imu_rows(params, meta, slot, labels, message, temp));
    }
    rows.push(partial_row(params));
    rows.push(difference_row(params, imu_ms2));
    rows
}

/// Il valore della riga di «Accels inconsistent» arrivato nei primi 10 s
/// dall'avvio, quando la scheda lo manda comunque.
pub const ROUTINE: &str = "testo di routine dei primi 10 s";

/// La riga o le righe del verdetto: i PreArm della scheda sugli accelerometri
/// dopo il riavvio. Senza nessuno, «nessun PreArm ricevuto» senza esito: non
/// vuol dire «ok». `prearm_ok` è il bit dei controlli d'armamento di
/// SYS_STATUS: vero, la riga lo dice (è un detto della scheda, sempre senza
/// esito: i motivi sotto la tabella valgono anche lì).
pub fn verdict_rows(heard: &[PrearmHeard], prearm_ok: Option<bool>) -> Vec<Row> {
    if heard.is_empty() {
        let source = if prearm_ok == Some(true) {
            "La scheda segnala i controlli d'armamento superati (SYS_STATUS) e nessun PreArm \
             sugli accelerometri dopo il riavvio. Non vuol dire «ok»: vedi sotto la tabella."
        } else {
            "Dai PreArm della scheda, dopo il riavvio: nessuno sugli accelerometri, e il primo \
             giro di PreArm può arrivare più tardi. Non vuol dire «ok»: vedi sotto la tabella."
        };
        return vec![row(VERDICT, NO_PREARM, source, None)];
    }
    heard.iter().map(prearm_row).collect()
}

/// Un istante della scheda in secondi, per le frasi.
fn board_s(ms: u64) -> String {
    format!("{} s", num(Some(ms as f64 / 1000.0), 1))
}

/// La riga di un PreArm ricevuto. «Accels inconsistent» nei primi 10 s
/// dall'avvio, sull'orologio della scheda, è il testo che la scheda manda
/// comunque (`CONSISTENCY_HOLD_MS`): senza esito, con le parole; dopo, è il
/// verdetto rosso; senza l'orologio della scheda, «Da verificare» (mai rosso,
/// mai «Ok»).
fn prearm_row(h: &PrearmHeard) -> Row {
    let from = "Dai PreArm della scheda, dopo il riavvio.";
    let sentence = h.text.sentence();
    let (value, source, verdict) = match (h.text, h.in_first_10_s(), h.board_ms) {
        (AccelPrearm::Inconsistent, Some(true), Some(ms)) => (
            format!("{} · {ROUTINE}", h.text.firmware_text()),
            format!(
                "{sentence} {from} Arrivato a {} dall'avvio, sull'orologio della scheda: dentro \
                 i primi {}.",
                board_s(ms),
                board_s(CONSISTENCY_HOLD_MS)
            ),
            None,
        ),
        (AccelPrearm::Inconsistent, _, Some(ms)) => (
            h.text.firmware_text().to_string(),
            format!(
                "{sentence} {from} Arrivato a {} dall'avvio, sull'orologio della scheda: dopo i \
                 primi {}.",
                board_s(ms),
                board_s(CONSISTENCY_HOLD_MS)
            ),
            Some(Verdict::Bad("Incoerenti")),
        ),
        (AccelPrearm::Inconsistent, _, None) => (
            h.text.firmware_text().to_string(),
            format!(
                "{sentence} {from} Non si sa se è dei primi {}: quando è arrivato non c'era \
                 ancora l'orologio della scheda di questo avvio. Aspetta il prossimo giro di \
                 PreArm (ogni 30 s).",
                board_s(CONSISTENCY_HOLD_MS)
            ),
            Some(Verdict::Warn("Da verificare")),
        ),
        (AccelPrearm::CalibrationNeeded, ..) => (
            h.text.firmware_text().to_string(),
            format!("{sentence} {from}"),
            Some(Verdict::Bad("Da calibrare")),
        ),
        (AccelPrearm::RequiresReboot, ..) => (
            h.text.firmware_text().to_string(),
            format!("{sentence} {from}"),
            Some(Verdict::Warn("Riavvio")),
        ),
    };
    row(VERDICT, value, source, verdict)
}

/// Rollio e beccheggio di ATTITUDE, senza esito: è un'indicazione.
pub fn attitude_row(att: Option<Attitude>) -> Row {
    match att {
        Some(a) => row(
            ATTITUDE,
            format!(
                "{}° · {}°",
                num(Some(f64::from(a.roll).to_degrees()), 1),
                num(Some(f64::from(a.pitch).to_degrees()), 1)
            ),
            "ATTITUDE, sullo stesso piano della posa in piano · senza esito: è un'indicazione, \
             nessuna soglia",
            None,
        ),
        None => row(ATTITUDE, NOT_READ, "ATTITUDE non ricevuto o scaduto", None),
    }
}

/// I PreArm sugli accelerometri fra quelli attuali della scheda (`prearm`,
/// già solo di questo avvio), una volta per testo, con l'orologio della
/// scheda del suo ultimo arrivo (`StatusText::board_ms` in `board_texts`).
pub fn prearm_heard(prearm: &[String], board_texts: &[StatusText]) -> Vec<PrearmHeard> {
    let mut out: Vec<PrearmHeard> = Vec::new();
    for line in prearm {
        let Some(text) = AccelPrearm::from_statustext(line) else {
            continue;
        };
        if out.iter().any(|h| h.text == text) {
            continue;
        }
        let board_ms = board_texts
            .iter()
            .rev()
            .find(|m| m.text == *line)
            .and_then(|m| m.board_ms);
        out.push(PrearmHeard { text, board_ms });
    }
    out
}

/// Le accelerazioni delle due IMU in m/s²: RAW_IMU e SCALED_IMU2 portano mG
/// (il veicolo le tiene in g), × 9,80665 / 1000. Un campione scaduto è già
/// `None` nella copia.
pub fn imu_ms2(s: &AccelSnapshot) -> [Option<V3>; 2] {
    s.imu
        .map(|m| m.map(|m| m.acc_g.map(|g| f64::from(g) * f64::from(GRAVITY_MSS))))
}

/// Le temperature attuali delle due IMU.
pub fn temps(s: &AccelSnapshot) -> [Option<f32>; 2] {
    s.imu.map(|m| m.and_then(|m| m.temp_c))
}

pub use crate::calib_ui::Boot;

/// Se il riavvio dopo la riuscita è provato: il worker l'ha riconosciuto
/// (`restarted_after_success`, l'orologio della scheda tornato indietro), o
/// lo prova l'orologio della scheda (`calib_ui::boot_after`).
pub fn boot(s: &AccelSnapshot) -> Boot {
    if s.accel.restarted_after_success {
        return Boot::Proven;
    }
    crate::calib_ui::boot_after(s.reboot.sent_at, s.board_clock)
}

/// Perché la verifica non si può ancora fare; `None` quando si può: a
/// collegamento vivo, con l'identità della scheda confermata, un avvio nuovo
/// provato (`boot`) e i parametri riscaricati per intero dopo il riavvio.
pub fn waiting(s: &AccelSnapshot) -> Option<String> {
    if !s.board.connected {
        return Some(LINK_LOST.to_string());
    }
    if !s.board.identity_confirmed {
        return Some(format!(
            "{IDENTITY_WAIT}. La verifica legge solo i dati di questa scheda."
        ));
    }
    match boot(s) {
        Boot::Proven => {}
        Boot::Unknown => {
            return Some(
                "Riavvio non provato: la scheda è tornata dopo un silenzio del collegamento, e \
                 il suo orologio non dice ancora se è ripartita dopo il comando. Aspetto \
                 ATTITUDE o SCALED_IMU2."
                    .to_string(),
            )
        }
        Boot::NotRebooted {
            board_ms,
            since_command_ms,
        } => {
            return Some(format!(
                "Riavvio non avvenuto: l'orologio della scheda dice che è accesa da {}, e il \
                 comando di riavvio era partito {} prima di quel dato. Riavvia la FC di nuovo.",
                board_s(board_ms),
                board_s(since_command_ms)
            ))
        }
    }
    match &s.download {
        Some(Download::Complete) => None,
        Some(Download::Running { received, total }) => Some(format!(
            "Aspetto i parametri riletti dopo il riavvio: {received} di {total}."
        )),
        Some(Download::Incomplete { received, total }) => Some(format!(
            "Lo scaricamento dei parametri dopo il riavvio è finito con dei valori mancanti \
             ({received} di {total}): rileggi i parametri."
        )),
        Some(Download::Idle | Download::Stale) | None => {
            Some("Aspetto che riparta lo scaricamento dei parametri dopo il riavvio.".to_string())
        }
    }
}

/// La sezione della verifica: la tabella quando si può fare, altrimenti che
/// cosa manca; sotto, «Rifai le sei pose».
pub fn verify_panel(
    ui: &mut Ui,
    t: &crate::theme::Tokens,
    s: &AccelSnapshot,
    meta: &MetaDb,
    redo: &Redo,
    gcs: &Gcs,
    out: &mut Actions,
) {
    if let Some(why) = waiting(s) {
        body_panel(ui, t, TITLE, |ui| {
            chip_line(ui, t, (Icon::Half, t.warn, "Non ancora"), NOT_YET);
            text(ui, t, &why, false);
            let incomplete = matches!(s.download, Some(Download::Incomplete { .. }));
            if incomplete && s.board.connected && action_button(ui, t, REREAD, None, false, None) {
                out.reread = true;
            }
            if s.board.connected
                && s.board.identity_confirmed
                && matches!(boot(s), Boot::NotRebooted { .. })
            {
                reboot_block(ui, t, s, gcs, true, out, RebootAt::Panel("verifica"));
            }
        });
        return;
    }
    let heard = prearm_heard(&s.prearm, &s.board_texts);
    let mut rows = verdict_rows(&heard, s.prearm_ok);
    rows.extend(verify_rows(&s.params, meta, imu_ms2(s), temps(s)));
    rows.push(attitude_row(s.attitude));
    widgets::titled_panel(
        ui,
        t,
        TITLE,
        "dati di questo avvio della scheda",
        |_| {},
        |ui| {
            let columns = Columns::new(ui, t, rows.iter());
            table(ui, t, columns, &rows);
            if heard.is_empty() {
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
    redo_panel(ui, t, redo, out);
}

/// «Rifai le sei pose»: il pulsante o, a pose in corso, le sei tessere, il
/// disegno della posa da leggere e le letture delle due IMU.
fn redo_panel(ui: &mut Ui, t: &crate::theme::Tokens, redo: &Redo, out: &mut Actions) {
    body_panel(ui, t, REDO_TITLE, |ui| {
        text(ui, t, &redo_note(), false);
        if !redo.active() {
            if action_button(ui, t, REDO, None, true, None) {
                out.redo = Some(true);
            }
            return;
        }
        strip(ui, t, |pose| redo.tile(pose), READ_WORDS, redo.strip_text());
        match redo.current() {
            Some(pose) => {
                let v = redo.shown_verdict(pose);
                let width = ui.available_width();
                drawing(
                    ui,
                    t,
                    (pose, Some(&v)),
                    None,
                    false,
                    stage_height(width, REDO_STAGE_MAX, REDO_STAGE_MIN),
                );
                text(ui, t, pose.instruction(), true);
                for line in reading_lines(pose, &v, redo.absent) {
                    text(ui, t, &line, false);
                }
            }
            None => chip_line(ui, t, (Icon::Check, t.ok, "Lette"), ALL_READ),
        }
        if action_button(ui, t, REDO_STOP, None, false, None) {
            out.redo = Some(false);
        }
    });
}

/// Le letture delle due IMU nella posa `pose`, con la tolleranza. `absent`:
/// le IMU senza campione nell'ultimo giro; con una sola che manca la lettura
/// aspetta tutte e due, e la riga lo dice per tutte e due.
fn reading_lines(pose: AccelPose, v: &PoseVerdict, absent: [bool; 2]) -> Vec<String> {
    let tol = TagKind::Tolerance.text();
    let hold = num(Some(HOLD.as_secs_f64()), 1);
    let missing: Vec<&str> = IMU_NAMES
        .iter()
        .zip(absent)
        .filter(|(_, a)| *a)
        .map(|((name, _), _)| *name)
        .collect();
    v.imu
        .iter()
        .zip(IMU_NAMES)
        .zip(absent)
        .map(|((c, (name, message)), absent)| {
            if absent {
                return format!(
                    "{name}: nessun campione da {message}; la lettura aspetta tutte e due le IMU"
                );
            }
            if !missing.is_empty() {
                return format!(
                    "{name}: la lettura aspetta anche {}, senza campioni",
                    missing.join(" e ")
                );
            }
            match c.mean_mg.and_then(|m| verify_reading(pose, m)) {
                Some((angle, deviation, _)) => format!(
                    "{name}: {}° dalla posa, modulo scostato di {} mG da 1000 mG · limite {}° e \
                     {} mG ({tol}) · ferma da {} s su {hold} s",
                    num(Some(angle), 1),
                    num(Some(deviation), 0),
                    num(Some(VERIFY.angle_deg), 0),
                    num(Some(VERIFY.norm_mg), 0),
                    num(Some(c.still_ms as f64 / 1000.0), 1)
                ),
                None => format!("{name}: {NOT_READ} · nessuna serie ferma recente da {message}"),
            }
        })
        .collect()
}

/// Le sei pose rifatte dopo il riavvio, senza comandi alla scheda.
#[derive(Debug, Clone, Default)]
pub struct Redo {
    active: bool,
    monitor: PoseMonitor,
    /// Le pose lette, in ordine.
    read: Vec<AccelPose>,
    /// L'ultimo `at_ms` messo nel monitor, per IMU: un campione già visto non
    /// è un dato nuovo.
    last: [Option<u64>; 2],
    /// Per IMU, un campione nuovo è arrivato dall'ultima valutazione.
    fresh: [bool; 2],
    /// Le IMU senza campione nell'ultimo giro.
    absent: [bool; 2],
}

impl Redo {
    pub fn active(&self) -> bool {
        self.active
    }

    /// Comincia da capo.
    pub fn start(&mut self) {
        *self = Redo {
            active: true,
            ..Redo::default()
        };
    }

    /// Smette e dimentica tutto.
    pub fn stop(&mut self) {
        *self = Redo::default();
    }

    /// Le pose lette, in ordine.
    pub fn read(&self) -> &[AccelPose] {
        &self.read
    }

    /// I campioni delle due IMU di questo giro; `None` senza collegamento.
    /// Senza collegamento si dimentica anche quello che è stato letto: al
    /// ritorno la scheda può essere ripartita senza che si veda. Una IMU senza
    /// campione (scaduto) azzera le serie: il flusso è fermo. Una posa si
    /// valuta solo quando da tutte e due le IMU è arrivato un campione nuovo
    /// dall'ultima valutazione.
    pub fn feed(&mut self, imu: Option<[Option<Imu>; 2]>) {
        if !self.active {
            return;
        }
        let Some(imu) = imu else {
            *self = Redo {
                active: true,
                absent: [true; 2],
                ..Redo::default()
            };
            return;
        };
        self.absent = imu.map(|m| m.is_none());
        if self.absent.iter().any(|a| *a) {
            self.monitor.reset();
            self.last = [None; 2];
            self.fresh = [false; 2];
            return;
        }
        let slots = imu
            .iter()
            .zip(self.last.iter_mut())
            .zip(self.fresh.iter_mut());
        for (i, ((m, last), fresh)) in slots.enumerate() {
            let Some(m) = m else { continue };
            if *last == Some(m.at_ms) {
                continue;
            }
            *last = Some(m.at_ms);
            let sample = ImuSample {
                at_ms: m.at_ms,
                acc_mg: m.acc_g.map(|g| f64::from(g) * 1000.0),
                gyro_rad_s: m.gyro_dps.map(|d| f64::from(d).to_radians()),
            };
            if self.monitor.push(i, sample) {
                // La scheda è ripartita: le pose lette erano dell'avvio di prima.
                self.read.clear();
            }
            *fresh = true;
        }
        if self.fresh.iter().all(|f| *f) {
            self.fresh = [false; 2];
            if let Some(pose) = self.current().filter(|p| self.verified(*p)) {
                self.read.push(pose);
            }
        }
    }

    /// La prima posa non ancora letta.
    pub fn current(&self) -> Option<AccelPose> {
        AccelPose::ALL.into_iter().find(|p| !self.read.contains(p))
    }

    /// Le due IMU sono ferme da 1,3 s, con i flussi allineati, e ognuna legge
    /// la posa entro `VERIFY`.
    fn verified(&self, pose: AccelPose) -> bool {
        let v = self.monitor.verdict(pose, &[], true, &PROCEDURE);
        v.streams_ok && v.imu.iter().all(|c| c.still_ok) && within_verify(pose, &v)
    }

    /// Il verdetto da disegnare: quello del monitor, con l'anello di tenuta
    /// che si riempie solo con le due letture entro `VERIFY` e «pronta» quando
    /// la posa si legge.
    fn shown_verdict(&self, pose: AccelPose) -> PoseVerdict {
        let mut v = self.monitor.verdict(pose, &[], true, &PROCEDURE);
        let still_ms = v.imu.iter().map(|c| c.still_ms).min().unwrap_or(0);
        v.hold = if within_verify(pose, &v) {
            (still_ms as f32 / HOLD.as_millis() as f32).clamp(0.0, 1.0)
        } else {
            0.0
        };
        v.ready = self.verified(pose);
        v
    }

    fn tile(&self, pose: AccelPose) -> TileState {
        if self.read().contains(&pose) {
            TileState::Done
        } else if self.current() == Some(pose) {
            TileState::Now
        } else {
            TileState::Todo
        }
    }

    /// Il testo al posto delle tessere quando non stanno.
    fn strip_text(&self) -> (String, String) {
        match self.current() {
            Some(pose) => {
                let k = AccelPose::ALL.iter().position(|p| *p == pose).unwrap_or(0) + 1;
                (format!("Posizione {k} di 6"), pose.label().to_string())
            }
            None => ("Sei posizioni".to_string(), "tutte lette".to_string()),
        }
    }
}

/// Tutte e due le medie leggono la posa entro `VERIFY`.
fn within_verify(pose: AccelPose, v: &PoseVerdict) -> bool {
    v.imu.iter().all(|c| {
        c.mean_mg
            .and_then(|m| verify_reading(pose, m))
            .is_some_and(|(_, _, ok)| ok)
    })
}

#[cfg(test)]
pub(super) mod tests {
    use std::collections::HashMap;
    use std::time::{Duration, Instant};

    use eframe::egui::style::ScrollStyle;
    use gc_core::calib::accel::{AccelOutcome, AccelPhase, AccelView};
    use gc_core::calib::RebootTrack;
    use gc_core::checks::PieceStatus;
    use gc_core::link::Gcs;
    use mavlink::dialects::ardupilotmega::MavParamType;

    use super::super::{page_need, Accelerometri, Inputs};
    use super::*;
    use crate::calib_ui::BoardState;
    use crate::shell::{BAR_HEIGHT, FOOTER_HEIGHT};
    use crate::testkit::{self, SIZES};
    use crate::theme::{tokens, ThemeKind};

    /// La baseline del 18/11, come la scarica il finto.
    pub fn baseline() -> HashMap<String, f32> {
        gc_core::sim::baseline_params().into_iter().collect()
    }

    /// I parametri della scheda nuova del simulatore (`simulator_params`, la scheda di
    /// fabbrica di `--sim`): le due IMU e gli accelerometri già calibrati.
    pub fn fake_calibrated() -> HashMap<String, f32> {
        gc_core::sim::simulator_params().into_iter().collect()
    }

    const LEVEL_MS2: V3 = [0.0, 0.0, -9.80665];
    const OTHER_MS2: V3 = [0.3, 0.4, -8.80665];

    fn find<'a>(rows: &'a [Row], check: &str) -> &'a Row {
        rows.iter()
            .find(|r| r.check == check)
            .unwrap_or_else(|| panic!("nessuna riga \"{check}\""))
    }

    fn rows_of(p: &HashMap<String, f32>) -> Vec<Row> {
        verify_rows(
            p,
            MetaDb::embedded(),
            [Some(LEVEL_MS2), Some(OTHER_MS2)],
            [Some(38.6), Some(37.0)],
        )
    }

    #[test]
    fn verify_rows_after_the_fake_calibration() {
        let rows = rows_of(&fake_calibrated());
        for l in &LABELS {
            for check in [l.offsets_fw, l.offsets_meta, l.scales] {
                let r = find(&rows, check);
                assert_eq!(r.verdict, Some(Verdict::Ok), "{check}: {r:?}");
                assert!(r.source.contains(COMPUTED_SOURCE), "{check}");
            }
        }
        assert_eq!(
            find(&rows, LABELS[0].offsets_fw).value,
            "−0,118 · 0,078 · −0,029 m/s²"
        );
        let d = find(&rows, DIFFERENCE);
        assert_eq!(d.value, "0,71 m/s²");
        assert_eq!(d.verdict, Some(Verdict::Ok));
        assert!(
            d.source.contains("ARMING_ACCTHRESH 0,75 m/s²"),
            "{}",
            d.source
        );
        assert!(d.source.contains("10 s di fila"), "{}", d.source);
        let temp = find(&rows, LABELS[0].caltemp);
        assert_eq!(temp.value, "38,6 °C");
        assert!(temp
            .source
            .contains("Temperatura di calibrazione registrata: 38,62 °C."));
        assert!(temp
            .source
            .contains("Temperatura attuale: 38,6 °C (RAW_IMU)."));
        assert_eq!(temp.verdict, None);
        // Il finto ha due IMU con il loro ID: nei parametri letti niente da
        // dire, e la frase dice che il verdetto è della scheda.
        let partial = find(&rows, PARTIAL);
        assert_eq!(partial.verdict, Some(Verdict::Ok));
        assert!(partial
            .source
            .contains("Solo la scheda dà il verdetto (PreArm)."));
    }

    #[test]
    fn uncalibrated_baseline_is_said() {
        let rows = rows_of(&baseline());
        for l in &LABELS {
            let r = find(&rows, l.caltemp);
            assert_eq!(r.value, "−300");
            assert!(
                r.source
                    .starts_with("Temperatura di calibrazione non registrata (−300)."),
                "{}",
                r.source
            );
            assert_eq!(r.verdict, None);
        }
        let partial = find(&rows, PARTIAL);
        assert!(partial.source.starts_with(PARTIAL_CHECK_LABEL));
        assert!(partial
            .source
            .contains("IMU 1: offset tutti nulli, come senza calibrazione."));
        assert_eq!(partial.verdict, Some(Verdict::Bad("Problemi")));
        // Nessuna riga dice che la calibrazione è buona: il verdetto senza
        // PreArm non ha esito, il controllo parziale trova i problemi, le
        // temperature non hanno esito.
        let verdict = verdict_rows(&[], None);
        assert!(verdict.iter().all(|r| r.verdict.is_none()));
        for r in rows.iter().chain(&verdict) {
            let all = format!("{} {}", r.value, r.source).to_lowercase();
            assert!(!all.contains("calibrazione ok"), "{r:?}");
            assert!(!all.contains("calibrazione riuscita"), "{r:?}");
        }
    }

    #[test]
    fn no_prearm_is_not_ok() {
        let verdict = verdict_rows(&[], None);
        assert_eq!(verdict.len(), 1);
        assert_eq!(verdict[0].check, VERDICT);
        assert_eq!(verdict[0].value, NO_PREARM);
        assert_eq!(verdict[0].verdict, None);
        assert!(verdict[0].source.contains("il primo giro di PreArm"));
        // Con il bit dei controlli d'armamento di SYS_STATUS la riga lo dice,
        // sempre senza esito.
        let passed = &verdict_rows(&[], Some(true))[0];
        assert_eq!((passed.value.as_str(), passed.verdict), (NO_PREARM, None));
        assert!(passed
            .source
            .contains("controlli d'armamento superati (SYS_STATUS)"));
        // Un parametro mancante: la sua riga dice «non letto» con il nome.
        let mut p = fake_calibrated();
        p.remove("INS_ACC2SCAL_Y");
        p.remove("INS_ACC1_CALTEMP");
        p.remove("ARMING_ACCTHRESH");
        let rows = verify_rows(
            &p,
            MetaDb::embedded(),
            [Some(LEVEL_MS2), None],
            [None, None],
        );
        let scales = find(&rows, LABELS[1].scales);
        assert_eq!(scales.value, NOT_READ);
        assert_eq!(scales.verdict, None);
        assert!(
            scales.source.contains("INS_ACC2SCAL_Y"),
            "{}",
            scales.source
        );
        let temp = find(&rows, LABELS[0].caltemp);
        assert_eq!(temp.value, NOT_READ);
        assert!(temp.source.contains("Temperatura attuale non letta"));
        let partial = find(&rows, PARTIAL);
        assert_eq!(partial.value, NOT_READ);
        assert!(partial.source.contains("INS_ACC2SCAL_Y"));
        let d = find(&rows, DIFFERENCE);
        assert_eq!((d.value.as_str(), d.verdict), (NOT_READ, None));
        assert!(d.source.contains("IMU 2 (SCALED_IMU2)"), "{}", d.source);
        // Con le due IMU ma senza soglia: il numero, nessun confronto.
        let rows = verify_rows(
            &p,
            MetaDb::embedded(),
            [Some(LEVEL_MS2), Some(OTHER_MS2)],
            [None, None],
        );
        let d = find(&rows, DIFFERENCE);
        assert_eq!((d.value.as_str(), d.verdict), ("0,71 m/s²", None));
        assert!(
            d.source.contains("ARMING_ACCTHRESH non letto"),
            "{}",
            d.source
        );
        // Senza ATTITUDE.
        let a = attitude_row(None);
        assert_eq!((a.value.as_str(), a.verdict), (NOT_READ, None));
    }

    /// Un elenco con un nome in dubbio, come il `ParamStore` con una scrittura
    /// aperta o un valore incerto.
    struct Doubting {
        p: HashMap<String, f32>,
        name: &'static str,
        doubt: Doubt,
    }

    impl ParamLookup for Doubting {
        fn value(&self, name: &str) -> Option<f32> {
            (name != self.name).then(|| self.p.value(name)).flatten()
        }
        fn kind(&self, name: &str) -> Option<MavParamType> {
            (name != self.name).then(|| self.p.kind(name)).flatten()
        }
        fn all_read(&self) -> bool {
            true
        }
        fn doubt(&self, name: &str) -> Option<Doubt> {
            (name == self.name).then_some(self.doubt)
        }
    }

    #[test]
    fn a_value_in_doubt_is_in_doubt_not_unread() {
        for (name, doubt, why) in [
            ("INS_ACCOFFS_Z", Doubt::Writing, "scrittura in corso"),
            ("INS_ACC2_CALTEMP", Doubt::Uncertain, "rileggi i parametri"),
            ("ARMING_ACCTHRESH", Doubt::Uncertain, "rileggi i parametri"),
        ] {
            let p = ParamCopy::read(&Doubting {
                p: fake_calibrated(),
                name,
                doubt,
            });
            let rows = verify_rows(
                &p,
                MetaDb::embedded(),
                [Some(LEVEL_MS2), Some(OTHER_MS2)],
                [Some(38.6), Some(37.0)],
            );
            let hit: Vec<&Row> = rows.iter().filter(|r| r.source.contains(name)).collect();
            assert!(!hit.is_empty(), "{name}");
            for r in hit {
                assert!(!r.source.contains(NOT_READ), "{name}: {r:?}");
                assert!(r.source.contains(why), "{name}: {r:?}");
                assert_ne!(r.value, NOT_READ, "{name}");
            }
        }
        // Gli offset in dubbio: le righe dicono «in dubbio», senza esito.
        let p = Doubting {
            p: fake_calibrated(),
            name: "INS_ACCOFFS_Z",
            doubt: Doubt::Writing,
        };
        let rows = rows_of_lookup(&p);
        let r = find(&rows, LABELS[0].offsets_fw);
        assert_eq!((r.value.as_str(), r.verdict), (IN_DOUBT, None));
        assert_eq!(find(&rows, PARTIAL).value, IN_DOUBT);
    }

    fn rows_of_lookup(p: &dyn ParamLookup) -> Vec<Row> {
        verify_rows(
            p,
            MetaDb::embedded(),
            [Some(LEVEL_MS2), Some(OTHER_MS2)],
            [Some(38.6), Some(37.0)],
        )
    }

    fn set3(p: &mut HashMap<String, f32>, prefix: &str, v: [f32; 3]) {
        for (axis, x) in AXES.iter().zip(v) {
            p.insert(format!("{prefix}{axis}"), x);
        }
    }

    #[test]
    fn every_check_can_fail() {
        // Oltre 1 g: fuori per il firmware e per i metadati.
        let mut p = fake_calibrated();
        set3(&mut p, "INS_ACCOFFS_", [9.9, 0.0, 0.0]);
        let rows = rows_of(&p);
        assert_eq!(
            find(&rows, LABELS[0].offsets_fw).verdict,
            Some(Verdict::Bad("Fuori"))
        );
        assert_eq!(
            find(&rows, LABELS[0].offsets_meta).verdict,
            Some(Verdict::Bad("Fuori"))
        );
        // 3,6 m/s²: dentro 1 g, fuori dai metadati.
        let mut p = fake_calibrated();
        set3(&mut p, "INS_ACC2OFFS_", [0.0, 3.6, 0.0]);
        let rows = rows_of(&p);
        assert_eq!(find(&rows, LABELS[1].offsets_fw).verdict, Some(Verdict::Ok));
        assert_eq!(
            find(&rows, LABELS[1].offsets_meta).verdict,
            Some(Verdict::Bad("Fuori"))
        );
        // Scala 0,79.
        let mut p = fake_calibrated();
        set3(&mut p, "INS_ACCSCAL_", [1.0, 0.79, 1.0]);
        let rows = rows_of(&p);
        assert_eq!(
            find(&rows, LABELS[0].scales).verdict,
            Some(Verdict::Bad("Fuori"))
        );
        // Differenza 0,81 m/s² contro 0,75.
        let rows = verify_rows(
            &fake_calibrated(),
            MetaDb::embedded(),
            [Some(LEVEL_MS2), Some([0.5, 0.4, -8.80665])],
            [None, None],
        );
        let d = find(&rows, DIFFERENCE);
        assert_eq!(d.value, "0,81 m/s²");
        assert_eq!(d.verdict, Some(Verdict::Bad("Oltre")));
        // Lo slot 2 senza ID, con la calibrazione: il controllo parziale lo
        // dice, come lo direbbe la scheda.
        let mut p = fake_calibrated();
        p.insert("INS_ACC2_ID".to_string(), 0.0);
        let rows = rows_of(&p);
        let partial = find(&rows, PARTIAL);
        assert_eq!(partial.verdict, Some(Verdict::Bad("Problemi")));
        assert!(partial
            .source
            .contains("IMU 2: slot inutilizzato con degli offset."));
    }

    fn status(text: &str, board_ms: Option<u64>) -> StatusText {
        StatusText {
            at: std::time::SystemTime::now(),
            first_at: std::time::SystemTime::now(),
            count: 1,
            severity: 2,
            text: text.to_string(),
            arrived: Instant::now(),
            board_ms,
        }
    }

    /// «Accels inconsistent»: dei primi 10 s dall'avvio (orologio della
    /// scheda) è il testo di routine, senza esito e con le parole; dopo è il
    /// verdetto rosso; senza l'orologio della scheda «Da verificare», mai rosso
    /// e mai «Ok».
    #[test]
    fn prearm_rows_say_what_the_board_said() {
        let heard = |text, board_ms| PrearmHeard { text, board_ms };
        let r = &verdict_rows(&[heard(AccelPrearm::CalibrationNeeded, None)], None)[0];
        assert_eq!(r.value, "3D Accel calibration needed");
        assert!(r
            .source
            .starts_with(AccelPrearm::CalibrationNeeded.sentence()));
        assert_eq!(r.verdict, Some(Verdict::Bad("Da calibrare")));
        let early = &verdict_rows(&[heard(AccelPrearm::Inconsistent, Some(8_000))], None)[0];
        assert_eq!(early.verdict, None);
        assert_eq!(early.value, format!("Accels inconsistent · {ROUTINE}"));
        assert!(
            early.source.contains("Arrivato a 8,0 s dall'avvio"),
            "{}",
            early.source
        );
        let edge = &verdict_rows(&[heard(AccelPrearm::Inconsistent, Some(9_999))], None)[0];
        assert_eq!(edge.verdict, None);
        let late = &verdict_rows(&[heard(AccelPrearm::Inconsistent, Some(10_000))], None)[0];
        assert_eq!(late.verdict, Some(Verdict::Bad("Incoerenti")));
        assert!(
            late.source.contains("dopo i primi 10,0 s"),
            "{}",
            late.source
        );
        let unknown = &verdict_rows(&[heard(AccelPrearm::Inconsistent, None)], None)[0];
        assert_eq!(unknown.verdict, Some(Verdict::Warn("Da verificare")));
        assert!(unknown
            .source
            .starts_with(AccelPrearm::Inconsistent.sentence()));
        assert!(unknown.source.contains("Non si sa se è dei primi 10,0 s"));
        // Dai testi della scheda: solo quelli sugli accelerometri, una volta,
        // con l'orologio della scheda del loro ultimo arrivo.
        let texts = [
            "PreArm: Compass not calibrated".to_string(),
            "PreArm: Accels inconsistent".to_string(),
            "PreArm: Accels inconsistent".to_string(),
        ];
        let board = [
            status("PreArm: Compass not calibrated", Some(7_000)),
            status("PreArm: Accels inconsistent", Some(7_500)),
        ];
        assert_eq!(
            prearm_heard(&texts, &board),
            [heard(AccelPrearm::Inconsistent, Some(7_500))]
        );
        assert_eq!(
            prearm_heard(&texts, &[]),
            [heard(AccelPrearm::Inconsistent, None)]
        );
        assert!(prearm_heard(&texts[..1], &board).is_empty());
    }

    #[test]
    fn attitude_has_no_verdict() {
        let r = attitude_row(Some(Attitude {
            roll: 0.5_f32.to_radians(),
            pitch: (-1.2_f32).to_radians(),
            yaw: 0.0,
        }));
        assert_eq!(r.value, "0,5° · −1,2°");
        assert!(r.source.contains("sullo stesso piano della posa in piano"));
        assert_eq!(r.verdict, None);
    }

    fn sample(at_ms: u64, acc_g: [f32; 3], temp: f32) -> Imu {
        Imu {
            at_ms,
            acc_g,
            gyro_dps: [0.2, -0.1, 0.1],
            temp_c: Some(temp),
        }
    }

    /// La scheda tornata dopo il riavvio che segue la riuscita, con i
    /// parametri `p` riscaricati: il comando 35 s fa, l'orologio della scheda a
    /// 30 s arrivato 1 s fa (avvio cominciato dopo il comando).
    pub fn returned(p: &HashMap<String, f32>) -> AccelSnapshot {
        let now = Instant::now();
        let end = now - Duration::from_secs(40);
        AccelSnapshot {
            board: BoardState {
                connected: true,
                identity_confirmed: true,
                heartbeat_age: Some(Duration::from_millis(400)),
                armed: Some(false),
                writes_open: Some(false),
                props_removed: false,
                ..BoardState::default()
            },
            imu_hz: [Some(25.0); 2],
            imu: [
                Some(sample(200_000, [0.0, 0.0, -1.0], 38.62)),
                Some(sample(200_010, [0.0, 0.0, -1.0], 37.1)),
            ],
            ahrs_orientation: Some(4.0),
            accel: AccelView {
                phase: AccelPhase::Finished(AccelOutcome::Success),
                done: AccelPose::ALL.to_vec(),
                finished_at: Some(end),
                ..AccelView::default()
            },
            reboot: RebootTrack {
                sent_at: Some(end + Duration::from_secs(5)),
                back: true,
            },
            params: ParamCopy::read(p),
            download: Some(Download::Complete),
            attitude: Some(Attitude {
                roll: 0.004,
                pitch: -0.012,
                yaw: 0.0,
            }),
            board_clock: Some((30_000, now - Duration::from_secs(1))),
            ..AccelSnapshot::default()
        }
    }

    /// Il ritorno dopo un silenzio (`RebootTrack::back`) non prova il riavvio:
    /// lo prova l'orologio della scheda arrivato dopo il comando, più giovane
    /// del tempo passato, o il riavvio riconosciuto dal worker.
    #[test]
    fn the_reboot_is_proven_by_the_board_clock() {
        let ok = returned(&fake_calibrated());
        assert_eq!(boot(&ok), Boot::Proven);
        let sent = ok.reboot.sent_at.unwrap_or_else(Instant::now);
        let after = |board_ms, secs| AccelSnapshot {
            board_clock: Some((board_ms, sent + Duration::from_secs(secs))),
            ..ok.clone()
        };
        // 34 s dopo il comando, la scheda accesa da 33,9 s: ripartita dopo.
        assert_eq!(boot(&after(33_900, 34)), Boot::Proven);
        // Accesa da 34 s o più: non è ripartita.
        let old = after(600_000, 34);
        assert_eq!(
            boot(&old),
            Boot::NotRebooted {
                board_ms: 600_000,
                since_command_ms: 34_000
            }
        );
        let why = waiting(&old).unwrap_or_default();
        assert!(why.starts_with("Riavvio non avvenuto"), "{why}");
        assert!(why.contains("600,0 s") && why.contains("34,0 s"), "{why}");
        // Nessun orologio, o uno di prima del comando: non si sa.
        let none = AccelSnapshot {
            board_clock: None,
            ..ok.clone()
        };
        assert_eq!(boot(&none), Boot::Unknown);
        let before = AccelSnapshot {
            board_clock: Some((1_000, sent - Duration::from_secs(1))),
            ..ok.clone()
        };
        assert_eq!(boot(&before), Boot::Unknown);
        assert!(waiting(&none).is_some_and(|w| w.starts_with("Riavvio non provato")));
        // Riconosciuto dal worker: provato anche senza orologio.
        let mut seen = none;
        seen.accel.restarted_after_success = true;
        assert_eq!(boot(&seen), Boot::Proven);
        assert_eq!(waiting(&seen), None);
    }

    #[test]
    fn verifiable_only_with_this_boot_s_parameters() {
        let ok = returned(&fake_calibrated());
        assert_eq!(waiting(&ok), None);
        let cases = [
            (
                AccelSnapshot {
                    board: BoardState {
                        connected: false,
                        ..ok.clone().board
                    },
                    ..ok.clone()
                },
                LINK_LOST.to_string(),
            ),
            (
                AccelSnapshot {
                    board: BoardState {
                        identity_confirmed: false,
                        ..ok.clone().board
                    },
                    ..ok.clone()
                },
                format!("{IDENTITY_WAIT}. La verifica legge solo i dati di questa scheda."),
            ),
            (
                AccelSnapshot {
                    download: Some(Download::Running {
                        received: 412,
                        total: 1000,
                    }),
                    ..ok.clone()
                },
                "Aspetto i parametri riletti dopo il riavvio: 412 di 1000.".to_string(),
            ),
            (
                AccelSnapshot {
                    download: Some(Download::Stale),
                    ..ok.clone()
                },
                "Aspetto che riparta lo scaricamento dei parametri dopo il riavvio.".to_string(),
            ),
        ];
        for (snap, want) in cases {
            assert_eq!(waiting(&snap).as_deref(), Some(want.as_str()));
        }
        let incomplete = AccelSnapshot {
            download: Some(Download::Incomplete {
                received: 998,
                total: 1000,
            }),
            ..ok
        };
        assert!(waiting(&incomplete).is_some_and(|w| w.contains("rileggi i parametri")));
    }

    #[test]
    fn the_snapshot_reads_the_store_only_when_connected() {
        use gc_core::link::{LinkState, Shared};
        let mut s = Shared::default();
        s.vehicle.attitude = Some(Attitude {
            roll: 0.1,
            pitch: 0.2,
            yaw: 0.3,
        });
        let snap = AccelSnapshot::read(&s);
        assert_eq!(snap.download, None);
        assert_eq!(snap.attitude, None);
        assert_eq!(snap.params, ParamCopy::default());
        s.link.state = LinkState::Connected;
        let snap = AccelSnapshot::read(&s);
        assert_eq!(snap.download, Some(Download::Idle));
        assert!(snap.attitude.is_some());
        // Lo scaricamento non è completo: un nome senza valore non è letto.
        assert!(!snap.params.all_read());
    }

    #[test]
    fn imu_in_m_s2() {
        let snap = returned(&fake_calibrated());
        let [a, b] = imu_ms2(&snap);
        let z = a.map(|v| v[2]);
        assert!(z.is_some_and(|z| (z + 9.80665).abs() < 1e-5), "{z:?}");
        assert!(b.is_some());
        assert_eq!(temps(&snap), [Some(38.62), Some(37.1)]);
    }

    /// `ms` millisecondi di campioni delle due IMU a 25 Hz da `from_ms`, fermi
    /// in `acc_g`; restituisce l'istante del prossimo campione.
    fn hold(redo: &mut Redo, from_ms: u64, ms: u64, acc_g: [f32; 3]) -> u64 {
        let mut at = from_ms;
        while at < from_ms + ms {
            redo.feed(Some([
                Some(sample(at, acc_g, 38.0)),
                Some(sample(at + 5, acc_g, 37.0)),
            ]));
            at += 40;
        }
        at
    }

    fn g_of(pose: AccelPose) -> [f32; 3] {
        pose.expected_mg().map(|v| (v / 1000.0) as f32)
    }

    /// `pose` inclinata di `deg` gradi verso un asse perpendicolare.
    fn tilted(pose: AccelPose, deg: f64) -> [f32; 3] {
        let e = pose.expected_mg().map(|v| v / 1000.0);
        let side = if e[2].abs() > 0.5 {
            [1.0, 0.0, 0.0]
        } else {
            [0.0, 0.0, 1.0]
        };
        let (s, c) = deg.to_radians().sin_cos();
        [0, 1, 2].map(|k| (e[k] * c + side[k] * s) as f32)
    }

    #[test]
    fn a_pose_is_read_after_1_3_s_within_3_degrees_and_30_mg() {
        let mut redo = Redo::default();
        // Spento: niente.
        hold(&mut redo, 0, 2000, g_of(AccelPose::Level));
        assert!(redo.read().is_empty());
        redo.start();
        assert_eq!(redo.current(), Some(AccelPose::Level));
        // 1,2 s fermi: non ancora.
        let at = hold(&mut redo, 10_000, 1200, g_of(AccelPose::Level));
        assert!(redo.read().is_empty());
        // Oltre 1,3 s: letta.
        let at = hold(&mut redo, at, 200, g_of(AccelPose::Level));
        assert_eq!(redo.read(), [AccelPose::Level]);
        assert_eq!(redo.current(), Some(AccelPose::LeftDown));
        // Ancora in piano: la posa dopo non si legge.
        let at = hold(&mut redo, at, 2000, g_of(AccelPose::Level));
        assert_eq!(redo.read(), [AccelPose::Level]);
        // 4° di troppo: mai letta; 2° sì.
        let at = hold(&mut redo, at + 1000, 3000, tilted(AccelPose::LeftDown, 4.0));
        assert_eq!(redo.read(), [AccelPose::Level]);
        let at = hold(&mut redo, at + 1000, 1500, tilted(AccelPose::LeftDown, 2.0));
        assert_eq!(redo.read(), [AccelPose::Level, AccelPose::LeftDown]);
        // Modulo 1040 mG: fuori dai 30 mG.
        let long = g_of(AccelPose::RightDown).map(|g| g * 1.04);
        let at = hold(&mut redo, at + 1000, 3000, long);
        assert_eq!(redo.read().len(), 2);
        // Un'IMU che non arriva più: nessuna lettura, le serie ripartono, e le
        // righe dicono perché per tutte e due.
        let mut t = at + 1000;
        for _ in 0..50 {
            redo.feed(Some([
                Some(sample(t, g_of(AccelPose::RightDown), 38.0)),
                None,
            ]));
            t += 40;
        }
        assert_eq!(redo.read().len(), 2);
        let pose = AccelPose::RightDown;
        let lines = reading_lines(pose, &redo.shown_verdict(pose), redo.absent);
        assert_eq!(
            lines,
            [
                "IMU 1: la lettura aspetta anche IMU 2, senza campioni",
                "IMU 2: nessun campione da SCALED_IMU2; la lettura aspetta tutte e due le IMU",
            ]
        );
        // Lo stesso campione ripetuto non è un dato nuovo.
        let still = Some(sample(t, g_of(pose), 38.0));
        for _ in 0..100 {
            redo.feed(Some([still, still]));
        }
        assert_eq!(redo.read().len(), 2);
        // Campioni nuovi da una sola IMU, l'altra ferma sullo stesso: la posa
        // non si valuta.
        let stuck = Some(sample(t + 5, g_of(pose), 37.0));
        for k in 1..60 {
            redo.feed(Some([Some(sample(t + 40 * k, g_of(pose), 38.0)), stuck]));
        }
        assert_eq!(redo.read().len(), 2);
        // Senza collegamento si dimentica tutto: al ritorno la scheda può
        // essere ripartita senza che si veda.
        let at = hold(&mut redo, t + 4000, 1000, g_of(pose));
        redo.feed(None);
        assert!(redo.active());
        assert!(redo.read().is_empty());
        assert_eq!(redo.current(), Some(AccelPose::Level));
        // Da capo, tutte e sei.
        let mut at = at + 1000;
        for pose in AccelPose::ALL {
            at = hold(&mut redo, at + 1000, 1500, g_of(pose)) + 1000;
        }
        assert_eq!(redo.read(), AccelPose::ALL);
        assert_eq!(redo.current(), None);
        redo.stop();
        assert!(!redo.active() && redo.read().is_empty());
    }

    // ---- Disegno ----

    /// Il redo a metà: due pose lette, la terza inclinata di 2° e ferma da 0,6 s.
    pub fn redo_halfway() -> Redo {
        let mut redo = Redo::default();
        redo.start();
        let at = hold(&mut redo, 1000, 1500, g_of(AccelPose::Level));
        let at = hold(&mut redo, at + 1000, 1500, g_of(AccelPose::LeftDown));
        hold(&mut redo, at + 1000, 600, tilted(AccelPose::RightDown, 2.0));
        redo
    }

    fn redo_done() -> Redo {
        let mut redo = Redo::default();
        redo.start();
        let mut at = 1000;
        for pose in AccelPose::ALL {
            at = hold(&mut redo, at + 1000, 1500, g_of(pose));
        }
        redo
    }

    /// Il redo a metà, con IMU 2 che non manda più campioni.
    fn redo_one_imu() -> Redo {
        let mut redo = redo_halfway();
        redo.feed(Some([
            Some(sample(90_000, g_of(AccelPose::RightDown), 38.0)),
            None,
        ]));
        redo
    }

    /// Le pose rifatte, ognuna con la scheda tornata del finto.
    pub fn redo_phases() -> Vec<(String, AccelSnapshot, Redo)> {
        let ok = returned(&fake_calibrated());
        vec![
            ("pose a metà".to_string(), ok.clone(), redo_halfway()),
            ("pose tutte lette".to_string(), ok.clone(), redo_done()),
            ("pose con una sola IMU".to_string(), ok, redo_one_imu()),
        ]
    }

    /// Ogni stato della verifica, con il nome per i messaggi d'errore.
    pub fn verify_phases() -> Vec<(String, AccelSnapshot)> {
        let ok = returned(&fake_calibrated());
        let mut missing = fake_calibrated();
        for name in ["INS_ACC2SCAL_Y", "INS_ACC1_CALTEMP", "ARMING_ACCTHRESH"] {
            missing.remove(name);
        }
        let mut failing = fake_calibrated();
        set3(&mut failing, "INS_ACCOFFS_", [9.9, -3.6, 0.0]);
        set3(&mut failing, "INS_ACC2SCAL_", [1.0, 0.79, 1.25]);
        let mut failing = returned(&failing);
        failing.imu[1] = Some(sample(200_010, [0.05, 0.04, -0.9], 37.1));
        let doubting = |name, doubt| AccelSnapshot {
            params: ParamCopy::read(&Doubting {
                p: fake_calibrated(),
                name,
                doubt,
            }),
            ..ok.clone()
        };
        let sent = ok.reboot.sent_at.unwrap_or_else(Instant::now);
        vec![
            ("verifica del finto".to_string(), ok.clone()),
            (
                "offset in dubbio".to_string(),
                doubting("INS_ACCOFFS_Y", Doubt::Writing),
            ),
            (
                "soglia incerta".to_string(),
                doubting("ARMING_ACCTHRESH", Doubt::Uncertain),
            ),
            (
                "riavvio non provato".to_string(),
                AccelSnapshot {
                    board_clock: None,
                    ..ok.clone()
                },
            ),
            (
                "riavvio non avvenuto".to_string(),
                AccelSnapshot {
                    board_clock: Some((3_600_000, sent + Duration::from_secs(30))),
                    ..ok.clone()
                },
            ),
            (
                "accels inconsistent dei primi 10 s".to_string(),
                AccelSnapshot {
                    prearm: vec!["PreArm: Accels inconsistent".to_string()],
                    board_texts: vec![status("PreArm: Accels inconsistent", Some(6_200))],
                    ..ok.clone()
                },
            ),
            (
                "accels inconsistent senza orologio".to_string(),
                AccelSnapshot {
                    prearm: vec!["PreArm: Accels inconsistent".to_string()],
                    board_texts: vec![status("PreArm: Accels inconsistent", None)],
                    ..ok.clone()
                },
            ),
            (
                "controlli d'armamento superati".to_string(),
                AccelSnapshot {
                    prearm_ok: Some(true),
                    ..ok.clone()
                },
            ),
            (
                "la scheda chiede il riavvio".to_string(),
                AccelSnapshot {
                    reboot: RebootTrack::default(),
                    reboot_needed: true,
                    board_asks_reboot: true,
                    prearm: vec!["PreArm: Accels calibrated requires reboot".to_string()],
                    ..ok.clone()
                },
            ),
            (
                "baseline con PreArm".to_string(),
                AccelSnapshot {
                    prearm: vec![
                        "PreArm: 3D Accel calibration needed".to_string(),
                        "PreArm: Accels inconsistent".to_string(),
                    ],
                    ..returned(&baseline())
                },
            ),
            (
                "parametri in arrivo".to_string(),
                AccelSnapshot {
                    download: Some(Download::Running {
                        received: 412,
                        total: 1000,
                    }),
                    ..ok.clone()
                },
            ),
            (
                "scaricamento incompleto".to_string(),
                AccelSnapshot {
                    download: Some(Download::Incomplete {
                        received: 998,
                        total: 1000,
                    }),
                    ..ok.clone()
                },
            ),
            (
                "identità da confermare".to_string(),
                AccelSnapshot {
                    board: BoardState {
                        identity_confirmed: false,
                        ..ok.clone().board
                    },
                    ..ok.clone()
                },
            ),
            (
                "collegamento perso".to_string(),
                AccelSnapshot {
                    board: BoardState {
                        connected: false,
                        heartbeat_age: None,
                        armed: None,
                        writes_open: None,
                        ..ok.clone().board
                    },
                    imu_hz: [None; 2],
                    imu: [None; 2],
                    params: ParamCopy::default(),
                    download: None,
                    attitude: None,
                    ..ok.clone()
                },
            ),
            (
                "valori mancanti".to_string(),
                AccelSnapshot {
                    imu: [ok.imu[0], None],
                    attitude: None,
                    ..returned(&missing)
                },
            ),
            ("controlli falliti".to_string(), failing),
        ]
    }

    fn inputs<'a>(snap: &'a AccelSnapshot, size_y: f32) -> Inputs<'a> {
        Inputs {
            snap,
            recommended_orientation: Some(4.0),
            need: page_need(snap, Some(PieceStatus::Done)),
            sim: false,
            now: Instant::now(),
            viewport_h: size_y - BAR_HEIGHT - FOOTER_HEIGHT - 40.0,
            meta: MetaDb::embedded(),
        }
    }

    /// La pagina intera con la verifica in ogni stato, e le pose rifatte, alle
    /// due finestre, nei due temi, a ogni scala, con le regole di
    /// `testkit::check`.
    #[test]
    fn every_verify_state_is_clean() {
        let gcs = Gcs::start(Box::new(|| {}));
        let mut states: Vec<(String, AccelSnapshot, Redo)> = verify_phases()
            .into_iter()
            .map(|(name, snap)| (name, snap, Redo::default()))
            .collect();
        states.extend(redo_phases());
        for kind in [ThemeKind::Dark, ThemeKind::Light] {
            let t = tokens(kind);
            for ppp in crate::testkit::SCALES {
                let ctx = testkit::context(kind, ppp);
                for size in SIZES {
                    for (name, snap, redo) in &states {
                        let mut page = Accelerometri::new();
                        page.redo = redo.clone();
                        let inp = inputs(snap, size.y);
                        let shot = testkit::draw(&ctx, size, ScrollStyle::solid(), |ui| {
                            page.draw(ui, &t, &inp, &gcs);
                        });
                        let case = testkit::case(size, kind, ppp, name);
                        testkit::check(&shot, &case);
                        let has = |s: &str| shot.texts.iter().any(|d| d.text.contains(s));
                        assert_eq!(
                            has(TITLE),
                            super::super::returned(snap),
                            "{case}: verifica disegnata o no"
                        );
                    }
                }
            }
        }
    }

    /// Quello che ogni stato dice.
    #[test]
    fn what_each_verify_state_says() {
        let gcs = Gcs::start(Box::new(|| {}));
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let t = tokens(ThemeKind::Dark);
        let size = SIZES[1];
        let draw = |snap: &AccelSnapshot, redo: Redo| {
            let mut page = Accelerometri::new();
            page.redo = redo;
            let inp = inputs(snap, size.y);
            let shot = testkit::draw(&ctx, size, ScrollStyle::solid(), |ui| {
                page.draw(ui, &t, &inp, &gcs);
            });
            shot.texts.into_iter().map(|d| d.text).collect::<Vec<_>>()
        };
        let has = |texts: &[String], s: &str| texts.iter().any(|d| d.contains(s));
        let phases = verify_phases();
        let by = |name: &str| {
            phases
                .iter()
                .find(|(n, _)| n == name)
                .map(|(_, s)| s.clone())
                .unwrap_or_else(|| panic!("{name}"))
        };
        let s = draw(&by("verifica del finto"), Redo::default());
        assert!(has(&s, NO_PREARM));
        assert!(has(&s, "0,00 m/s²"));
        assert!(has(&s, WHY_NO_PREARM_HEAD));
        assert!(has(&s, REDO));
        assert!(!has(&s, NOT_YET));
        let s = draw(&by("baseline con PreArm"), Redo::default());
        assert!(has(&s, "3D Accel calibration needed"));
        assert!(has(&s, "DA CALIBRARE"));
        assert!(!has(&s, WHY_NO_PREARM_HEAD));
        for name in [
            "parametri in arrivo",
            "scaricamento incompleto",
            "identità da confermare",
            "collegamento perso",
        ] {
            let s = draw(&by(name), Redo::default());
            assert!(has(&s, NOT_YET), "{name}");
            assert!(
                !has(&s, VERDICT),
                "{name}: tabella su dati non di questo avvio"
            );
            assert!(!has(&s, REDO), "{name}");
        }
        assert!(has(
            &draw(&by("scaricamento incompleto"), Redo::default()),
            REREAD
        ));
        let s = draw(&by("valori mancanti"), Redo::default());
        assert!(has(&s, NOT_READ));
        let s = draw(&by("controlli falliti"), Redo::default());
        assert!(has(&s, "FUORI"));
        assert!(has(&s, "OLTRE"));
        let s = draw(&by("offset in dubbio"), Redo::default());
        assert!(has(&s, IN_DOUBT));
        assert!(has(&s, "INS_ACCOFFS_Y in dubbio: scrittura in corso"));
        let s = draw(&by("riavvio non provato"), Redo::default());
        assert!(has(&s, "Riavvio non provato"));
        assert!(!has(&s, VERDICT));
        let s = draw(&by("riavvio non avvenuto"), Redo::default());
        assert!(has(&s, "Riavvio non avvenuto"));
        assert!(has(&s, crate::calib_ui::REBOOT));
        assert!(!has(&s, VERDICT));
        let s = draw(&by("accels inconsistent dei primi 10 s"), Redo::default());
        assert!(has(&s, ROUTINE));
        assert!(!has(&s, "INCOERENTI"));
        let s = draw(&by("accels inconsistent senza orologio"), Redo::default());
        assert!(has(&s, "DA VERIFICARE"));
        assert!(!has(&s, "INCOERENTI"));
        let s = draw(&by("controlli d'armamento superati"), Redo::default());
        assert!(has(&s, "controlli d'armamento superati (SYS_STATUS)"));
        let ok = by("verifica del finto");
        let s = draw(&ok, redo_one_imu());
        assert!(has(&s, "IMU 2: nessun campione da SCALED_IMU2"));
        let s = draw(&ok, redo_halfway());
        assert!(has(&s, "Letta"));
        assert!(has(&s, AccelPose::RightDown.instruction()));
        assert!(has(&s, REDO_STOP));
        let s = draw(&ok, redo_done());
        assert!(has(&s, ALL_READ));
        // Una scheda che si è rivelata un'altra: il worker azzera la sessione, e
        // la verifica non c'è più.
        let other = AccelSnapshot {
            accel: AccelView::default(),
            reboot: RebootTrack::default(),
            ..ok.clone()
        };
        assert!(!has(&draw(&other, Redo::default()), TITLE));
        // Il riavvio mandato ma non ancora tornato: nessuna verifica.
        let pending = AccelSnapshot {
            reboot: RebootTrack {
                back: false,
                ..ok.reboot.clone()
            },
            ..ok.clone()
        };
        assert!(!has(&draw(&pending, Redo::default()), TITLE));
        // La scheda che chiede il riavvio sulla riuscita lo dice.
        let asks = AccelSnapshot {
            reboot: RebootTrack::default(),
            reboot_needed: true,
            board_asks_reboot: true,
            prearm: vec!["PreArm: Accels calibrated requires reboot".to_string()],
            ..ok
        };
        let s = draw(&asks, Redo::default());
        assert!(has(&s, super::super::BOARD_ASKS_LINE));
        assert!(!has(&s, TITLE));
    }

    /// I pulsanti della verifica: «Rifai le sei pose» e «Smetti» non mandano
    /// niente alla scheda, «Rileggi i parametri» chiede solo la rilettura.
    #[test]
    fn the_verify_buttons_send_nothing_to_the_board() {
        use eframe::egui::{vec2, CentralPanel, Event, Frame, PointerButton, RawInput, Rect};
        let gcs = Gcs::start(Box::new(|| {}));
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let t = tokens(ThemeKind::Dark);
        let size = SIZES[1];
        // Un giro della pagina con questi eventi: i testi disegnati e le azioni.
        let frame = |page: &mut Accelerometri, snap: &AccelSnapshot, events: Vec<Event>| {
            let inp = inputs(snap, size.y);
            let input = RawInput {
                screen_rect: Some(Rect::from_min_size(
                    eframe::egui::Pos2::ZERO,
                    vec2(size.x, 20_000.0),
                )),
                events,
                ..Default::default()
            };
            let mut actions = Actions::default();
            let mut output = ctx.run_ui(input, |ui| {
                CentralPanel::default()
                    .frame(Frame::NONE)
                    .show(ui, |ui| actions = page.draw(ui, &t, &inp, &gcs));
            });
            output.textures_delta.clear();
            (testkit::shapes(&output.shapes).texts, actions)
        };
        let click = |page: &mut Accelerometri, snap: &AccelSnapshot, label: &str| {
            frame(page, snap, Vec::new());
            let (texts, _) = frame(page, snap, Vec::new());
            let at = texts
                .iter()
                .find(|d| d.text == label)
                .unwrap_or_else(|| panic!("\"{label}\" non disegnato"))
                .rect
                .center();
            let press = |pressed| Event::PointerButton {
                pos: at,
                button: PointerButton::Primary,
                pressed,
                modifiers: Default::default(),
            };
            [
                vec![Event::PointerMoved(at)],
                vec![press(true)],
                vec![press(false)],
            ]
            .into_iter()
            .map(|events| frame(page, snap, events).1)
            .collect::<Vec<Actions>>()
        };
        let ok = returned(&fake_calibrated());
        let mut page = Accelerometri::new();
        let actions = click(&mut page, &ok, REDO);
        assert!(actions.iter().any(|a| a.redo == Some(true)));
        assert!(actions.iter().all(|a| a.requests.is_empty()));
        page.redo = redo_halfway();
        let actions = click(&mut page, &ok, REDO_STOP);
        assert!(actions.iter().any(|a| a.redo == Some(false)));
        assert!(actions.iter().all(|a| a.requests.is_empty()));
        let incomplete = AccelSnapshot {
            download: Some(Download::Incomplete {
                received: 998,
                total: 1000,
            }),
            ..ok
        };
        let actions = click(&mut Accelerometri::new(), &incomplete, REREAD);
        assert!(actions.iter().any(|a| a.reread));
        assert!(actions.iter().all(|a| a.requests.is_empty()));
    }
}
