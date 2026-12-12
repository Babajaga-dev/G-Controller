//! Il rapporto della scheda per bussola, le cause di un fallimento con il
//! consiglio di G-Controller, le alternative, e dopo l'«Accetta» quello che
//! la scheda tiene, riletto (`calib::mag::save_check`).
//!
//! L'esito è quello della scheda (`board_sentence`), e «Accetta» dipende solo
//! da quello. I giudizi calcolati da G-Controller sui numeri del rapporto
//! stanno nella tabella con la loro provenienza (`COMPUTED_SOURCE`) e il
//! limite usato: quando non coincidono con la scheda la riga lo dice
//! (`DISAGREEMENT`), e l'esito non cambia.

use eframe::egui::{self, Ui};
use gc_core::calc::compass::{
    board_sentence, check_report, computed_criteria, describe_dev_id, judge, limit_word,
    orientation_sentence, orientation_words, slot_of, CompassSlot, FailureCause, Judgement, Limits,
    MagReport, ReportCheck, COMPUTED_SOURCE, DISAGREEMENT, OFFS_EXPECTED_MG, OFFS_WIKI_MG,
    UNKNOWN_LIMIT,
};
use gc_core::calib::mag::{
    compared_values, orient_param, save_check, MagOutcome, MagRequest, SaveCheck, SaveVerdict,
};
use gc_core::calib::CalRequest;
use mavlink::dialects::ardupilotmega::MagCalStatus;

use super::{advice_line, limits_of, Actions, Column, MagSnapshot, NEW};
use crate::calib_ui::{
    action_button, blocked_by, body_panel, chip_line, guarded_reboot, reboot_state, refusal_line,
    text,
};
use crate::fmt::{num, MISSING};
use crate::table::{table, Columns, Row, Verdict};
use crate::theme::Tokens;
use crate::widgets::{self, Icon};

/// Sotto la decisione: che cosa succede se si lascia la pagina con il
/// rapporto in attesa (niente parte, niente si scarta).
pub const LEAVE_NOTE: &str = "Se lasci la pagina il rapporto resta qui: niente è salvato finché \
                              non premi «Accetta e salva», e le altre calibrazioni aspettano la \
                              tua scelta.";

/// Il pulsante che salva: principale, solo con tutti i rapporti SUCCESS.
pub const ACCEPT: &str = "Accetta e salva";
/// Scarta il rapporto («Annulla» alla scheda) e torna alle condizioni.
pub const DISCARD: &str = "Scarta e riprova";

/// Le righe della tabella del rapporto `r` della bussola `slot` (quella di
/// `slot_of`), giudicato con `limits`: la bussola, fitness, offset e la sua
/// lunghezza, diagonale, fuori diagonale, scala e orientamento.
pub fn report_rows(
    r: &MagReport,
    check: &ReportCheck,
    judgement: &Judgement,
    slot: Option<&CompassSlot>,
    limits: &Limits,
) -> Vec<Row> {
    let criteria = computed_criteria(check, limits);
    let criterion = |cause: FailureCause| criteria.iter().find(|c| c.cause == cause);
    let board_word = match judgement.board_success {
        Some(true) => "scheda: riuscita",
        Some(false) => "scheda: fallita",
        None => "scheda: —",
    };
    // Un giudizio calcolato, con il limite, la provenienza e, se non coincide
    // con la scheda, i due giudizi e la frase del disaccordo.
    let computed = |cause: FailureCause, ok: Option<bool>| {
        let limit = criterion(cause).map_or(UNKNOWN_LIMIT, |c| c.limit.as_str());
        let mut source = format!("{limit} · {COMPUTED_SOURCE}");
        let own = criterion(cause).map(|c| c.ok);
        if judgement.disagrees(cause) && own == Some(ok) {
            source.push_str(&format!(" · {board_word}. {DISAGREEMENT}"));
        }
        (source, verdict(ok))
    };
    let mut rows = Vec::new();
    let mut add =
        |check: &'static str, value: String, (source, verdict): (String, Option<Verdict>)| {
            rows.push(Row {
                verdict,
                ..Row::new(check, value, source)
            });
        };
    add(
        "Bussola",
        slot.map_or_else(|| MISSING.to_string(), |s| describe_dev_id(s.dev_id)),
        (
            slot.map_or_else(
                || "bussola non identificata".to_string(),
                |s| format!("priorità {} (compass_id del rapporto)", s.priority),
            ),
            None,
        ),
    );
    add(
        "Fitness",
        format!("{} mG", num(Some(f64::from(r.fitness)), 1)),
        computed(FailureCause::ResidualsHigh, check.fitness_ok),
    );
    let [x, y, z] = r.ofs.map(|c| num(Some(f64::from(c)), 0));
    add(
        "Offset",
        format!("({x}; {y}; {z}) mG"),
        computed(FailureCause::Offsets, check.offset_ok),
    );
    add(
        "Lunghezza dell'offset",
        format!("{} mG", num(Some(f64::from(check.offset_len)), 1)),
        (
            format!(
                "fino a {} mG (soglia empirica del wiki di ArduPilot) · atteso per questo \
                 drone: circa {} mG · {COMPUTED_SOURCE}",
                num(Some(f64::from(OFFS_WIKI_MG)), 0),
                num(Some(f64::from(OFFS_EXPECTED_MG)), 0)
            ),
            Some(if check.offset_over_wiki {
                Verdict::Warn("Oltre")
            } else {
                Verdict::Ok
            }),
        ),
    );
    let three =
        |v: [f32; 3], decimals: usize| v.map(|c| num(Some(f64::from(c)), decimals)).join(" · ");
    add(
        "Diagonale",
        three(r.diag, 2),
        computed(FailureCause::DiagScaling, Some(check.diag_ok)),
    );
    add(
        "Fuori diagonale",
        three(r.offdiag, 3),
        computed(FailureCause::DiagScaling, Some(check.offdiag_ok)),
    );
    let radius_by_board = match r.status {
        MagCalStatus::MAG_CAL_SUCCESS => Some(true),
        MagCalStatus::MAG_CAL_FAILED_RADIUS => Some(false),
        _ => None,
    };
    add(
        "Scala",
        check.scale_pct.map_or_else(
            || "nessuna posizione".to_string(),
            |pct| format!("{} % del raggio", signed(pct)),
        ),
        (
            "correzione del raggio del campo (scale_factor) · giudizio della scheda".to_string(),
            verdict(radius_by_board),
        ),
    );
    add(
        "Orientamento",
        check.orientation_pass.map_or_else(
            || MISSING.to_string(),
            |_| {
                format!(
                    "fiducia {}",
                    num(Some(f64::from(r.orientation_confidence)), 2)
                )
            },
        ),
        (
            orientation_sentence(r, check),
            match check.orientation_pass {
                Some(true) => Some(Verdict::Ok),
                Some(false) => Some(Verdict::Bad("Non superato")),
                None => None,
            },
        ),
    );
    rows
}

/// "Ok", "Fuori limite" o nessun giudizio senza il limite (`limit_word`).
fn verdict(ok: Option<bool>) -> Option<Verdict> {
    match ok {
        Some(true) => Some(Verdict::Ok),
        Some(false) => Some(Verdict::Bad(limit_word(Some(false)))),
        None => None,
    }
}

/// Una percentuale con il segno: "+3,0", "−2,5".
fn signed(pct: f32) -> String {
    let n = num(Some(f64::from(pct)), 1);
    if pct > 0.0 {
        format!("+{n}")
    } else {
        n
    }
}

/// Le bussole della maschera, dalla priorità 0.
pub(super) fn compasses(mask: u8) -> impl Iterator<Item = u8> {
    (0..8u8).filter(move |id| mask & (1 << id) != 0)
}

/// Il nome di una causa nelle frasi.
fn cause_name(c: FailureCause) -> &'static str {
    match c {
        FailureCause::Radius => "Raggio del campo",
        FailureCause::Orientation => "Orientamento",
        FailureCause::ResidualsHigh => "Residui",
        FailureCause::Offsets => "Offset",
        FailureCause::DiagScaling => "Diagonale e fuori diagonale",
        FailureCause::Other => "Altro",
    }
}

/// Le alternative dopo due fallimenti di fila con una causa in comune, con i
/// compromessi scritti per esteso.
pub const ALTERNATIVES: [&str; 4] = [
    "Allontanati dai disturbi: auto, ferri del cemento armato, cavi di potenza, \
     attrezzi. Costa solo cercare un altro posto; sulla scheda non cambia niente.",
    "Controlla AHRS_ORIENTATION e COMPASS_ORIENTx: un verso sbagliato della scheda o \
     della bussola dà residui alti e un orientamento non accettato. Costa una \
     scrittura dei parametri e un riavvio.",
    "Cerca parti magnetizzate vicino alla bussola (viti, magneti, cavi); alzare \
     COMPASS_OFFS_MAX accetta offset più grandi, ma non toglie il disturbo.",
    "Come ripiego da campo, la calibrazione «large vehicle» con la prua nota: niente \
     giro, ma ogni grado di errore sulla prua vale circa 4 mG di offset, e la diagonale \
     torna a 1 (nessuna correzione del ferro dolce).",
];

/// Lo stato `Reported`: un pannello per bussola con l'esito della scheda, la
/// tabella e le cause; le alternative; «Accetta e salva» e «Scarta e
/// riprova».
pub(super) fn reported_stage(ui: &mut Ui, c: &Column, out: &mut Actions) {
    let Column { t, s, slots, .. } = *c;
    let mut all_success = true;
    let mut any_failure = false;
    for id in compasses(s.mag.mask) {
        let report = s.mag.reports.get(&id);
        all_success &= report.is_some_and(|r| r.status == MagCalStatus::MAG_CAL_SUCCESS);
        any_failure |= report.is_some_and(|r| {
            board_sentence(r.status).is_some() && r.status != MagCalStatus::MAG_CAL_SUCCESS
        });
        let title = format!("Rapporto della bussola {id}");
        widgets::titled_panel(
            ui,
            t,
            &title,
            "dalla scheda, MAG_CAL_REPORT",
            |_| {},
            |ui| {
                let Some(r) = report else {
                    widgets::panel_body(ui, 16, |ui| {
                        chip_line(
                            ui,
                            t,
                            (Icon::Dash, t.off, MISSING),
                            "Rapporto non ancora arrivato",
                        );
                    });
                    return;
                };
                let slot = slot_of(slots, r);
                let limits = limits_of(slots, r, &s.params);
                let check = check_report(r, &limits);
                let judgement = judge(r, &limits);
                widgets::panel_body(ui, 10, |ui| {
                    ui.spacing_mut().item_spacing.y = 8.0;
                    let head = board_head(t, r.status);
                    chip_line(ui, t, head.0, &head.1);
                    if slot.is_none() {
                        text(
                            ui,
                            t,
                            &format!("{MISSING} · bussola non identificata"),
                            false,
                        );
                    }
                });
                let rows = report_rows(r, &check, &judgement, slot, &limits);
                let columns = Columns::new(ui, t, rows.iter());
                table(ui, t, columns, &rows);
                let causes = judgement.causes();
                if !causes.is_empty() {
                    widgets::panel_body(ui, 16, |ui| {
                        ui.add_space(10.0);
                        ui.spacing_mut().item_spacing.y = 8.0;
                        text(ui, t, "Cause", true);
                        for cause in causes {
                            text(
                                ui,
                                t,
                                &format!("{}: {}", cause_name(cause), advice_line(cause)),
                                false,
                            );
                        }
                    });
                }
            },
        );
    }
    if any_failure && c.alternatives {
        body_panel(ui, t, "Alternative", |ui| {
            text(
                ui,
                t,
                "Due fallimenti di fila con una causa in comune: prima di riprovare allo \
                 stesso modo, valuta queste strade (consiglio di G-Controller).",
                false,
            );
            for line in ALTERNATIVES {
                text(ui, t, line, false);
            }
        });
    }
    body_panel(ui, t, "Decisione", |ui| {
        let block = if all_success {
            blocked_by(&[
                s.board.link_row(),
                s.board.identity_row(),
                s.board.armed_row(),
            ])
        } else {
            Some(
                "«Accetta» solo con la calibrazione riuscita per ogni bussola, secondo la \
                 scheda"
                    .to_string(),
            )
        };
        if action_button(ui, t, ACCEPT, Some(Icon::Upload), true, block.as_deref()) {
            out.requests.push(CalRequest::Mag(MagRequest::Accept));
        }
        if action_button(ui, t, DISCARD, Some(Icon::Restart), false, None) {
            out.requests.push(CalRequest::Mag(MagRequest::Cancel));
            out.requests.push(CalRequest::Mag(MagRequest::Clear));
        }
        text(ui, t, LEAVE_NOTE, false);
        refusal_line(ui, t, c.refusal);
    });
}

/// Il verdetto dei parametri riletti (`save_check`) per ogni bussola della
/// maschera, nell'ordine delle bussole; `None` per una bussola senza
/// rapporto. Si calcola una volta per disegno.
pub(super) fn save_checks(s: &MagSnapshot) -> Vec<(u8, Option<SaveCheck>)> {
    compasses(s.mag.mask)
        .map(|id| {
            let check = s
                .mag
                .reports
                .get(&id)
                .map(|r| save_check(r, &s.params, &s.mag.params_after));
            (id, check)
        })
        .collect()
}

/// Ogni bussola della maschera è salvata secondo i parametri riletti: le
/// tre risposte per bussola sono salvata, non salvata e non riletta, e solo
/// la prima conta.
pub(super) fn all_saved(checks: &[(u8, Option<SaveCheck>)]) -> bool {
    !checks.is_empty()
        && checks
            .iter()
            .all(|(_, c)| c.as_ref().is_some_and(|c| c.verdict == SaveVerdict::Saved))
}

/// La testa del rapporto: l'esito della scheda con la pastiglia; per un
/// codice intermedio "—" e il codice.
fn board_head(
    t: &Tokens,
    status: MagCalStatus,
) -> ((Icon, eframe::egui::Color32, &'static str), String) {
    match board_sentence(status) {
        Some(sentence) if status == MagCalStatus::MAG_CAL_SUCCESS => {
            ((Icon::Check, t.ok, "Riuscita"), sentence.to_string())
        }
        Some(sentence) => ((Icon::Cross, t.bad, "Fallita"), sentence.to_string()),
        None => (
            (Icon::Dash, t.off, MISSING),
            format!("codice {} non riconosciuto come esito", status as u8),
        ),
    }
}

/// Un valore riletto o del rapporto, esatto, con la virgola e il segno meno.
pub(super) fn exact(v: Option<f32>) -> String {
    v.filter(|v| v.is_finite()).map_or_else(
        || MISSING.to_string(),
        |v| format!("{v}").replace('.', ",").replace('-', "−"),
    )
}

/// Dopo l'«Accetta», senza nessuna bussola da confrontare (la scheda è
/// cambiata: niente della sessione di prima vale per questa).
const NOTHING_CALIBRATED: &str =
    "Nessuna bussola di questa scheda da confrontare: niente da rileggere né da riavviare.";

/// La pastiglia di una fine dopo l'«Accetta».
fn saved_look(t: &Tokens, o: MagOutcome) -> (Icon, eframe::egui::Color32, &'static str) {
    match o {
        MagOutcome::Accepted => (Icon::Check, t.ok, "ACCEPTED"),
        MagOutcome::AcceptFailed { .. } => (Icon::Cross, t.bad, "FAILED"),
        MagOutcome::AcceptUnknown { .. } => (Icon::Alert, t.warn, "Senza risposta"),
        MagOutcome::Cancelled { .. } => (Icon::Alert, t.warn, "Annullata"),
        MagOutcome::Armed => (Icon::Alert, t.warn, "Scartato"),
        MagOutcome::Interrupted { .. } | MagOutcome::Refused(_) | MagOutcome::NoAck => {
            (Icon::Alert, t.warn, "Interrotta")
        }
    }
}

/// Il verdetto di `save_check` in parole, con la pastiglia.
pub fn verdict_words(
    t: &Tokens,
    v: &SaveVerdict,
) -> ((Icon, eframe::egui::Color32, &'static str), String) {
    match v {
        SaveVerdict::Saved => (
            (Icon::Check, t.ok, "Salvati"),
            "salvati: i parametri riletti coincidono con il rapporto".to_string(),
        ),
        SaveVerdict::Differs(names) => (
            (Icon::Cross, t.bad, "Non salvati"),
            format!("non salvati: diversi dal rapporto {}", names.join(", ")),
        ),
        SaveVerdict::NotReread(names) => (
            (Icon::Dash, t.off, MISSING),
            format!("non riletto: {}", names.join(", ")),
        ),
        SaveVerdict::NoInstance => (
            (Icon::Dash, t.off, MISSING),
            "istanza non trovata: rileggi i parametri".to_string(),
        ),
    }
}

/// Le righe riletto / rapporto di una bussola salvata nell'istanza
/// `instance`: offset in mG, diagonale, fuori diagonale e scala senza unità,
/// e `COMPASS_ORIENT*` solo se diversa dalla rotazione vecchia.
fn reread_lines(
    r: &MagReport,
    instance: u8,
    after: &std::collections::BTreeMap<String, f32>,
) -> Vec<String> {
    let values = compared_values(r, instance);
    let group = |what: &str, unit: &str, part: &[(&str, f32)]| {
        let reread: Vec<String> = part
            .iter()
            .map(|(n, _)| exact(after.get(*n).copied()))
            .collect();
        let report: Vec<String> = part.iter().map(|(_, v)| exact(Some(*v))).collect();
        format!(
            "{what}: riletti {} · rapporto {}{unit}",
            reread.join("; "),
            report.join("; ")
        )
    };
    let mut lines = Vec::new();
    for (what, unit, range) in [
        ("Offset", " mG", 0..3),
        ("Diagonale", "", 3..6),
        ("Fuori diagonale", "", 6..9),
        ("Scala", "", 9..10),
    ] {
        if let Some(part) = values.get(range) {
            lines.push(group(what, unit, part));
        }
    }
    if let Some(name) = orient_param(instance) {
        if let Some(v) = after.get(name) {
            if *v != f32::from(r.old_orientation) {
                lines.push(format!(
                    "{name} riletto: «{}» (prima «{}»)",
                    orientation_words(*v as u8),
                    orientation_words(r.old_orientation)
                ));
            }
        }
    }
    lines
}

/// La fine dopo un «Accetta»: l'esito che dice il worker, poi per ogni
/// bussola della maschera il verdetto di `save_check` con i valori riletti
/// accanto a quelli del rapporto, poi «Riavvia la FC».
pub(super) fn saved_stage(ui: &mut Ui, c: &Column, o: MagOutcome, out: &mut Actions) {
    let Column {
        t, s, gcs, checks, ..
    } = *c;
    body_panel(ui, t, "Salvataggio", |ui| {
        chip_line(ui, t, saved_look(t, o), &o.text());
        if let Some(w) = s.mag.accept.and_then(|a| a.warning()) {
            text(ui, t, &w, false);
        }
        if checks.is_empty() {
            text(ui, t, NOTHING_CALIBRATED, false);
        }
        for (id, check) in checks {
            let (Some(r), Some(check)) = (s.mag.reports.get(id), check) else {
                chip_line(
                    ui,
                    t,
                    (Icon::Dash, t.off, MISSING),
                    &format!("Bussola {id}: rapporto non arrivato, niente da confrontare"),
                );
                continue;
            };
            let (look, words) = verdict_words(t, &check.verdict);
            let name = slot_of(&s.slots(), r).map_or_else(String::new, |sl| {
                format!(" ({})", describe_dev_id(sl.dev_id))
            });
            chip_line(ui, t, look, &format!("Bussola {id}{name}: {words}"));
            if !check.skipped.is_empty() {
                text(
                    ui,
                    t,
                    &format!(
                        "Non presenti in questo firmware: {}",
                        check.skipped.join(", ")
                    ),
                    false,
                );
            }
            if let Some(i) = check.instance {
                for line in reread_lines(r, i, &s.mag.params_after) {
                    text(ui, t, &line, false);
                }
            }
        }
        // Con nessun rapporto di questa scheda (un'altra scheda dopo
        // l'«Accetta») non c'è niente che un riavvio renda valido.
        if !s.mag.reports.is_empty() {
            let key = egui::Id::NULL.with("bussola-rapporto-riavvio");
            if guarded_reboot(ui, t, gcs, &s.board, true, key) {
                out.requests.push(CalRequest::Reboot);
            }
            if let Some(line) = reboot_state(&s.reboot) {
                text(ui, t, line, false);
            }
        }
        if action_button(ui, t, NEW, None, false, None) {
            out.requests.push(CalRequest::Mag(MagRequest::Clear));
        }
        refusal_line(ui, t, c.refusal);
    });
    if super::verify::after_accept(s) {
        super::verify::verify_panel(ui, c, super::verify::Mode::AfterReboot, out);
    }
}
