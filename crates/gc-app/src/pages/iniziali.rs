//! La pagina «Parametri iniziali» (pezzo `iniziali`, task 13 del piano della
//! Configurazione): i valori dell'Initial Tune di Mission Planner, calcolati da
//! elica e celle del profilo (`calc::initial`), messi accanto a quelli della
//! scheda e proposti ai Parametri solo dove differiscono.
//!
//! La pagina non scrive sulla scheda e non giudica: il giudizio del pezzo è
//! quello di `checks` (lo stesso della Panoramica), che l'intestazione mostra.

use eframe::egui::text::LayoutJob;
use eframe::egui::{Label, ScrollArea, TextFormat, Ui};
use gc_core::calc::initial::{compute, InitialError, InitialValue, SOURCE};
use gc_core::checks::AUTOTUNE_NOTE;
use gc_core::params::meta::MetaDb;
use gc_core::profile::{Airframe, Profile, Recommended};
use gc_core::text::it_num;

use super::{Page, PageCx};
use crate::calib_ui::CalLayout;
use crate::config_ui::{
    body_label, layout, note_label, piece_header, FromGcs, ParamRow, Proposer, Show,
};
use crate::fmt::MISSING;
use crate::theme::{Face, Tokens};
use crate::widgets::ShowSettled;
use crate::widgets::{self, Icon, PANEL_GAP};

#[cfg(test)]
mod tests;

/// Il nome con cui la pagina firma le proposte ai Parametri.
const FROM: &str = "Parametri iniziali";
/// Il nome del pulsante che le manda.
const PROPOSE_LABEL: &str = "Proponi i parametri iniziali";
/// La fonte delle formule, per le righe.
const TUNE: &str = "Initial Tune di Mission Planner";
/// Quando si fanno questi valori.
const WHEN: &str = "prova 11, prima del primo volo";
/// Perché `MOT_THST_HOVER` non si propone mai: scelta di G-Controller, che si
/// scosta da Mission Planner (lo scrive sempre a 0,2).
const HOVER_WHY: &str = "Questa pagina non lo propone: la scheda lo impara in volo \
                         (MOT_HOVER_LEARN) e un valore diverso dal punto di partenza può \
                         essere quello imparato; se l'imparato è più alto di 0,2, \
                         riscriverlo a 0,2 farebbe partire il gas sotto la spinta che \
                         serve per stare in aria. Qui si legge soltanto.";
/// Il motivo dell'avviso d'intervallo dei Parametri per un filtro dell'errore:
/// i metadati vengono dal ramo elicottero (`AC_AttitudeControl_Heli`).
const HELI_RANGE: &str = "l'intervallo dei metadati viene dal ramo elicottero \
                          (AC_AttitudeControl_Heli): l'avviso d'intervallo nei Parametri per \
                          questo nome è atteso e non vuol dire che il valore sia sbagliato";

pub struct Iniziali {
    proposer: Proposer,
}

impl Default for Iniziali {
    fn default() -> Self {
        Iniziali {
            proposer: new_proposer(),
        }
    }
}

/// Il `Proposer` della pagina, con il nome del suo pulsante.
fn new_proposer() -> Proposer {
    Proposer::labelled(PROPOSE_LABEL)
}

/// Che cosa significa ogni parametro del calcolo, in parole.
fn label(name: &str) -> &'static str {
    match name {
        "MOT_THST_EXPO" => "curva della spinta dei motori",
        "INS_GYRO_FILTER" => "filtro del giroscopio",
        "ATC_RAT_RLL_FLTD" => "filtro D del rollio",
        "ATC_RAT_RLL_FLTT" => "filtro del riferimento del rollio",
        "ATC_RAT_RLL_FLTE" => "filtro dell'errore del rollio",
        "ATC_RAT_PIT_FLTD" => "filtro D del beccheggio",
        "ATC_RAT_PIT_FLTT" => "filtro del riferimento del beccheggio",
        "ATC_RAT_PIT_FLTE" => "filtro dell'errore del beccheggio",
        "ATC_RAT_YAW_FLTD" => "filtro D dell'imbardata",
        "ATC_RAT_YAW_FLTT" => "filtro del riferimento dell'imbardata",
        "ATC_RAT_YAW_FLTE" => "filtro dell'errore dell'imbardata",
        "ATC_ACC_R_MAX" => "accelerazione massima del rollio (°/s²)",
        "ATC_ACC_P_MAX" => "accelerazione massima del beccheggio (°/s²)",
        "ATC_ACC_Y_MAX" => "accelerazione massima dell'imbardata (°/s²)",
        "INS_ACCEL_FILTER" => "filtro dell'accelerometro",
        "ATC_THR_MIX_MAN" => "peso del gas nel mix in manuale",
        "MOT_THST_HOVER" => "spinta di partenza per stare in aria",
        _ => "parametro del calcolo",
    }
}

/// Una nota in più per un valore fuori dall'intervallo dei metadati: solo per i
/// filtri dell'errore, che i metadati danno a 5–50 Hz perché vengono dal ramo
/// elicottero. Per un altro nome fuori intervallo niente: non si inventa un
/// motivo che non si conosce.
fn range_note(meta: &MetaDb, v: &InitialValue) -> Option<String> {
    let (low, high) = meta.get(v.param)?.range?;
    let outside = f64::from(v.value) < low || f64::from(v.value) > high;
    (outside && v.param.ends_with("_FLTE")).then(|| {
        format!(
            "{HELI_RANGE} (metadati {}–{})",
            it_num(low as f32),
            it_num(high as f32)
        )
    })
}

/// Le righe consigliate dei valori che si giudicano e si propongono: il
/// calcolato con la sua formula in parole e la fonte.
fn recommended(meta: &MetaDb, list: &[&InitialValue]) -> Vec<Recommended> {
    list.iter()
        .map(|v| Recommended {
            param: v.param.to_string(),
            value: v.value,
            why: match range_note(meta, v) {
                Some(note) => format!("{}; {note}", v.rule),
                None => v.rule.to_string(),
            },
            source: TUNE.to_string(),
            verify: false,
            // `kind` è solo dei consigliati del pezzo «joypad».
            kind: None,
        })
        .collect()
}

/// I valori da proporre, come li vuole la proposta (`config::plan` ne tiene
/// solo i diversi dalla scheda): quelli che si giudicano. Un valore che la
/// scheda impara da sé (`MOT_THST_HOVER`) non si propone mai.
fn wanted(list: &[&InitialValue]) -> Vec<(String, f32)> {
    list.iter()
        .map(|v| (v.param.to_string(), v.value))
        .collect()
}

/// Una riga «etichetta valore» che va a capo.
fn fact(ui: &mut Ui, t: &Tokens, name: &str, value: &str) {
    let mut job = LayoutJob::default();
    job.wrap.max_width = ui.available_width();
    job.append(name, 0.0, TextFormat::simple(Face::Body.font(13.0), t.tx2));
    job.append(value, 8.0, TextFormat::simple(Face::Num.font(13.0), t.tx));
    ui.add(Label::new(job).wrap());
}

/// Il perché il calcolo non si fa, per l'errore del profilo.
fn error_text(e: &InitialError) -> String {
    format!("Nessuna proposta: {e}")
}

/// Che cosa dice il pannello della proposta quando il calcolo non si fa: il
/// motivo sta una volta sola, nei «Dati del calcolo».
const NO_PROPOSAL: &str = "Nessuna proposta: il calcolo non si può fare, il motivo è nei «Dati \
                           del calcolo».";

/// «Dati del calcolo»: elica, celle e chimica del profilo con la loro fonte, la
/// fonte delle formule e quando si fanno; se il calcolo non si può fare, il
/// perché a parole.
fn data_panel(
    ui: &mut Ui,
    t: &Tokens,
    a: &Airframe,
    result: &Result<Vec<InitialValue>, InitialError>,
) {
    widgets::titled_panel(
        ui,
        t,
        "Dati del calcolo",
        &format!("({WHEN})"),
        |_| {},
        |ui| {
            widgets::panel_body(ui, 14, |ui| {
                ui.spacing_mut().item_spacing.y = 6.0;
                fact(
                    ui,
                    t,
                    "Elica del profilo",
                    &format!("{} pollici", it_num(a.prop_in)),
                );
                fact(
                    ui,
                    t,
                    "Batteria del profilo",
                    &format!("{} celle {}", a.cells, a.chemistry.name()),
                );
                let source = if a.source.is_empty() {
                    MISSING
                } else {
                    &a.source
                };
                fact(ui, t, "Fonte dei dati del profilo", source);
                fact(ui, t, "Formule", SOURCE);
                note_label(
                    ui,
                    t,
                    "Queste formule dipendono solo dal diametro dell'elica: le celle e la \
                     chimica non cambiano nessuno dei valori qui sotto.",
                );
                if let Err(e) = result {
                    ui.horizontal_top(|ui| {
                        ui.spacing_mut().item_spacing.x = 10.0;
                        widgets::chip(ui, t.warn, Icon::Alert, "Non calcolabile");
                        body_label(ui, t, &error_text(e));
                    });
                }
            });
        },
    );
}

/// «Anteprima delle differenze»: una riga per valore, con quello della scheda,
/// il calcolato in magenta, la formula e lo stato.
fn preview_panel(ui: &mut Ui, cx: &PageCx, rows: &[ParamRow], show: &mut dyn Show) {
    widgets::titled_panel(
        ui,
        cx.tokens,
        "Anteprima delle differenze",
        "scheda e calcolato, un parametro per riga",
        |_| {},
        |ui| show.rows(ui, cx, rows),
    );
}

/// «Non si propone»: i valori che la scheda impara da sé, letti e mai
/// proposti, con il perché. La riga non ha consigliato, quindi non è «Diverso».
fn learned_panel(
    ui: &mut Ui,
    cx: &PageCx,
    rows: &[ParamRow],
    notes: &[String],
    show: &mut dyn Show,
) {
    let t = cx.tokens;
    widgets::titled_panel(
        ui,
        t,
        "Non si propone",
        "valori che la scheda impara in volo",
        |_| {},
        |ui| {
            show.rows(ui, cx, rows);
            widgets::panel_body(ui, 14, |ui| {
                ui.spacing_mut().item_spacing.y = 6.0;
                for n in notes {
                    note_label(ui, t, n);
                }
                note_label(ui, t, HOVER_WHY);
            });
        },
    );
}

/// Il testo dell'AutoTune, con la nota di `checks` (`AUTOTUNE_NOTE`): quando i
/// valori della scheda differiscono dal calcolo, il giudizio del pezzo la dice.
fn autotune_text() -> String {
    format!(
        "Questi sono i valori di partenza, da mettere prima del primo volo. L'AutoTune e \
         la messa a punto in volo li cambiano di proposito: dopo, il pezzo resta \
         «Parziale» con la nota «{AUTOTUNE_NOTE}»."
    )
}

/// Che cosa non fare dopo un AutoTune.
const AUTOTUNE_WARNING: &str = "Non riproporre questi valori sopra un AutoTune: riscriverebbero \
                                quelli messi a punto in volo con quelli di partenza.";

/// L'AutoTune: a parole che cosa vuol dire un valore diverso dal calcolo.
fn autotune_panel(ui: &mut Ui, t: &Tokens) {
    widgets::titled_panel(
        ui,
        t,
        "Dopo l'AutoTune",
        "",
        |_| {},
        |ui| {
            widgets::panel_body(ui, 14, |ui| {
                ui.spacing_mut().item_spacing.y = 6.0;
                body_label(ui, t, &autotune_text());
                body_label(ui, t, AUTOTUNE_WARNING);
            });
        },
    );
}

/// Il titolo del pezzo `id` del profilo con il suo numero, per i rimandi.
fn piece_ref(p: &Profile, id: &str) -> String {
    p.pieces.iter().find(|s| s.id == id).map_or_else(
        || id.to_string(),
        |s| format!("pezzo {} ({})", s.number, s.title),
    )
}

/// Che cosa dice il pannello «Esclusi» di `ACRO_YAW_P`.
const ACRO_EXCLUDED: &str = "ACRO_YAW_P: non esiste su questo firmware (ArduCopter 4.8).";

/// «Esclusi»: quello che Mission Planner imposta e questa pagina no, e perché.
fn excluded_panel(ui: &mut Ui, t: &Tokens, p: &Profile) {
    widgets::titled_panel(
        ui,
        t,
        "Esclusi",
        "",
        |_| {},
        |ui| {
            widgets::panel_body(ui, 14, |ui| {
                ui.spacing_mut().item_spacing.y = 6.0;
                body_label(
                    ui,
                    t,
                    &format!(
                        "Batteria e recinto: sono nel {} e nel {}.",
                        piece_ref(p, "batteria"),
                        piece_ref(p, "failsafe")
                    ),
                );
                body_label(ui, t, ACRO_EXCLUDED);
            });
        },
    );
}

/// La pagina intera, che scorre: l'intestazione del pezzo e, in due colonne
/// (o una), le righe e la proposta a sinistra, i dati, l'AutoTune e gli esclusi
/// a destra. Le righe e la proposta passano da `show` (`config_ui::Show`): dal
/// vivo `FromGcs`, nelle prove con parametri fissi.
pub(crate) fn draw(ui: &mut Ui, cx: &mut PageCx, proposer: &mut Proposer, show: &mut dyn Show) {
    ScrollArea::vertical()
        .auto_shrink([false, false])
        .show_settled(ui, |ui| body(ui, cx, proposer, show));
}

/// Il contenuto di `draw`, dentro lo scorrimento.
fn body(ui: &mut Ui, cx: &mut PageCx, proposer: &mut Proposer, show: &mut dyn Show) {
    ui.spacing_mut().item_spacing.y = PANEL_GAP;
    piece_header(ui, cx, "iniziali");
    let profile = cx.profile;
    let t = cx.tokens;
    let result = compute(&profile.airframe);
    let list: &[InitialValue] = result.as_deref().unwrap_or_default();
    let (judged, learned): (Vec<&InitialValue>, Vec<&InitialValue>) =
        list.iter().partition(|v| v.judged);
    let recs = recommended(cx.meta, &judged);
    let rows: Vec<ParamRow> = judged
        .iter()
        .zip(&recs)
        .map(|(v, r)| ParamRow {
            name: v.param,
            label: label(v.param),
            recommended: Some(r),
            tag: None,
        })
        .collect();
    let learned_rows: Vec<ParamRow> = learned
        .iter()
        .map(|v| ParamRow {
            name: v.param,
            label: label(v.param),
            recommended: None,
            tag: None,
        })
        .collect();
    let learned_notes: Vec<String> = learned
        .iter()
        .map(|v| {
            format!(
                "{}: Mission Planner lo scrive sempre a {}, come punto di partenza.",
                v.param,
                it_num(v.value)
            )
        })
        .collect();
    let want = wanted(&judged);
    let mut main = |ui: &mut Ui, cx: &mut PageCx| {
        if result.is_err() {
            widgets::titled_panel(
                ui,
                t,
                "Proposta",
                "",
                |_| {},
                |ui| {
                    widgets::panel_body(ui, 14, |ui| body_label(ui, t, NO_PROPOSAL));
                },
            );
            return;
        }
        preview_panel(ui, cx, &rows, show);
        learned_panel(ui, cx, &learned_rows, &learned_notes, show);
        show.proposal(proposer, ui, cx, FROM, &want);
    };
    let side = |ui: &mut Ui| {
        data_panel(ui, t, &profile.airframe, &result);
        autotune_panel(ui, t);
        excluded_panel(ui, t, profile);
    };
    match layout(ui.available_width()) {
        CalLayout::Side { main: width } => {
            ui.horizontal_top(|ui| {
                ui.spacing_mut().item_spacing.x = PANEL_GAP;
                ui.vertical(|ui| {
                    ui.set_width(width);
                    ui.spacing_mut().item_spacing.y = PANEL_GAP;
                    main(ui, cx);
                });
                ui.vertical(|ui| {
                    ui.set_width(ui.available_width());
                    ui.spacing_mut().item_spacing.y = PANEL_GAP;
                    side(ui);
                });
            });
        }
        CalLayout::Stacked => {
            data_panel(ui, t, &profile.airframe, &result);
            main(ui, cx);
            autotune_panel(ui, t);
            excluded_panel(ui, t, profile);
        }
    }
}

impl Page for Iniziali {
    fn id(&self) -> &'static str {
        "iniziali"
    }

    fn title(&self) -> &'static str {
        "Parametri iniziali"
    }

    fn ui(&mut self, ui: &mut Ui, cx: &mut PageCx) {
        draw(ui, cx, &mut self.proposer, &mut FromGcs);
    }
}
