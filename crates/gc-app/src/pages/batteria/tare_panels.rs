//! I due pannelli della taratura col multimetro (prove 4.2 e 4.3): la media
//! della scheda, il campo del multimetro, il calcolo con la formula scritta e
//! «Proponi».

use std::time::Instant;

use eframe::egui::{vec2, Id, Rect, Ui};
use gc_core::calc::battery::{AverageError, Mean, MIN_SAMPLES};

use super::tare::{amp_calc, digits, parse_meter, volt_calc, Calc, Point, AMP_RANGE, VOLT_RANGE};
use super::{Batteria, Inputs, Out};
use crate::app::{spot_guard, WindowGuard};
use crate::calib_ui::{action_button, chip_line, procedure_tag, rule, text, TagKind, ADVICE};
use crate::fields;
use crate::fmt::MISSING;
use crate::pages::PageCx;
use crate::theme::{Face, Tokens};
use crate::widgets::{self, Icon};

const TAKE: &str = "Prendi la media";
const CLEAR: &str = "Azzera";
const PROPOSE: &str = "Proponi";
/// L'altezza di una riga di pulsanti (`calib_ui::action_button`), per il posto
/// della guardia dei clic.
const BUTTON_ROW: f32 = 32.0;

/// La guardia dei clic della riga di pulsanti che sta per essere disegnata
/// (`app::spot_guard`): sopra di loro le righe cambiano altezza (la media, gli
/// errori del campo, il risultato), e un pulsante che si sposta sotto il
/// puntatore non prende il clic cominciato subito dopo. `key` è il nome della
/// riga, unico nella pagina.
fn guard(ui: &Ui, t: &Tokens, key: &str) -> WindowGuard {
    let place = Rect::from_min_size(ui.cursor().min, vec2(ui.available_width(), BUTTON_ROW));
    spot_guard(ui, t, Id::NULL.with("batteria-guardia").with(key), place)
}

/// La media di adesso di una lettura: i campioni e l'escursione, o il motivo
/// per cui non c'è, a parole. Mai due volte lo stesso testo: la pastiglia dice
/// lo stato, la riga il resto.
fn mean_now(ui: &mut Ui, t: &Tokens, mean: &Result<Mean, AverageError>, unit: &str, decimals: i32) {
    match mean {
        Ok(m) => chip_line(
            ui,
            t,
            (Icon::Check, t.ok, "Pronta"),
            &format!(
                "Media degli ultimi 5 s: {} {unit} · campioni: {} di almeno {MIN_SAMPLES} · \
                 escursione {} {unit}",
                digits(m.value, decimals),
                m.samples,
                digits(m.spread, decimals)
            ),
        ),
        Err(AverageError::Stale) => {
            chip_line(
                ui,
                t,
                (Icon::Alert, t.warn, "Ferma"),
                &AverageError::Stale.to_string(),
            );
        }
        Err(e) => chip_line(ui, t, (Icon::Dash, t.off, "In corso"), &e.to_string()),
    }
}

/// La media presa, o «—».
fn taken_line(ui: &mut Ui, t: &Tokens, taken: Option<&Mean>, unit: &str, decimals: i32) {
    let s = taken.map_or_else(
        || format!("Media presa: {MISSING}"),
        |m| {
            format!(
                "Media presa: {} {unit} · {} campioni · escursione {} {unit}",
                digits(m.value, decimals),
                m.samples,
                digits(m.spread, decimals)
            )
        },
    );
    text(ui, t, &s, taken.is_some());
}

/// Il campo del multimetro con l'unità e l'etichetta «osservazione
/// dell'operatore»; sotto, a parole, perché un testo non è un valore usabile.
fn meter_field(
    ui: &mut Ui,
    t: &Tokens,
    id: &str,
    label: &str,
    point: &mut Point,
    unit: &str,
    range: (f32, f32),
) {
    let parsed = parse_meter(&point.meter, unit, range);
    ui.horizontal(|ui| {
        ui.spacing_mut().item_spacing.x = 10.0;
        ui.label(
            eframe::egui::RichText::new(label)
                .font(Face::Semibold.font(13.0))
                .color(t.tx),
        );
        fields::text_field(ui, t, &mut point.meter, id, "", parsed.is_err());
        ui.label(
            eframe::egui::RichText::new(unit)
                .font(Face::Body.font(13.0))
                .color(t.tx2),
        );
        procedure_tag(ui, t, TagKind::Operator);
    });
    if let Err(why) = parsed {
        chip_line(ui, t, (Icon::Alert, t.warn, "Controlla"), &why);
    }
}

/// «Prendi la media» e «Azzera» di un punto, con la guardia dei clic `key`.
fn point_buttons(
    ui: &mut Ui,
    t: &Tokens,
    key: &str,
    ready: bool,
    point: &mut Point,
    mean: &Result<Mean, AverageError>,
) {
    let guard = guard(ui, t, key);
    ui.horizontal(|ui| {
        let block = if ready {
            None
        } else {
            Some("la media non è pronta")
        };
        let take = action_button(ui, t, TAKE, Some(Icon::Battery), false, block);
        if guard.take(ui.ctx(), take) {
            point.taken = mean.as_ref().ok().copied();
        }
        let empty = if point.is_empty() {
            Some("niente da azzerare")
        } else {
            None
        };
        let clear = action_button(ui, t, CLEAR, Some(Icon::Restart), false, empty);
        if guard.take(ui.ctx(), clear) {
            *point = Point::default();
        }
    });
}

/// Il risultato di un calcolo: che cosa manca, perché non torna, o il valore
/// nuovo con la formula e l'eventuale consiglio. Dà il motivo che tiene spento
/// «Proponi», se c'è (quando manca qualcosa, solo quello).
fn result_block(ui: &mut Ui, t: &Tokens, calc: &Calc) -> Option<String> {
    match calc {
        // Che cosa manca lo dice una volta sola, accanto a «Proponi» spento.
        Calc::Waiting(why) => Some(format!("Manca: {why}")),
        Calc::Failed(why) => {
            chip_line(
                ui,
                t,
                (Icon::Cross, t.bad, "Non calcolabile"),
                &format!("Non si può calcolare: {why}"),
            );
            Some("il calcolo non torna".to_string())
        }
        Calc::Ready(r) => {
            let values: Vec<String> = r
                .edits
                .iter()
                .map(|(name, v)| format!("{name} {}", digits(*v, 4)))
                .collect();
            chip_line(
                ui,
                t,
                (Icon::Check, t.ok, "Pronto"),
                &format!("Nuovo valore: {}", values.join(" · ")),
            );
            text(ui, t, &r.formula, false);
            if let Some(advice) = &r.advice {
                chip_line(ui, t, (Icon::Alert, t.warn, ADVICE), advice);
            }
            None
        }
    }
}

impl Batteria {
    /// «Taratura della tensione» (prova 4.2).
    pub(super) fn volt_tare(&mut self, ui: &mut Ui, cx: &PageCx, inp: &Inputs, out: &mut Out) {
        let t = cx.tokens;
        let now = inp.now;
        let fresh = inp.battery().is_some();
        let mean = self.volt.mean(now);
        widgets::titled_panel(
            ui,
            t,
            "Taratura della tensione",
            "prova 4.2 · BATT_VOLT_MULT",
            |_| {},
            |ui| {
                widgets::panel_body(ui, 16, |ui| {
                    ui.spacing_mut().item_spacing.y = 10.0;
                    text(
                        ui,
                        t,
                        "Misura col multimetro sui pad della batteria e scrivi il valore. \
                         Tieni lo stesso carico mentre prendi la media e leggi il multimetro.",
                        false,
                    );
                    mean_now(ui, t, &mean, "V", 3);
                    point_buttons(
                        ui,
                        t,
                        "volt-prendi",
                        fresh && mean.is_ok(),
                        &mut self.volt_point,
                        &mean,
                    );
                    taken_line(ui, t, self.volt_point.taken.as_ref(), "V", 3);
                    rule(ui, t);
                    meter_field(
                        ui,
                        t,
                        "batt-volt-meter",
                        "Valore del multimetro",
                        &mut self.volt_point,
                        "V",
                        VOLT_RANGE,
                    );
                    let calc = volt_calc(
                        fresh,
                        inp.param("BATT_VOLT_MULT"),
                        self.volt_point.taken.as_ref(),
                        &self.volt_point.meter,
                    );
                    let block = result_block(ui, t, &calc);
                    let guard = guard(ui, t, "volt-proponi");
                    let go =
                        action_button(ui, t, PROPOSE, Some(Icon::Params), true, block.as_deref());
                    if guard.take(ui.ctx(), go) {
                        out.propose = calc.ready().map(edits);
                    }
                });
            },
        );
    }

    /// «Taratura della corrente» (prova 4.3).
    pub(super) fn amp_tare(&mut self, ui: &mut Ui, cx: &PageCx, inp: &Inputs, out: &mut Out) {
        let t = cx.tokens;
        let now: Instant = inp.now;
        let fresh = inp.current().is_some();
        let mean = self.amp.mean(now);
        widgets::titled_panel(
            ui,
            t,
            "Taratura della corrente",
            "prova 4.3 · BATT_AMP_PERVLT e BATT_AMP_OFFSET",
            |_| {},
            |ui| {
                widgets::panel_body(ui, 16, |ui| {
                    ui.spacing_mut().item_spacing.y = 10.0;
                    text(
                        ui,
                        t,
                        "Alimenta da P3/P5 (BATT IN) e metti il multimetro in serie. Serve un \
                         carico vero sul ramo che il sensore vede: con la sola FC la scheda \
                         legge circa 0,04 A (rapporto del 01/12), e una lettura così piccola \
                         viene rifiutata come nulla, ed è giusto, perché non basta per tarare.",
                        false,
                    );
                    mean_now(ui, t, &mean, "A", 3);
                    for (n, point, id, key) in [
                        (1, &mut self.amp_first, "batt-amp-meter-1", "amp-prendi-1"),
                        (2, &mut self.amp_second, "batt-amp-meter-2", "amp-prendi-2"),
                    ] {
                        rule(ui, t);
                        text(
                            ui,
                            t,
                            &if n == 1 {
                                "Punto 1".to_string()
                            } else {
                                "Punto 2 (facoltativo: con due punti cambia anche BATT_AMP_OFFSET)"
                                    .to_string()
                            },
                            true,
                        );
                        point_buttons(ui, t, key, fresh && mean.is_ok(), point, &mean);
                        taken_line(ui, t, point.taken.as_ref(), "A", 3);
                        meter_field(
                            ui,
                            t,
                            id,
                            &format!("Valore del multimetro, punto {n}"),
                            point,
                            "A",
                            AMP_RANGE,
                        );
                    }
                    rule(ui, t);
                    let calc = amp_calc(
                        fresh,
                        inp.param("BATT_AMP_PERVLT"),
                        inp.param("BATT_AMP_OFFSET"),
                        &self.amp_first,
                        &self.amp_second,
                    );
                    let block = result_block(ui, t, &calc);
                    let guard = guard(ui, t, "amp-proponi");
                    let go =
                        action_button(ui, t, PROPOSE, Some(Icon::Params), true, block.as_deref());
                    if guard.take(ui.ctx(), go) {
                        out.propose = calc.ready().map(edits);
                    }
                });
            },
        );
    }
}

/// Le modifiche di un calcolo pronto, come le vuole il piano.
fn edits(r: &super::tare::Ready) -> Vec<(String, f32)> {
    r.edits.iter().map(|(n, v)| (n.to_string(), *v)).collect()
}
