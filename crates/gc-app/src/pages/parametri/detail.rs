//! Il pannello del parametro scelto: descrizione dei metadati, scala con il valore
//! della scheda e il consigliato del profilo, perché e da dove viene il consigliato.

use eframe::egui::{
    pos2, vec2, Align, Button, Color32, CornerRadius, FontId, Label, Layout, Painter, Rect,
    RichText, Sense, Stroke, Ui,
};
use gc_core::params::meta::{MetaDb, ParamMeta};
use gc_core::text::it_num;

use super::controls::sci_num;
use super::edits::{is_integer, protected, FORMAT_LOCK};
use super::fit;
use super::table::{choice_text, off_list, off_list_note, Level, RowView};
use crate::fmt::MISSING;
use crate::theme::{Face, Tokens};
use crate::widgets::{self, Icon};

/// Larghezza della colonna delle chiavi nell'elenco sotto la scala.
const KEY_W: f32 = 110.0;
/// Lo stacco tra la chiave e il valore.
const KEY_GAP: f32 = 12.0;
/// La scala: etichetta sopra, fascia dei segni con il binario, etichette sotto.
const LABEL_H: f32 = 16.0;
const MARKS_H: f32 = 26.0;
const TRACK_H: f32 = 6.0;
const SCALE_GAP: f32 = 4.0;

/// Quello che l'utente chiede dal pannello.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DetailAction {
    UseRecommended,
    Keep,
}

/// Gli estremi della scala: l'intervallo dei metadati o, senza, da zero; in tutti e
/// due i casi allargati ai valori da mostrare, così ogni segno sta al suo posto.
pub fn scale_bounds(range: Option<(f64, f64)>, values: &[f64]) -> (f64, f64) {
    let start = range.unwrap_or((0.0, 0.0));
    let (low, high) = values
        .iter()
        .fold(start, |(low, high), v| (low.min(*v), high.max(*v)));
    if high > low {
        (low, high)
    } else {
        (low, low + 1.0)
    }
}

/// I segni di un parametro che non si modifica da qui: icona e frase che comincia
/// con la parola, una per il parametro protetto (`FORMAT_VERSION`), una per sola
/// lettura e una per volatile.
pub fn lock_lines(name: &str, meta: Option<&ParamMeta>) -> Vec<String> {
    let mut lines = Vec::new();
    if protected(name) {
        lines.push(format!("{FORMAT_LOCK}."));
    }
    if meta.is_some_and(|m| m.read_only) {
        lines.push(
            "Sola lettura: la scheda lo imposta da sé. Qui non si modifica e un file non lo \
             propone."
                .to_string(),
        );
    }
    if meta.is_some_and(|m| m.volatile) {
        lines.push(
            "Volatile: la scheda lo ricalcola o lo azzera a ogni avvio, un valore scritto si \
             perderebbe. Qui non si modifica e un file non lo propone."
                .to_string(),
        );
    }
    lines
}

/// I bit accesi di `v` per un parametro con la maschera nei metadati, uno per riga:
/// "bit N · nome", o "bit N senza nome nei metadati"; "Nessun bit acceso"; "valore non
/// scomponibile" se `v` non è un intero da 0 in su. `None` senza maschera.
pub fn bit_lines(meta: Option<&ParamMeta>, v: f32) -> Option<String> {
    let meta = meta.filter(|m| !m.bitmask.is_empty())?;
    Some(match meta.set_bits(v) {
        None => "Valore non scomponibile in bit".to_string(),
        Some(bits) if bits.is_empty() => "Nessun bit acceso".to_string(),
        Some(bits) => bits
            .iter()
            .map(|b| match b.name {
                Some(name) => format!("bit {} · {name}", b.bit),
                None => format!("bit {} senza nome nei metadati", b.bit),
            })
            .collect::<Vec<_>>()
            .join("\n"),
    })
}

/// L'avviso di una maschera oltre 2^24: l'f32 che porta il valore può aver perso i
/// bit più bassi, che quindi non sono sicuri (`ParamMeta::bitmask_exact`).
pub fn bits_uncertain(meta: Option<&ParamMeta>, v: f32) -> Option<String> {
    let meta = meta.filter(|m| !m.bitmask.is_empty())?;
    (meta.set_bits(v).is_some() && !ParamMeta::bitmask_exact(v)).then(|| {
        "Valore da 16 777 216 in su: il numero a 32 bit della scheda può aver perso i bit \
         più bassi, che qui non sono sicuri"
            .to_string()
    })
}

/// Un valore con la sua unità; con una lista di valori, numero ed etichetta, o il
/// numero con la nota se non è nella lista. Un numero più largo del posto dei valori
/// (accanto alla chiave) va in forma esponenziale, esatta e intera, come nella
/// tabella (`controls::sci_num`).
fn value_with_unit(ui: &Ui, v: f32, row: &RowView) -> String {
    if off_list(row.meta, v) {
        return off_list_note(v);
    }
    let listed = row.meta.is_some_and(|m| !m.values.is_empty());
    let text = if listed {
        choice_text(v, row.meta)
    } else {
        let room = ui.available_width() - KEY_W - KEY_GAP;
        number(ui.painter(), v, Face::Body.font(13.0), room)
    };
    match row.meta.and_then(|m| m.units.as_deref()) {
        Some(unit) if !listed => format!("{text} {unit}"),
        _ => text,
    }
}

/// Il numero `v` intero nel carattere `font`: la forma solita se ci sta in `room`,
/// altrimenti quella esponenziale.
fn number(painter: &Painter, v: f32, font: FontId, room: f32) -> String {
    let plain = it_num(v);
    if fit::whole(painter, &plain, font, Color32::PLACEHOLDER)
        .size()
        .x
        <= room
    {
        plain
    } else {
        sci_num(v)
    }
}

/// Il pannello quando nessuna riga è scelta, o il parametro scelto non c'è sulla scheda.
pub fn empty(ui: &mut Ui, t: &Tokens, missing: Option<&str>) {
    let (title, text) = match missing {
        Some(name) => (
            name.to_string(),
            "Questo parametro non è nell'elenco della scheda collegata.".to_string(),
        ),
        None => (
            "Nessun parametro scelto".to_string(),
            "Scegli una riga della tabella: qui compaiono la descrizione, il valore \
             consigliato dal profilo e la scala."
                .to_string(),
        ),
    };
    widgets::titled_panel(
        ui,
        t,
        &title,
        "",
        |_| {},
        |ui| {
            widgets::panel_body(ui, 16, |ui| {
                ui.add(
                    Label::new(RichText::new(text).font(Face::Body.font(13.0)).color(t.tx2)).wrap(),
                );
            });
        },
    );
}

/// Il dettaglio del parametro: in cima l'essenziale (`top`: nome, stato, valore
/// della scheda, modifica e i loro avvisi), poi il resto (descrizione, scala,
/// consigliato, intervallo, tipo, bit, pulsanti).
pub fn detail(ui: &mut Ui, t: &Tokens, row: &RowView) -> Option<DetailAction> {
    widgets::panel(ui, t, |ui| {
        header(ui, t, row);
        widgets::panel_body(ui, 0, |ui| essentials(ui, t, row));
        let mut action = None;
        widgets::panel_body(ui, 16, |ui| action = rest(ui, t, row));
        action
    })
}

/// Solo l'inizio del dettaglio, uguale a quello di `detail`: serve a misurare
/// quanto deve restare in vista sotto la tabella.
pub fn top(ui: &mut Ui, t: &Tokens, row: &RowView) {
    widgets::panel(ui, t, |ui| {
        header(ui, t, row);
        widgets::panel_body(ui, 0, |ui| essentials(ui, t, row));
    });
}

/// L'intestazione: il nome del parametro e la pastiglia del suo stato.
fn header(ui: &mut Ui, t: &Tokens, row: &RowView) {
    widgets::panel_header(ui, t, &row.p.name, "", |ui| {
        if let Some(mark) = row.mark() {
            let look = mark.look(t);
            widgets::chip(ui, look.color, look.icon, look.word);
        }
    });
}

/// L'essenziale, subito sotto l'intestazione: il nome per esteso, sola lettura e
/// volatile, il valore della scheda e la modifica, gli avvisi (bit incerti,
/// intervallo) e il motivo della riga.
fn essentials(ui: &mut Ui, t: &Tokens, row: &RowView) {
    ui.spacing_mut().item_spacing.y = 6.0;
    let display = row
        .meta
        .map(|m| m.display_name.as_str())
        .filter(|s| !s.is_empty())
        .unwrap_or(MISSING);
    ui.add(
        Label::new(
            RichText::new(display)
                .font(Face::Semibold.font(14.0))
                .color(t.tx),
        )
        .wrap(),
    );
    for line in lock_lines(&row.p.name, row.meta) {
        icon_line(ui, Icon::Lock, &line, t.tx2);
    }
    key_value(
        ui,
        t,
        "Sulla scheda",
        &value_with_unit(ui, row.p.value, row),
        t.tx,
    );
    if let Some(edit) = row.edit {
        key_value(ui, t, "Modifica", &value_with_unit(ui, edit, row), t.acc);
    }
    let uncertain = bits_uncertain(row.meta, row.p.value)
        .or_else(|| row.edit.and_then(|e| bits_uncertain(row.meta, e)));
    if let Some(text) = uncertain {
        icon_line(ui, Icon::Alert, &text, t.warn);
    }
    if let Some(warning) = row.warning() {
        icon_line(ui, Icon::Alert, &warning, t.warn);
    }
    // Il motivo della riga: un errore in rosso con la croce, un valore incerto in
    // ambra con il triangolo, un'informazione in testo 2, come sotto la riga della
    // tabella. La nota "non in elenco" è già sui valori qui sopra.
    if let Some((text, level)) = row.reason() {
        let (icon, color) = match level {
            Level::Bad => (Icon::Cross, t.bad),
            Level::Warn => (Icon::Alert, t.warn),
            Level::Info => (Icon::Dash, t.tx2),
        };
        icon_line(ui, icon, text, color);
    }
}

/// La descrizione dei metadati, cercata per il nome esatto che la scheda
/// manda. Un parametro che il file dei metadati non conosce (per esempio
/// uno rinominato o aggiunto sul firmware della scheda dopo il file) non
/// prende mai la descrizione di un altro nome: lo dice. Se il nome c'è ma la
/// descrizione è vuota, lo dice con un altro testo.
fn description(meta: Option<&ParamMeta>) -> &str {
    match meta {
        None => NOT_IN_METADATA,
        Some(m) if m.description.is_empty() => EMPTY_IN_METADATA,
        Some(m) => &m.description,
    }
}

/// Il testo di un parametro che il file dei metadati non ha.
const NOT_IN_METADATA: &str = "Nessuna descrizione in questa versione dei metadati";

/// Il testo di un parametro che i metadati hanno, con la descrizione vuota.
const EMPTY_IN_METADATA: &str = "I metadati non hanno una descrizione per questo parametro";

/// La riga «Riavvio» del dettaglio: la stessa regola che mette il nome in
/// `reboot_due` del collegamento (`MetaDb::needs_reboot`).
fn reboot_note(name: &str) -> Option<&'static str> {
    MetaDb::embedded()
        .needs_reboot(name)
        .then_some("serve dopo la scrittura")
}

/// Il resto del dettaglio, sotto l'essenziale.
fn rest(ui: &mut Ui, t: &Tokens, row: &RowView) -> Option<DetailAction> {
    ui.spacing_mut().item_spacing.y = 6.0;
    ui.add_space(6.0);
    ui.add(
        Label::new(
            RichText::new(description(row.meta))
                .font(Face::Body.font(13.0))
                .color(t.tx2),
        )
        .wrap(),
    );
    let listed = row.meta.is_some_and(|m| !m.values.is_empty());
    let range = row.meta.and_then(|m| m.range);
    let unit = row.meta.and_then(|m| m.units.as_deref()).unwrap_or("");
    // Gli estremi interi, ognuno nella forma esponenziale se non ci sta nel posto dei
    // valori.
    let room = ui.available_width() - KEY_W - KEY_GAP;
    let font = Face::Body.font(13.0);
    let painter = ui.painter().clone();
    let span = |(low, high): (f64, f64)| {
        let low = number(&painter, low as f32, font.clone(), room);
        let high = number(&painter, high as f32, font.clone(), room);
        format!("{low} – {high} {unit}").trim_end().to_string()
    };
    let unit_text = if unit.is_empty() { MISSING } else { unit };
    let mut keys: Vec<(&str, String, Color32)> = vec![("Unità", unit_text.to_string(), t.tx)];
    match row.rec {
        Some(rec) => {
            keys.push(("Consigliato", value_with_unit(ui, rec.value, row), t.tgt));
            keys.push(("Perché", rec.why.clone(), t.tx));
            keys.push((
                "Da dove",
                format!("Profilo della scheda · {}", rec.source),
                t.tx,
            ));
        }
        None => keys.push(("Consigliato", MISSING.to_string(), t.tx)),
    }
    // La scala solo per un numero con un consigliato del profilo.
    match row.rec.filter(|_| !listed) {
        Some(rec) => {
            let mut values = vec![f64::from(row.p.value), f64::from(rec.value)];
            values.extend(row.edit.map(f64::from));
            let bounds = scale_bounds(range, &values);
            ui.add_space(8.0);
            scale(ui, t, bounds, row, rec.value);
            let source = if range.is_some() {
                "intervallo dei metadati"
            } else {
                "da zero ai valori mostrati: i metadati non danno un intervallo"
            };
            keys.push(("Scala", format!("{} · {source}", span(bounds)), t.tx));
        }
        None => keys.push(("Intervallo", range.map_or(MISSING.to_string(), span), t.tx)),
    }
    let kind = if is_integer(row.p.kind) {
        "intero: solo numeri interi"
    } else {
        "decimale"
    };
    keys.push(("Tipo", kind.to_string(), t.tx));
    if let Some(note) = reboot_note(&row.p.name) {
        keys.push(("Riavvio", note.to_string(), t.tx));
    }
    // La maschera scomposta, solo da leggere: si modifica il numero.
    if let Some(bits) = bit_lines(row.meta, row.p.value) {
        keys.push(("Bit accesi", bits, t.tx));
    }
    if let Some(edit) = row.edit {
        if let Some(bits) = bit_lines(row.meta, edit) {
            keys.push(("Con la modifica", bits, t.acc));
        }
    }
    ui.add_space(4.0);
    for (key, value, color) in keys {
        key_value(ui, t, key, &value, color);
    }
    ui.add_space(8.0);
    buttons(ui, t, row)
}

/// Una riga con l'icona davanti e il testo che va a capo.
fn icon_line(ui: &mut Ui, icon: Icon, text: &str, color: Color32) {
    ui.horizontal_top(|ui| {
        ui.spacing_mut().item_spacing.x = 6.0;
        widgets::icon(ui, icon, 14.0, color);
        ui.add(Label::new(RichText::new(text).font(Face::Body.font(13.0)).color(color)).wrap());
    });
}

fn key_value(ui: &mut Ui, t: &Tokens, key: &str, value: &str, color: Color32) {
    ui.horizontal_top(|ui| {
        ui.spacing_mut().item_spacing.x = KEY_GAP;
        ui.allocate_ui_with_layout(vec2(KEY_W, 0.0), Layout::top_down(Align::Min), |ui| {
            ui.set_width(KEY_W);
            ui.add(Label::new(RichText::new(key).font(Face::Body.font(13.0)).color(t.tx2)).wrap());
        });
        ui.add(
            Label::new(
                RichText::new(value)
                    .font(Face::Body.font(13.0))
                    .color(color),
            )
            .wrap(),
        );
    });
}

/// La scala: binario in filetto, il consigliato in magenta sopra, sotto il valore
/// della scheda e, se c'è, la modifica in `*-set`. Ogni etichetta ha la sua riga,
/// così due valori vicini non si sovrappongono.
fn scale(ui: &mut Ui, t: &Tokens, (low, high): (f64, f64), row: &RowView, rec: f32) {
    let lines = if row.edit.is_some() { 2.0 } else { 1.0 };
    let height = LABEL_H + SCALE_GAP + MARKS_H + SCALE_GAP + lines * (LABEL_H + 2.0);
    let (rect, _) = ui.allocate_exact_size(vec2(ui.available_width(), height), Sense::hover());
    let painter = ui.painter_at(rect);
    let marks_top = rect.top() + LABEL_H + SCALE_GAP;
    let track = Rect::from_min_size(
        pos2(rect.left(), marks_top + (MARKS_H - TRACK_H) / 2.0),
        vec2(rect.width(), TRACK_H),
    );
    painter.rect_filled(track, CornerRadius::same(3), t.line);
    let x_of = |v: f32| {
        let share = ((f64::from(v) - low) / (high - low)).clamp(0.0, 1.0) as f32;
        rect.left() + 1.0 + share * (rect.width() - 2.0)
    };
    let below = marks_top + MARKS_H + SCALE_GAP;
    let mut marks = vec![
        (rec, t.tgt, ("consigliato", rect.top())),
        (row.p.value, t.tx, ("sulla scheda", below)),
    ];
    if let Some(edit) = row.edit {
        marks.push((edit, t.acc, ("modifica", below + LABEL_H + 2.0)));
    }
    for (v, color, (word, label_top)) in marks {
        let x = x_of(v);
        painter.rect_filled(
            Rect::from_center_size(pos2(x, marks_top + MARKS_H / 2.0), vec2(2.0, MARKS_H)),
            CornerRadius::ZERO,
            color,
        );
        // L'etichetta non esce dal binario: il numero in forma esponenziale se la
        // forma solita non ci sta.
        let font = Face::Num.font(11.0);
        let plain = format!("{word} {}", it_num(v));
        let mut galley = fit::whole(&painter, &plain, font.clone(), color);
        if galley.size().x > rect.width() {
            galley = fit::whole(&painter, &format!("{word} {}", sci_num(v)), font, color);
        }
        let left = (x - galley.size().x / 2.0).clamp(
            rect.left(),
            (rect.right() - galley.size().x).max(rect.left()),
        );
        painter.galley(pos2(left, label_top), galley, color);
    }
}

fn buttons(ui: &mut Ui, t: &Tokens, row: &RowView) -> Option<DetailAction> {
    let mut action = None;
    ui.horizontal_wrapped(|ui| {
        ui.spacing_mut().item_spacing = vec2(8.0, 8.0);
        if let Some(rec) = row.rec {
            let already = row.draft.is_none()
                && gc_core::params::same_value(rec.value, row.value(), row.p.kind);
            let label = RichText::new("Usa il consigliato")
                .font(Face::Semibold.font(13.0))
                .color(t.acc_ink);
            let button = Button::new(label)
                .fill(t.acc)
                .stroke(Stroke::NONE)
                .min_size(vec2(0.0, 32.0));
            let response = ui.add_enabled(!row.writing && !already && !row.locked(), button);
            // Il motivo si dice solo a pulsante spento.
            let response = if response.enabled() {
                response
            } else {
                widgets::tip(
                    response,
                    if protected(&row.p.name) {
                        FORMAT_LOCK
                    } else if row.locked() {
                        "Di sola lettura o volatile: non si modifica da qui"
                    } else if row.writing {
                        "Scrittura in corso"
                    } else {
                        "Il valore è già quello consigliato"
                    },
                )
            };
            if response.clicked() {
                action = Some(DetailAction::UseRecommended);
            }
        }
        let changed = row.edit.is_some() || row.draft.is_some();
        let response = ui.add_enabled(
            changed && !row.writing,
            Button::new("Lascia com'è").min_size(vec2(0.0, 32.0)),
        );
        let on = response.enabled();
        let response = widgets::tip(
            response,
            if !on && row.writing {
                "Scrittura in corso"
            } else if !on {
                "Nessuna modifica su questo parametro"
            } else {
                "Toglie la modifica: resta il valore della scheda"
            },
        );
        if response.clicked() {
            action = Some(DetailAction::Keep);
        }
    });
    action
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_scale_uses_the_metadata_range_and_widens_to_the_values() {
        assert_eq!(scale_bounds(Some((6.0, 53.0)), &[0.0, 12.6]), (0.0, 53.0));
        assert_eq!(scale_bounds(Some((6.0, 53.0)), &[12.6, 9.9]), (6.0, 53.0));
    }

    /// La descrizione viene solo dal nome esatto: un nome che i metadati non
    /// hanno (un nome tolto da master, come `GND_EFFECT_COMP`, o uno inventato)
    /// dice che non c'è, e non prende quella di un nome vicino.
    #[test]
    fn a_parameter_unknown_to_the_metadata_says_it_has_no_description() {
        let meta = MetaDb::embedded();
        assert_eq!(description(None), NOT_IN_METADATA);
        for name in ["GND_EFFECT_COMP", "COMPASS_CUS_ROLL", "ZZ_NON_ESISTE"] {
            assert!(meta.get(name).is_none(), "{name}");
            assert_eq!(description(meta.get(name)), NOT_IN_METADATA, "{name}");
        }
        let gneff = description(meta.get("GNDEFF_ALT"));
        assert_ne!(gneff, NOT_IN_METADATA);
        assert_ne!(gneff, EMPTY_IN_METADATA);
        // Il nome c'è, la descrizione no: non si dice che il nome manca.
        let empty = ParamMeta::default();
        assert_eq!(description(Some(&empty)), EMPTY_IN_METADATA);
    }

    /// Il dettaglio dice «Riavvio» per il flag dei metadati e per i nomi
    /// dell'elenco senza flag (`AHRS_ORIENTATION`), come il collegamento.
    #[test]
    fn the_detail_says_reboot_for_flagged_and_listed_parameters() {
        assert!(reboot_note("FRAME_CLASS").is_some());
        assert!(reboot_note("AHRS_ORIENTATION").is_some());
        assert!(reboot_note("BATT_LOW_VOLT").is_none());
        assert!(reboot_note("ZZ_NON_ESISTE").is_none());
    }

    #[test]
    fn read_only_and_volatile_parameters_have_their_marks() {
        let meta = MetaDb::embedded();
        let lines = |name: &str| lock_lines(name, meta.get(name));
        for name in ["STAT_BOOTCNT", "BARO1_DEVID"] {
            let marks = lines(name);
            assert_eq!(marks.len(), 1, "{name}");
            assert!(marks[0].starts_with("Sola lettura:"), "{name}");
        }
        let both = lines("BARO1_GND_PRESS");
        assert_eq!(both.len(), 2);
        assert!(both[1].starts_with("Volatile:"));
        assert!(lines("BATT_CAPACITY").is_empty());
        assert!(lock_lines("X", None).is_empty());
        // FORMAT_VERSION ha la sua frase, anche senza metadati che lo blocchino.
        let format = lines("FORMAT_VERSION");
        assert_eq!(
            format,
            [
                "FORMAT_VERSION non si scrive da qui: un valore diverso da quello del \
              firmware fa cancellare tutti i parametri al riavvio."
            ]
        );
        assert_eq!(lock_lines("FORMAT_VERSION", None), format);
    }

    #[test]
    fn a_bitmask_is_listed_bit_by_bit_from_the_metadata() {
        let meta = MetaDb::embedded().get("LOG_BITMASK");
        // 180222: bit da 1 a 13, 15 e 17, il valore della scheda.
        let text = bit_lines(meta, 180_222.0).unwrap();
        let lines: Vec<&str> = text.lines().collect();
        assert_eq!(lines.len(), 15, "{text}");
        assert!(lines[0].starts_with("bit 1 · "), "{text}");
        assert!(lines[14].starts_with("bit 17 · "), "{text}");
        // Un bit che i metadati non nominano si dice.
        assert_eq!(
            bit_lines(meta, 16_384.0).as_deref(),
            Some("bit 14 senza nome nei metadati")
        );
        assert_eq!(bit_lines(meta, 0.0).as_deref(), Some("Nessun bit acceso"));
        for v in [1.5, -1.0, f32::NAN] {
            assert_eq!(
                bit_lines(meta, v).as_deref(),
                Some("Valore non scomponibile in bit"),
                "{v}"
            );
        }
        // Senza maschera nei metadati nessuna scomposizione.
        assert_eq!(
            bit_lines(MetaDb::embedded().get("BATT_CAPACITY"), 3.0),
            None
        );
        assert_eq!(bit_lines(None, 3.0), None);
    }

    #[test]
    fn a_bitmask_from_two_to_the_24_on_is_uncertain_in_the_low_bits() {
        let meta = MetaDb::embedded().get("LOG_BITMASK");
        assert_eq!(bits_uncertain(meta, 16_777_215.0), None);
        assert!(bits_uncertain(meta, 16_777_216.0).is_some());
        assert!(bits_uncertain(meta, 180_222.0).is_none());
        // Non scomponibile o senza maschera: niente da dire sui bit.
        assert_eq!(bits_uncertain(meta, -1.0), None);
        assert_eq!(
            bits_uncertain(MetaDb::embedded().get("BATT_CAPACITY"), 3e7),
            None
        );
    }

    #[test]
    fn without_a_range_the_scale_goes_from_zero_to_the_farthest_value() {
        assert_eq!(scale_bounds(None, &[0.0, 10.2]), (0.0, 10.2));
        assert_eq!(scale_bounds(None, &[3300.0, 5000.0]), (0.0, 5000.0));
        assert_eq!(scale_bounds(None, &[-2.0, 1.0]), (-2.0, 1.0));
        // Tutti i valori a zero: una scala di un'unità, i segni a sinistra.
        assert_eq!(scale_bounds(None, &[0.0, 0.0]), (0.0, 1.0));
    }
}
