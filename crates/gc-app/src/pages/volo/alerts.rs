//! La fascia degli avvisi della schermata di volo e il valore «EKF» della riga di stato
//! (piano del volo, task 16; spec §3.3, §7). Quali avvisi valgono e in che ordine lo
//! dice il core (`flight::alerts`): qui solo i testi, le icone, i toni e il disegno.
//! Nessuna regola si rifà qui, e ogni numero passa da `fmt.rs` («—» per il dato che
//! manca, mai «NaN» o «inf»).
//!
//! La fascia sta in fondo alla pagina, a tutta larghezza, con una misura fissa per
//! l'altezza della pagina (`strip_lines`: due righe di testo, fino a sei nelle pagine alte)
//! che c'è sempre, con o senza messaggi: quando compare o sparisce un messaggio del
//! veicolo, il resto della pagina non si muove. Con
//! nessun messaggio lo dice a parole (`NO_MESSAGES`). Più messaggi stanno in ordine di
//! gravità (Emergenza, Failsafe, i testi della scheda per gravità fra gli altri rossi,
//! ambra, il grigio di «Nessun collegamento», la nota) e, a parità, nell'ordine del core;
//! ognuno col suo testo intero, che va a capo dentro la fascia. Quelli che non entrano si
//! contano a destra con la gravità peggiore fra loro e i nomi raggruppati; prima si
//! accorcia il contatore, poi si taglia il testo del più grave con «…», tenendo l'ora e la
//! parola della gravità: un messaggio non si sostituisce mai con una frase generica. Il
//! tooltip della fascia ha tutti i messaggi interi. La gravità si legge dall'icona
//! (croce, triangolo, trattino) e dalle parole, mai dal solo colore.
//!
//! Questa fascia dice gli avvisi del veicolo; quella del joypad (il guscio) dice il
//! joypad e porta i pulsanti d'emergenza: qui nessun pulsante, nessun comando. La fascia
//! del joypad non è fissa: quando compare o cresce accorcia l'area della pagina, e la
//! cornice si ridispone (è l'unica cosa che ancora la sposta, `app::band_bounds`).

use eframe::egui::{pos2, vec2, Color32, CornerRadius, Galley, Rect, Stroke, StrokeKind, Ui};
use gc_core::flight::alerts::Alert;
use gc_core::flight::layout::GAUGE_GAP;
use gc_core::flight::telemetry::Variance;
use gc_core::flight::view::{EkfVerdict, LinkPhase};
use std::sync::Arc;

use crate::chrome::fix_name;
use crate::fmt::{clock, num, MISSING};
use crate::theme::{Face, Tokens};
use crate::widgets::{self, severity_word, Icon};

/// I margini dentro una riga, l'icona e lo spazio dopo di lei (come `widgets::notice`).
const PAD_X: f32 = 12.0;
const ICON: f32 = 14.0;
const ICON_GAP: f32 = 8.0;
/// La dimensione del testo delle righe.
const TEXT_SIZE: f32 = 13.0;
/// Il nome di una varianza dell'EKF (spec §7).
pub fn variance_name(v: Variance) -> &'static str {
    match v {
        Variance::Velocity => "velocità",
        Variance::PosHoriz => "posizione orizzontale",
        Variance::PosVert => "posizione verticale",
        Variance::Compass => "bussola",
    }
}

/// Il testo intero di un avviso (spec §7), con i numeri di `fmt.rs`.
pub fn alert_text(a: &Alert) -> String {
    let n = |v: f32, d: usize| num(Some(f64::from(v)), d);
    match a {
        Alert::NoLink => "Nessun collegamento. Si apre dal binario: lascia la schermata di \
                          volo con una delle icone a sinistra."
            .to_string(),
        Alert::LinkLost { secs: Some(s) } => format!(
            "Collegamento perso da {s} s: nessun dato dal drone. I valori scaduti sono \
             segnati con {MISSING}."
        ),
        Alert::LinkLost { secs: None } => format!(
            "Collegamento perso: nessun dato dal drone. I valori scaduti sono segnati con \
             {MISSING}."
        ),
        Alert::LinkFailed => "Collegamento non riuscito: nessun dato dal drone.".to_string(),
        Alert::Emergency => "La scheda dichiara emergenza (MAV_STATE_EMERGENCY).".to_string(),
        Alert::Failsafe => "Failsafe attivo: la scheda dichiara lo stato CRITICAL. Il motivo \
                            è nei messaggi della scheda."
            .to_string(),
        Alert::AttitudeStale { age } => format!(
            "Assetto non aggiornato da {} s.",
            num(Some(age.as_secs_f64()), 1)
        ),
        Alert::AttitudeMissing => "Assetto non disponibile.".to_string(),
        Alert::RcUnhealthy => "Ricevitore RC non sano (SYS_STATUS).".to_string(),
        Alert::EkfFault { which } => format!(
            "Guasto del filtro EKF: varianza {} non valida.",
            variance_name(*which)
        ),
        Alert::EkfOver {
            which,
            value,
            threshold,
        } => format!(
            "EKF oltre la soglia: varianza {} {} (FS_EKF_THRESH {}).",
            variance_name(*which),
            n(*value, 2),
            n(*threshold, 2)
        ),
        Alert::BatteryCritical { volt, threshold } => format!(
            "Batteria sotto la soglia critica: {} V (BATT_CRT_VOLT {} V).",
            n(*volt, 2),
            n(*threshold, 1)
        ),
        Alert::BatteryUnhealthy => "Batteria non sana (SYS_STATUS).".to_string(),
        Alert::BoardText { at, severity, text } => {
            format!("{} {}: {text}", clock(*at), severity_word(*severity))
        }
        Alert::BatteryLow { volt, threshold } => format!(
            "Batteria sotto la soglia bassa: {} V (BATT_LOW_VOLT {} V).",
            n(*volt, 2),
            n(*threshold, 1)
        ),
        Alert::BatteryThresholdsUnread { volt: Some(v) } => format!(
            "Soglie della batteria non ancora lette: tensione {} V non giudicata.",
            n(*v, 2)
        ),
        Alert::BatteryThresholdsUnread { volt: None } => {
            "Soglie della batteria non ancora lette: tensione non nota.".to_string()
        }
        Alert::BatteryUnknown { low, critical } => {
            let which = match (low, critical) {
                (true, true) => "soglie bassa e critica non controllate",
                (true, false) => "soglia bassa non controllata",
                (false, _) => "soglia critica non controllata",
            };
            format!("Tensione della batteria non nota: {which}.")
        }
        Alert::EkfMissing => "Stato dell'EKF non ricevuto: posizione, velocità e quota non \
                              mostrate."
            .to_string(),
        Alert::GpsGlitch => "L'EKF segnala dati GPS difettosi.".to_string(),
        Alert::NoFix { fix: Some(f) } => format!("GPS senza fix 3D: {}.", fix_name(*f)),
        Alert::NoFix { fix: None } => "Stato del GPS non ricevuto.".to_string(),
    }
}

/// Il nome breve di un avviso, per il contatore dei messaggi che non entrano nella fascia
/// (spec §7).
pub fn alert_short(a: &Alert) -> &'static str {
    match a {
        Alert::NoLink => "Nessun collegamento",
        Alert::LinkLost { .. } => "Collegamento perso",
        Alert::LinkFailed => "Collegamento non riuscito",
        Alert::Emergency => "Emergenza",
        Alert::Failsafe => "Failsafe",
        Alert::AttitudeStale { .. } | Alert::AttitudeMissing => "Assetto fermo",
        Alert::RcUnhealthy => "RC non sano",
        Alert::EkfFault { .. } | Alert::EkfOver { .. } => "EKF",
        Alert::BatteryCritical { .. } => "Batteria critica",
        Alert::BatteryUnhealthy => "Batteria non sana",
        Alert::BoardText { .. } => "Messaggi",
        Alert::BatteryLow { .. } => "Batteria bassa",
        Alert::BatteryThresholdsUnread { .. } => "Soglie batteria",
        Alert::BatteryUnknown { .. } => "Batteria",
        Alert::EkfMissing => "EKF non ricevuto",
        Alert::GpsGlitch => "GPS difettoso",
        Alert::NoFix { .. } => "GPS",
    }
}

/// Il tono e l'icona di un avviso (spec §7): grigio con il trattino per «Nessun
/// collegamento», rosso con la croce, ambra con il triangolo.
pub fn alert_look(t: &Tokens, a: &Alert) -> (Color32, Icon) {
    if *a == Alert::NoLink {
        (t.off, Icon::Dash)
    } else if a.is_bad() {
        (t.bad, Icon::Cross)
    } else {
        (t.warn, Icon::Alert)
    }
}

/// Il valore «EKF» della riga di stato (spec §2.6, §3.3): colore, icona e parola, mai il
/// colore da solo. Da non collegati è sempre «EKF —».
pub fn ekf_value(t: &Tokens, link: &LinkPhase, v: &EkfVerdict) -> (Color32, Icon, String) {
    let n = |v: f32| num(Some(f64::from(v)), 2);
    if *link != LinkPhase::Connected {
        return (t.off, Icon::Dash, format!("EKF {MISSING}"));
    }
    match v {
        EkfVerdict::Missing => (t.off, Icon::Dash, format!("EKF {MISSING}")),
        EkfVerdict::Ok => (t.ok, Icon::Check, "EKF ok".to_string()),
        EkfVerdict::NoVerdict { worst } => (
            t.warn,
            Icon::Alert,
            format!("EKF {} senza soglia", n(*worst)),
        ),
        EkfVerdict::Over { which, value, .. } => (
            t.bad,
            Icon::Cross,
            format!(
                "EKF oltre la soglia: {} {}",
                variance_name(*which),
                n(*value)
            ),
        ),
        EkfVerdict::Fault { which } => (
            t.bad,
            Icon::Cross,
            format!("EKF guasto: {} non valida", variance_name(*which)),
        ),
    }
}

/// Un messaggio della fascia: tono, icona, il testo intero in due pezzi (`head`, l'ora e la
/// parola della gravità di un messaggio della scheda, che non si taglia mai; `body`, il
/// resto), il nome breve, la parola della gravità e il suo posto nell'ordine (`level`:
/// più basso, più grave).
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct BandRow {
    pub(crate) tone: Color32,
    pub(crate) icon: Icon,
    head: String,
    body: String,
    short: String,
    word: &'static str,
    level: u8,
}

impl BandRow {
    /// Il testo intero.
    pub(crate) fn text(&self) -> String {
        format!("{}{}", self.head, self.body)
    }
}

/// Il posto di un avviso nell'ordine di gravità e la parola che lo dice: Emergenza, poi
/// Failsafe, poi i messaggi della scheda per gravità (0-3) fra gli altri rossi, poi gli
/// ambra, il grigio di «Nessun collegamento» e in fondo la nota.
fn level_of(a: &Alert) -> (u8, &'static str) {
    match a {
        Alert::Emergency => (0, "Emergenza"),
        Alert::Failsafe => (1, "Failsafe"),
        Alert::BoardText { severity, .. } => ((*severity).min(3), severity_word(*severity)),
        Alert::NoLink => (5, "Info"),
        _ if a.is_bad() => (2, "Grave"),
        _ => (4, "Avviso"),
    }
}

/// Il livello e la parola della nota delle preferenze.
const NOTE_LEVEL: (u8, &str) = (6, "Nota");

/// I messaggi della fascia nel loro ordine: per gravità (`level_of`) e, a parità, quello
/// del core (i messaggi della scheda dal più recente); in fondo la nota `note`.
fn rows_for(t: &Tokens, all: &[Alert], note: Option<&str>) -> Vec<BandRow> {
    let mut out: Vec<BandRow> = all
        .iter()
        .map(|a| {
            let (tone, icon) = alert_look(t, a);
            let (level, word) = level_of(a);
            let (head, body) = match a {
                Alert::BoardText { at, severity, text } => (
                    format!("{} {}: ", clock(*at), severity_word(*severity)),
                    text.clone(),
                ),
                _ => (String::new(), alert_text(a)),
            };
            BandRow {
                tone,
                icon,
                head,
                body,
                short: alert_short(a).to_string(),
                word,
                level,
            }
        })
        .collect();
    out.sort_by_key(|r| r.level);
    if let Some(note) = note {
        out.push(BandRow {
            tone: t.tx2,
            icon: Icon::Info,
            head: String::new(),
            body: note.to_string(),
            short: "Preferenze".to_string(),
            word: NOTE_LEVEL.1,
            level: NOTE_LEVEL.0,
        });
    }
    out
}

/// Il testo della fascia senza messaggi: dice a parole che non ce ne sono, che cosa vi
/// compare e dove stanno poi.
pub(crate) const NO_MESSAGES: &str = "Nessun avviso. I messaggi gravi della scheda compaiono \
                                      qui per 30 s, poi stanno nella pagina Messaggi.";

/// Le righe di testo che la fascia ha nelle pagine basse, e quante al più nelle alte: la sua
/// altezza dipende solo dall'altezza della pagina (`strip_lines`), mai dai messaggi.
pub(crate) const STRIP_LINES: usize = 2;
pub(crate) const STRIP_LINES_MAX: usize = 6;
/// Da questa altezza della pagina la fascia ha una riga in più per ogni riga di testo in più
/// di pagina, fino a `STRIP_LINES_MAX` (richiesta del proprietario del 09/12: nelle finestre
/// grandi più messaggi interi). Sotto, a 1360 × 860 e alla finestra minima, due righe.
const STRIP_GROW_FROM: f32 = 960.0;
/// Lo spazio sopra e sotto il testo dentro la fascia.
const STRIP_PAD_Y: f32 = 5.0;
/// Lo spazio fra la cornice e la fascia.
const STRIP_GAP: f32 = GAUGE_GAP;
/// Lo spazio fra il testo e il contatore dei messaggi che non entrano.
const CHIP_GAP: f32 = 12.0;
/// Il contatore sta al più in questa parte della larghezza.
const CHIP_SHARE: f32 = 0.4;
/// Il segno di un testo accorciato.
const CUT: &str = "…";

/// L'altezza di una riga di testo della fascia.
fn line_height(ui: &Ui) -> f32 {
    ui.painter()
        .layout_no_wrap("Ag".to_string(), Face::Body.font(TEXT_SIZE), Color32::WHITE)
        .size()
        .y
        .max(ICON)
}

/// Le righe di testo della fascia in una pagina alta `page_h`: `STRIP_LINES`, e da
/// `STRIP_GROW_FROM` una in più per ogni riga di testo di pagina in più, al più
/// `STRIP_LINES_MAX`.
pub(crate) fn strip_lines(ui: &Ui, page_h: f32) -> usize {
    let more = ((page_h - STRIP_GROW_FROM) / line_height(ui)).floor();
    if more.is_finite() && more > 0.0 {
        (STRIP_LINES + more as usize).min(STRIP_LINES_MAX)
    } else {
        STRIP_LINES
    }
}

/// L'altezza della fascia dei messaggi con `lines` righe: la stessa con o senza messaggi.
pub(crate) fn strip_height(ui: &Ui, lines: usize) -> f32 {
    lines as f32 * line_height(ui) + 2.0 * STRIP_PAD_Y
}

/// Il posto che la fascia di `lines` righe prende in fondo alla pagina: la sua altezza e lo
/// spazio sopra. La pagina lascia sempre quello di `STRIP_LINES` (`volo::min_page_height`).
pub(crate) fn strip_room(ui: &Ui, lines: usize) -> f32 {
    strip_height(ui, lines) + STRIP_GAP
}

/// Il testo di una riga impaginato nella larghezza `wrap`.
fn galley(ui: &Ui, t: &Tokens, text: &str, wrap: f32) -> Arc<Galley> {
    ui.painter().layout(
        text.to_string(),
        Face::Body.font(TEXT_SIZE),
        t.tx,
        wrap.max(1.0),
    )
}

/// Il contatore dei messaggi che non entrano: l'icona e il tono del più grave fra loro e
/// il testo impaginato.
struct Chip {
    tone: Color32,
    icon: Icon,
    text: Arc<Galley>,
}

impl Chip {
    /// La larghezza che prende: l'icona, lo spazio e il testo.
    fn width(&self) -> f32 {
        ICON + ICON_GAP + self.text.size().x
    }
}

/// La fascia misurata e pronta da disegnare: i messaggi che entrano con i loro testi
/// impaginati, il contatore di quelli che non entrano, il tono del più grave e il testo
/// del tooltip, con tutti i messaggi interi.
pub(crate) struct Strip {
    rows: Vec<(BandRow, Arc<Galley>)>,
    chip: Option<Chip>,
    tone: Color32,
    tip: String,
}

impl Strip {
    /// I testi dei messaggi che si leggono nella fascia, com'è disegnato ognuno.
    #[cfg(test)]
    pub(crate) fn shown(&self) -> Vec<String> {
        self.rows
            .iter()
            .map(|(_, g)| g.text().to_string())
            .collect()
    }

    /// Il testo del contatore dei messaggi che non entrano, se ce n'è.
    #[cfg(test)]
    pub(crate) fn chip_text(&self) -> Option<String> {
        self.chip.as_ref().map(|c| c.text.text().to_string())
    }

    /// Il testo del tooltip: tutti i messaggi interi, uno per riga.
    #[cfg(test)]
    pub(crate) fn tip(&self) -> &str {
        &self.tip
    }
}

/// I nomi brevi di `hidden` con i ripetuti raggruppati («Messaggi ×2»), nell'ordine in
/// cui compaiono.
fn grouped_names(hidden: &[BandRow]) -> String {
    let mut names: Vec<(&str, usize)> = Vec::new();
    for r in hidden {
        match names.iter_mut().find(|(n, _)| *n == r.short) {
            Some((_, k)) => *k += 1,
            None => names.push((&r.short, 1)),
        }
    }
    let parts: Vec<String> = names
        .into_iter()
        .map(|(n, k)| {
            if k > 1 {
                format!("{n} ×{k}")
            } else {
                n.to_string()
            }
        })
        .collect();
    parts.join(" · ")
}

/// Le forme del contatore di `hidden`, dalla più completa alla più corta: il numero, la
/// gravità peggiore fra i nascosti e i loro nomi; poi senza i nomi; poi il solo numero con
/// la parola della gravità. Con l'icona e il tono del più grave dei nascosti.
fn chip_forms(ui: &Ui, t: &Tokens, hidden: &[BandRow], width: f32, lines: usize) -> Vec<Chip> {
    let Some(worst) = hidden.iter().min_by_key(|r| r.level) else {
        return Vec::new();
    };
    let n = hidden.len();
    let wrap = width * CHIP_SHARE - ICON - ICON_GAP;
    [
        format!(
            "+{n} altri · peggiore: {} · {}",
            worst.word,
            grouped_names(hidden)
        ),
        format!("+{n} altri · peggiore: {}", worst.word),
        format!("+{n} · {}", worst.word),
    ]
    .iter()
    .map(|text| Chip {
        tone: worst.tone,
        icon: worst.icon,
        text: galley(ui, t, text, wrap),
    })
    .enumerate()
    // Un contatore sta nelle righe della fascia, mai più alto di lei; l'ultima forma, la più
    // corta, resta sempre: con messaggi nascosti c'è sempre un contatore.
    .filter(|(i, chip)| *i == 2 || chip.text.rows.len() <= lines)
    .map(|(_, chip)| chip)
    .collect()
}

/// La fascia di `STRIP_LINES` righe (le prove dei testi): `strip_in`.
#[cfg(test)]
pub(crate) fn strip(ui: &Ui, t: &Tokens, width: f32, all: &[Alert], note: Option<&str>) -> Strip {
    strip_in(ui, t, width, all, note, STRIP_LINES)
}

/// La fascia per la larghezza `width` con `lines` righe di testo: i messaggi di `all` (gli
/// avvisi nell'ordine del core) e la nota `note`, in ordine di gravità (`rows_for`); tanti
/// quanti ne stanno nelle righe, interi, e per gli altri il contatore (`chip_forms`).
/// Prima si accorcia il contatore (con i nomi, senza, il solo numero); se neanche il
/// messaggio più grave sta intero, se ne taglia il testo con «…» (`CUT`) tenendo l'ora e
/// la parola della gravità: mai un messaggio sostituito da una frase generica. Il tooltip
/// ha tutti i messaggi interi. Senza messaggi dice che non ce ne sono (`NO_MESSAGES`).
/// Solo misura: disegna `draw_strip`.
pub(crate) fn strip_in(
    ui: &Ui,
    t: &Tokens,
    width: f32,
    all: &[Alert],
    note: Option<&str>,
    lines: usize,
) -> Strip {
    let rows = rows_for(t, all, note);
    let room = width - 2.0 * PAD_X - ICON - ICON_GAP;
    if rows.is_empty() {
        let none = BandRow {
            tone: t.tx2,
            icon: Icon::Info,
            head: String::new(),
            body: NO_MESSAGES.to_string(),
            short: String::new(),
            word: NOTE_LEVEL.1,
            level: NOTE_LEVEL.0,
        };
        let g = galley(ui, t, NO_MESSAGES, room);
        return Strip {
            rows: vec![(none, g)],
            chip: None,
            tone: t.tx2,
            tip: String::new(),
        };
    }
    let tone = rows[0].tone;
    let tip = rows
        .iter()
        .map(BandRow::text)
        .collect::<Vec<_>>()
        .join("\n");
    let lay = |shown: usize, chip: Option<&Chip>| {
        let wrap = room - chip.map_or(0.0, |c| c.width() + CHIP_GAP);
        let laid: Vec<(BandRow, Arc<Galley>)> = rows[..shown]
            .iter()
            .map(|r| (r.clone(), galley(ui, t, &r.text(), wrap)))
            .collect();
        let lines: usize = laid.iter().map(|(_, g)| g.rows.len()).sum();
        (laid, lines)
    };
    for shown in (1..=rows.len()).rev() {
        // Senza messaggi nascosti nessun contatore; con messaggi nascosti ce n'è sempre uno
        // (`chip_forms` tiene la forma più corta): mai messaggi persi senza contarli.
        let options: Vec<Option<Chip>> = if shown == rows.len() {
            vec![None]
        } else {
            chip_forms(ui, t, &rows[shown..], width, lines)
                .into_iter()
                .map(Some)
                .collect()
        };
        for chip in options {
            let (laid, used) = lay(shown, chip.as_ref());
            if used <= lines {
                return Strip {
                    rows: laid,
                    chip,
                    tone,
                    tip,
                };
            }
        }
    }
    // Neanche il più grave sta intero, nemmeno con il contatore più corto: se ne taglia il
    // testo, tenendo l'ora e la parola della gravità.
    let chip = chip_forms(ui, t, &rows[1..], width, lines).pop();
    let wrap = room - chip.as_ref().map_or(0.0, |c| c.width() + CHIP_GAP);
    let first = &rows[0];
    let chars: Vec<char> = first.body.chars().collect();
    let fits = |k: usize| {
        let body: String = chars[..k].iter().collect();
        galley(ui, t, &format!("{}{body}{CUT}", first.head), wrap)
            .rows
            .len()
            <= lines
    };
    let (mut lo, mut hi) = (0, chars.len());
    while lo < hi {
        let mid = (lo + hi).div_ceil(2);
        if fits(mid) {
            lo = mid;
        } else {
            hi = mid - 1;
        }
    }
    let kept: String = chars[..lo].iter().collect();
    let text = format!("{}{}{CUT}", first.head, kept.trim_end());
    let g = galley(ui, t, &text, wrap);
    let mut cut = first.clone();
    cut.body = format!("{}{CUT}", kept.trim_end());
    Strip {
        rows: vec![(cut, g)],
        chip,
        tone,
        tip,
    }
}

/// Disegna la fascia `strip` nel rettangolo `rect` (alto `strip_height` con le sue righe): il fondo e il
/// bordo nel tono del messaggio più grave, per messaggio l'icona e il testo, a destra il
/// contatore con la sua icona. Sulla fascia, al passaggio del puntatore, il tooltip con
/// tutti i messaggi interi (`widgets::tip`): non sposta niente e non ha comandi.
pub(crate) fn draw_strip(ui: &Ui, t: &Tokens, rect: Rect, strip: Strip) {
    let painter = ui.painter_at(rect);
    painter.rect(
        rect,
        CornerRadius::same(6),
        strip.tone.gamma_multiply(0.10),
        Stroke::new(1.0, strip.tone.gamma_multiply(0.5)),
        StrokeKind::Inside,
    );
    let line = line_height(ui);
    let mut y = rect.top() + STRIP_PAD_Y;
    for (row, g) in strip.rows {
        let lines = g.rows.len().max(1) as f32;
        let icon = Rect::from_center_size(
            pos2(rect.left() + PAD_X + ICON / 2.0, y + line / 2.0),
            vec2(ICON, ICON),
        );
        widgets::paint_icon(&painter, icon, row.icon, row.tone);
        painter.galley(pos2(icon.right() + ICON_GAP, y), g, t.tx);
        y += lines * line;
    }
    if let Some(chip) = &strip.chip {
        let left = rect.right() - PAD_X - chip.width();
        let top = rect.top() + STRIP_PAD_Y;
        let icon =
            Rect::from_center_size(pos2(left + ICON / 2.0, top + line / 2.0), vec2(ICON, ICON));
        widgets::paint_icon(&painter, icon, chip.icon, chip.tone);
        painter.galley(pos2(icon.right() + ICON_GAP, top), chip.text.clone(), t.tx);
    }
    if !strip.tip.is_empty() {
        let hover = ui.interact(
            rect,
            ui.scope_id().with("fascia-dei-messaggi"),
            eframe::egui::Sense::hover(),
        );
        widgets::tip(hover, strip.tip);
    }
}

#[cfg(test)]
mod tests {
    use std::time::{Duration, SystemTime};

    use super::*;
    use crate::theme::{tokens, ThemeKind};

    /// I testi della tabella della spec §7, uno per riga, con i numeri formattati.
    #[test]
    fn alert_texts_match_the_spec() {
        let at = SystemTime::UNIX_EPOCH + Duration::from_secs(1_800_000_000);
        let cases: Vec<(Alert, String)> = vec![
            (
                Alert::NoLink,
                "Nessun collegamento. Si apre dal binario: lascia la schermata di volo con \
                 una delle icone a sinistra."
                    .into(),
            ),
            (
                Alert::LinkLost { secs: Some(12) },
                "Collegamento perso da 12 s: nessun dato dal drone. I valori scaduti sono \
                 segnati con —."
                    .into(),
            ),
            (
                Alert::LinkLost { secs: None },
                "Collegamento perso: nessun dato dal drone. I valori scaduti sono segnati \
                 con —."
                    .into(),
            ),
            (
                Alert::LinkFailed,
                "Collegamento non riuscito: nessun dato dal drone.".into(),
            ),
            (
                Alert::Emergency,
                "La scheda dichiara emergenza (MAV_STATE_EMERGENCY).".into(),
            ),
            (
                Alert::Failsafe,
                "Failsafe attivo: la scheda dichiara lo stato CRITICAL. Il motivo è nei \
                 messaggi della scheda."
                    .into(),
            ),
            (
                Alert::AttitudeStale {
                    age: Duration::from_millis(1440),
                },
                "Assetto non aggiornato da 1,4 s.".into(),
            ),
            (Alert::AttitudeMissing, "Assetto non disponibile.".into()),
            (
                Alert::RcUnhealthy,
                "Ricevitore RC non sano (SYS_STATUS).".into(),
            ),
            (
                Alert::EkfOver {
                    which: Variance::Compass,
                    value: 0.9,
                    threshold: 0.8,
                },
                "EKF oltre la soglia: varianza bussola 0,90 (FS_EKF_THRESH 0,80).".into(),
            ),
            (
                Alert::EkfFault {
                    which: Variance::PosHoriz,
                },
                "Guasto del filtro EKF: varianza posizione orizzontale non valida.".into(),
            ),
            (
                Alert::BatteryCritical {
                    volt: 10.234,
                    threshold: 10.5,
                },
                "Batteria sotto la soglia critica: 10,23 V (BATT_CRT_VOLT 10,5 V).".into(),
            ),
            (
                Alert::BatteryUnhealthy,
                "Batteria non sana (SYS_STATUS).".into(),
            ),
            (
                Alert::BoardText {
                    at,
                    severity: 2,
                    text: "PreArm: Compass not calibrated".into(),
                },
                format!("{} Critico: PreArm: Compass not calibrated", clock(at)),
            ),
            (
                Alert::BatteryLow {
                    volt: 10.9,
                    threshold: 11.0,
                },
                "Batteria sotto la soglia bassa: 10,90 V (BATT_LOW_VOLT 11,0 V).".into(),
            ),
            (
                Alert::BatteryThresholdsUnread { volt: Some(11.2) },
                "Soglie della batteria non ancora lette: tensione 11,20 V non giudicata.".into(),
            ),
            (
                Alert::BatteryThresholdsUnread { volt: None },
                "Soglie della batteria non ancora lette: tensione non nota.".into(),
            ),
            (
                Alert::BatteryUnknown {
                    low: true,
                    critical: true,
                },
                "Tensione della batteria non nota: soglie bassa e critica non controllate.".into(),
            ),
            (
                Alert::BatteryUnknown {
                    low: true,
                    critical: false,
                },
                "Tensione della batteria non nota: soglia bassa non controllata.".into(),
            ),
            (
                Alert::BatteryUnknown {
                    low: false,
                    critical: true,
                },
                "Tensione della batteria non nota: soglia critica non controllata.".into(),
            ),
            (
                Alert::EkfMissing,
                "Stato dell'EKF non ricevuto: posizione, velocità e quota non mostrate.".into(),
            ),
            (Alert::GpsGlitch, "L'EKF segnala dati GPS difettosi.".into()),
            (
                Alert::NoFix { fix: Some(2) },
                "GPS senza fix 3D: 2D.".into(),
            ),
            (
                Alert::NoFix { fix: None },
                "Stato del GPS non ricevuto.".into(),
            ),
        ];
        for (a, want) in cases {
            let got = alert_text(&a);
            assert_eq!(got, want, "{a:?}");
            assert!(!got.contains("NaN") && !got.contains("inf"), "{got}");
        }
    }

    /// Il tono e l'icona di ogni riga: grigio con il trattino, rosso con la croce, ambra
    /// con il triangolo; mai lo stesso colore con due icone diverse.
    #[test]
    fn every_alert_has_its_icon_and_tone() {
        let t = tokens(ThemeKind::Dark);
        assert_eq!(alert_look(&t, &Alert::NoLink), (t.off, Icon::Dash));
        assert_eq!(alert_look(&t, &Alert::LinkFailed), (t.bad, Icon::Cross));
        assert_eq!(alert_look(&t, &Alert::GpsGlitch), (t.warn, Icon::Alert));
    }

    fn ekf(v: EkfVerdict) -> (Color32, Icon, String) {
        ekf_value(&tokens(ThemeKind::Dark), &LinkPhase::Connected, &v)
    }

    #[test]
    fn the_ekf_value_is_a_dash_when_unknown() {
        let t = tokens(ThemeKind::Dark);
        let dash = (t.off, Icon::Dash, "EKF —".to_string());
        assert_eq!(ekf(EkfVerdict::Missing), dash);
        // Da non collegati è sempre il trattino, anche con un verdetto rimasto.
        for link in [
            LinkPhase::Closed,
            LinkPhase::Opening,
            LinkPhase::Failed,
            LinkPhase::Lost { secs: Some(3) },
        ] {
            assert_eq!(ekf_value(&t, &link, &EkfVerdict::Ok), dash, "{link:?}");
        }
    }

    #[test]
    fn the_ekf_value_is_ok_only_with_a_valid_threshold() {
        let t = tokens(ThemeKind::Dark);
        assert_eq!(
            ekf(EkfVerdict::Ok),
            (t.ok, Icon::Check, "EKF ok".to_string())
        );
    }

    #[test]
    fn the_ekf_value_without_a_threshold_shows_the_number() {
        let t = tokens(ThemeKind::Dark);
        let v = ekf(EkfVerdict::NoVerdict { worst: 0.07 });
        assert_eq!(
            v,
            (t.warn, Icon::Alert, "EKF 0,07 senza soglia".to_string())
        );
        assert!(!v.2.contains("ok"));
    }

    #[test]
    fn the_ekf_value_over_the_threshold() {
        let t = tokens(ThemeKind::Dark);
        let v = ekf(EkfVerdict::Over {
            which: Variance::Compass,
            value: 0.9,
            threshold: 0.8,
        });
        assert_eq!(
            v,
            (
                t.bad,
                Icon::Cross,
                "EKF oltre la soglia: bussola 0,90".to_string()
            )
        );
    }

    #[test]
    fn the_ekf_value_of_a_filter_fault() {
        let t = tokens(ThemeKind::Dark);
        let v = ekf(EkfVerdict::Fault {
            which: Variance::PosHoriz,
        });
        assert_eq!(
            v,
            (
                t.bad,
                Icon::Cross,
                "EKF guasto: posizione orizzontale non valida".to_string()
            )
        );
        assert!(!v.2.contains("NaN"));
    }

    /// I cinque valori hanno cinque parole diverse, e mai due con lo stesso tono e la
    /// stessa icona e parole uguali: lo stato non sta nel solo colore. «Oltre la
    /// soglia» e il guasto hanno la stessa croce rossa (spec §3.3), con parole diverse.
    #[test]
    fn the_five_ekf_values_differ_in_words() {
        let all = [
            ekf(EkfVerdict::Missing),
            ekf(EkfVerdict::Ok),
            ekf(EkfVerdict::NoVerdict { worst: 0.07 }),
            ekf(EkfVerdict::Over {
                which: Variance::Compass,
                value: 0.9,
                threshold: 0.8,
            }),
            ekf(EkfVerdict::Fault {
                which: Variance::Compass,
            }),
        ];
        for (i, a) in all.iter().enumerate() {
            for b in &all[i + 1..] {
                assert_ne!(a.2, b.2);
            }
        }
        let icons: std::collections::HashSet<_> =
            all.iter().map(|v| format!("{:?}", v.1)).collect();
        assert_eq!(icons.len(), 4, "trattino, spunta, triangolo, croce");
    }

    /// Un messaggio della scheda di gravità `severity` con il testo `text`.
    fn board(severity: u8, text: &str) -> Alert {
        Alert::BoardText {
            at: SystemTime::UNIX_EPOCH + Duration::from_secs(1_800_000_000),
            severity,
            text: text.to_string(),
        }
    }

    /// Le larghezze della fascia alle due finestre: la cornice più stretta e quella di
    /// 1000 × 640.
    const WIDTHS: [f32; 2] = [gc_core::flight::layout::FRAME_MIN_W, 908.0];

    /// Il testo intero di ogni avviso sta nella fascia, da solo e con il contatore, alla
    /// larghezza più stretta della cornice e a ogni scala; con più avvisi il più grave
    /// è il primo.
    #[test]
    fn the_strip_holds_each_alert_whole() {
        let t = tokens(ThemeKind::Dark);
        let every = [
            Alert::NoLink,
            Alert::LinkLost {
                secs: Some(999_999),
            },
            Alert::LinkFailed,
            Alert::Emergency,
            Alert::Failsafe,
            Alert::AttitudeStale {
                age: Duration::from_secs(99),
            },
            Alert::EkfFault {
                which: Variance::PosHoriz,
            },
            Alert::BatteryUnknown {
                low: true,
                critical: true,
            },
            Alert::EkfMissing,
        ];
        for ppp in [1.0, 1.5, 2.0] {
            let ctx = crate::testkit::context(ThemeKind::Dark, ppp);
            let mut out = ctx.run_ui(Default::default(), |ui| {
                for width in WIDTHS {
                    for a in &every {
                        let alone = strip(ui, &t, width, std::slice::from_ref(a), None);
                        assert_eq!(alone.shown(), vec![alert_text(a)], "{a:?}");
                        assert!(alone.chip_text().is_none(), "{a:?}");
                        if a.is_bad() {
                            let with = strip(ui, &t, width, &[Alert::GpsGlitch, a.clone()], None);
                            assert_eq!(with.shown()[0], alert_text(a), "{a:?} con un altro");
                        }
                    }
                    let none = strip(ui, &t, width, &[], None);
                    assert_eq!(none.shown(), vec![NO_MESSAGES.to_string()], "{width}");
                }
            });
            out.textures_delta.clear();
        }
    }

    /// Un «Emergenza» della scheda dietro due avvisi rossi sta comunque davanti, intero;
    /// il contatore dei nascosti dice la gravità peggiore e raggruppa i nomi uguali.
    #[test]
    fn the_worst_message_is_always_in_view() {
        let t = tokens(ThemeKind::Dark);
        let emergency = board(0, "Crash: disarmed");
        let behind = [
            Alert::LinkLost { secs: Some(4) },
            Alert::RcUnhealthy,
            Alert::BatteryUnhealthy,
            emergency.clone(),
            board(3, "PreArm: uno"),
            board(3, "PreArm: due"),
            Alert::GpsGlitch,
        ];
        for ppp in [1.0, 1.5] {
            let ctx = crate::testkit::context(ThemeKind::Dark, ppp);
            let mut out = ctx.run_ui(Default::default(), |ui| {
                for width in WIDTHS {
                    let s = strip(ui, &t, width, &behind, None);
                    assert_eq!(s.shown()[0], alert_text(&emergency), "{width}");
                    let chip = s.chip_text().unwrap_or_default();
                    assert!(chip.starts_with("+"), "{chip}");
                    assert!(chip.contains("peggiore: "), "{width}: {chip}");
                    // Il tooltip ha tutto intero, anche i nascosti.
                    for a in &behind {
                        assert!(
                            s.tip().contains(&alert_text(a)),
                            "{width}: {}",
                            alert_text(a)
                        );
                    }
                }
                // Due messaggi uguali nascosti si raggruppano, con la gravità peggiore.
                let hidden = [
                    Alert::Emergency,
                    Alert::Failsafe,
                    board(3, "uno"),
                    board(3, "due"),
                ];
                let s = strip(ui, &t, 908.0, &hidden, None);
                assert_eq!(s.shown().len(), 2);
                assert_eq!(
                    s.chip_text().as_deref(),
                    Some("+2 altri · peggiore: Errore · Messaggi ×2")
                );
                // Il contatore ha l'icona e il tono del più grave dei nascosti: con un rosso
                // e un ambra la croce rossa, con soli ambra il triangolo.
                let red_and_amber = [
                    Alert::Emergency,
                    Alert::Failsafe,
                    board(3, "uno"),
                    Alert::GpsGlitch,
                ];
                let s = strip(ui, &t, 908.0, &red_and_amber, None);
                let chip = s.chip.as_ref().map(|c| (c.icon, c.tone));
                assert_eq!(chip, Some((Icon::Cross, t.bad)));
                let amber = [
                    Alert::Emergency,
                    Alert::Failsafe,
                    Alert::GpsGlitch,
                    Alert::EkfMissing,
                ];
                let s = strip(ui, &t, 908.0, &amber, None);
                let chip = s.chip.as_ref().map(|c| (c.icon, c.tone));
                assert_eq!(chip, Some((Icon::Alert, t.warn)));
            });
            out.textures_delta.clear();
        }
    }

    /// Un messaggio della scheda troppo lungo per le due righe si taglia con «…» e tiene
    /// l'ora e la parola della gravità: mai una frase generica al suo posto. Nel tooltip
    /// resta intero.
    #[test]
    fn a_long_board_message_is_cut_with_its_time_and_severity() {
        let t = tokens(ThemeKind::Dark);
        let long = "PreArm: ".to_string() + &"controllo del compasso non riuscito ".repeat(14);
        let all = [
            board(2, &long),
            Alert::LinkLost { secs: Some(4) },
            Alert::RcUnhealthy,
        ];
        for ppp in [1.0, 1.5] {
            let ctx = crate::testkit::context(ThemeKind::Dark, ppp);
            let mut out = ctx.run_ui(Default::default(), |ui| {
                for width in WIDTHS {
                    let s = strip(ui, &t, width, &all, None);
                    let shown = s.shown();
                    assert_eq!(shown.len(), 1, "{width}");
                    let head = format!(
                        "{} Critico: ",
                        clock(SystemTime::UNIX_EPOCH + Duration::from_secs(1_800_000_000))
                    );
                    assert!(shown[0].starts_with(&head), "{width}: {}", shown[0]);
                    assert!(shown[0].ends_with(CUT), "{width}: {}", shown[0]);
                    assert!(!shown[0].contains("troppo lungo"), "{}", shown[0]);
                    assert!(
                        s.chip_text().is_some_and(|c| c.starts_with("+2")),
                        "{width}"
                    );
                    assert!(
                        s.tip().contains(&long),
                        "{width}: tooltip senza il testo intero"
                    );
                }
            });
            out.textures_delta.clear();
        }
    }

    /// Un avviso che non è della scheda e non entra intero si taglia con la stessa regola,
    /// e le righe che si disegnano non superano mai quelle della fascia.
    #[test]
    fn nothing_overflows_the_strip_lines() {
        let t = tokens(ThemeKind::Dark);
        let ctx = crate::testkit::context(ThemeKind::Dark, 2.0);
        let mut out = ctx.run_ui(Default::default(), |ui| {
            let many: Vec<Alert> = (0..12)
                .map(|n| {
                    board(
                        1 + (n % 3) as u8,
                        &format!(
                            "messaggio numero {n} con un testo abbastanza lungo da occupare spazio"
                        ),
                    )
                })
                .chain([Alert::EkfMissing, Alert::NoLink])
                .collect();
            for width in WIDTHS {
                for note in [None, Some("note")] {
                    for room in [STRIP_LINES, STRIP_LINES_MAX] {
                        let s = strip_in(ui, &t, width, &many, note, room);
                        let lines: usize = s.rows.iter().map(|(_, g)| g.rows.len()).sum();
                        assert!(lines <= room, "{width}: {lines} righe in {room}");
                        assert!(s.chip_text().is_some());
                    }
                    // Con più righe entrano più messaggi interi.
                    let two = strip_in(ui, &t, width, &many, note, STRIP_LINES).shown();
                    let six = strip_in(ui, &t, width, &many, note, STRIP_LINES_MAX).shown();
                    assert!(
                        six.len() > two.len(),
                        "{width}: {} contro {}",
                        six.len(),
                        two.len()
                    );
                }
            }
        });
        out.textures_delta.clear();
    }

    /// Le righe della fascia vengono dall'altezza della pagina, non dai messaggi: due fino a
    /// `STRIP_GROW_FROM` (la finestra minima e 1360 × 860), poi una per riga di testo in
    /// più, al più `STRIP_LINES_MAX`; mai meno di due con un'altezza strana.
    #[test]
    fn the_strip_grows_with_the_page_only() {
        let ctx = crate::testkit::context(ThemeKind::Dark, 1.0);
        let mut out = ctx.run_ui(Default::default(), |ui| {
            let line = line_height(ui);
            assert_eq!(strip_lines(ui, 526.0), STRIP_LINES);
            assert_eq!(strip_lines(ui, 796.0), STRIP_LINES);
            assert_eq!(strip_lines(ui, STRIP_GROW_FROM), STRIP_LINES);
            assert_eq!(strip_lines(ui, STRIP_GROW_FROM + line), STRIP_LINES + 1);
            assert_eq!(strip_lines(ui, 1300.0), STRIP_LINES_MAX);
            assert_eq!(strip_lines(ui, f32::INFINITY), STRIP_LINES);
            assert_eq!(strip_lines(ui, f32::NAN), STRIP_LINES);
            let mut last = 0;
            for h in (500..2000).step_by(7) {
                let n = strip_lines(ui, h as f32);
                assert!(n >= last && (STRIP_LINES..=STRIP_LINES_MAX).contains(&n));
                last = n;
            }
        });
        out.textures_delta.clear();
    }
}
