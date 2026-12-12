//! Pezzi disegnati dalla barra in alto, dal piè di pagina e dal marchio della
//! barra laterale.

use std::time::SystemTime;

use eframe::egui::{self, RichText, Sense, Shape, Stroke, Ui, Vec2};
use gc_core::calib::esc_register::board_key;
use gc_core::link::{BoardUid, LinkStats, StreamRequest};
use gc_core::vehicle::{Firmware, FirmwareKind, Gps, StatusText};
use mavlink::dialects::ardupilotmega::MavType;

use crate::fmt::{num, stamp, MISSING};
use crate::theme::{Face, Tokens};
use crate::widgets::{self, Icon};

/// Il lato del marchio.
pub const BRAND_MARK: f32 = 28.0;

/// Il simbolo della scheda: orizzonte con indice di quota, come nelle bozze.
pub fn brand_mark(ui: &mut Ui, t: &Tokens) {
    let (rect, _) = ui.allocate_exact_size(Vec2::splat(BRAND_MARK), Sense::hover());
    let p = ui.painter();
    let at = |x: f32, y: f32| rect.min + Vec2::new(x, y);
    p.circle_stroke(at(14.0, 14.0), 12.5, Stroke::new(1.5, t.tx));
    p.line_segment([at(5.0, 16.0), at(23.0, 16.0)], Stroke::new(2.0, t.acc));
    p.add(Shape::line(
        vec![at(10.0, 16.0), at(14.0, 10.0), at(18.0, 16.0)],
        Stroke::new(1.6, t.tx),
    ));
    p.circle_filled(at(14.0, 16.0), 1.8, t.tgt);
}

/// Il modo da mostrare. Il nome viene dalla tabella dei modi di ArduCopter, che vale
/// solo per un veicolo di ArduCopter (`Vehicle::is_copter`); per ogni altro veicolo,
/// e per un numero che la tabella non ha, si scrive il numero, "modo N". Finché
/// l'heartbeat non ha detto il tipo del veicolo il modo non si sa: `None` ("—").
pub fn mode_text(
    copter: Option<bool>,
    name: Option<&'static str>,
    number: Option<u32>,
) -> Option<String> {
    let numbered = || number.map(|n| format!("modo {n}"));
    match copter {
        None => None,
        Some(true) => name.map(str::to_string).or_else(numbered),
        Some(false) => numbered(),
    }
}

/// L'avviso per un veicolo che non è di ArduCopter: la stazione conosce solo i modi
/// di ArduCopter, quindi il modo resta un numero. Nomina il tipo dichiarato.
pub fn not_a_copter(mav_type: Option<MavType>) -> String {
    // Il nome della variante comincia già con "MAV_TYPE_".
    let kind = mav_type.map_or_else(|| MISSING.to_string(), |k| format!("{k:?}"));
    format!(
        "Veicolo non multicottero ({kind}): nomi dei modi non disponibili. G-Controller \
         conosce solo i modi di ArduCopter, quindi il modo si mostra come numero, \
         \"modo N\"."
    )
}

/// Il campo del firmware nel contesto della barra in alto: "Firmware —" finché la
/// scheda non manda AUTOPILOT_VERSION; poi il nome, la versione e, se non è un
/// rilascio ufficiale, il tipo in parole dopo la versione, con il numero del
/// pre-rilascio solo per beta e rc, i tipi che ArduPilot numera ("ArduCopter
/// 4.7.0 dev", "ArduCopter 4.7.0 beta 2"). Il nome è "ArduCopter" solo se
/// l'heartbeat dichiara un veicolo di ArduCopter; altrimenti si sa solo che è
/// ArduPilot (il collegamento segue solo quelli).
pub fn firmware_text(copter: Option<bool>, firmware: Option<Firmware>) -> String {
    let Some(f) = firmware else {
        return format!("Firmware {MISSING}");
    };
    let name = if copter == Some(true) {
        "ArduCopter"
    } else {
        "ArduPilot"
    };
    let kind = match f.kind {
        FirmwareKind::Official => "",
        FirmwareKind::Dev(_) => " dev",
        FirmwareKind::Alpha(_) => " alpha",
        FirmwareKind::Beta(_) => " beta",
        FirmwareKind::Rc(_) => " rc",
    };
    format!(
        "{name} {}.{}.{}{kind}{}",
        f.major,
        f.minor,
        f.patch,
        prerelease_suffix(f.kind)
    )
}

/// " 2" per il secondo pre-rilascio; niente se il firmware non dà il numero, o
/// per dev e alpha (vedi `FirmwareKind::prerelease`).
fn prerelease_suffix(kind: FirmwareKind) -> String {
    kind.prerelease()
        .map_or_else(String::new, |n| format!(" {n}"))
}

/// La parola del tipo di una versione che non è un rilascio ufficiale, per la
/// pastiglia ambra della Stato; `None` per un rilascio ufficiale.
pub fn firmware_kind_word(kind: FirmwareKind) -> Option<&'static str> {
    match kind {
        FirmwareKind::Official => None,
        FirmwareKind::Dev(_) => Some("Sviluppo"),
        FirmwareKind::Alpha(_) => Some("Alpha"),
        FirmwareKind::Beta(_) => Some("Beta"),
        FirmwareKind::Rc(_) => Some("Candidata"),
    }
}

/// Perché il firmware non è un rilascio ufficiale, per l'icona di avviso accanto alla
/// versione e il suo tooltip; `None` per un rilascio ufficiale o senza versione.
pub fn firmware_warning(firmware: Option<Firmware>) -> Option<String> {
    let kind = firmware?.kind;
    let what = match kind {
        FirmwareKind::Official => return None,
        FirmwareKind::Dev(_) => "una versione di sviluppo",
        FirmwareKind::Alpha(_) => "una versione alpha",
        FirmwareKind::Beta(_) => "una versione beta",
        FirmwareKind::Rc(_) => "una candidata al rilascio",
    };
    Some(format!(
        "Il firmware è {what}{}, non un rilascio ufficiale",
        prerelease_suffix(kind)
    ))
}

/// L'UID della scheda come si scrive: in esadecimale il primo campo se c'è,
/// altrimenti il secondo (la stessa scrittura della scheda nel registro degli
/// ESC, `esc_register::board_key`); "UID in attesa" finché AUTOPILOT_VERSION
/// non arriva; "non fornito" se la scheda non ne dà uno.
pub fn uid_text(uid: BoardUid) -> String {
    match uid {
        BoardUid::Unknown => "UID in attesa".to_string(),
        BoardUid::NotReported => "non fornito".to_string(),
        BoardUid::Known { .. } => board_key(uid).unwrap_or_default(),
    }
}

/// Che cosa vuol dire una scheda senza UID.
pub const NO_UID: &str =
    "La scheda non fornisce un UID: due schede con lo stesso SYSID non si distinguono.";

/// Il segno del piè di pagina quando la scheda non manda i messaggi richiesti
/// (`LinkStats::streams_silent`): la frase della riga dei flussi nello Stato dei
/// sensori.
pub const STREAMS_SILENT: &str = "La scheda non manda i messaggi richiesti";

/// Il segno discreto del piè di pagina quando la scheda non manda i messaggi
/// richiesti (`silent`, prima di tutto: in volo nessuno apre lo Stato dei
/// sensori) o quando i flussi non sono stati chiesti nel modo nuovo: la parola e
/// il tooltip. `None` quando non c'è niente da dire.
pub fn streams_mark(streams: StreamRequest, silent: bool) -> Option<(&'static str, &'static str)> {
    if silent {
        return Some((
            STREAMS_SILENT,
            "L'heartbeat arriva, ma assetto, IMU e barometri tacciono anche dopo tre nuove \
             richieste dei flussi. Dettagli nello Stato dei sensori.",
        ));
    }
    match streams {
        StreamRequest::Legacy => Some((
            "Flussi: richiesta vecchia",
            "La scheda non ha risposto a SET_MESSAGE_INTERVAL: i flussi sono chiesti con \
             REQUEST_DATA_STREAM. Dettagli nello Stato dei sensori.",
        )),
        StreamRequest::Unanswered => Some((
            "Flussi senza risposta",
            "Nessuna richiesta dei flussi ha avuto risposta. Dettagli nello Stato dei sensori.",
        )),
        StreamRequest::None | StreamRequest::Waiting | StreamRequest::Intervals => None,
    }
}

/// La spiegazione intera dello stato dei flussi, per lo Stato dei sensori.
pub fn streams_notice(streams: StreamRequest) -> Option<&'static str> {
    match streams {
        StreamRequest::Legacy => Some(
            "SET_MESSAGE_INTERVAL senza risposta: in uso la richiesta vecchia \
             (REQUEST_DATA_STREAM, 4 Hz); su ArduCopter non cambia niente di permanente.",
        ),
        StreamRequest::Unanswered => Some(
            "La scheda non ha risposto alla richiesta dei flussi; la richiesta vecchia non è \
             stata mandata perché il veicolo non è un multicottero: la telemetria può \
             mancare.",
        ),
        StreamRequest::None | StreamRequest::Waiting | StreamRequest::Intervals => None,
    }
}

/// "Altri mittenti sulla porta UDP (N datagrammi ignorati)", con il totale dei
/// datagrammi scartati da quando il collegamento è aperto.
pub fn ignored_notice(ignored: u64) -> String {
    if ignored == 1 {
        "Altri mittenti sulla porta UDP (1 datagramma ignorato)".to_string()
    } else {
        format!("Altri mittenti sulla porta UDP ({ignored} datagrammi ignorati)")
    }
}

/// Il modo di volo: "Modo" e il valore; con `word` falso, quando la barra in alto
/// stringe, l'interruttore a leva al posto della parola (che resta nel tooltip).
pub fn mode_pill(ui: &mut Ui, t: &Tokens, mode: Option<&str>, word: bool) {
    widgets::pill(ui, t, None, |ui| {
        if word {
            ui.label(
                RichText::new("Modo")
                    .font(Face::Body.font(13.0))
                    .color(t.tx),
            );
        } else {
            widgets::icon(ui, Icon::Mode, 14.0, t.tx2);
        }
        let value = ui.label(
            RichText::new(mode.unwrap_or(MISSING))
                .font(Face::Semibold.font(13.0))
                .color(t.tx),
        );
        if !word {
            widgets::tip(value, "Modo di volo");
        }
    });
}

/// Il posto della tensione: due cifre intere bastano fino a 6S (25,2 V).
pub const VOLT_WIDEST: &str = "88,88";
/// Il posto dei satelliti in vista: due cifre.
pub const SATS_WIDEST: &str = "88";

pub fn battery_pill(ui: &mut Ui, t: &Tokens, volt: Option<f32>) {
    widgets::pill(ui, t, None, |ui| {
        widgets::icon(ui, Icon::Battery, 14.0, t.tx2);
        let volt = num(volt.map(f64::from), 2);
        let parts = ["", &volt, VOLT_WIDEST, "V"];
        widgets::number_field(ui, parts, Face::Num.font(12.5), t.tx);
    });
}

/// Il posto dell'HDOP: con due decimali, fino a 99,99.
pub const HDOP_WIDEST: &str = "88,88";

/// La forma della pill del GPS, da quanto la barra in alto stringe.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GpsForm {
    /// Il nome intero del fix e l'HDOP con la parola.
    Long,
    /// Il nome breve del fix (quello intero nel tooltip) e l'HDOP senza la parola.
    Short,
    /// Il nome breve del fix e niente HDOP: il suo valore resta nel tooltip del fix.
    NoHdop,
}

/// Il fix, i satelliti in vista e l'HDOP ("—" se la scheda non li conosce); l'HDOP in
/// rosso sopra la soglia per armare (`hdop_high`). Quando la barra in alto stringe
/// (`form`) il fix ha il suo nome breve, a parole intere e senza il punto, e l'HDOP perde
/// prima la parola e poi il posto; i nomi interi stanno nei tooltip.
pub fn gps_pill(ui: &mut Ui, t: &Tokens, gps: Option<Gps>, hdop_good: Option<f32>, form: GpsForm) {
    let short = form != GpsForm::Long;
    widgets::pill(ui, t, None, |ui| {
        widgets::icon(ui, Icon::Gps, 14.0, t.tx2);
        let font = Face::Num.font(12.5);
        match (gps, gps_parts(gps, short)) {
            (Some(g), Some((fix, sats, hdop))) => {
                let field =
                    widgets::number_field(ui, [&fix, &sats, SATS_WIDEST, ""], font.clone(), t.tx);
                match form {
                    GpsForm::Long => {}
                    GpsForm::Short => {
                        widgets::tip(field, format!("Fix: {}", fix_name(g.fix)));
                    }
                    GpsForm::NoHdop => {
                        let tip = format!("Fix: {} · HDOP {hdop}", fix_name(g.fix));
                        widgets::tip(field, tip);
                    }
                }
                if form != GpsForm::NoHdop {
                    let ink = if hdop_high(g.hdop, hdop_good) {
                        t.bad
                    } else {
                        t.tx
                    };
                    let word = if short { "·" } else { "· HDOP" };
                    let field =
                        widgets::number_field(ui, [word, &hdop, HDOP_WIDEST, ""], font, ink);
                    widgets::tip(field, hdop_tip(hdop_good));
                }
            }
            _ => {
                ui.label(RichText::new(MISSING).font(font).color(t.tx));
            }
        }
    });
}

/// Le tre parti della pill del GPS: il fix (con il punto, nella forma lunga), i
/// satelliti, che hanno sempre il posto di due cifre, e l'HDOP con due decimali.
/// `None` senza GPS.
pub fn gps_parts(gps: Option<Gps>, short: bool) -> Option<(String, String, String)> {
    let g = gps?;
    let sats = g
        .sats
        .map_or_else(|| MISSING.to_string(), |n| n.to_string());
    let fix = if short {
        short_fix_name(g.fix).to_string()
    } else {
        format!("{} ·", fix_name(g.fix))
    };
    Some((fix, sats, num(g.hdop.map(f64::from), 2)))
}

/// L'HDOP supera la soglia per armare: ArduCopter rifiuta di armare con l'HDOP sopra
/// GPS_HDOP_GOOD («High GPS HDOP»). Falso se uno dei due non è noto.
pub fn hdop_high(hdop: Option<f32>, good: Option<f32>) -> bool {
    matches!((hdop, good), (Some(h), Some(g)) if h > g)
}

/// Il tooltip dell'HDOP: con la soglia letta, quanto vuole la scheda per armare.
pub fn hdop_tip(good: Option<f32>) -> String {
    match good {
        Some(g) => format!(
            "HDOP del GPS: per armare la scheda vuole al massimo {} (GPS_HDOP_GOOD)",
            num(Some(f64::from(g)), 2)
        ),
        None => "HDOP del GPS".to_string(),
    }
}

/// Il nome breve del fix, per la pill quando la barra in alto stringe: parole intere,
/// mai più largo di "No fix", così il caso peggiore resta quello senza fix.
pub fn short_fix_name(fix: u8) -> &'static str {
    match fix {
        0 | 1 => "No fix",
        5 => "Float",
        6 => "RTK",
        _ => fix_name(fix),
    }
}

/// Il tipo di fix GPS di MAVLink (GPS_FIX_TYPE).
pub fn fix_name(fix: u8) -> &'static str {
    match fix {
        0 | 1 => "Nessun fix",
        2 => "2D",
        3 => "3D",
        4 => "DGPS",
        5 => "RTK float",
        6 => "RTK fisso",
        _ => "Fix",
    }
}

pub fn arm_pill(ui: &mut Ui, t: &Tokens, armed: Option<bool>) {
    let (icon, word, fill, ink) = match armed {
        Some(true) => (Icon::Lock, "Armato", Some(t.bad), t.bad_ink),
        Some(false) => (Icon::Lock, "Disarmato", None, t.tx2),
        None => (Icon::Dash, "—", None, t.tx3),
    };
    widgets::pill(ui, t, fill, |ui| {
        widgets::icon(ui, icon, 14.0, ink);
        ui.label(widgets::spaced(
            &word.to_uppercase(),
            Face::Chip,
            12.0,
            0.1,
            ink,
        ));
    });
}

/// I tre valori del collegamento nel piè di pagina, come parti di
/// `widgets::number_field` (prima, il posto del numero, dopo): fino a 9999 msg/s;
/// l'heartbeat, da collegato, non supera i 3 s prima che il collegamento sia perso; le
/// perdite si fermano al 99,6 %.
pub const LINK_FIELDS: [(&str, &str, &str); 3] = [
    ("", "8888", "msg/s"),
    ("heartbeat", "8,8", "s"),
    ("perse", "88,8", "%"),
];
/// Il posto dell'ora (`clock`).
pub const CLOCK_WIDEST: &str = "88:88:88";

/// Un valore del piè di pagina: le parole ferme, il numero nel posto del suo valore
/// più largo.
pub fn footer_value(ui: &mut Ui, t: &Tokens, parts: [&str; 4]) {
    widgets::number_field(ui, parts, Face::Num.font(12.0), t.tx2);
}

/// I numeri dei tre valori del collegamento: msg/s, età dell'heartbeat in secondi e
/// pacchetti persi in percentuale. Senza il collegamento attivo sono tutti "—".
pub fn link_numbers(link: &LinkStats, live: bool) -> [String; 3] {
    let live_num = |v: f32, decimals| num(live.then(|| f64::from(v)), decimals);
    let age = link.heartbeat_age.filter(|_| live).map(|a| a.as_secs_f64());
    [
        live_num(link.msgs_per_sec, 0),
        num(age, 1),
        live_num(link.loss_percent, 1),
    ]
}

/// La frase del piè di pagina quando la scheda ha testi, ma nessuno attuale: tutti di
/// prima dell'ultima interruzione degli heartbeat che li nasconde
/// (`Vehicle::last_current_text`); nella storia (pagina Messaggi) ci sono.
pub const NO_MESSAGES_SINCE_RETURN: &str =
    "Nessun messaggio dopo l'ultima interruzione degli heartbeat";

/// L'ultimo messaggio della scheda nel piè di pagina.
pub struct FooterText<'a> {
    /// L'ultimo STATUSTEXT, se è attuale
    /// (`Vehicle::last_current_text`).
    pub text: Option<&'a StatusText>,
    /// La scheda ha testi, ma nessuno attuale.
    pub only_before: bool,
    /// Collegato: senza, il piè di pagina non dice niente della scheda ("—").
    pub live: bool,
    /// Adesso: un'ora di un altro giorno porta la data (`fmt::stamp`).
    pub now: SystemTime,
}

/// L'ultimo STATUSTEXT con l'ora: per le gravità d'allarme (`widgets::severity_look`,
/// 0-3 in rosso, 4 in ambra) l'icona del tono, il resto neutro. Il testo non si
/// accorcia mai: con `wrap` va a capo nello spazio che ha, altrimenti prende la sua
/// larghezza (chi lo chiama gliela lascia).
pub fn status_text(ui: &mut Ui, t: &Tokens, footer: &FooterText, wrap: bool) {
    let Some(text) = footer.text else {
        let word = match (footer.live, footer.only_before) {
            (false, _) => MISSING,
            (true, true) => NO_MESSAGES_SINCE_RETURN,
            (true, false) => widgets::NO_MESSAGES,
        };
        ui.label(RichText::new(word).font(Face::Body.font(12.0)).color(t.tx3));
        return;
    };
    let look = widgets::severity_look(t, text.severity);
    if look.alert {
        widgets::icon(ui, look.icon, 14.0, look.color);
    }
    ui.label(
        RichText::new(stamp(text.at, footer.now))
            .font(Face::Num.font(12.0))
            .color(t.tx3),
    );
    let label = egui::Label::new(
        RichText::new(&text.text)
            .font(Face::Body.font(12.0))
            .color(t.tx),
    );
    ui.add(if wrap { label.wrap() } else { label.extend() });
}

#[cfg(test)]
mod tests {
    use std::time::Duration;

    use super::*;

    #[test]
    fn link_numbers_are_dashes_unless_connected() {
        let link = LinkStats {
            heartbeat_age: Some(Duration::from_millis(400)),
            msgs_per_sec: 52.0,
            loss_percent: 1.5,
            ..LinkStats::default()
        };
        assert_eq!(link_numbers(&link, false), ["—", "—", "—"]);
        assert_eq!(link_numbers(&link, true), ["52", "0,4", "1,5"]);
    }

    #[test]
    fn the_mode_has_a_copter_name_only_on_a_copter() {
        // Tipo non ancora noto: nessun modo, nemmeno il numero.
        assert_eq!(mode_text(None, Some("Stabilize"), Some(0)), None);
        assert_eq!(
            mode_text(Some(true), Some("Stabilize"), Some(0)).as_deref(),
            Some("Stabilize")
        );
        // Un numero che la tabella di ArduCopter non conosce resta un numero.
        assert_eq!(
            mode_text(Some(true), None, Some(99)).as_deref(),
            Some("modo 99")
        );
        // Un altro veicolo: mai il nome, anche se gc-core ne avesse uno.
        assert_eq!(
            mode_text(Some(false), Some("Stabilize"), Some(0)).as_deref(),
            Some("modo 0")
        );
        assert_eq!(mode_text(Some(false), None, None), None);
    }

    fn version(kind: FirmwareKind) -> Option<Firmware> {
        Some(Firmware {
            major: 4,
            minor: 7,
            patch: 0,
            kind,
        })
    }

    #[test]
    fn the_firmware_name_comes_only_with_the_version() {
        assert_eq!(firmware_text(Some(true), None), "Firmware —");
        assert_eq!(firmware_text(None, None), "Firmware —");
        let official = version(FirmwareKind::Official);
        assert_eq!(firmware_text(Some(true), official), "ArduCopter 4.7.0");
        // Senza un tipo di ArduCopter si sa solo che è ArduPilot.
        assert_eq!(firmware_text(Some(false), official), "ArduPilot 4.7.0");
        assert_eq!(firmware_text(None, official), "ArduPilot 4.7.0");
        assert_eq!(firmware_warning(official), None);
        assert_eq!(firmware_warning(None), None);
        for (kind, text) in [
            (FirmwareKind::Dev(0), "ArduCopter 4.7.0 dev"),
            (FirmwareKind::Alpha(0), "ArduCopter 4.7.0 alpha"),
            (FirmwareKind::Beta(0), "ArduCopter 4.7.0 beta"),
            (FirmwareKind::Rc(0), "ArduCopter 4.7.0 rc"),
            // Lo scarto 1 è il secondo pre-rilascio (beta2 = 129).
            (FirmwareKind::Beta(1), "ArduCopter 4.7.0 beta 2"),
            (FirmwareKind::Rc(62), "ArduCopter 4.7.0 rc 63"),
            // Dev e alpha: la parola sola, qualunque sia lo scarto.
            (FirmwareKind::Dev(7), "ArduCopter 4.7.0 dev"),
            (FirmwareKind::Alpha(63), "ArduCopter 4.7.0 alpha"),
        ] {
            assert_eq!(firmware_text(Some(true), version(kind)), text);
            let warning = firmware_warning(version(kind)).expect("avviso");
            assert!(warning.contains("non un rilascio ufficiale"), "{kind:?}");
        }
        assert_eq!(
            firmware_warning(version(FirmwareKind::Beta(1))).as_deref(),
            Some("Il firmware è una versione beta 2, non un rilascio ufficiale")
        );
        assert_eq!(
            firmware_warning(version(FirmwareKind::Dev(7))).as_deref(),
            Some("Il firmware è una versione di sviluppo, non un rilascio ufficiale")
        );
    }

    #[test]
    fn the_streams_are_marked_only_when_the_new_request_was_not_answered() {
        for quiet in [
            StreamRequest::None,
            StreamRequest::Waiting,
            StreamRequest::Intervals,
        ] {
            assert_eq!(streams_mark(quiet, false), None);
            assert_eq!(streams_notice(quiet), None);
        }
        for loud in [StreamRequest::Legacy, StreamRequest::Unanswered] {
            assert!(streams_mark(loud, false).is_some());
            assert!(streams_notice(loud).is_some());
        }
        assert!(streams_notice(StreamRequest::Legacy).is_some_and(|n| n.contains("permanente")));
        assert!(streams_notice(StreamRequest::Unanswered).is_some_and(|n| n.contains("mancare")));
    }

    /// La scheda che non manda i messaggi richiesti si dice anche nel piè di
    /// pagina, con la frase della pagina Stato, qualunque sia la risposta
    /// alla richiesta: in volo nessuno apre lo Stato. Vista fallire con il
    /// piè di pagina muto.
    #[test]
    fn silent_streams_are_marked_whatever_the_request() {
        for s in [
            StreamRequest::None,
            StreamRequest::Waiting,
            StreamRequest::Intervals,
            StreamRequest::Legacy,
            StreamRequest::Unanswered,
        ] {
            let (word, tip) = streams_mark(s, true).expect("segno dei flussi muti");
            assert_eq!(word, STREAMS_SILENT, "{s:?}");
            assert!(tip.contains("Stato dei sensori"), "{tip}");
        }
    }

    #[test]
    fn the_not_a_copter_notice_names_the_type_once() {
        let text = not_a_copter(Some(MavType::MAV_TYPE_FIXED_WING));
        assert!(
            text.starts_with("Veicolo non multicottero (MAV_TYPE_FIXED_WING): "),
            "{text}"
        );
        assert!(!text.contains("MAV_TYPE MAV_TYPE"), "{text}");
        assert!(not_a_copter(None).contains("(—)"));
    }

    #[test]
    fn the_kind_word_is_there_only_for_a_pre_release() {
        assert_eq!(firmware_kind_word(FirmwareKind::Official), None);
        assert_eq!(firmware_kind_word(FirmwareKind::Dev(0)), Some("Sviluppo"));
        assert_eq!(firmware_kind_word(FirmwareKind::Alpha(3)), Some("Alpha"));
        assert_eq!(firmware_kind_word(FirmwareKind::Beta(1)), Some("Beta"));
        assert_eq!(firmware_kind_word(FirmwareKind::Rc(0)), Some("Candidata"));
    }

    /// Le frasi lunghe, scritte su più righe nel codice, si leggono con uno spazio solo.
    #[test]
    fn long_sentences_have_single_spaces() {
        let mut texts = vec![
            not_a_copter(Some(MavType::MAV_TYPE_FIXED_WING)),
            NO_UID.to_string(),
        ];
        for s in [StreamRequest::Legacy, StreamRequest::Unanswered] {
            texts.extend(streams_notice(s).map(str::to_string));
            texts.extend(streams_mark(s, false).map(|(w, t)| format!("{w} {t}")));
        }
        texts.extend(streams_mark(StreamRequest::Intervals, true).map(|(w, t)| format!("{w} {t}")));
        for text in texts {
            assert!(!text.contains("  "), "spazi doppi: {text}");
        }
    }

    #[test]
    fn ignored_datagrams_are_counted_with_the_right_plural() {
        assert_eq!(
            ignored_notice(1),
            "Altri mittenti sulla porta UDP (1 datagramma ignorato)"
        );
        assert_eq!(
            ignored_notice(12),
            "Altri mittenti sulla porta UDP (12 datagrammi ignorati)"
        );
    }

    #[test]
    fn unknown_satellites_and_hdop_are_a_dash_never_255() {
        let parts = |fix: &str, sats: &str, hdop: &str| {
            Some((fix.to_string(), sats.to_string(), hdop.to_string()))
        };
        let gps = |fix, sats, hdop| Some(Gps { fix, sats, hdop });
        assert_eq!(
            gps_parts(gps(3, Some(12), Some(1.48)), false),
            parts("3D ·", "12", "1,48")
        );
        assert_eq!(
            gps_parts(gps(1, None, None), false),
            parts("Nessun fix ·", "—", "—")
        );
        assert_eq!(
            gps_parts(gps(1, None, None), true),
            parts("No fix", "—", "—")
        );
        assert_eq!(gps_parts(None, false), None);
    }

    /// L'HDOP è alto solo sopra la soglia letta, come il controllo di ArduCopter.
    #[test]
    fn the_hdop_is_high_only_above_the_board_threshold() {
        let good = Some(140.0 / 100.0);
        assert!(hdop_high(Some(148.0 / 100.0), good));
        assert!(!hdop_high(Some(140.0 / 100.0), good));
        assert!(!hdop_high(Some(131.0 / 100.0), good));
        assert!(!hdop_high(Some(5.0), None));
        assert!(!hdop_high(None, good));
        assert_eq!(
            hdop_tip(good),
            "HDOP del GPS: per armare la scheda vuole al massimo 1,40 (GPS_HDOP_GOOD)"
        );
        assert_eq!(hdop_tip(None), "HDOP del GPS");
    }

    #[test]
    fn the_short_fix_names_are_words_and_shorter() {
        assert_eq!(short_fix_name(1), "No fix");
        assert_eq!(short_fix_name(5), "Float");
        assert_eq!(short_fix_name(6), "RTK");
        for fix in 0..=8 {
            let short = short_fix_name(fix);
            assert!(!short.is_empty() && short.chars().any(char::is_alphanumeric));
            assert!(short.len() <= fix_name(fix).len(), "{fix}");
            assert!(short.chars().count() <= "No fix".chars().count(), "{fix}");
        }
    }
}
