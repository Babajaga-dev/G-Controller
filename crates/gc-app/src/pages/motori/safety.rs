//! La sicurezza della pagina dei motori, comune a tutto quello che la pagina fa
//! girare: lo STOP sempre in vista in fondo alla pagina, fuori dallo scorrimento;
//! i tasti, il fuoco della finestra e la pagina non più a schermo che fermano; il
//! segnale di vita al worker; le frasi di come sta, o di come è finita, una prova.
//!
//! Lo STOP è `MotorRequest::Stop`, cioè lo STOP del protocollo (gas 0, timeout 0:
//! `calc::motors::stop_command`), mai un disarmo: un DISARM non ferma una prova
//! motori. Una prova già partita non la fermano né la chiusura della pagina né la
//! caduta del collegamento: solo lo STOP o il suo timeout nella scheda.

use std::time::SystemTime;

use eframe::egui::{vec2, Align, Key, Label, Layout, Rect, RichText, Ui, UiBuilder};
use gc_core::calc::motors::Letter;
use gc_core::calib::motors::{
    MotorPhase, MotorRequest, MotorView, StopReason, ESC_MAX_HOLD, KEEPALIVE, STOP_BURST,
    THROTTLE_MAX_PCT,
};
use mavlink::dialects::ardupilotmega::MavResult;

use crate::fmt::num;
use crate::theme::{Face, Tokens};
use crate::widgets::{self, Icon};

/// Che cosa fa la pagina in questo giro per i tasti, il fuoco e la vista.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StopTrigger {
    None,
    Stop,
}

/// Lo STOP dei tasti e della vista (punto di attenzione 3): la pagina non più a
/// schermo o la finestra senza fuoco fermano; un tasto qualsiasi ferma, barra
/// spaziatrice compresa, in ogni passo.
pub fn stop_trigger(displayed: bool, focused: bool, key: Option<Key>) -> StopTrigger {
    if !displayed || !focused || key.is_some() {
        StopTrigger::Stop
    } else {
        StopTrigger::None
    }
}

/// Una fase in cui il worker comanda i motori, STOP in attesa di conferma
/// compreso (come `MotorPhase::active` del core).
pub fn active(phase: &MotorPhase) -> bool {
    !matches!(phase, MotorPhase::Idle | MotorPhase::Stopped(_))
}

/// Una prova partita e non ancora in arresto: i motori sono comandati.
pub fn commanding(phase: &MotorPhase) -> bool {
    active(phase) && !matches!(phase, MotorPhase::Stopping { .. })
}

/// Lo STOP è rosso (un motore può essere comandato): una fase attiva, o un
/// collegamento caduto con una prova che poteva essere in corso.
pub fn live(view: &MotorView) -> bool {
    active(&view.phase) || view.spin_unknown
}

/// Quello che succede nel giro: i tasti, il fuoco, la vista e lo STOP premuto.
#[derive(Debug, Clone, Copy)]
pub struct Watch {
    pub displayed: bool,
    pub focused: bool,
    pub key: Option<Key>,
    pub stop_clicked: bool,
    /// La pagina ha mandato un avvio che il worker non ha ancora mostrato:
    /// per i tasti e il fuoco vale come una prova in corso.
    pub start_pending: bool,
}

/// Lo STOP automatico (fuoco perso, pagina non a schermo) parte una volta per
/// prova: dopo, il worker lo rimanda da solo finché la scheda non lo conferma.
#[derive(Debug, Default)]
pub struct Guard {
    /// La prova (il suo `started_at`) già fermata in automatico.
    stopped: Option<Option<SystemTime>>,
}

impl Guard {
    /// Le richieste di sicurezza del giro, nell'ordine: lo STOP e
    /// il segnale di vita, a ogni giro mentre una fase è attiva.
    pub fn requests(&mut self, view: &MotorView, w: Watch) -> Vec<MotorRequest> {
        let mut out = Vec::new();
        let trigger = stop_trigger(w.displayed, w.focused, w.key);
        let running = commanding(&view.phase) || w.start_pending;
        if w.stop_clicked {
            out.push(MotorRequest::Stop);
        } else {
            match trigger {
                StopTrigger::Stop if w.key.is_some() => {
                    if live(view) || w.start_pending {
                        out.push(MotorRequest::Stop);
                    }
                }
                StopTrigger::Stop => {
                    if running && self.stopped != Some(view.started_at) {
                        self.stopped = Some(view.started_at);
                        out.push(MotorRequest::Stop);
                    }
                }
                StopTrigger::None => {}
            }
        }
        if active(&view.phase) {
            out.push(MotorRequest::KeepAlive);
        }
        out
    }
}

/// «Arresto richiesto, in attesa della conferma della scheda»: lo STOP è
/// partito e si rimanda finché la scheda non lo conferma.
pub const STOPPING: &str = "Arresto richiesto, in attesa della conferma della scheda";

/// La fascia della prova con la scheda armata.
pub const ARMED_BAND: &str = "Prova motori – ARMATO";
/// Il perché dello STOP quando un «Tieni premuto» si è spostato da sotto il
/// puntatore fermo: resta fino al prossimo avvio.
pub const SHIFTED: &str =
    "Fermato: il pulsante si è spostato da sotto il puntatore. Premi di nuovo.";

/// Perché la scheda si dice armata: è la prova, e lo dice il worker
/// (`MotorView::armed_by_test`; il guscio allora non mette il suo avviso
/// dell'armamento sopra questa pagina).
pub const ARMED_BY_TEST: &str =
    "La scheda risulta armata per la prova motori: si disarma quando la prova finisce.";

/// Il motivo di un rifiuto della scheda, con il nome dell'esito MAVLink.
fn result_name(r: MavResult) -> String {
    format!("{r:?}")
        .trim_start_matches("MAV_RESULT_")
        .to_string()
}

/// Secondi «circa» con un decimale: «9,0».
fn seconds(s: f32) -> String {
    num(Some(f64::from(s)), 1)
}

/// La frase vera e breve di come è finita una prova, per ogni motivo del worker.
/// `remaining` è `MotorView::remaining_after_loss`.
pub fn reason_text(r: StopReason, remaining: Option<f32>) -> String {
    let within = |what: &str| match remaining {
        Some(s) => format!("{what} entro circa {} s", seconds(s)),
        None => what.to_string(),
    };
    match r {
        StopReason::User => "Fermata da G-Controller: STOP, un tasto, il pulsante lasciato, \
                             la risposta sul verso, la finestra o la pagina lasciate."
            .to_string(),
        StopReason::BoardTimedOut => "La scheda ha chiuso la prova da sola, di solito al suo \
                                      timeout: STOP mandato per sicurezza."
            .to_string(),
        StopReason::OutputNotSeen { letter } => format!(
            "L'uscita del motore {} non era al valore comandato in SERVO_OUTPUT_RAW: niente \
             rinnovo, STOP. Le uscite al minimo possono voler dire che la scheda ha chiuso \
             la prova da sola.",
            letter.name()
        ),
        StopReason::AckNotSeen => "La scheda non ha confermato i comandi in tempo \
                                   (COMMAND_ACK): niente rinnovo, STOP."
            .to_string(),
        StopReason::KeepAliveLapsed => format!(
            "La pagina non ha dato segni di vita per {} s: STOP.",
            num(Some(KEEPALIVE.as_secs_f64()), 0)
        ),
        StopReason::LinkLost => format!(
            "{}; finché non torna non si sa se i motori girano.",
            within("Collegamento perso: la scheda chiude la prova da sola")
        ),
        StopReason::LinkReset => format!(
            "{}.",
            within(
                "Collegamento chiuso durante la prova: STOP mandato senza conferma; la \
                 scheda chiude comunque la prova da sola"
            )
        ),
        StopReason::RampTop => format!(
            "La rampa è arrivata al {} % senza «Gira»: STOP.",
            num(Some(f64::from(THROTTLE_MAX_PCT)), 0)
        ),
        StopReason::StartPwmRead { letter, pwm } => {
            format!("PWM di partenza del motore {}: {pwm} µs.", letter.name())
        }
        StopReason::Refused(result) => format!(
            "La scheda ha rifiutato la prova ({}): il motivo è nei suoi messaggi.",
            result_name(result)
        ),
        StopReason::BoardRestarted => {
            "La scheda si è riavviata durante la prova: STOP appena torna.".to_string()
        }
        StopReason::BoardChanged => format!(
            "{}.",
            within(&format!(
                "Risponde un'altra scheda: {STOP_BURST} STOP a quella di prima, che chiude \
                 comunque la prova da sola"
            ))
        ),
        StopReason::GateLost => "Heartbeat non più recente o eliche non più confermate: \
                                 STOP."
            .to_string(),
        StopReason::EscNotRaised { letter } => format!(
            "L'uscita del motore {} non è salita al massimo in tempo: STOP.",
            letter.name()
        ),
        StopReason::EscNotAtMax => {
            "Le uscite non si vedevano tutte al massimo in SERVO_OUTPUT_RAW: STOP.".to_string()
        }
        StopReason::EscAtMin => "Uscite al minimo: STOP confermato.".to_string(),
        StopReason::EscMinNotSeen => "STOP confermato, ma le uscite non si sono viste al \
                                      minimo in SERVO_OUTPUT_RAW."
            .to_string(),
        StopReason::EscMaxTooLong => format!(
            "Le uscite sono rimaste al massimo {} s senza «Batteria collegata»: STOP.",
            ESC_MAX_HOLD.as_secs()
        ),
        StopReason::RearmedByOther => REARMED_BY_OTHER.to_string(),
    }
}

/// La fine `RearmedByOther`: la scheda si è disarmata e poi armata di nuovo
/// quando la prova era già chiusa per forza.
pub const REARMED_BY_OTHER: &str = "La scheda risulta armata da altri: la prova è chiusa.";

/// Ogni motivo di fine del worker, con i valori che danno la frase più lunga
/// (l'esito MAVLink dal nome più lungo): l'altezza riservata allo stato
/// (`status_height`) è quella della frase più alta.
pub const REASONS: [StopReason; 19] = [
    StopReason::User,
    StopReason::BoardTimedOut,
    StopReason::OutputNotSeen { letter: Letter::B },
    StopReason::AckNotSeen,
    StopReason::KeepAliveLapsed,
    StopReason::LinkLost,
    StopReason::LinkReset,
    StopReason::RampTop,
    StopReason::StartPwmRead {
        letter: Letter::C,
        pwm: 1137,
    },
    StopReason::Refused(MavResult::MAV_RESULT_COMMAND_UNSUPPORTED_MAV_FRAME),
    StopReason::BoardRestarted,
    StopReason::BoardChanged,
    StopReason::GateLost,
    StopReason::EscNotRaised { letter: Letter::D },
    StopReason::EscNotAtMax,
    StopReason::EscAtMin,
    StopReason::EscMinNotSeen,
    StopReason::EscMaxTooLong,
    StopReason::RearmedByOther,
];

/// Ogni stato che la riga della prova può dire, nel caso più lungo di
/// ciascuno, con quello che il worker può dire insieme: in una fase attiva la
/// scheda armata dalla prova (`MotorView::armed_by_test`; mai con i motori in
/// dubbio, che tengono fermi gli avvii); in `Stopping` anche i motori in dubbio
/// dopo una perdita, senza l'armamento della prova; a prova ferma ogni fine con
/// i secondi «circa», la conferma della scheda e il dubbio sui motori
/// (l'armamento della prova cade a ogni fine, `MotorCal::finish`).
fn every_view() -> Vec<MotorView> {
    let at = std::time::Instant::now();
    let stopping = MotorPhase::Stopping {
        sends: 1,
        since: at,
    };
    let running = [
        MotorPhase::Hold { letter: Letter::D },
        MotorPhase::EscMin,
        MotorPhase::Ramp {
            letter: Letter::D,
            pwm: 2000,
        },
        stopping,
    ]
    .into_iter()
    .map(|phase| MotorView {
        phase,
        armed_by_test: true,
        ..MotorView::default()
    });
    let at_rest = [MotorPhase::Idle, stopping]
        .into_iter()
        .chain(REASONS.iter().map(|&r| MotorPhase::Stopped(r)))
        .map(|phase| MotorView {
            phase,
            disarmed_after_stop: true,
            remaining_after_loss: Some(99.9),
            spin_unknown: true,
            ..MotorView::default()
        });
    running.chain(at_rest).collect()
}

/// L'altezza dello stato nel suo caso più alto (`every_view`, con la scheda
/// armata) alla larghezza `width`, misurata
/// disegnandolo senza mostrarlo: la barra dello STOP la riserva sempre, così
/// non cambia altezza fra riposo, prova e arresto, e niente si sposta sotto
/// un pulsante tenuto.
pub fn status_height(ui: &mut Ui, t: &Tokens, width: f32) -> f32 {
    let rect = Rect::from_min_size(ui.max_rect().left_top(), vec2(width, f32::INFINITY));
    every_view()
        .iter()
        .map(|view| {
            let mut probe = ui.new_child(
                UiBuilder::new()
                    .max_rect(rect)
                    .layout(Layout::top_down(Align::Min))
                    .invisible()
                    .sizing_pass(),
            );
            status(&mut probe, t, view, true, true);
            probe.min_rect().height()
        })
        .fold(0.0, f32::max)
}

/// La riga dello stato della prova accanto allo STOP.
pub fn phase_text(view: &MotorView) -> String {
    let state = match view.phase {
        MotorPhase::Idle => "Nessuna prova in corso.".to_string(),
        MotorPhase::Hold { letter } => format!(
            "Motore {} comandato: si ferma lasciando il pulsante, rispondendo alla domanda \
             sul verso o con STOP.",
            letter.name()
        ),
        MotorPhase::EscMax { .. } | MotorPhase::EscMin => {
            "Calibrazione degli ESC in corso.".to_string()
        }
        MotorPhase::Ramp { letter, .. } => {
            format!("Rampa del motore {} in corso.", letter.name())
        }
        MotorPhase::Stopping { .. } => format!("{STOPPING}."),
        MotorPhase::Stopped(r) => {
            let mut text = reason_text(r, view.remaining_after_loss);
            if view.disarmed_after_stop {
                text.push_str(" La scheda ha confermato l'arresto.");
            }
            text
        }
    };
    if view.spin_unknown && !matches!(view.phase, MotorPhase::Stopped(StopReason::LinkLost)) {
        format!("{state} Non si sa se i motori girano: lo STOP parte appena la scheda torna.")
    } else {
        state
    }
}

/// Lo stato della prova accanto allo STOP, o sopra, in una `ui` che si riempie
/// dal basso (la barra è ancorata al fondo della pagina): la riga dello stato
/// in basso e, sopra, con la scheda armata dalla prova (`MotorView::armed_by_test`),
/// la fascia rossa con il lucchetto e il perché dell'armamento. Un altro
/// armamento non è della prova: lo dice l'avviso del guscio.
pub fn status(ui: &mut Ui, t: &Tokens, view: &MotorView, armed: bool, shifted: bool) {
    ui.spacing_mut().item_spacing.y = 6.0;
    let line = |ui: &mut Ui, text: &str| {
        ui.add(Label::new(RichText::new(text).font(Face::Body.font(13.0)).color(t.tx)).wrap());
    };
    line(ui, &phase_text(view));
    if shifted {
        line(ui, SHIFTED);
    }
    if armed && view.armed_by_test {
        line(ui, ARMED_BY_TEST);
        widgets::notice(ui, t, t.bad, Icon::Lock, ARMED_BAND, false);
    }
}
