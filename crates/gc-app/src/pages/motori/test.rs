//! La prova motori: le condizioni per partire, il Quad X con le uscite dal
//! vivo, i comandi (gas, un motore tenuto premuto, «Avvia sequenza»), poi la
//! domanda sul verso del motore che gira e il riepilogo per lettera.
//!
//! La sequenza la guida la pagina: un motore alla volta, con lo stesso comando
//! tenuto di «Tieni premuto» (2 s rinnovati ogni mezzo secondo dal worker), che
//! si lascia alla risposta sul verso o dopo [`ANSWER_WAIT`] senza risposta.
//! Appena la scheda conferma lo STOP parte il motore dopo. Se G-Controller si
//! chiude, il comando non si rinnova e il motore si ferma da solo.
//!
//! Le uscite vengono solo da SERVO_OUTPUT_RAW (scadute o mancanti: nessuna
//! uscita comandata, «—»), la mappa solo da `calc::motors::quad_map`.

use std::time::{Duration, Instant};

use eframe::egui::{
    self, vec2, Button, Label, RichText, Slider, TextWrapMode, Ui, UiBuilder, Vec2,
};
use gc_core::calc::motors::{percent_to_pwm, Letter, QuadMap, RcCheck, Spin};
use gc_core::calib::motors::{
    MotorPhase, MotorRequest, StopReason, HOLD_TIMEOUT_S, THROTTLE_MAX_PCT, THROTTLE_MIN_PCT,
};
use gc_core::calib::CalError;
use gc_core::link::Gcs;
use gc_core::params::Download;

use super::safety::{active, live};
use super::{Actions, MotorSnapshot};
use crate::calib_ui::{
    action_button, blocked_by, conditions_panel, first_blocker, messages_panel, other_flow_row,
    props_switch, refusal_line, start_button, unfocus, Condition, TagKind,
};
use crate::fields;
use crate::fmt::{num, MISSING};
use crate::quad::{
    active_letters, draw_quad, pwm_threshold, reserved_height, LetterOutput, LiveOutputs,
    OutputMode, QuadOutcome, QuadScene, MIN_SIZE, OUTPUTS_MAX_AGE,
};
use crate::table::{table, Columns, Row, Verdict};
use crate::theme::{Face, Tokens};
use crate::widgets::{self, Icon};

/// Lo stacco fra i pulsanti «Tieni premuto», in riga e fra le righe.
const HOLD_GAP: f32 = 10.0;

/// Il gas proposto, in % (scelta della procedura).
pub const THROTTLE_DEFAULT_PCT: f32 = 10.0;

pub const START_SEQUENCE: &str = "Avvia sequenza";
/// Lo stesso pulsante dopo una sequenza: la rifà da A, con le risposte azzerate.
pub const RESTART_SEQUENCE: &str = "Riavvia sequenza";
/// Il tempo massimo di un motore della sequenza senza risposta (scelta della
/// procedura): poi si ferma e la sequenza finisce.
pub const ANSWER_WAIT: Duration = Duration::from_secs(15);
/// Le fini della sequenza, sotto la domanda.
pub const SEQUENCE_DONE: &str = "Sequenza finita: i quattro motori hanno la loro risposta.";
pub const NO_ANSWER: &str =
    "Nessuna risposta entro 15 s: motore fermato e sequenza finita. Premi «Riavvia sequenza».";
pub const INTERRUPTED: &str =
    "Sequenza interrotta: il motivo è nello stato in fondo alla pagina. Premi «Riavvia sequenza».";
/// La frase dei comandi spenti quando il disegno non ha la sua altezza, con che
/// cosa fare: sotto i comandi e, perché si veda, anche sopra il disegno.
pub const WINDOW_TOO_SMALL: &str = "Finestra troppo piccola per il disegno dei motori: chiudi gli \
                                    avvisi sopra la pagina o ingrandisci la finestra";
/// Il gas fermo durante una prova.
pub const LOCKED: &str = "Gas bloccato durante la prova";
/// I secondi più larghi del tempo per rispondere, per la sua cella fissa.
const WIDEST_SECONDS: &str = "88,8 s";
/// Una prova in corso: nessun altro avvio.
pub const RUNNING: &str = "Prova in corso: aspetta che finisca o premi STOP";
/// Dopo un collegamento caduto con una prova che poteva essere in corso.
pub const SPIN_UNKNOWN: &str =
    "Non si sa se i motori girano: aspetta che la scheda confermi lo STOP";
/// La correzione del verso sbagliato.
pub const SWAP_WIRES: &str =
    "Scambia due dei tre fili del motore: su BLHeli senza DShot il verso non si inverte da software";
/// Un'uscita diversa da quella attesa.
pub const WIRING_ERROR: &str = "Errore di cablaggio o di SERVOn_FUNCTION";
/// Il nome della condizione dei parametri dei motori.
const PARAMS_LABEL: &str = "Parametri dei motori letti e validi";

/// Il nome della riga di ogni lettera nel riepilogo.
const LETTER_ROWS: [&str; 4] = ["Lettera A", "Lettera B", "Lettera C", "Lettera D"];

/// Il passo della sequenza guidata dalla pagina.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Guided {
    /// Il motore `letter` è chiesto da `since`: gira finché arriva la risposta,
    /// al più [`ANSWER_WAIT`].
    Spin { letter: Letter, since: Instant },
    /// `after` ha la sua risposta ed è stato lasciato: appena la scheda conferma
    /// lo STOP parte il motore dopo.
    Next { after: Letter },
}

/// Lo stato della prova motori che resta fra un giro e l'altro.
#[derive(Debug)]
pub struct MotorTest {
    /// Il gas, in %, da `THROTTLE_MIN_PCT` a `THROTTLE_MAX_PCT` (scelta della
    /// procedura).
    pub throttle_pct: f32,
    /// Le risposte sul verso, per lettera (osservazione dell'operatore),
    /// dall'ultimo avvio della sequenza.
    pub spins: [Option<bool>; 4],
    /// Per lettera, l'uscita vista sopra la soglia mentre la sequenza la
    /// comandava, con i suoi µs (SERVO_OUTPUT_RAW).
    pub seen: [Option<(u8, u16)>; 4],
    /// La sequenza in corso.
    pub run: Option<Guided>,
    /// Una sequenza è partita almeno una volta: il pulsante dice «Riavvia».
    pub ran: bool,
    /// Come è finita l'ultima sequenza.
    pub outcome: Option<&'static str>,
    /// La lettera della domanda sul verso: quella della sequenza, o l'ultima
    /// vista comandata da sola (un «Tieni premuto»).
    pub asked: Option<Letter>,
    /// Il pulsante «Tieni premuto» premuto: la lettera mandata con `Hold`.
    pub holding: Option<Letter>,
    /// L'ultimo «Tieni premuto» si è fermato perché il pulsante si è spostato
    /// da sotto il puntatore fermo: lo stato lo dice fino al prossimo avvio.
    pub shifted: bool,
}

impl Default for MotorTest {
    fn default() -> Self {
        MotorTest {
            throttle_pct: THROTTLE_DEFAULT_PCT,
            spins: [None; 4],
            seen: [None; 4],
            run: None,
            ran: false,
            outcome: None,
            asked: None,
            holding: None,
            shifted: false,
        }
    }
}

/// Le lettere comandate adesso secondo SERVO_OUTPUT_RAW: solo con le uscite
/// fresche, la soglia valida e la mappa; mai un valore ricordato.
pub fn commanded_now(s: &MotorSnapshot, now: Instant) -> Vec<Letter> {
    let (Ok(map), Some((values, at))) = (&s.map, s.servo) else {
        return Vec::new();
    };
    if now.saturating_duration_since(at) > OUTPUTS_MAX_AGE {
        return Vec::new();
    }
    let Ok(threshold) = pwm_threshold(s.pwm_min, s.pwm_max) else {
        return Vec::new();
    };
    active_letters(map, values, threshold)
        .into_iter()
        .filter_map(|(l, o)| matches!(o, LetterOutput::Commanded(_)).then_some(l))
        .collect()
}

/// L'uscita sopra la soglia nell'ultimo SERVO_OUTPUT_RAW fresco: la prima,
/// con i suoi µs. Mai un valore ricordato.
pub fn output_up(s: &MotorSnapshot, now: Instant) -> Option<(u8, u16)> {
    let (values, at) = s.servo?;
    if now.saturating_duration_since(at) > OUTPUTS_MAX_AGE {
        return None;
    }
    let threshold = pwm_threshold(s.pwm_min, s.pwm_max).ok()?;
    (1u8..).zip(values).find(|&(_, v)| v > threshold)
}

impl MotorTest {
    /// La lettera della domanda: quella della sequenza, altrimenti l'ultima
    /// vista comandata da sola.
    pub fn follow(&mut self, commanded: &[Letter]) {
        match self.run {
            Some(Guided::Spin { letter, .. }) | Some(Guided::Next { after: letter }) => {
                self.asked = Some(letter);
            }
            None => {
                if let [letter] = commanded {
                    self.asked = Some(*letter);
                }
            }
        }
    }

    /// «Avvia sequenza» o «Riavvia sequenza»: risposte e uscite viste azzerate,
    /// A tenuto.
    pub fn start_sequence(&mut self, now: Instant, out: &mut Actions) {
        self.spins = [None; 4];
        self.seen = [None; 4];
        self.ran = true;
        self.outcome = None;
        self.asked = Some(Letter::A);
        self.run = Some(Guided::Spin {
            letter: Letter::A,
            since: now,
        });
        out.requests.push(MotorRequest::Hold {
            letter: Letter::A,
            throttle_pct: self.throttle_pct,
        });
        out.start = true;
    }

    /// La risposta sul verso di `letter`. Nella sequenza, se è il motore che
    /// gira, lo lascia: dopo D la sequenza è finita, prima si passa al dopo.
    pub fn answer(&mut self, letter: Letter, yes: bool, out: &mut Actions) {
        self.spins[letter.index()] = Some(yes);
        if !matches!(self.run, Some(Guided::Spin { letter: l, .. }) if l == letter) {
            return;
        }
        out.requests.push(MotorRequest::Release);
        self.run = match next_letter(letter) {
            Some(_) => Some(Guided::Next { after: letter }),
            None => {
                self.outcome = Some(SEQUENCE_DONE);
                None
            }
        };
    }

    /// La sequenza ferma per un motivo che non è la risposta (STOP, un tasto,
    /// la pagina lasciata, un rifiuto, una fine della scheda).
    pub fn interrupt(&mut self) {
        if self.run.take().is_some() {
            self.outcome = Some(INTERRUPTED);
        }
    }

    /// Il passo della sequenza in questo giro, dalla vista del worker. `pending`
    /// è un avvio mandato e non ancora visto; `blocked` il perché gli avvii
    /// sono spenti adesso.
    pub fn step(
        &mut self,
        s: &MotorSnapshot,
        blocked: Option<&str>,
        pending: bool,
        now: Instant,
        out: &mut Actions,
    ) {
        if pending {
            return;
        }
        match self.run {
            None => {}
            Some(Guided::Spin { letter, since }) => {
                if s.view.phase != (MotorPhase::Hold { letter }) {
                    self.interrupt();
                } else if now.saturating_duration_since(since) >= ANSWER_WAIT {
                    out.requests.push(MotorRequest::Release);
                    self.run = None;
                    self.outcome = Some(NO_ANSWER);
                } else if let Some(up) = output_up(s, now) {
                    self.seen[letter.index()] = Some(up);
                }
            }
            Some(Guided::Next { after }) => match s.view.phase {
                MotorPhase::Stopped(StopReason::User) => match (next_letter(after), blocked) {
                    (Some(letter), None) => {
                        self.asked = Some(letter);
                        self.run = Some(Guided::Spin { letter, since: now });
                        out.requests.push(MotorRequest::Hold {
                            letter,
                            throttle_pct: self.throttle_pct,
                        });
                        out.start = true;
                    }
                    _ => self.interrupt(),
                },
                p if active(&p) => {}
                _ => self.interrupt(),
            },
        }
    }
}

/// La lettera dopo `l` nella sequenza, fino a D.
pub fn next_letter(l: Letter) -> Option<Letter> {
    Letter::ALL.get(l.index() + 1).copied()
}

/// Le condizioni per partire, nell'ordine dei controlli del worker: quelle
/// comuni delle calibrazioni (collegamento, identità, disarmo, joypad fermo),
/// nessun'altra procedura, nessuno scarico dei parametri, nessuna scrittura
/// aperta, i parametri dei motori ed eliche tolte (che è un blocco, non un
/// consiglio).
pub fn conditions(s: &MotorSnapshot) -> Vec<Condition> {
    let b = &s.board;
    vec![
        b.link_row(),
        b.identity_row(),
        b.armed_row(),
        b.pilot_row(),
        other_flow_row(s.other_flow),
        transfer_row(s),
        b.writes_row(),
        params_row(s),
        b.props_row(),
    ]
}

/// Durante uno scarico dei parametri ArduPilot rallenta i flussi, e
/// SERVO_OUTPUT_RAW non si aggiorna abbastanza per seguire la prova.
fn transfer_row(s: &MotorSnapshot) -> Condition {
    let (ok, value) = match &s.download {
        None => (None, MISSING.to_string()),
        Some(Download::Running { received, total }) => (
            Some(false),
            format!("scarico dei parametri in corso ({received} di {total})"),
        ),
        Some(_) => (Some(true), "nessuno".to_string()),
    };
    Condition {
        ok,
        label: "Nessuno scarico dei parametri in corso".to_string(),
        value,
        source: "PARAM_VALUE",
        note: None,
        advice: false,
    }
}

/// I parametri che ogni avvio vuole (`MotorSetup::from_params`): il motivo del
/// worker, parola per parola, se non passano.
fn params_row(s: &MotorSnapshot) -> Condition {
    let (ok, value) = match (&s.setup, s.board.connected) {
        (_, false) => (None, MISSING.to_string()),
        (Ok(setup), true) => (
            Some(true),
            format!(
                "MOT_PWM_MIN {} · MOT_PWM_MAX {} · gas {}",
                setup.pwm_min,
                setup.pwm_max,
                if setup.percent_ok {
                    "in percentuale"
                } else {
                    "in PWM"
                }
            ),
        ),
        (Err(e), true) => (Some(false), e.to_string()),
    };
    Condition {
        ok,
        label: PARAMS_LABEL.to_string(),
        value,
        source: "parametri della scheda",
        note: None,
        advice: false,
    }
}

/// Perché gli avvii sono spenti: una prova in corso, la prima condizione che
/// manca (per i parametri dei motori la frase del worker, per esempio quella di
/// un motore senza uscita) o il disegno senza la sua altezza.
pub fn start_blocked(s: &MotorSnapshot, rows: &[Condition], drawn: bool) -> Option<String> {
    if active(&s.view.phase) {
        return Some(RUNNING.to_string());
    }
    if s.view.spin_unknown {
        return Some(SPIN_UNKNOWN.to_string());
    }
    if first_blocker(rows) == Some(PARAMS_LABEL) {
        if let Err(e) = &s.setup {
            return Some(e.to_string());
        }
    }
    if let Some(why) = blocked_by(rows) {
        return Some(why);
    }
    (!drawn).then(|| WINDOW_TOO_SMALL.to_string())
}

/// Secondi con un decimale: «12,3 s».
pub fn seconds_left(s: f32) -> String {
    format!("{} s", num(Some(f64::from(s)), 1))
}

/// I secondi che restano per rispondere sul motore della sequenza.
pub fn answer_left(run: Option<Guided>, now: Instant) -> Option<f32> {
    let Some(Guided::Spin { since, .. }) = run else {
        return None;
    };
    Some(
        ANSWER_WAIT
            .saturating_sub(now.saturating_duration_since(since))
            .as_secs_f32(),
    )
}

fn spin_words(spin: Spin) -> &'static str {
    match spin {
        Spin::Cw => "in senso orario (CW)",
        Spin::Ccw => "in senso antiorario (CCW)",
    }
}

/// Il riepilogo per lettera dell'ultima sequenza: uscita attesa, uscita vista
/// salire con i suoi µs, verso atteso con la risposta dell'operatore. Un'uscita
/// diversa da quella attesa è un errore di cablaggio o di `SERVOn_FUNCTION`.
/// `ended` dice che la sequenza è finita: un motore visto senza risposta è da
/// rifare.
pub fn letter_rows(t: &MotorTest, map: &QuadMap, ended: bool) -> Vec<Row> {
    map.slots
        .iter()
        .map(|slot| {
            let i = slot.letter.index();
            let expected = slot.output();
            let seen = t.seen[i];
            let value = match seen {
                Some((out, pwm)) => format!("OUT{out} · {pwm} µs"),
                None => MISSING.to_string(),
            };
            let expected_text = expected.map_or_else(|| slot.label(), |n| format!("OUT{n}"));
            let answer = match t.spins[i] {
                Some(true) => "«Sì»",
                Some(false) => "«No»",
                None => "nessuna risposta",
            };
            let mut source = format!(
                "attesa {expected_text} · vista in SERVO_OUTPUT_RAW · verso atteso {}: {answer} \
                 ({})",
                slot.spin.name(),
                TagKind::Operator.text()
            );
            let wrong_output = seen.is_some_and(|(out, _)| Some(out) != expected);
            if wrong_output {
                source.push_str(&format!(" · {WIRING_ERROR}"));
            }
            if t.spins[i] == Some(false) {
                source.push_str(&format!(" · {SWAP_WIRES}"));
            }
            let verdict = match (wrong_output, t.spins[i]) {
                (true, _) => Some(Verdict::Bad("Uscita")),
                (false, Some(false)) => Some(Verdict::Bad("Verso")),
                (false, Some(true)) => Some(Verdict::Ok),
                (false, None) if ended && seen.is_some() => Some(Verdict::Warn("Senza risposta")),
                (false, None) if ended => Some(Verdict::Warn("Non provato")),
                (false, None) => None,
            };
            Row {
                check: LETTER_ROWS[i],
                value,
                source,
                hint: None,
                verdict,
            }
        })
        .collect()
}

/// Un testo che va a capo, nel corpo di un pannello: un poco più piccolo di
/// `calib_ui::text` (13,5/12,5 contro 14,5/13), perché le misure della pagina
/// (`PAGE_AREAS`, l'altezza riservata al Quad X) sono fatte con questo.
pub(super) fn line(ui: &mut Ui, t: &Tokens, text: &str, strong: bool) {
    let (face, size, color) = if strong {
        (Face::Semibold, 13.5, t.tx)
    } else {
        (Face::Body, 12.5, t.tx2)
    };
    ui.add(Label::new(RichText::new(text).font(face.font(size)).color(color)).wrap());
}

/// Un numero in una cella larga quanto `widest`, allineato a destra: la riga
/// non cambia larghezza quando cambia il valore.
pub(super) fn num_cell(ui: &mut Ui, t: &Tokens, text: &str, widest: &str) {
    let font = Face::Num.font(13.0);
    let width = ui
        .painter()
        .layout_no_wrap(widest.to_string(), font.clone(), t.tx)
        .size()
        .x;
    let galley = ui.painter().layout_no_wrap(text.to_string(), font, t.tx);
    let (rect, _) = ui.allocate_exact_size(vec2(width, galley.size().y), egui::Sense::hover());
    let at = egui::pos2(rect.right() - galley.size().x, rect.top());
    ui.painter().galley(at, galley, t.tx);
}

/// Quello che la pagina passa al corpo della prova.
pub struct Body<'a> {
    pub snap: &'a MotorSnapshot,
    pub now: Instant,
    /// L'altezza visibile del corpo della pagina, sopra la barra dello STOP.
    pub viewport_h: f32,
    /// Il rifiuto dell'ultimo avvio della pagina.
    pub refusal: Option<&'a CalError>,
    /// Un avvio della pagina che il worker non mostra ancora.
    pub pending: bool,
}

impl MotorTest {
    /// La colonna principale: il Quad X, i comandi, la prova in corso, il
    /// riepilogo. Sopra i «Tieni premuto» niente cambia altezza con la prova
    /// (la domanda sul verso e i motivi stanno sotto): il pulsante tenuto non
    /// si sposta sotto il puntatore.
    pub fn main(&mut self, ui: &mut Ui, t: &Tokens, b: &Body, gcs: &Gcs, out: &mut Actions) {
        let s = b.snap;
        let commanded = commanded_now(s, b.now);
        self.follow(&commanded);
        let asked = self.asked.filter(|_| active(&s.view.phase));
        let drawn = quad_panel(ui, t, b, OutputMode::MotorTest, asked);
        #[cfg(test)]
        {
            out.drawn = drawn;
        }
        let rows = conditions(s);
        let blocked = start_blocked(s, &rows, drawn);
        self.step(s, blocked.as_deref(), b.pending, b.now, out);
        // Durante la sequenza, anche fra un motore e l'altro, nessun altro avvio.
        let blocked = blocked.or_else(|| self.run.is_some().then(|| RUNNING.to_string()));
        self.controls(ui, t, b, blocked.as_deref(), gcs, out);
        self.test_panel(ui, t, b, out);
        if let Ok(map) = &s.map {
            let rows = letter_rows(self, map, self.ran && self.run.is_none());
            widgets::titled_panel(
                ui,
                t,
                "Riepilogo per lettera",
                "dall'ultima sequenza",
                |_| {},
                |ui| {
                    let columns = Columns::new(ui, t, rows.iter());
                    table(ui, t, columns, &rows);
                },
            );
        }
    }

    /// La colonna di supporto: le condizioni e i messaggi della scheda dalla
    /// partenza della prova.
    pub fn side(&self, ui: &mut Ui, t: &Tokens, s: &MotorSnapshot) {
        conditions_panel(ui, t, "Prima di cominciare", &conditions(s));
        let texts: Vec<_> = s.texts.iter().collect();
        messages_panel(ui, t, &texts);
    }

    /// La domanda sul verso con il tempo per rispondere, e come è finita la
    /// sequenza, sotto i comandi; niente pannello se non c'è niente da dire.
    fn test_panel(&mut self, ui: &mut Ui, t: &Tokens, b: &Body, out: &mut Actions) {
        let s = b.snap;
        let asked = self.asked.zip(s.map.as_ref().ok());
        if asked.is_none() && self.outcome.is_none() {
            return;
        }
        widgets::titled_panel(
            ui,
            t,
            "Prova in corso",
            "un motore alla volta",
            |_| {},
            |ui| {
                widgets::panel_body(ui, 14, |ui| {
                    ui.spacing_mut().item_spacing.y = 10.0;
                    if let Some((letter, map)) = asked {
                        let now = active(&s.view.phase) || self.run.is_some();
                        self.spin_question(ui, t, letter, map, now, out);
                    }
                    if let Some(left) = answer_left(self.run, b.now) {
                        ui.horizontal_wrapped(|ui| {
                            ui.spacing_mut().item_spacing.x = 6.0;
                            line(
                                ui,
                                t,
                                "Il motore si ferma da solo senza risposta fra",
                                false,
                            );
                            num_cell(ui, t, &seconds_left(left), WIDEST_SECONDS);
                        });
                    }
                    if let Some(Guided::Next { after }) = self.run {
                        if let Some(next) = next_letter(after) {
                            line(
                                ui,
                                t,
                                &format!(
                                    "Motore {} fermato: il motore {} parte appena la scheda \
                                     conferma l'arresto.",
                                    after.name(),
                                    next.name()
                                ),
                                false,
                            );
                        }
                    }
                    if let Some(text) = self.outcome {
                        line(ui, t, text, true);
                    }
                });
            },
        );
    }

    /// «Il motore B gira in senso orario (CW), visto dall'alto?» per la lettera
    /// della sequenza o comandata (al passato a prova finita), con «Sì» e «No»;
    /// nella sequenza la risposta ferma il motore e passa al dopo. Su «No» la
    /// correzione.
    fn spin_question(
        &mut self,
        ui: &mut Ui,
        t: &Tokens,
        letter: Letter,
        map: &QuadMap,
        now: bool,
        out: &mut Actions,
    ) {
        let slot = &map.slots[letter.index()];
        let verb = if now { "gira" } else { "girava" };
        line(
            ui,
            t,
            &format!(
                "Il motore {} {verb} {}, visto dall'alto?",
                letter.name(),
                spin_words(slot.spin)
            ),
            true,
        );
        let i = letter.index();
        ui.horizontal_wrapped(|ui| {
            ui.spacing_mut().item_spacing.x = 10.0;
            if action_button(ui, t, "Sì", None, false, None) {
                self.answer(letter, true, out);
            }
            if action_button(ui, t, "No", None, false, None) {
                self.answer(letter, false, out);
            }
            let answer = match self.spins[i] {
                Some(true) => "Risposta: «Sì»",
                Some(false) => "Risposta: «No»",
                None => "Nessuna risposta",
            };
            ui.add(
                Label::new(
                    RichText::new(format!("{answer} · {}", TagKind::Operator.text()))
                        .font(Face::Body.font(12.5))
                        .color(t.tx2),
                )
                .wrap(),
            );
        });
        if self.spins[i] == Some(false) {
            line(ui, t, SWAP_WIRES, true);
        }
    }

    /// Le eliche, il gas, i quattro «Tieni premuto», poi «Avvia sequenza»
    /// («Riavvia sequenza» dopo la prima) con come funziona. Il gas è bloccato
    /// mentre una prova è in corso, la sequenza va o un avvio aspetta.
    fn controls(
        &mut self,
        ui: &mut Ui,
        t: &Tokens,
        b: &Body,
        blocked: Option<&str>,
        gcs: &Gcs,
        out: &mut Actions,
    ) {
        let s = b.snap;
        let locked = self.holding.is_some() || self.run.is_some() || b.pending || live(&s.view);
        widgets::titled_panel(
            ui,
            t,
            "Prova motori",
            "un motore alla volta",
            |_| {},
            |ui| {
                widgets::panel_body(ui, 16, |ui| {
                    ui.spacing_mut().item_spacing.y = 10.0;
                    props_switch(ui, t, gcs, s.board.props_removed, None);
                    self.throttle_row(ui, t, locked);
                    if let Some(text) = pwm_mode_text(s, self.throttle_pct) {
                        line(ui, t, &text, false);
                    }
                    line(
                        ui,
                        t,
                        "Un motore alla volta, finché tieni premuto il pulsante:",
                        false,
                    );
                    self.hold_buttons(ui, t, blocked, &s.view.phase, out);
                    if let Some(why) = blocked {
                        line(ui, t, why, false);
                    }
                    if locked {
                        line(ui, t, LOCKED, true);
                    }
                    line(ui, t, &sequence_text(), false);
                    let label = if self.ran {
                        RESTART_SEQUENCE
                    } else {
                        START_SEQUENCE
                    };
                    if start_button(ui, t, label, None, blocked) {
                        self.start_sequence(b.now, out);
                    }
                    refusal_line(ui, t, b.refusal);
                });
            },
        );
    }

    fn throttle_row(&mut self, ui: &mut Ui, t: &Tokens, locked: bool) {
        ui.horizontal_wrapped(|ui| {
            ui.spacing_mut().item_spacing.x = 10.0;
            ui.label(
                RichText::new("Gas")
                    .font(Face::Semibold.font(13.0))
                    .color(t.tx),
            );
            let slider = Slider::new(&mut self.throttle_pct, THROTTLE_MIN_PCT..=THROTTLE_MAX_PCT)
                .step_by(1.0)
                .show_value(false);
            let response = fields::slider(ui, t, !locked, slider);
            unfocus(&response);
            num_cell(
                ui,
                t,
                &format!("{} %", num(Some(f64::from(self.throttle_pct)), 0)),
                "88 %",
            );
            ui.label(
                RichText::new(TagKind::Choice.text())
                    .font(Face::Body.font(12.0))
                    .color(t.tx2),
            );
        });
    }

    /// I quattro «Tieni premuto per far girare A … D»: `Hold` solo nel giro in
    /// cui il bottone del puntatore scende sopra uno di loro (con gli avvii
    /// accesi), `Release` appena il puntatore non è più premuto dentro quel
    /// pulsante: lasciato, uscito dal pulsante o dalla finestra, Esc, o il
    /// pulsante che non risponde più. Rientrare con il bottone ancora giù non
    /// riparte: ci vuole una pressione nuova. Un pulsante che si sposta da
    /// sotto un puntatore fermo ferma il motore e lo dice a parole. Il pulsante tenuto resta acceso
    /// finché è premuto, anche se intanto gli avvii si spengono (la prova è in
    /// corso), ed è pieno solo mentre la scheda tiene davvero quella lettera.
    /// Su un tocco tenuto 0,8 s egui fa il «tocco lungo» e lascia il pulsante:
    /// il motore si ferma (sicuro, ma su un tablet «Tieni premuto» dura 0,8 s).
    fn hold_buttons(
        &mut self,
        ui: &mut Ui,
        t: &Tokens,
        blocked: Option<&str>,
        phase: &MotorPhase,
        out: &mut Actions,
    ) {
        let (primary_down, pressed_now, pointer_in, still) = ui.input(|i| {
            (
                i.pointer.primary_down(),
                i.pointer.primary_pressed(),
                i.pointer.latest_pos().is_some(),
                i.pointer.delta() == Vec2::ZERO,
            )
        });
        let commanded = match *phase {
            MotorPhase::Hold { letter } => Some(letter),
            _ => None,
        };
        let mut down_on = None;
        let mut moved_away = false;
        // I quattro pulsanti sono larghi uguali, in righe di quanti ne stanno: il testo
        // non va mai a capo e un pulsante non esce dal pannello.
        let label = |letter: Letter| format!("Tieni premuto per far girare {}", letter.name());
        let font = Face::Semibold.font(13.0);
        let pad = ui.spacing().button_padding.x;
        let button_w = Letter::ALL
            .iter()
            .map(|l| {
                let g = ui.painter().layout_no_wrap(label(*l), font.clone(), t.tx);
                g.size().x + 2.0 * pad
            })
            .fold(0.0, f32::max);
        let per_row = ((ui.available_width() + HOLD_GAP) / (button_w + HOLD_GAP))
            .floor()
            .max(1.0) as usize;
        ui.vertical(|ui| {
            ui.spacing_mut().item_spacing.y = HOLD_GAP;
            for row in Letter::ALL.chunks(per_row) {
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = HOLD_GAP;
                    for &letter in row {
                        let held = self.holding == Some(letter);
                        let lit = held && commanded == Some(letter);
                        let ink = if lit { t.acc_ink } else { t.tx };
                        let text = RichText::new(label(letter)).font(font.clone()).color(ink);
                        // Anche il trascinamento: una pressione lunga resta del pulsante
                        // e non passa allo scorrimento della pagina.
                        let button = Button::new(text)
                            .wrap_mode(TextWrapMode::Extend)
                            .min_size(vec2(button_w, 32.0))
                            .sense(egui::Sense::click_and_drag());
                        let button = if lit { button.fill(t.acc) } else { button };
                        // Un id fisso per lettera, che non dipende da quello che la
                        // pagina disegna prima: il pulsante tenuto resta lo stesso anche
                        // se sopra cambiasse qualcosa, altrimenti egui lo crederebbe
                        // lasciato.
                        let scope = egui::Id::NULL.with(("motori, tieni premuto", letter.name()));
                        let response = ui
                            .scope_builder(UiBuilder::new().scope_id(scope), |ui| {
                                ui.add_enabled(blocked.is_none() || held, button)
                            })
                            .inner;
                        unfocus(&response);
                        // Il motore gira solo con il bottone giù dentro il pulsante dove
                        // sta adesso: se un avviso, la fascia d'allarme o lo scorrimento
                        // lo portano via da sotto un puntatore fermo, si ferma subito e
                        // la pagina lo dice (`shifted`).
                        let inside = response.contains_pointer();
                        if primary_down
                            && pointer_in
                            && response.is_pointer_button_down_on()
                            && inside
                        {
                            down_on = Some(letter);
                        } else if held && primary_down && pointer_in && still && !inside {
                            moved_away = true;
                        }
                    }
                });
            }
        });
        match (self.holding, down_on) {
            (Some(held), now) if now != Some(held) => {
                self.holding = None;
                self.shifted = moved_away;
                ui.ctx().request_repaint();
                out.requests.push(MotorRequest::Release);
            }
            (None, Some(letter)) if blocked.is_none() && pressed_now => {
                self.holding = Some(letter);
                self.shifted = false;
                out.requests.push(MotorRequest::Hold {
                    letter,
                    throttle_pct: self.throttle_pct,
                });
                out.start = true;
            }
            _ => {}
        }
    }
}

/// Come va la sequenza, sopra il suo pulsante.
pub fn sequence_text() -> String {
    format!(
        "Sequenza: A, B, C e D uno alla volta; ogni motore gira finché rispondi alla domanda \
         sul verso, al più {} s, poi parte il dopo. STOP, un tasto o la barra spaziatrice \
         fermano tutto. Il comando dura {} s e G-Controller lo rinnova: se si chiude o il \
         collegamento cade, il motore si ferma da solo.",
        ANSWER_WAIT.as_secs(),
        num(Some(f64::from(HOLD_TIMEOUT_S)), 0)
    )
}

/// Il Quad X nell'altezza riservata al modo `mode` (`quad::reserved_height`).
/// `true` se l'altezza riservata del disegno sta nell'altezza visibile del corpo
/// della pagina (sopra la barra dello STOP) e il disegno c'è intero: solo allora
/// una prova può partire. L'anello magenta sulla lettera `asked`. Quando
/// l'altezza riservata non sta nella parte visibile, sopra il disegno c'è il
/// motivo in parole (`WINDOW_TOO_SMALL`): nella vista, non solo sotto i comandi
/// spenti, che il disegno spinge fuori.
pub(super) fn quad_panel(
    ui: &mut Ui,
    t: &Tokens,
    b: &Body,
    mode: OutputMode,
    asked: Option<Letter>,
) -> bool {
    let s = b.snap;
    widgets::titled_panel(
        ui,
        t,
        "Motori visti dall'alto",
        "uscite da SERVO_OUTPUT_RAW",
        |_| {},
        |ui| {
            let mut drawn = false;
            widgets::panel_body(ui, 14, |ui| {
                let width = ui.available_width();
                let reserved = reserved_height(ui.painter(), width, &s.map, mode, t);
                let height = if reserved.is_finite() {
                    reserved
                } else {
                    MIN_SIZE.y
                };
                let fits = reserved.is_finite() && reserved <= b.viewport_h;
                if !fits {
                    ui.horizontal_top(|ui| {
                        ui.spacing_mut().item_spacing.x = 8.0;
                        widgets::icon(ui, Icon::Alert, 14.0, t.warn);
                        ui.add(
                            egui::Label::new(
                                RichText::new(WINDOW_TOO_SMALL)
                                    .font(Face::Semibold.font(13.0))
                                    .color(t.tx),
                            )
                            .wrap(),
                        );
                    });
                }
                let (rect, _) = ui.allocate_exact_size(vec2(width, height), egui::Sense::hover());
                let outputs = match s.servo {
                    Some((values, at)) => LiveOutputs::Received {
                        values,
                        age: b.now.saturating_duration_since(at),
                    },
                    None => LiveOutputs::Missing,
                };
                let scene = QuadScene {
                    map: &s.map,
                    outputs,
                    pwm_min: s.pwm_min,
                    pwm_max: s.pwm_max,
                    mode,
                    asked,
                };
                let outcome = draw_quad(ui.painter(), rect, &scene, t);
                drawn = outcome == QuadOutcome::Drawn && fits;
            });
            drawn
        },
    )
}

/// Con i parametri RC che non passano il controllo del firmware la prova va in
/// modo PWM (decisione 7): la riga dice perché e con quanti µs.
pub fn pwm_mode_text(s: &MotorSnapshot, throttle_pct: f32) -> Option<String> {
    let setup = s.setup.as_ref().ok().filter(|setup| !setup.percent_ok)?;
    let RcCheck::Refused(reasons) = &s.rc else {
        return None;
    };
    let pwm = percent_to_pwm(throttle_pct, setup.pwm_min, setup.pwm_max)
        .map_or_else(|| MISSING.to_string(), |p| p.to_string());
    Some(format!(
        "Parametri RC non validi per la percentuale ({}): la prova usa il modo PWM con {pwm} µs; \
         li accorda la pagina del joypad",
        reasons.join(", ")
    ))
}

/// Il rifiuto da mostrare sotto i comandi: l'ultimo dopo l'ultimo avvio della
/// pagina. `NotActive` no: è un `Release` arrivato a prova già finita.
pub fn refusal_since(s: &MotorSnapshot, since: Option<Instant>) -> Option<&CalError> {
    let since = since?;
    s.refusals
        .iter()
        .rev()
        .filter(|r| r.at >= since)
        .map(|r| &r.error)
        .find(|e| **e != CalError::NotActive)
}
