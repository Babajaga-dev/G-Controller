//! La scheda «Prova del sonno» della pagina del joypad: la guida, un passo alla volta,
//! delle misure sul Pro Controller che si spegne da fermo in Bluetooth
//! (`Docs/Joypad_Sicurezza.md`, «Prova del sonno»). La logica sta in [`guide`]; qui il disegno, il
//! giro (`SleepTab::watch`, anche con la pagina nascosta) e il riepilogo negli appunti o in
//! un file.
//!
//! La guida non manda niente alla scheda e va solo con il joypad non attivato e la scheda
//! non armata. La micro-vibrazione passa dalla richiesta di vibrazione che il lettore del
//! joypad ha già (`PadSlot::rumble`), solo nel passo della vibrazione.

use std::io;
use std::path::{Path, PathBuf};
use std::time::Instant;

use eframe::egui::{Label, RichText, Ui};
use gc_core::pilot::config::PadStore;
use gc_core::pilot::input::PadSlot;
use gc_core::pilot::runtime::PilotStatus;
use gc_core::pilot::PadBus;

use crate::calib_ui;
use crate::fmt::MISSING;
use crate::theme::{Face, Tokens};
use crate::widgets::{self, Icon, PANEL_GAP};

pub(crate) mod guide;

use guide::{
    answer_text, bus_text, duration_text, report, seen, step_name, timed_text, Answer, Back, Guide,
    Lights, Seen, Step, MICRO, MICRO_FOR, PERIODS,
};

/// Il titolo del pannello.
pub const TITLE: &str = "Prova del sonno";
pub const NEXT: &str = "Avanti";
pub const PREV: &str = "Indietro";
pub const SKIP: &str = "Salta questa prova";
pub const RESTART: &str = "Ricomincia";
pub const REDO: &str = "Rifai la misura";
pub const COPY: &str = "Copia i risultati";
pub const SAVE: &str = "Salva in un file";
pub const YES: &str = "Sì, la sento";
pub const NO: &str = "No, non la sento";
/// Perché «Avanti» è spento.
const NO_ANSWER: &str = "manca la risposta di questo passo";
/// Perché «È tornato da solo» è spento.
const NOT_BACK: &str = "il joypad non risulta ancora tornato";
/// Perché la scelta del periodo è spenta.
const BUSY: &str = "c'è una misura in corso o una domanda aperta";
/// Il motivo del salvataggio senza cartella dei dati.
const NO_DIR: &str = "cartella dei dati non disponibile (APPDATA non impostata)";

/// Quello che la scheda chiede al guscio dopo il disegno.
#[derive(Debug, Clone, PartialEq)]
pub enum Out {
    Copy(String),
    Save(String),
}

#[derive(Default)]
pub struct SleepTab {
    guide: Guide,
    /// L'esito dell'ultimo salvataggio: il file, o il motivo.
    saved: Option<Result<PathBuf, String>>,
}

impl SleepTab {
    pub fn new() -> Self {
        Self::default()
    }

    /// Il giro, anche con la pagina nascosta: segue il joypad e, nel passo della
    /// vibrazione, chiede la micro-vibrazione al lettore.
    pub fn watch(&mut self, s: &PilotStatus, slot: &PadSlot, now: Instant) {
        if self.guide.tick(&seen(s, now)) {
            slot.rumble(MICRO, MICRO, MICRO_FOR);
        }
    }

    /// Una misura sta andando: il guscio fa girare la pagina anche a icona.
    pub fn measuring(&self) -> bool {
        self.guide.measuring()
    }

    pub fn ui(&mut self, ui: &mut Ui, t: &Tokens, s: &PilotStatus, now: Instant) {
        match self.draw(ui, t, &seen(s, now)) {
            Some(Out::Copy(text)) => ui.ctx().copy_text(text),
            Some(Out::Save(text)) => {
                let stamp = chrono::Local::now().format("%Y-%m-%d-%H%M%S").to_string();
                self.saved = Some(match PadStore::default_dir() {
                    Some(dir) => save_in(&dir, &stamp, &text).map_err(|e| e.to_string()),
                    None => Err(NO_DIR.to_string()),
                });
            }
            None => {}
        }
    }

    /// Il disegno del passo con quello che si vede del joypad.
    pub fn draw(&mut self, ui: &mut Ui, t: &Tokens, s: &Seen) -> Option<Out> {
        let step = self.guide.step();
        let note = format!("Passo {} di {}", step.index() + 1, Step::ALL.len());
        let mut out = None;
        widgets::titled_panel(
            ui,
            t,
            TITLE,
            &note,
            |_| {},
            |ui| {
                widgets::panel_body(ui, 16, |ui| {
                    ui.spacing_mut().item_spacing.y = 8.0;
                    if let Some(why) = s.blocked {
                        let text = format!("Guida ferma: {why}.");
                        widgets::notice(ui, t, t.warn, Icon::Alert, &text, false);
                    } else if let Some(why) = self.guide.stopped {
                        let text = format!("Misura interrotta: {why}. Si rifà da capo.");
                        widgets::notice(ui, t, t.warn, Icon::Alert, &text, false);
                    }
                    let (title, action, done) = texts(step);
                    heading(ui, t, title);
                    body(ui, t, action);
                    if !done.is_empty() {
                        note_line(ui, t, &format!("Finita quando: {done}"));
                    }
                    out = self.step_ui(ui, t, s);
                    ui.add_space(PANEL_GAP);
                    self.nav(ui, t);
                });
            },
        );
        out
    }

    /// Lo stato e le risposte del passo.
    fn step_ui(&mut self, ui: &mut Ui, t: &Tokens, s: &Seen) -> Option<Out> {
        let g = &mut self.guide;
        let step = g.step();
        match step {
            Step::Connect => match g.answer(step) {
                Some(Answer::Pad { bus, .. }) => {
                    let wireless = *bus == PadBus::Wireless;
                    done(ui, t, &format!("Fatto: {}.", answer_text(g.answer(step))));
                    if !wireless {
                        note_line(
                            ui,
                            t,
                            "Non risulta in Bluetooth: la prova riguarda il Bluetooth, ma puoi andare avanti.",
                        );
                    }
                }
                _ => note_line(ui, t, "Il joypad scelto non c'è ancora."),
            },
            Step::LightsBefore | Step::LightsAfter => {
                for l in Lights::ALL {
                    let chosen = g.answer(step) == Some(&Answer::Lights(l));
                    if calib_ui::action_button(ui, t, l.text(), None, chosen, None) {
                        g.lights(l);
                    }
                }
            }
            Step::Idle | Step::Cable => {
                if let Some(Answer::Timed(x)) = g.answer(step) {
                    done(ui, t, &format!("Fatto: {}.", timed_text(*x)));
                    if calib_ui::action_button(ui, t, REDO, None, false, None) {
                        g.redo();
                    }
                } else {
                    clock(ui, t, g, s);
                }
            }
            Step::Return => {
                let state = if g.came_back() {
                    "Fatto: il joypad è tornato."
                } else if s.present {
                    "Il joypad risulta collegato."
                } else {
                    "Il joypad non c'è."
                };
                note_line(ui, t, state);
                for b in [Back::Woke, Back::Repair, Back::Never] {
                    let chosen = g.answer(step) == Some(&Answer::Back(b));
                    let off = (b == Back::Woke && !g.came_back()).then_some(NOT_BACK);
                    if calib_ui::action_button(ui, t, b.text(), None, chosen, off) {
                        g.back(b);
                    }
                }
            }
            Step::Rumble => rumble_ui(ui, t, g, s),
            Step::Summary => {
                for x in Step::ALL.iter().filter(|x| **x != Step::Summary) {
                    pair(ui, t, step_name(*x), &answer_text(g.answer(*x)));
                }
                let text = report(g, &crate::pages::joypad::ui::today());
                if calib_ui::action_button(ui, t, COPY, None, true, None) {
                    return Some(Out::Copy(text));
                }
                if calib_ui::action_button(ui, t, SAVE, None, false, None) {
                    return Some(Out::Save(text));
                }
                match &self.saved {
                    Some(Ok(p)) => note_line(ui, t, &format!("Salvato in {}", p.display())),
                    Some(Err(e)) => note_line(ui, t, &format!("Non salvato: {e}")),
                    None => {}
                }
            }
        }
        None
    }

    /// Indietro, Avanti, Salta, Ricomincia.
    fn nav(&mut self, ui: &mut Ui, t: &Tokens) {
        let g = &mut self.guide;
        let step = g.step();
        if step != Step::Summary {
            let off = (!g.can_next()).then_some(NO_ANSWER);
            if calib_ui::action_button(ui, t, NEXT, None, true, off) {
                g.next();
            }
        }
        if step != Step::Connect && calib_ui::action_button(ui, t, PREV, None, false, None) {
            g.back_step();
        }
        if step != Step::Summary && calib_ui::action_button(ui, t, SKIP, None, false, None) {
            g.skip();
        }
        if step != Step::Connect && calib_ui::action_button(ui, t, RESTART, None, false, None) {
            g.restart();
            self.saved = None;
        }
    }
}

/// Il titolo, l'azione e «finita quando» di ogni passo.
fn texts(step: Step) -> (&'static str, &'static str, &'static str) {
    match step {
        Step::Connect => (
            "Il joypad",
            "Collega il Pro Controller in Bluetooth e sceglilo come joypad dell'app.",
            "l'app lo vede: se ne accorge da sola.",
        ),
        Step::LightsBefore => (
            "Le luci, prima",
            "Guarda le quattro luci in basso sul joypad.",
            "hai scelto come sono.",
        ),
        Step::Idle => (
            "Da fermo",
            "Posa il joypad e non toccarlo. Il cronometro parte da solo e riparte se lo tocchi.",
            "il joypad si spegne, o dopo 40 min.",
        ),
        Step::LightsAfter => (
            "Le luci, dopo",
            "Guarda di nuovo le quattro luci.",
            "hai scelto come sono.",
        ),
        Step::Return => (
            "Il ritorno",
            "Premi un pulsante del joypad e aspetta una ventina di secondi.",
            "il joypad torna, o hai scelto che cosa succede.",
        ),
        Step::Rumble => (
            "La micro-vibrazione",
            "Scegli ogni quanto mandarla, poi posa il joypad e non toccarlo. Si può rifare con un altro periodo.",
            "il joypad si spegne o passa il tempo, e hai detto se la senti in mano.",
        ),
        Step::Cable => (
            "Il cavo",
            "Collega il joypad al PC con il cavo USB-C e premi HOME. Col cavo il PC lo vede come un altro joypad: sceglilo come joypad dell'app, poi posalo e non toccarlo.",
            "il joypad si spegne o passa il tempo.",
        ),
        Step::Summary => (
            "Riepilogo",
            "Ecco tutte le risposte e i tempi.",
            "",
        ),
    }
}

/// Il cronometro di una misura da fermo, o che cosa manca per farlo partire.
fn clock(ui: &mut Ui, t: &Tokens, g: &Guide, s: &Seen) {
    match g.watch() {
        Some(w) => {
            let mut text = format!(
                "Fermo da {} (al più {}).",
                duration_text(w.still(s.now)),
                duration_text(w.limit)
            );
            if w.touches > 0 {
                text.push_str(&format!(
                    " Toccato {} volte: il cronometro è ripartito.",
                    w.touches
                ));
            }
            if let Some(p) = w.period() {
                text.push_str(&format!(
                    " Micro-vibrazioni mandate: {} (ogni {}).",
                    w.sent,
                    duration_text(p)
                ));
            }
            note_line(ui, t, &text);
        }
        None => note_line(ui, t, &waiting_text(g.step(), s)),
    }
}

/// Che cosa manca perché il cronometro parta.
fn waiting_text(step: Step, s: &Seen) -> String {
    if step == Step::Cable && s.bus != Some(PadBus::Wired) {
        let now = if s.present {
            format!("Il joypad scelto è in {}", s.bus.map_or(MISSING, bus_text))
        } else {
            "Il joypad scelto non c'è".to_string()
        };
        format!("{now}: col cavo il PC lo vede come un altro joypad, scegli quello via cavo.")
    } else if !s.present {
        "Il joypad non c'è: accendilo con un pulsante.".to_string()
    } else {
        "Lascia il joypad: il cronometro parte appena è fermo.".to_string()
    }
}

/// Il passo della micro-vibrazione: le misure fatte, la domanda aperta, il periodo.
fn rumble_ui(ui: &mut Ui, t: &Tokens, g: &mut Guide, s: &Seen) {
    for r in g.runs() {
        let felt = match r.felt {
            Some(true) => ", la senti",
            Some(false) => ", non la senti",
            None => "",
        };
        let text = format!(
            "Ogni {}: {}, {} mandate{felt}.",
            duration_text(r.period),
            timed_text(r.timed),
            r.sent
        );
        done(ui, t, &text);
    }
    if g.unanswered_felt().is_some() {
        body(ui, t, "La senti in mano?");
        if calib_ui::action_button(ui, t, YES, None, false, None) {
            g.felt(true);
        }
        if calib_ui::action_button(ui, t, NO, None, false, None) {
            g.felt(false);
        }
        return;
    }
    if g.measuring() || g.period().is_some() {
        clock(ui, t, g, s);
    }
    let busy = (g.measuring()).then_some(BUSY);
    for p in PERIODS {
        let chosen = g.period() == Some(std::time::Duration::from_secs(p));
        let label = format!("Ogni {p} s");
        if calib_ui::action_button(ui, t, &label, None, chosen, busy) {
            g.choose_period(p);
        }
    }
}

/// Scrive il riepilogo in `dir`, con l'ora nel nome; il file scritto.
pub fn save_in(dir: &Path, stamp: &str, text: &str) -> io::Result<PathBuf> {
    std::fs::create_dir_all(dir)?;
    let path = dir.join(format!("prova-del-sonno-{stamp}.txt"));
    std::fs::write(&path, text)?;
    Ok(path)
}

fn heading(ui: &mut Ui, t: &Tokens, text: &str) {
    ui.add(
        Label::new(
            RichText::new(text)
                .font(Face::Semibold.font(15.0))
                .color(t.tx),
        )
        .wrap(),
    );
}

fn body(ui: &mut Ui, t: &Tokens, text: &str) {
    ui.add(Label::new(RichText::new(text).font(Face::Body.font(13.0)).color(t.tx)).wrap());
}

fn note_line(ui: &mut Ui, t: &Tokens, text: &str) {
    ui.add(Label::new(RichText::new(text).font(Face::Body.font(12.5)).color(t.tx2)).wrap());
}

/// Un esito, con l'icona e le parole (mai il solo colore).
fn done(ui: &mut Ui, t: &Tokens, text: &str) {
    ui.horizontal_top(|ui| {
        ui.spacing_mut().item_spacing.x = 8.0;
        widgets::icon(ui, Icon::Check, 14.0, t.ok);
        ui.add(Label::new(RichText::new(text).font(Face::Body.font(13.0)).color(t.tx)).wrap());
    });
}

fn pair(ui: &mut Ui, t: &Tokens, name: &str, value: &str) {
    ui.add(
        Label::new(
            RichText::new(format!("{name}: {value}"))
                .font(Face::Body.font(12.5))
                .color(t.tx),
        )
        .wrap(),
    );
}

#[cfg(test)]
mod tests;
