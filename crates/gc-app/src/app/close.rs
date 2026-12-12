//! La chiusura di G-Controller con il flusso del joypad attivo e la scheda armata o di
//! stato ignoto. Chiudere ferma MANUAL_CONTROL: la scheda tiene le ultime levette fino al
//! suo `RC_FS_TIMEOUT` e poi fa il suo failsafe, senza la procedura del joypad (Loiter,
//! ripiego), che Joypad_Sicurezza.md vieta di saltare in silenzio («il flusso non si
//! ferma mai mentre la scheda è armata»). Il guscio annulla la richiesta di chiusura e
//! chiede, a parole, con «Chiudi comunque» (sotto la guardia del clic) e «Resta». La
//! finestra sta sotto la fascia d'allarme (`dialog_room`), che resta usabile. Con la
//! scheda disarmata la chiusura è immediata.

use eframe::egui::{self, vec2, Align2, Label, RichText, ScrollArea, ViewportCommand};
use gc_core::checks::ParamLookup;
use gc_core::pilot::runtime::PilotStatus;

use crate::banner::ClickGuard;
use crate::calib_ui;
use crate::fmt;
use crate::theme::{Face, Tokens};
use crate::widgets::ShowSettled;

pub(crate) const CLOSE_TITLE: &str = "Chiudere G-Controller?";
pub(crate) const CLOSE_ANYWAY: &str = "Chiudi comunque";
pub(crate) const STAY: &str = "Resta";
const KEY_CLOSE: &str = "chiudi-comunque";
/// Quanto la finestra aggiunge in altezza alle parole: la barra del titolo, i margini e la
/// riga dei pulsanti. Le parole scorrono quando sotto la fascia non c'è posto.
const WINDOW_CHROME: f32 = 120.0;

/// L'area della finestra della domanda.
pub(crate) fn area_id() -> egui::Id {
    egui::Id::NULL.with("chiusura-con-il-joypad")
}

/// La chiusura va chiesta: il joypad è attivato (il flusso va) e la scheda non risulta
/// disarmata. Lo stato ignoto vale come armata, come nel supervisore.
pub(crate) fn must_ask(s: &PilotStatus) -> bool {
    s.activation.is_some() && s.armed != Some(false)
}

/// I parametri della scheda che decidono cosa fa quando il flusso si ferma, letti dalla
/// GCS: `None` non letto, in dubbio o scollegato.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub(crate) struct BoardFailsafe {
    pub(crate) rc_timeout: Option<f32>,
    pub(crate) thr: Option<f32>,
    pub(crate) gcs_timeout: Option<f32>,
    pub(crate) gcs: Option<f32>,
    pub(crate) options: Option<f32>,
}

/// Il bit di `FS_OPTIONS` «Continue if in pilot controlled modes on GCS failsafe»
/// (ArduCopter, Parameters.cpp su master).
const FS_OPTIONS_PILOT_CONTINUES: u32 = 1 << 4;

impl BoardFailsafe {
    pub(crate) fn read(p: &dyn ParamLookup) -> BoardFailsafe {
        BoardFailsafe {
            rc_timeout: p.value("RC_FS_TIMEOUT"),
            thr: p.value("FS_THR_ENABLE"),
            gcs_timeout: p.value("FS_GCS_TIMEOUT"),
            gcs: p.value("FS_GCS_ENABLE"),
            options: p.value("FS_OPTIONS"),
        }
    }

    /// Cosa succede chiudendo, a parole: i due failsafe della scheda con i loro tempi e
    /// le loro azioni, «—» per quello che non si sa.
    pub(crate) fn words(&self) -> String {
        let secs = |v: Option<f32>| fmt::with_unit(v.map(f64::from), 1, "s");
        let gcs = action(self.gcs, gcs_action, "FS_GCS_ENABLE");
        let pilot = match (self.gcs, self.options) {
            (Some(0.0), _) => "",
            (_, Some(o)) if o >= 0.0 && (o as u32) & FS_OPTIONS_PILOT_CONTINUES != 0 => {
                ", ma non nei modi del pilota come AltHold e Loiter (FS_OPTIONS bit 4)"
            }
            (_, Some(_)) => "",
            (_, None) => ", forse non nei modi del pilota (FS_OPTIONS —)",
        };
        format!(
            "Il joypad è attivato e la scheda risulta armata o di stato ignoto. Chiudendo, \
             le levette smettono di arrivare e la procedura del joypad (Loiter, ripiego) \
             non parte: decide la scheda da sola. Failsafe radio dopo {}: {}. Failsafe GCS \
             dopo {}: {gcs}{pilot}.",
            secs(self.rc_timeout),
            action(self.thr, thr_action, "FS_THR_ENABLE"),
            secs(self.gcs_timeout),
        )
    }
}

/// L'azione del valore `v` del parametro `name`, «—» se non letto.
fn action(v: Option<f32>, meaning: fn(i32) -> Option<&'static str>, name: &str) -> String {
    match v {
        None => fmt::MISSING.to_string(),
        Some(v) => match (v.fract() == 0.0).then(|| meaning(v as i32)).flatten() {
            Some(m) => m.to_string(),
            None => format!("{name} {v}, azione non nota"),
        },
    }
}

/// `FS_THR_ENABLE` (ArduCopter, Parameters.cpp su master).
fn thr_action(v: i32) -> Option<&'static str> {
    Some(match v {
        0 => "nessuno, è spento (FS_THR_ENABLE 0)",
        1 => "RTL",
        3 => "Land",
        4 => "SmartRTL o RTL",
        5 => "SmartRTL o Land",
        6 => "Auto da DO_LAND_START o RTL",
        7 => "Brake o Land",
        _ => return None,
    })
}

/// `FS_GCS_ENABLE` (ArduCopter, Parameters.cpp su master).
fn gcs_action(v: i32) -> Option<&'static str> {
    Some(match v {
        0 => "nessuno, è spento (FS_GCS_ENABLE 0)",
        1 => "RTL",
        3 => "SmartRTL o RTL",
        4 => "SmartRTL o Land",
        5 => "Land",
        6 => "Auto da DO_LAND_START o RTL",
        7 => "Brake o Land",
        _ => return None,
    })
}

/// La domanda della chiusura, fra un giro e l'altro.
#[derive(Default)]
pub(crate) struct CloseAsk {
    /// La domanda è aperta.
    pub(crate) open: bool,
    /// «Chiudi comunque» premuto: la prossima richiesta di chiusura passa.
    pub(crate) confirmed: bool,
    guard: ClickGuard,
}

impl CloseAsk {
    /// A ogni giro, da `App::logic`: con il flusso attivo e la scheda non disarmata una
    /// richiesta di chiusura (non confermata) è annullata e apre la domanda; senza, la
    /// domanda si chiude e la chiusura passa. A finestra ridotta a icona o coperta eframe
    /// 0.37 chiama solo `App::logic` (`update_logic_only` di `native/epi_integration.rs`),
    /// che deve annullare lui la chiusura, e nessuno vedrebbe la domanda: la finestra torna
    /// davanti, e la domanda si disegna al primo giro visibile (n6-2 della ri-revisione 6
    /// del task 25). A finestra visibile niente si sposta.
    pub(crate) fn follow(&mut self, ctx: &egui::Context, s: &PilotStatus) {
        if !must_ask(s) {
            self.open = false;
            return;
        }
        if !self.confirmed && ctx.input(|i| i.viewport().close_requested()) {
            ctx.send_viewport_cmd(ViewportCommand::CancelClose);
            let (hidden, minimized) = ctx.input(|i| {
                let v = i.viewport();
                (v.visible() == Some(false), v.minimized == Some(true))
            });
            if hidden {
                if minimized {
                    ctx.send_viewport_cmd(ViewportCommand::Minimized(false));
                }
                ctx.send_viewport_cmd(ViewportCommand::Focus);
            }
            if !self.open {
                // Una domanda nuova: i suoi pulsanti compaiono adesso, anche sotto il
                // puntatore fermo, e la guardia non ricorda i posti della domanda di prima.
                self.guard = ClickGuard::default();
            }
            self.open = true;
        }
    }

    /// La finestra della domanda, se è aperta, con i parametri `facts`.
    pub(crate) fn show(&mut self, ctx: &egui::Context, t: &Tokens, facts: &BoardFailsafe) {
        if !self.open {
            return;
        }
        let room = crate::app::dialog_room(ctx);
        let width = 460.0f32.min((room.width() - 40.0).max(240.0));
        let title = RichText::new(CLOSE_TITLE)
            .font(Face::Semibold.font(15.5))
            .color(t.tx);
        let mut close = false;
        let mut stay = false;
        egui::Window::new(title)
            .id(area_id())
            .collapsible(false)
            .resizable(false)
            .pivot(Align2::CENTER_CENTER)
            .default_pos(room.center())
            .constrain_to(room)
            .min_width(width)
            .max_width(width)
            .show(ctx, |ui| {
                self.guard.begin(ui);
                ScrollArea::vertical()
                    .id_salt("chiusura-parole")
                    .auto_shrink([false, true])
                    .min_scrolled_height(0.0)
                    .max_height((room.height() - WINDOW_CHROME).max(0.0))
                    .show_settled(ui, |ui| {
                        ui.add(
                            Label::new(
                                RichText::new(facts.words())
                                    .font(Face::Body.font(13.0))
                                    .color(t.tx2),
                            )
                            .wrap(),
                        );
                    });
                ui.add_space(8.0);
                ui.spacing_mut().item_spacing = vec2(8.0, 6.0);
                // Su una riga, «Resta» per primo: le parole di un clic scartato su «Chiudi
                // comunque» vanno in fondo alla riga.
                ui.horizontal(|ui| {
                    stay = calib_ui::action_button(ui, t, STAY, None, true, None);
                    let key = (&mut self.guard, KEY_CLOSE);
                    close = calib_ui::guarded_button(ui, t, key, CLOSE_ANYWAY, None, false, None);
                });
            });
        if close {
            self.open = false;
            self.confirmed = true;
            ctx.send_viewport_cmd(ViewportCommand::Close);
        } else if stay {
            self.open = false;
        }
    }
}

#[cfg(test)]
mod tests {
    use std::collections::HashMap;

    use super::*;

    fn facts(list: &[(&str, f32)]) -> BoardFailsafe {
        let map: HashMap<String, f32> = list.iter().map(|(n, v)| (n.to_string(), *v)).collect();
        BoardFailsafe::read(&map)
    }

    /// Le parole dicono i due failsafe dai parametri letti, «—» per quelli non letti.
    #[test]
    fn the_words_say_the_board_failsafes_from_the_parameters() {
        let all = facts(&[
            ("RC_FS_TIMEOUT", 1.0),
            ("FS_THR_ENABLE", 1.0),
            ("FS_GCS_TIMEOUT", 5.0),
            ("FS_GCS_ENABLE", 5.0),
            ("FS_OPTIONS", 16.0),
        ]);
        let w = all.words();
        assert!(w.contains("Failsafe radio dopo 1,0 s: RTL."), "{w}");
        assert!(
            w.contains("Failsafe GCS dopo 5,0 s: Land, ma non nei modi del pilota"),
            "{w}"
        );
        let w = facts(&[("FS_OPTIONS", 0.0), ("FS_GCS_ENABLE", 1.0)]).words();
        assert!(w.contains("Failsafe GCS dopo —: RTL."), "{w}");
        let w = facts(&[("FS_THR_ENABLE", 0.0), ("FS_GCS_ENABLE", 0.0)]).words();
        assert!(w.contains("nessuno, è spento (FS_THR_ENABLE 0)"), "{w}");
        assert!(w.ends_with("nessuno, è spento (FS_GCS_ENABLE 0)."), "{w}");
        let w = BoardFailsafe::default().words();
        assert!(w.contains("Failsafe radio dopo —: —."), "{w}");
        assert!(w.contains("Failsafe GCS dopo —: —, forse"), "{w}");
        let w = facts(&[("FS_THR_ENABLE", 2.0)]).words();
        assert!(w.contains("FS_THR_ENABLE 2, azione non nota"), "{w}");
    }

    #[test]
    fn only_an_active_joypad_on_a_board_not_disarmed_asks() {
        let mut s = crate::banner::tests::quiet();
        for (activation, armed, ask) in [
            (Some(gc_core::pilot::Activation::Flight), Some(true), true),
            (Some(gc_core::pilot::Activation::Flight), None, true),
            (Some(gc_core::pilot::Activation::Flight), Some(false), false),
            (None, Some(true), false),
        ] {
            s.activation = activation;
            s.armed = armed;
            assert_eq!(must_ask(&s), ask, "{activation:?} {armed:?}");
        }
    }
}
