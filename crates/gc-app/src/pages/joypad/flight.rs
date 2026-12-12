//! La scheda «Volo» della pagina del joypad: i controlli prima del volo, l'attivazione,
//! la conferma del Wi-Fi del Pi, la configurazione che non si carica e, a lato, il
//! joypad scelto, i comandi mandati, l'ultimo testo della scheda e gli avvisi.
//!
//! I pulsanti di emergenza (RTL, Land, Loiter, «Spegni i motori») stanno nella fascia
//! d'allarme del guscio, in tutte le pagine: qui non si ripetono.

use std::path::PathBuf;

use eframe::egui::{self, Color32, ComboBox, Label, Layout, RichText, Ui};
use gc_core::link::CommandRecord;
use gc_core::pilot::config::{ConfigError, InstallFacts};
use gc_core::pilot::runtime::{PilotHandle, PilotStatus};
use gc_core::pilot::safety::ArmedEntry;
use gc_core::pilot::{
    Activation, AuxPosition, CommandResult, Intent, PadBattery, PadBus, PadHealth, PadInfo,
    VehicleCommand, BATTERY_ALARM, BATTERY_ARM_MIN, GUIDED_MODE,
};

use super::activation::{self, Activator, Press, Step};
use super::ui::{self as jui, Columns};
use super::JoypadView;
use crate::banner::ClickGuard;
use crate::calib_ui::{self, TagKind};
use crate::fmt::{self, MISSING};
use crate::pages::{Handoff, PageCx};
use crate::theme::{Face, Tokens};
use crate::widgets::{self, Icon, PANEL_GAP};

/// Gli ultimi comandi mostrati.
pub const COMMANDS_SHOWN: usize = 5;
/// Gli avvisi del supervisore mostrati: gli ultimi tanti.
pub const NOTICES_SHOWN: usize = 5;

/// Il menu dei joypad.
pub const PAD_MENU: &str = "Scegli il joypad";
/// L'altezza massima del menu dei joypad.
const MENU_HEIGHT: f32 = 320.0;

/// Il testo del pulsante della conferma del Wi-Fi del Pi (controllo 11).
pub const WIFI_BUTTON: &str =
    "Ho spento il risparmio energetico del Wi-Fi sul Pi (wifi.powersave = 2)";
/// Il pulsante della configurazione illeggibile e la sua conferma.
pub const RESET_BUTTON: &str = "Riparti dai valori predefiniti";
pub const RESET_QUESTION: &str =
    "Il file guasto si conserva in una copia; la prova al banco va rifatta";
pub const RESET_YES: &str = "Riparti";
pub const CANCEL: &str = "Annulla";
pub const ACTIVATE: &str = "Attiva il joypad";
pub const DEACTIVATE: &str = "Disattiva";
/// La domanda di «Attiva il joypad» quando l'attivazione ha un effetto
/// (`PilotStatus::activate_effect`, scritto sopra il pulsante), e il suo sì.
pub const ACTIVATE_QUESTION: &str = "Attivare il joypad con l'effetto scritto sopra?";
pub const ACTIVATE_YES: &str = "Sì, attiva";
/// La prova al banco non valida, nella colonna del joypad: consigliata, non obbligatoria.
pub const BENCH_ADVISED: &str = "Consigliata prima del primo volo, da fare";
/// Il pulsante accanto alla prova da fare: apre la scheda «Prova al banco».
pub const OPEN_BENCH: &str = "Apri la prova al banco";
/// Il passaggio dall'attivazione per la prova al banco a quella per il volo: «Disattiva» e
/// poi «Attiva il joypad», gli stessi intenti dei due pulsanti, uno dopo l'altro.
pub const SWITCH_TO_FLIGHT: &str = "Passa all'attivazione per il volo";

/// L'attivazione a parole: per cosa è attivato il joypad, o che non lo è.
pub fn activation_words(a: Option<Activation>) -> &'static str {
    match a {
        None => "Joypad non attivato",
        Some(Activation::Bench) => "Joypad attivato per la prova al banco (non per il volo)",
        Some(Activation::Flight) => "Joypad attivato per il volo",
    }
}

/// Le chiavi della guardia dei pulsanti che fanno.
const KEY_ACTIVATE: &str = "attiva";
const KEY_ACTIVATE_YES: &str = "attiva-sì";
const KEY_DEACTIVATE: &str = "disattiva";
const KEY_SWITCH: &str = "passa-al-volo";
const KEY_RESET: &str = "riparti";
const KEY_WIFI: &str = "wifi";

/// Le uscite della scheda verso il runtime del pilota. `PilotHandle` le fa davvero; le
/// prove le annotano.
pub trait Controls {
    fn send(&self, i: Intent);
    fn select_pad(&self, guid: Option<String>);
    fn reset_config(&self) -> Result<Option<PathBuf>, ConfigError>;
    fn install(&self) -> Result<InstallFacts, ConfigError>;
    fn confirm_pi_wifi(&self, date: &str) -> Result<(), ConfigError>;
}

impl Controls for PilotHandle {
    fn send(&self, i: Intent) {
        PilotHandle::send(self, i);
    }
    fn select_pad(&self, guid: Option<String>) {
        PilotHandle::select_pad(self, guid);
    }
    fn reset_config(&self) -> Result<Option<PathBuf>, ConfigError> {
        PilotHandle::reset_config(self)
    }
    fn install(&self) -> Result<InstallFacts, ConfigError> {
        PilotHandle::install(self)
    }
    fn confirm_pi_wifi(&self, date: &str) -> Result<(), ConfigError> {
        PilotHandle::confirm_pi_wifi(self, date)
    }
}

/// «Riparti dai valori predefiniti» si offre solo per un file illeggibile: uno di uno
/// schema più recente lo rilegge la versione che l'ha scritto, gli altri errori non
/// sono del file.
pub fn reset_offered(e: &ConfigError) -> bool {
    matches!(e, ConfigError::Unreadable { .. })
}

/// Lo stato del joypad: icona, colore e parola.
pub fn health_look(t: &Tokens, h: PadHealth) -> (Icon, Color32, &'static str) {
    match h {
        PadHealth::Alive => (Icon::Check, t.ok, "Vivo"),
        PadHealth::Silent => (Icon::Alert, t.bad, "Muto"),
        PadHealth::Stale => (Icon::Alert, t.warn, "Fotografia vecchia"),
        PadHealth::Disconnected => (Icon::Cross, t.bad, "Scollegato"),
        PadHealth::Absent => (Icon::Dash, t.off, "Assente"),
    }
}

/// Il collegamento del joypad al PC, a parole.
fn bus_word(b: PadBus) -> &'static str {
    match b {
        PadBus::Wireless => "Bluetooth",
        PadBus::Wired => "USB",
        PadBus::Unknown => "collegamento non noto",
    }
}

/// Un joypad nel menu: nome, collegamento e le prime 8 cifre del GUID.
pub fn pad_text(p: &PadInfo) -> String {
    let short: String = p.guid.chars().take(8).collect();
    format!("{} · {} · {short}", p.name, bus_word(p.bus))
}

/// Il segnale di vita del joypad, in Hz; «—» senza un joypad che si legge.
pub fn life_text(s: &PilotStatus) -> String {
    let hz = s
        .snapshot
        .as_ref()
        .filter(|_| !matches!(s.health, PadHealth::Absent | PadHealth::Disconnected))
        .map(|snap| f64::from(snap.life_hz));
    match hz {
        Some(_) => format!("{} Hz", fmt::num(hz, 0)),
        None => MISSING.to_string(),
    }
}

/// La batteria del joypad: la percentuale, «via cavo» o «—».
pub fn battery_text(s: &PilotStatus) -> String {
    let battery = s
        .snapshot
        .as_ref()
        .filter(|_| !matches!(s.health, PadHealth::Absent | PadHealth::Disconnected))
        .map(|snap| snap.battery);
    match battery {
        Some(PadBattery::Percent {
            pct,
            charging: true,
        }) => format!("{pct} %, in carica"),
        Some(PadBattery::Percent { pct, .. }) => format!("{pct} %"),
        Some(PadBattery::NoBattery) => "via cavo".into(),
        Some(PadBattery::Unknown) | None => MISSING.into(),
    }
}

/// La prova al banco del joypad scelto: superata con la data, consigliata e da fare (con il
/// perché, se una prova salvata non vale più), o «—» senza un joypad scelto. La prova è
/// consigliata prima del primo volo, mai obbligatoria: non blocca l'attivazione.
pub fn bench_text(v: &JoypadView) -> String {
    let saved = v.config.and_then(|c| c.bench.as_ref());
    match v.status.bench_valid {
        Some(true) => {
            let date = saved.map_or(MISSING, |b| b.date.as_str());
            format!("Superata il {date}")
        }
        // Il perché lo dà il runtime, con la mappa di SDL (m-3 della ri-revisione del task
        // 25): solo con una prova salvata, e senza un perché pubblicato niente frase.
        Some(false) => match (saved, &v.status.bench_invalid) {
            (Some(_), Some(why)) => format!("{BENCH_ADVISED}: {why}"),
            _ => BENCH_ADVISED.into(),
        },
        None => MISSING.into(),
    }
}

/// Un comando al veicolo, a parole.
pub fn command_text(c: &VehicleCommand) -> String {
    match c {
        VehicleCommand::SetMode(m) => format!("Modo {}", m.name()),
        VehicleCommand::Guided => "Modo Guided".into(),
        VehicleCommand::Arm => "Arma".into(),
        VehicleCommand::Disarm => "Disarma".into(),
        VehicleCommand::ForceDisarm => "Spegni i motori".into(),
        VehicleCommand::Takeoff { alt_m, .. } => {
            format!("Decollo a {} m", fmt::num(Some(f64::from(*alt_m)), 1))
        }
        VehicleCommand::Aux { function, position } => {
            let pos = match position {
                AuxPosition::Low => "bassa",
                AuxPosition::Middle => "media",
                AuxPosition::High => "alta",
            };
            format!("Funzione ausiliaria {function}, posizione {pos}")
        }
    }
}

/// L'esito di un comando. Un modo chiesto e accettato resta «in attesa» finché
/// l'HEARTBEAT (`mode`) non lo dice: vale per l'ultimo cambio di modo (`latest_mode`),
/// quelli prima li ha superati lui.
pub fn outcome_text(r: &CommandRecord, mode: Option<u32>, latest_mode: bool) -> String {
    match r.result {
        None => "in corso".into(),
        Some(CommandResult::Accepted) => match r.cmd {
            VehicleCommand::SetMode(m) if latest_mode && mode != Some(m.number()) => {
                "accettato, in attesa dell'HEARTBEAT".into()
            }
            VehicleCommand::Guided if latest_mode && mode != Some(GUIDED_MODE) => {
                "accettato, in attesa dell'HEARTBEAT".into()
            }
            _ => "accettato".into(),
        },
        Some(CommandResult::Rejected(m)) => {
            let name = format!("{m:?}");
            format!(
                "rifiutato: {}",
                name.strip_prefix("MAV_RESULT_").unwrap_or(&name)
            )
        }
        Some(CommandResult::NoAck) => "nessuna risposta".into(),
        Some(CommandResult::NotRepeated) => "nessuna risposta, non ripetuto fuori da Guided".into(),
        Some(CommandResult::Superseded) => "sostituito".into(),
        Some(CommandResult::NotSent) => "non mandato".into(),
        Some(CommandResult::Refused(why)) => format!("non mandato: {}", why.reason()),
    }
}

/// Le righe degli ultimi comandi, dal più recente.
pub fn command_lines(s: &PilotStatus, mode: Option<u32>) -> Vec<String> {
    let latest_mode = s
        .commands
        .iter()
        .rposition(|r| matches!(r.cmd, VehicleCommand::SetMode(_) | VehicleCommand::Guided));
    s.commands
        .iter()
        .enumerate()
        .rev()
        .take(COMMANDS_SHOWN)
        .map(|(i, r)| {
            format!(
                "{}: {}",
                command_text(&r.cmd),
                outcome_text(r, mode, Some(i) == latest_mode)
            )
        })
        .collect()
}

/// La scheda «Volo».
#[derive(Default)]
pub struct FlightTab {
    /// La domanda di «Riparti dai valori predefiniti» è aperta.
    reset_ask: bool,
    /// Com'è andato l'ultimo «Riparti», finché l'utente non lo chiude.
    reset_done: Option<Result<Option<PathBuf>, ConfigError>>,
    /// I fatti dell'installazione, letti alla prima apertura e dopo una conferma: il
    /// file non si rilegge a ogni giro.
    install: Option<Result<InstallFacts, ConfigError>>,
    /// L'errore dell'ultima conferma del Wi-Fi.
    wifi_error: Option<String>,
    /// La domanda di «Attiva il joypad» è aperta, con l'effetto che dice: si chiude se
    /// l'effetto cambia o compare un blocco. Il sì lo rimanda nell'intento come l'effetto
    /// confermato.
    activate_ask: Option<ArmedEntry>,
    /// Gli intenti dell'attivazione, con la trattenuta del doppio clic e il passaggio
    /// dalla prova al banco al volo (`activation::Activator`, lo stesso della Schermata
    /// di volo).
    activator: Activator,
    /// «Apri la prova al banco» premuto: la pagina apre la scheda (`take_open_bench`).
    open_bench: bool,
    /// Il joypad scelto nel menu in questo giro (anche quello già scelto): la pagina lo
    /// passa al guscio, che lo ricorda (`Handoff::PadChosen`).
    chosen: Option<String>,
    /// La nota del joypad ricordato, dal guscio (`Handoff::PadNote`).
    pad_note: Option<&'static str>,
    guard: ClickGuard,
}

impl FlightTab {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn ui(&mut self, ui: &mut Ui, cx: &mut PageCx, v: &JoypadView) {
        self.draw(ui, cx.tokens, v, cx.pilot);
        if let Some(guid) = self.chosen.take() {
            cx.handoff = Some(Handoff::PadChosen(guid));
        }
    }

    /// La nota del joypad ricordato da mostrare accanto al menu dei joypad.
    pub fn set_pad_note(&mut self, note: Option<&'static str>) {
        self.pad_note = note;
    }

    /// «Apri la prova al banco» è stato premuto dall'ultima volta.
    pub fn take_open_bench(&mut self) -> bool {
        std::mem::take(&mut self.open_bench)
    }

    /// Il disegno, con le uscite `ctl`.
    pub fn draw(&mut self, ui: &mut Ui, t: &Tokens, v: &JoypadView, ctl: &dyn Controls) {
        self.guard.begin(ui);
        if self.install.is_none() {
            self.install = Some(ctl.install());
        }
        let cols: Columns = jui::columns(v.width);
        if cols.two {
            let main = (ui.available_width() - cols.side - PANEL_GAP).max(0.0);
            ui.horizontal_top(|ui| {
                ui.spacing_mut().item_spacing.x = 0.0;
                ui.allocate_ui_with_layout(
                    egui::vec2(main, 0.0),
                    Layout::top_down(egui::Align::Min),
                    |ui| {
                        ui.set_width(main);
                        self.main(ui, t, v, ctl);
                    },
                );
                ui.add_space(PANEL_GAP);
                ui.allocate_ui_with_layout(
                    egui::vec2(cols.side, 0.0),
                    Layout::top_down(egui::Align::Min),
                    |ui| {
                        ui.set_width(cols.side);
                        support(ui, t, v, ctl, &mut self.side());
                    },
                );
            });
        } else {
            self.main(ui, t, v, ctl);
            ui.add_space(PANEL_GAP);
            support(ui, t, v, ctl, &mut self.side());
        }
    }

    /// Quello che la colonna di supporto legge e scrive.
    fn side(&mut self) -> Side<'_> {
        Side {
            open_bench: &mut self.open_bench,
            chosen: &mut self.chosen,
            note: self.pad_note,
        }
    }

    /// La colonna principale.
    fn main(&mut self, ui: &mut Ui, t: &Tokens, v: &JoypadView, ctl: &dyn Controls) {
        ui.spacing_mut().item_spacing.y = PANEL_GAP;
        let s = v.status;
        if let Some(e) = &s.config_error {
            self.config_error(ui, t, s, e, ctl);
        } else {
            self.reset_ask = false;
        }
        if let Some(done) = &self.reset_done {
            let (tone, glyph, text) = match done {
                Ok(Some(copy)) => (
                    t.ok,
                    Icon::Check,
                    format!(
                        "Ripartito dai valori predefiniti. Il file guasto è nella copia {}",
                        copy.display()
                    ),
                ),
                Ok(None) => (
                    t.ok,
                    Icon::Check,
                    "Ripartito dai valori predefiniti: sul disco non c'era un file da copiare, \
                     o con --sim il disco non cambia"
                        .to_string(),
                ),
                Err(e) => (
                    t.bad,
                    Icon::Cross,
                    format!("«{RESET_YES}» non riuscito: {e}"),
                ),
            };
            if widgets::notice(ui, t, tone, glyph, &text, true) {
                self.reset_done = None;
            }
        }
        widgets::titled_panel(
            ui,
            t,
            "Prima del volo",
            "i controlli di G-Controller sui dati della scheda e del joypad",
            |_| {},
            |ui| {
                widgets::panel_body(ui, 14, |ui| {
                    ui.spacing_mut().item_spacing.y = 12.0;
                    for c in &s.preflight {
                        jui::check_row(ui, t, c);
                    }
                    if s.preflight.is_empty() {
                        ui.add(
                            Label::new(
                                RichText::new(MISSING)
                                    .font(Face::Body.font(13.0))
                                    .color(t.tx2),
                            )
                            .wrap(),
                        );
                    }
                    ui.add_space(4.0);
                    self.activation(ui, t, s, ctl);
                });
            },
        );
        self.wifi(ui, t, ctl);
    }

    /// «Attiva il joypad» e «Disattiva», spenti con il motivo accanto: i motivi e
    /// l'effetto dell'attivazione sono quelli che il runtime pubblica, qui solo mostrati.
    /// Con un effetto (la scheda armata o d'armamento ignoto), l'effetto sta sopra il
    /// pulsante prima del clic, e il clic chiede conferma.
    fn activation(&mut self, ui: &mut Ui, t: &Tokens, s: &PilotStatus, ctl: &dyn Controls) {
        let now = ui.input(|i| i.time);
        let frame = ui.ctx().cumulative_frame_nr();
        let mut sink = |i: Intent| ctl.send(i);
        if let Step::Confirm(effect) = self.activator.step(s, now, frame, &mut sink) {
            // Il secondo passo del passaggio ha un effetto: la stessa domanda del pulsante.
            self.activate_ask = Some(effect);
        }
        // Per cosa è attivato, sempre a parole.
        ui.add(
            Label::new(
                RichText::new(activation_words(s.activation))
                    .font(Face::Semibold.font(13.0))
                    .color(t.tx),
            )
            .wrap(),
        );
        if let Some(line) = self.activator.stopped() {
            widgets::notice(ui, t, t.warn, Icon::Alert, &line, false);
        }
        if s.activation == Some(Activation::Bench) {
            // Dalla prova al banco al volo, un gesto solo: «Disattiva» e poi «Attiva il
            // joypad» con gli stessi blocchi e la stessa conferma (`activation`); spento con
            // il motivo del runtime se non si può, per esempio con la scheda armata o con un
            // blocco dell'attivazione per il volo.
            let why = activation::switch_blocker(s, Activation::Flight);
            let key = (&mut self.guard, KEY_SWITCH);
            if calib_ui::guarded_button(ui, t, key, SWITCH_TO_FLIGHT, None, true, why.as_deref()) {
                self.activator
                    .start_switch(s, Activation::Flight, now, frame, &mut sink);
            }
        }
        let effect = s.activate_effect.filter(|_| s.activate_blocker.is_none());
        if self.activate_ask.is_some() && self.activate_ask != effect {
            self.activate_ask = None;
        }
        if let Some(effect) = effect {
            widgets::notice(ui, t, t.warn, Icon::Alert, &effect.text(), false);
        }
        if let Some(confirmed) = self.activate_ask {
            ui.scope(|ui| {
                ui.spacing_mut().item_spacing.y = 6.0;
                ui.add(
                    Label::new(
                        RichText::new(ACTIVATE_QUESTION)
                            .font(Face::Semibold.font(13.0))
                            .color(t.tx),
                    )
                    .wrap(),
                );
                let key = (&mut self.guard, KEY_ACTIVATE_YES);
                if calib_ui::guarded_button(ui, t, key, ACTIVATE_YES, None, true, None) {
                    self.activate_ask = None;
                    self.activator.press(
                        Press::Activate,
                        s,
                        now,
                        Intent::Activate(Activation::Flight, Some(confirmed)),
                        &mut sink,
                    );
                }
                if calib_ui::action_button(ui, t, CANCEL, None, false, None) {
                    self.activate_ask = None;
                }
            });
        } else if s.activation != Some(Activation::Bench) {
            // Attivato per la prova al banco il posto di «Attiva il joypad» lo prende il
            // passaggio al volo, sopra.
            let why = s.activate_blocker.as_deref();
            let key = (&mut self.guard, KEY_ACTIVATE);
            if calib_ui::guarded_button(ui, t, key, ACTIVATE, None, true, why) {
                // Senza effetto l'intento dice che non se n'è visto nessuno: se la scheda
                // si arma prima del giro dell'intento, il runtime rifiuta.
                match effect {
                    Some(effect) => self.activate_ask = Some(effect),
                    None => self.activator.press(
                        Press::Activate,
                        s,
                        now,
                        Intent::Activate(Activation::Flight, None),
                        &mut sink,
                    ),
                }
            }
        }
        let why = s.deactivate_blocker.as_deref();
        let key = (&mut self.guard, KEY_DEACTIVATE);
        if calib_ui::guarded_button(ui, t, key, DEACTIVATE, None, false, why) {
            self.activator
                .press(Press::Deactivate, s, now, Intent::Deactivate, &mut sink);
        }
    }

    /// La configurazione che non si carica: il testo in rosso e, per un file
    /// illeggibile, «Riparti dai valori predefiniti» con la sua domanda.
    fn config_error(
        &mut self,
        ui: &mut Ui,
        t: &Tokens,
        s: &PilotStatus,
        e: &ConfigError,
        ctl: &dyn Controls,
    ) {
        let mut text = format!("Configurazione del joypad: {e}");
        if matches!(e, ConfigError::NewerSchema(_)) {
            text.push_str(". Usa la versione di G-Controller che ha scritto il file");
        }
        widgets::notice(ui, t, t.bad, Icon::Cross, &text, false);
        if !reset_offered(e) {
            self.reset_ask = false;
            return;
        }
        let blocked = s.config_blocker().map(|e| e.to_string());
        ui.scope(|ui| {
            ui.spacing_mut().item_spacing.y = 6.0;
            if !self.reset_ask {
                if calib_ui::action_button(ui, t, RESET_BUTTON, None, false, blocked.as_deref()) {
                    self.reset_ask = true;
                }
                return;
            }
            ui.add(
                Label::new(
                    RichText::new(RESET_QUESTION)
                        .font(Face::Semibold.font(13.0))
                        .color(t.tx),
                )
                .wrap(),
            );
            let key = (&mut self.guard, KEY_RESET);
            if calib_ui::guarded_button(ui, t, key, RESET_YES, None, true, blocked.as_deref()) {
                self.reset_done = Some(ctl.reset_config());
                self.reset_ask = false;
            }
            if calib_ui::action_button(ui, t, CANCEL, None, false, None) {
                self.reset_ask = false;
            }
        });
    }

    /// La conferma del Wi-Fi del Pi (controllo 11).
    fn wifi(&mut self, ui: &mut Ui, t: &Tokens, ctl: &dyn Controls) {
        let install = self.install.clone();
        widgets::titled_panel(
            ui,
            t,
            "Wi-Fi del Pi",
            "controllo 11: il risparmio energetico del Wi-Fi fa perdere pacchetti",
            |_| {},
            |ui| {
                widgets::panel_body(ui, 14, |ui| {
                    ui.spacing_mut().item_spacing.y = 8.0;
                    let confirmed = match &install {
                        Some(Ok(InstallFacts {
                            pi_wifi_powersave_off: Some(date),
                        })) => Some(date.clone()),
                        _ => None,
                    };
                    match (&confirmed, &install) {
                        (Some(date), _) => {
                            // La pastiglia sulla sua riga: il testo che va a capo non le
                            // passa mai sotto né sopra.
                            widgets::chip(ui, t.ok, Icon::Check, "Confermato");
                            body(ui, t, &format!("Il {date}, confermato da te"));
                        }
                        (None, Some(Err(e))) => {
                            widgets::notice(ui, t, t.bad, Icon::Cross, &e.to_string(), false);
                        }
                        (None, _) => {
                            body(
                                ui,
                                t,
                                "Sul Pi: wifi.powersave = 2 in NetworkManager, poi conferma qui",
                            );
                        }
                    }
                    if let Some(err) = &self.wifi_error {
                        widgets::notice(ui, t, t.bad, Icon::Cross, err, false);
                    }
                    if confirmed.is_none() {
                        let key = (&mut self.guard, KEY_WIFI);
                        if calib_ui::guarded_button(ui, t, key, WIFI_BUTTON, None, false, None) {
                            match ctl.confirm_pi_wifi(&jui::today()) {
                                Ok(()) => {
                                    self.wifi_error = None;
                                    self.install = Some(ctl.install());
                                }
                                Err(e) => self.wifi_error = Some(e.to_string()),
                            }
                        }
                    }
                });
            },
        );
    }
}

/// Un testo del corpo, che va a capo.
fn body(ui: &mut Ui, t: &Tokens, text: &str) {
    ui.add(Label::new(RichText::new(text).font(Face::Body.font(13.0)).color(t.tx)).wrap());
}

/// Quello che la colonna di supporto legge e scrive: «Apri la prova al banco» premuto, il
/// joypad scelto nel menu e la nota del joypad ricordato.
struct Side<'a> {
    open_bench: &'a mut bool,
    chosen: &'a mut Option<String>,
    note: Option<&'static str>,
}

/// La colonna di supporto.
fn support(ui: &mut Ui, t: &Tokens, v: &JoypadView, ctl: &dyn Controls, side: &mut Side) {
    ui.spacing_mut().item_spacing.y = PANEL_GAP;
    let s = v.status;
    widgets::titled_panel(
        ui,
        t,
        "Joypad",
        "",
        |_| {},
        |ui| {
            widgets::panel_body(ui, 14, |ui| {
                ui.spacing_mut().item_spacing.y = 8.0;
                let chosen = v.selected.as_deref().map(|g| {
                    s.pads
                        .iter()
                        .find(|p| p.guid.eq_ignore_ascii_case(g))
                        .map_or_else(|| format!("{g} (non collegato)"), pad_text)
                });
                body(
                    ui,
                    t,
                    &chosen.map_or_else(
                        || "Nessun joypad scelto".to_string(),
                        |c| format!("Scelto: {c}"),
                    ),
                );
                if let Some(guid) = pad_menu(ui, t, v, ctl) {
                    *side.chosen = Some(guid);
                }
                if let Some(note) = side.note {
                    widgets::notice(ui, t, t.warn, Icon::Alert, note, false);
                }
                ui.horizontal(|ui| {
                    ui.add(Label::new(
                        RichText::new("Stato:")
                            .font(Face::Body.font(13.0))
                            .color(t.tx2),
                    ));
                    let (icon, color, word) = health_look(t, s.health);
                    widgets::chip(ui, color, icon, word);
                });
                if let Some(text) = super::buttons::ignored_text(s) {
                    widgets::notice(ui, t, t.warn, Icon::Alert, &text, false);
                }
                widgets::label_value(ui, t, "Segnale di vita", (&life_text(s), Face::Num));
                widgets::label_value(ui, t, "Batteria", (&battery_text(s), Face::Num));
                let limits = format!(
                    "per armare almeno il {BATTERY_ARM_MIN} %, allarme sotto il {BATTERY_ALARM} %"
                );
                ui.horizontal_wrapped(|ui| {
                    ui.add(Label::new(
                        RichText::new(limits)
                            .font(Face::Body.font(12.0))
                            .color(t.tx2),
                    ));
                    calib_ui::procedure_tag(ui, t, TagKind::Choice);
                });
                widgets::label_value(ui, t, "Prova al banco", (&bench_text(v), Face::Body));
                if s.bench_valid == Some(false)
                    && calib_ui::action_button(ui, t, OPEN_BENCH, None, false, None)
                {
                    *side.open_bench = true;
                }
                if let Some(e) = &s.reader_error {
                    widgets::notice(
                        ui,
                        t,
                        t.bad,
                        Icon::Cross,
                        &format!("Lettore del joypad: {e}"),
                        false,
                    );
                }
            });
        },
    );
    list_panel(
        ui,
        t,
        "Ultimi comandi",
        &command_lines(s, v.mode),
        "Nessun comando mandato",
    );
    let text: Vec<String> = v.last_text.iter().cloned().collect();
    list_panel(ui, t, "Ultimo messaggio della scheda", &text, MISSING);
    let notices: Vec<String> = s
        .notices
        .iter()
        .rev()
        .take(NOTICES_SHOWN)
        .map(|(_, n)| n.clone())
        .collect();
    list_panel(ui, t, "Avvisi del supervisore", &notices, "Nessun avviso");
}

/// Un pannello con un elenco di righe che vanno a capo, o `empty` senza righe.
fn list_panel(ui: &mut Ui, t: &Tokens, title: &str, lines: &[String], empty: &str) {
    widgets::titled_panel(
        ui,
        t,
        title,
        "",
        |_| {},
        |ui| {
            widgets::panel_body(ui, 14, |ui| {
                ui.spacing_mut().item_spacing.y = 6.0;
                if lines.is_empty() {
                    ui.add(
                        Label::new(
                            RichText::new(empty)
                                .font(Face::Body.font(13.0))
                                .color(t.tx2),
                        )
                        .wrap(),
                    );
                }
                for line in lines {
                    body(ui, t, line);
                }
            });
        },
    );
}

/// Il menu dei joypad collegati, con «Nessuno»: la scelta va al runtime. Spento, con il
/// motivo sotto, quando il runtime dice che il joypad adesso non si cambia
/// (`PilotStatus::pad_change_blocker`: a joypad attivato un cambio con la scheda armata
/// varrebbe come un joypad perso). Restituisce il joypad scelto nel menu in questo giro,
/// anche quello già scelto (lo si ricorda: `Handoff::PadChosen`).
fn pad_menu(ui: &mut Ui, t: &Tokens, v: &JoypadView, ctl: &dyn Controls) -> Option<String> {
    let blocked = v.status.pad_change_blocker();
    let mut pick: Option<Option<String>> = None;
    let mut chosen: Option<String> = None;
    // Il menu non va mai sotto la fascia d'allarme né fuori dallo schermo.
    let anchor = egui::Rect::from_min_size(
        ui.cursor().min,
        egui::vec2(ui.spacing().combo_width, ui.spacing().interact_size.y),
    );
    let height = crate::app::popup_height(ui.ctx(), anchor, MENU_HEIGHT);
    ui.add_enabled_ui(blocked.is_none(), |ui| {
        ComboBox::from_id_salt("joypad-scelto")
            .selected_text(PAD_MENU)
            .height(height)
            .show_ui(ui, |ui| {
                for p in &v.status.pads {
                    let on = v
                        .selected
                        .as_deref()
                        .is_some_and(|g| g.eq_ignore_ascii_case(&p.guid));
                    if ui.selectable_label(on, pad_text(p)).clicked() {
                        chosen = Some(p.guid.clone());
                        if !on {
                            pick = Some(Some(p.guid.clone()));
                        }
                    }
                }
                if ui
                    .selectable_label(v.selected.is_none(), "Nessuno")
                    .clicked()
                    && v.selected.is_some()
                {
                    pick = Some(None);
                }
            });
    });
    if let Some(why) = blocked {
        ui.add(Label::new(RichText::new(why).font(Face::Body.font(12.5)).color(t.tx2)).wrap());
    }
    if blocked.is_some() {
        return None;
    }
    if let Some(guid) = pick {
        ctl.select_pad(guid);
    }
    chosen
}

#[cfg(test)]
pub(crate) mod tests {
    use std::cell::{Cell, RefCell};
    use std::collections::VecDeque;
    use std::time::Instant;

    use eframe::egui::{Event, Pos2, Rect};
    use gc_core::pilot::preflight::{CheckId, CheckItem, CheckState};
    use gc_core::pilot::safety::FallbackKind;
    use gc_core::pilot::{CommandId, FlightMode, PadButton, PadStyle, Refusal};
    use mavlink::dialects::ardupilotmega::MavResult;

    use super::*;
    use crate::banner::tests::quiet;
    use crate::pages::joypad::activation::HOLD_FOR;
    use crate::testkit;
    use crate::theme::{self, ThemeKind};

    /// Le uscite annotate.
    #[derive(Default)]
    pub(crate) struct Rec {
        pub(crate) sent: RefCell<Vec<Intent>>,
        pub(crate) resets: Cell<u32>,
        pub(crate) confirms: RefCell<Vec<String>>,
        pub(crate) picks: RefCell<Vec<Option<String>>>,
        pub(crate) install: RefCell<Option<Result<InstallFacts, ConfigError>>>,
    }

    impl Controls for Rec {
        fn send(&self, i: Intent) {
            self.sent.borrow_mut().push(i);
        }
        fn select_pad(&self, guid: Option<String>) {
            self.picks.borrow_mut().push(guid);
        }
        fn reset_config(&self) -> Result<Option<PathBuf>, ConfigError> {
            self.resets.set(self.resets.get() + 1);
            Ok(Some(PathBuf::from("copia.toml.1.bak")))
        }
        fn install(&self) -> Result<InstallFacts, ConfigError> {
            self.install
                .borrow()
                .clone()
                .unwrap_or_else(|| Ok(InstallFacts::default()))
        }
        fn confirm_pi_wifi(&self, date: &str) -> Result<(), ConfigError> {
            self.confirms.borrow_mut().push(date.to_string());
            *self.install.borrow_mut() = Some(Ok(InstallFacts {
                pi_wifi_powersave_off: Some(date.to_string()),
            }));
            Ok(())
        }
    }

    pub(crate) fn view(s: &PilotStatus, width: f32) -> JoypadView<'_> {
        JoypadView {
            status: s,
            config: None,
            mode: None,
            selected: None,
            last_text: None,
            pilot_y_expo: None,
            width,
        }
    }

    /// Un contesto con un giro di egui guidato dalle prove. `shift` è lo spazio sopra la
    /// scheda: cambiarlo sposta i pulsanti come la fascia che compare.
    struct Drive {
        ctx: egui::Context,
        time: f64,
        shift: f32,
    }

    impl Drive {
        fn new() -> Drive {
            Drive {
                ctx: testkit::context(ThemeKind::Dark, 1.0),
                time: 0.0,
                shift: 0.0,
            }
        }

        /// Il tempo dei giri va avanti di `secs`.
        fn wait(&mut self, secs: f64) {
            self.time += secs;
        }

        fn frame(
            &mut self,
            events: Vec<Event>,
            tab: &mut FlightTab,
            s: &PilotStatus,
            ctl: &dyn Controls,
        ) -> testkit::Shapes {
            self.time += 1.0 / 60.0;
            let input = egui::RawInput {
                screen_rect: Some(Rect::from_min_size(Pos2::ZERO, egui::vec2(800.0, 2400.0))),
                time: Some(self.time),
                events,
                ..Default::default()
            };
            let t = theme::tokens(ThemeKind::Dark);
            let shift = self.shift;
            let mut out = self.ctx.run_ui(input, |ui| {
                ui.add_space(shift);
                tab.draw(ui, &t, &view(s, 724.0), ctl);
            });
            out.textures_delta.clear();
            testkit::shapes(&out.shapes)
        }

        /// Un clic sul testo `text`, che c'è una volta sola.
        fn click(&mut self, text: &str, tab: &mut FlightTab, s: &PilotStatus, ctl: &dyn Controls) {
            let shapes = self.frame(vec![Event::PointerGone], tab, s, ctl);
            let at = find(&shapes, text)
                .unwrap_or_else(|| panic!("«{text}» non c'è"))
                .center();
            let button = |pressed| Event::PointerButton {
                pos: at,
                button: egui::PointerButton::Primary,
                pressed,
                modifiers: egui::Modifiers::NONE,
            };
            self.frame(vec![Event::PointerMoved(at), button(true)], tab, s, ctl);
            self.frame(vec![button(false)], tab, s, ctl);
            self.frame(vec![Event::PointerGone], tab, s, ctl);
        }

        /// Un tasto premuto e lasciato in un giro.
        fn key(
            &mut self,
            key: egui::Key,
            tab: &mut FlightTab,
            s: &PilotStatus,
            ctl: &dyn Controls,
        ) -> testkit::Shapes {
            let event = |pressed| Event::Key {
                key,
                physical_key: None,
                pressed,
                repeat: false,
                modifiers: egui::Modifiers::NONE,
            };
            self.frame(vec![event(true), event(false)], tab, s, ctl)
        }
    }

    fn primary(at: Pos2, pressed: bool) -> Event {
        Event::PointerButton {
            pos: at,
            button: egui::PointerButton::Primary,
            pressed,
            modifiers: egui::Modifiers::NONE,
        }
    }

    /// Lo spostamento della pagina nelle prove della guardia.
    const SHIFT: f32 = 40.0;

    /// Il pulsante `text` (dopo il clic su `open`, se c'è) si sposta sotto il puntatore
    /// fermo; dopo `wait` secondi lo si preme. Le uscite e il disegno dopo il clic, con il
    /// posto del testo del pulsante se c'è ancora.
    fn click_after_a_shift(
        text: &str,
        s: &PilotStatus,
        open: Option<&str>,
        wait: f64,
    ) -> (Rec, testkit::Shapes, Option<Rect>) {
        let rec = Rec::default();
        let mut tab = FlightTab::new();
        let mut d = Drive::new();
        if let Some(first) = open {
            d.click(first, &mut tab, s, &rec);
        }
        let shapes = d.frame(vec![Event::PointerGone], &mut tab, s, &rec);
        let at = find(&shapes, text)
            .unwrap_or_else(|| panic!("«{text}» non c'è"))
            .center()
            + egui::vec2(0.0, SHIFT);
        d.frame(vec![Event::PointerMoved(at)], &mut tab, s, &rec);
        d.shift = SHIFT;
        d.frame(Vec::new(), &mut tab, s, &rec);
        d.wait(wait);
        d.frame(vec![primary(at, true)], &mut tab, s, &rec);
        d.frame(vec![primary(at, false)], &mut tab, s, &rec);
        let shown = d.frame(Vec::new(), &mut tab, s, &rec);
        let button = find(&shown, text);
        (rec, shown, button)
    }

    /// Senza blocchi e senza effetto: un clic attiva.
    fn free() -> PilotStatus {
        let mut s = quiet();
        s.armed = Some(false);
        s.activate_blocker = None;
        s.activate_effect = None;
        s
    }

    /// La scheda armata: l'attivazione ha un effetto.
    fn armed_free() -> PilotStatus {
        let mut s = free();
        s.armed = Some(true);
        s.activate_effect = Some(EFFECT);
        s
    }

    /// L'effetto dalle parole più lunghe: Loiter, e RTL dopo l'attesa.
    pub(crate) const EFFECT: ArmedEntry = ArmedEntry {
        loiter: true,
        fallback: FallbackKind::Rtl,
    };

    /// Le uscite di ogni pulsante con la guardia, provate.
    fn nothing_out(rec: &Rec) -> bool {
        rec.sent.borrow().is_empty() && rec.resets.get() == 0 && rec.confirms.borrow().is_empty()
    }

    /// Revisione del task 20, I3: «Attiva il joypad», il sì della sua domanda e
    /// «Riparti» spostati sotto il puntatore fermo (la fascia che compare, un avviso
    /// sopra): un clic entro `CLICK_GUARD` non fa niente, e le parole del clic scartato
    /// stanno su una riga accanto al pulsante, alla sua altezza. Un clic dopo la guardia
    /// fa.
    #[test]
    fn a_button_moved_under_the_pointer_is_not_pressed() {
        let reset = disarmed_with(unreadable());
        let cases: [(&str, PilotStatus, Option<&str>); 3] = [
            (ACTIVATE, free(), None),
            (ACTIVATE_YES, armed_free(), Some(ACTIVATE)),
            (RESET_YES, reset, Some(RESET_BUTTON)),
        ];
        for (text, s, open) in cases {
            let (rec, shown, button) = click_after_a_shift(text, &s, open, 0.1);
            assert!(nothing_out(&rec), "{text}: un clic scartato ha fatto");
            let button = button.unwrap_or_else(|| panic!("«{text}» sparito"));
            let words = find(&shown, crate::banner::REFUSED)
                .unwrap_or_else(|| panic!("{text}: le parole del clic scartato non ci sono"));
            assert!(
                words.left() > button.right(),
                "{text}: {words:?} non accanto a {button:?}"
            );
            assert!(
                (words.center().y - button.center().y).abs() < 4.0,
                "{text}: {words:?} non all'altezza di {button:?}"
            );
            assert!(
                words.height() < 20.0,
                "{text}: le parole vanno a capo: {words:?}"
            );
            let (rec, shown, _) = click_after_a_shift(text, &s, open, 0.5);
            assert!(!nothing_out(&rec), "{text}: un clic voluto è perso");
            assert!(find(&shown, crate::banner::REFUSED).is_none(), "{text}");
        }
    }

    /// Revisione del task 20, I3: Invio su «Attiva il joypad» appena comparso, con il
    /// fuoco della tastiera, è scartato; dopo la guardia passa.
    #[test]
    fn enter_on_a_button_just_shown_is_discarded() {
        let s = free();
        let rec = Rec::default();
        let mut tab = FlightTab::new();
        let mut d = Drive::new();
        d.frame(vec![Event::PointerGone], &mut tab, &s, &rec);
        d.key(egui::Key::Tab, &mut tab, &s, &rec);
        d.key(egui::Key::Enter, &mut tab, &s, &rec);
        assert!(rec.sent.borrow().is_empty(), "Invio appena comparso");
        let shown = d.frame(Vec::new(), &mut tab, &s, &rec);
        assert!(has(&shown, crate::banner::REFUSED));
        d.wait(0.5);
        d.key(egui::Key::Enter, &mut tab, &s, &rec);
        assert_eq!(
            *rec.sent.borrow(),
            [Intent::Activate(Activation::Flight, None)]
        );
    }

    /// Revisione del task 20, m5: un doppio clic su «Attiva il joypad» manda un intento
    /// solo, finché lo stato non dice l'attivazione cambiata o passa `HOLD_FOR`.
    #[test]
    fn a_double_click_sends_one_activation() {
        let s = free();
        let rec = Rec::default();
        let mut tab = FlightTab::new();
        let mut d = Drive::new();
        d.click(ACTIVATE, &mut tab, &s, &rec);
        d.click(ACTIVATE, &mut tab, &s, &rec);
        assert_eq!(rec.sent.borrow().len(), 1, "doppio clic");
        d.wait(HOLD_FOR);
        d.click(ACTIVATE, &mut tab, &s, &rec);
        assert_eq!(rec.sent.borrow().len(), 2, "dopo HOLD_FOR il clic vale");
    }

    /// Revisione del task 20, I2: con la scheda armata o d'armamento ignoto l'effetto
    /// dell'attivazione (quello del runtime) è scritto prima del clic; il clic chiede
    /// conferma, «Annulla» non manda niente, il sì manda l'attivazione.
    #[test]
    fn an_activation_with_an_effect_says_it_first_and_asks() {
        let s = armed_free();
        let rec = Rec::default();
        let mut tab = FlightTab::new();
        let mut d = Drive::new();
        let shown = d.frame(Vec::new(), &mut tab, &s, &rec);
        assert!(
            find(&shown, &EFFECT.text()).is_some(),
            "l'effetto prima del clic"
        );
        assert!(find(&shown, ACTIVATE_QUESTION).is_none());
        d.click(ACTIVATE, &mut tab, &s, &rec);
        assert!(
            rec.sent.borrow().is_empty(),
            "il primo clic chiede soltanto"
        );
        let shown = d.frame(Vec::new(), &mut tab, &s, &rec);
        assert!(find(&shown, ACTIVATE_QUESTION).is_some());
        d.click(CANCEL, &mut tab, &s, &rec);
        assert!(rec.sent.borrow().is_empty(), "«Annulla» non manda niente");
        d.click(ACTIVATE, &mut tab, &s, &rec);
        d.click(ACTIVATE_YES, &mut tab, &s, &rec);
        // Il sì porta l'effetto confermato: il runtime rifiuta se è cambiato.
        assert_eq!(
            *rec.sent.borrow(),
            [Intent::Activate(Activation::Flight, Some(EFFECT))]
        );
        // L'effetto che sparisce (la scheda disarmata) chiude la domanda.
        let mut tab = FlightTab::new();
        d.click(ACTIVATE, &mut tab, &s, &rec);
        let shown = d.frame(Vec::new(), &mut tab, &free(), &rec);
        assert!(find(&shown, ACTIVATE_QUESTION).is_none());
        assert!(find(&shown, &EFFECT.text()).is_none());
    }

    /// Revisione 2 del task 20, m3: a domanda aperta, l'effetto che cambia (senza Loiter,
    /// la scheda passata in RTL) o un blocco che compare chiudono la domanda: «Sì, attiva»
    /// non c'è più, e il sì di prima non manda niente.
    #[test]
    fn the_question_closes_when_the_effect_changes_or_a_blocker_appears() {
        let mut changed = armed_free();
        changed.activate_effect = Some(ArmedEntry {
            loiter: false,
            fallback: FallbackKind::AlreadyReturning,
        });
        let mut blocked = armed_free();
        blocked.activate_blocker = Some("Il joypad non dà il segnale di vita".into());
        for (name, after) in [("effetto cambiato", changed), ("blocco", blocked)] {
            let s = armed_free();
            let rec = Rec::default();
            let mut tab = FlightTab::new();
            let mut d = Drive::new();
            d.click(ACTIVATE, &mut tab, &s, &rec);
            let shown = d.frame(Vec::new(), &mut tab, &s, &rec);
            assert!(
                find(&shown, ACTIVATE_YES).is_some(),
                "{name}: domanda aperta"
            );
            let shown = d.frame(Vec::new(), &mut tab, &after, &rec);
            assert!(find(&shown, ACTIVATE_QUESTION).is_none(), "{name}");
            assert!(find(&shown, ACTIVATE_YES).is_none(), "{name}");
            assert!(rec.sent.borrow().is_empty(), "{name}");
            // Tornato l'effetto di prima, la domanda resta chiusa: serve un clic nuovo.
            let shown = d.frame(Vec::new(), &mut tab, &s, &rec);
            assert!(
                find(&shown, ACTIVATE_YES).is_none(),
                "{name}: riaperta da sola"
            );
        }
    }

    /// Revisione del task 20, I1: con il joypad attivato il menu dei joypad è spento con
    /// il motivo del runtime, e nessun clic cambia il joypad; da disattivato si cambia.
    #[test]
    fn the_pad_menu_is_off_while_activated() {
        let mut s = free();
        s.pads = vec![pad_info("Joypad A")];
        let choice = pad_text(&s.pads[0]);
        s.activation = Some(Activation::Flight);
        let rec = Rec::default();
        let mut tab = FlightTab::new();
        let mut d = Drive::new();
        let shown = d.frame(Vec::new(), &mut tab, &s, &rec);
        assert!(find(&shown, gc_core::pilot::runtime::PAD_CHANGE_FLIGHT).is_some());
        // Il motivo dice per cosa è attivato.
        let mut bench = s.clone();
        bench.activation = Some(Activation::Bench);
        let shown = d.frame(Vec::new(), &mut tab, &bench, &rec);
        assert!(find(&shown, gc_core::pilot::runtime::PAD_CHANGE_BENCH).is_some());
        d.click(PAD_MENU, &mut tab, &s, &rec);
        let shown = d.frame(Vec::new(), &mut tab, &s, &rec);
        assert!(find(&shown, &choice).is_none(), "il menu si è aperto");
        assert!(rec.picks.borrow().is_empty());
        s.activation = None;
        let shown = d.frame(Vec::new(), &mut tab, &s, &rec);
        assert!(find(&shown, gc_core::pilot::runtime::PAD_CHANGE_FLIGHT).is_none());
        d.click(PAD_MENU, &mut tab, &s, &rec);
        d.click(&choice, &mut tab, &s, &rec);
        assert_eq!(*rec.picks.borrow(), [Some(s.pads[0].guid.clone())]);
    }

    fn find(shapes: &testkit::Shapes, text: &str) -> Option<Rect> {
        let found: Vec<Rect> = shapes
            .texts
            .iter()
            .filter(|d| d.text == text)
            .map(|d| d.rect)
            .collect();
        assert!(found.len() <= 1, "«{text}» c'è {} volte", found.len());
        found.first().copied()
    }

    fn has(shapes: &testkit::Shapes, part: &str) -> bool {
        shapes.texts.iter().any(|d| d.text.contains(part))
    }

    fn unreadable() -> ConfigError {
        ConfigError::Unreadable {
            reason: "riga 3: valore non valido".into(),
        }
    }

    #[test]
    fn reset_button_only_for_unreadable() {
        assert!(reset_offered(&unreadable()));
        assert!(!reset_offered(&ConfigError::NewerSchema(9)));
        assert!(!reset_offered(&ConfigError::Io("disco".into())));
        assert!(!reset_offered(&ConfigError::BadGuid("x".into())));
    }

    fn disarmed_with(e: ConfigError) -> PilotStatus {
        let mut s = quiet();
        s.armed = Some(false);
        s.config_error = Some(e);
        s
    }

    #[test]
    fn reset_asks_before_acting() {
        let s = disarmed_with(unreadable());
        let rec = Rec::default();
        let mut tab = FlightTab::new();
        let mut d = Drive::new();
        d.click(RESET_BUTTON, &mut tab, &s, &rec);
        assert_eq!(rec.resets.get(), 0, "il primo clic chiede soltanto");
        let shown = d.frame(Vec::new(), &mut tab, &s, &rec);
        assert!(find(&shown, RESET_QUESTION).is_some());
        d.click(CANCEL, &mut tab, &s, &rec);
        assert_eq!(rec.resets.get(), 0, "«Annulla» non fa niente");
        let shown = d.frame(Vec::new(), &mut tab, &s, &rec);
        assert!(find(&shown, RESET_QUESTION).is_none());
        d.click(RESET_BUTTON, &mut tab, &s, &rec);
        d.click(RESET_YES, &mut tab, &s, &rec);
        assert_eq!(rec.resets.get(), 1);
        let shown = d.frame(Vec::new(), &mut tab, &s, &rec);
        assert!(has(&shown, "copia.toml.1.bak"), "il percorso della copia");
        assert!(rec.sent.borrow().is_empty());
    }

    #[test]
    fn newer_schema_has_no_reset_and_says_which_version() {
        let s = disarmed_with(ConfigError::NewerSchema(9));
        let rec = Rec::default();
        let mut tab = FlightTab::new();
        let shown = Drive::new().frame(Vec::new(), &mut tab, &s, &rec);
        assert!(find(&shown, RESET_BUTTON).is_none());
        assert!(has(
            &shown,
            "Usa la versione di G-Controller che ha scritto il file"
        ));
    }

    #[test]
    fn reset_is_off_with_the_reason_while_armed_or_unknown() {
        for armed in [Some(true), None] {
            let mut s = disarmed_with(unreadable());
            s.armed = armed;
            let rec = Rec::default();
            let mut tab = FlightTab::new();
            let mut d = Drive::new();
            let shown = d.frame(Vec::new(), &mut tab, &s, &rec);
            assert!(has(&shown, &ConfigError::Armed.to_string()), "{armed:?}");
            d.click(RESET_BUTTON, &mut tab, &s, &rec);
            let shown = d.frame(Vec::new(), &mut tab, &s, &rec);
            assert!(find(&shown, RESET_QUESTION).is_none(), "{armed:?}");
        }
    }

    /// I motivi accanto ad «Attiva» e «Disattiva» sono quelli che il runtime pubblica:
    /// spenti non mandano niente, senza motivo mandano l'intento.
    #[test]
    fn the_buttons_show_the_runtime_reasons() {
        let mut s = free();
        s.activate_blocker = Some("Joypad vivo: Nessun joypad; segnale di vita a 0 Hz".into());
        s.deactivate_blocker = Some("motivo del runtime per Disattiva".into());
        let rec = Rec::default();
        let mut tab = FlightTab::new();
        let mut d = Drive::new();
        let shown = d.frame(Vec::new(), &mut tab, &s, &rec);
        assert!(find(&shown, "Joypad vivo: Nessun joypad; segnale di vita a 0 Hz").is_some());
        assert!(find(&shown, "motivo del runtime per Disattiva").is_some());
        d.click(ACTIVATE, &mut tab, &s, &rec);
        d.click(DEACTIVATE, &mut tab, &s, &rec);
        assert!(rec.sent.borrow().is_empty(), "spenti, non mandano niente");
        s.activate_blocker = None;
        s.deactivate_blocker = None;
        d.click(ACTIVATE, &mut tab, &s, &rec);
        d.click(DEACTIVATE, &mut tab, &s, &rec);
        assert_eq!(
            *rec.sent.borrow(),
            [
                Intent::Activate(Activation::Flight, None),
                Intent::Deactivate
            ]
        );
    }

    /// Lo stato del joypad dice quali pulsanti il motore dei gesti ignora fino al rilascio,
    /// con la frase «premuto, ignorato: rilascia e ripremi»; rilasciati, la frase sparisce.
    #[test]
    fn the_pad_state_says_release_and_press_again() {
        let mut s = alive(PadBattery::NoBattery);
        if let Some(snap) = s.snapshot.as_mut() {
            snap.buttons = PadButton::South.bit();
        }
        s.muted = vec![PadButton::South];
        let rec = Rec::default();
        let mut tab = FlightTab::new();
        let mut d = Drive::new();
        let text = format!("A · {}", super::super::buttons::RELEASE_AGAIN);
        let shown = d.frame(Vec::new(), &mut tab, &s, &rec);
        assert!(find(&shown, &text).is_some(), "{text}");
        s.muted.clear();
        let shown = d.frame(Vec::new(), &mut tab, &s, &rec);
        assert!(find(&shown, &text).is_none());
    }

    #[test]
    fn the_wifi_confirmation_writes_today_and_shows_it() {
        let s = quiet();
        let rec = Rec::default();
        let mut tab = FlightTab::new();
        let mut d = Drive::new();
        d.click(WIFI_BUTTON, &mut tab, &s, &rec);
        let today = jui::today();
        assert_eq!(*rec.confirms.borrow(), std::slice::from_ref(&today));
        let shown = d.frame(Vec::new(), &mut tab, &s, &rec);
        assert!(find(&shown, &format!("Il {today}, confermato da te")).is_some());
        assert!(find(&shown, WIFI_BUTTON).is_none());
    }

    #[test]
    fn an_unreadable_install_file_asks_the_confirmation_again() {
        let s = quiet();
        let rec = Rec::default();
        let e = ConfigError::InstallUnreadable {
            reason: "il file non è testo UTF-8".into(),
        };
        *rec.install.borrow_mut() = Some(Err(e.clone()));
        let mut tab = FlightTab::new();
        let shown = Drive::new().frame(Vec::new(), &mut tab, &s, &rec);
        assert!(find(&shown, &e.to_string()).is_some());
        assert!(find(&shown, WIFI_BUTTON).is_some());
    }

    fn record(id: u32, cmd: VehicleCommand, result: Option<CommandResult>) -> CommandRecord {
        CommandRecord {
            id: CommandId(id),
            cmd,
            attempts: 1,
            result,
            answered_at: None,
        }
    }

    #[test]
    fn command_outcomes_in_words() {
        let mut s = quiet();
        let loiter = VehicleCommand::SetMode(FlightMode::Loiter);
        let rtl = VehicleCommand::SetMode(FlightMode::Rtl);
        s.commands = vec![
            record(1, loiter, Some(CommandResult::Accepted)),
            record(
                2,
                VehicleCommand::Arm,
                Some(CommandResult::Rejected(MavResult::MAV_RESULT_FAILED)),
            ),
            record(3, VehicleCommand::Disarm, Some(CommandResult::NoAck)),
            record(
                4,
                VehicleCommand::ForceDisarm,
                Some(CommandResult::Superseded),
            ),
            record(5, VehicleCommand::Arm, Some(CommandResult::NotSent)),
            record(6, rtl, Some(CommandResult::Accepted)),
        ];
        let lines = command_lines(&s, Some(FlightMode::Loiter.number()));
        assert_eq!(
            lines,
            [
                "Modo RTL: accettato, in attesa dell'HEARTBEAT",
                "Arma: non mandato",
                "Spegni i motori: sostituito",
                "Disarma: nessuna risposta",
                "Arma: rifiutato: FAILED",
            ]
        );
        // L'HEARTBEAT dice RTL: confermato.
        assert_eq!(
            command_lines(&s, Some(FlightMode::Rtl.number()))[0],
            "Modo RTL: accettato"
        );
        let refused = record(
            7,
            VehicleCommand::Arm,
            Some(CommandResult::Refused(Refusal::BoardUnconfirmed)),
        );
        assert!(outcome_text(&refused, None, false).starts_with("non mandato: identità"));
    }

    #[test]
    fn pad_readings_are_real_or_dash() {
        let t = theme::tokens(ThemeKind::Dark);
        let words: Vec<&str> = [
            PadHealth::Alive,
            PadHealth::Silent,
            PadHealth::Stale,
            PadHealth::Disconnected,
            PadHealth::Absent,
        ]
        .into_iter()
        .map(|h| health_look(&t, h).2)
        .collect();
        assert_eq!(
            words,
            [
                "Vivo",
                "Muto",
                "Fotografia vecchia",
                "Scollegato",
                "Assente"
            ]
        );
        let s = quiet();
        assert_eq!((life_text(&s), battery_text(&s)), ("—".into(), "—".into()));
        let s = alive(PadBattery::NoBattery);
        assert_eq!(
            (life_text(&s), battery_text(&s)),
            ("200 Hz".into(), "via cavo".into())
        );
        let s = alive(PadBattery::Percent {
            pct: 18,
            charging: true,
        });
        assert_eq!(battery_text(&s), "18 %, in carica");
        let mut v = view(&s, 724.0);
        assert_eq!(bench_text(&v), "—");
        let mut s2 = s.clone();
        s2.bench_valid = Some(false);
        s2.bench_invalid = Some(gc_core::pilot::config::BENCH_NONE.into());
        v.status = &s2;
        assert_eq!(bench_text(&v), BENCH_ADVISED);
        // I-3 della revisione del task 25 e m-3 della ri-revisione: una prova salvata che
        // non vale più dice il perché che dà il runtime, quello vero.
        let mut c =
            gc_core::pilot::config::PadConfig::defaults("030000005e040000130b000011050000", "Pad");
        let facts = gc_core::pilot::config::PassFacts {
            date: "2026-12-01".into(),
            gc_version: "0.2.5".into(),
            sdl_version: "3.4.20".into(),
            board: "MAV_SYSID 1".into(),
            measures: Vec::new(),
            attempts: vec![gc_core::pilot::config::StepAttempts {
                step: "Eco delle levette".into(),
                discarded: 0,
                failures: 0,
            }],
        };
        c.bench = gc_core::pilot::config::BenchPass::for_config(&c, "mappa", facts).ok();
        assert!(c.bench.is_some(), "prova");
        for (why, text) in [
            (
                Some(gc_core::pilot::config::BENCH_WITHOUT_ATTEMPTS),
                format!(
                    "{BENCH_ADVISED}: {}",
                    gc_core::pilot::config::BENCH_WITHOUT_ATTEMPTS
                ),
            ),
            (
                Some(gc_core::pilot::config::BENCH_CONFIG_ISSUES),
                format!(
                    "{BENCH_ADVISED}: {}",
                    gc_core::pilot::config::BENCH_CONFIG_ISSUES
                ),
            ),
            // n4-3: la prova smentita che il file tiene ancora, e che al riavvio varrebbe.
            (
                Some(gc_core::pilot::config::BENCH_WITHDRAWN_IN_FILE),
                format!(
                    "{BENCH_ADVISED}: {}",
                    gc_core::pilot::config::BENCH_WITHDRAWN_IN_FILE
                ),
            ),
            // Il perché non ancora pubblicato: niente frase inventata.
            (None, BENCH_ADVISED.to_owned()),
        ] {
            let mut s3 = s2.clone();
            s3.bench_invalid = why.map(str::to_owned);
            let mut w = view(&s3, 724.0);
            w.config = Some(&c);
            assert_eq!(bench_text(&w), text);
        }
    }

    /// Task 25: accanto alla prova al banco da fare il pulsante che apre la scheda «Prova
    /// al banco»; non manda niente al pilota.
    #[test]
    fn the_bench_to_do_opens_the_bench_tab() {
        let mut s = quiet();
        s.bench_valid = Some(false);
        let rec = Rec::default();
        let mut tab = FlightTab::new();
        let mut d = Drive::new();
        d.click(OPEN_BENCH, &mut tab, &s, &rec);
        assert!(tab.take_open_bench());
        assert!(!tab.take_open_bench());
        assert!(rec.sent.borrow().is_empty());
        s.bench_valid = Some(true);
        let shapes = d.frame(vec![], &mut tab, &s, &rec);
        assert!(find(&shapes, OPEN_BENCH).is_none());
    }

    /// La prova al banco non fatta è un avviso detto a parole e con l'icona, accanto al
    /// pulsante «Attiva il joypad» che resta acceso e manda l'intento.
    #[test]
    fn the_bench_not_done_is_a_warning_that_does_not_block() {
        let mut s = free();
        s.bench_valid = Some(false);
        s.preflight = worst_items()
            .into_iter()
            .filter(|c| c.id == CheckId::BenchPass)
            .collect();
        let rec = Rec::default();
        let mut tab = FlightTab::new();
        let mut d = Drive::new();
        let shown = d.frame(Vec::new(), &mut tab, &s, &rec);
        assert!(find(&shown, gc_core::pilot::preflight::BENCH_NOT_DONE).is_some());
        // La pastiglia dice lo stato a parole (in maiuscolo), con l'icona.
        assert!(find(&shown, "ATTENZIONE").is_some());
        assert!(find(&shown, "DA SISTEMARE").is_none());
        assert!(has(&shown, &format!("Prova al banco: {BENCH_ADVISED}")));
        d.click(ACTIVATE, &mut tab, &s, &rec);
        assert_eq!(
            *rec.sent.borrow(),
            [Intent::Activate(Activation::Flight, None)]
        );
    }

    /// Lavoro E (08/12/2026): la scheda dice per cosa è attivato il joypad, e dalla prova al
    /// banco al volo c'è un gesto solo. Il passaggio manda «Disattiva» e, solo con il
    /// joypad spento e senza blocchi del runtime, «Attiva il joypad» per il volo; con la
    /// scheda armata è spento con il motivo del runtime; con un effetto da confermare apre
    /// la stessa domanda del pulsante.
    #[test]
    fn the_switch_from_bench_to_flight_is_one_gesture() {
        let mut s = free();
        s.activation = Some(Activation::Bench);
        s.activate_blocker = Some(gc_core::pilot::safety::ALREADY_ACTIVE.into());
        s.deactivate_blocker = None;
        let rec = Rec::default();
        let mut tab = FlightTab::new();
        let mut d = Drive::new();
        let shown = d.frame(Vec::new(), &mut tab, &s, &rec);
        assert!(find(&shown, activation_words(Some(Activation::Bench))).is_some());
        assert!(find(&shown, ACTIVATE).is_none(), "il posto è del passaggio");
        d.click(SWITCH_TO_FLIGHT, &mut tab, &s, &rec);
        assert_eq!(*rec.sent.borrow(), [Intent::Deactivate]);
        // Il runtime spegne il joypad: parte l'attivazione per il volo.
        let mut off = free();
        off.activation = None;
        d.frame(Vec::new(), &mut tab, &off, &rec);
        assert_eq!(
            *rec.sent.borrow(),
            [
                Intent::Deactivate,
                Intent::Activate(Activation::Flight, None)
            ]
        );
        // Con la scheda armata il runtime non lascia disattivare: spento, con il motivo.
        let mut armed = s.clone();
        armed.deactivate_blocker = Some(gc_core::pilot::safety::DEACTIVATE_ARMED.into());
        let rec = Rec::default();
        let mut tab = FlightTab::new();
        d.click(SWITCH_TO_FLIGHT, &mut tab, &armed, &rec);
        let shown = d.frame(Vec::new(), &mut tab, &armed, &rec);
        assert!(rec.sent.borrow().is_empty());
        assert!(find(&shown, gc_core::pilot::safety::DEACTIVATE_ARMED).is_some());
        // Spento con un blocco dell'attivazione per il volo: il passaggio si ferma dopo
        // «Disattiva», e «Attiva il joypad» dice il motivo.
        let rec = Rec::default();
        let mut tab = FlightTab::new();
        d.click(SWITCH_TO_FLIGHT, &mut tab, &s, &rec);
        let mut blocked = free();
        blocked.activate_blocker = Some("Joypad vivo: Nessun joypad".into());
        let shown = d.frame(Vec::new(), &mut tab, &blocked, &rec);
        assert_eq!(*rec.sent.borrow(), [Intent::Deactivate]);
        assert!(find(&shown, "Joypad vivo: Nessun joypad").is_some());
        // Con un effetto (scheda armata dopo il disattiva): la stessa domanda del pulsante.
        let rec = Rec::default();
        let mut tab = FlightTab::new();
        d.click(SWITCH_TO_FLIGHT, &mut tab, &s, &rec);
        let mut effect = free();
        effect.activate_effect = Some(EFFECT);
        let shown = d.frame(Vec::new(), &mut tab, &effect, &rec);
        assert!(find(&shown, ACTIVATE_QUESTION).is_some());
        assert_eq!(*rec.sent.borrow(), [Intent::Deactivate]);
    }

    pub(crate) fn pad_info(name: &str) -> PadInfo {
        PadInfo {
            guid: "030000005e040000e002000000007801".into(),
            name: name.into(),
            style: PadStyle::Xbox,
            bus: PadBus::Wireless,
            sensors: false,
            sdl_mapping: String::new(),
        }
    }

    pub(crate) fn alive(battery: PadBattery) -> PilotStatus {
        let mut s = quiet();
        s.health = PadHealth::Alive;
        s.snapshot = Some(gc_core::pilot::PadSnapshot {
            pad: Some(pad_info("Xbox Wireless Controller")),
            taken_at: Instant::now(),
            life_at: None,
            life_hz: 200.0,
            axes: [0.0; gc_core::pilot::AXES],
            buttons: 0,
            battery,
            disconnected_at: None,
            twins: false,
        });
        s
    }

    #[test]
    fn the_pad_menu_names_bus_and_guid() {
        assert_eq!(
            pad_text(&pad_info("Xbox Wireless Controller")),
            "Xbox Wireless Controller · Bluetooth · 03000000"
        );
    }

    /// Le 11 voci con i testi più lunghi che il runtime dà, da sistemare o in avviso.
    pub(crate) fn worst_items() -> Vec<CheckItem> {
        let long = |label, detail: &str, source| CheckItem {
            id: CheckId::Heartbeat,
            state: CheckState::Fail,
            label,
            detail: detail.to_string(),
            source,
        };
        vec![
            long("HEARTBEAT della scheda", "Ultimo HEARTBEAT 123456 ms fa: massimo 1500 ms (scelta della procedura)", "HEARTBEAT"),
            long("Parametri di sicurezza", "Da sistemare: FS_GCS_ENABLE 0 (serve 1, RTL); RC_OPTIONS 32 (serve il bit 0 acceso, «ignora la ricevente»); MAV_GCS_SYSID senza valore (non letto, in dubbio o assente sulla scheda); RC2: RC2_TRIM 1510 (serve (RC2_MIN + RC2_MAX)/2)", "PARAM_VALUE"),
            // La prova non fatta, in volo: l'avviso più lungo della voce, che non blocca.
            CheckItem {
                id: CheckId::BenchPass,
                state: CheckState::Warn,
                label: "Prova al banco",
                detail: gc_core::pilot::preflight::BENCH_NOT_DONE.into(),
                source: "configurazione di G-Controller",
            },
            long("Joypad vivo", "Due joypad con lo stesso GUID collegati: scollegane uno; segnale di vita a 200 Hz", "SDL3, orologio di G-Controller"),
            long("Batteria del joypad", "18 %, in carica: per armare serve almeno il 20 % (scelta della procedura)", "SDL_GetGamepadPowerInfo"),
            long("Eco della scheda", "Canale 3 atteso 1500 µs, letto 1512 µs: oltre ± 2 µs (scelta della procedura)", "RC_CHANNELS"),
            long("Uscita neutra", "Uscita x −1000, y 1000, z 0, r −1000: serve x 0, y 0, z 500, r 0", "catena di sagomatura"),
            long("Modo di volo", "Stabilize: serve AltHold, Loiter o PosHold", "custom_mode dell'HEARTBEAT"),
            CheckItem {
                id: CheckId::LossPolicy,
                state: CheckState::Info,
                label: "Politica in caso di perdita",
                detail: "il modo attuale, poi Land".into(),
                source: "GPS_RAW_INT, HOME_POSITION",
            },
            long("Collegamento", "Nessun HEARTBEAT negli ultimi 1500 ms (scelta della procedura): perdite non misurabili", "MAVLink"),
            long("Installazione", "SDL3 non della versione attesa; Risparmio energetico del Wi-Fi del Pi da confermare spento", "Pi, MSI"),
        ]
    }

    /// Il blocco più lungo che il runtime mette accanto ad «Attiva».
    const LONGEST_BLOCKER: &str = gc_core::calib::CALIB_BUSY_WHY;

    /// Il caso peggiore: ogni riquadro pieno dei testi più lunghi, il joypad non
    /// attivato con il blocco più lungo accanto ad «Attiva».
    pub(crate) fn worst() -> PilotStatus {
        let mut s = alive(PadBattery::Percent {
            pct: 100,
            charging: true,
        });
        s.preflight = worst_items();
        s.flight_blockers = vec![LONGEST_BLOCKER.into()];
        s.activate_blocker = Some(LONGEST_BLOCKER.into());
        s.deactivate_blocker = Some(gc_core::pilot::safety::NOT_ACTIVE.into());
        s.armed = None;
        s.bench_valid = Some(true);
        s.config_error = Some(unreadable());
        s.reader_error =
            Some("SDL3.dll non trovata accanto a gc-app.exe: il joypad vero non si legge".into());
        // I pulsanti dai nomi più lunghi, ignorati fino al rilascio.
        s.muted = vec![
            PadButton::DpadLeft,
            PadButton::DpadRight,
            PadButton::LeftTrigger,
            PadButton::RightTrigger,
        ];
        if let Some(snap) = s.snapshot.as_mut() {
            snap.buttons = s.muted.iter().fold(0, |m, b| m | b.bit());
        }
        s.pads = vec![
            pad_info("Controller wireless per Xbox con un nome molto lungo dato da Windows"),
            pad_info("DualSense Wireless Controller"),
        ];
        let mut commands: Vec<CommandRecord> = (1..=4)
            .map(|i| {
                record(
                    i,
                    VehicleCommand::Aux {
                        function: 300,
                        position: AuxPosition::Middle,
                    },
                    Some(CommandResult::Refused(Refusal::BoardUnconfirmed)),
                )
            })
            .collect();
        // Un modo accettato che l'HEARTBEAT non dice ancora: «in attesa dell'HEARTBEAT».
        commands.push(record(
            5,
            VehicleCommand::SetMode(FlightMode::Loiter),
            Some(CommandResult::Accepted),
        ));
        s.commands = commands;
        s.notices = VecDeque::from(vec![
            (
                Instant::now(),
                gc_core::pilot::safety::DEACTIVATE_ARM_PENDING.to_string()
            );
            5
        ]);
        s
    }

    /// Quello che la pagina legge oltre allo stato del pilota.
    #[derive(Default)]
    pub(crate) struct Extra {
        selected: Option<String>,
        last_text: Option<String>,
        mode: Option<u32>,
        config: Option<gc_core::pilot::config::PadConfig>,
    }

    /// Il caso peggiore di `Extra`: scelto il joypad dal nome lungo, l'ultimo testo della
    /// scheda di 50 caratteri, un modo diverso da quello chiesto e la prova al banco
    /// superata con la data.
    fn worst_extra(s: &PilotStatus) -> Extra {
        let mut config =
            gc_core::pilot::config::PadConfig::defaults(&s.pads[0].guid, &s.pads[0].name);
        config.bench = gc_core::pilot::config::BenchPass::for_config(
            &config,
            gc_core::pilot::fake::FAKE_MAPPING,
            gc_core::pilot::config::PassFacts {
                date: "2026-12-03".into(),
                gc_version: "0.2.2".into(),
                sdl_version: "3.4.20".into(),
                board: "FC_RPi3".into(),
                measures: Vec::new(),
                attempts: vec![gc_core::pilot::config::StepAttempts {
                    step: "Eco delle levette".into(),
                    discarded: 0,
                    failures: 0,
                }],
            },
        )
        .ok();
        assert!(config.bench.is_some(), "prova al banco di prova");
        Extra {
            selected: Some(s.pads[0].guid.clone()),
            last_text: Some("PreArm: Throttle below failsafe, check FS_THR_VAL".into()),
            mode: Some(FlightMode::AltHold.number()),
            config: Some(config),
        }
    }

    fn view_of<'a>(s: &'a PilotStatus, x: &'a Extra, width: f32) -> JoypadView<'a> {
        JoypadView {
            status: s,
            config: x.config.as_ref(),
            mode: x.mode,
            selected: x.selected.clone(),
            last_text: x.last_text.clone(),
            pilot_y_expo: None,
            width,
        }
    }

    /// I fatti dell'installazione che `Rec::install` dà; `None`: quelli predefiniti.
    pub(crate) type Install = Option<Result<InstallFacts, ConfigError>>;

    /// Uno stato della scheda per le prove di disposizione.
    pub(crate) struct State {
        name: &'static str,
        status: PilotStatus,
        install: Install,
        extra: Extra,
    }

    pub(crate) fn every_state() -> Vec<State> {
        let state = |name, status: PilotStatus, install| {
            let extra = if status.pads.is_empty() {
                Extra::default()
            } else {
                worst_extra(&status)
            };
            State {
                name,
                status,
                install,
                extra,
            }
        };
        let newer = disarmed_with(ConfigError::NewerSchema(9));
        let mut active = alive(PadBattery::NoBattery);
        active.activation = Some(Activation::Flight);
        active.armed = Some(false);
        active.preflight = worst_items();
        active.activate_blocker = Some(gc_core::pilot::safety::ALREADY_ACTIVE.into());
        active.deactivate_blocker = None;
        let mut unknown = worst();
        unknown.config_error = None;
        unknown.activation = Some(Activation::Flight);
        unknown.activate_blocker = Some(gc_core::pilot::safety::ALREADY_ACTIVE.into());
        unknown.deactivate_blocker = Some(gc_core::pilot::safety::DEACTIVATE_UNKNOWN.into());
        let mut effect = worst();
        effect.armed = Some(true);
        effect.flight_blockers.clear();
        effect.activate_blocker = None;
        effect.activate_effect = Some(EFFECT);
        // n4-3 della ri-revisione 4 del task 25: il perché più lungo della prova che non vale.
        let mut withdrawn = worst();
        withdrawn.bench_valid = Some(false);
        withdrawn.bench_invalid = Some(gc_core::pilot::config::BENCH_WITHDRAWN_IN_FILE.into());
        // Lavoro E: attivato per la prova al banco con la scheda armata, il passaggio al volo
        // spento con il motivo più lungo del runtime.
        let mut at_bench = worst();
        at_bench.config_error = None;
        at_bench.activation = Some(Activation::Bench);
        at_bench.activate_blocker = Some(gc_core::pilot::safety::ALREADY_ACTIVE.into());
        at_bench.deactivate_blocker = Some(gc_core::pilot::safety::DEACTIVATE_UNKNOWN.into());
        let unreadable_install = || {
            Some(Err(ConfigError::InstallUnreadable {
                reason: "data non vera: 2026-13-45 (serve AAAA-MM-GG)".into(),
            }))
        };
        vec![
            state("partenza", quiet(), None),
            state(
                "joypad vivo attivato",
                active,
                Some(Ok(InstallFacts {
                    pi_wifi_powersave_off: Some("2026-12-03".into()),
                })),
            ),
            state("schema più recente", newer, None),
            state(
                "caso peggiore, non attivato e bloccato",
                worst(),
                unreadable_install(),
            ),
            state("attivato, armamento ignoto", unknown, None),
            state(
                "scheda armata, attivazione con effetto",
                effect,
                unreadable_install(),
            ),
            state(
                "prova smentita e ancora nel file",
                withdrawn,
                unreadable_install(),
            ),
            state("attivato per la prova al banco, armata", at_bench, None),
        ]
    }

    /// Il joypad finto che non fa niente: le prove di disposizione.
    struct NoPad;

    impl crate::pages::joypad::fakepad::FakeControls for NoPad {
        fn set_axis(&self, _a: gc_core::pilot::PadAxis, _v: f32) {}
        fn set_button(&self, _b: gc_core::pilot::PadButton, _down: bool) {}
        fn set_silent(&self, _on: bool) {}
        fn set_connected(&self, _on: bool) {}
        fn set_twin(&self, _on: bool) {}
        fn set_life_on_change_only(&self, _on: bool) {}
        fn set_battery(&self, _b: PadBattery) {}
    }

    /// La chiave del pulsante che, nelle prove di disegno con le domande aperte, porta
    /// le parole di un clic appena scartato: uno che nello stato `s` è acceso.
    fn refused_key(s: &PilotStatus) -> &'static str {
        if s.activate_effect.is_some() && s.activate_blocker.is_none() {
            KEY_ACTIVATE_YES
        } else if s.activate_blocker.is_none() {
            KEY_ACTIVATE
        } else if s.deactivate_blocker.is_none() {
            KEY_DEACTIVATE
        } else {
            KEY_WIFI
        }
    }

    /// Ogni stato della scheda «Volo», con le domande chiuse e aperte (la domanda di
    /// «Riparti» con l'esito di un «Riparti», l'errore di una conferma del Wi-Fi, la
    /// domanda dell'attivazione con un effetto e le parole di un clic scartato accanto a
    /// un pulsante), il selettore delle schede sopra e il pannello del joypad finto sotto
    /// (acceso e, con le domande aperte, spento da un collegamento vero): nessun testo
    /// tagliato, accorciato o sovrapposto. Un contesto per tema e scala.
    fn sweep(sizes: &[egui::Vec2], scales: &[f32]) {
        use crate::pages::joypad::fakepad::FakePanel;
        use crate::pages::joypad::ui::Tab;
        for kind in [ThemeKind::Dark, ThemeKind::Light] {
            let t = theme::tokens(kind);
            for &ppp in scales {
                let ctx = testkit::context(kind, ppp);
                for &size in sizes {
                    for st in every_state() {
                        let s = &st.status;
                        for ask in [false, true] {
                            let rec = Rec::default();
                            *rec.install.borrow_mut() = st.install.clone();
                            let mut tab = FlightTab::new();
                            if ask {
                                tab.reset_ask = true;
                                tab.reset_done = Some(Err(ConfigError::Armed));
                                tab.wifi_error = Some(
                                    ConfigError::Io("accesso negato a installazione.toml".into())
                                        .to_string(),
                                );
                                tab.activate_ask = s.activate_effect;
                                tab.guard = ClickGuard::refused(refused_key(s));
                                // m-5 della revisione: la riga del passaggio fermato, con il
                                // perché più lungo del runtime.
                                tab.activator
                                    .stop(gc_core::pilot::safety::DEACTIVATE_UNKNOWN.into(), s);
                                // m2-2 della ri-revisione: la nota più lunga del joypad
                                // ricordato, accanto al menu.
                                tab.pad_note = Some(crate::app::pad_memory::NOT_SAVED_PAD);
                            }
                            let mut fake = FakePanel::new();
                            let what =
                                format!("{}{}", st.name, if ask { ", domande aperte" } else { "" });
                            let case = testkit::case(size, kind, ppp, &what);
                            let shot = testkit::draw(
                                &ctx,
                                size,
                                egui::style::ScrollStyle::solid(),
                                |ui| {
                                    let options: Vec<(Option<Icon>, &str)> =
                                        Tab::ALL.iter().map(|x| (None, x.label())).collect();
                                    widgets::segmented(ui, &t, &options, 0, true);
                                    ui.add_space(PANEL_GAP);
                                    let v = view_of(s, &st.extra, ui.available_width());
                                    tab.draw(ui, &t, &v, &rec);
                                    ui.add_space(PANEL_GAP);
                                    fake.ui(ui, &t, s, ask, &NoPad);
                                },
                            );
                            testkit::check(&shot, &case);
                            if ask {
                                assert!(
                                    shot.texts.iter().any(|d| d.text == crate::banner::REFUSED),
                                    "{case}: mancano le parole del clic scartato"
                                );
                            }
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn the_flight_tab_draws_whole_at_the_minimum_window() {
        sweep(&[testkit::SIZES[0]], &[1.0, 2.0]);
    }

    #[test]
    #[ignore = "lenta: le due finestre a tutte le scale, la fa girare il coordinatore"]
    fn the_flight_tab_draws_whole_everywhere() {
        sweep(&testkit::SIZES, &testkit::SCALES);
    }
}
