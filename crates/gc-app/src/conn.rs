//! Riquadro di collegamento in fondo alla barra laterale: protocollo (UDP, TCP o il
//! simulatore), indirizzo, Collega / Scollega e lo stato del collegamento; e, per il
//! binario stretto della schermata di volo, il punto dell'heartbeat e l'icona dello
//! stato. Il simulatore è il veicolo finto dentro il programma, su loopback: vive
//! solo mentre è il collegamento, e finché c'è lo dice la scritta «SIMULATORE».

use std::net::SocketAddr;
use std::path::PathBuf;
use std::time::Duration;

use eframe::egui::{self, Button, Color32, Margin, RichText, TextEdit, Ui, Vec2};
use gc_core::link::{Command, Gcs, LinkState, LinkStats};
use gc_core::sim::{FakeVehicle, SimBoard, SimMemory};
use gc_core::transport::Endpoint;

use crate::app::SIM_ADDRESS;
use crate::banner::ClickGuard;
use crate::calib_ui;
use crate::fmt::num;
use crate::theme::{Face, Tokens};
use crate::widgets::ShowSettled;
use crate::widgets::{self, Icon};

const KEY_PROTO: &str = "link.proto";
const KEY_UDP: &str = "link.udp";
const KEY_TCP: &str = "link.tcp";

/// Il pulsante che chiude il collegamento: le pagine che lo nominano usano questo.
pub const DISCONNECT: &str = "Scollega";

const UDP_DEFAULT: &str = "0.0.0.0:14550";
const TCP_DEFAULT: &str = "192.168.100.204:5760";

/// Su UDP, dopo questo tempo in "In attesa del drone", il suggerimento del firewall.
const UDP_HINT_AFTER: Duration = Duration::from_secs(5);

/// Un battito dura questo tempo: il punto del collegamento si accende a ogni heartbeat.
const BEAT_FLASH: Duration = Duration::from_millis(150);

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Proto {
    Udp,
    Tcp,
    /// Il veicolo finto dentro il programma.
    Sim,
}

/// Le scelte del protocollo, nell'ordine del selettore.
const PROTOCOLS: [(Proto, &str); 3] = [
    (Proto::Udp, "UDP"),
    (Proto::Tcp, "TCP"),
    (Proto::Sim, "Simulatore"),
];

/// La scritta che dice che i dati sono del simulatore, nel riquadro, nel piè di
/// pagina e nella riga di stato della schermata di volo.
pub const SIM_MARK: &str = "SIMULATORE";

/// Stato del riquadro: protocollo e indirizzi si ricordano tra una sessione e l'altra
/// (il simulatore no: all'avvio la scelta è sempre UDP o TCP).
pub struct ConnPanel {
    proto: Proto,
    udp: String,
    tcp: String,
    error: Option<String>,
    /// Da quando il collegamento è "In attesa del drone", nel tempo del giro.
    waiting_since: Option<f64>,
    /// Il tempo dell'ultimo giro (`track`), in secondi: quello di egui, che eframe
    /// prende dall'orologio monotono e le prove fanno andare avanti a passi. È lui,
    /// non l'orologio vero letto durante il disegno, a decidere quando compare
    /// l'avviso del firewall: lo stesso ingresso dà lo stesso disegno a qualunque
    /// velocità della macchina.
    now: f64,
    /// Il veicolo finto, vivo solo mentre il simulatore è il collegamento: parte con
    /// Collega e si ferma con Scollega o quando il collegamento non riesce.
    sim: Option<FakeVehicle>,
    /// Dove il veicolo finto manda e la GCS ascolta: sempre su loopback.
    sim_address: SocketAddr,
    /// Dove il veicolo finto tiene i suoi parametri fra un avvio e l'altro. Di
    /// fabbrica da nessuna parte: lo sceglie `GcApp::new` (`default_sim_memory`), così
    /// le prove non toccano mai la cartella dell'utente.
    sim_memory: SimMemory,
    /// La guardia del clic dei due pulsanti della scheda finta.
    board_guard: ClickGuard,
    /// La scheda scelta con l'ultimo pulsante: finché il veicolo finto si riavvia il
    /// riquadro lo dice.
    board_chosen: Option<SimBoard>,
}

impl ConnPanel {
    pub fn load(storage: Option<&dyn eframe::Storage>) -> ConnPanel {
        let get = |key: &str, default: &str| {
            storage
                .and_then(|s| s.get_string(key))
                .unwrap_or_else(|| default.to_string())
        };
        ConnPanel {
            proto: if get(KEY_PROTO, "udp") == "tcp" {
                Proto::Tcp
            } else {
                Proto::Udp
            },
            udp: get(KEY_UDP, UDP_DEFAULT),
            tcp: get(KEY_TCP, TCP_DEFAULT),
            error: None,
            waiting_since: None,
            now: 0.0,
            sim: None,
            sim_address: SIM_ADDRESS,
            sim_memory: SimMemory::Off,
            board_guard: ClickGuard::default(),
            board_chosen: None,
        }
    }

    /// Il file in cui il simulatore tiene la sua scheda:
    /// `%APPDATA%\G-Controller\simulatore\scheda.parm`, accanto alla cartella del
    /// joypad e a quella dei registri; senza `APPDATA` la scheda non si ricorda, e lo
    /// dice il riquadro.
    pub fn default_sim_memory() -> SimMemory {
        Self::sim_memory_in(std::env::var_os("APPDATA"))
    }

    /// Dove tiene la scheda con la cartella dei dati `appdata`, se c'è.
    pub(crate) fn sim_memory_in(appdata: Option<std::ffi::OsString>) -> SimMemory {
        match appdata {
            Some(dir) => SimMemory::File(
                PathBuf::from(dir)
                    .join("G-Controller")
                    .join("simulatore")
                    .join("scheda.parm"),
            ),
            None => SimMemory::Unavailable(
                "La scheda finta non si ricorda fra un avvio e l'altro: la cartella dei dati non c'è (APPDATA non impostata)."
                    .to_string(),
            ),
        }
    }

    /// Per le prove: i pulsanti della scheda finta tornano come mai disegnati, e un clic
    /// subito dopo la loro comparsa è sotto la guardia.
    #[cfg(test)]
    pub(crate) fn forget_board_buttons(&mut self) {
        self.board_guard = ClickGuard::default();
    }

    /// Dove il prossimo simulatore tiene la sua scheda (`FakeVehicle::try_simulator`).
    pub fn set_sim_memory(&mut self, memory: SimMemory) {
        self.sim_memory = memory;
    }

    /// Per `--sim`: sceglie il simulatore e si collega, come con Collega.
    pub fn start_simulator(&mut self, gcs: &Gcs) {
        self.proto = Proto::Sim;
        self.connect(gcs);
    }

    /// Il simulatore non si ricorda: resta il protocollo vero scelto prima.
    pub fn save(&self, storage: &mut dyn eframe::Storage) {
        match self.proto {
            Proto::Udp => storage.set_string(KEY_PROTO, "udp".to_string()),
            Proto::Tcp => storage.set_string(KEY_PROTO, "tcp".to_string()),
            Proto::Sim => {}
        }
        storage.set_string(KEY_UDP, self.udp.clone());
        storage.set_string(KEY_TCP, self.tcp.clone());
    }

    /// Il veicolo finto, mentre il simulatore è il collegamento.
    pub fn simulator(&self) -> Option<&FakeVehicle> {
        self.sim.as_ref()
    }

    /// I dati sono del simulatore: va detto dovunque si mostra il collegamento.
    pub fn simulating(&self) -> bool {
        self.sim.is_some()
    }

    /// Il protocollo e l'indirizzo scelti, come si scrivono nel tooltip del binario
    /// stretto ("UDP 0.0.0.0:14550", "Simulatore 127.0.0.1:14550").
    pub fn address_text(&self) -> String {
        match self.proto {
            Proto::Udp => format!("UDP {}", self.udp),
            Proto::Tcp => format!("TCP {}", self.tcp),
            Proto::Sim => format!("Simulatore {}", self.sim_address),
        }
    }

    /// Per le prove disegnate: l'errore dell'indirizzo, come dopo «Collega» con un
    /// indirizzo sbagliato.
    #[cfg(test)]
    pub(crate) fn set_error(&mut self, error: &str) {
        self.error = Some(error.to_string());
    }

    /// Per le prove: l'indirizzo del protocollo scelto, come scritto nel campo.
    #[cfg(test)]
    pub(crate) fn set_address(&mut self, address: &str) {
        if let Some(field) = self.address_mut() {
            *field = address.to_string();
        }
    }

    /// Per le prove: il simulatore su un'altra porta di loopback, libera, così le
    /// prove non si contendono la 14550.
    #[cfg(test)]
    pub(crate) fn set_sim_address(&mut self, address: SocketAddr) {
        self.sim_address = address;
    }

    /// Per le prove a passi: il simulatore `vehicle` già collegato, che la prova fa
    /// girare (`gc_core::stepped::SteppedNet`), come dopo «Simulatore» e «Collega».
    #[cfg(test)]
    pub(crate) fn attach_simulator(&mut self, vehicle: FakeVehicle) {
        self.proto = Proto::Sim;
        self.error = None;
        self.sim = Some(vehicle);
    }

    /// Per le prove: l'attesa del drone, se c'è, cominciata `ago` prima dell'ultimo
    /// giro, come dopo un'attesa vera.
    #[cfg(test)]
    pub(crate) fn set_waited(&mut self, ago: Duration) {
        if let Some(since) = &mut self.waiting_since {
            *since = self.now - ago.as_secs_f64();
        }
    }

    /// Il campo dell'indirizzo del protocollo scelto; il simulatore non ne ha uno.
    fn address_mut(&mut self) -> Option<&mut String> {
        match self.proto {
            Proto::Udp => Some(&mut self.udp),
            Proto::Tcp => Some(&mut self.tcp),
            Proto::Sim => None,
        }
    }

    fn endpoint(&self) -> Result<Endpoint, String> {
        match self.proto {
            Proto::Udp => parse_address(&self.udp).map(|listen| Endpoint::Udp { listen }),
            Proto::Tcp => parse_address(&self.tcp).map(|remote| Endpoint::Tcp { remote }),
            Proto::Sim => Ok(Endpoint::Udp {
                listen: self.sim_address,
            }),
        }
    }

    /// Collega: con il simulatore prima parte il veicolo finto. Un errore resta
    /// nel riquadro e non manda niente.
    fn connect(&mut self, gcs: &Gcs) {
        let endpoint = match self.endpoint() {
            Ok(endpoint) => endpoint,
            Err(message) => {
                self.error = Some(message);
                return;
            }
        };
        // Il simulatore si dice al collegamento con l'indirizzo del veicolo finto partito
        // qui (`LinkStats::simulator`): il collegamento ascolta solo lui, e il runtime del
        // pilota lascia il joypad finto solo con lui. Un altro mittente sulla stessa porta
        // non è mai il simulatore.
        let command = if self.proto == Proto::Sim {
            // Il veicolo di prima si ferma prima che il nuovo apra il suo registro.
            self.stop_simulator();
            let started = FakeVehicle::try_simulator_with_clock(
                self.sim_address,
                self.sim_memory.clone(),
                crate::simlog::local_clock,
            )
            .and_then(|vehicle| match vehicle.local_addr() {
                Some(fake) => Ok((vehicle, fake)),
                None => Err(std::io::Error::other(
                    "il veicolo finto non ha un indirizzo",
                )),
            });
            match started {
                Ok((vehicle, fake)) => {
                    self.sim = Some(vehicle);
                    Command::ConnectSimulator {
                        listen: self.sim_address,
                        fake,
                    }
                }
                Err(e) => {
                    self.error = Some(format!("Il simulatore non è partito: {e}"));
                    return;
                }
            }
        } else {
            Command::Connect(endpoint)
        };
        self.error = None;
        gcs.send(command);
    }

    /// Scollega: si chiude il collegamento e si ferma il simulatore, aspettando i
    /// suoi thread (il suo socket si chiude con loro).
    fn disconnect(&mut self, gcs: &Gcs) {
        gcs.send(Command::Disconnect);
        self.stop_simulator();
    }

    /// Ferma il simulatore, se c'è, e aspetta la sua scrittura finale sul file.
    pub(crate) fn stop_simulator(&mut self) {
        if let Some(vehicle) = self.sim.take() {
            vehicle.stop();
        }
    }

    /// Tiene il conto di da quando si aspetta il drone, e ferma il simulatore quando
    /// il suo collegamento non c'è più (non riuscito, o chiuso): mai un veicolo finto
    /// acceso senza un collegamento che lo mostra.
    /// `now` è il tempo del giro in secondi (`egui::InputState::time`).
    pub(crate) fn track(&mut self, state: &LinkState, now: f64) {
        self.now = now;
        if *state == LinkState::WaitingForVehicle {
            self.waiting_since.get_or_insert(now);
        } else {
            self.waiting_since = None;
        }
        if matches!(state, LinkState::Disconnected | LinkState::Failed(_)) {
            self.stop_simulator();
        }
    }

    /// Su UDP, dopo 5 s di attesa senza drone: le due cause più comuni, il firewall di
    /// Windows (la richiesta di permesso chiusa senza rispondere) e un'altra ground
    /// station che tiene la porta. Su TCP il suggerimento è quello del collegamento
    /// (un solo client). L'installazione non aggiunge regole al firewall: è una scelta
    /// che resta a chi usa il PC.
    fn udp_hint(&self, now: f64) -> Option<String> {
        let waited = self
            .waiting_since
            .is_some_and(|since| now - since >= UDP_HINT_AFTER.as_secs_f64());
        if self.proto != Proto::Udp || !waited {
            return None;
        }
        let port = parse_address(&self.udp).map_or_else(
            |_| "la porta".to_string(),
            |a| format!("la porta {}", a.port()),
        );
        Some(format!(
            "Nessun drone da più di 5 s. Controlla che Windows Firewall lasci passare \
             G-Controller sulle reti private e chiudi le altre ground station che usano \
             {port}."
        ))
    }

    pub fn ui(&mut self, ui: &mut Ui, t: &Tokens, gcs: &Gcs, link: &LinkStats) {
        // Il conto dell'attesa e il tempo del giro li tiene `GcApp::ui` con `track`, a
        // ogni giro: qui si leggono soltanto.
        let now = self.now;
        let idle = matches!(link.state, LinkState::Disconnected | LinkState::Failed(_));
        ui.vertical(|ui| {
            ui.spacing_mut().item_spacing.y = 8.0;
            ui.horizontal(|ui| {
                state_mark(ui, t, link);
                ui.label(
                    RichText::new(state_word(&link.state))
                        .font(Face::Semibold.font(13.0))
                        .color(t.tx),
                );
            });
            if self.simulating() {
                sim_mark(ui, t);
                ui.add(
                    egui::Label::new(
                        RichText::new("Dati simulati dal programma, nessuna scheda vera")
                            .font(Face::Body.font(12.0))
                            .color(t.tx2),
                    )
                    .wrap(),
                );
                self.board_ui(ui, t);
            }
            if let Some(hint) = &link.hint {
                notice(ui, t, hint);
            }
            if let Some(hint) = self.udp_hint(now) {
                notice(ui, t, &hint);
            }
            if let LinkState::Failed(error) = &link.state {
                notice(ui, t, &error.to_string());
            }
            if self.simulating() {
                // Il protocollo non si cambia da collegati: il selettore e il campo
                // dell'indirizzo lasciano il posto a una riga sola, e lo spazio va alle
                // frasi e ai pulsanti della scheda finta (il riquadro sta nel binario, che
                // a 640 px di altezza non ne ha da perdere).
                ui.add(
                    egui::Label::new(
                        RichText::new(format!("Veicolo finto su {}", self.sim_address))
                            .font(Face::Num.font(12.0))
                            .color(t.tx2),
                    )
                    .wrap(),
                );
            } else {
                ui.add_enabled_ui(idle, |ui| {
                    let options = PROTOCOLS.map(|(_, name)| (None, name));
                    let selected = PROTOCOLS
                        .iter()
                        .position(|(p, _)| *p == self.proto)
                        .unwrap_or(0);
                    if let Some(i) = widgets::segmented(ui, t, &options, selected, true) {
                        if let Some((proto, _)) = PROTOCOLS.get(i) {
                            self.proto = *proto;
                        }
                        self.error = None;
                    }
                    let caption = match self.proto {
                        Proto::Udp => "Ascolta su",
                        Proto::Tcp => "Scheda a",
                        Proto::Sim => "Veicolo finto su questo PC",
                    };
                    ui.label(widgets::caps_label(t, caption));
                    let sim_address = self.sim_address.to_string();
                    match self.address_mut() {
                        Some(address) => {
                            let edit = TextEdit::singleline(address)
                                .font(Face::Num.font(12.0))
                                .desired_width(f32::INFINITY)
                                .margin(Margin::symmetric(8, 6));
                            if ui.add(edit).changed() {
                                self.error = None;
                            }
                        }
                        None => {
                            ui.label(
                                RichText::new(sim_address)
                                    .font(Face::Num.font(12.0))
                                    .color(t.tx2),
                            );
                        }
                    }
                });
            }
            if let Some(error) = &self.error {
                notice(ui, t, error);
            }
            let width = ui.available_width();
            if idle {
                let label = RichText::new("Collega")
                    .font(Face::Semibold.font(13.0))
                    .color(t.acc_ink);
                let button = Button::new(label)
                    .fill(t.acc)
                    .stroke(egui::Stroke::NONE)
                    .min_size(Vec2::new(width, 32.0));
                if ui.add(button).clicked() {
                    self.connect(gcs);
                }
            } else if ui
                .add(Button::new(DISCONNECT).min_size(Vec2::new(width, 32.0)))
                .clicked()
            {
                self.disconnect(gcs);
            }
            if link.state == LinkState::Connected {
                let rate = num(Some(f64::from(link.msgs_per_sec)), 0);
                ui.label(
                    RichText::new(format!("{rate} msg/s"))
                        .font(Face::NumStrong.font(12.0))
                        .color(t.tx2),
                );
            }
        });
    }
}

/// I due pulsanti della scheda finta: quale scheda, la parola e la chiave della guardia.
const BOARDS: [(SimBoard, &str, &str); 2] = [
    (
        SimBoard::Configured,
        "Scheda configurata",
        "scheda-configurata",
    ),
    (SimBoard::New, "Scheda nuova", "scheda-nuova"),
];

impl ConnPanel {
    /// La parte della scheda finta del riquadro, con il simulatore collegato: quello
    /// che la memoria su file ha da dire (il file che non andava, le righe scartate, un
    /// salvataggio fallito), i pulsanti «Scheda configurata» (i valori consigliati) e
    /// «Scheda nuova» (quelli di fabbrica, per esercitarsi nella configurazione) e,
    /// mentre la scheda si riavvia con la scelta, lo dice. Da armata i pulsanti sono
    /// spenti e il motivo è scritto una volta; il clic passa dalla guardia del clic. Dopo
    /// la scelta il veicolo finto si riavvia e la GCS riscarica i parametri come dopo un
    /// riavvio vero.
    fn board_ui(&mut self, ui: &mut Ui, t: &Tokens) {
        let Some(vehicle) = self.sim.as_ref() else {
            return;
        };
        for note in vehicle.board_notes() {
            notice(ui, t, &note);
        }
        ui.label(widgets::caps_label(t, "Scheda finta"));
        let blocked = vehicle.can_reset_board().err();
        self.board_guard.begin(ui);
        let mut chosen = None;
        for (board, label, key) in BOARDS {
            let key = (&mut self.board_guard, key);
            if calib_ui::guarded_button_off(ui, t, key, label, blocked.is_some()) {
                chosen = Some(board);
            }
        }
        if let Some(why) = blocked {
            notice(ui, t, why);
        }
        if let Some(board) = chosen {
            match vehicle.reset_board(board) {
                Ok(()) => self.board_chosen = Some(board),
                // La scheda si è armata fra il disegno dei pulsanti e il clic.
                Err(why) => {
                    self.board_chosen = None;
                    notice(ui, t, why);
                }
            }
        }
        if !vehicle.paused() && !vehicle.reset_pending() {
            self.board_chosen = None;
        }
        if let Some(board) = self.board_chosen {
            ui.add(
                egui::Label::new(
                    RichText::new(match board {
                        SimBoard::Configured => {
                            "Scheda riavviata con i valori consigliati del profilo"
                        }
                        SimBoard::New => "Scheda riavviata con i valori di fabbrica",
                    })
                    .font(Face::Body.font(12.0))
                    .color(t.tx2),
                )
                .wrap(),
            );
        }
    }
}

/// La scritta del simulatore: la pastiglia ambra con la parola, che dice in parole
/// (non con il solo colore) che i dati non vengono da una scheda. Il suo tooltip passa
/// da `widgets::tip` come tutti gli altri.
pub fn sim_mark(ui: &mut Ui, t: &Tokens) -> egui::Response {
    widgets::tip(
        widgets::chip(ui, t.warn, Icon::Info, SIM_MARK),
        "Dati del veicolo finto dentro G-Controller, non di una scheda vera",
    )
}

/// Avviso breve: icona, colore ambra e testo che va a capo.
fn notice(ui: &mut Ui, t: &Tokens, text: &str) {
    ui.horizontal_top(|ui| {
        widgets::icon(ui, Icon::Alert, 14.0, t.warn);
        ui.add(
            egui::Label::new(RichText::new(text).font(Face::Body.font(12.0)).color(t.tx2)).wrap(),
        );
    });
}

fn parse_address(text: &str) -> Result<SocketAddr, String> {
    text.trim().parse().map_err(|_| {
        "Indirizzo non valido: serve indirizzo e porta, per esempio 0.0.0.0:14550".to_string()
    })
}

/// La parola dello stato del collegamento (rail e piè di pagina).
pub fn state_word(state: &LinkState) -> String {
    match state {
        LinkState::Disconnected => "Non collegato".to_string(),
        LinkState::Connecting => "Collegamento in corso".to_string(),
        LinkState::WaitingForVehicle => "In attesa del drone".to_string(),
        LinkState::Connected => "Collegato".to_string(),
        LinkState::Lost => "Collegamento perso".to_string(),
        LinkState::Failed(_) => "Errore di collegamento".to_string(),
    }
}

/// Il segno dello stato: il punto che batte solo per Collegato, per gli altri
/// stati un'icona (sempre accanto alla parola).
pub fn state_mark(ui: &mut Ui, t: &Tokens, link: &LinkStats) {
    let tone = state_color(t, &link.state);
    match state_icon(&link.state) {
        Some(icon) => {
            widgets::icon(ui, icon, 14.0, tone);
        }
        None => {
            let beating = link.heartbeat_age.is_some_and(|age| age < BEAT_FLASH);
            widgets::dot(ui, tone.gamma_multiply(if beating { 1.0 } else { 0.55 }));
        }
    }
}

/// L'icona dello stato del collegamento, una per stato e tutte diverse, così lo
/// stato si legge anche senza il colore: spunta collegato, mezzo cerchio in
/// apertura, orologio in attesa del drone, triangolo perso, croce in errore,
/// trattino scollegato. L'unica tabella: la usano il riquadro e il piè di pagina
/// (`state_mark`, che da collegato mostra il punto che batte), il binario stretto e
/// la riga di stato della schermata di volo.
pub fn link_icon(state: &LinkState) -> Icon {
    match state {
        LinkState::Connected => Icon::Check,
        LinkState::Connecting => Icon::Half,
        LinkState::WaitingForVehicle => Icon::Clock,
        LinkState::Lost => Icon::Alert,
        LinkState::Failed(_) => Icon::Cross,
        LinkState::Disconnected => Icon::Dash,
    }
}

/// L'id del riquadro di collegamento aperto dal binario stretto.
pub fn narrow_popup_id() -> egui::Id {
    egui::Id::NULL.with("collegamento-dal-binario-stretto")
}

/// Il lato del pulsante del collegamento nel binario stretto (come le voci).
const NARROW_BUTTON: Vec2 = Vec2::new(44.0, 34.0);
/// La larghezza del riquadro di collegamento: la stessa del binario largo meno i
/// suoi margini.
const PANEL_WIDTH: f32 = 200.0;

impl ConnPanel {
    /// Il fondo del binario stretto: il punto dell'heartbeat (pieno a ogni battito da
    /// collegato, spento negli altri casi) e sotto il pulsante con l'icona dello
    /// stato, con stato e indirizzo nel tooltip del binario (`widgets::rail_tip`, a
    /// destra del bordo `edge` del binario). Il
    /// pulsante apre, accanto a sé, lo stesso riquadro di collegamento del binario largo
    /// (`ConnPanel::ui`): Collega, Scollega, il motivo di un errore, gli avvisi del
    /// collegamento e del firewall.
    pub fn narrow_ui(&mut self, ui: &mut Ui, t: &Tokens, gcs: &Gcs, link: &LinkStats, edge: f32) {
        let tone = state_color(t, &link.state);
        let beating = link.state == LinkState::Connected
            && link.heartbeat_age.is_some_and(|age| age < BEAT_FLASH);
        let state = format!("{} · {}", state_word(&link.state), self.address_text());
        let (rect, dot) = ui.allocate_exact_size(Vec2::splat(8.0), egui::Sense::hover());
        let alpha = if beating { 1.0 } else { 0.55 };
        ui.painter()
            .circle_filled(rect.center(), 4.0, tone.gamma_multiply(alpha));
        // Il punto non si clicca: il suo tooltip dice solo lo stato.
        widgets::rail_tip(&dot, edge, &state);
        let tip = format!("{state} · clic: collegamento");
        let (rect, button) = ui.allocate_exact_size(NARROW_BUTTON, egui::Sense::click());
        // Il nome per gli strumenti di accessibilità, come per un pulsante di egui.
        button.widget_info(|| egui::WidgetInfo::labeled(egui::Role::Button, true, &tip));
        let hovered = button.hovered();
        widgets::rail_tip(&button, edge, &tip);
        // Il riquadro cresce verso l'alto dal fondo del pulsante: non arriva mai sotto la
        // fascia d'allarme, e quello che non ci sta scorre.
        let room = crate::app::below_band(ui.ctx()).top();
        let max = (button.rect.bottom() - room - crate::app::POPUP_FRAME).max(0.0);
        let popup = egui::Popup::from_toggle_button_response(&button)
            .id(narrow_popup_id())
            .align(egui::RectAlign::RIGHT_END)
            // Un punto di distacco: egui porta il bordo del riquadro sul pixel fisico
            // sotto, e alle scale non intere (150 %) lo farebbe entrare di un terzo di
            // punto sul binario, sulle icone.
            .gap(1.0)
            .close_behavior(egui::PopupCloseBehavior::CloseOnClickOutside)
            .width(PANEL_WIDTH)
            .show(|ui| {
                egui::ScrollArea::vertical()
                    .id_salt("riquadro-di-collegamento-stretto")
                    .min_scrolled_height(max)
                    .max_height(max)
                    .content_margin(egui::Margin::ZERO)
                    .show_settled(ui, |ui| {
                        ui.set_width(PANEL_WIDTH);
                        self.ui(ui, t, gcs, link);
                    });
            });
        // Il riquadro sta sopra il pulsante, allineato al fondo: egui lo mette a posto
        // con l'altezza del giro prima, e un avviso che compare lo spingerebbe fuori
        // dalla finestra per un giro.
        if let Some(popup) = &popup {
            widgets::redo_if_resized(
                ui.ctx(),
                narrow_popup_id().with("altezza"),
                popup.response.rect.height(),
                "altezza del riquadro di collegamento",
            );
        }
        // Lo stato del popup si legge dopo `show`, che lo cambia nello stesso giro del
        // clic: il pulsante mostra subito se il riquadro è aperto.
        let open = egui::Popup::is_id_open(ui.ctx(), narrow_popup_id());
        if open {
            ui.painter()
                .rect_filled(rect, egui::CornerRadius::same(5), t.acc_soft);
        } else if hovered {
            ui.painter().rect_stroke(
                rect,
                egui::CornerRadius::same(5),
                egui::Stroke::new(1.0, t.acc),
                egui::StrokeKind::Inside,
            );
        }
        widgets::paint_icon(
            ui.painter(),
            egui::Rect::from_center_size(rect.center(), Vec2::splat(18.0)),
            link_icon(&link.state),
            tone,
        );
    }
}

fn state_icon(state: &LinkState) -> Option<Icon> {
    (*state != LinkState::Connected).then(|| link_icon(state))
}

pub fn state_color(t: &Tokens, state: &LinkState) -> Color32 {
    match state {
        LinkState::Connected => t.ok,
        LinkState::Connecting | LinkState::WaitingForVehicle => t.warn,
        LinkState::Lost | LinkState::Failed(_) => t.bad,
        LinkState::Disconnected => t.off,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_connected_uses_the_dot() {
        use gc_core::transport::LinkError;
        assert_eq!(state_icon(&LinkState::Connected), None);
        for state in [
            LinkState::Disconnected,
            LinkState::Connecting,
            LinkState::WaitingForVehicle,
            LinkState::Lost,
            LinkState::Failed(LinkError::Other("x".into())),
        ] {
            assert!(state_icon(&state).is_some(), "{state:?}");
        }
    }

    #[test]
    fn the_udp_hint_comes_after_5_s_of_waiting_on_udp_only() {
        let at = |ms: u32| f64::from(ms) / 1000.0;
        let mut panel = ConnPanel::load(None);
        panel.track(&LinkState::Connecting, at(0));
        assert_eq!(panel.udp_hint(at(10_000)), None);
        panel.track(&LinkState::WaitingForVehicle, at(1_000));
        // L'attesa comincia al primo disegno in attesa, non si sposta dopo.
        panel.track(&LinkState::WaitingForVehicle, at(3_000));
        assert_eq!(panel.udp_hint(at(5_999)), None);
        let hint = panel.udp_hint(at(6_000)).expect("suggerimento");
        assert!(hint.contains("Windows Firewall"), "{hint}");
        assert!(hint.contains("reti private"), "{hint}");
        assert!(hint.contains("la porta 14550"), "{hint}");
        assert!(!hint.contains("  "), "spazi doppi: {hint}");
        assert!(hint.starts_with("Nessun drone da più di 5 s."), "{hint}");
        // Collegato: l'attesa finisce e il suggerimento sparisce.
        panel.track(&LinkState::Connected, at(7_000));
        assert_eq!(panel.udp_hint(at(20_000)), None);
        // Su TCP mai (ha il suo, dal collegamento).
        panel.proto = Proto::Tcp;
        panel.track(&LinkState::WaitingForVehicle, at(0));
        assert_eq!(panel.udp_hint(at(60_000)), None);
    }

    /// Le prove del salvataggio: le chiavi in memoria.
    #[derive(Default)]
    struct Memory(std::collections::BTreeMap<String, String>);

    impl eframe::Storage for Memory {
        fn get_string(&self, key: &str) -> Option<String> {
            self.0.get(key).cloned()
        }
        fn set_string(&mut self, key: &str, value: String) {
            self.0.insert(key.to_string(), value);
        }
        fn remove_string(&mut self, key: &str) {
            self.0.remove(key);
        }
        fn flush(&mut self) {}
    }

    /// La scheda finta si ricorda in `scheda.parm` nella cartella dei dati; senza la cartella
    /// dei dati non si ricorda e lo dice a parole.
    #[test]
    fn the_board_file_is_in_the_data_folder_and_a_missing_folder_is_said() {
        let SimMemory::File(path) = ConnPanel::sim_memory_in(Some("dati".into())) else {
            panic!("con la cartella dei dati la scheda ha un file");
        };
        assert!(path.ends_with(
            PathBuf::from("G-Controller")
                .join("simulatore")
                .join("scheda.parm")
        ));
        assert!(path.starts_with("dati"));
        let SimMemory::Unavailable(words) = ConnPanel::sim_memory_in(None) else {
            panic!("senza la cartella dei dati la scheda non si ricorda");
        };
        assert!(words.contains("APPDATA") && words.ends_with('.'), "{words}");
    }

    /// Il simulatore si collega su loopback, all'indirizzo fisso, e non si ricorda:
    /// alla riapertura la scelta è il protocollo vero di prima.
    #[test]
    fn the_simulator_is_on_loopback_and_is_never_remembered() {
        assert_eq!(
            PROTOCOLS.map(|(_, name)| name),
            ["UDP", "TCP", "Simulatore"]
        );
        let mut storage = Memory::default();
        let mut panel = ConnPanel::load(None);
        panel.proto = Proto::Tcp;
        panel.save(&mut storage);
        panel.proto = Proto::Sim;
        match panel.endpoint() {
            Ok(Endpoint::Udp { listen }) => {
                assert!(listen.ip().is_loopback(), "{listen}");
                assert_eq!(listen, SIM_ADDRESS);
            }
            other => panic!("{other:?}"),
        }
        assert_eq!(panel.address_text(), format!("Simulatore {SIM_ADDRESS}"));
        panel.save(&mut storage);
        let again = ConnPanel::load(Some(&storage));
        assert_eq!(again.proto, Proto::Tcp);
        assert!(!again.simulating());
    }

    #[test]
    fn parse_address_accepts_ip_and_port() {
        assert_eq!(parse_address(" 0.0.0.0:14550 ").unwrap().port(), 14550);
        assert!(parse_address("192.168.100.204").is_err());
        assert!(parse_address("drone:5760").is_err());
    }

    #[test]
    fn endpoint_follows_the_chosen_protocol() {
        let mut panel = ConnPanel::load(None);
        assert!(matches!(panel.endpoint(), Ok(Endpoint::Udp { .. })));
        panel.proto = Proto::Tcp;
        assert!(matches!(panel.endpoint(), Ok(Endpoint::Tcp { remote }) if remote.port() == 5760));
        panel.tcp = "x".into();
        assert!(panel.endpoint().is_err());
    }

    /// Senza la parola, ogni stato ha la sua forma, diversa da tutte le altre (lo
    /// stato si legge anche senza il colore); il segno del riquadro usa la stessa
    /// tabella; e il tooltip del binario stretto dice protocollo e indirizzo.
    #[test]
    fn every_link_state_has_its_own_icon_and_address() {
        use gc_core::transport::LinkError;
        let failed = LinkState::Failed(LinkError::Other("x".into()));
        let states = [
            (LinkState::Connected, Icon::Check),
            (LinkState::Connecting, Icon::Half),
            (LinkState::WaitingForVehicle, Icon::Clock),
            (LinkState::Lost, Icon::Alert),
            (failed, Icon::Cross),
            (LinkState::Disconnected, Icon::Dash),
        ];
        for (state, icon) in &states {
            assert_eq!(link_icon(state), *icon, "{state:?}");
            let mark = (*state != LinkState::Connected).then_some(*icon);
            assert_eq!(state_icon(state), mark, "{state:?}");
        }
        for (i, (_, a)) in states.iter().enumerate() {
            assert!(states[i + 1..].iter().all(|(_, b)| a != b), "{a:?} doppia");
        }
        let mut panel = ConnPanel::load(None);
        assert_eq!(panel.address_text(), "UDP 0.0.0.0:14550");
        panel.proto = Proto::Tcp;
        assert_eq!(panel.address_text(), "TCP 192.168.100.204:5760");
    }
}
