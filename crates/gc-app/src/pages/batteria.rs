//! La pagina «Batteria» (pezzo 6 del profilo, prove 4.2, 4.3 e 9.5 del piano):
//! la batteria dal vivo, le soglie consigliate con i consigli, e la taratura
//! GUIDATA di tensione e corrente col multimetro (scelta S2 del piano).
//!
//! La taratura fa la media di 5 s della lettura della scheda
//! (`calc::battery::Averager`, alimentato solo con `Battery::volt_sample` e
//! `current_sample`: un campione per messaggio nuovo), l'utente scrive il
//! valore del multimetro e G-Controller calcola e PROPONE i moltiplicatori.
//! La pagina non scrive sulla scheda: manda le modifiche ai Parametri con i
//! pezzi comuni di `config_ui`.
//!
//! Il sensore di corrente della scheda non vede il ramo degli ESC (rapporto
//! del 01/12): la corrente mostrata è solo quella dell'elettronica, e la
//! pagina non propone soglie sui mAh consumati.

mod feed;
mod live;
mod tare;
mod tare_panels;
#[cfg(test)]
mod tests;

use std::time::{Duration, Instant};

use eframe::egui::{ScrollArea, Ui};
use gc_core::checks::ParamLookup;
use gc_core::link::{LinkState, Shared};
use gc_core::profile::Profile;
use gc_core::vehicle::Battery;

use super::{Page, PageCx};
use crate::calib_ui::{CalLayout, ParamCopy};
use crate::config_ui::{self, FromGcs, Proposer, Show};
use crate::widgets::ShowSettled;
use crate::widgets::PANEL_GAP;
use feed::Feed;
use tare::Point;

/// L'id del pezzo nel profilo.
const PIECE: &str = "batteria";
/// Il nome che le proposte portano ai Parametri.
const FROM: &str = "Batteria";
/// Oltre questo silenzio di BATTERY_STATUS la batteria non c'è più (la regola
/// del veicolo: dodici periodi a 2 Hz, `streams::valid_for`).
pub const STALE_AFTER: Duration = Duration::from_secs(6);
/// I parametri della taratura, oltre a quelli del pezzo.
const TARE_PARAMS: [&str; 4] = [
    "BATT_VOLT_MULT",
    "BATT_VLT_OFFSET",
    "BATT_AMP_PERVLT",
    "BATT_AMP_OFFSET",
];

/// Quello che la pagina legge dallo stato condiviso in un giro, già copiato.
#[derive(Debug, Clone, Default)]
pub struct Snapshot {
    pub connected: bool,
    pub battery: Option<Battery>,
    /// Solo i parametri della pagina, solo a collegamento `Connected`.
    pub params: ParamCopy,
}

impl Snapshot {
    pub fn read(s: &Shared, names: &[String]) -> Snapshot {
        let connected = s.link.state == LinkState::Connected;
        Snapshot {
            connected,
            battery: s.vehicle.battery.filter(|_| connected),
            params: if connected {
                ParamCopy::of(&s.params, names.iter().cloned())
            } else {
                ParamCopy::default()
            },
        }
    }
}

/// Quello che un giro della pagina disegna, già letto: l'istante `now` è lo
/// stesso per ogni età, e le prove lo danno virtuale.
pub struct Inputs<'a> {
    pub connected: bool,
    pub battery: Option<Battery>,
    pub params: &'a dyn ParamLookup,
    pub now: Instant,
}

impl Inputs<'_> {
    /// La batteria, se BATTERY_STATUS ha parlato da non più di `STALE_AFTER`.
    pub fn battery(&self) -> Option<Battery> {
        self.battery.filter(|b| {
            self.connected && self.now.saturating_duration_since(b.volt_at) <= STALE_AFTER
        })
    }

    /// La corrente, se il messaggio che la porta è recente.
    pub fn current(&self) -> Option<f32> {
        let b = self.battery()?;
        let at = b.current_at?;
        (self.now.saturating_duration_since(at) <= STALE_AFTER)
            .then_some(b.current_a)
            .flatten()
    }

    /// Un parametro letto con il suo motivo se non c'è.
    pub fn param(&self, name: &str) -> Result<f32, gc_core::config::Hold> {
        match gc_core::config::hold_of(self.params, name) {
            Some(hold) => Err(hold),
            None => self
                .params
                .value(name)
                .ok_or(gc_core::config::Hold::NotRead),
        }
    }
}

/// Quello che la pagina chiede in un giro.
#[derive(Debug, Default, PartialEq)]
pub struct Out {
    /// Le modifiche da mandare ai Parametri.
    pub propose: Option<Vec<(String, f32)>>,
}

#[derive(Default)]
pub struct Batteria {
    volt: Feed,
    amp: Feed,
    volt_point: Point,
    amp_first: Point,
    amp_second: Point,
    proposer: Proposer,
    /// L'ultima proposta fatta dalla pagina: il pannello «Proposta» la mostra
    /// finché non è scritta, e dopo ci sono i valori di prima.
    wanted: Vec<(String, f32)>,
}

impl Batteria {
    /// Un giro: la media di tensione e di corrente riceve il messaggio nuovo
    /// (mai un valore con l'istante di adesso) e riparte se è cambiato un
    /// parametro che rende la lettura. Un punto preso con una lettura che
    /// non c'è più, o con i parametri di prima, non vale più.
    pub fn step(&mut self, inp: &Inputs) {
        let battery = inp.battery();
        let volt_basis = [
            inp.param("BATT_VOLT_MULT").ok(),
            inp.param("BATT_VLT_OFFSET").ok(),
        ];
        let amp_basis = [
            inp.param("BATT_AMP_PERVLT").ok(),
            inp.param("BATT_AMP_OFFSET").ok(),
        ];
        let volt_sample = battery.map(|b| b.volt_sample());
        let amp_sample =
            battery.and_then(|b| b.current_sample().filter(|_| inp.current().is_some()));
        if self.volt.step(&volt_basis, inp.now, volt_sample) || volt_sample.is_none() {
            self.volt_point.taken = None;
        }
        if self.amp.step(&amp_basis, inp.now, amp_sample) || amp_sample.is_none() {
            self.amp_first.taken = None;
            self.amp_second.taken = None;
        }
    }

    /// Il nome dei parametri che la pagina legge: quelli del pezzo e quelli
    /// della taratura.
    fn names(profile: &Profile) -> Vec<String> {
        let mut names: Vec<String> = profile
            .pieces
            .iter()
            .find(|p| p.id == PIECE)
            .map(|p| p.params.clone())
            .unwrap_or_default();
        names.extend(TARE_PARAMS.iter().map(|n| n.to_string()));
        names
    }

    /// Il disegno della pagina: l'intestazione e le due colonne. Dà quello
    /// che l'utente ha chiesto (`Out`).
    pub fn draw(&mut self, ui: &mut Ui, cx: &mut PageCx, inp: &Inputs) -> Out {
        self.body_with(ui, cx, inp, &mut FromGcs)
    }

    /// `draw` con `show` che disegna i pannelli dei fatti della scheda (in
    /// produzione `FromGcs`).
    pub(super) fn body_with(
        &mut self,
        ui: &mut Ui,
        cx: &mut PageCx,
        inp: &Inputs,
        show: &mut dyn Show,
    ) -> Out {
        let mut out = Out::default();
        config_ui::piece_header(ui, cx, PIECE);
        ui.add_space(PANEL_GAP);
        match config_ui::layout(ui.available_width()) {
            CalLayout::Side { main } => {
                ui.horizontal_top(|ui| {
                    ui.spacing_mut().item_spacing.x = PANEL_GAP;
                    ui.vertical(|ui| {
                        ui.set_width(main);
                        self.main_column(ui, cx, inp, show, &mut out);
                    });
                    ui.vertical(|ui| {
                        ui.set_width(ui.available_width());
                        self.side_column(ui, cx, inp);
                    });
                });
            }
            CalLayout::Stacked => {
                self.main_column(ui, cx, inp, show, &mut out);
                ui.add_space(PANEL_GAP);
                self.side_column(ui, cx, inp);
            }
        }
        out
    }

    fn main_column(
        &mut self,
        ui: &mut Ui,
        cx: &mut PageCx,
        inp: &Inputs,
        show: &mut dyn Show,
        out: &mut Out,
    ) {
        ui.spacing_mut().item_spacing.y = PANEL_GAP;
        live::thresholds(ui, cx, inp, show, out);
        self.volt_tare(ui, cx, inp, out);
        self.amp_tare(ui, cx, inp, out);
        let wanted = self.wanted.clone();
        show.proposal(&mut self.proposer, ui, cx, FROM, &wanted);
        let names = Batteria::names(cx.profile);
        let names: Vec<&str> = names.iter().map(String::as_str).collect();
        show.reboot(ui, cx, &names);
    }

    fn side_column(&self, ui: &mut Ui, cx: &PageCx, inp: &Inputs) {
        ui.spacing_mut().item_spacing.y = PANEL_GAP;
        live::live_panel(ui, cx, inp);
    }

    /// Manda la proposta ai Parametri (`Proposer::propose`) e la tiene per il
    /// pannello «Proposta».
    pub fn apply(&mut self, cx: &mut PageCx, out: Out) {
        if let Some(wanted) = out.propose {
            self.proposer.propose(cx, FROM, &wanted);
            self.wanted = wanted;
        }
    }
}

impl Page for Batteria {
    fn id(&self) -> &'static str {
        PIECE
    }

    fn title(&self) -> &'static str {
        "Batteria"
    }

    fn ui(&mut self, ui: &mut Ui, cx: &mut PageCx) {
        let names = Batteria::names(cx.profile);
        let snap = cx.gcs.read(|s| Snapshot::read(s, &names));
        let inp = Inputs {
            connected: snap.connected,
            battery: snap.battery,
            params: &snap.params,
            now: cx.now,
        };
        self.step(&inp);
        // La media si aggiorna anche senza un evento: un giro ogni 200 ms.
        ui.ctx().request_repaint_after(Duration::from_millis(200));
        let out = ScrollArea::vertical()
            .auto_shrink([false, false])
            .show_settled(ui, |ui| self.draw(ui, cx, &inp))
            .inner;
        self.apply(cx, out);
    }
}
