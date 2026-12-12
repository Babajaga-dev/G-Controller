//! La pagina «Failsafe» (pezzo `failsafe`, task 12 del piano della
//! Configurazione): una scheda per evento (`cards`) con «Se… allora…» da
//! `gc_core::failsafe`, i parametri coinvolti e il consiglio sul recinto; in
//! fondo i consigli di `failsafe::advice`.
//!
//! La pagina non scrive sulla scheda: manda le proposte ai Parametri con
//! `config_ui::Proposer`. Non giudica niente: il giudizio del pezzo è quello di
//! `checks` (`config_ui::piece_header`), e il recinto è solo un consiglio.
//! Lo stato di una pagina intera viene da un solo giro (`Snapshot`), così le
//! frasi, le righe dei parametri e i consigli non si contraddicono. I pannelli
//! delle proposte (`Proposer`) leggono la scheda per conto loro, in un altro
//! giro dello stesso fotogramma: per un fotogramma possono vedere un valore più
//! nuovo di quello delle schede, mai uno inventato.

mod cards;
#[cfg(test)]
mod tests;

use std::collections::BTreeSet;

use eframe::egui::{ScrollArea, Ui};
use gc_core::checks::ParamLookup;
use gc_core::config::{hold_of, Hold};
use gc_core::failsafe::{self, Line, Trigger};
use gc_core::link::{Gcs, LinkState};
use gc_core::profile::Profile;

use super::{Page, PageCx};
use crate::calib_ui::{self, chip_line, CalLayout, ParamCopy, ADVICE};
use crate::config_ui::{self, FromGcs, Proposer, Show};
use crate::fmt::MISSING;
use crate::theme::Tokens;
use crate::widgets::ShowSettled;
use crate::widgets::{self, Icon, PANEL_GAP};
use cards::{Cards, ALL};

/// Da dove parte una proposta degli eventi e una del recinto.
const FROM_EVENTS: &str = "Failsafe";
const FROM_FENCE: &str = "Failsafe, recinto";

/// Sopra le proposte degli eventi: alcuni parametri sono anche di altre pagine.
const SHARED_NOTE: &str = "Le azioni della batteria, FS_GCS_ENABLE, FS_GCS_TIMEOUT, FS_OPTIONS e \
                              RC_FS_TIMEOUT li controllano anche le pagine Batteria e Joypad \
                              (il Joypad con le sue regole prima del volo); il giudizio del pezzo è \
                              uno solo.";

/// Che cosa dice il pannello dei consigli quando non c'è niente da dire.
const NO_ADVICE: &str = "Nessun consiglio con i valori letti finora";
const NO_LINK: &str = "Scheda non collegata: i parametri non sono letti";

/// Quello che la pagina legge in un giro. I parametri solo a collegamento
/// `Connected` (senza, tutto è «non letto»).
#[derive(Debug, Clone)]
pub struct Snapshot {
    pub connected: bool,
    /// I sette failsafe, nell'ordine di `Trigger`.
    pub lines: Vec<Line>,
    pub advice: Vec<String>,
    /// I soli parametri che le schede mostrano.
    pub params: ParamCopy,
    /// Fra quelli, i nomi che aspettano il riavvio.
    pub due: BTreeSet<String>,
    /// `FS_OPTIONS` e `FENCE_TYPE` come letti, o perché non c'è un valore.
    pub options: Result<f32, Hold>,
    pub fence_type: Result<f32, Hold>,
}

/// Il valore di `name` o il motivo per cui non è noto (le parole di `config`).
fn value_of(p: &dyn ParamLookup, name: &str) -> Result<f32, Hold> {
    match hold_of(p, name) {
        Some(h) => Err(h),
        None => p.value(name).ok_or(Hold::NotRead),
    }
}

impl Snapshot {
    /// Lo stato dai parametri `params`, il fix del GPS (`None` se non si sa),
    /// le celle del profilo e i nomi che aspettano il riavvio.
    pub fn of(
        params: &dyn ParamLookup,
        connected: bool,
        gps_fix: Option<u8>,
        cells: u8,
        due: &BTreeSet<String>,
    ) -> Snapshot {
        let names = cards::names();
        let copy = ParamCopy::of(params, names.iter().map(|n| n.to_string()));
        Snapshot {
            connected,
            lines: failsafe::lines(params),
            advice: failsafe::advice(params, gps_fix, cells),
            options: value_of(&copy, "FS_OPTIONS"),
            fence_type: value_of(&copy, "FENCE_TYPE"),
            due: names
                .iter()
                .filter(|n| due.contains(**n))
                .map(|n| n.to_string())
                .collect(),
            params: copy,
        }
    }

    pub fn read(gcs: &Gcs, profile: &Profile) -> Snapshot {
        gcs.read(|s| {
            let connected = s.link.state == LinkState::Connected;
            let none = ParamCopy::default();
            let params: &dyn ParamLookup = if connected { &s.params } else { &none };
            let fix = s.vehicle.gps.map(|g| g.fix).filter(|_| connected);
            Snapshot::of(
                params,
                connected,
                fix,
                profile.airframe.cells,
                &s.reboot_due,
            )
        })
    }
}

pub struct Failsafe {
    events: Proposer,
    fence: Proposer,
}

impl Failsafe {
    pub fn new() -> Self {
        Failsafe {
            events: Proposer::default(),
            fence: Proposer::default(),
        }
    }

    /// La pagina intera, già letta: l'intestazione e le schede, le proposte, i
    /// consigli in fondo. Le due colonne delle calibrazioni: schede e consigli
    /// a sinistra, proposte a destra; con una colonna sola, uno dopo l'altro.
    fn body(&mut self, ui: &mut Ui, cx: &mut PageCx, snap: &Snapshot) {
        self.body_with(ui, cx, snap, &mut FromGcs);
    }

    /// `body` con `show` che disegna i pannelli delle proposte (`config_ui::Show`:
    /// in produzione `FromGcs`; le prove gli danno i fatti della scheda).
    fn body_with(&mut self, ui: &mut Ui, cx: &mut PageCx, snap: &Snapshot, show: &mut dyn Show) {
        let mut goto = false;
        match config_ui::layout(ui.available_width()) {
            CalLayout::Side { main } => {
                ui.horizontal_top(|ui| {
                    ui.spacing_mut().item_spacing.x = PANEL_GAP;
                    ui.vertical(|ui| {
                        ui.set_width(main);
                        ui.spacing_mut().item_spacing.y = PANEL_GAP;
                        goto = Self::top(ui, cx, snap);
                        advice_panel(ui, cx.tokens, snap);
                    });
                    ui.vertical(|ui| {
                        ui.set_width(ui.available_width());
                        ui.spacing_mut().item_spacing.y = PANEL_GAP;
                        self.proposals(ui, cx, show);
                    });
                });
            }
            CalLayout::Stacked => {
                ui.spacing_mut().item_spacing.y = PANEL_GAP;
                goto = Self::top(ui, cx, snap);
                self.proposals(ui, cx, show);
                advice_panel(ui, cx.tokens, snap);
            }
        }
        if goto {
            cx.goto = Some(cards::JOYPAD.to_string());
        }
    }

    /// L'intestazione con il giudizio del pezzo e le schede; `true` se si
    /// preme il rimando al joypad.
    fn top(ui: &mut Ui, cx: &PageCx, snap: &Snapshot) -> bool {
        config_ui::piece_header(ui, cx, "failsafe");
        Cards {
            t: cx.tokens,
            meta: cx.meta,
            profile: cx.profile,
            snap,
        }
        .show(ui)
    }

    /// Le due proposte: i consigliati degli eventi e quelli del recinto.
    fn proposals(&mut self, ui: &mut Ui, cx: &mut PageCx, show: &mut dyn Show) {
        let events: Vec<(String, f32)> = ALL
            .iter()
            .filter(|t| **t != Trigger::Fence)
            .flat_map(|t| cards::wanted(cx.profile, *t))
            .fold(Vec::new(), |mut acc, w| {
                if !acc.iter().any(|(n, _)| *n == w.0) {
                    acc.push(w);
                }
                acc
            });
        let fence = cards::wanted(cx.profile, Trigger::Fence);
        let t = cx.tokens;
        calib_ui::text(ui, t, "Consigliati degli eventi", true);
        // Con i margini dei pannelli ai due lati, come il testo dentro i pannelli
        // sotto: la colonna arriva fino al bordo destro della pagina, dove sta la
        // barra di scorrimento, e un testo a capo senza margine ci finirebbe sotto.
        widgets::panel_body(ui, 0, |ui| calib_ui::text(ui, t, SHARED_NOTE, false));
        show.proposal(&mut self.events, ui, cx, FROM_EVENTS, &events);
        calib_ui::text(ui, t, "Consigliati del recinto (da verificare)", true);
        show.proposal(&mut self.fence, ui, cx, FROM_FENCE, &fence);
    }
}

impl Default for Failsafe {
    fn default() -> Self {
        Self::new()
    }
}

/// I consigli di `failsafe::advice`, uno per riga con la pastiglia «Consiglio»
/// in ambra. Senza collegamento niente è letto: lo dice, non «nessun consiglio».
fn advice_panel(ui: &mut Ui, t: &Tokens, snap: &Snapshot) {
    widgets::titled_panel(
        ui,
        t,
        "Consigli",
        "mai blocchi",
        |_| {},
        |ui| {
            widgets::panel_body(ui, 14, |ui| {
                ui.spacing_mut().item_spacing.y = 8.0;
                for a in &snap.advice {
                    chip_line(ui, t, (Icon::Alert, t.warn, ADVICE), &capitalized(a));
                }
                if snap.advice.is_empty() {
                    let (word, text) = if snap.connected {
                        ("Nessuno", NO_ADVICE)
                    } else {
                        (MISSING, NO_LINK)
                    };
                    chip_line(ui, t, (Icon::Dash, t.off, word), text);
                }
            });
        },
    );
}

fn capitalized(s: &str) -> String {
    let mut c = s.chars();
    c.next()
        .map_or_else(String::new, |f| f.to_uppercase().chain(c).collect())
}

impl Page for Failsafe {
    fn id(&self) -> &'static str {
        "failsafe"
    }

    fn title(&self) -> &'static str {
        "Failsafe"
    }

    fn ui(&mut self, ui: &mut Ui, cx: &mut PageCx) {
        let snap = Snapshot::read(cx.gcs, cx.profile);
        ScrollArea::vertical()
            .auto_shrink([false, false])
            .show_settled(ui, |ui| self.body(ui, cx, &snap));
    }
}
