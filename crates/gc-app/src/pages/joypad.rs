//! La pagina del pezzo «Joypad e modi di volo»: il selettore delle schede in alto, la
//! scheda scelta sotto e, con il joypad finto (`--sim` senza `--sdl`), il suo pannello in
//! fondo. Le schede leggono lo stato del pilota e il veicolo del giro
//! (`PageCx::pilot_status` e `PageCx::vehicle`, gli stessi della fascia d'allarme) e
//! mandano gli intenti al runtime (`PageCx::pilot`).
//!
//! La scheda «Volo» non ha letture che si muovono da sole: basta il ridisegno del guscio.
//! Il ridisegno a 30 Hz mentre le levette si muovono lo mettono le schede «Levette» e
//! «Curve» (`sticks::MOVING_REPAINT`), e la scheda «Pulsanti» mentre i pulsanti cambiano o
//! un gesto è in corso. Un salvataggio delle schede «Curve» e «Pulsanti» arrivato fa
//! rileggere la configurazione dall'archivio prima del disegno. La scheda «Scheda» legge i
//! parametri dal collegamento a ogni giro e passa le proposte scelte alla pagina
//! Parametri (`PageCx::handoff`), che apre (`PageCx::goto`). La scheda «Prova al banco»
//! legge la cronologia del runtime a ogni giro e, durante la prova, chiede il ridisegno da
//! sé; «Apri la prova al banco» della scheda «Volo» la apre.

use eframe::egui::{ScrollArea, Ui};
use gc_core::checks::ParamLookup;
use gc_core::pilot::config::PadConfig;
use gc_core::pilot::runtime::PilotStatus;

use super::{Handoff, Page, PageCx, PollCx};
use crate::widgets::ShowSettled;
use crate::widgets::{self, Icon, PANEL_GAP};

pub(crate) mod activation;
pub(crate) mod bench;
pub(crate) mod board;
pub(crate) mod buttons;
pub(crate) mod curves;
pub(crate) mod drawing;
mod fakepad;
pub(crate) mod flight;
pub(crate) mod sleep;
pub(crate) mod sticks;
pub(crate) mod ui;

use bench::BenchTab;
use board::BoardTab;
use buttons::ButtonsTab;
use curves::CurvesTab;
use fakepad::FakePanel;
use flight::FlightTab;
use sleep::SleepTab;
use sticks::SticksTab;
use ui::Tab;

/// L'id della pagina: quello del pezzo nel profilo.
pub const ID: &str = "joypad";
/// Il titolo: quello del pezzo nel profilo (`the_title_is_the_profile_one`).
pub const TITLE: &str = "Joypad e modi di volo";

/// Quello che ogni scheda legge in un giro.
pub struct JoypadView<'a> {
    pub status: &'a PilotStatus,
    /// La configurazione del joypad scelto, com'è nell'archivio (`PilotHandle::config`).
    pub config: Option<&'a PadConfig>,
    /// Il modo dell'ultimo HEARTBEAT, con il collegamento vivo.
    pub mode: Option<u32>,
    /// Il GUID del joypad scelto.
    pub selected: Option<String>,
    /// L'ultimo STATUSTEXT attuale della scheda.
    pub last_text: Option<String>,
    /// `PILOT_Y_EXPO` della scheda, dai parametri letti.
    pub pilot_y_expo: Option<f32>,
    /// La larghezza dell'area di lavoro della pagina, fuori dalla barra di scorrimento:
    /// decide le colonne (`ui::columns`).
    pub width: f32,
}

/// Quando si rilegge la configurazione dall'archivio: un altro joypad, una prova al
/// banco che cambia validità, una configurazione che smette o comincia a non caricarsi.
type ConfigKey = (Option<String>, Option<bool>, bool);

pub struct Joypad {
    tab: Tab,
    flight: FlightTab,
    sticks: SticksTab,
    curves: CurvesTab,
    buttons: ButtonsTab,
    board: BoardTab,
    bench: BenchTab,
    sleep: SleepTab,
    fake: FakePanel,
    config: Option<(ConfigKey, Option<PadConfig>)>,
}

impl Joypad {
    pub fn new() -> Self {
        Self {
            tab: Tab::Flight,
            flight: FlightTab::new(),
            sticks: SticksTab::new(),
            curves: CurvesTab::new(),
            buttons: ButtonsTab::new(),
            board: BoardTab::new(),
            bench: BenchTab::new(),
            sleep: SleepTab::new(),
            fake: FakePanel::new(),
            config: None,
        }
    }
}

impl Default for Joypad {
    fn default() -> Self {
        Self::new()
    }
}

impl Page for Joypad {
    fn id(&self) -> &'static str {
        ID
    }

    fn title(&self) -> &'static str {
        TITLE
    }

    /// La prova al banco segue la cronologia a ogni giro, qualunque pagina sia a schermo e
    /// anche con la finestra ridotta a icona (`BenchTab::watch`, n5-2 della ri-revisione 5
    /// del task 25): una prova finita la legge, e una voce in ritardo che la smentisce toglie
    /// la prova salvata anche con un'altra pagina davanti (n3-3 della ri-revisione 3); una
    /// prova in corso ne tiene le voci in coda per il ritorno (n4-1 della ri-revisione 4);
    /// una rimozione dal file non riuscita si ritenta (n4-3).
    fn poll(&mut self, cx: &PollCx) {
        self.bench.watch(cx.pilot_status, cx.pilot, cx.now);
        self.sleep.watch(cx.pilot_status, cx.pilot.slot(), cx.now);
    }

    /// Una prova al banco, in corso o finita, o una rimozione da ritentare: il suo giro non
    /// aspetta il ritorno della finestra.
    fn busy_while_hidden(&self) -> bool {
        self.bench.watching() || self.sleep.measuring()
    }

    /// Con una prova al banco in corso e il joypad attivato per la prova l'armamento non
    /// porta alla schermata di volo (n8-1 della ri-revisione 8 del task 25): i passi 3, 5, 6,
    /// 7 e 9 vogliono la scheda armata, e lasciare la pagina fermerebbe il passo
    /// (`Pause::Away`) e lo farebbe rifare. Il guscio mostra sopra la pagina l'avviso
    /// dell'armamento (`app::ARM_HELD`). Con il joypad attivato per il volo una prova
    /// lasciata a metà non trattiene (n9-1 della ri-revisione 9).
    fn holds_on_arm(&self) -> bool {
        self.bench.holds_on_arm()
    }

    /// La Schermata di volo chiede la scheda «Volo» (la domanda dell'attivazione con un
    /// effetto da confermare).
    fn accept(&mut self, h: &Handoff) {
        match h {
            Handoff::JoypadFlight => self.tab = Tab::Flight,
            Handoff::PadNote(note) => self.flight.set_pad_note(*note),
            Handoff::Edits { .. } | Handoff::PadChosen(_) => {}
        }
    }

    fn ui(&mut self, ui: &mut Ui, cx: &mut PageCx) {
        let s = cx.pilot_status;
        let t = cx.tokens;
        let selected = cx.pilot.slot().selected();
        let key: ConfigKey = (selected.clone(), s.bench_valid, s.config_error.is_some());
        let saved = self.curves.poll() | self.buttons.poll();
        if saved || self.config.as_ref().is_none_or(|(k, _)| *k != key) {
            self.config = Some((key, cx.pilot.config()));
        }
        let mode = cx.vehicle.and_then(|v| v.custom_mode);
        let last_text = cx
            .vehicle
            .and_then(|v| v.last_text.as_ref())
            .map(|x| x.text.clone());
        // Il joypad finto non comanda una scheda vera: con un collegamento che non è il
        // simulatore il suo pannello è spento.
        let real_link = cx.vehicle.is_some() && !s.on_simulator;
        let pilot_y_expo = cx.gcs.read(|g| g.params.value("PILOT_Y_EXPO"));
        let width = ui.available_width();
        let options: Vec<(Option<Icon>, &str)> =
            Tab::ALL.iter().map(|tab| (None, tab.label())).collect();
        let current = Tab::ALL.iter().position(|x| *x == self.tab).unwrap_or(0);
        if let Some(i) = widgets::segmented(ui, t, &options, current, true) {
            if let Some(tab) = Tab::ALL.get(i) {
                self.tab = *tab;
            }
        }
        ui.add_space(PANEL_GAP);
        let Self {
            tab,
            flight,
            sticks,
            curves,
            buttons,
            board,
            bench,
            sleep,
            fake,
            config,
        } = self;
        let v = JoypadView {
            status: s,
            config: config.as_ref().and_then(|(_, c)| c.as_ref()),
            mode,
            selected,
            last_text,
            pilot_y_expo,
            width,
        };
        // La prova al banco in corso legge la cronologia anche con un'altra scheda davanti.
        if *tab != Tab::Bench {
            bench.follow(ui, cx, &v);
        }
        ScrollArea::vertical()
            .id_salt("pagina-del-joypad")
            .auto_shrink([false, false])
            .show_settled(ui, |ui| {
                match tab {
                    Tab::Flight => flight.ui(ui, cx, &v),
                    Tab::Sticks => sticks.ui(ui, cx, &v),
                    Tab::Curves => curves.ui(ui, cx, &v),
                    Tab::Buttons => buttons.ui(ui, cx, &v),
                    Tab::Board => board.ui(ui, cx, &v),
                    Tab::Bench => bench.ui(ui, cx, &v),
                    Tab::Sleep => sleep.ui(ui, t, s, cx.now),
                }
                if flight.take_open_bench() {
                    *tab = Tab::Bench;
                }
                if let Some(pad) = cx.fake_pad {
                    ui.add_space(PANEL_GAP);
                    fake.ui(ui, t, s, real_link, pad);
                }
            });
    }
}

#[cfg(test)]
mod tests {
    use gc_core::profile::Profile;

    use super::*;

    #[test]
    fn the_title_is_the_profile_one() {
        let profile = Profile::embedded();
        let piece = profile.pieces.iter().find(|p| p.id == ID);
        assert_eq!(piece.map(|p| p.title.as_str()), Some(Joypad::new().title()));
    }

    /// Il pulsante della Schermata di volo con un effetto da confermare apre la scheda
    /// «Volo», dove c'è la domanda; le altre consegne non cambiano scheda.
    #[test]
    fn the_flight_screen_opens_the_flight_tab() {
        let mut page = Joypad::new();
        page.tab = Tab::Bench;
        page.accept(&Handoff::Edits {
            from: "x".into(),
            values: Vec::new(),
        });
        assert_eq!(page.tab, Tab::Bench);
        page.accept(&Handoff::JoypadFlight);
        assert_eq!(page.tab, Tab::Flight);
    }
}
