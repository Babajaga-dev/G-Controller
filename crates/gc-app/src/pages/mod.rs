//! Le pagine dell'applicazione. Ogni schermata implementa `Page` e si registra in
//! `registry`, una per ogni voce della barra laterale.

use std::time::{Instant, SystemTime};

use eframe::egui::{Margin, Ui};
use gc_core::calib::CalRequest;
use gc_core::checks::PieceReport;
use gc_core::link::{Command, Gcs};
use gc_core::params::meta::MetaDb;
use gc_core::pilot::fake::FakePadHandle;
use gc_core::pilot::runtime::{PilotHandle, PilotStatus};
use gc_core::profile::Profile;
use gc_core::sim::FakeVehicle;

use crate::app::VehicleView;
use crate::keystore::MapKey;
use crate::theme::Tokens;

mod accelerometri;
mod batteria;
mod bussola;
mod failsafe;
pub(crate) mod impostazioni;
mod iniziali;
pub(crate) mod joypad;
pub(crate) mod messaggi;
mod motori;
mod notch;
pub use motori::EscStore;

/// Il nome della scheda `i` della pagina dei motori, per le prove dell'app intera.
#[cfg(test)]
pub(crate) fn motori_tab(i: usize) -> &'static str {
    motori::TABS[i]
}
#[cfg(test)]
pub(crate) use motori::{
    esc_today, ESC_BOARD_NO_UID, ESC_LEFT_POWERED, ESC_LEFT_UNPOWERED, ESC_NO_APPDATA,
    ESC_SIM_REGISTER,
};
mod panoramica;
mod parametri;
pub(crate) use parametri::choice_text;
#[cfg(test)]
pub(crate) use parametri::TEST_DIALOG_TAKEN;
mod sensors;
mod stato;
mod telaio;
pub(crate) mod volo;

/// Quello che una pagina passa alle altre attraverso il guscio.
#[derive(Debug, Clone, PartialEq)]
pub enum Handoff {
    /// Modifiche di parametri proposte da `from` (il titolo della pagina): la pagina
    /// Parametri le mette fra le modifiche non scritte, come un file caricato, e le
    /// scrive solo con «Scrivi sulla scheda» (decisione 7 del piano del joypad).
    Edits {
        from: String,
        values: Vec<(String, f32)>,
    },
    /// La pagina Joypad apre la scheda «Volo» (il pulsante della riga dell'attivazione della
    /// Schermata di volo con un effetto da confermare: la domanda è là).
    JoypadFlight,
    /// L'utente ha scelto questo joypad nel menu della pagina Joypad (anche quello già
    /// scelto): il guscio lo ricorda (`app::pad_memory`).
    PadChosen(String),
    /// Dal guscio alle pagine: la nota del joypad ricordato (file illeggibile o scelta non
    /// scritta), o nessuna.
    PadNote(Option<&'static str>),
}

/// Quello che una pagina può usare: il collegamento, il profilo della scheda, i
/// colori del tema, i metadati dei parametri, lo stato dei pezzi (`None` finché la
/// scheda non è collegata e i parametri non sono scaricati), il veicolo finto, che
/// c'è solo mentre il simulatore è il collegamento, e la finestra dell'applicazione, genitrice delle finestre
/// di sistema (per esempio quelle dei file), e la chiave delle mappe.
pub struct PageCx<'a> {
    pub gcs: &'a Gcs,
    pub profile: &'a Profile,
    pub tokens: &'a Tokens,
    pub meta: &'a MetaDb,
    pub pieces: Option<&'a [PieceReport]>,
    pub sim: Option<&'a FakeVehicle>,
    /// L'indirizzo del video della telecamera della scheda collegata (`video::board_of`),
    /// `None` senza scheda o con il simulatore: lo usa la schermata di volo per lo sfondo
    /// dell'HUD.
    pub board_video: Option<std::net::SocketAddr>,
    pub window: &'a eframe::Frame,
    /// Una pagina scrive qui l'id della voce della barra laterale da aprire; il
    /// guscio la sceglie dopo aver disegnato la pagina.
    pub goto: Option<String>,
    /// La chiave delle mappe dell'applicazione (`MapKey::arcgis_key` per leggerla);
    /// la pagina Impostazioni la salva e la toglie da qui.
    pub map_key: &'a mut MapKey,
    /// Il registro delle calibrazioni degli ESC (`%APPDATA%\G-Controller\calibrazioni\esc.json`),
    /// letto all'avvio; la pagina «ESC e motori» ci aggiunge le calibrazioni riuscite.
    pub esc: &'a mut EscStore,
    /// L'animazione della larghezza del binario è finita (`app::rail_settled`): la
    /// schermata di volo non dice «Finestra troppo piccola» mentre il binario si
    /// stringe. Le altre pagine lo ignorano.
    pub(crate) rail_settled: bool,
    /// Il runtime del pilota: intenti, scelta del joypad, configurazione.
    pub pilot: &'a PilotHandle,
    /// Lo stato del pilota letto dal guscio in questo giro: lo stesso della fascia
    /// d'allarme, così pagina e fascia dicono la stessa cosa nello stesso giro.
    pub pilot_status: &'a PilotStatus,
    /// Il veicolo del giro, com'è nella copia del guscio (`None` senza collegamento):
    /// la stessa lettura della fascia d'allarme, così il modo e l'ultimo testo della
    /// pagina sono dello stesso istante.
    pub(crate) vehicle: Option<&'a VehicleView>,
    /// Il joypad finto, solo con `--sim` senza `--sdl`.
    pub fake_pad: Option<&'a FakePadHandle>,
    /// Una pagina scrive qui quello che passa alle altre; il guscio lo dà ad `accept`
    /// di tutte le pagine dopo aver disegnato la pagina.
    pub handoff: Option<Handoff>,
    /// L'ora del giro, letta dal guscio una volta all'inizio del giro: la stessa per il
    /// guscio e per tutte le pagine (nelle prove a passi, quella della prova).
    pub now: Instant,
    /// L'ora di sistema dello stesso istante.
    pub wall: SystemTime,
}

/// Quello che il lavoro di ogni giro di una pagina (`Page::poll`) può usare: il
/// collegamento, i metadati dei parametri, il simulatore, gli ESC salvati, la cornice di
/// eframe (per liberare le risorse della scheda video di una vista lasciata) e il runtime
/// del pilota con lo stato letto in questo giro. Niente del disegno: il giro gira anche
/// con la finestra ridotta a icona, quando eframe chiama solo `App::logic`.
pub struct PollCx<'a> {
    pub gcs: &'a Gcs,
    pub meta: &'a MetaDb,
    pub sim: Option<&'a FakeVehicle>,
    pub esc: &'a EscStore,
    pub window: &'a eframe::Frame,
    pub pilot: &'a PilotHandle,
    pub pilot_status: &'a PilotStatus,
    /// L'ora del giro, come `PageCx::now`.
    pub now: Instant,
    /// L'ora di sistema dello stesso istante.
    pub wall: SystemTime,
}

pub trait Page {
    /// Identificatore della voce della barra laterale (`panoramica`, `stato`,
    /// `parametri`, `messaggi`, `volo`, `impostazioni` o l'id del pezzo nel profilo).
    fn id(&self) -> &'static str;
    fn title(&self) -> &'static str;
    /// Il lavoro di ogni giro, anche quando la pagina non è a schermo (per esempio
    /// le scritture in corso dei Parametri) e con la finestra ridotta a icona: il guscio
    /// lo chiama da `App::logic`, prima del disegno. Di solito non c'è niente da fare.
    fn poll(&mut self, _cx: &PollCx) {}
    /// La pagina ha lavoro che non aspetta il ritorno della finestra: ridotta a icona, il
    /// guscio chiede a eframe un giro di `App::logic` ogni `REFRESH` finché c'è (senza
    /// disegno). Di solito no: eframe allora non gira finché qualcosa non lo chiede.
    fn busy_while_hidden(&self) -> bool {
        false
    }
    /// I margini dell'area di lavoro per questa pagina; `None` = quelli del guscio.
    fn margins(&self) -> Option<Margin> {
        None
    }
    /// Le prove dell'applicazione intera: le tessere della mappa ancora senza
    /// texture nell'ultima vista (`None` per le pagine senza mappa).
    #[cfg(test)]
    fn map_missing(&self) -> Option<usize> {
        None
    }
    /// Le prove dell'applicazione intera: la scena 3D chiesta nell'ultimo giro e il
    /// rettangolo della mappa di quel disegno (`None` per le pagine senza vista 3D,
    /// o senza la vista in quel giro).
    #[cfg(test)]
    fn scene3d(&self) -> Option<(crate::scene3d::Viewport3d, Option<eframe::egui::Rect>)> {
        None
    }
    /// Le prove dell'applicazione intera: le fasce dei divisori trascinabili
    /// dell'ultimo disegno, gli unici posti con la freccia del ridimensionamento
    /// (vuoto per le pagine senza divisori).
    #[cfg(test)]
    fn dividers(&self) -> Vec<eframe::egui::Rect> {
        Vec::new()
    }
    /// La pagina non va lasciata quando la scheda si arma (una prova che arma di
    /// proposito, o un lavoro che l'apertura della schermata di volo
    /// interromperebbe; spec del volo §2.2): il guscio resta qui e mostra l'avviso
    /// dell'armamento (`app::ArmOpening`). Nessuna pagina della base lo chiede; lo
    /// chiede la pagina del joypad con una prova al banco in corso. Una pagina
    /// aggiunta dopo lo chiede con una riga, `fn holds_on_arm(&self) -> bool
    /// { true }` (o con la condizione del suo lavoro in corso). Una pagina che
    /// trattiene prova la sua disposizione con `app::draw_arm_notice` e
    /// `app::draw_notices` sopra, alle due finestre e a tutte le scale, e i suoi
    /// comandi di arresto restano in vista.
    fn holds_on_arm(&self) -> bool {
        false
    }
    fn ui(&mut self, ui: &mut Ui, cx: &mut PageCx);
    /// Quello che un'altra pagina passa (`PageCx::handoff`). Di solito non interessa.
    fn accept(&mut self, _h: &Handoff) {}
    /// I comandi da mandare quando l'utente lascia la pagina (per esempio fermare i
    /// motori o annullare una calibrazione in corso); il guscio li manda prima che
    /// la nuova pagina disegni. Di solito non ce ne sono.
    fn on_leave(&mut self, _gcs: &Gcs) -> Vec<Command> {
        Vec::new()
    }
}

/// I comandi di un cambio di pagina, nell'ordine in cui il guscio li manda: quelli
/// di `on_leave` della pagina `left` (se ne ha una), poi il ritiro della conferma
/// "eliche tolte", che vale solo finché si resta sulla pagina dove è stata data. Il
/// ritiro lo aggiunge il guscio, non le pagine, così nessuna può dimenticarlo.
pub fn leave_page(pages: &mut [Box<dyn Page>], left: &str, gcs: &Gcs) -> Vec<Command> {
    let mut commands = pages
        .iter_mut()
        .find(|p| p.id() == left)
        .map_or_else(Vec::new, |page| page.on_leave(gcs));
    commands.push(Command::Calib(CalRequest::PropsRemoved(false)));
    commands
}

/// Le pagine costruite finora.
pub fn registry() -> Vec<Box<dyn Page>> {
    // Un solo motore delle tessere: la mappa lo usa, le Impostazioni ne mostrano e
    // ne svuotano la cache. È l'unica strada del programma: `Volo::new` e i
    // `Default` della mappa esistono solo nelle prove.
    registry_with(volo::TileSlot::program())
}

/// Le pagine con il motore delle tessere `tiles` per la mappa e per le Impostazioni.
fn registry_with(tiles: volo::TileSlot) -> Vec<Box<dyn Page>> {
    vec![
        Box::new(panoramica::Panoramica),
        Box::new(stato::Stato::new()),
        Box::new(parametri::Parametri::new()),
        Box::new(accelerometri::Accelerometri::new()),
        Box::new(bussola::Bussola::new()),
        Box::new(joypad::Joypad::new()),
        Box::new(motori::Motori::new()),
        Box::new(telaio::Telaio::new()),
        Box::new(batteria::Batteria::default()),
        Box::new(failsafe::Failsafe::new()),
        Box::new(iniziali::Iniziali::default()),
        Box::new(notch::Notch::new()),
        Box::new(messaggi::Messaggi),
        Box::new(volo::Volo::sharing(tiles.clone())),
        Box::new(impostazioni::Impostazioni::new(tiles)),
    ]
}

/// Le finestre delle pagine, per le prove del guscio: la revisione dei Parametri e
/// l'annullamento della calibrazione degli accelerometri (modali), il confronto con un
/// file (una finestra).
#[cfg(test)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum TestDialog {
    ParamReview,
    AccelCancel,
    ParamCompare,
    /// Un menu (ComboBox) in fondo alla pagina, alto come quelli dei Parametri
    /// (`app::popup_height`): si apre verso l'alto.
    Menu,
}

#[cfg(test)]
impl TestDialog {
    /// Le finestre.
    pub(crate) const ALL: [TestDialog; 3] = [
        TestDialog::ParamReview,
        TestDialog::AccelCancel,
        TestDialog::ParamCompare,
    ];
    /// La scritta del menu di prova chiuso.
    pub(crate) const MENU: &'static str = "Menu di prova";

    /// L'id dell'area della finestra.
    pub(crate) fn area_id(self) -> eframe::egui::Id {
        match self {
            TestDialog::ParamReview => eframe::egui::Id::NULL.with("param-review"),
            TestDialog::AccelCancel => eframe::egui::Id::NULL.with("accel-cancel"),
            TestDialog::ParamCompare => eframe::egui::Id::NULL.with("param-compare"),
            TestDialog::Menu => eframe::egui::Id::NULL.with(Self::MENU),
        }
    }

    /// Il titolo della finestra.
    pub(crate) fn title(self) -> &'static str {
        match self {
            TestDialog::ParamReview => "Rivedi prima di scrivere",
            TestDialog::AccelCancel => "Annullare la calibrazione?",
            TestDialog::ParamCompare => "Confronto con un file",
            TestDialog::Menu => Self::MENU,
        }
    }
}

/// Una pagina di prova che tiene aperta la finestra `0`, come la sua pagina vera.
#[cfg(test)]
pub(crate) struct DialogPage(pub(crate) TestDialog);

#[cfg(test)]
impl Page for DialogPage {
    fn id(&self) -> &'static str {
        "finestra"
    }
    fn title(&self) -> &'static str {
        "Finestra"
    }
    fn ui(&mut self, ui: &mut Ui, cx: &mut PageCx) {
        let t = cx.tokens;
        match self.0 {
            TestDialog::ParamReview => parametri::test_dialog(ui.ctx(), t, true),
            TestDialog::ParamCompare => parametri::test_dialog(ui.ctx(), t, false),
            TestDialog::AccelCancel => {
                let mut out = accelerometri::Actions::default();
                let s = accelerometri::AccelSnapshot::default();
                accelerometri::cancel_dialog(ui, t, &s, cx.gcs, &mut out);
            }
            TestDialog::Menu => {
                ui.add_space((ui.available_height() - 40.0).max(0.0));
                let anchor = eframe::egui::Rect::from_min_size(
                    ui.cursor().min,
                    eframe::egui::vec2(200.0, ui.spacing().interact_size.y),
                );
                let menu = crate::app::popup_height(ui.ctx(), anchor, 420.0);
                eframe::egui::ComboBox::from_id_salt(TestDialog::MENU)
                    .width(200.0)
                    .selected_text(TestDialog::MENU)
                    .height(menu)
                    .show_ui(ui, |ui| {
                        for n in 0..40 {
                            ui.label(format!("Voce {n}"));
                        }
                    });
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use std::cell::Cell;
    use std::rc::Rc;

    use super::*;

    /// Una pagina di prova che conta le uscite e, uscendo, chiede `RequestParams`.
    struct Counting {
        id: &'static str,
        left: Rc<Cell<u32>>,
    }

    impl Page for Counting {
        fn id(&self) -> &'static str {
            self.id
        }
        fn title(&self) -> &'static str {
            self.id
        }
        fn ui(&mut self, _ui: &mut Ui, _cx: &mut PageCx) {}
        fn on_leave(&mut self, _gcs: &Gcs) -> Vec<Command> {
            self.left.set(self.left.get() + 1);
            vec![Command::RequestParams]
        }
    }

    const RETRACT: Command = Command::Calib(CalRequest::PropsRemoved(false));

    #[test]
    fn leaving_a_page_calls_on_leave() {
        let gcs = Gcs::start(Box::new(|| {}));
        let (a, b) = (Rc::new(Cell::new(0)), Rc::new(Cell::new(0)));
        let mut pages: Vec<Box<dyn Page>> = vec![
            Box::new(Counting {
                id: "a",
                left: a.clone(),
            }),
            Box::new(Counting {
                id: "b",
                left: b.clone(),
            }),
        ];
        // Prima il comando della pagina lasciata, poi il ritiro delle eliche.
        assert_eq!(
            leave_page(&mut pages, "a", &gcs),
            [Command::RequestParams, RETRACT]
        );
        assert_eq!((a.get(), b.get()), (1, 0));
    }

    /// La schermata di volo e le Impostazioni di `registry` hanno lo stesso motore, e
    /// `registry` ne costruisce uno solo: due sulla stessa cartella `tiles` si
    /// sfratterebbero a vicenda.
    #[test]
    fn the_flight_page_and_the_settings_share_one_engine() {
        let before = volo::programs_built();
        let _ = registry();
        assert_eq!(volo::programs_built() - before, 1, "un solo posto");
        let tiles = volo::TileSlot::starting(None, Box::new(|_| None));
        let mut pages = registry_with(tiles.clone());
        // Il posto di prova ha una copia sua, una della mappa e una delle Impostazioni.
        assert_eq!(tiles.holders(), 3);
        pages.clear();
        assert_eq!(tiles.holders(), 1);
    }

    #[test]
    fn leaving_any_page_retracts_the_props_confirmation() {
        let gcs = Gcs::start(Box::new(|| {}));
        let mut pages = registry();
        let ids: Vec<&'static str> = pages.iter().map(|p| p.id()).collect();
        // Le cinque pagine della Configurazione sono registrate.
        for id in ["telaio", "batteria", "failsafe", "iniziali", "notch"] {
            assert!(ids.contains(&id), "{id} non è registrata");
        }
        for left in ids {
            let sent = leave_page(&mut pages, left, &gcs);
            assert_eq!(sent.last(), Some(&RETRACT), "{left}");
        }
    }
}
