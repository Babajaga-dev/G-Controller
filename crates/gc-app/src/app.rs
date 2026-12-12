//! Il guscio dell'applicazione: barra laterale, barra in alto, piè di pagina e
//! l'area dove si disegna la pagina scelta.

use std::net::SocketAddr;
use std::path::PathBuf;
use std::sync::Arc;
use std::time::{Duration, Instant, SystemTime};

use eframe::egui::scroll_area::ScrollSource;
use eframe::egui::{
    self, pos2, CentralPanel, Frame, Margin, Panel, RichText, ScrollArea, Sense, TextStyle,
    TextWrapMode, Ui, WidgetText,
};
use gc_core::calib::mag::{MagOutcome, MagPhase, MagRequest, REPORT_DISCARDED_ARMED};
use gc_core::calib::CalRequest;
use gc_core::checks::{evaluate, ParamLookup, PieceReport, PilotFacts};
use gc_core::link::{BoardIdentity, BoardUid, Command, Gcs, LinkState, LinkStats};
use gc_core::params::meta::MetaDb;
use gc_core::params::Download;
use gc_core::pilot::config::PadStore;
use gc_core::pilot::fake::{fake_pad, FakePadHandle};
use gc_core::pilot::input::{PadSlot, ReaderHandle};
use gc_core::pilot::runtime::{PilotHandle, PilotRuntime, PilotStatus, RuntimeOptions};
use gc_core::pilot::safety::SafetyState;
use gc_core::pilot::PadInfo;
use gc_core::profile::Profile;
use gc_core::vehicle::{Firmware, Gps, StatusText, Vehicle};
use mavlink::dialects::ardupilotmega::MavType;

use crate::banner::{self, AlarmThread, BandState};
use crate::chrome::{brand_mark, mode_text, not_a_copter, uid_text, BRAND_MARK, NO_UID};
use crate::conn::ConnPanel;
use crate::fmt::clock;
use crate::keystore::MapKey;
use crate::pad_idle::PadIdle;
use crate::pages::{self, Handoff, Page, PageCx, PollCx};
use crate::rail;
use crate::shell::{self, Title, BAR_HEIGHT};
use crate::theme::{self, Face, ThemeKind, Tokens};
use crate::widgets::ShowSettled;
use crate::widgets::{self, Icon, NavItem};
use crate::Options;

pub(crate) const RAIL_WIDTH: f32 = 232.0;
/// La chiave del fondo della zona degli avvisi nei dati del contesto (`band_bottom`),
/// finché c'è: la striscia, o l'elenco sotto di lei quando è aperto.
const BAND_BOTTOM: &str = "fondo-della-fascia";
/// La chiave dell'altezza della zona degli avvisi dell'ultimo giro, per rifare il giro
/// quando l'elenco si apre, si chiude o cambia (`widgets::redo_if_resized`).
const BAND_HEIGHT: &str = "altezza-della-fascia";
/// La chiave del fondo del posto della striscia degli avvisi, che non cambia mai, con
/// o senza avvisi (`dialog_room`).
const STRIP_BOTTOM: &str = "fondo-della-striscia";
/// Lo spazio sopra la striscia degli avvisi, sotto la barra in alto.
const BAND_TOP: i8 = 10;
/// Lo spazio fra l'elenco degli avvisi aperto e il piè di pagina.
const LIST_BOTTOM: f32 = 12.0;
/// L'elenco degli avvisi aperto arriva al più a questa parte dell'altezza della finestra
/// dalla cima della finestra: oltre scorre. Così non copre mai il fondo della pagina,
/// dove stanno lo STOP della prova motori e i comandi in basso della schermata di volo.
pub(crate) const LIST_SHARE: f32 = 0.45;
/// Lo spazio che la cornice di un menu o di un riquadro sopra la pagina aggiunge al suo
/// contenuto (margini e bordo di `Frame::menu` e `Frame::popup`), con un margine.
pub(crate) const POPUP_FRAME: f32 = 16.0;

/// Il fondo della zona degli avvisi in questo giro, se c'è: la striscia, o l'elenco
/// aperto sotto di lei. Il binario si disegna prima della zona: lì è quello del giro
/// prima, e quando l'altezza della zona cambia (anche quando compare o sparisce) il giro
/// si rifà (`redo_if_resized`), con quello giusto.
pub(crate) fn band_bottom(ctx: &egui::Context) -> Option<f32> {
    ctx.data(|d| d.get_temp::<f32>(egui::Id::NULL.with(BAND_BOTTOM)))
}

/// Lo spazio sotto la zona degli avvisi: lo schermo, con la cima al fondo della zona
/// quando c'è. I menu e i riquadri sopra la pagina stanno qui dentro (`popup_height`).
pub(crate) fn below_band(ctx: &egui::Context) -> egui::Rect {
    let mut room = ctx.content_rect();
    if let Some(bottom) = band_bottom(ctx) {
        room.min.y = room.min.y.max(bottom).min(room.max.y);
    }
    room
}

/// Dove le finestre delle pagine stanno e si centrano: lo schermo, sotto il posto della
/// striscia degli avvisi, con o senza avvisi: la striscia che compare non copre mai una
/// finestra, e un avviso che compare o sparisce non la sposta. L'elenco aperto sotto la
/// striscia ci passa sopra, nello strato più alto.
pub(crate) fn dialog_room(ctx: &egui::Context) -> egui::Rect {
    let mut room = ctx.content_rect();
    if let Some(bottom) = ctx.data(|d| d.get_temp::<f32>(egui::Id::NULL.with(STRIP_BOTTOM))) {
        room.min.y = room.min.y.max(bottom).min(room.max.y);
    }
    room
}

/// La guardia di una finestra di una pagina fra un giro e l'altro (`window_guard`).
#[derive(Debug, Clone, Copy, Default)]
struct Guarding {
    /// Il posto della finestra, con la regola della guardia (`banner::Spot`).
    spot: banner::Spot,
    /// Il tempo del giro dell'ultima pressione del puntatore.
    press_at: Option<f64>,
    /// Il tempo del giro dell'ultimo clic scartato.
    refused_at: Option<f64>,
}

/// Se un clic sui pulsanti che fanno di una finestra di una pagina vale in questo giro
/// (`window_guard`).
#[derive(Debug, Clone, Copy)]
pub(crate) struct WindowGuard {
    key: egui::Id,
    steady: bool,
}

impl WindowGuard {
    /// Il clic `clicked` su un pulsante che fa della finestra vale; uno scartato lo
    /// dicono le parole di `banner::REFUSED` accanto al puntatore, uno preso le toglie.
    pub(crate) fn take(self, ctx: &egui::Context, clicked: bool) -> bool {
        if clicked {
            let now = ctx.input(|i| i.time);
            ctx.data_mut(|d| {
                let g = d.get_temp_mut_or_default::<Guarding>(self.key);
                g.refused_at = (!self.steady).then_some(now);
            });
        }
        clicked && self.steady
    }

    /// Un clic scartato da chi chiama (il secondo clic di un doppio clic sulle
    /// conferme della calibrazione degli ESC): lo dicono le stesse parole di
    /// `banner::REFUSED`.
    pub(crate) fn refuse(self, ctx: &egui::Context) {
        let now = ctx.input(|i| i.time);
        ctx.data_mut(|d| {
            d.get_temp_mut_or_default::<Guarding>(self.key).refused_at = Some(now);
        });
    }
}

/// La guardia dei pulsanti che fanno della finestra `area` di una pagina («Scrivi»
/// della revisione dei Parametri, «Riavvia la FC» e le eliche nell'annullamento della
/// calibrazione, «Chiudi» del confronto), da chiedere a ogni giro prima di disegnarla:
/// la stessa dei pulsanti della fascia (`banner::CLICK_GUARD`). Se la finestra si è
/// spostata (la prima fascia che compare, l'elenco delle fasce aperto o chiuso) con il
/// puntatore dentro il suo nuovo posto, un clic la cui pressione comincia meno di
/// `CLICK_GUARD` dopo non vale; spostata altrove, il primo clic vale. Con la tastiera
/// conta il tasto, almeno `CLICK_GUARD` dopo lo spostamento. Lo spostamento si vede dal
/// posto dell'area (`area_rect`) del giro prima.
pub(crate) fn window_guard(ctx: &egui::Context, t: &Tokens, area: egui::Id) -> WindowGuard {
    let rect = ctx.memory(|m| m.area_rect(area));
    let layer = egui::LayerId::new(egui::Order::Foreground, area);
    guard_at(
        ctx,
        t,
        area.with("guardia-della-finestra"),
        layer,
        rect,
        false,
    )
}

/// La stessa guardia per un pulsante che fa dentro una pagina (le conferme della
/// calibrazione degli ESC), con il posto `rect` dove è disegnato in questo giro:
/// spostato (una fascia, un avviso sopra la pagina, una riga che compare sopra) con
/// il puntatore dentro il suo nuovo posto, un clic la cui pressione comincia meno di
/// `CLICK_GUARD` dopo non vale. `key` è del pulsante, lo stesso a ogni giro.
pub(crate) fn button_guard(
    ctx: &egui::Context,
    t: &Tokens,
    key: egui::Id,
    rect: egui::Rect,
) -> WindowGuard {
    let layer = egui::LayerId::new(egui::Order::Foreground, key);
    guard_at(
        ctx,
        t,
        key.with("guardia-del-pulsante"),
        layer,
        Some(rect),
        false,
    )
}

/// La guardia di un blocco di pulsanti che fanno dentro una pagina (`key`), che sta in
/// `rect` in questo giro: la stessa regola (`banner::Spot`) di `window_guard` e
/// `button_guard`. In più il blocco che compare (non disegnato nel giro prima) conta
/// come spostato: comparso con il puntatore dentro `rect`, il clic vale solo se la
/// pressione comincia almeno `CLICK_GUARD` dopo. Il posto si chiede prima di
/// disegnare il blocco: l'angolo in alto a sinistra è quello di adesso, l'altezza
/// quella del giro prima (o tutta quella che resta, la prima volta: più guardia, non
/// meno).
pub(crate) fn spot_guard(
    ui: &egui::Ui,
    t: &Tokens,
    key: egui::Id,
    rect: egui::Rect,
) -> WindowGuard {
    let ctx = ui.ctx();
    let pass = ctx.cumulative_pass_nr();
    let seen_key = key.with("giro-visto");
    let last = ctx.data(|d| d.get_temp::<u64>(seen_key));
    ctx.data_mut(|d| d.insert_temp(seen_key, pass));
    let appeared = last.is_none_or(|l| l + 1 < pass);
    guard_at(ctx, t, key, ui.layer_id(), Some(rect), appeared)
}

/// Il corpo di `window_guard`, `button_guard` e `spot_guard`: `key` è la chiave della
/// guardia, `layer` lo strato sopra cui stanno le parole del clic scartato, `rect` il
/// posto di adesso e `appeared` dice che il blocco non c'era nel giro prima.
fn guard_at(
    ctx: &egui::Context,
    t: &Tokens,
    key: egui::Id,
    layer: egui::LayerId,
    rect: Option<egui::Rect>,
    appeared: bool,
) -> WindowGuard {
    let (now, pressed, released, hover) = ctx.input(|i| {
        (
            i.time,
            i.pointer.any_pressed(),
            i.pointer.any_released(),
            i.pointer.hover_pos(),
        )
    });
    let mut g = ctx
        .data(|d| d.get_temp::<Guarding>(key))
        .unwrap_or_default();
    if pressed {
        g.press_at = Some(now);
    }
    match (appeared, rect) {
        (true, Some(new)) => g.spot = banner::Spot::appeared(new, now, hover),
        _ => g.spot.follow(rect, now, hover),
    }
    let steady = g.spot.steady(g.press_at, released, now);
    if g.refused_at
        .is_some_and(|at| now - at < banner::REFUSED_FOR)
    {
        egui::Tooltip::always_open(ctx.clone(), layer, key, egui::PopupAnchor::Pointer).show(
            |ui| {
                ui.horizontal(|ui| {
                    widgets::icon(ui, Icon::Alert, 14.0, t.warn);
                    ui.label(
                        egui::RichText::new(banner::REFUSED)
                            .font(Face::Semibold.font(12.5))
                            .color(t.tx),
                    );
                });
            },
        );
    }
    ctx.data_mut(|d| d.insert_temp(key, g));
    WindowGuard { key, steady }
}

/// L'altezza massima del contenuto di un menu che si apre dal widget `anchor` sotto o
/// sopra di lui (un ComboBox, il riquadro di collegamento del binario stretto): al più
/// `want`, e mai tanto da finire sotto la fascia d'allarme o fuori dallo schermo dalla
/// parte dove c'è più spazio. egui lo apre dalla parte dove ci sta.
pub(crate) fn popup_height(ctx: &egui::Context, anchor: egui::Rect, want: f32) -> f32 {
    let room = below_band(ctx);
    let below = room.bottom() - anchor.bottom();
    let above = anchor.top() - room.top();
    (below.max(above) - POPUP_FRAME).clamp(0.0, want)
}

/// Nelle prove, gli intenti della fascia annotati prima di andare alla maniglia.
#[cfg(test)]
struct Tap<'a> {
    pilot: &'a PilotHandle,
    log: &'a std::cell::RefCell<Vec<gc_core::pilot::Intent>>,
}

#[cfg(test)]
impl banner::PilotControls for Tap<'_> {
    fn send(&self, i: gc_core::pilot::Intent) {
        self.log.borrow_mut().push(i);
        banner::PilotControls::send(self.pilot, i);
    }
    fn acknowledge_kill(&self, id: gc_core::pilot::CommandId) {
        banner::PilotControls::acknowledge_kill(self.pilot, id);
    }
}
/// Il binario della schermata di volo: solo icone (spec del volo §2.3).
pub(crate) const RAIL_NARROW: f32 = 64.0;
/// Quanto dura il passaggio del binario da una larghezza all'altra.
const RAIL_ANIMATION: f32 = 0.2;
/// L'id della schermata di volo, l'unica con il binario stretto.
pub(crate) const FLIGHT_PAGE: &str = "volo";
/// I margini dell'area di lavoro delle pagine che non ne chiedono altri: 22 ai lati,
/// 20 sopra e sotto.
pub(crate) const PAGE_MARGIN: Margin = Margin {
    left: 22,
    right: 22,
    top: 20,
    bottom: 20,
};
/// Il titolo di un gruppo del binario (16 sopra, l'etichetta, 6 sotto) e lo spazio
/// in cima all'elenco.
const RAIL_HEAD: f32 = 36.0;
const RAIL_TOP: f32 = 6.0;
/// Le età e i battiti sul video si rinfrescano a questo passo.
const REFRESH: Duration = Duration::from_millis(100);
const KEY_THEME: &str = "theme";
/// I controlli dei pezzi si rifanno a questo passo (i parametri non cambiano più in fretta).
const PIECES_REFRESH: Duration = Duration::from_secs(1);
const START_PAGE: &str = "panoramica";

/// Dove il simulatore (il veicolo finto scelto nel riquadro di collegamento o con
/// `--sim`) manda i suoi messaggi e dove la GCS ascolta: solo loopback.
pub const SIM_ADDRESS: SocketAddr =
    SocketAddr::new(std::net::IpAddr::V4(std::net::Ipv4Addr::LOCALHOST), 14550);

/// La finestra di partenza e quella minima (DESIGN.md, Layout).
pub const START_SIZE: [f32; 2] = [1360.0, 860.0];
pub const MIN_SIZE: [f32; 2] = [1000.0, 640.0];
/// Il lato massimo, in pixel fisici, delle superfici che eframe chiede a wgpu
/// quando la scheda video non dice il suo (è il limite che eframe 0.37 chiede).
const DEFAULT_MAX_TEXTURE: u32 = 8192;
/// Quanto si resta sotto il lato massimo, in punti: l'arrotondamento al pixel della
/// finestra non deve mai arrivare al limite.
const TEXTURE_MARGIN: f32 = 16.0;

/// Il lato massimo dell'area interna della finestra, in punti, con `ppp` pixel per
/// punto: una finestra più grande della superficie più grande che la scheda video
/// accetta (`max_texture` pixel fisici) fa fallire wgpu dentro eframe, senza un
/// errore che si possa gestire. Non scende mai sotto la finestra minima: la scala
/// che lo farebbe (oltre l'800 %) non esiste su Windows.
pub(crate) fn max_inner_side(max_texture: u32, ppp: f32) -> f32 {
    let side = (max_texture as f32 / ppp).floor() - TEXTURE_MARGIN;
    side.max(MIN_SIZE[0].max(MIN_SIZE[1]))
}

/// La riga della versione in fondo alla barra laterale, dalla versione del crate.
/// Il pannello del binario, largo `width`. Non si ridimensiona: la sua larghezza la
/// decide la pagina (`rail_width`), e un bordo trascinabile mostrerebbe la freccia
/// del ridimensionamento su un bordo che non si sposta (DESIGN.md, Binario).
pub(crate) fn rail_panel(width: f32) -> Panel {
    Panel::left("rail").exact_size(width).resizable(false)
}

/// Un pannello in fondo alto quanto il suo contenuto anche nel giro in cui il
/// contenuto cambia altezza (un avviso che compare, la riga dei messaggi al secondo).
/// egui dà a un pannello senza misura l'altezza del giro prima: il contenuto nuovo
/// uscirebbe dal fondo, o lascerebbe un vuoto, per un giro intero, che resta sullo
/// schermo fino al ridisegno dopo (lo sfarfallio). Quando l'altezza cambia il giro
/// non si mostra: egui lo rifà subito con l'altezza giusta.
pub(crate) fn fitted_bottom<R>(
    ui: &mut Ui,
    id: &'static str,
    frame: Frame,
    add: impl FnOnce(&mut Ui) -> R,
) -> R {
    let out = Panel::bottom(id).frame(frame).show(ui, add);
    widgets::redo_if_resized(
        ui.ctx(),
        egui::Id::NULL.with(("altezza-del-pannello-in-fondo", id)),
        out.response.rect.height(),
        "altezza del pannello in fondo al binario",
    );
    out.inner
}

pub(crate) fn version_line() -> String {
    format!("G-Controller {}", env!("CARGO_PKG_VERSION"))
}

/// Il fondo del binario: il collegamento e, sotto, la versione, ben leggibile (testo
/// 2 a 12,5 px, come il testo secondario del binario; DESIGN.md, Navigation).
pub(crate) fn rail_foot(
    ui: &mut Ui,
    t: &Tokens,
    conn: &mut ConnPanel,
    gcs: &Gcs,
    link: &LinkStats,
) {
    conn.ui(ui, t, gcs, link);
    ui.add_space(8.0);
    ui.label(
        RichText::new(version_line())
            .font(Face::Medium.font(12.5))
            .color(t.tx2),
    );
}

/// I controlli dei pezzi si fanno su una lettura finita: completa, o incompleta con
/// il totale noto (i parametri mai arrivati fanno "Non letto", `ParamLookup::all_read`;
/// quelli letti con una scrittura aperta o un valore incerto "In dubbio",
/// `ParamLookup::doubt`).
/// Durante la lettura, con i valori vecchi, prima di leggere e con una lettura senza
/// nessuna risposta (totale 0) non si giudica niente.
pub(crate) fn checks_apply(download: &Download) -> bool {
    match download {
        Download::Complete => true,
        Download::Incomplete { total, .. } => *total > 0,
        Download::Idle | Download::Running { .. } | Download::Stale => false,
    }
}

/// Disegna l'avviso del cambio di scheda, con Chiudi: `true` se si è chiuso.
pub(crate) fn draw_board_notice(ui: &mut Ui, t: &Tokens, text: &str) -> bool {
    widgets::notice(ui, t, t.warn, Icon::Alert, text, true)
}

/// Disegna l'avviso del veicolo non multicottero, senza pulsante.
pub(crate) fn draw_copter_notice(ui: &mut Ui, t: &Tokens, text: &str) {
    widgets::notice(ui, t, t.warn, Icon::Alert, text, false);
}

/// L'avviso "la scheda collegata è cambiata": si apre quando `board_changes` cambia
/// e non è zero, si chiude con il suo pulsante o quando il conteggio torna a zero
/// (un nuovo Connect o un Disconnect lo azzerano).
#[derive(Debug, Default)]
pub(crate) struct BoardWatch {
    seen: u32,
    pub(crate) open: bool,
}

impl BoardWatch {
    pub(crate) fn update(&mut self, changes: u32) {
        if changes != self.seen {
            self.open = changes > 0;
        }
        self.seen = changes;
    }
}

/// Gli armamenti visti dal core, letti a coppie dalla stessa copia: l'epoca
/// della sessione di volo (`FlightSession::epoch`) e il suo numero di armamenti
/// (`FlightSession::arm_events`). Il numero cresce a ogni armamento visto,
/// compreso quello di una scheda già armata al collegamento, e resta uguale
/// durante una perdita, al ritorno e a una riapertura del TCP; una sessione nuova
/// (un collegamento nuovo, un'altra scheda) ha un'epoca nuova e riparte da 0.
/// Lo 0 può non arrivare mai a una copia (un cambio di scheda dall'heartbeat con
/// la nuova già armata, una ripresa veloce, la finestra ridotta a icona): per
/// questo conta l'epoca, non il calo del numero.
#[derive(Debug, Default)]
pub(crate) struct ArmWatch {
    /// L'ultima coppia (epoca, armamenti) letta; l'epoca 0 il core non la usa
    /// mai, quindi la prima copia è sempre una sessione nuova.
    seen: (u64, u32),
}

impl ArmWatch {
    /// `true` quando c'è un armamento da guardare: un'epoca nuova con almeno un
    /// armamento, o la stessa epoca con il numero cresciuto.
    pub(crate) fn update(&mut self, epoch: u64, arm_events: u32) -> bool {
        let (seen_epoch, seen_events) = self.seen;
        let armed = if epoch == seen_epoch {
            arm_events > seen_events
        } else {
            arm_events > 0
        };
        self.seen = (epoch, arm_events);
        armed
    }

    /// `true` se `epoch` è di una sessione diversa dall'ultima letta.
    fn new_session(&self, epoch: u64) -> bool {
        epoch != self.seen.0
    }
}

/// L'avviso sopra una pagina che resta aperta all'armamento (`Page::holds_on_arm`),
/// con le parole che l'utente vede: la voce del menu a sinistra si chiama
/// «Schermata di volo» nel binario largo, che è quello sopra ogni pagina che non
/// è la schermata di volo (e nel tooltip della sua icona nel binario stretto).
pub(crate) const ARM_HELD: &str = concat!(
    "La scheda si è armata. Questa pagina resta aperta per non interrompere il ",
    "lavoro in corso; la schermata di volo è nella voce «Schermata di volo» del ",
    "menu a sinistra."
);

/// Lo stato dell'armamento letto dalla stessa copia dell'epoca e del conto: il
/// collegamento `Connected`, la scheda armata adesso (solo a collegamento
/// `Connected`) e l'armamento della prova motori, come lo dice il worker
/// (`MotorView::armed_by_test`). Senza collegamento lo stato della scheda non è
/// noto: `armed` è `false` ma non vuol dire disarmata.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub(crate) struct ArmFacts {
    pub(crate) connected: bool,
    pub(crate) armed: bool,
    pub(crate) by_test: bool,
}

/// L'apertura della schermata di volo all'armamento (spec del volo §2.2): una volta
/// per armamento visto con la scheda ancora armata, per la stessa strada di un clic
/// sul binario. Lasciata la schermata, non si torna a lei fino al prossimo
/// armamento; una pagina che trattiene (`Page::holds_on_arm`) resta, con l'avviso
/// `ARM_HELD`. L'armamento della prova motori (lo dice il worker,
/// `ArmFacts::by_test`) non apre niente finché è della prova: appena non lo è più,
/// con la scheda ancora armata, vale come un armamento visto in quel giro. Un
/// armamento contato senza collegamento aspetta il ritorno: si apre con la scheda
/// collegata e armata, si scarta con la scheda collegata e disarmata.
#[derive(Debug, Default)]
pub(crate) struct ArmOpening {
    watch: ArmWatch,
    /// La pagina rimasta aperta all'ultimo armamento, finché l'avviso vale: si
    /// chiude con il suo pulsante, lasciando la pagina o con una sessione nuova
    /// (un collegamento nuovo, un'altra scheda); torna al prossimo armamento.
    pub(crate) held: Option<String>,
    /// Un armamento visto e non ancora deciso: della prova motori (si guarda a
    /// ogni giro finché la scheda resta armata) o contato senza collegamento (si
    /// guarda al ritorno).
    waiting: bool,
}

impl ArmOpening {
    /// Il giro del guscio con l'epoca, gli armamenti e lo stato `facts` della
    /// copia: apre la schermata di volo in `current` a un armamento visto che non
    /// è della prova motori, se la pagina aperta non trattiene.
    pub(crate) fn update(
        &mut self,
        epoch: u64,
        arm_events: u32,
        facts: ArmFacts,
        pages: &[Box<dyn Page>],
        current: &mut String,
    ) {
        if self.watch.new_session(epoch) {
            self.held = None;
            self.waiting = false;
        }
        let seen = self.watch.update(epoch, arm_events);
        if facts.connected && !facts.armed && !seen {
            self.waiting = false;
        }
        // Un armamento contato fra due giri vale solo con la scheda collegata e armata
        // adesso: fra due giri lontani (un giro di disegno lento) la prova motori può
        // aver armato e chiuso con lo STOP confermato, e la copia di adesso, disarmata
        // e non più della prova, non dice di chi era. Senza collegamento la copia non
        // dice niente della scheda: l'armamento aspetta il ritorno.
        let real = if facts.by_test || !facts.connected {
            self.waiting |= seen;
            false
        } else {
            let waited = std::mem::take(&mut self.waiting);
            (seen || waited) && facts.armed
        };
        if real && current.as_str() != FLIGHT_PAGE {
            let page = pages.iter().find(|p| p.id() == current.as_str());
            if page.is_some_and(|p| p.holds_on_arm()) {
                self.held = Some(current.clone());
            } else {
                *current = FLIGHT_PAGE.to_string();
            }
        }
        if self
            .held
            .as_deref()
            .is_some_and(|id| id != current.as_str())
        {
            self.held = None;
        }
    }

    /// L'avviso si disegna solo sopra la pagina che ha trattenuto: dopo un clic sul
    /// binario nello stesso giro la pagina aperta è già un'altra.
    pub(crate) fn notice_on(&self, current: &str) -> bool {
        self.held.as_deref() == Some(current)
    }
}

/// Disegna l'avviso dell'armamento su una pagina che resta; `true` se si è chiuso. Il
/// lucchetto è quello della pastiglia «ARMATO».
pub(crate) fn draw_arm_notice(ui: &mut Ui, t: &Tokens) -> bool {
    widgets::notice(ui, t, t.warn, Icon::Lock, ARM_HELD, true)
}

/// L'avviso del rapporto della bussola che aspetta la decisione, sopra ogni
/// altra pagina: la sessione resta viva (niente è salvato e niente si scarta
/// lasciando la pagina) e blocca le altre calibrazioni e le scritture dei
/// parametri finché non si decide.
pub(crate) const MAG_REPORT_WAITING: &str = "Un rapporto della bussola aspetta la tua scelta: \
     niente è salvato finché non premi «Accetta e salva» nella pagina Bussola, e le altre \
     calibrazioni e le scritture dei parametri aspettano.";
/// Il pulsante dell'avviso, che apre la pagina della bussola.
pub(crate) const TO_COMPASS: &str = "Vai alla pagina Bussola";
/// L'id della pagina della bussola.
const COMPASS_PAGE: &str = "bussola";

/// Gli avvisi della bussola nel guscio.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum MagNotice {
    /// Un rapporto aspetta la decisione: il pulsante apre la pagina Bussola.
    Waiting,
    /// La scheda si è armata con il rapporto che aspettava, e il worker lo ha
    /// scartato (`MagOutcome::Armed`): «Chiudi» chiude la sessione finita.
    Discarded,
}

impl MagNotice {
    pub(crate) fn text(self) -> &'static str {
        match self {
            MagNotice::Waiting => MAG_REPORT_WAITING,
            MagNotice::Discarded => REPORT_DISCARDED_ARMED,
        }
    }

    /// Il pulsante dell'avviso.
    pub(crate) fn action(self) -> &'static str {
        match self {
            MagNotice::Waiting => TO_COMPASS,
            MagNotice::Discarded => "Chiudi",
        }
    }
}

/// L'avviso della bussola sopra la pagina `current` con la sessione in
/// `phase`: il rapporto che aspetta, o quello scartato all'armamento finché
/// non si chiude. Mai sopra la pagina Bussola, che li dice già, né sopra la
/// schermata di volo, che mostra solo gli avvisi del volo.
pub(crate) fn mag_notice(current: &str, phase: MagPhase) -> Option<MagNotice> {
    if current == COMPASS_PAGE || current == FLIGHT_PAGE {
        return None;
    }
    match phase {
        MagPhase::Reported => Some(MagNotice::Waiting),
        MagPhase::Finished(MagOutcome::Armed) => Some(MagNotice::Discarded),
        _ => None,
    }
}

/// Disegna l'avviso della bussola `notice`; `true` se si è premuto il suo pulsante.
pub(crate) fn draw_mag_notice(ui: &mut Ui, t: &Tokens, notice: MagNotice) -> bool {
    widgets::notice_with(
        ui,
        t,
        t.warn,
        Icon::Alert,
        notice.text(),
        Some(notice.action()),
    )
}

/// Un avviso del guscio nella zona degli avvisi (`GcApp::band`).
#[derive(Debug, Clone, PartialEq)]
pub(crate) enum ShellNotice {
    /// La scheda si è armata su una pagina che resta: si chiude.
    Arm,
    /// Un rapporto della bussola che aspetta la decisione, o scartato all'armamento.
    Mag(MagNotice),
    /// La scheda collegata è cambiata: si chiude.
    Board(String),
    /// Il veicolo non è di ArduCopter: resta finché è così.
    NotCopter(String),
}

impl ShellNotice {
    /// Il testo dell'avviso, per la striscia.
    pub(crate) fn text(&self) -> &str {
        match self {
            ShellNotice::Arm => ARM_HELD,
            ShellNotice::Mag(m) => m.text(),
            ShellNotice::Board(text) | ShellNotice::NotCopter(text) => text,
        }
    }

    /// Disegna l'avviso nell'elenco; `true` se si è premuto il suo pulsante.
    pub(crate) fn draw(&self, ui: &mut Ui, t: &Tokens) -> bool {
        match self {
            ShellNotice::Arm => draw_arm_notice(ui, t),
            ShellNotice::Mag(m) => draw_mag_notice(ui, t, *m),
            ShellNotice::Board(text) => draw_board_notice(ui, t, text),
            ShellNotice::NotCopter(text) => {
                draw_copter_notice(ui, t, text);
                false
            }
        }
    }
}

/// Il testo dell'avviso di cambio scheda, con l'identità di quella collegata ora.
pub(crate) fn board_notice(board: Option<BoardIdentity>) -> String {
    let Some(b) = board else {
        return "La scheda collegata è cambiata.".to_string();
    };
    let who = format!("SYSID {}, componente {}", b.system, b.component);
    let uid = match b.uid {
        BoardUid::Known { .. } => format!("UID {}", uid_text(b.uid)),
        // La stessa frase della Stato, con la sua conseguenza: è proprio il caso in
        // cui due schede non si distinguono.
        BoardUid::NotReported => {
            return format!("La scheda collegata è cambiata: ora {who}. {NO_UID}");
        }
        BoardUid::Unknown => "UID non ancora letto: finché la scheda non manda \
                              AUTOPILOT_VERSION non si sa se è la stessa di prima"
            .to_string(),
    };
    format!("La scheda collegata è cambiata: ora {who}; {uid}.")
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Group {
    Board,
    Configure,
    /// Le impostazioni del programma, in fondo al binario.
    Program,
}

pub(crate) struct NavEntry {
    pub(crate) id: String,
    /// Il titolo intero, nella barra in alto.
    pub(crate) title: String,
    /// Il titolo della barra laterale.
    pub(crate) rail_title: String,
    /// Il titolo breve, a parole intere, che la barra in alto mostra quando l'intero
    /// non ci sta (DESIGN.md, Barra in alto).
    pub(crate) short: String,
    icon: Option<Icon>,
    number: Option<u8>,
    group: Group,
}

/// Le voci della barra laterale: le schermate della scheda (con la schermata di
/// volo, sempre raggiungibile, collegati o no, armati o no), i pezzi del profilo e,
/// in fondo, le impostazioni del programma.
pub(crate) fn nav_entries(profile: &Profile) -> Vec<NavEntry> {
    let board = [
        ("panoramica", "Panoramica", "Panoramica", Icon::Overview),
        ("stato", "Stato dei sensori", "Sensori", Icon::Chip),
        ("parametri", "Parametri", "Parametri", Icon::Params),
        ("messaggi", "Messaggi", "Messaggi", Icon::Messages),
        (FLIGHT_PAGE, "Schermata di volo", "Volo", Icon::Flight),
    ];
    let boards = board.map(|(id, title, short, icon)| NavEntry {
        id: id.to_string(),
        title: title.to_string(),
        rail_title: title.to_string(),
        short: short.to_string(),
        icon: Some(icon),
        number: None,
        group: Group::Board,
    });
    let pieces = profile.pieces.iter().map(|p| NavEntry {
        id: p.id.clone(),
        title: p.title.clone(),
        rail_title: p.short.clone(),
        short: p.bar_title().to_string(),
        icon: None,
        number: Some(p.number),
        group: Group::Configure,
    });
    let settings = NavEntry {
        id: "impostazioni".to_string(),
        title: "Impostazioni".to_string(),
        rail_title: "Impostazioni".to_string(),
        short: "Impostazioni".to_string(),
        icon: Some(Icon::Settings),
        number: None,
        group: Group::Program,
    };
    boards
        .into_iter()
        .chain(pieces)
        .chain(std::iter::once(settings))
        .collect()
}

/// La larghezza del binario con la pagina `page` aperta: stretto nella schermata di
/// volo, largo nelle altre.
pub(crate) fn rail_width(page: &str) -> f32 {
    if page == FLIGHT_PAGE {
        RAIL_NARROW
    } else {
        RAIL_WIDTH
    }
}

/// Le voci del binario stretto: solo quelle con l'icona, nell'ordine del binario
/// largo. I pezzi della configurazione non ci sono: si raggiungono tornando al
/// binario largo con un clic su un'icona.
pub(crate) fn narrow_entries(nav: &[NavEntry]) -> Vec<&NavEntry> {
    nav.iter().filter(|e| e.icon.is_some()).collect()
}

/// Mentre il binario passa da una larghezza all'altra, larga `width` verso
/// `target`, il contenuto largo si disegna solo ad allargamento finito: prima non ci
/// sta, e nessun testo deve restare tagliato a metà. Verso lo stretto il contenuto
/// stretto si disegna subito.
pub(crate) fn wide_content(target: f32, width: f32) -> bool {
    target > RAIL_NARROW && width >= target - 0.5
}

/// L'animazione del binario, largo `width` verso `target`, è finita: la larghezza è a
/// meno di mezzo punto da quella di arrivo. La schermata di volo lo usa per non dire
/// «Finestra troppo piccola» mentre il binario si stringe (spec del volo §2.3).
pub(crate) fn rail_settled(target: f32, width: f32) -> bool {
    (width - target).abs() < 0.5
}

/// I margini dell'area di lavoro per la pagina aperta: quelli che chiede, o quelli
/// del guscio.
pub(crate) fn page_margin(page: Option<&dyn Page>) -> Margin {
    page.and_then(|p| p.margins()).unwrap_or(PAGE_MARGIN)
}

/// Il binario stretto della schermata di volo: il marchio; le voci con l'icona
/// (`narrow_entries`), con il nome nel tooltip; in fondo il punto dell'heartbeat e
/// il pulsante dello stato del collegamento, che apre il riquadro di collegamento
/// (`ConnPanel::narrow_ui`). Restituisce l'id della voce scelta.
pub(crate) fn narrow_rail(
    ui: &mut Ui,
    t: &Tokens,
    entries: &[&NavEntry],
    current: &str,
    conn: &mut ConnPanel,
    gcs: &Gcs,
    link: &LinkStats,
) -> Option<String> {
    // I tooltip del binario passano da `widgets::rail_tip`, a destra del suo bordo.
    let edge = ui.max_rect().right();
    Panel::top("brand-narrow")
        .exact_size(BAR_HEIGHT)
        .frame(Frame::NONE)
        .show(ui, |ui| {
            ui.vertical_centered(|ui| {
                ui.add_space((BAR_HEIGHT - BRAND_MARK) / 2.0);
                brand_mark(ui, t);
            });
        });
    fitted_bottom(
        ui,
        "connection-narrow",
        Frame::new().inner_margin(Margin::symmetric(0, 14)),
        |ui| {
            ui.vertical_centered(|ui| {
                ui.spacing_mut().item_spacing.y = 6.0;
                conn.narrow_ui(ui, t, gcs, link, edge);
            });
        },
    );
    let mut chosen = None;
    CentralPanel::no_frame().show(ui, |ui| {
        ui.add_space(RAIL_TOP);
        ui.spacing_mut().item_spacing.y = 0.0;
        for entry in entries {
            let Some(icon) = entry.icon else { continue };
            ui.vertical_centered(|ui| {
                let selected = entry.id == current;
                let response = widgets::nav_icon(ui, t, icon, selected);
                widgets::rail_tip(&response, edge, entry.title.as_str());
                if response.clicked() {
                    chosen = Some(entry.id.clone());
                }
            });
        }
    });
    chosen
}

/// Del veicolo si copiano solo i valori che servono al guscio, e solo con il
/// collegamento attivo: altrimenti restano vecchi dati dell'ultima sessione.
#[cfg_attr(test, derive(Clone))]
pub(crate) struct VehicleView {
    /// Il modo come si scrive (`chrome::mode_text`): un nome di ArduCopter solo per
    /// un veicolo di ArduCopter, altrimenti "modo N".
    pub(crate) mode: Option<String>,
    /// Il numero del modo dell'ultimo HEARTBEAT (`Vehicle::custom_mode`): la pagina del
    /// joypad lo confronta con i cambi di modo chiesti.
    pub(crate) custom_mode: Option<u32>,
    /// `Vehicle::is_copter`: `None` finché l'heartbeat non dice il tipo.
    pub(crate) copter: Option<bool>,
    /// Il tipo dichiarato dall'heartbeat, per l'avviso di un veicolo che non è di
    /// ArduCopter.
    pub(crate) mav_type: Option<MavType>,
    /// `None` finché l'heartbeat non ha detto il tipo del veicolo ("—").
    pub(crate) armed: Option<bool>,
    pub(crate) firmware: Option<Firmware>,
    pub(crate) battery_volt: Option<f32>,
    pub(crate) gps: Option<Gps>,
    /// La soglia dell'HDOP per armare (GPS_HDOP_GOOD, in centesimi sulla scheda);
    /// `None` se il parametro non è letto o è in dubbio.
    pub(crate) hdop_good: Option<f32>,
    /// L'ultimo testo, se è attuale (`Vehicle::last_current_text`): uno di
    /// prima di un'interruzione che lo rende incerto non è di adesso.
    pub(crate) last_text: Option<StatusText>,
    /// La scheda ha testi, ma nessuno attuale.
    pub(crate) only_before: bool,
}

/// Quello che il guscio copia del veicolo collegato: l'ultimo testo solo se è
/// attuale (`Vehicle::last_current_text`), e se ce ne sono solo di prima; dai
/// parametri, la soglia dell'HDOP per armare.
pub(crate) fn vehicle_view(v: &Vehicle, p: &dyn ParamLookup) -> VehicleView {
    let last_text = v.last_current_text().cloned();
    VehicleView {
        mode: mode_text(v.is_copter(), v.mode, v.custom_mode),
        custom_mode: v.custom_mode,
        copter: v.is_copter(),
        mav_type: v.mav_type,
        armed: v.mav_type.map(|_| v.armed),
        firmware: v.firmware,
        battery_volt: v.battery.map(|b| b.volt),
        gps: v.gps,
        hdop_good: p.value("GPS_HDOP_GOOD").map(|c| c / 100.0),
        only_before: !v.texts.is_empty() && last_text.is_none(),
        last_text,
    }
}

pub(crate) struct Snapshot {
    pub(crate) link: LinkStats,
    pub(crate) vehicle: Option<VehicleView>,
    /// Gli stati dei pezzi hanno senso solo con i parametri appena scaricati.
    pub(crate) pieces: Option<Arc<Vec<PieceReport>>>,
    /// L'ora di sistema della copia: un'ora di un altro giorno porta la data.
    pub(crate) now: SystemTime,
    /// L'epoca della sessione di volo (`FlightSession::epoch`) e i suoi armamenti
    /// visti (`FlightSession::arm_events`), letti insieme in ogni stato del
    /// collegamento: a collegamento perso la sessione resta e il numero non scende.
    pub(crate) arm_epoch: u64,
    pub(crate) arm_events: u32,
    /// La scheda armata adesso e l'armamento della prova motori, dalla stessa
    /// copia.
    pub(crate) arm_facts: ArmFacts,
    /// Il collegamento è il simulatore: i dati sono finti, e va detto
    /// (`conn::SIM_MARK`) dovunque si mostra il collegamento.
    pub(crate) simulated: bool,
    /// La fase della sessione della bussola, per i suoi avvisi del guscio.
    pub(crate) mag_phase: MagPhase,
}

/// Da dove legge il joypad: SDL (il joypad vero) o il joypad finto comandato dalla
/// pagina (solo con `--sim` senza `--sdl`, decisione 17 del piano del joypad).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum PadSource {
    Sdl,
    Fake,
}

/// Le scelte del joypad all'avvio, da `Options`: la sorgente, l'archivio delle
/// configurazioni e le opzioni del runtime. Le usano il `Joypad::start` vero e quello
/// delle prove: la regola è una sola.
pub(crate) struct JoypadParts {
    pub(crate) source: PadSource,
    pub(crate) store: PadStore,
    pub(crate) options: RuntimeOptions,
}

/// Le parti del joypad per le opzioni `o`, il profilo e la cartella delle
/// configurazioni `dir`:
/// - la sorgente: il joypad finto solo con `--sim` senza `--sdl` (decisione 17);
/// - l'archivio: sul disco, in sola lettura con `--sim` (nessun esito della prova al
///   banco si scrive), in memoria senza la cartella dell'utente;
/// - le opzioni: `--sim`, le funzioni ausiliarie del profilo una volta, e il joypad
///   finto, che il runtime lascia solo con il simulatore.
pub(crate) fn joypad_parts(o: Options, profile: &Profile, dir: Option<PathBuf>) -> JoypadParts {
    let source = if o.sim && !o.sdl {
        PadSource::Fake
    } else {
        PadSource::Sdl
    };
    let store = match dir {
        None => PadStore::in_memory(),
        Some(d) if o.sim => PadStore::read_only(d),
        Some(d) => PadStore::on_disk(d),
    };
    let mut aux: Vec<u16> = profile.aux.iter().map(|a| a.function).collect();
    aux.sort_unstable();
    aux.dedup();
    JoypadParts {
        source,
        store,
        options: RuntimeOptions {
            sim: o.sim,
            aux,
            fake_pad: source == PadSource::Fake,
        },
    }
}

/// Il joypad da scegliere quando non ce n'è uno: il primo dell'elenco.
pub(crate) fn first_pick(selected: Option<&str>, pads: &[PadInfo]) -> Option<String> {
    match selected {
        Some(_) => None,
        None => pads.first().map(|p| p.guid.clone()),
    }
}

/// Il joypad avviato dal guscio: la maniglia del runtime del pilota, il joypad finto
/// (con `--sim`), il thread del lettore e quello dell'allarme, che si fermano quando
/// cadono. I campi cadono nell'ordine in cui sono scritti, ed è l'ordine della
/// chiusura: prima l'allarme (fermato e unito; tiene il pilota solo con una maniglia
/// debole), poi la maniglia del pilota (nessun giro di «gc-pilot» comincia dopo), per
/// ultimo il lettore. Così il pilota non vede mai il joypad perso per il lettore fermo e
/// non manda levette neutre né Loiter mentre l'applicazione si chiude.
pub(crate) struct Joypad {
    _alarm: Option<AlarmThread>,
    pub(crate) pilot: PilotHandle,
    pub(crate) fake: Option<FakePadHandle>,
    _reader: Option<ReaderHandle>,
}

impl Joypad {
    /// Il lettore del joypad e il thread «gc-pilot».
    #[cfg(not(test))]
    fn start(gcs: &Gcs, o: Options, profile: &Profile) -> Joypad {
        let parts = joypad_parts(o, profile, PadStore::default_dir());
        let slot = PadSlot::new();
        let (factory, fake) = match parts.source {
            PadSource::Sdl => (gc_pad::factory(), None),
            PadSource::Fake => {
                let (factory, handle) = fake_pad();
                (factory, Some(handle))
            }
        };
        let reader = gc_core::pilot::input::spawn_reader(factory, Arc::clone(&slot));
        let pilot = PilotRuntime::start(gcs.clone(), slot, parts.store, parts.options);
        let alarm = AlarmThread::spawn(pilot.downgrade(), banner::alarm_beep);
        Joypad {
            pilot,
            fake,
            _reader: Some(reader),
            _alarm: Some(alarm),
        }
    }

    /// Nelle prove: le stesse parti (`joypad_parts`), ma nessun joypad vero, nessun
    /// thread, niente su disco. Il runtime è quello a passi, che nessuno fa girare: lo
    /// stato resta quello di partenza, e le prove danno alla fascia gli stati che
    /// vogliono (`GcApp::status_override`).
    #[cfg(test)]
    fn start(gcs: &Gcs, o: Options, profile: &Profile) -> Joypad {
        let parts = joypad_parts(o, profile, None);
        let (pilot, _stepper) =
            PilotRuntime::stepped(gcs.clone(), PadSlot::new(), parts.store, parts.options);
        let fake = (parts.source == PadSource::Fake).then(|| fake_pad().1);
        Joypad {
            pilot,
            fake,
            _reader: None,
            _alarm: None,
        }
    }
}

#[cfg(test)]
impl Joypad {
    /// Nelle prove dei flussi della pagina del joypad: il runtime e il joypad finto dati
    /// dalla prova, che li fa girare a passi.
    pub(crate) fn of(pilot: PilotHandle, fake: Option<FakePadHandle>) -> Joypad {
        Joypad {
            pilot,
            fake,
            _reader: None,
            _alarm: None,
        }
    }
}

pub struct GcApp {
    gcs: Gcs,
    profile: Profile,
    meta: &'static MetaDb,
    pages: Vec<Box<dyn Page>>,
    nav: Vec<NavEntry>,
    current: String,
    theme: ThemeKind,
    conn: ConnPanel,
    /// Ultimo risultato dei controlli e quando è stato calcolato.
    pieces: Option<Arc<Vec<PieceReport>>>,
    pieces_at: Option<Instant>,
    /// Dove è arrivato l'elenco del binario, quando le voci non ci stanno tutte.
    rail: rail::Rail,
    /// Come il guscio manda i comandi di `go_to`: al worker; le prove lo sostituiscono
    /// per vederne l'ordine rispetto a quello che disegnano le pagine.
    send: fn(&Gcs, Command),
    /// L'avviso di cambio della scheda collegata.
    board: BoardWatch,
    /// L'apertura della schermata di volo all'armamento e il suo avviso.
    arming: ArmOpening,
    /// Il lato massimo delle superfici della scheda video, in pixel fisici.
    max_texture: u32,
    /// La scala con cui si è dato l'ultimo limite alla finestra (`max_inner_side`).
    limited_at: Option<f32>,
    /// La chiave delle mappe, letta all'avvio e data a ogni pagina.
    map_key: MapKey,
    /// Il registro delle calibrazioni degli ESC, letto all'avvio e dato alle pagine.
    /// Nelle prove non tocca la cartella dell'utente: «non disponibile», salvo le
    /// prove che lo mettono in una cartella temporanea.
    pub(crate) esc: pages::EscStore,
    /// Il joypad e il runtime del pilota.
    joypad: Joypad,
    /// Il registro di debug del simulatore, dal lato dell'app (`simlog`).
    simlog: crate::simlog::SimWatch,
    /// Le prove mettono qui lo stato del pilota che la fascia deve mostrare.
    #[cfg(test)]
    status_override: Option<PilotStatus>,
    /// Gli intenti partiti dalla fascia, nelle prove (vanno anche alla maniglia).
    #[cfg(test)]
    band_sent: std::cell::RefCell<Vec<gc_core::pilot::Intent>>,
    /// Il joypad dell'avvio è già stato scelto (una volta sola).
    picked: bool,
    /// Il joypad scelto dall'utente, ricordato fra un avvio e l'altro (`pad_memory`).
    pad_memory: pad_memory::PadMemory,
    /// La nota del ricordo data per ultima alle pagine (`Handoff::PadNote`).
    pad_note: Option<Handoff>,
    /// Col simulatore interno, l'attivazione per il volo partita da sola (`sim_flight`).
    sim_flight: sim_flight::SimFlight,
    /// La domanda di conferma aperta e i posti dei pulsanti della fascia.
    band_state: BandState,
    /// Il pulsante di «Riprendi il comando», letto dalla configurazione una volta per
    /// ogni attesa della ripresa (il suo inizio).
    resume_hint: Option<(Instant, String)>,
    /// Da quando il joypad è fermo, per l'avviso prima che si spenga (`pad_idle`).
    pad_idle: PadIdle,
    /// Il posto della striscia degli avvisi nell'ultimo giro, per le prove.
    #[cfg(test)]
    band: Option<egui::Rect>,
    /// Il posto dell'elenco sotto la striscia nell'ultimo giro in cui era aperto, per
    /// le prove.
    #[cfg(test)]
    band_list: Option<egui::Rect>,
    /// La domanda della chiusura con il flusso del joypad attivo e la scheda armata.
    close: close::CloseAsk,
    /// L'ora del giro, letta una volta all'inizio di `logic` (`read_clock`): la stessa
    /// per il guscio e per tutte le pagine.
    now: Instant,
    /// L'ora di sistema dello stesso istante.
    wall: SystemTime,
    /// Nelle prove a passi: l'ora data dalla prova, al posto di quella vera
    /// (`frames::Run`).
    #[cfg(test)]
    test_clock: Option<(Instant, SystemTime)>,
}

impl GcApp {
    /// Con `--sim` il riquadro di collegamento sceglie il simulatore e si collega
    /// subito. Il joypad parte qui (`Joypad::start`).
    pub fn new(cc: &eframe::CreationContext<'_>, opts: Options) -> GcApp {
        let theme = cc
            .storage
            .and_then(|s| s.get_string(KEY_THEME))
            .and_then(|name| ThemeKind::from_name(&name))
            .unwrap_or(ThemeKind::Dark);
        theme::install_fonts(&cc.egui_ctx);
        theme::apply(&cc.egui_ctx, theme);
        let ctx = cc.egui_ctx.clone();
        let gcs = Gcs::start(Box::new(move || ctx.request_repaint()));
        let mut conn = ConnPanel::load(cc.storage);
        conn.set_sim_memory(ConnPanel::default_sim_memory());
        if opts.sim {
            conn.start_simulator(&gcs);
        }
        let profile = Profile::embedded();
        let joypad = Joypad::start(&gcs, opts, &profile);
        let max_texture = cc
            .wgpu_render_state
            .as_ref()
            .map_or(DEFAULT_MAX_TEXTURE, |rs| {
                rs.device.limits().max_texture_dimension_2d
            });
        GcApp {
            gcs,
            nav: nav_entries(&profile),
            profile,
            meta: MetaDb::embedded(),
            pages: pages::registry(),
            current: START_PAGE.to_string(),
            theme,
            conn,
            pieces: None,
            pieces_at: None,
            rail: rail::Rail::default(),
            send: |gcs, command| gcs.send(command),
            board: BoardWatch::default(),
            arming: ArmOpening::default(),
            max_texture,
            limited_at: None,
            map_key: MapKey::user(),
            esc: pages::EscStore::load(if cfg!(test) {
                None
            } else {
                pages::EscStore::default_path()
            }),
            joypad,
            #[cfg(test)]
            status_override: None,
            simlog: crate::simlog::SimWatch::default(),
            #[cfg(test)]
            band_sent: std::cell::RefCell::new(Vec::new()),
            picked: false,
            pad_memory: pad_memory::PadMemory::user(opts.sim),
            pad_note: None,
            sim_flight: sim_flight::SimFlight::default(),
            band_state: BandState::default(),
            resume_hint: None,
            pad_idle: PadIdle::default(),
            #[cfg(test)]
            band: None,
            #[cfg(test)]
            band_list: None,
            close: close::CloseAsk::default(),
            now: Instant::now(),
            wall: SystemTime::now(),
            #[cfg(test)]
            test_clock: None,
        }
    }

    /// Legge l'ora del giro (nelle prove a passi, quella data dalla prova).
    fn read_clock(&mut self) {
        #[cfg(test)]
        if let Some((now, wall)) = self.test_clock {
            (self.now, self.wall) = (now, wall);
            return;
        }
        (self.now, self.wall) = (Instant::now(), SystemTime::now());
    }

    /// Sceglie il joypad quando non ce n'è uno scelto, una volta sola: quello ricordato
    /// dall'avvio di prima se è collegato, altrimenti il primo dell'elenco
    /// (`pad_memory`); poi la scelta è dell'utente, e quella del menu si ricorda
    /// (`Handoff::PadChosen`). Scegliere non attiva.
    fn pick_pad(&mut self, pads: &[PadInfo]) {
        if self.picked {
            return;
        }
        let selected = self.joypad.pilot.slot().selected();
        match self.pad_memory.pick(selected.as_deref(), pads) {
            Some(guid) => {
                self.joypad.pilot.select_pad(Some(guid));
                self.picked = true;
            }
            None => self.picked = selected.is_some(),
        }
    }

    /// La zona degli avvisi, in un posto fisso sopra la pagina, sotto la barra in alto e
    /// con i margini della pagina ai lati, solo quando c'è un avviso: la striscia
    /// (`banner::strip`) e sotto di lei l'elenco aperto (`banner::overlay`), alto al più
    /// fino a `LIST_SHARE` della finestra. Non prende spazio: la pagina non si sposta mai
    /// e non perde altezza, e la striscia ne copre l'inizio finché c'è. Le voci sono le
    /// fasce del joypad e gli avvisi del guscio (`shell_notices`). Striscia ed elenco
    /// stanno nello strato più alto (`Order::Tooltip`), sopra le finestre e le finestre
    /// modali delle pagine: i loro pulsanti rispondono sempre. Le finestre delle pagine
    /// stanno sotto il posto della striscia (`dialog_room`), i menu e i riquadri sotto la
    /// zona (`popup_height`), i tooltip della barra in alto si aprono sotto di lei
    /// (`widgets::tip`) e quelli del binario, largo e stretto (`widgets::rail_tip`), a
    /// destra del binario con la cima al suo fondo. Il suono non è qui: lo fa il thread
    /// dell'allarme (`AlarmThread`), anche senza giri. Dà la pagina chiesta da un avviso.
    fn band(
        &mut self,
        ui: &mut Ui,
        t: &Tokens,
        snap: &Snapshot,
        s: &PilotStatus,
        margin: Margin,
    ) -> Option<String> {
        let hint = match s.state {
            SafetyState::AwaitResume { since, .. } => {
                let pilot = &self.joypad.pilot;
                let (_, hint) = self
                    .resume_hint
                    .take()
                    .filter(|(at, _)| *at == since)
                    .unwrap_or_else(|| (since, banner::resume_hint(pilot.config().as_ref())));
                self.resume_hint = Some((since, hint.clone()));
                hint
            }
            _ => {
                self.resume_hint = None;
                String::new()
            }
        };
        let mode = snap.vehicle.as_ref().and_then(|v| v.mode.as_deref());
        let mut models = banner::banners(s, mode, &hint);
        models.extend(self.pad_idle.banner(self.now));
        let notices = self.shell_notices(snap);
        let count = models.len() + notices.len();
        let page = ui.available_rect_before_wrap();
        let top = page.top() + f32::from(BAND_TOP);
        let left = page.left() + f32::from(margin.left);
        let width = page.width() - f32::from(margin.left) - f32::from(margin.right);
        let strip_bottom = top + banner::strip_height(ui);
        ui.ctx()
            .data_mut(|d| d.insert_temp(egui::Id::NULL.with(STRIP_BOTTOM), strip_bottom));
        #[cfg(test)]
        {
            self.band = None;
            self.band_list = None;
        }
        if count == 0 {
            self.band_state = BandState::default();
            let had_zone = band_bottom(ui.ctx()).is_some();
            ui.ctx()
                .data_mut(|d| d.remove::<f32>(egui::Id::NULL.with(BAND_BOTTOM)));
            // Il binario si è disegnato prima con il fondo della zona che non c'è più (i
            // suoi tooltip si ancorano lì): il giro si rifà.
            if had_zone {
                widgets::redo_if_resized(
                    ui.ctx(),
                    egui::Id::NULL.with(BAND_HEIGHT),
                    0.0,
                    "zona degli avvisi sparita",
                );
            }
            return None;
        }
        let pilot = &self.joypad.pilot;
        #[cfg(test)]
        let tap = Tap {
            pilot,
            log: &self.band_sent,
        };
        #[cfg(test)]
        let pilot = &tap;
        let st = &mut self.band_state;
        let opaque = |ui: &mut Ui, body: &mut dyn FnMut(&mut Ui)| {
            Frame::new()
                .fill(t.bg)
                .corner_radius(egui::CornerRadius::same(6))
                .shadow(ui.visuals().popup_shadow)
                .show(ui, |ui| {
                    ui.set_width(width);
                    body(ui);
                });
        };
        let strip = egui::Area::new(egui::Id::NULL.with("fascia"))
            .order(egui::Order::Tooltip)
            .fade_in(false)
            .fixed_pos(pos2(left, top))
            .show(ui.ctx(), |ui| {
                ui.set_width(width);
                let first = notices.first().map(ShellNotice::text);
                opaque(ui, &mut |ui| {
                    banner::strip(ui, t, &models, first, count, pilot, st);
                });
            })
            .response
            .rect;
        let mut bottom = strip.bottom();
        let mut pressed = Vec::new();
        #[cfg(test)]
        {
            self.band = Some(strip);
        }
        if banner::overlay_open(st) {
            let top = strip.bottom() + banner::BANNER_GAP;
            let limit = LIST_SHARE * ui.ctx().content_rect().height();
            let room = (page.bottom() - LIST_BOTTOM).min(limit) - top;
            let room = room.max(0.0);
            let list = egui::Area::new(egui::Id::NULL.with("elenco-degli-avvisi"))
                .order(egui::Order::Tooltip)
                .fade_in(false)
                .fixed_pos(pos2(left, top))
                .show(ui.ctx(), |ui| {
                    ui.set_width(width);
                    opaque(ui, &mut |ui| {
                        banner::overlay(ui, t, &models, pilot, st, room, |ui| {
                            for n in &notices {
                                if n.draw(ui, t) {
                                    pressed.push(n.clone());
                                }
                            }
                        });
                    });
                });
            bottom = list.response.rect.bottom();
            #[cfg(test)]
            {
                self.band_list = Some(list.response.rect);
            }
        }
        ui.ctx().data_mut(|d| {
            d.insert_temp(egui::Id::NULL.with(BAND_BOTTOM), bottom);
        });
        widgets::redo_if_resized(
            ui.ctx(),
            egui::Id::NULL.with(BAND_HEIGHT),
            bottom - strip.top(),
            "altezza della zona degli avvisi",
        );
        let mut goto = None;
        for n in pressed {
            match n {
                ShellNotice::Arm => self.arming.held = None,
                ShellNotice::Mag(MagNotice::Waiting) => goto = Some(COMPASS_PAGE.to_string()),
                ShellNotice::Mag(MagNotice::Discarded) => (self.send)(
                    &self.gcs,
                    Command::Calib(CalRequest::Mag(MagRequest::Clear)),
                ),
                ShellNotice::Board(_) => self.board.open = false,
                ShellNotice::NotCopter(_) => {}
            }
        }
        goto
    }

    /// La zona degli avvisi dell'ultimo giro: la striscia e, se aperto, l'elenco.
    #[cfg(test)]
    pub(crate) fn zone(&self) -> Option<egui::Rect> {
        self.band.map(|b| self.band_list.map_or(b, |l| b.union(l)))
    }

    /// La finestra non diventa mai più grande di quanto la scheda video possa
    /// disegnare: il limite si dà al primo disegno e a ogni cambio di scala (la
    /// finestra portata su uno schermo con un'altra scala, lo zoom).
    fn limit_window(&mut self, ctx: &egui::Context) {
        let ppp = ctx.pixels_per_point();
        if self.limited_at != Some(ppp) {
            self.limited_at = Some(ppp);
            let side = max_inner_side(self.max_texture, ppp);
            ctx.send_viewport_cmd(egui::ViewportCommand::MaxInnerSize(egui::vec2(side, side)));
        }
    }

    /// Gli avvisi del guscio, dal più importante: la scheda si è armata su una pagina
    /// che resta (si chiude), un rapporto della bussola aspetta la decisione (resta
    /// finché aspetta; il suo pulsante apre la pagina Bussola, che si restituisce) o è
    /// stato scartato all'armamento (si chiude, e con lui la sessione finita), la
    /// scheda collegata è cambiata (si chiude), il veicolo non è di ArduCopter (resta
    /// finché è così). Stanno nella zona degli avvisi (`band`).
    fn shell_notices(&self, snap: &Snapshot) -> Vec<ShellNotice> {
        let mut out = Vec::new();
        if self.arming.notice_on(&self.current) {
            out.push(ShellNotice::Arm);
        }
        if let Some(m) = mag_notice(&self.current, snap.mag_phase) {
            out.push(ShellNotice::Mag(m));
        }
        if self.board.open {
            out.push(ShellNotice::Board(board_notice(snap.link.board)));
        }
        if let Some(v) = snap.vehicle.as_ref().filter(|v| v.copter == Some(false)) {
            out.push(ShellNotice::NotCopter(not_a_copter(v.mav_type)));
        }
        out
    }

    fn snapshot(&mut self, pilot: &PilotStatus) -> Snapshot {
        let due = self
            .pieces_at
            .is_none_or(|at| self.now.saturating_duration_since(at) >= PIECES_REFRESH);
        let (link, vehicle, fresh, params, (arm_epoch, arm_events, arm_facts), mag_phase) =
            self.gcs.read(|s| {
                let connected = s.link.state == LinkState::Connected;
                let vehicle = connected.then(|| vehicle_view(&s.vehicle, &s.params));
                let fresh = connected && checks_apply(s.params.state());
                // Si copia quello che serve ai controlli e si calcola fuori dal lock.
                let params =
                    (fresh && due).then(|| (s.params.clone(), pages::EscStore::board_of(s)));
                let facts = ArmFacts {
                    connected,
                    armed: connected && s.vehicle.armed,
                    by_test: s.calib.motors.armed_by_test,
                };
                let arming = (s.vehicle.session.epoch, s.vehicle.session.arm_events, facts);
                let mag_phase = s.calib.mag.phase;
                (s.link.clone(), vehicle, fresh, params, arming, mag_phase)
            });
        if !fresh {
            self.pieces = None;
            self.pieces_at = None;
        } else if let Some((params, board)) = params {
            let facts = PilotFacts {
                bench_passed: pilot.bench_valid,
                echo: pilot.echo.clone(),
            };
            let esc = self
                .esc
                .fact(board.as_deref().map_err(|e| *e), self.conn.simulating());
            self.pieces = Some(Arc::new(evaluate(&self.profile, &params, &facts, esc)));
            self.pieces_at = Some(self.now);
        }
        Snapshot {
            link,
            vehicle,
            pieces: self.pieces.clone(), // conta di riferimenti, non copia i dati
            now: self.wall,
            arm_epoch,
            arm_events,
            arm_facts,
            simulated: self.conn.simulating(),
            mag_phase,
        }
    }

    /// L'unico posto dove cambia la pagina a schermo (barra laterale o `goto`): prima
    /// che la nuova pagina disegni o mandi qualcosa, si mandano i comandi di
    /// `leave_page` (quelli della pagina lasciata, poi il ritiro della conferma
    /// "eliche tolte").
    fn go_to(&mut self, id: String) {
        if id == self.current {
            return;
        }
        for command in pages::leave_page(&mut self.pages, &self.current, &self.gcs) {
            (self.send)(&self.gcs, command);
        }
        self.current = id;
    }

    /// L'apertura della schermata di volo all'armamento (`ArmOpening`). Il cambio
    /// di pagina passa da `go_to`, come un clic: la pagina lasciata manda i suoi
    /// comandi di uscita e la conferma "eliche tolte" si ritira.
    fn follow_arming(&mut self, epoch: u64, arm_events: u32, facts: ArmFacts) {
        let mut next = self.current.clone();
        self.arming
            .update(epoch, arm_events, facts, &self.pages, &mut next);
        self.go_to(next);
    }

    fn title(&self) -> String {
        match self.pages.iter().find(|p| p.id() == self.current) {
            Some(page) => page.title().to_string(),
            None => self
                .nav
                .iter()
                .find(|e| e.id == self.current)
                .map(|e| e.title.clone())
                .unwrap_or_default(),
        }
    }

    /// Il titolo breve della pagina, a parole intere (DESIGN.md, Barra in alto).
    fn short_title(&self) -> Option<String> {
        self.nav
            .iter()
            .find(|e| e.id == self.current)
            .map(|e| e.short.clone())
    }

    fn rail(&mut self, ui: &mut Ui, t: &Tokens, snap: &Snapshot) {
        Panel::top("brand")
            .exact_size(BAR_HEIGHT)
            .frame(Frame::new().inner_margin(Margin::symmetric(16, 0)))
            .show(ui, |ui| {
                ui.horizontal_centered(|ui| {
                    brand_mark(ui, t);
                    ui.vertical(|ui| {
                        ui.spacing_mut().item_spacing.y = 0.0;
                        ui.label(
                            RichText::new("G-Controller")
                                .font(Face::Bold.font(17.0))
                                .color(t.tx),
                        );
                        ui.label(
                            RichText::new(&self.profile.board.name)
                                .font(Face::Medium.font(11.5))
                                .color(t.tx3),
                        );
                    });
                });
            });
        fitted_bottom(
            ui,
            "connection",
            Frame::new().inner_margin(Margin::symmetric(16, 10)),
            |ui| rail_foot(ui, t, &mut self.conn, &self.gcs, &snap.link),
        );
        // I tooltip delle voci stanno a destra del binario (`widgets::rail_tip`).
        let edge = ui.max_rect().right();
        CentralPanel::no_frame().show(ui, |ui| self.rail_list(ui, t, snap, edge));
    }

    /// Le voci del binario. Quando non ci stanno tutte scorrono a voci intere (con la
    /// rotella, una voce per passo, o con la barra): nessuna resta tagliata a metà, e
    /// quando la pagina cambia la sua voce si porta in vista.
    fn rail_list(&mut self, ui: &mut Ui, t: &Tokens, snap: &Snapshot, edge: f32) {
        let groups = [
            (Group::Board, "Scheda"),
            (Group::Configure, "Configura"),
            (Group::Program, "Programma"),
        ];
        let mut items: Vec<(Option<&str>, Option<usize>)> = Vec::new();
        for (group, name) in groups {
            items.push((Some(name), None));
            let entries = self
                .nav
                .iter()
                .enumerate()
                .filter(|(_, e)| e.group == group);
            items.extend(entries.map(|(i, _)| (None, Some(i))));
        }
        let heights: Vec<f32> = items
            .iter()
            .enumerate()
            .map(|(i, item)| match item {
                (Some(_), _) if i == 0 => RAIL_TOP + RAIL_HEAD,
                (Some(_), _) => RAIL_HEAD,
                _ => widgets::NAV_ROW,
            })
            .collect();
        let room = ui.available_height();
        let selected = items
            .iter()
            .position(|(_, entry)| entry.is_some_and(|i| self.nav[i].id == self.current));
        self.rail.follow(&heights, room, &self.current, selected);
        if ui.rect_contains_pointer(ui.max_rect()) {
            let delta = ui.input(|i| i.smooth_scroll_delta.y);
            self.rail.wheel(delta, widgets::NAV_ROW);
        } else {
            self.rail.rest();
        }
        let shown = rail::window(&heights, room, self.rail.first);
        self.rail.first = shown.first;
        let offset = rail::top(&heights, shown.first);
        let mut chosen = None;
        let out = ScrollArea::vertical()
            .id_salt("rail-list")
            .auto_shrink([false, true])
            .max_height(shown.height)
            .vertical_scroll_offset(offset)
            .scroll_source(ScrollSource {
                mouse_wheel: false,
                ..ScrollSource::default()
            })
            .show_settled(ui, |ui| {
                ui.spacing_mut().item_spacing = egui::Vec2::ZERO;
                for ((title, entry), height) in items.iter().zip(&heights) {
                    if let Some(title) = title {
                        rail_title(ui, t, title, *height);
                    }
                    if let Some(i) = entry {
                        let entry = &self.nav[*i];
                        if self.nav_row(ui, t, snap, entry, edge) {
                            chosen = Some(entry.id.clone());
                        }
                    }
                }
            });
        // La barra trascinata: si riparte dalla voce intera più vicina.
        if (out.state.clamped_offset().y - offset).abs() > 0.5 {
            self.rail.first = rail::nearest(&heights, out.state.clamped_offset().y);
        }
        if let Some(id) = chosen {
            self.go_to(id);
        }
    }

    /// Una voce della barra laterale; `true` se è stata scelta. Il suo tooltip, se ce
    /// l'ha, sta a destra del bordo `edge` del binario.
    fn nav_row(
        &self,
        ui: &mut Ui,
        t: &Tokens,
        snap: &Snapshot,
        entry: &NavEntry,
        edge: f32,
    ) -> bool {
        let report = snap
            .pieces
            .as_ref()
            .and_then(|pieces| pieces.iter().find(|p| p.id == entry.id));
        let mut tip = Vec::new();
        let status = entry.number.map(|_| match report {
            Some(r) => {
                let look = widgets::status_look(t, r.status);
                tip.push(format!("{}: {}", look.word, r.detail));
                (look.icon, look.color)
            }
            None => {
                tip.push("Si legge con la scheda collegata e i parametri scaricati".to_string());
                (Icon::Dash, t.off)
            }
        });
        let item = NavItem {
            title: &entry.rail_title,
            icon: entry.icon,
            number: entry.number,
            status,
            selected: self.current == entry.id,
        };
        // Dieci punti di margine a sinistra, undici a destra (con il filetto del binario).
        let width = ui.available_width() - 21.0;
        let row = ui.horizontal(|ui| {
            ui.add_space(10.0);
            ui.scope(|ui| {
                ui.set_width(width);
                widgets::nav_item(ui, t, &item)
            })
            .inner
        });
        let response = row.inner;
        if !tip.is_empty() {
            widgets::rail_tip(&response, edge, tip.join("\n"));
        }
        response.clicked()
    }

    /// Il binario stretto, con la schermata di volo aperta (`narrow_rail`).
    fn narrow_rail(&mut self, ui: &mut Ui, t: &Tokens, snap: &Snapshot) {
        let entries = narrow_entries(&self.nav);
        let chosen = narrow_rail(
            ui,
            t,
            &entries,
            &self.current,
            &mut self.conn,
            &self.gcs,
            &snap.link,
        );
        if let Some(id) = chosen {
            self.go_to(id);
        }
    }

    fn top_bar(&mut self, ui: &mut Ui, t: &Tokens, snap: &Snapshot) {
        let full = self.title();
        let short = self.short_title().unwrap_or_else(|| full.clone());
        let title = Title {
            full: &full,
            short: &short,
        };
        let context = shell::context(&self.profile, snap);
        let theme = shell::top_bar(ui, t, title, &context, snap.vehicle.as_ref(), self.theme);
        if theme != self.theme {
            self.theme = theme;
            theme::apply(ui.ctx(), theme);
            // Il binario è già disegnato nel tema vecchio e la pagina lo sarebbe: questo
            // giro misto non si mostra, egui lo rifà subito tutto nel tema nuovo.
            ui.ctx().request_discard("cambio del tema");
            if !ui.ctx().will_discard() {
                ui.ctx().request_repaint();
            }
        }
    }

    fn footer(&self, ui: &mut Ui, t: &Tokens, snap: &Snapshot) {
        shell::footer(ui, t, snap, &clock(self.wall));
    }
}

/// Il titolo di un gruppo del binario, in fondo al suo spazio alto `height`.
fn rail_title(ui: &mut Ui, t: &Tokens, title: &str, height: f32) {
    let (rect, _) =
        ui.allocate_exact_size(egui::vec2(ui.available_width(), height), Sense::hover());
    let galley = WidgetText::from(widgets::caps_label(t, title)).into_galley(
        ui,
        Some(TextWrapMode::Extend),
        f32::INFINITY,
        TextStyle::Body,
    );
    let at = pos2(rect.left() + 18.0, rect.bottom() - 6.0 - galley.size().y);
    ui.painter().galley(at, galley, t.tx3);
}

impl GcApp {
    /// Lo stato del pilota di questo giro (nelle prove, quello che vogliono).
    fn pilot_status(&self) -> PilotStatus {
        #[cfg(test)]
        if let Some(s) = &self.status_override {
            return s.clone();
        }
        self.joypad.pilot.status()
    }
}

impl eframe::App for GcApp {
    /// Il lavoro di ogni giro delle pagine (`Page::poll`). eframe 0.37 chiama `logic` prima
    /// di ogni `ui` e, con la finestra ridotta a icona, da solo (`update_logic_only` di
    /// `native/glow_integration.rs` e `wgpu_integration.rs`): una prova al banco segue la
    /// cronologia anche allora (n5-2 della ri-revisione 5 del task 25). A finestra nascosta
    /// eframe gira solo se qualcuno lo chiede, e al più ogni 100 ms: il guscio lo chiede
    /// ogni `REFRESH` solo se una pagina ha lavoro (`Page::busy_while_hidden`), e senza
    /// disegno. Anche la guardia della chiusura con il flusso attivo e la scheda armata
    /// (`close`) sta qui: a icona eframe chiude se `logic` non annulla la richiesta.
    fn logic(&mut self, ctx: &egui::Context, window: &mut eframe::Frame) {
        self.read_clock();
        let pilot = self.pilot_status();
        self.pad_idle.follow(&pilot, self.now);
        let gcs = &self.gcs;
        self.simlog
            .observe(self.conn.simulator(), &self.joypad.pilot, &pilot, || {
                gcs.read(|s| s.link.board_changes)
            });
        // Prima di ogni disegno e anche a icona: la richiesta di chiusura con il flusso
        // attivo e la scheda armata si annulla e apre la domanda (`close`, n6-2).
        self.close.follow(ctx, &pilot);
        // Col simulatore interno il joypad scelto si attiva per il volo da solo, una volta,
        // con lo stesso intento e gli stessi blocchi del pulsante (`sim_flight`).
        let selected = self.joypad.pilot.slot().selected();
        if let Some(intent) =
            self.sim_flight
                .decide(self.conn.simulating(), selected.as_deref(), &pilot)
        {
            self.joypad.pilot.send(intent);
        }
        let cx = PollCx {
            gcs: &self.gcs,
            meta: self.meta,
            sim: self.conn.simulator(),
            esc: &self.esc,
            window,
            pilot: &self.joypad.pilot,
            pilot_status: &pilot,
            now: self.now,
            wall: self.wall,
        };
        let mut busy = false;
        for page in self.pages.iter_mut() {
            page.poll(&cx);
            busy |= page.busy_while_hidden();
        }
        if busy {
            ctx.request_repaint_after(REFRESH);
        }
    }

    fn ui(&mut self, ui: &mut Ui, window: &mut eframe::Frame) {
        ui.ctx().request_repaint_after(REFRESH);
        let t = theme::tokens(self.theme);
        self.limit_window(ui.ctx());
        let pilot = self.pilot_status();
        self.pick_pad(&pilot.pads);
        let snap = self.snapshot(&pilot);
        self.board.update(snap.link.board_changes);
        // Prima della larghezza del binario: aperta all'armamento, la schermata di
        // volo stringe il binario da questo giro, come dopo un clic.
        self.follow_arming(snap.arm_epoch, snap.arm_events, snap.arm_facts);
        // Il conto dell'attesa del drone (l'avviso del firewall dopo 5 s) va avanti
        // anche con il binario stretto, quando il riquadro non si disegna. Il tempo è
        // quello del giro (di egui), non l'orologio letto adesso: lo stesso ingresso
        // dà lo stesso disegno.
        let frame_time = ui.input(|i| i.time);
        self.conn.track(&snap.link.state, frame_time);
        let target = rail_width(&self.current);
        let width = ui.ctx().animate_value_with_time(
            egui::Id::NULL.with("larghezza-del-binario"),
            target,
            RAIL_ANIMATION,
        );
        let settled = rail_settled(target, width);
        rail_panel(width)
            .frame(Frame::new().fill(t.rail))
            .show(ui, |ui| {
                if wide_content(target, width) {
                    self.rail(ui, &t, &snap);
                } else {
                    self.narrow_rail(ui, &t, &snap);
                }
            });
        self.top_bar(ui, &t, &snap);
        // Il piè di pagina prima della zona degli avvisi: l'elenco aperto arriva al più
        // fino a lui.
        self.footer(ui, &t, &snap);
        let page = self.pages.iter().find(|p| p.id() == self.current);
        let margin = page_margin(page.map(|p| p.as_ref()));
        let notice_goto = self.band(ui, &t, &snap, &pilot, margin);
        let frame = Frame::new().fill(t.bg).inner_margin(margin);
        let goto = CentralPanel::default().frame(frame).show(ui, |ui| {
            let Self {
                gcs,
                profile,
                meta,
                pages,
                current,
                conn,
                map_key,
                joypad,
                esc,
                pad_memory,
                pad_note,
                now,
                wall,
                ..
            } = self;
            let mut cx = PageCx {
                gcs,
                profile,
                tokens: &t,
                meta,
                pieces: snap.pieces.as_ref().map(|p| p.as_slice()),
                sim: conn.simulator(),
                board_video: crate::video::board_of(&snap.link),
                window,
                goto: None,
                map_key,
                esc,
                rail_settled: settled,
                pilot: &joypad.pilot,
                pilot_status: &pilot,
                vehicle: snap.vehicle.as_ref(),
                fake_pad: joypad.fake.as_ref(),
                handoff: None,
                now: *now,
                wall: *wall,
            };
            // Ogni voce del binario ha la sua pagina (`every_entry_has_its_page`).
            if let Some(page) = pages.iter_mut().find(|p| p.id() == current.as_str()) {
                page.ui(ui, &mut cx);
            }
            // Quello che la pagina passa alle altre, dopo il suo disegno. La scelta del
            // joypad nel menu si ricorda, e la nota del ricordo torna alle pagine.
            if let Some(h) = cx.handoff.take() {
                if let Handoff::PadChosen(guid) = &h {
                    pad_memory.chosen(guid);
                }
                for page in pages.iter_mut() {
                    page.accept(&h);
                }
            }
            let note = Handoff::PadNote(pad_memory.note());
            if *pad_note != Some(note.clone()) {
                for page in pages.iter_mut() {
                    page.accept(&note);
                }
                *pad_note = Some(note);
            }
            cx.goto.take().or(notice_goto)
        });
        // La pagina chiede un'altra voce: la nuova si disegna dal giro dopo.
        if let Some(id) = goto.inner {
            self.go_to(id);
        }
        // La domanda della chiusura, sopra la pagina e sotto la fascia.
        if self.close.open {
            let facts = self.gcs.read(|s| {
                if s.link.state == LinkState::Connected {
                    close::BoardFailsafe::read(&s.params)
                } else {
                    close::BoardFailsafe::default()
                }
            });
            self.close.show(ui.ctx(), &t, &facts);
        }
        // Un solo tooltip per giro, per tutti gli elementi (`widgets::tip`).
        widgets::show_tips(ui.ctx());
    }

    fn save(&mut self, storage: &mut dyn eframe::Storage) {
        storage.set_string(KEY_THEME, self.theme.as_str().to_string());
        self.conn.save(storage);
    }

    fn clear_color(&self, _visuals: &egui::Visuals) -> [f32; 4] {
        theme::tokens(self.theme).bg.to_normalized_gamma_f32()
    }

    /// All'uscita il simulatore si ferma da sé: la scheda finta scrive sul file i parametri
    /// ancora in attesa (fino a 300 ms di cambiamenti) prima che il programma finisca.
    fn on_exit(&mut self) {
        self.conn.stop_simulator();
    }
}

mod close;
pub(crate) mod pad_memory;
mod sim_flight;

#[cfg(test)]
mod frames;

#[cfg(test)]
mod hover;

#[cfg(test)]
mod joypad_flows;

#[cfg(test)]
mod tests {
    use std::cell::RefCell;
    use std::path::Path;

    use eframe::egui::{
        epaint::ClippedShape, Event, Modifiers, PointerButton, Pos2, RawInput, Rect, Shape,
    };

    use super::*;

    /// La scheda armata, non dalla prova motori.
    const ARMED: ArmFacts = ArmFacts {
        connected: true,
        armed: true,
        by_test: false,
    };
    /// La scheda armata dalla prova motori (lo dice il worker).
    const BY_TEST: ArmFacts = ArmFacts {
        connected: true,
        armed: true,
        by_test: true,
    };
    const DISARMED: ArmFacts = ArmFacts {
        connected: true,
        armed: false,
        by_test: false,
    };
    /// Il collegamento non `Connected` (perso o in ripresa): la scheda non è nota.
    const UNLINKED: ArmFacts = ArmFacts {
        connected: false,
        armed: false,
        by_test: false,
    };

    /// Quello che succede in un giro, nell'ordine: un comando mandato dal guscio o
    /// una pagina che si disegna.
    #[derive(Debug, Clone, PartialEq)]
    enum Seen {
        Sent(Command),
        Drew(&'static str),
    }

    thread_local! {
        static LOG: RefCell<Vec<Seen>> = const { RefCell::new(Vec::new()) };
    }

    fn log(seen: Seen) {
        LOG.with(|l| l.borrow_mut().push(seen));
    }

    fn take_log() -> Vec<Seen> {
        LOG.with(|l| std::mem::take(&mut *l.borrow_mut()))
    }

    /// Il comando di prova che le pagine mandano uscendo.
    const MARKER: Command = Command::RequestParams;
    const RETRACT: Command = Command::Calib(CalRequest::PropsRemoved(false));

    /// Una pagina di prova che annota quando si disegna; con `goto` chiede un'altra
    /// voce al primo disegno, e uscendo chiede `MARKER`.
    struct Logged {
        id: &'static str,
        goto: Option<&'static str>,
    }

    impl Page for Logged {
        fn id(&self) -> &'static str {
            self.id
        }
        fn title(&self) -> &'static str {
            self.id
        }
        fn ui(&mut self, _ui: &mut Ui, cx: &mut PageCx) {
            log(Seen::Drew(self.id));
            if let Some(to) = self.goto.take() {
                cx.goto = Some(to.to_string());
            }
        }
        fn on_leave(&mut self, _gcs: &Gcs) -> Vec<Command> {
            vec![MARKER]
        }
    }

    /// Il guscio vero con due pagine di prova (accelerometri e bussola), sulla prima.
    fn shell(ctx: &egui::Context, goto: Option<&'static str>) -> GcApp {
        let cc = eframe::CreationContext::_new_kittest(ctx.clone());
        let mut app = GcApp::new(&cc, Options::default());
        app.pages = vec![
            Box::new(Logged { id: "accel", goto }),
            Box::new(Logged {
                id: "bussola",
                goto: None,
            }),
        ];
        app.current = "accel".to_string();
        app.send = |gcs, command| {
            log(Seen::Sent(command.clone()));
            gcs.send(command);
        };
        app
    }

    fn frame(ctx: &egui::Context, app: &mut GcApp, events: Vec<Event>) -> Vec<ClippedShape> {
        let input = RawInput {
            screen_rect: Some(Rect::from_min_size(Pos2::ZERO, egui::vec2(1360.0, 860.0))),
            events,
            ..Default::default()
        };
        let mut window = eframe::Frame::_new_kittest();
        let mut output = ctx.run_ui(input, |ui| eframe::App::ui(app, ui, &mut window));
        output.textures_delta.clear();
        output.shapes
    }

    /// Dove è disegnato il testo `text`.
    fn text_at(shapes: &[ClippedShape], text: &str) -> Option<Pos2> {
        fn find(shape: &Shape, text: &str) -> Option<Pos2> {
            match shape {
                Shape::Vec(shapes) => shapes.iter().find_map(|s| find(s, text)),
                Shape::Text(t) if t.galley.text() == text => {
                    Some(t.visual_bounding_rect().center())
                }
                _ => None,
            }
        }
        shapes.iter().find_map(|s| find(&s.shape, text))
    }

    /// Dopo il cambio di pagina, prima di ogni disegno della nuova: il comando della
    /// pagina lasciata, poi il ritiro delle eliche.
    fn assert_leave_comes_first(seen: &[Seen]) {
        let first = seen
            .iter()
            .position(|s| *s != Seen::Drew("accel"))
            .expect("la pagina non è cambiata");
        assert_eq!(
            seen[first..first + 3],
            [
                Seen::Sent(MARKER),
                Seen::Sent(RETRACT),
                Seen::Drew("bussola")
            ],
            "{seen:?}"
        );
        assert!(!seen[first + 3..].contains(&Seen::Drew("accel")));
    }

    #[test]
    fn a_rail_click_retracts_before_the_new_page_draws() {
        let ctx = egui::Context::default();
        let mut app = shell(&ctx, None);
        let mut shapes = Vec::new();
        for _ in 0..3 {
            shapes = frame(&ctx, &mut app, Vec::new());
        }
        let at = text_at(&shapes, "Bussola").expect("voce Bussola nel binario");
        take_log();
        let button = |pressed| Event::PointerButton {
            pos: at,
            button: PointerButton::Primary,
            pressed,
            modifiers: Modifiers::NONE,
        };
        for events in [
            vec![Event::PointerMoved(at)],
            vec![button(true)],
            vec![button(false)],
            Vec::new(),
        ] {
            frame(&ctx, &mut app, events);
        }
        assert_eq!(app.current, "bussola");
        assert_leave_comes_first(&take_log());
    }

    #[test]
    fn opening_the_flight_page_at_arming_sends_the_leave_commands() {
        // L'apertura all'armamento cambia pagina come un clic: prima i comandi di
        // uscita della pagina lasciata, poi il ritiro della conferma.
        let ctx = egui::Context::default();
        let mut app = shell(&ctx, None);
        frame(&ctx, &mut app, Vec::new());
        take_log();
        app.follow_arming(1, 1, ARMED);
        assert_eq!(app.current, FLIGHT_PAGE);
        assert_eq!(take_log(), [Seen::Sent(MARKER), Seen::Sent(RETRACT)]);
        // Lo stesso armamento non riapre e non rimanda niente.
        app.follow_arming(1, 1, ARMED);
        assert!(take_log().is_empty());
    }

    #[test]
    fn a_goto_retracts_before_the_new_page_draws() {
        let ctx = egui::Context::default();
        let mut app = shell(&ctx, Some("bussola"));
        for _ in 0..3 {
            frame(&ctx, &mut app, Vec::new());
        }
        assert_eq!(app.current, "bussola");
        assert_leave_comes_first(&take_log());
    }

    #[test]
    fn the_checks_run_on_a_finished_download_with_a_known_total() {
        assert!(checks_apply(&Download::Complete));
        assert!(checks_apply(&Download::Incomplete {
            received: 990,
            total: 1000
        }));
        // La scheda non ha mandato niente: il totale non si sa, nessun giudizio.
        assert!(!checks_apply(&Download::Incomplete {
            received: 0,
            total: 0
        }));
        assert!(!checks_apply(&Download::Running {
            received: 10,
            total: 1000
        }));
        assert!(!checks_apply(&Download::Stale));
        assert!(!checks_apply(&Download::Idle));
    }

    #[test]
    fn the_footer_gets_only_a_current_text() {
        use gc_core::vehicle::{GapKind, LinkGap};
        let origin = Instant::now();
        let wall = SystemTime::UNIX_EPOCH + Duration::from_secs(36_000);
        let text = |name: &str, s: u64| StatusText {
            at: wall + Duration::from_secs(s),
            first_at: wall + Duration::from_secs(s),
            count: 1,
            severity: 4,
            text: name.to_string(),
            arrived: origin + Duration::from_secs(s),
            board_ms: None,
        };
        let gap = |kind, confirmed| LinkGap {
            lost_at: wall + Duration::from_secs(2),
            lost_seen: origin + Duration::from_secs(2),
            back_at: wall + Duration::from_secs(10),
            back_seen: origin + Duration::from_secs(10),
            kind,
            confirmed,
        };
        let mut v = Vehicle::default();
        let none = std::collections::HashMap::<String, f32>::new();
        // Senza testi: niente, e non "solo di prima".
        let view = vehicle_view(&v, &none);
        assert!(view.last_text.is_none() && !view.only_before);
        // Un testo, nessuna interruzione: è quello.
        v.texts.push_back(text("prima", 1));
        let view = vehicle_view(&v, &none);
        assert_eq!(view.last_text.map(|t| t.text).as_deref(), Some("prima"));
        assert!(!view.only_before);
        // Dopo Lost: non attuale, solo di prima.
        v.gaps.push_back(gap(GapKind::Long, false));
        let view = vehicle_view(&v, &none);
        assert!(view.last_text.is_none() && view.only_before);
        // Dopo una ripresa corta riconfermata: di nuovo attuale.
        v.gaps[0] = gap(GapKind::Short, true);
        let view = vehicle_view(&v, &none);
        assert_eq!(view.last_text.map(|t| t.text).as_deref(), Some("prima"));
        // Un testo dopo il ritorno: è quello.
        v.gaps[0] = gap(GapKind::Long, false);
        v.texts.push_back(text("dopo", 11));
        let view = vehicle_view(&v, &none);
        assert_eq!(view.last_text.map(|t| t.text).as_deref(), Some("dopo"));
        assert!(!view.only_before);
    }

    #[test]
    fn the_board_notice_opens_when_the_count_grows_and_closes_on_a_new_link() {
        let mut watch = BoardWatch::default();
        watch.update(0);
        assert!(!watch.open);
        watch.update(1);
        assert!(watch.open);
        // Chiuso dall'utente: resta chiuso finché il conteggio non cresce ancora.
        watch.open = false;
        watch.update(1);
        assert!(!watch.open);
        watch.update(2);
        assert!(watch.open);
        // Un nuovo collegamento riparte da zero: l'avviso vecchio non vale più.
        watch.update(0);
        assert!(!watch.open);
    }

    #[test]
    fn the_board_notice_names_the_new_board_and_says_when_the_uid_is_unknown() {
        let board = |uid| {
            Some(BoardIdentity {
                system: 1,
                component: 1,
                uid,
            })
        };
        let unknown = board_notice(board(BoardUid::Unknown));
        assert!(unknown.contains("SYSID 1"), "{unknown}");
        assert!(unknown.contains("UID non ancora letto"), "{unknown}");
        let known = board_notice(board(BoardUid::Known {
            uid: 0x0123_4567_89AB_CDEF,
            uid2: [0; 18],
        }));
        assert!(known.contains("UID 0123456789ABCDEF"), "{known}");
        assert!(!known.contains("non ancora"), "{known}");
        let mut uid2 = [0; 18];
        uid2[0] = 0xAB;
        let second = board_notice(board(BoardUid::Known { uid: 0, uid2 }));
        assert!(second.contains("UID AB00"), "{second}");
        let none = board_notice(board(BoardUid::NotReported));
        assert_eq!(
            none,
            format!("La scheda collegata è cambiata: ora SYSID 1, componente 1. {NO_UID}")
        );
    }

    /// Le parti del joypad (`joypad_parts`, le stesse per il `Joypad::start` vero e per
    /// quello delle prove): il joypad finto solo con `--sim` senza `--sdl`, e allora il
    /// runtime lo sa; con `--sim` il disco non cambia mai.
    #[test]
    fn the_pad_source_and_the_store_follow_the_options() {
        use gc_core::pilot::config::PadConfig;
        let o = |sim, sdl| Options { sim, sdl };
        let profile = Profile::embedded();
        for (sim, sdl, fake) in [
            (false, false, false),
            (true, false, true),
            (true, true, false),
            (false, true, false),
        ] {
            let parts = joypad_parts(o(sim, sdl), &profile, None);
            let want = if fake {
                PadSource::Fake
            } else {
                PadSource::Sdl
            };
            assert_eq!(parts.source, want, "--sim {sim} --sdl {sdl}");
            assert_eq!(parts.options.fake_pad, fake, "--sim {sim} --sdl {sdl}");
            assert_eq!(parts.options.sim, sim);
        }
        let dir = std::env::temp_dir().join(format!("gc-app-pad-store-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).expect("cartella di prova");
        let guid = "030000005e0400000b0b000000000000";
        let file = dir.join(format!("{guid}.toml"));
        let config = PadConfig::defaults(guid, "Joypad di prova");
        // Con --sim (anche con --sdl) il disco non cambia mai.
        for sdl in [false, true] {
            let mut store = joypad_parts(o(true, sdl), &profile, Some(dir.clone())).store;
            store.save(&config).expect("salvato in memoria");
            assert!(!file.exists(), "--sim --sdl {sdl}");
        }
        let mut store = joypad_parts(o(false, false), &profile, Some(dir.clone())).store;
        store.save(&config).expect("salvato");
        assert!(file.exists());
        let _ = std::fs::remove_dir_all(&dir);
        // Senza la cartella dell'utente, in memoria.
        let mut store = joypad_parts(o(false, false), &profile, None).store;
        store.save(&config).expect("salvato in memoria");
    }

    #[test]
    fn the_runtime_gets_the_profile_aux_functions_once() {
        let mut profile = Profile::embedded();
        assert_eq!(
            joypad_parts(Options::default(), &profile, None).options,
            RuntimeOptions {
                sim: false,
                aux: Vec::new(),
                fake_pad: false,
            }
        );
        let spec = |function, position| gc_core::profile::AuxSpec {
            function,
            label: "Prova".into(),
            position,
        };
        use gc_core::pilot::AuxPosition;
        profile.aux = vec![
            spec(9, AuxPosition::High),
            spec(9, AuxPosition::Low),
            spec(41, AuxPosition::High),
        ];
        let sim = Options {
            sim: true,
            sdl: false,
        };
        assert_eq!(
            joypad_parts(sim, &profile, None).options,
            RuntimeOptions {
                sim: true,
                aux: vec![9, 41],
                fake_pad: true,
            }
        );
    }

    /// Un veicolo finto con il suo registro in una cartella di prova.
    fn logged_simulator(
        dir: &crate::tiles::fake::TempDir,
    ) -> (gc_core::sim::FakeVehicle, std::net::UdpSocket) {
        let socket = std::net::UdpSocket::bind("127.0.0.1:0").expect("socket");
        let vehicle = gc_core::sim::FakeVehicle::try_simulator(
            socket.local_addr().expect("indirizzo"),
            gc_core::sim::SimMemory::File(dir.path().join("scheda.parm")),
        )
        .expect("simulatore");
        (vehicle, socket)
    }

    /// «Land, disarmo, il joypad non è più attivato»: il registro di debug dice la
    /// riga dell'intento, il cambio di attivazione e di supervisore, e il perché
    /// (gli avvisi, i blocchi e la salute di quel momento).
    #[test]
    fn the_debug_log_says_why_the_joypad_is_no_longer_active() {
        use crate::tiles::fake::TempDir;
        use gc_core::pilot::{Activation, PadHealth};
        use std::collections::VecDeque;
        let dir = TempDir::new("registro-joypad");
        let (vehicle, _keep) = logged_simulator(&dir);
        let ctx = egui::Context::default();
        let app = shell(&ctx, None);
        let base = app.joypad.pilot.status();
        let mut watch = crate::simlog::SimWatch::default();
        let on = PilotStatus {
            activation: Some(Activation::Flight),
            health: PadHealth::Alive,
            ..base.clone()
        };
        watch.observe(Some(&vehicle), &app.joypad.pilot, &on, || 0);
        app.joypad.pilot.send(gc_core::pilot::Intent::SetMode(
            gc_core::pilot::FlightMode::Land,
        ));
        let off = PilotStatus {
            activation: None,
            health: PadHealth::Silent,
            flight_blockers: vec!["Parametri di sicurezza".to_string()],
            notices: VecDeque::from([(
                Instant::now(),
                "Configurazione del joypad cambiata: attiva di nuovo il joypad".to_string(),
            )]),
            ..base
        };
        watch.observe(Some(&vehicle), &app.joypad.pilot, &off, || 0);
        vehicle.stop();
        let text = std::fs::read_to_string(dir.path().join("debug.log")).expect("registro");
        let lines: Vec<&str> = text.lines().collect();
        let at = |want: &str| {
            lines
                .iter()
                .position(|l| l.contains(want))
                .unwrap_or_else(|| panic!("manca «{want}»: {text}"))
        };
        assert!(at("attivazione del joypad: Some(Flight)") < at("intento mandato dallo schermo"));
        assert!(
            at("intento mandato dallo schermo") < at("avviso: Configurazione del joypad cambiata")
        );
        assert!(at("avviso: Configurazione") < at("joypad non più attivato"));
        assert!(at("joypad non più attivato") < at("attivazione del joypad: None"));
        assert!(at("joypad (salute): Silent") > at("joypad (salute): Alive"));
        // Il contenuto della riga che dice il perché: avvisi, blocchi e salute.
        let why = lines[at("joypad non più attivato")];
        for want in [
            "Configurazione del joypad cambiata: attiva di nuovo il joypad",
            "mappa cambiata false",
            "blocchi del volo [\"Parametri di sicurezza\"]",
            "salute del joypad Silent",
        ] {
            assert!(why.contains(want), "manca «{want}»: {why}");
        }
    }

    /// Due collegamenti di fila: il registro riparte da vuoto, con l'intestazione dell'app
    /// e lo stato iniziale, senza una riga di quello di prima; il pilota scrive nel nuovo.
    #[test]
    fn a_second_simulator_gets_a_fresh_log_with_its_header() {
        use crate::tiles::fake::TempDir;
        let dir = TempDir::new("registro-due");
        let log = dir.path().join("debug.log");
        let ctx = egui::Context::default();
        let app = shell(&ctx, None);
        let status = app.joypad.pilot.status();
        let mut watch = crate::simlog::SimWatch::default();
        let (first, _keep) = logged_simulator(&dir);
        watch.observe(Some(&first), &app.joypad.pilot, &status, || 0);
        app.joypad.pilot.send(gc_core::pilot::Intent::DryRun(true));
        first.stop();
        let before = std::fs::read_to_string(&log).expect("primo registro");
        assert!(before.contains("intento mandato dallo schermo: DryRun(true)"));
        let (second, _keep2) = logged_simulator(&dir);
        watch.observe(Some(&second), &app.joypad.pilot, &status, || 0);
        app.joypad.pilot.send(gc_core::pilot::Intent::DryRun(false));
        // Lo stato iniziale lo scrive il ciclo del finto al suo primo giro.
        let end = Instant::now() + std::time::Duration::from_secs(10);
        while !std::fs::read_to_string(&log).is_ok_and(|t| t.contains("stato iniziale")) {
            assert!(Instant::now() < end, "manca lo stato iniziale");
            std::thread::sleep(std::time::Duration::from_millis(5));
        }
        second.stop();
        let text = std::fs::read_to_string(&log).expect("secondo registro");
        assert!(!text.contains("DryRun(true)"), "{text}");
        assert!(
            text.contains("intento mandato dallo schermo: DryRun(false)"),
            "{text}"
        );
        let head: Vec<&str> = text.lines().take(2).collect();
        assert!(head[0].contains("simulatore avviato"), "{text}");
        for want in [
            "app G-Controller",
            "stato iniziale",
            "attivazione del joypad",
        ] {
            assert!(text.contains(want), "manca «{want}»: {text}");
        }
    }

    /// Senza un joypad scelto si sceglie il primo dell'elenco, una volta: poi la scelta
    /// (anche «nessuno») è dell'utente.
    #[test]
    fn the_first_pad_is_picked_once() {
        let pad = |guid: &str| PadInfo {
            guid: guid.into(),
            name: "Joypad".into(),
            style: gc_core::pilot::PadStyle::Xbox,
            bus: gc_core::pilot::PadBus::Wired,
            sensors: false,
            sdl_mapping: String::new(),
        };
        let pads = [pad("a"), pad("b")];
        assert_eq!(first_pick(None, &pads), Some("a".to_string()));
        assert_eq!(first_pick(Some("b"), &pads), None);
        assert_eq!(first_pick(None, &[]), None);
        let ctx = egui::Context::default();
        let mut app = shell(&ctx, None);
        frame(&ctx, &mut app, Vec::new());
        assert_eq!(app.joypad.pilot.slot().selected(), None);
        app.status_override = Some(PilotStatus {
            pads: pads.to_vec(),
            ..app.joypad.pilot.status()
        });
        frame(&ctx, &mut app, Vec::new());
        assert_eq!(app.joypad.pilot.slot().selected().as_deref(), Some("a"));
        app.joypad.pilot.select_pad(None);
        frame(&ctx, &mut app, Vec::new());
        assert_eq!(app.joypad.pilot.slot().selected(), None);
    }

    /// Lavoro 2 del giro del 08/12: il joypad scelto dall'utente si ricorda (nella cartella
    /// temporanea della prova) e al prossimo avvio si sceglie lui se è collegato,
    /// altrimenti il primo; ricordarlo non manda nessun intento (non attiva).
    #[test]
    fn the_chosen_pad_is_picked_again_at_the_next_start() {
        use crate::tiles::fake::TempDir;
        let pad = |guid: &str| PadInfo {
            guid: guid.into(),
            name: "Joypad".into(),
            style: gc_core::pilot::PadStyle::Xbox,
            bus: gc_core::pilot::PadBus::Wired,
            sensors: false,
            sdl_mapping: String::new(),
        };
        let dir = TempDir::new("joypad-ricordato-app");
        let start = |pads: &[PadInfo]| {
            let ctx = egui::Context::default();
            let mut app = shell(&ctx, None);
            app.pad_memory = pad_memory::PadMemory::open(Some(dir.path().to_path_buf()), true);
            app.status_override = Some(PilotStatus {
                pads: pads.to_vec(),
                ..app.joypad.pilot.status()
            });
            frame(&ctx, &mut app, Vec::new());
            (ctx, app)
        };
        let (ctx, mut app) = start(&[pad("a"), pad("b")]);
        assert_eq!(app.joypad.pilot.slot().selected().as_deref(), Some("a"));
        // La scelta del menu (la scheda Volo la passa come `Handoff::PadChosen`).
        app.joypad.pilot.select_pad(Some("b".into()));
        app.pad_memory.chosen("b");
        frame(&ctx, &mut app, Vec::new());
        drop(app);
        let (ctx, mut app) = start(&[pad("a"), pad("b")]);
        assert_eq!(app.joypad.pilot.slot().selected().as_deref(), Some("b"));
        // Ricordarlo non attiva: né dalla fascia né dal pilota (m2-7), per qualche giro.
        for _ in 0..10 {
            frame(&ctx, &mut app, Vec::new());
        }
        assert!(app.band_sent.borrow().is_empty(), "nessun intento");
        assert_eq!(app.joypad.pilot.status().activation, None, "non attivato");
        drop(app);
        let (_, app) = start(&[pad("a")]);
        assert_eq!(
            app.joypad.pilot.slot().selected().as_deref(),
            Some("a"),
            "il ricordato non è collegato: il primo"
        );
    }

    /// Con `--sim` c'è il joypad finto, che le pagine ricevono; con `--sdl` o senza
    /// `--sim` no.
    #[test]
    fn the_fake_pad_comes_only_with_sim() {
        let gcs = Gcs::start(Box::new(|| {}));
        let profile = Profile::embedded();
        let fake = |sim, sdl| {
            Joypad::start(&gcs, Options { sim, sdl }, &profile)
                .fake
                .is_some()
        };
        assert!(!fake(false, false));
        assert!(fake(true, false));
        assert!(!fake(true, true));
    }

    #[test]
    fn the_window_never_outgrows_the_largest_surface() {
        for max in [8192u32, 16384] {
            for ppp in [1.0f32, 1.25, 1.5, 1.75, 2.0, 2.25, 2.5, 3.0] {
                let side = max_inner_side(max, ppp);
                // In pixel fisici, arrotondati per eccesso, si resta sotto il limite...
                assert!((side * ppp).ceil() < max as f32, "{max} {ppp}: {side}");
                // ...ma non molto sotto: il margine è di 16 punti (più l'arrotondamento).
                let floor = max as f32 - (TEXTURE_MARGIN + 1.0) * ppp;
                assert!(side * ppp >= floor, "{max} {ppp}: {side}");
            }
        }
        // Cambia con la scala: al 200 % la metà dei punti.
        assert_eq!(max_inner_side(8192, 1.0), 8176.0);
        assert_eq!(max_inner_side(8192, 2.0), 4080.0);
        // Mai sotto la finestra minima.
        assert_eq!(max_inner_side(8192, 16.0), 1000.0);
    }

    /// La versione in fondo al binario si legge, intera, sotto il collegamento: alle
    /// due finestre, nei due temi, a ogni scala, scollegato e con un errore di
    /// collegamento (l'avviso che va a capo fa il riquadro più alto).
    #[test]
    fn the_version_is_readable_at_the_foot_of_the_rail() {
        use crate::testkit::{self, SIZES};
        let gcs = Gcs::start(Box::new(|| {}));
        for kind in [ThemeKind::Dark, ThemeKind::Light] {
            let t = theme::tokens(kind);
            for ppp in crate::testkit::SCALES {
                let ctx = testkit::context(kind, ppp);
                for size in SIZES {
                    let failed = LinkState::Failed(gc_core::transport::LinkError::Other(
                        "porta 14550 già usata da un'altra ground station su questo PC".into(),
                    ));
                    for state in [LinkState::Disconnected, failed] {
                        let mut conn = ConnPanel::load(None);
                        let link = LinkStats {
                            state: state.clone(),
                            ..LinkStats::default()
                        };
                        let mut input = egui::RawInput {
                            screen_rect: Some(egui::Rect::from_min_size(pos2(0.0, 0.0), size)),
                            ..Default::default()
                        };
                        input
                            .viewports
                            .entry(egui::ViewportId::ROOT)
                            .or_default()
                            .native_pixels_per_point = Some(ppp);
                        // Il secondo disegno è quello fermo (i pannelli si misurano al primo).
                        let mut draw = |input: egui::RawInput| {
                            let mut output = ctx.run_ui(input, |ui| {
                                rail_panel(RAIL_WIDTH).show(ui, |ui| {
                                    Panel::bottom("connection")
                                        .frame(Frame::new().inner_margin(Margin::symmetric(16, 10)))
                                        .show(ui, |ui| rail_foot(ui, &t, &mut conn, &gcs, &link));
                                });
                            });
                            output.textures_delta.clear();
                            output
                        };
                        draw(input.clone());
                        let output = draw(input);
                        let case = testkit::case(size, kind, ppp, &format!("{state:?}"));
                        let found = testkit::shapes(&output.shapes);
                        let rail = egui::Rect::from_min_size(
                            pos2(0.0, 0.0),
                            egui::vec2(RAIL_WIDTH, size.y),
                        );
                        let version = found
                            .texts
                            .iter()
                            .find(|d| d.text == version_line())
                            .unwrap_or_else(|| panic!("{case}: manca la versione"));
                        assert!(!version.elided, "{case}");
                        assert!(
                            rail.contains_rect(version.rect),
                            "{case}: {:?}",
                            version.rect
                        );
                        assert!(
                            version.clip.expand(0.5).contains_rect(version.rect),
                            "{case}"
                        );
                        // Grande quanto il testo secondario del binario, non una didascalia.
                        assert!(version.rect.height() >= 14.0, "{case}: {:?}", version.rect);
                        for (i, a) in found.texts.iter().enumerate() {
                            assert!(!a.elided, "{case}: \"{}\" accorciato", a.text);
                            for b in &found.texts[i + 1..] {
                                assert!(
                                    !a.rect.shrink(0.5).intersects(b.rect.shrink(0.5)),
                                    "{case}: \"{}\" su \"{}\"",
                                    a.text,
                                    b.text
                                );
                            }
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn the_version_is_drawn_in_text_2_at_12_5_px() {
        // La riga della versione usa il colore del testo secondario, non il testo 3
        // delle didascalie: si controlla nella forma disegnata.
        let gcs = Gcs::start(Box::new(|| {}));
        let ctx = crate::testkit::context(ThemeKind::Dark, 1.0);
        let t = theme::tokens(ThemeKind::Dark);
        let mut conn = ConnPanel::load(None);
        let link = LinkStats::default();
        let mut output = ctx.run_ui(Default::default(), |ui| {
            rail_foot(ui, &t, &mut conn, &gcs, &link);
        });
        output.textures_delta.clear();
        let mut seen = false;
        for clipped in &output.shapes {
            if let egui::Shape::Text(text) = &clipped.shape {
                if text.galley.text() == version_line() {
                    let section = &text.galley.job.sections[0];
                    assert_eq!(section.format.color, t.tx2);
                    assert_eq!(section.format.font_id.size, 12.5);
                    seen = true;
                }
            }
        }
        assert!(seen, "versione non disegnata");
    }

    /// Le impostazioni sono l'ultima voce, nel loro gruppo in fondo al binario.
    #[test]
    fn the_settings_are_the_last_entry_in_their_own_group() {
        let nav = nav_entries(&Profile::embedded());
        let last = nav.last().expect("voci");
        assert_eq!(last.id, "impostazioni");
        assert_eq!(last.title, "Impostazioni");
        assert_eq!(last.icon, Some(Icon::Settings));
        assert!(last.group == Group::Program);
        assert_eq!(nav.iter().filter(|e| e.group == Group::Program).count(), 1);
    }

    /// La schermata di volo è nel gruppo «Scheda», subito dopo «Messaggi»: sempre in
    /// elenco, con la sua icona, il titolo intero e quello breve.
    #[test]
    fn the_flight_entry_is_in_the_board_group_after_messages() {
        let nav = nav_entries(&Profile::embedded());
        let board: Vec<&str> = nav
            .iter()
            .filter(|e| e.group == Group::Board)
            .map(|e| e.id.as_str())
            .collect();
        assert_eq!(
            board,
            ["panoramica", "stato", "parametri", "messaggi", "volo"]
        );
        let volo = nav
            .iter()
            .find(|e| e.id == FLIGHT_PAGE)
            .expect("voce del volo");
        assert_eq!(volo.title, "Schermata di volo");
        assert_eq!(volo.rail_title, "Schermata di volo");
        assert_eq!(volo.short, "Volo");
        assert_eq!(volo.icon, Some(Icon::Flight));
        assert_eq!(volo.number, None);
        assert!(pages::registry().iter().any(|p| p.id() == FLIGHT_PAGE));
    }

    #[test]
    fn rail_is_64_on_the_flight_page_and_232_elsewhere() {
        assert_eq!(rail_width("volo"), 64.0);
        let nav = nav_entries(&Profile::embedded());
        for e in nav.iter().filter(|e| e.id != "volo") {
            assert_eq!(rail_width(&e.id), 232.0, "{}", e.id);
        }
    }

    /// Verso il largo il contenuto largo aspetta la fine dell'allargamento; verso lo
    /// stretto (e durante) si disegna quello stretto.
    #[test]
    fn the_wide_content_waits_for_the_end_of_the_animation() {
        assert!(!wide_content(RAIL_NARROW, RAIL_NARROW));
        assert!(!wide_content(RAIL_NARROW, 150.0));
        assert!(!wide_content(RAIL_WIDTH, RAIL_NARROW));
        assert!(!wide_content(RAIL_WIDTH, 231.0));
        assert!(wide_content(RAIL_WIDTH, 231.6));
        assert!(wide_content(RAIL_WIDTH, RAIL_WIDTH));
    }

    /// Il binario è fermo solo a fine animazione, nei due versi: entro mezzo punto
    /// dalla larghezza di arrivo. Fino ad allora la schermata di volo non dice
    /// «Finestra troppo piccola» (spec del volo §2.3).
    #[test]
    fn the_rail_is_settled_only_at_the_end_of_the_animation() {
        assert!(rail_settled(RAIL_NARROW, RAIL_NARROW));
        assert!(rail_settled(RAIL_NARROW, 64.4));
        assert!(!rail_settled(RAIL_NARROW, 64.5));
        assert!(!rail_settled(RAIL_NARROW, 150.0));
        assert!(!rail_settled(RAIL_NARROW, RAIL_WIDTH));
        assert!(!rail_settled(RAIL_WIDTH, RAIL_NARROW));
        assert!(!rail_settled(RAIL_WIDTH, 231.5));
        assert!(rail_settled(RAIL_WIDTH, 231.6));
        assert!(rail_settled(RAIL_WIDTH, RAIL_WIDTH));
    }

    #[test]
    fn the_narrow_rail_lists_only_entries_with_an_icon() {
        let nav = nav_entries(&Profile::embedded());
        let titles: Vec<&str> = narrow_entries(&nav)
            .iter()
            .map(|e| e.title.as_str())
            .collect();
        assert_eq!(
            titles,
            [
                "Panoramica",
                "Stato dei sensori",
                "Parametri",
                "Messaggi",
                "Schermata di volo",
                "Impostazioni"
            ]
        );
        assert!(narrow_entries(&nav).iter().all(|e| e.number.is_none()));
    }

    /// La schermata di volo ha 14 px su tutti i lati; le altre pagine, e un id senza
    /// pagina, quelli del guscio.
    #[test]
    fn the_page_margins_come_from_the_page() {
        let registry = pages::registry();
        let page = |id: &str| registry.iter().find(|p| p.id() == id).map(|p| p.as_ref());
        assert_eq!(page_margin(page("volo")), Margin::same(14));
        for id in [
            "panoramica",
            "stato",
            "parametri",
            "messaggi",
            "impostazioni",
        ] {
            assert_eq!(page_margin(page(id)), PAGE_MARGIN, "{id}");
        }
        assert_eq!(page_margin(None), PAGE_MARGIN);
    }

    /// Le icone del binario stretto, disegnate come nell'applicazione: a 640 e 860 di
    /// altezza, nei due temi, alle quattro scale, in ogni stato del collegamento e con
    /// ogni voce scelta. Ogni forma sta nei 64 px; nessuna icona tocca un'altra (le
    /// parti di un'icona si toccano fra loro: si contano i gruppi di parti che si
    /// toccano, uno per icona); nessun testo.
    #[test]
    fn the_narrow_rail_draws_whole() {
        use crate::testkit::{self, SCALES};
        use gc_core::transport::LinkError;
        let gcs = Gcs::start(Box::new(|| {}));
        let nav = nav_entries(&Profile::embedded());
        let entries = narrow_entries(&nav);
        let states = [
            LinkState::Disconnected,
            LinkState::Connecting,
            LinkState::WaitingForVehicle,
            LinkState::Connected,
            LinkState::Lost,
            LinkState::Failed(LinkError::Other("porta chiusa".into())),
        ];
        for kind in [ThemeKind::Dark, ThemeKind::Light] {
            let t = theme::tokens(kind);
            for ppp in SCALES {
                let ctx = testkit::context(kind, ppp);
                for height in [640.0, 860.0] {
                    for state in &states {
                        for current in ["volo", "panoramica"] {
                            let link = LinkStats {
                                state: state.clone(),
                                heartbeat_age: Some(Duration::from_millis(50)),
                                ..LinkStats::default()
                            };
                            let mut input = egui::RawInput {
                                screen_rect: Some(egui::Rect::from_min_size(
                                    pos2(0.0, 0.0),
                                    egui::vec2(1000.0, height),
                                )),
                                ..Default::default()
                            };
                            input
                                .viewports
                                .entry(egui::ViewportId::ROOT)
                                .or_default()
                                .native_pixels_per_point = Some(ppp);
                            let mut conn = ConnPanel::load(None);
                            let mut draw = |input: egui::RawInput| {
                                let mut output = ctx.run_ui(input, |ui| {
                                    rail_panel(RAIL_NARROW).show(ui, |ui| {
                                        narrow_rail(
                                            ui, &t, &entries, current, &mut conn, &gcs, &link,
                                        );
                                    });
                                });
                                output.textures_delta.clear();
                                output
                            };
                            draw(input.clone());
                            let output = draw(input);
                            let case = format!("{kind:?}, scala {ppp}, {height}, {state:?}");
                            let found = testkit::shapes(&output.shapes);
                            assert!(found.texts.is_empty(), "{case}: testi {:?}", found.texts);
                            for r in found.icons.iter().chain(&found.frames) {
                                assert!(
                                    r.left() >= -0.5 && r.right() <= RAIL_NARROW + 0.5,
                                    "{case}: forma fuori dai 64 px {r:?}"
                                );
                                assert!(r.bottom() <= height + 0.5, "{case}: sotto {r:?}");
                            }
                            // Le parti a meno di 6 px fra loro formano un'icona (le tre
                            // righe dei Parametri sono staccate di 3 px); fra due voci
                            // ci sono 16 px.
                            let mut groups: Vec<egui::Rect> = Vec::new();
                            for part in &found.icons {
                                let mut joined = *part;
                                let mut rest = Vec::new();
                                for g in groups {
                                    if g.expand(3.0).intersects(joined.expand(3.0)) {
                                        joined = joined.union(g);
                                    } else {
                                        rest.push(g);
                                    }
                                }
                                rest.push(joined);
                                groups = rest;
                            }
                            // Il marchio, una per voce, il punto e l'icona del collegamento.
                            assert_eq!(
                                groups.len(),
                                1 + entries.len() + 2,
                                "{case}: icone che si toccano {groups:?}"
                            );
                        }
                    }
                }
            }
        }
    }

    /// Dalla schermata di volo ci si collega e scollega: il pulsante dello stato in
    /// fondo al binario stretto apre il riquadro di collegamento del binario largo.
    /// Aperto, alle due finestre, nei due temi, a ogni scala, in ogni stato del
    /// collegamento (con il motivo di un errore, l'avviso del collegamento, quello del
    /// firewall dopo 5 s di attesa su UDP, l'errore dell'indirizzo): ogni testo è
    /// intero, nella finestra, non tocca un altro testo né un'icona, e dice quello
    /// che il binario largo dice.
    #[test]
    fn the_narrow_rail_opens_the_connection_panel() {
        use crate::testkit::{self, Shot, SIZES};
        use gc_core::transport::LinkError;
        let gcs = Gcs::start(Box::new(|| {}));
        let nav = nav_entries(&Profile::embedded());
        let entries = narrow_entries(&nav);
        let reason = "porta 14550 già usata da un'altra ground station su questo PC";
        let hint = "Su TCP la scheda accetta un solo client: chiudi Mission Planner";
        let states = [
            LinkState::Disconnected,
            LinkState::Connecting,
            LinkState::WaitingForVehicle,
            LinkState::Connected,
            LinkState::Lost,
            LinkState::Failed(LinkError::Other(reason.into())),
        ];
        let squeeze = |s: &str| s.split_whitespace().collect::<String>();
        for kind in [ThemeKind::Dark, ThemeKind::Light] {
            let t = theme::tokens(kind);
            for ppp in crate::testkit::SCALES {
                let ctx = testkit::context(kind, ppp);
                for size in SIZES {
                    for state in &states {
                        let mut conn = ConnPanel::load(None);
                        let waiting = *state == LinkState::WaitingForVehicle;
                        if waiting {
                            // Si aspetta il drone da 6 s: l'avviso del firewall c'è.
                            conn.track(state, 0.0);
                            conn.track(state, 6.0);
                        }
                        if *state == LinkState::Disconnected {
                            conn.set_error("Indirizzo non valido: serve indirizzo e porta");
                        }
                        let link = LinkStats {
                            state: state.clone(),
                            heartbeat_age: Some(Duration::from_millis(50)),
                            hint: (*state == LinkState::Connecting).then(|| hint.to_string()),
                            ..LinkStats::default()
                        };
                        let screen = egui::Rect::from_min_size(pos2(0.0, 0.0), size);
                        let mut input = egui::RawInput {
                            screen_rect: Some(screen),
                            ..Default::default()
                        };
                        input
                            .viewports
                            .entry(egui::ViewportId::ROOT)
                            .or_default()
                            .native_pixels_per_point = Some(ppp);
                        egui::Popup::open_id(&ctx, crate::conn::narrow_popup_id());
                        let mut shared = gc_core::link::Shared::default();
                        shared.link = link.clone();
                        let page = crate::pages::volo::status(
                            &shared,
                            None,
                            Instant::now(),
                            SystemTime::now(),
                            true,
                        );
                        let mut volo = crate::pages::volo::Volo::new();
                        let snap = Snapshot {
                            link: link.clone(),
                            vehicle: None,
                            pieces: None,
                            now: SystemTime::UNIX_EPOCH,
                            arm_epoch: 0,
                            arm_events: 0,
                            arm_facts: ArmFacts::default(),
                            simulated: false,
                            mag_phase: MagPhase::Idle,
                        };
                        // Sotto il riquadro la pagina e il piè di pagina, come
                        // nell'applicazione.
                        let mut draw = |input: egui::RawInput| {
                            let mut output = ctx.run_ui(input, |ui| {
                                rail_panel(RAIL_NARROW).show(ui, |ui| {
                                    narrow_rail(ui, &t, &entries, "volo", &mut conn, &gcs, &link);
                                });
                                shell::footer(ui, &t, &snap, "12:34:56");
                                CentralPanel::default().show(ui, |ui| {
                                    crate::pages::volo::draw(ui, &t, &mut volo, &page);
                                });
                            });
                            output.textures_delta.clear();
                            output
                        };
                        draw(input.clone());
                        draw(input.clone());
                        let output = draw(input);
                        let case = testkit::case(size, kind, ppp, &format!("{state:?}"));
                        let popup = ctx
                            .memory(|m| m.area_rect(crate::conn::narrow_popup_id()))
                            .unwrap_or_else(|| panic!("{case}: riquadro chiuso"));
                        // Il riquadro sta nella finestra e comincia a destra del pulsante
                        // (che finisce a 54 px): non copre le icone del binario; copre il
                        // fondo della colonna della mappa e un pezzo del piè di pagina,
                        // sopra di loro e opaco.
                        assert!(screen.contains_rect(popup), "{case}: fuori {popup:?}");
                        let icons_right = (RAIL_NARROW + widgets::NAV_ICON.x) / 2.0;
                        assert!(
                            popup.left() >= icons_right - 0.5,
                            "{case}: sulle icone {popup:?}"
                        );
                        // Le forme del riquadro: il riquadro sta nello strato più alto,
                        // disegnato per ultimo, e comincia con il suo fondo (il
                        // rettangolo grande quanto lui). Su di loro valgono le regole
                        // dei pannelli (`check`, le più severe).
                        let start = output
                            .shapes
                            .iter()
                            .position(|c| match &c.shape {
                                egui::Shape::Rect(r) => {
                                    (r.rect.min - popup.min).length() < 1.0
                                        && (r.rect.max - popup.max).length() < 1.0
                                }
                                _ => false,
                            })
                            .unwrap_or_else(|| panic!("{case}: manca il fondo del riquadro"));
                        let mine = &output.shapes[start..];
                        assert!(
                            mine.iter().all(|c| popup.expand(1.0).contains_rect(
                                c.shape.visual_bounding_rect().intersect(c.clip_rect)
                            ) || c.shape.visual_bounding_rect().is_negative()),
                            "{case}: dopo il fondo del riquadro forme fuori da lui"
                        );
                        let found = testkit::shapes(mine);
                        let shot = Shot {
                            texts: found.texts,
                            frames: found.frames,
                            lines: found.lines,
                            icons: found.icons,
                            open: found.open,
                            area: popup,
                            height: popup.height(),
                        };
                        testkit::check(&shot, &case);
                        let has = |what: &str| {
                            shot.texts.iter().any(|d| squeeze(&d.text) == squeeze(what))
                        };
                        assert!(
                            has(&crate::conn::state_word(state)),
                            "{case}: manca lo stato"
                        );
                        let button =
                            if matches!(state, LinkState::Disconnected | LinkState::Failed(_)) {
                                "Collega"
                            } else {
                                "Scollega"
                            };
                        assert!(has(button), "{case}: manca {button}");
                        if matches!(state, LinkState::Failed(_)) {
                            let error = LinkError::Other(reason.into()).to_string();
                            assert!(has(&error), "{case}: manca il motivo «{error}»");
                        }
                        if *state == LinkState::Connecting {
                            assert!(has(hint), "{case}: manca l'avviso del collegamento");
                        }
                        if waiting {
                            let firewall = shot
                                .texts
                                .iter()
                                .any(|d| squeeze(&d.text).contains(&squeeze("Windows Firewall")));
                            assert!(firewall, "{case}: manca l'avviso del firewall");
                        }
                        if *state == LinkState::Disconnected {
                            assert!(
                                has("Indirizzo non valido: serve indirizzo e porta"),
                                "{case}: manca l'errore dell'indirizzo"
                            );
                        }
                    }
                }
            }
        }
    }

    /// Il riquadro di collegamento si apre e si chiude con il mouse e la tastiera
    /// veri (eventi di egui, nessuna scorciatoia): un clic sul pulsante dello stato lo
    /// apre; i clic dentro (campo dell'indirizzo, UDP/TCP, Collega con un indirizzo
    /// sbagliato) lo lasciano aperto; un secondo clic sul pulsante, un clic sulla
    /// pagina, Esc e un clic su un'icona del binario lo chiudono, e il clic
    /// sull'icona sceglie la sua voce.
    #[test]
    fn the_link_button_opens_and_closes_the_panel() {
        use crate::conn::narrow_popup_id;
        use crate::testkit;
        let gcs = Gcs::start(Box::new(|| {}));
        let nav = nav_entries(&Profile::embedded());
        let entries = narrow_entries(&nav);
        let t = theme::tokens(ThemeKind::Dark);
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let size = egui::vec2(1000.0, 640.0);
        let mut conn = ConnPanel::load(None);
        // Un indirizzo sbagliato: «Collega» non apre niente, scrive l'errore.
        conn.set_address("x");
        let link = LinkStats::default();
        let mut time = 10.0;
        let mut frame = |events: Vec<egui::Event>| {
            time += 0.1;
            let input = egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(pos2(0.0, 0.0), size)),
                time: Some(time),
                events,
                ..Default::default()
            };
            let mut chosen = None;
            let mut output = ctx.run_ui(input, |ui| {
                rail_panel(RAIL_NARROW).show(ui, |ui| {
                    chosen = narrow_rail(ui, &t, &entries, "volo", &mut conn, &gcs, &link);
                });
                CentralPanel::default().show(ui, |_| {});
            });
            output.textures_delta.clear();
            let texts: Vec<testkit::Drawn> = testkit::shapes(&output.shapes).texts;
            (chosen, texts)
        };
        type Frame<'a> = dyn FnMut(Vec<egui::Event>) -> (Option<String>, Vec<testkit::Drawn>) + 'a;
        /// Un clic in `at`: il puntatore arriva, il tasto si preme e si rilascia in due
        /// giri, poi un giro fermo. La voce scelta in uno qualunque dei giri.
        fn click_at(frame: &mut Frame, at: egui::Pos2) -> (Option<String>, Vec<testkit::Drawn>) {
            let press = |pressed: bool| egui::Event::PointerButton {
                pos: at,
                button: egui::PointerButton::Primary,
                pressed,
                modifiers: egui::Modifiers::default(),
            };
            frame(vec![egui::Event::PointerMoved(at)]);
            let mut chosen = frame(vec![press(true)]).0;
            chosen = chosen.or(frame(vec![press(false)]).0);
            let (more, texts) = frame(Vec::new());
            (chosen.or(more), texts)
        }
        let frame: &mut Frame = &mut frame;
        let open = || egui::Popup::is_id_open(&ctx, narrow_popup_id());
        let at = |texts: &[testkit::Drawn], what: &str| {
            texts
                .iter()
                .find(|d| d.text == what)
                .map(|d| d.rect.center())
                .unwrap_or_else(|| panic!("manca \"{what}\""))
        };
        // Il pulsante: 44 × 34, al centro del binario, 14 px sopra il fondo.
        let button = pos2(RAIL_NARROW / 2.0, size.y - 14.0 - 17.0);
        frame(Vec::new());
        assert!(!open());
        let (_, texts) = click_at(frame, button);
        assert!(open(), "il clic sul pulsante non apre il riquadro");
        assert!(texts.iter().any(|d| d.text == "Collega"), "riquadro vuoto");
        // I clic dentro non lo chiudono: Collega con l'indirizzo sbagliato, il campo
        // dell'indirizzo, poi TCP (ultimo: con TCP l'indirizzo è quello giusto).
        let (_, texts) = click_at(frame, at(&texts, "Collega"));
        assert!(open(), "Collega chiude il riquadro");
        assert!(
            texts
                .iter()
                .any(|d| d.text.starts_with("Indirizzo non valido")),
            "Collega con un indirizzo sbagliato non dice perché"
        );
        let (_, texts) = click_at(frame, at(&texts, "x"));
        assert!(open(), "il clic nel campo chiude il riquadro");
        click_at(frame, at(&texts, "TCP"));
        assert!(open(), "il clic su TCP chiude il riquadro");
        // Un secondo clic sul pulsante lo chiude.
        click_at(frame, button);
        assert!(!open(), "il secondo clic non chiude");
        // Un clic sulla pagina lo chiude.
        click_at(frame, button);
        assert!(open());
        click_at(frame, pos2(600.0, 300.0));
        assert!(!open(), "il clic sulla pagina non chiude");
        // Esc lo chiude.
        click_at(frame, button);
        assert!(open());
        let esc = |pressed| egui::Event::Key {
            key: egui::Key::Escape,
            physical_key: None,
            pressed,
            repeat: false,
            modifiers: egui::Modifiers::default(),
        };
        frame(vec![esc(true)]);
        frame(vec![esc(false)]);
        frame(Vec::new());
        assert!(!open(), "Esc non chiude");
        // Un clic su un'icona del binario lo chiude e sceglie la voce.
        click_at(frame, button);
        assert!(open());
        let first = pos2(
            RAIL_NARROW / 2.0,
            BAR_HEIGHT + RAIL_TOP + widgets::NAV_ROW / 2.0,
        );
        let (chosen, _) = click_at(frame, first);
        assert!(!open(), "il clic su un'icona lascia il riquadro aperto");
        assert_eq!(chosen.as_deref(), Some("panoramica"));
    }

    /// Nessun testo del repository somiglia a una chiave ArcGIS (`AAPK` seguito da
    /// caratteri da chiave): né nei sorgenti, né nei documenti, né negli script
    /// dell'installatore. Il prefisso si compone qui per non scriverlo per intero.
    #[test]
    fn no_text_in_the_workspace_looks_like_an_arcgis_key() {
        fn walk(dir: &Path, hits: &mut Vec<String>) {
            let Ok(entries) = std::fs::read_dir(dir) else {
                return;
            };
            for entry in entries.flatten() {
                let path = entry.path();
                let name = entry.file_name().to_string_lossy().into_owned();
                if path.is_dir() {
                    if name != "target" && !name.starts_with('.') {
                        walk(&path, hits);
                    }
                    continue;
                }
                let ext = path.extension().and_then(|e| e.to_str()).unwrap_or("");
                let text_file = [
                    "rs", "md", "toml", "wxs", "wxl", "wxi", "ps1", "cmd", "bat", "txt", "json",
                    "yml", "yaml", "html", "rtf",
                ]
                .contains(&ext);
                let Ok(bytes) = std::fs::read(&path) else {
                    continue;
                };
                if !text_file {
                    continue;
                }
                let text = String::from_utf8_lossy(&bytes);
                let prefix = format!("{}{}", "AA", "PK");
                for (n, line) in text.lines().enumerate() {
                    let mut rest = line;
                    while let Some(at) = rest.find(&prefix) {
                        rest = &rest[at + prefix.len()..];
                        let key_like = rest
                            .chars()
                            .next()
                            .is_some_and(|c| c.is_ascii_alphanumeric() || "-_.~+/=".contains(c));
                        if key_like {
                            hits.push(format!("{}:{}", path.display(), n + 1));
                        }
                    }
                }
            }
        }
        let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
        let mut hits = Vec::new();
        walk(&root, &mut hits);
        assert!(
            hits.is_empty(),
            "valori che somigliano a una chiave ArcGIS: {hits:?}"
        );
    }

    #[test]
    fn the_version_line_is_the_crate_version() {
        let manifest = include_str!("../Cargo.toml");
        let version = manifest
            .lines()
            .find_map(|l| l.strip_prefix("version = "))
            .map(|v| v.trim_matches('"'))
            .expect("versione nel Cargo.toml");
        assert_eq!(version_line(), format!("G-Controller {version}"));
    }

    /// Una pagina che chiede di non essere lasciata all'armamento, come la prova
    /// al banco del joypad (spec del volo §2.2).
    struct Holding;

    impl Page for Holding {
        fn id(&self) -> &'static str {
            "prova-al-banco"
        }
        fn title(&self) -> &'static str {
            "Prova al banco"
        }
        fn holds_on_arm(&self) -> bool {
            true
        }
        fn ui(&mut self, _ui: &mut Ui, _cx: &mut PageCx) {}
    }

    /// Il guscio in prova: le pagine vere più quella che trattiene, la pagina
    /// aperta e l'apertura all'armamento, a cui si danno le coppie (epoca,
    /// armamenti) delle copie, una alla volta, come fa `GcApp::ui`.
    struct Shell {
        pages: Vec<Box<dyn Page>>,
        current: String,
        arming: ArmOpening,
    }

    impl Shell {
        fn on(page: &str) -> Shell {
            let mut pages = pages::registry();
            pages.push(Box::new(Holding));
            Shell {
                pages,
                current: page.to_string(),
                arming: ArmOpening::default(),
            }
        }

        /// Una copia della sessione `epoch` con `arm_events`, armata e non dalla
        /// prova; la pagina aperta dopo.
        fn snap(&mut self, epoch: u64, arm_events: u32) -> &str {
            self.snap_with(epoch, arm_events, ARMED)
        }

        /// Come `snap`, con lo stato dell'armamento `facts`.
        fn snap_with(&mut self, epoch: u64, arm_events: u32, facts: ArmFacts) -> &str {
            self.arming
                .update(epoch, arm_events, facts, &self.pages, &mut self.current);
            &self.current
        }

        /// Un clic sul binario.
        fn click(&mut self, page: &str) {
            self.current = page.to_string();
        }
    }

    #[test]
    fn arming_opens_the_flight_page_once() {
        let mut watch = ArmWatch::default();
        assert!(!watch.update(1, 0));
        assert!(watch.update(1, 1));
        assert!(!watch.update(1, 1));
        assert!(watch.update(1, 2));
        // Nel guscio: da disarmata la pagina resta, all'armamento si apre il volo.
        let mut shell = Shell::on("panoramica");
        assert_eq!(shell.snap(1, 0), "panoramica");
        assert_eq!(shell.snap(1, 1), FLIGHT_PAGE);
        assert_eq!(shell.snap(1, 1), FLIGHT_PAGE);
        assert!(shell.arming.held.is_none());
    }

    #[test]
    fn connecting_to_an_armed_board_opens_the_flight_page() {
        // La prima copia di un collegamento a una scheda già armata porta già 1:
        // il core lo conta come armamento visto (il drone può essere in volo).
        let mut shell = Shell::on("parametri");
        assert_eq!(shell.snap(1, 1), FLIGHT_PAGE);
        // Lo stesso dopo un collegamento di prima, con lo 0 della sessione
        // nuova visto da una copia...
        let mut shell = Shell::on("stato");
        assert_eq!(shell.snap(1, 0), "stato");
        assert_eq!(shell.snap(1, 1), FLIGHT_PAGE);
        shell.click("messaggi");
        assert_eq!(shell.snap(2, 0), "messaggi");
        assert_eq!(shell.snap(2, 1), FLIGHT_PAGE);
        // ...e senza: lo 0 della sessione nuova non è mai stato pubblicato.
        shell.click("messaggi");
        assert_eq!(shell.snap(3, 1), FLIGHT_PAGE);
    }

    /// Ogni voce del binario, delle schermate della scheda, dei pezzi del profilo e
    /// del programma, ha la sua pagina registrata: non c'è un posto vuoto da
    /// disegnare al suo posto.
    #[test]
    fn every_entry_has_its_page() {
        let registry = pages::registry();
        for entry in nav_entries(&Profile::embedded()) {
            assert!(
                registry.iter().any(|p| p.id() == entry.id),
                "{} senza pagina",
                entry.id
            );
        }
    }

    #[test]
    fn leaving_the_flight_page_while_armed_does_not_bring_it_back() {
        let mut shell = Shell::on("panoramica");
        assert_eq!(shell.snap(1, 1), FLIGHT_PAGE);
        shell.click("parametri");
        for _ in 0..5 {
            assert_eq!(shell.snap(1, 1), "parametri");
        }
        shell.click("impostazioni");
        assert_eq!(shell.snap(1, 1), "impostazioni");
    }

    #[test]
    fn a_link_return_does_not_reopen_the_page() {
        let mut watch = ArmWatch::default();
        assert!(watch.update(1, 1));
        // Durante la perdita e al ritorno (o dopo una riapertura del TCP) il core
        // tiene la sessione: la stessa epoca, il numero resta 1.
        for _ in 0..3 {
            assert!(!watch.update(1, 1));
        }
        // Un collegamento nuovo: epoca nuova a 0, senza aprire; poi un armamento sì.
        assert!(!watch.update(2, 0));
        assert!(watch.update(2, 1));
        // Nel guscio: lasciata la schermata, la perdita e il ritorno non la riaprono.
        let mut shell = Shell::on("panoramica");
        assert_eq!(shell.snap(1, 1), FLIGHT_PAGE);
        shell.click("stato");
        for _ in 0..3 {
            assert_eq!(shell.snap(1, 1), "stato");
        }
    }

    #[test]
    fn a_new_armed_board_after_an_armed_one_opens() {
        // Il cambio di scheda dall'heartbeat, con la nuova già armata: il core
        // azzera e conta nello stesso messaggio, il numero resta 1.
        let mut shell = Shell::on("panoramica");
        assert_eq!(shell.snap(1, 1), FLIGHT_PAGE);
        shell.click("stato");
        assert_eq!(shell.snap(1, 1), "stato");
        assert_eq!(shell.snap(2, 1), FLIGHT_PAGE);
    }

    #[test]
    fn a_dropped_counter_seen_late_still_opens() {
        // La scheda di prima armata due volte, la nuova già armata: il numero
        // passa da 2 a 1 senza lo 0 in mezzo.
        let mut shell = Shell::on("panoramica");
        assert_eq!(shell.snap(1, 1), FLIGHT_PAGE);
        shell.click("stato");
        assert_eq!(shell.snap(1, 2), FLIGHT_PAGE);
        shell.click("stato");
        assert_eq!(shell.snap(2, 1), FLIGHT_PAGE);
    }

    #[test]
    fn a_quick_reconnection_opens() {
        // Scollega e Collega fra due copie, con la scheda armata: la copia dopo
        // ha già l'epoca nuova e l'armamento contato.
        let mut shell = Shell::on("messaggi");
        assert_eq!(shell.snap(5, 0), "messaggi");
        assert_eq!(shell.snap(5, 1), FLIGHT_PAGE);
        shell.click("messaggi");
        assert_eq!(shell.snap(7, 1), FLIGHT_PAGE);
    }

    #[test]
    fn several_sessions_between_two_reads_open_once() {
        // La finestra ridotta a icona: fra due copie passano più sessioni (le
        // epoche saltano); conta l'ultima, armata, e si apre una volta sola.
        let mut shell = Shell::on("panoramica");
        assert_eq!(shell.snap(1, 2), FLIGHT_PAGE);
        shell.click("parametri");
        assert_eq!(shell.snap(9, 3), FLIGHT_PAGE);
        shell.click("parametri");
        assert_eq!(shell.snap(9, 3), "parametri");
        // L'ultima sessione disarmata: niente da aprire.
        assert_eq!(shell.snap(12, 0), "parametri");
    }

    #[test]
    fn a_holding_page_is_not_left() {
        let mut shell = Shell::on("prova-al-banco");
        assert_eq!(shell.snap(1, 0), "prova-al-banco");
        assert!(!shell.arming.notice_on("prova-al-banco"));
        // L'armamento non porta via, ma si vede: l'avviso sopra la pagina.
        assert_eq!(shell.snap(1, 1), "prova-al-banco");
        assert!(shell.arming.notice_on("prova-al-banco"));
        assert_eq!(shell.snap(1, 1), "prova-al-banco");
        assert!(shell.arming.notice_on("prova-al-banco"));
        // Chiuso con il suo pulsante, resta chiuso fino al prossimo armamento.
        shell.arming.held = None;
        assert_eq!(shell.snap(1, 1), "prova-al-banco");
        assert!(!shell.arming.notice_on("prova-al-banco"));
        assert_eq!(shell.snap(1, 2), "prova-al-banco");
        assert!(shell.arming.notice_on("prova-al-banco"));
        // Un clic sul binario nello stesso giro: l'avviso non si disegna sopra la
        // pagina scelta.
        shell.click("panoramica");
        assert!(!shell.arming.notice_on("panoramica"));
        // Al giro dopo l'avviso non vale più, e il volo non si apre.
        assert_eq!(shell.snap(1, 2), "panoramica");
        assert!(shell.arming.held.is_none());
        // Una sessione nuova (collegamento nuovo, altra scheda) chiude l'avviso.
        shell.click("prova-al-banco");
        assert_eq!(shell.snap(1, 3), "prova-al-banco");
        assert!(shell.arming.notice_on("prova-al-banco"));
        assert_eq!(shell.snap(2, 0), "prova-al-banco");
        assert!(shell.arming.held.is_none());
        // E l'armamento della sessione nuova lo riporta, sempre senza lasciare.
        assert_eq!(shell.snap(3, 1), "prova-al-banco");
        assert!(shell.arming.notice_on("prova-al-banco"));
    }

    /// L'armamento della prova motori non apre niente finché il worker lo dice
    /// della prova; appena non lo è più (STOP confermato con la scheda armata
    /// da altri, avvio rifiutato, collegamento perso) e la scheda è ancora
    /// armata, vale come un armamento visto: l'avviso sopra una pagina che
    /// trattiene, la schermata di volo sopra le altre. In ogni `Stopping`
    /// (anche riaperto dopo la conferma, o dovuto dopo un riavvio) il worker
    /// dà l'armamento alla prova: una pagina a riposo che non trattiene resta.
    /// Un armamento che il worker non dà alla prova (scheda armata a riposo,
    /// motori in dubbio dopo una perdita prima dello STOP dovuto) si vede
    /// subito.
    #[test]
    fn an_arming_is_hidden_only_while_the_worker_gives_it_to_the_motor_test() {
        // La prova arma e finisce con la scheda armata da altri: l'avviso.
        let mut shell = Shell::on("prova-al-banco");
        assert_eq!(shell.snap_with(1, 0, DISARMED), "prova-al-banco");
        assert_eq!(shell.snap_with(1, 1, BY_TEST), "prova-al-banco");
        assert!(!shell.arming.notice_on("prova-al-banco"));
        assert_eq!(shell.snap_with(1, 1, BY_TEST), "prova-al-banco");
        assert!(!shell.arming.notice_on("prova-al-banco"));
        assert_eq!(shell.snap_with(1, 1, ARMED), "prova-al-banco");
        assert!(shell.arming.notice_on("prova-al-banco"));
        // Chiuso, non torna senza un altro armamento.
        shell.arming.held = None;
        assert_eq!(shell.snap_with(1, 1, ARMED), "prova-al-banco");
        assert!(!shell.arming.notice_on("prova-al-banco"));

        // La prova finisce e la scheda si disarma: niente.
        let mut shell = Shell::on("prova-al-banco");
        shell.snap_with(1, 1, BY_TEST);
        assert_eq!(shell.snap_with(1, 1, DISARMED), "prova-al-banco");
        assert!(!shell.arming.notice_on("prova-al-banco"));
        assert_eq!(shell.snap_with(1, 1, ARMED), "prova-al-banco");
        assert!(!shell.arming.notice_on("prova-al-banco"));

        // Su una pagina che non trattiene (la pagina dei motori a riposo
        // mentre il worker riapre `Stopping`): niente finché l'armamento è
        // della prova, poi la schermata di volo, una volta.
        let mut shell = Shell::on("stato");
        assert_eq!(shell.snap_with(1, 1, BY_TEST), "stato");
        assert_eq!(shell.snap_with(1, 1, BY_TEST), "stato");
        assert_eq!(shell.snap_with(1, 1, ARMED), FLIGHT_PAGE);
        shell.click("stato");
        assert_eq!(shell.snap_with(1, 1, ARMED), "stato");

        // Scheda armata a riposo, motori in dubbio dopo una perdita: il worker
        // non dà l'armamento alla prova, che si vede subito.
        let mut shell = Shell::on("prova-al-banco");
        assert_eq!(shell.snap_with(1, 1, ARMED), "prova-al-banco");
        assert!(shell.arming.notice_on("prova-al-banco"));
        let mut shell = Shell::on("stato");
        assert_eq!(shell.snap_with(4, 1, ARMED), FLIGHT_PAGE);

        // Una sessione nuova dimentica l'armamento della prova.
        let mut shell = Shell::on("stato");
        shell.snap_with(1, 1, BY_TEST);
        assert_eq!(shell.snap_with(2, 0, ARMED), "stato");
    }

    /// Un armamento della prova motori cominciato e finito fra due giri del guscio
    /// (un giro di disegno lento): la copia dopo ha il conto cresciuto, la scheda
    /// disarmata e l'armamento non più della prova. Non è un armamento da mostrare:
    /// la pagina resta, e un armamento vero dopo apre la schermata di volo. Vista
    /// fallire con `seen` che apriva senza la scheda armata.
    #[test]
    fn an_arming_over_between_two_frames_opens_nothing() {
        let mut shell = Shell::on("esc");
        assert_eq!(shell.snap_with(1, 1, DISARMED), "esc");
        assert_eq!(shell.snap_with(1, 2, DISARMED), "esc");
        assert!(!shell.arming.notice_on("esc"));
        assert_eq!(shell.snap_with(1, 2, DISARMED), "esc");
        assert_eq!(shell.snap_with(1, 3, ARMED), FLIGHT_PAGE);
        // Su una pagina che trattiene: nessun avviso.
        let mut shell = Shell::on("prova-al-banco");
        assert_eq!(shell.snap_with(1, 1, DISARMED), "prova-al-banco");
        assert!(!shell.arming.notice_on("prova-al-banco"));
    }

    /// Un armamento vero contato in una copia senza collegamento (perso o in
    /// ripresa: la finestra ridotta a icona, un giro lento durante un buco)
    /// aspetta il ritorno: con la scheda collegata e armata, e lo stesso conto,
    /// si apre la schermata di volo (spec della schermata di volo: a ogni
    /// passaggio da disarmata ad armata); con la scheda collegata e disarmata si
    /// scarta. Vista fallire con la regola che scartava l'armamento senza
    /// collegamento.
    #[test]
    fn an_arming_seen_while_unlinked_opens_when_the_armed_board_is_back() {
        let mut shell = Shell::on("esc");
        assert_eq!(shell.snap_with(1, 0, DISARMED), "esc");
        assert_eq!(shell.snap_with(1, 1, UNLINKED), "esc");
        assert_eq!(shell.snap_with(1, 1, UNLINKED), "esc");
        assert_eq!(shell.snap_with(1, 1, ARMED), FLIGHT_PAGE);
        shell.click("esc");
        assert_eq!(shell.snap_with(1, 1, ARMED), "esc");
        // Sopra una pagina che trattiene: l'avviso al ritorno.
        let mut shell = Shell::on("prova-al-banco");
        assert_eq!(shell.snap_with(1, 1, UNLINKED), "prova-al-banco");
        assert!(!shell.arming.notice_on("prova-al-banco"));
        assert_eq!(shell.snap_with(1, 1, ARMED), "prova-al-banco");
        assert!(shell.arming.notice_on("prova-al-banco"));
        // Tornata disarmata: scartato, anche se poi la stessa copia è armata.
        let mut shell = Shell::on("esc");
        assert_eq!(shell.snap_with(1, 1, UNLINKED), "esc");
        assert_eq!(shell.snap_with(1, 1, DISARMED), "esc");
        assert_eq!(shell.snap_with(1, 1, ARMED), "esc");
        // Una sessione nuova dimentica l'armamento in attesa.
        let mut shell = Shell::on("esc");
        assert_eq!(shell.snap_with(1, 1, UNLINKED), "esc");
        assert_eq!(shell.snap_with(2, 0, ARMED), "esc");
    }

    #[test]
    fn no_page_of_the_base_holds_on_arm() {
        for page in pages::registry() {
            assert!(!page.holds_on_arm(), "{}", page.id());
        }
    }

    #[test]
    fn a_second_arming_opens_again() {
        let mut shell = Shell::on("panoramica");
        assert_eq!(shell.snap(1, 1), FLIGHT_PAGE);
        shell.click("messaggi");
        // Disarmo: il numero non cambia, la pagina resta.
        assert_eq!(shell.snap(1, 1), "messaggi");
        // Il secondo armamento la riapre, una volta.
        assert_eq!(shell.snap(1, 2), FLIGHT_PAGE);
        shell.click("panoramica");
        assert_eq!(shell.snap(1, 2), "panoramica");
    }

    /// L'avviso dice il nome che l'utente vede: quello della voce nel binario largo
    /// e del tooltip della sua icona nel binario stretto.
    #[test]
    fn the_arming_notice_names_the_entry_as_the_menu_does() {
        let nav = nav_entries(&Profile::embedded());
        let volo = nav
            .iter()
            .find(|e| e.id == FLIGHT_PAGE)
            .expect("voce del volo");
        let name = format!("«{}»", volo.rail_title);
        assert!(ARM_HELD.contains(&name), "{ARM_HELD}");
        assert!(ARM_HELD.contains("menu a sinistra"), "{ARM_HELD}");
        assert!(!ARM_HELD.contains("binario"), "{ARM_HELD}");
    }

    /// Il testo dell'avviso è la frase della spec del volo (§2.2), senza buchi:
    /// niente spazi doppi, niente a capo (l'unico testo per l'utente di questo
    /// task).
    #[test]
    fn the_arming_notice_is_the_spec_sentence() {
        let spec = include_str!("../../../Docs/Schermata_di_volo.md");
        assert!(!ARM_HELD.contains("  "), "spazi doppi: {ARM_HELD:?}");
        assert!(!ARM_HELD.contains('\n'), "a capo: {ARM_HELD:?}");
        assert!(
            spec.contains(&format!("«{ARM_HELD}»")),
            "non è la frase del §2.2: {ARM_HELD:?}"
        );
    }

    /// Il rapporto della bussola che aspetta «Accetta» o «Scarta» si dice in
    /// parole sopra ogni altra pagina (lasciare la pagina non salva e non
    /// scarta niente, e le altre calibrazioni e le scritture aspettano), e
    /// così il rapporto scartato all'armamento; mai sopra la pagina Bussola,
    /// che li dice già, né sopra la schermata di volo, che mostra solo gli
    /// avvisi del volo.
    #[test]
    fn the_compass_report_waiting_is_told_on_the_other_pages() {
        use gc_core::calib::mag::MagOutcome;
        let armed = MagPhase::Finished(MagOutcome::Armed);
        for page in ["panoramica", "accel"] {
            assert_eq!(
                mag_notice(page, MagPhase::Reported),
                Some(MagNotice::Waiting)
            );
            assert_eq!(mag_notice(page, armed), Some(MagNotice::Discarded));
        }
        for page in [COMPASS_PAGE, FLIGHT_PAGE] {
            assert_eq!(mag_notice(page, MagPhase::Reported), None, "{page}");
            assert_eq!(mag_notice(page, armed), None, "{page}");
        }
        for phase in [
            MagPhase::Idle,
            MagPhase::Running,
            MagPhase::Finished(MagOutcome::Accepted),
            MagPhase::Finished(MagOutcome::Cancelled { accept_sent: false }),
        ] {
            assert_eq!(mag_notice("panoramica", phase), None, "{phase:?}");
        }
        for part in [
            "Accetta e salva",
            "pagina Bussola",
            "niente è salvato",
            "scritture dei parametri",
        ] {
            assert!(MAG_REPORT_WAITING.contains(part), "{part}");
        }
        assert!(!MAG_REPORT_WAITING.contains("  "), "{MAG_REPORT_WAITING:?}");
        assert_eq!(
            MagNotice::Discarded.text(),
            gc_core::calib::mag::REPORT_DISCARDED_ARMED
        );
    }

    /// Il cablaggio degli avvisi della bussola nella zona degli avvisi, dalla copia del
    /// giro, con l'elenco aperto: «Vai alla pagina Bussola» porta alla pagina, «Chiudi»
    /// sul rapporto scartato chiude la sessione finita (`MagRequest::Clear`); sulla
    /// schermata di volo niente.
    #[test]
    fn the_compass_notices_lead_to_the_page_or_close_the_session() {
        use gc_core::calib::mag::{MagOutcome, MagRequest};
        let ctx = egui::Context::default();
        let mut app = shell(&ctx, None);
        let t = theme::tokens(app.theme);
        let status = app.joypad.pilot.status();
        let mut snap = app.snapshot(&status);
        assert_eq!(snap.mag_phase, MagPhase::Idle);
        app.band_state.open = true;
        let notices = |app: &mut GcApp, snap: &Snapshot, events: Vec<Event>| {
            let input = RawInput {
                screen_rect: Some(Rect::from_min_size(Pos2::ZERO, egui::vec2(1360.0, 860.0))),
                events,
                ..Default::default()
            };
            let mut goto = None;
            let mut output = ctx.run_ui(input, |ui| {
                goto = app.band(ui, &t, snap, &status, Margin::ZERO);
            });
            output.textures_delta.clear();
            (goto, output.shapes)
        };
        let click = |at: Pos2| {
            [true, false].map(|pressed| Event::PointerButton {
                pos: at,
                button: PointerButton::Primary,
                pressed,
                modifiers: Modifiers::NONE,
            })
        };
        // Il rapporto che aspetta: il pulsante porta alla pagina Bussola.
        snap.mag_phase = MagPhase::Reported;
        let (goto, shapes) = notices(&mut app, &snap, Vec::new());
        assert_eq!(goto, None);
        assert!(text_at(&shapes, MAG_REPORT_WAITING).is_some());
        let at = text_at(&shapes, TO_COMPASS).expect("pulsante dell'avviso");
        let (_, _) = notices(&mut app, &snap, vec![Event::PointerMoved(at)]);
        let (goto, _) = notices(&mut app, &snap, click(at).to_vec());
        assert_eq!(goto.as_deref(), Some(COMPASS_PAGE));
        // Sulla schermata di volo niente.
        app.current = FLIGHT_PAGE.to_string();
        let (_, shapes) = notices(&mut app, &snap, Vec::new());
        assert!(text_at(&shapes, MAG_REPORT_WAITING).is_none());
        // Il rapporto scartato all'armamento: «Chiudi» chiude la sessione. Senza voci
        // l'elenco si è chiuso da solo: si riapre.
        app.current = "accel".to_string();
        snap.mag_phase = MagPhase::Finished(MagOutcome::Armed);
        app.band_state.open = true;
        let (_, shapes) = notices(&mut app, &snap, Vec::new());
        assert!(text_at(&shapes, MagNotice::Discarded.text()).is_some());
        let at = text_at(&shapes, "Chiudi").expect("Chiudi dell'avviso");
        take_log();
        let (_, _) = notices(&mut app, &snap, vec![Event::PointerMoved(at)]);
        let (goto, _) = notices(&mut app, &snap, click(at).to_vec());
        assert_eq!(goto, None);
        assert_eq!(
            take_log(),
            vec![Seen::Sent(Command::Calib(CalRequest::Mag(
                MagRequest::Clear
            )))]
        );
    }

    /// L'avviso del rapporto della bussola si legge intero, con il pulsante
    /// che porta alla pagina, alle due finestre, nei due temi, a tutte le
    /// scale.
    #[test]
    fn the_compass_report_notice_draws_whole() {
        use crate::testkit::{self, Chrome, SCALES, SIZES};
        for kind in [ThemeKind::Dark, ThemeKind::Light] {
            let t = theme::tokens(kind);
            for ppp in SCALES {
                let ctx = testkit::context(kind, ppp);
                for size in SIZES {
                    for notice in [MagNotice::Waiting, MagNotice::Discarded] {
                        let case = testkit::case(size, kind, ppp, &format!("{notice:?}"));
                        let shot = testkit::draw_fixed(&ctx, size, Chrome::PAGES, |ui| {
                            draw_mag_notice(ui, &t, notice);
                        });
                        testkit::check(&shot, &case);
                        for text in [notice.text(), notice.action()] {
                            assert!(
                                shot.texts.iter().any(|d| d.text == text),
                                "{case}: manca «{text}»"
                            );
                        }
                    }
                }
            }
        }
    }

    /// L'avviso dell'armamento sopra una pagina che resta si legge intero, con
    /// gli altri avvisi del guscio sotto (il rapporto della bussola che
    /// aspetta, il cambio di scheda, il veicolo non multicottero) e, sotto ancora, i comandi della
    /// pagina, che restano in vista senza scorrere e senza nulla sopra: alle due
    /// finestre, nei due temi, a tutte le scale.
    #[test]
    fn the_arming_notice_draws_whole() {
        use crate::testkit::{self, Chrome, SCALES, SIZES};
        let board = Some(BoardIdentity {
            system: 255,
            component: 255,
            uid: BoardUid::Unknown,
        });
        let not_copter = not_a_copter(Some(MavType::MAV_TYPE_VTOL_TILTROTOR));
        for kind in [ThemeKind::Dark, ThemeKind::Light] {
            let t = theme::tokens(kind);
            for ppp in SCALES {
                let ctx = testkit::context(kind, ppp);
                for size in SIZES {
                    let case = testkit::case(size, kind, ppp, "avviso dell'armamento");
                    let shot = testkit::draw_fixed(&ctx, size, Chrome::PAGES, |ui| {
                        draw_arm_notice(ui, &t);
                        draw_mag_notice(ui, &t, MagNotice::Waiting);
                        draw_board_notice(ui, &t, &board_notice(board));
                        draw_copter_notice(ui, &t, &not_copter);
                        // I comandi della pagina che trattiene.
                        ui.label("Prova al banco in corso");
                        let _ = ui.button("STOP");
                    });
                    testkit::check(&shot, &case);
                    assert!(
                        shot.texts.iter().any(|d| d.text == ARM_HELD),
                        "{case}: manca l'avviso"
                    );
                    let stop = shot
                        .texts
                        .iter()
                        .find(|d| d.text == "STOP")
                        .unwrap_or_else(|| panic!("{case}: manca STOP"));
                    assert!(
                        shot.area.contains_rect(stop.rect),
                        "{case}: STOP fuori vista"
                    );
                }
            }
        }
    }
}
