//! Schermata di volo (`Docs/Schermata_di_volo.md`): una cornice con tre parti, la
//! mappa a sinistra, l'HUD in 16:9 in alto a destra e gli otto strumenti (4 + 4) sotto
//! l'HUD. Sempre raggiungibile dal gruppo «Scheda» del binario, collegati o no,
//! armati o no: nessuna parte aspetta l'armamento.
//!
//! La pagina è cresciuta un task alla volta (`Docs/Piano_Volo.md`, emendamento del
//! 01/12/2026): ognuna delle tre parti ha la sua funzione (`map_area`, `hud_area`,
//! `gauges_area`), e tutte e tre disegnano la parte vera; nessun riquadro «In
//! sviluppo» resta. In cima alla colonna della mappa la riga di stato (`status_line`) dice già
//! adesso, dal vivo, collegamento, modo, armamento, tensione, GPS ed EKF, dagli stessi
//! dati del guscio: «—» quando un valore non c'è o il core l'ha tolto perché il
//! suo flusso tace. `draw` non riceve né `Gcs` né la maniglia del pilota: il riquadro
//! «Azioni di volo» sotto gli strumenti (`actions`, task 32) restituisce le richieste
//! («Arma», «Disarma», «Decolla», «Atterra» e, con il simulatore, i guasti finti) e
//! `Page::ui` le passa al pilota o al finto; nient'altro va al drone.
//!
//! Con il simulatore come collegamento la mappa lascia il posto alla vista di
//! addestramento (`training`, task 28 del piano): il drone finto in un campo artificiale
//! con l'esercizio, il modo, il tempo e il giudizio; le sue richieste al finto (le levette
//! in volo, il mondo, la piazzola) le esegue `simpanel`, mai il collegamento.
//!
//! I dati del volo arrivano in un posto solo (task 11c): `status` legge a ogni
//! quadro, dallo stato condiviso del core, la fotografia di `flight::view` (con le
//! regole di freschezza già applicate: la pagina non le rifà e non tiene valori di
//! un quadro prima) e le soglie lette dalla scheda; le parti la ricevono in
//! `Status`. La cornice è quella di `flight::layout::page`; quando non ci sta,
//! `flight::layout::frame_view` sceglie fra il solo fondo (binario in movimento) e
//! la riga «Finestra troppo piccola…» (binario fermo, spec §7).
//!
//! Sotto la cornice la fascia fissa dei messaggi (`alerts`, dagli avvisi del core
//! `flight::alerts`); fra le parti i due divisori trascinabili, che cambiano le
//! preferenze della pagina (`flight::prefs`, scritte da `prefs`): le misure come
//! proporzioni della cornice e lo zoom della mappa, mai una coordinata.

use std::time::{Duration, Instant, SystemTime};

use eframe::egui::{
    pos2, vec2, Color32, CornerRadius, CursorIcon, Margin, Rect, Response, Sense, Ui,
};
use gc_core::flight::alerts::{alerts as flight_alerts, Alert, TEXT_WINDOW};
use gc_core::flight::gauges::AltScale;
use gc_core::flight::geo::LatLon;
use gc_core::flight::layout::{self, Box2, FrameView, Split, FRAME_MIN_H, FRAME_MIN_W, GAP};
use gc_core::flight::prefs::FlightPrefs;
use gc_core::flight::session::Track;
use gc_core::flight::telemetry::Variance;
use gc_core::flight::view::{flight_data, Att, EkfVerdict, FlightData, FlightParams, LinkPhase};
use gc_core::link::{LinkState, Shared};
use gc_core::pilot::runtime::{PilotStatus, PILOT_STARTING, PILOT_STOPPED};
use gc_core::sim::{not_modelled, NotModelled};

use super::joypad::activation::{self, Activator, Offer, Press, Step, SWITCH_CONFIRM};
use super::joypad::buttons::live_buttons;
use super::{Handoff, Page, PageCx, PollCx};
use crate::app::{vehicle_view, VehicleView, FLIGHT_PAGE};
use crate::chrome::{fix_name, hdop_high};
use crate::conn::{link_icon, state_color, state_word, SIM_MARK};
use crate::fmt::{num, MISSING};
use crate::scene3d::{Gpu, Unavailable, ViewState};
use crate::theme::{Face, Tokens};
use crate::widgets::{self, Icon};

mod actions;
mod advice;
mod alerts;
mod gauges;
mod hud;
mod keymap;
mod map;
#[cfg(test)]
pub(crate) use map::NO_KEY;
#[cfg(test)]
pub(crate) use training::world_tag;
mod prefs;
mod simpanel;
mod slot;
mod training;
#[cfg(test)]
mod training_tests;
#[cfg(test)]
pub(crate) use slot::programs_built;
pub(crate) use slot::TileSlot;
#[cfg(test)]
pub(crate) use slot::UNREADABLE_DEFAULT;

/// Il margine della pagina, su tutti i lati (spec §2.4).
pub(crate) const MARGIN: i8 = 14;
/// Il parametro della capacità della batteria: quella consigliata dal profilo decide
/// se la percentuale della scheda si mostra (spec §6.6).
const BATT_CAPACITY: &str = "BATT_CAPACITY";

/// Il passo del ridisegno mentre l'orizzonte si muove: l'assetto scorre fra i campioni
/// (`flight::smooth`) e non deve avanzare a scatti di 100 ms.
const HORIZON_STEP: Duration = Duration::from_millis(16);

/// Fra quanto ridisegnare per l'orizzonte: solo da collegati e con un assetto fresco,
/// altrimenti niente (la pagina non si ridisegna a vuoto).
fn horizon_repaint(status: &Status) -> Option<Duration> {
    let moving =
        status.link == LinkState::Connected && matches!(status.data.attitude, Att::Fresh { .. });
    moving.then_some(HORIZON_STEP)
}

/// Ogni quanto ridisegnare mentre la fascia conta i secondi dalla perdita del
/// collegamento («Collegamento perso da N s»): da persi nessun dato chiede un quadro.
const LOST_STEP: Duration = Duration::from_secs(1);

/// Dopo la scadenza di un messaggio della scheda (`TEXT_WINDOW` dall'arrivo) si
/// ridisegna con questo margine, perché il core lo giudichi scaduto.
const BOARD_SLACK: Duration = Duration::from_millis(50);

/// Fra quanto ridisegnare per la fascia, `now` l'ora di sistema: ogni secondo mentre
/// conta quelli della perdita, e una volta alla scadenza più vicina di un messaggio
/// della scheda (che scade con l'ora, senza che arrivi altro). Altrimenti niente.
fn band_repaint(status: &Status, now: SystemTime) -> Option<Duration> {
    let all = || status.alerts.iter();
    let counting = all()
        .any(|a| matches!(a, Alert::LinkLost { secs: Some(_) }))
        .then_some(LOST_STEP);
    let expiry = all()
        .filter_map(|a| match a {
            Alert::BoardText { at, .. } => Some(*at + TEXT_WINDOW),
            _ => None,
        })
        .map(|end| end.duration_since(now).unwrap_or_default() + BOARD_SLACK)
        .min();
    counting.into_iter().chain(expiry).min()
}

/// La pagina e quello che le sue parti tengono fra un quadro e l'altro. Nessun valore
/// del drone come attuale: quelli arrivano a ogni quadro in `Status`.
pub struct Volo {
    /// La scala automatica del quadrante della quota (gli strumenti, task 13).
    alt: AltScale,
    /// La copia della traccia della sessione per la mappa (task 15), rifatta solo
    /// quando la traccia cambia.
    track: TrackCopy,
    /// Quello che la mappa tiene fra un quadro e l'altro: la vista e il motore delle
    /// tessere (`map::MapMemory`).
    map: map::MapMemory,
    /// Le preferenze della pagina e la loro scrittura (`prefs::Prefs`).
    prefs: prefs::Prefs,
    /// Il divisore che si sta trascinando, se c'è.
    drag: Option<Drag>,
    /// Il riquadro «Azioni di volo» (task 32): la guardia, le tenute, i guasti finti.
    actions: actions::Memory,
    /// L'altezza che gli strumenti vogliono in questo quadro (`gauges_want`): i limiti del
    /// trascinamento dell'HUD sono quelli della misura di partenza (`layout::hud_max`).
    gauges_want: f32,
    /// Le richieste del riquadro dell'ultimo disegno, che `Page::ui` passa al pilota o
    /// al finto: `draw` non manda niente.
    requests: Vec<actions::Request>,
    /// Gli intenti della riga dell'attivazione del riquadro delle azioni: lo stesso pezzo
    /// della pagina Joypad → Volo (`joypad::activation`), con il suo passaggio dalla prova al
    /// banco al volo, seguito a ogni giro della pagina.
    activator: Activator,
    /// La vista 3D del simulatore nel posto della mappa (`scene3d`).
    view3d: ViewState,
    /// Quello che la vista di addestramento tiene fra un quadro e l'altro.
    training: training::Memory,
    /// I fatti del joypad dell'utente per il figurino dell'addestramento, letti dal pilota
    /// (`advice::PadCache`).
    pad: advice::PadCache,
    /// Il video della telecamera della scheda per lo sfondo dell'HUD, e quello che il
    /// quadro ne mostra (`video::Video::want`, a ogni giro della pagina).
    video: crate::video::Video,
    shown: crate::video::Shown,
    /// Le fasce dei divisori dell'ultimo disegno (le prove dell'applicazione intera).
    #[cfg(test)]
    splits: Vec<Rect>,
    /// Il rettangolo della mappa dell'ultimo disegno (le prove dell'applicazione
    /// intera).
    #[cfg(test)]
    placed_map: Option<Rect>,
}

/// Un trascinamento in corso: quale divisore e la distanza fra il puntatore e il bordo
/// della parte che il divisore muove, presa alla pressione, così la parte non salta
/// sotto il puntatore.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Drag {
    Map { offset: f32 },
    Hud { offset: f32 },
}

impl Volo {
    /// Il giro della pagina prima del disegno, per l'addestramento: `round` dice se la vista
    /// 3D è stata lasciata dall'ultimo giro (`ViewState::poll`); se sì, chi ha acceso le
    /// levette e il mondo del finto li spegne (`simpanel::release_training`), e senza finto
    /// (un altro collegamento) la memoria riparte da capo.
    fn leave_training(
        &mut self,
        sim: Option<&gc_core::sim::FakeVehicle>,
        now: Instant,
        round: impl FnOnce(&mut ViewState) -> bool,
    ) {
        if round(&mut self.view3d) {
            match sim {
                Some(sim) => simpanel::release_training(sim, &mut self.training),
                None => self.training.forget(now),
            }
        }
    }

    /// Le richieste della vista di addestramento al finto, solo nei quadri in cui la vista
    /// si è disegnata (`simpanel::drive_training`): senza vista (pagina senza scheda video,
    /// cornice troppo piccola) il finto resta com'era.
    fn serve_training(&mut self, sim: Option<&gc_core::sim::FakeVehicle>, now: Instant) {
        if let (Some(sim), true) = (sim, self.view3d.shown()) {
            simpanel::drive_training(sim, &mut self.training, now);
        }
    }

    /// La pagina con un motore delle tessere suo (solo le prove; il programma passa
    /// da `pages::registry`, che ne dà uno solo per cartella di cache).
    #[cfg(test)]
    pub fn new() -> Volo {
        Volo::sharing(TileSlot::program())
    }

    /// La pagina con il motore delle tessere del posto `tiles`, lo stesso delle
    /// Impostazioni (`pages::registry`).
    pub(crate) fn sharing(tiles: TileSlot) -> Volo {
        Volo::with_prefs(prefs::Prefs::user(), tiles)
    }

    /// La pagina con le preferenze `prefs`: la mappa riparte dallo zoom salvato e dalla
    /// mappa predefinita delle Impostazioni (Satellite senza chiave, o con Esri che non
    /// funziona, passa da sola a Strade con la sua nota, `map`).
    fn with_prefs(prefs: prefs::Prefs, tiles: TileSlot) -> Volo {
        let mut map = map::MapMemory::sharing(tiles);
        map.state.zoom = prefs.current.zoom;
        // L'ambiente dell'addestramento riparte da quello salvato.
        let prefs_env = prefs.current.training_env;
        Volo {
            alt: AltScale::new(),
            track: TrackCopy::default(),
            map,
            prefs,
            drag: None,
            actions: actions::Memory::default(),
            gauges_want: f32::NAN,
            requests: Vec::new(),
            activator: Activator::default(),
            view3d: ViewState::default(),
            training: training::Memory::in_env(prefs_env),
            pad: advice::PadCache::default(),
            video: crate::video::Video::default(),
            shown: crate::video::Shown::Absent,
            #[cfg(test)]
            splits: Vec::new(),
            #[cfg(test)]
            placed_map: None,
        }
    }

    /// La pagina con il motore delle tessere del posto `tiles` (nelle prove
    /// `TileSlot::fake`, che parte come nel programma); con `look_at` la mappa guarda
    /// lì invece di seguire il drone.
    #[cfg(test)]
    pub(crate) fn with_tiles(tiles: TileSlot, look_at: Option<LatLon>) -> Volo {
        let mut map = map::MapMemory::sharing(tiles);
        if let Some(c) = look_at {
            map.state.look_at(c);
        }
        Volo { map, ..Volo::new() }
    }

    /// Solo prove: la pagina che ha già guardato la scheda video, con la risposta
    /// `gpu` (il contesto egui delle prove non ha un disegnatore wgpu).
    #[cfg(test)]
    pub(crate) fn with_gpu(self, gpu: Result<(), crate::scene3d::Unavailable>) -> Volo {
        Volo {
            view3d: ViewState::probed(gpu),
            ..self
        }
    }

    /// Solo prove: l'ultima scena chiesta alla vista 3D.
    #[cfg(test)]
    pub(crate) fn last_scene(&self) -> Option<crate::scene3d::Viewport3d> {
        self.view3d.last()
    }
}

#[cfg(test)]
impl Default for Volo {
    fn default() -> Volo {
        Volo::new()
    }
}

impl Page for Volo {
    fn id(&self) -> &'static str {
        FLIGHT_PAGE
    }

    fn title(&self) -> &'static str {
        "Schermata di volo"
    }

    fn margins(&self) -> Option<Margin> {
        Some(Margin::same(MARGIN))
    }

    /// La vista 3D lasciata (un'altra pagina, una scheda vera al posto del
    /// simulatore, o la finestra ridotta a icona, quando il guscio fa girare solo
    /// `App::logic`) libera il suo bersaglio nella scheda video.
    ///
    /// Lasciata la vista, il finto torna com'era: le levette e il mondo dell'addestramento
    /// li spegne chi li ha accesi (`simpanel::release_training`); se il finto non c'è più
    /// (un altro collegamento) la vista riparte da capo.
    fn poll(&mut self, cx: &PollCx) {
        self.actions.set_log(cx.sim.and_then(|v| v.debug_log()));
        let rs = cx.window.wgpu_render_state();
        self.leave_training(cx.sim, cx.now, |view| view.poll(rs));
    }

    #[cfg(test)]
    fn map_missing(&self) -> Option<usize> {
        self.map.missing()
    }

    #[cfg(test)]
    fn dividers(&self) -> Vec<Rect> {
        self.splits.clone()
    }

    #[cfg(test)]
    fn scene3d(&self) -> Option<(crate::scene3d::Viewport3d, Option<Rect>)> {
        self.view3d.last().map(|scene| (scene, self.placed_map))
    }

    fn ui(&mut self, ui: &mut Ui, cx: &mut PageCx) {
        let capacity = cx.profile.recommended_for(BATT_CAPACITY).map(|r| r.value);
        let rail_settled = cx.rail_settled;
        let (now, wall) = (cx.now, cx.wall);
        let track = &mut self.track;
        let simulated = cx.sim.is_some();
        let mut status = cx.gcs.read(|s| {
            track.refresh(&s.vehicle.session.track);
            let mut st = status(s, capacity, now, wall, rail_settled);
            if simulated {
                st.unmodelled = not_modelled(&s.params);
            }
            st
        });
        status.simulated = simulated;
        // Il passaggio dalla prova al banco al volo, seguito a ogni giro della pagina: un giro
        // saltato (un'altra pagina) lo lascia cadere.
        let time = ui.input(|i| i.time);
        let frame = ui.ctx().cumulative_frame_nr();
        let mut intents = Vec::new();
        let s = cx.pilot_status;
        if let Step::Confirm(_) = self
            .activator
            .step(s, time, frame, &mut |i| intents.push(i))
        {
            // La domanda dell'effetto sta nella pagina Joypad: qui il passaggio si ferma e
            // la riga lo dice; il pulsante porta là.
            self.activator.stop(SWITCH_CONFIRM.into(), s);
        }
        let selected = cx.pilot.slot().selected().is_some();
        status.screen = screen_of(s, selected, self.activator.stopped_why());
        if status.simulated {
            self.view3d.probe(cx.window.wgpu_render_state(), ui.ctx());
            // Il joypad dell'utente per il figurino della vista di addestramento.
            status.pad = self.pad.facts(cx.pilot, cx.pilot_status, status.feed.now);
            status.pad_live = live_buttons(cx.pilot_status);
        }
        for after in [horizon_repaint(&status), band_repaint(&status, wall)]
            .into_iter()
            .flatten()
        {
            ui.ctx().request_repaint_after(after);
        }
        // La chiave delle Impostazioni, com'è adesso: il posto del motore la dà al
        // motore solo quando «c'è / non c'è» o la sua versione cambiano.
        self.map.sync_key(ui.ctx(), cx.map_key);
        // La mappa predefinita delle Impostazioni: se è cambiata, la mappa riparte da lì.
        self.map.follow_default();
        // Il video della scheda: il thread vive finché la pagina è a schermo.
        self.shown = self.video.want(ui.ctx(), cx.board_video, now);
        if let Some(id) = draw(ui, cx.tokens, self, &status).goto {
            cx.goto = Some(id.to_string());
        }
        self.serve_training(cx.sim, status.feed.now);
        self.prefs.tick(ui.ctx(), now, self.drag.is_some());
        for r in std::mem::take(&mut self.requests) {
            match r {
                actions::Request::Pilot(i) => cx.pilot.send(i),
                actions::Request::Sim(a) => {
                    if let Some(sim) = cx.sim {
                        simpanel::apply(sim, a);
                    }
                }
                actions::Request::Quick => {
                    let open = quick_press(&mut self.activator, s, time, frame, &mut |i| {
                        intents.push(i);
                    });
                    if open {
                        cx.goto = Some(super::joypad::ID.to_string());
                        cx.handoff = Some(Handoff::JoypadFlight);
                    }
                }
            }
        }
        for i in intents {
            cx.pilot.send(i);
        }
    }
}

/// I fatti del riquadro delle azioni dallo stato del pilota del giro: i motivi che il
/// supervisore pubblica (con il thread fermo, il suo motivo), l'ultimo comando e, con un
/// joypad scelto (`selected`) e non attivato per il volo, la riga dell'attivazione con
/// l'eventuale passaggio fermato (`stopped`).
fn screen_of(p: &PilotStatus, selected: bool, stopped: Option<String>) -> actions::Screen {
    let quick = activation::offer(p)
        .filter(|_| selected)
        .map(|offer| actions::Quick { offer, stopped });
    match &p.fault {
        Some(_) => actions::Screen {
            modes: p.screen_modes.clone(),
            last: actions::last_command(&p.commands),
            confirmed: p.mode_confirmed,
            quick,
            ..actions::Screen::unknown(PILOT_STOPPED)
        },
        None => actions::Screen {
            arm_blocker: p.screen_arm_blocker.clone(),
            takeoff_blocker: p.screen_takeoff_blocker.clone(),
            mode_blocker: p.screen_mode_blocker.clone(),
            modes: p.screen_modes.clone(),
            last: actions::last_command(&p.commands),
            confirmed: p.mode_confirmed,
            bench: p.activation == Some(gc_core::pilot::Activation::Bench),
            quick,
        },
    }
}

/// Il pulsante della riga dell'attivazione premuto, sullo stato `s` del giro: senza
/// effetto «Attiva il joypad» per il volo, con il joypad attivato per la prova al banco il
/// passaggio al volo, gli stessi intenti della pagina Joypad → Volo (`activation`). Con un
/// effetto da confermare non manda niente e dà `true`: la pagina apre Joypad → Volo, dove
/// c'è la domanda. Spento (un blocco del runtime) non fa niente.
fn quick_press(
    act: &mut Activator,
    s: &PilotStatus,
    now: f64,
    frame: u64,
    sink: &mut dyn FnMut(gc_core::pilot::Intent),
) -> bool {
    use gc_core::pilot::{Activation, Intent};
    match activation::offer(s) {
        Some(Offer::Activate {
            blocker: None,
            effect: None,
        }) => {
            act.press(
                Press::Activate,
                s,
                now,
                Intent::Activate(Activation::Flight, None),
                sink,
            );
            false
        }
        Some(Offer::Activate {
            blocker: None,
            effect: Some(_),
        }) => true,
        Some(Offer::Switch { blocker: None }) => {
            act.start_switch(s, Activation::Flight, now, frame, sink);
            false
        }
        _ => false,
    }
}

/// Lo stato del mezzo come lo mostra la pagina, letto una volta per quadro.
///
/// `link` e `vehicle` sono quelli della riga di stato: il collegamento e, solo da
/// collegati, quello che il guscio copia del veicolo (`app::vehicle_view`, gli stessi
/// valori delle pill della barra in alto); senza collegamento attivo nessun valore,
/// resterebbero quelli vecchi dell'ultima sessione. `data` è la fotografia delle
/// parti (`flight::view::flight_data`), con le regole di freschezza già applicate:
/// da non collegati ogni valore è non noto, tranne l'ultima posizione nota e la casa,
/// dette come tali. `params` sono le soglie lette dalla scheda. `rail_settled` dice
/// che l'animazione del binario è finita (`app::rail_settled`). `alerts` sono gli
/// avvisi della fascia dei messaggi (`flight::alerts::alerts`), nell'ordine del core: la
/// fascia li ordina per gravità.
#[cfg_attr(test, derive(Clone))]
pub(crate) struct Status {
    pub(crate) link: LinkState,
    pub(crate) vehicle: Option<VehicleView>,
    pub(crate) data: FlightData,
    pub(crate) params: FlightParams,
    pub(crate) rail_settled: bool,
    /// Il collegamento è il simulatore: la parola del collegamento lo dice.
    pub(crate) simulated: bool,
    pub(crate) alerts: Vec<Alert>,
    /// L'ora del quadro e quello che la vista di addestramento legge dallo stato
    /// condiviso (`training::Feed`).
    pub(crate) feed: training::Feed,
    /// I fatti del riquadro delle azioni dal pilota (`Page::ui` li copia da
    /// `PageCx::pilot_status`; senza pilota spenti, con il motivo).
    pub(crate) screen: actions::Screen,
    /// I fatti del joypad dell'utente per il figurino dell'addestramento (la mappa delle
    /// levette e dei gesti, l'aspetto, se è attivato per il volo); vuoti senza il
    /// simulatore e nelle prove che non li danno.
    pub(crate) pad: std::sync::Arc<advice::PadFacts>,
    /// I pulsanti giù del joypad per la mappa dei tasti del figurino (i bit di
    /// `PadButton::bit`), `None` se il joypad non dà una lettura viva o senza il simulatore.
    pub(crate) pad_live: Option<u32>,
    /// Con il simulatore, i valori dei parametri letti dal finto che il finto non modella
    /// (`gc_core::sim::not_modelled`); vuoto senza.
    pub(crate) unmodelled: Vec<NotModelled>,
}

/// Lo stato del mezzo a `now`, dallo stato condiviso del core. `capacity_mah` è la
/// capacità della batteria consigliata dal profilo (`BATT_CAPACITY`), `None` se il
/// profilo non la dice. Gli avvisi dei messaggi della scheda contano dall'ora di
/// sistema `wall` dello stesso istante (i testi portano l'ora di sistema del loro
/// arrivo).
pub(crate) fn status(
    s: &Shared,
    capacity_mah: Option<f32>,
    now: Instant,
    wall: SystemTime,
    rail_settled: bool,
) -> Status {
    let connected = s.link.state == LinkState::Connected;
    let params = FlightParams::read(&s.params);
    let data = flight_data(&s.link, &s.vehicle, &params, capacity_mah, now);
    let alerts = flight_alerts(&data, &params, &s.vehicle.texts, wall);
    let feed = training::Feed::read(s, &data, &params, now);
    Status {
        link: s.link.state.clone(),
        vehicle: connected.then(|| vehicle_view(&s.vehicle, &s.params)),
        data,
        params,
        rail_settled,
        simulated: false,
        alerts,
        feed,
        screen: actions::Screen::unknown(PILOT_STARTING),
        pad: std::sync::Arc::default(),
        pad_live: None,
        unmodelled: Vec::new(),
    }
}

/// La traccia della sessione (`FlightSession::track`) copiata per la mappa: si rifà
/// solo quando la revisione della traccia cambia, mai a ogni quadro (fino a 4096 punti
/// sotto il lucchetto dello stato condiviso). La revisione è unica nel processo: una
/// traccia nuova (un'altra scheda, un collegamento nuovo, un armamento nuovo) non ne
/// riprende mai una già vista, e la copia la segue.
#[derive(Debug, Default)]
pub(crate) struct TrackCopy {
    revision: u64,
    segments: Vec<Vec<LatLon>>,
}

impl TrackCopy {
    /// Copia `track` se è cambiata dall'ultima copia; dice se l'ha copiata.
    pub(crate) fn refresh(&mut self, track: &Track) -> bool {
        if track.revision() == self.revision {
            return false;
        }
        self.revision = track.revision();
        self.segments = track
            .segments()
            .into_iter()
            .map(<[LatLon]>::to_vec)
            .collect();
        true
    }

    /// I tratti della traccia, dal più vecchio.
    pub(crate) fn segments(&self) -> &[Vec<LatLon>] {
        &self.segments
    }
}

/// Le parti della cornice. La colonna sinistra ha in cima la riga di stato e sotto
/// la mappa; `h_split` è la fascia del divisore fra l'HUD e gli strumenti, `v_split`
/// quella del divisore fra la colonna sinistra e quella destra.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Parts {
    pub(crate) left: Rect,
    pub(crate) hud: Rect,
    pub(crate) gauges: Rect,
    pub(crate) v_split: Rect,
    pub(crate) h_split: Rect,
}

/// L'area `area` di egui come `Box2` di `flight::layout`.
fn boxed(area: Rect) -> Box2 {
    Box2 {
        x: area.left(),
        y: area.top(),
        w: area.width(),
        h: area.height(),
    }
}

/// La cornice nell'area `area`: `flight::layout::page` con le misure dei divisori
/// `split` (`Split::default()`: quelle iniziali della spec §2.4), nei rettangoli di
/// egui. `None` quando la cornice non ci sta (sotto 794 × 370).
pub(crate) fn parts(area: Rect, split: Split) -> Option<Parts> {
    let frame = layout::page(boxed(area), split)?;
    let rect = |b: Box2| Rect::from_min_size(pos2(b.x, b.y), vec2(b.w, b.h));
    Some(Parts {
        left: rect(frame.left),
        hud: rect(frame.hud),
        gauges: rect(frame.gauges),
        v_split: rect(frame.v_split),
        h_split: rect(frame.h_split),
    })
}

/// Un `Box2` di `flight::layout` come rettangolo di egui.
fn rect_of(b: Box2) -> Rect {
    Rect::from_min_size(pos2(b.x, b.y), vec2(b.w, b.h))
}

/// La cornice con il riquadro delle azioni (`flight::layout::page_with_actions`) con le
/// altezze delle sue forme `heights` e l'altezza che gli strumenti vogliono
/// (`gauges_want`): le parti e, se c'è, la forma scelta (l'indice) con il suo
/// rettangolo.
pub(crate) fn parts_with(
    area: Rect,
    split: Split,
    heights: &[f32],
    gauges_want: f32,
) -> Option<(Parts, Option<(usize, Rect)>)> {
    let (frame, actions) = layout::page_with_actions(boxed(area), split, heights, gauges_want)?;
    Some((
        Parts {
            left: rect_of(frame.left),
            hud: rect_of(frame.hud),
            gauges: rect_of(frame.gauges),
            v_split: rect_of(frame.v_split),
            h_split: rect_of(frame.h_split),
        },
        actions.map(|(i, b)| (i, rect_of(b))),
    ))
}

/// I fatti per «Disarma» e «Atterra»: il collegamento vivo, l'armamento e il modo
/// dell'HEARTBEAT, che contano solo con il `system_status` dell'HEARTBEAT fresco
/// (`flight::view`, `HEARTBEAT_FRESH`).
pub(crate) fn board_facts(data: &FlightData) -> gc_core::flight::actions::BoardFacts {
    gc_core::flight::actions::BoardFacts {
        link_up: data.link == LinkPhase::Connected,
        armed: data.armed,
        mode: data.custom_mode,
        system_status: data.system_status,
    }
}

/// L'altezza che gli strumenti vogliono nell'area `area`, con le misure dei divisori `split`
/// e le forme del riquadro `heights` (task 36): quella con cui, a 8 px fra le celle, i
/// quadranti hanno il lato che la larghezza delle celle lascia (`gauges::dial_side_want`,
/// la regola di larghezza degli strumenti fino alla 0.2.8). Se con quella altezza, data la
/// colonna, i quadranti non ci stanno (`gauges::dials_fit`), gli strumenti vanno nella
/// forma compatta e vogliono la sua altezza minima. Il resto va all'HUD
/// (`page_with_actions`). Non finita senza cornice.
pub(crate) fn gauges_want(ui: &Ui, area: Rect, split: Split, heights: &[f32]) -> f32 {
    let Some(w) = parts(area, split).map(|p| p.gauges.width()) else {
        return f32::NAN;
    };
    let dials = gauges::height_for(ui, w, Some(gauges::dial_side_want(w)));
    let fits = parts_with(area, split, heights, dials)
        .and_then(|(p, _)| layout::gauge_cells(boxed(p.gauges)))
        .is_some_and(|cells| gauges::dials_fit(ui, &cells));
    if fits {
        dials
    } else {
        gauges::height_for(ui, w, None)
    }
}

/// Quante forme del riquadro delle azioni si saltano perché i quadranti degli strumenti
/// ci stiano: la prima forma (dalla più alta) con cui gli strumenti hanno i quadranti, e non
/// la forma compatta, vale; la riga dei modi diventa prima il menu «Modo» (la parte del
/// simulatore con il suo menu, poi quella del solo drone), come quando lo spazio non basta.
/// Se nessuna forma li lascia stare, 0: la prima che ci sta, con gli strumenti compatti. La
/// riga dell'attivazione non si lascia per i quadranti: si cercano solo le forme che la
/// tengono come la prima, e quelle con la parte del simulatore, che viene prima della riga
/// (m2-6 della ri-revisione; l'ultima forma senza la riga è solo per quando non c'è spazio).
fn first_form(ui: &Ui, page: &Volo, area: Rect, forms: &[(actions::Form, f32)]) -> usize {
    let heights: Vec<f32> = forms.iter().map(|f| f.1).collect();
    let quick = forms.first().is_some_and(|f| f.0.quick);
    (0..heights.len())
        .filter(|&k| {
            forms
                .get(k)
                .is_some_and(|f| f.0.quick == quick || f.0.sim())
        })
        .find(|&k| {
            let upper =
                layout::actions_area(boxed(area), &heights[k..]).map_or(area, |(_, b)| rect_of(b));
            let split = page.prefs.current.split(boxed(upper));
            gauges_want(ui, area, split, &heights[k..]) > layout::GAUGES_MIN + 0.5
        })
        .unwrap_or(0)
}

/// Il rettangolo vero della mappa: la colonna sinistra `left` meno la riga di stato
/// alta `status_h` e lo spazio sotto di lei. L'unico posto dove si calcola: lo usano
/// la pagina e le prove.
pub(crate) fn map_rect(left: Rect, status_h: f32) -> Rect {
    let top = (left.top() + status_h + GAP).min(left.bottom());
    Rect::from_min_max(pos2(left.left(), top), left.max)
}

/// Dove sono finite le parti in un disegno: l'area della cornice sopra la fascia dei
/// messaggi (`area`, alta `strip_room` px in meno della pagina) con le misure dei divisori
/// `split`, la cornice e il rettangolo della mappa (tutti e due `None` quando la
/// cornice non c'è), il rettangolo dove si è disegnata davvero la mappa delle tessere
/// (`None` con la vista 3D, o quando il testo della vista che non c'è non le lascia
/// `map::MIN_HEIGHT`), e la pagina che una parte chiede di aprire (l'id di una voce
/// del binario: la mappa chiede le Impostazioni per la chiave). `Page::ui` la scrive in `cx.goto`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Placed {
    /// La fascia dei messaggi: sempre la stessa misura e lo stesso posto, in fondo alla
    /// pagina (`alerts::strip_height`).
    pub(crate) strip: Rect,
    pub(crate) area: Rect,
    pub(crate) split: Split,
    pub(crate) parts: Option<Parts>,
    pub(crate) map: Option<Rect>,
    pub(crate) tiles: Option<Rect>,
    pub(crate) goto: Option<&'static str>,
    /// Il riquadro «Azioni di volo», se c'è (task 32).
    pub(crate) actions: Option<Rect>,
}

/// Disegna tutta la pagina dallo stato `status`, senza `Gcs`: non può mandare
/// niente al drone. Occupa l'area che resta, senza scorrere. In fondo la fascia fissa
/// dei messaggi (`alerts::draw_strip`), sopra nell'area che resta la cornice, con la
/// riga di stato, le tre parti e i due divisori; senza cornice, a binario in movimento
/// solo il fondo (nessun lampo «troppo piccola» entrando nella pagina, spec §2.3) e a
/// binario fermo la riga «Finestra troppo piccola…» (spec §7). Restituisce dove sono
/// finite le parti e la pagina da aprire, se una parte la chiede.
pub(crate) fn draw(ui: &mut Ui, t: &Tokens, page: &mut Volo, status: &Status) -> Placed {
    let whole = ui.available_rect_before_wrap();
    let note = page.prefs.note();
    let lines = alerts::strip_lines(ui, whole.height());
    let strip_h = alerts::strip_height(ui, lines);
    let strip_at = Rect::from_min_max(pos2(whole.left(), whole.bottom() - strip_h), whole.max);
    let area = Rect::from_min_max(
        whole.min,
        pos2(
            whole.right(),
            whole.bottom() - alerts::strip_room(ui, lines),
        ),
    );
    // Il riquadro delle azioni (task 32 e 36): le sue forme e l'altezza che gli strumenti
    // vogliono, misurate alla larghezza della colonna destra, che non dipende dall'altezza;
    // la forma che ci sta decide l'area di HUD e strumenti (`upper`), quella dei divisori
    // dell'HUD.
    let column_w = parts(area, page.prefs.current.split(boxed(area))).map(|p| p.gauges.width());
    let mut forms = column_w.map_or_else(Vec::new, |w| {
        actions::forms(
            ui,
            w,
            status.simulated,
            &status.screen.modes,
            status.screen.quick.is_some(),
        )
    });
    forms.drain(..first_form(ui, page, area, &forms));
    let heights: Vec<f32> = forms.iter().map(|f| f.1).collect();
    let upper = layout::actions_area(boxed(area), &heights).map_or(area, |(_, b)| rect_of(b));
    // I divisori prima delle parti: il quadro si disegna già con la misura del
    // puntatore di adesso.
    let mut split = page.prefs.current.split(boxed(upper));
    let want = gauges_want(ui, area, split, &heights);
    page.gauges_want = want;
    let mut frame = parts_with(area, split, &heights, want);
    let mut handles = Vec::new();
    if let Some((p, _)) = frame {
        handles = dividers(ui, page, (area, upper), &p);
        let now = page.prefs.current.split(boxed(upper));
        if now != split {
            split = now;
            frame = parts_with(area, split, &heights, want);
        }
    } else {
        // Senza cornice i divisori non ci sono: un trascinamento in corso è finito, e
        // con lui lo stato «occupato» che ferma il salvataggio.
        page.drag = None;
    }
    #[cfg(test)]
    {
        page.splits = frame
            .map(|(p, _)| vec![p.v_split, p.h_split])
            .unwrap_or_default();
    }
    let view = layout::frame_view(frame.is_some(), status.rail_settled);
    // A binario in movimento, senza cornice, solo il fondo: nemmeno la fascia, che si
    // impagina di nuovo a ogni quadro dell'animazione (spec §2.3).
    if view != FrameView::Blank {
        let strip = alerts::strip_in(ui, t, whole.width(), &status.alerts, note, lines);
        alerts::draw_strip(ui, t, strip_at, strip);
    }
    let mut placed = Placed {
        strip: strip_at,
        area,
        split,
        parts: None,
        map: None,
        tiles: None,
        goto: None,
        actions: None,
    };
    match view {
        FrameView::Parts => {
            if let Some((parts, actions_at)) = frame {
                status_line(ui, t, status, parts.left);
                let map = map_rect(parts.left, status_height(ui, t, parts.left));
                let corners = hud_corners(parts.hud);
                let (data, params) = (&status.data, &status.params);
                let track = page.track.segments();
                let held = Held {
                    map: &mut page.map,
                    view3d: &mut page.view3d,
                    training: &mut page.training,
                };
                let (goto, tiles) = map_area(ui, t, map, status, track, corners, held);
                remember_map(&mut page.prefs.current, &page.map.state);
                // L'ambiente scelto nell'addestramento si salva con le altre preferenze.
                page.prefs.current.training_env = page.training.env();
                hud_area(ui, t, parts.hud, data, params, page.shown);
                gauges_area(ui, t, parts.gauges, data, params, &mut page.alt);
                if let Some((form, at)) = actions_at.and_then(|(i, r)| Some((forms.get(i)?.0, r))) {
                    let view = actions::View {
                        board: board_facts(data),
                        screen: &status.screen,
                        now: Duration::from_secs_f64(ui.input(|i| i.time).max(0.0)),
                        unmodelled: &status.unmodelled,
                    };
                    let alt = &mut page.prefs.current.takeoff_alt_m;
                    let asked =
                        actions::draw_actions(ui, t, at, form, &view, &mut page.actions, alt);
                    page.requests.extend(asked);
                    placed.actions = Some(at);
                }
                paint_handles(ui, t, &parts, &handles);
                placed = Placed {
                    parts: Some(parts),
                    map: Some(map),
                    tiles,
                    goto,
                    ..placed
                };
            }
        }
        FrameView::Blank => {}
        FrameView::TooSmall => too_small(ui, t, area),
    }
    ui.allocate_rect(whole, Sense::hover());
    #[cfg(test)]
    {
        page.placed_map = placed.map;
    }
    placed
}

/// Lo zoom scelto dall'utente nelle preferenze. Il livello scelto sul selettore vale
/// solo per la sessione e non si salva: la mappa predefinita è quella delle Impostazioni.
fn remember_map(prefs: &mut FlightPrefs, state: &map::MapState) {
    prefs.zoom = state.zoom;
}

/// La maniglia di un divisore: 4 × 56 px, angoli di 3 px (`DESIGN.md`, Divisori
/// trascinabili).
const HANDLE_THICK: f32 = 4.0;
const HANDLE_LONG: f32 = 56.0;

/// Un divisore com'era in questo quadro: passato dal puntatore o trascinato.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Handle {
    vertical: bool,
    lit: bool,
}

/// Le due fasce dei divisori della cornice `p` nell'area `area`: il cursore di
/// ridimensionamento sopra di loro, il trascinamento (la misura dal puntatore, con
/// `flight::prefs`, nei limiti di `flight::layout`) e il doppio clic, che torna alla
/// misura iniziale. Restituisce come disegnare le maniglie.
fn dividers(ui: &mut Ui, page: &mut Volo, (area, upper): (Rect, Rect), p: &Parts) -> Vec<Handle> {
    let mut out = Vec::new();
    let v = ui.interact(
        p.v_split,
        ui.make_persistent_id("volo.divisore.verticale"),
        Sense::click_and_drag(),
    );
    out.push(divider(ui, page, area, &v, true, p.left.right()));
    // L'HUD si trascina nell'area di HUD e strumenti, sopra il riquadro delle azioni.
    let h = ui.interact(
        p.h_split,
        ui.make_persistent_id("volo.divisore.orizzontale"),
        Sense::click_and_drag(),
    );
    out.push(divider(ui, page, upper, &h, false, p.hud.bottom()));
    out
}

/// Un divisore: `edge` è il bordo che muove (il destro della colonna sinistra o il
/// basso dell'HUD).
fn divider(
    ui: &Ui,
    page: &mut Volo,
    area: Rect,
    r: &Response,
    vertical: bool,
    edge: f32,
) -> Handle {
    let along = |p: eframe::egui::Pos2| if vertical { p.x } else { p.y };
    if r.hovered() || r.dragged() {
        ui.ctx().set_cursor_icon(if vertical {
            CursorIcon::ResizeHorizontal
        } else {
            CursorIcon::ResizeVertical
        });
    }
    let prefs = &mut page.prefs.current;
    if r.double_clicked() {
        if vertical {
            prefs.map_w = None;
        } else {
            prefs.hud_h = None;
        }
    }
    if r.drag_started() {
        // Dalla pressione, non dal punto dove il trascinamento si è deciso.
        let origin = ui.input(|i| i.pointer.press_origin());
        let offset = origin
            .or_else(|| r.interact_pointer_pos())
            .map_or(0.0, |p| along(p) - edge);
        page.drag = Some(if vertical {
            Drag::Map { offset }
        } else {
            Drag::Hud { offset }
        });
    }
    if r.dragged() {
        if let Some(p) = r.interact_pointer_pos() {
            match page.drag {
                Some(Drag::Map { offset }) if vertical => {
                    prefs.drag_map(boxed(area), along(p) - offset);
                }
                Some(Drag::Hud { offset }) if !vertical => {
                    prefs.drag_hud(boxed(area), along(p) - offset, page.gauges_want);
                }
                _ => {}
            }
        }
    }
    let mine = matches!(
        (page.drag, vertical),
        (Some(Drag::Map { .. }), true) | (Some(Drag::Hud { .. }), false)
    );
    if r.drag_stopped() || (mine && !r.dragged() && !r.drag_started()) {
        page.drag = None;
    }
    Handle {
        vertical,
        lit: r.hovered() || r.dragged(),
    }
}

/// Le maniglie dei divisori, al centro delle loro fasce: filetto forte, accento al
/// passaggio e durante il trascinamento.
fn paint_handles(ui: &Ui, t: &Tokens, p: &Parts, handles: &[Handle]) {
    for h in handles {
        let (band, size) = if h.vertical {
            (p.v_split, vec2(HANDLE_THICK, HANDLE_LONG))
        } else {
            (p.h_split, vec2(HANDLE_LONG, HANDLE_THICK))
        };
        let color = if h.lit { t.acc } else { t.line2 };
        let r = Rect::from_center_size(band.center(), size);
        ui.painter_at(band)
            .rect_filled(r, CornerRadius::same(3), color);
    }
}

/// L'HUD nel rettangolo `hud` mostra gli angoli (`flight::layout::hud`, spec §5.5),
/// dove sta il tempo da armato; senza, lo dice l'etichetta della mappa (spec §9.3).
pub(crate) fn hud_corners(hud: Rect) -> bool {
    layout::hud(hud.width(), hud.height()).is_some_and(|l| l.corners.is_some())
}

// Le tre parti ricevono solo quello che serve loro, già letto da `draw`, senza
// nessuna riga in comune fra loro.

/// Quello che il rettangolo della mappa tiene fra un quadro e l'altro: la mappa e la
/// vista 3D del simulatore con la memoria dell'addestramento.
struct Held<'a> {
    map: &'a mut map::MapMemory,
    view3d: &'a mut ViewState,
    training: &'a mut training::Memory,
}

/// Il rettangolo della mappa, l'unico posto che decide che cosa ci va. Con una scheda
/// vera la mappa (`map::draw_map`), l'unica funzione che la calcola: i dati del volo,
/// i tratti della traccia (`TrackCopy`), se l'HUD mostra gli angoli (`hud_corners`:
/// il tempo da armato va nell'etichetta della mappa solo quando sono tolti) e quello
/// che la mappa tiene fra i quadri. Con il simulatore la vista di addestramento
/// (`training_view`), e il motore delle tessere non chiede niente; se la scheda video
/// non la permette, in cima il perché e sotto la mappa (`unavailable_note`). Mai la
/// vista con una scheda vera. Restituisce la pagina da aprire (le Impostazioni, quando
/// la mappa le chiede per la chiave) e il rettangolo dove si è disegnata la mappa.
fn map_area(
    ui: &mut Ui,
    t: &Tokens,
    rect: Rect,
    status: &Status,
    track: &[Vec<LatLon>],
    hud_corners: bool,
    held: Held<'_>,
) -> (Option<&'static str>, Option<Rect>) {
    let mut rect = rect;
    if status.simulated {
        match held.view3d.gpu() {
            Gpu::Ready => {
                held.training.view(ui, t, rect, status, held.view3d);
                return (None, None);
            }
            Gpu::Unavailable(why) => match unavailable_note(ui, t, rect, why) {
                Some(below) => rect = below,
                None => return (None, None),
            },
        }
    }
    let data = &status.data;
    let memory = held.map;
    let armed_for = (!hud_corners).then(|| armed_for_text(data)).flatten();
    let view = map::MapView {
        data,
        track,
        key_present: memory.key_present(),
        armed_for_text: armed_for.as_deref(),
    };
    let (state, mut engine) = memory.parts(ui.ctx());
    let goto = map::draw_map(ui, rect, t, state, engine.as_deref_mut(), &view)
        .map(|map::MapAction::OpenSettings| SETTINGS_PAGE);
    (goto, Some(rect))
}

/// In cima al rettangolo `rect`, a `map::EDGE` dai bordi come le etichette della
/// mappa, il testo della vista che non c'è (`why`), con l'icona di avviso; restituisce
/// il rettangolo che resta sotto per la mappa. Il testo è il più completo che lascia
/// alla mappa `map::MIN_HEIGHT`, sotto cui i suoi testi si toccherebbero; se nessuno
/// lo lascia (colonna stretta e bassa, o un motivo della scheda video lunghissimo) il
/// testo sta da solo, il più completo che ci sta intero, e la mappa non c'è (`None`).
fn unavailable_note(ui: &Ui, t: &Tokens, rect: Rect, why: &Unavailable) -> Option<Rect> {
    let texts = why.texts();
    let height = |text: &str| map::corner_tag_size(ui, t, rect, text, Icon::Alert, map::EDGE).y;
    let below = |text: &str| rect.top() + map::EDGE + height(text) + GAP;
    let with_map = texts
        .iter()
        .find(|text| rect.bottom() - below(text) >= map::MIN_HEIGHT);
    let alone = || {
        texts
            .iter()
            .find(|text| 2.0 * map::EDGE + height(text) <= rect.height())
            // Se neanche il più corto ci sta intero resta lui: il perché, magari
            // stretto, vale più di niente (con la cornice minima non succede).
            .or(texts.last())
    };
    let text = with_map.or_else(alone)?;
    let note = map::corner_tag(ui, t, rect, text, Icon::Alert, Some(t.warn), map::EDGE);
    with_map.map(|_| {
        let top = (note.bottom() + GAP).min(rect.bottom());
        Rect::from_min_max(pos2(rect.left(), top), rect.max)
    })
}

/// L'id della pagina Impostazioni, che la mappa chiede per la chiave ArcGIS.
const SETTINGS_PAGE: &str = "impostazioni";

/// Il tempo da armato per l'etichetta della mappa: «m:ss da armato», «— da armato»
/// da armati senza un inizio visto; niente da disarmati (l'etichetta dice già
/// «Disarmato: nessun volo in corso») o senza il tipo del veicolo.
fn armed_for_text(data: &FlightData) -> Option<String> {
    match (data.armed, data.armed_for) {
        (Some(true), Some(d)) => Some(format!("{} da armato", hud::armed_time(d.as_secs()))),
        (Some(true), None) => Some(format!("{MISSING} da armato")),
        (Some(false) | None, _) => None,
    }
}

/// L'HUD (`hud::draw_hud`), con i dati del volo e le soglie lette; il modo scritto
/// come nella barra in alto (`chrome::mode_text`), dal numero e dal tipo del veicolo; il
/// video della scheda come sfondo quando c'è.
fn hud_area(
    ui: &mut Ui,
    t: &Tokens,
    rect: Rect,
    data: &FlightData,
    params: &FlightParams,
    video: crate::video::Shown,
) {
    let name = data.custom_mode.and_then(gc_core::modes::copter_mode_name);
    let mode = crate::chrome::mode_text(data.copter, name, data.custom_mode);
    let view = hud::HudView {
        data,
        params,
        mode: mode.as_deref(),
        video,
    };
    hud::draw_hud(ui, rect, t, &view);
}

/// Gli otto strumenti (`gauges::draw_gauges`, task 13), con i dati del volo, le soglie
/// lette e la scala della quota, che dura fra i quadri: si aggiorna con la quota sopra
/// casa quando c'è, altrimenti resta quella di prima (sempre automatica: l'obiettivo
/// lo aggiunge il task 20).
fn gauges_area(
    ui: &mut Ui,
    t: &Tokens,
    rect: Rect,
    data: &FlightData,
    params: &FlightParams,
    alt: &mut AltScale,
) {
    // Senza quota `update` riceve NaN, che non è una quota: la scala resta quella di prima.
    let dial = alt.update(data.rel_alt.map_or(f64::NAN, f64::from));
    let view = gauges::GaugesView {
        data,
        params,
        alt: dial,
    };
    gauges::draw_gauges(ui, rect, t, &view);
}

/// L'icona di avviso della riga «troppo piccola» e lo spazio dopo di lei.
const TOO_SMALL_ICON: f32 = 16.0;
const TOO_SMALL_ICON_GAP: f32 = 8.0;
/// La riga «troppo piccola» va a capo entro questa larghezza, per leggersi bene.
const TOO_SMALL_WRAP: f32 = 600.0;

/// Il testo della riga che prende il posto della cornice (spec §7): i minimi da
/// `flight::layout`, l'area in punti interi per difetto.
pub(crate) fn too_small_text(area: Rect) -> String {
    let whole = |v: f32| num(Some(f64::from(v).floor()), 0);
    format!(
        "Finestra troppo piccola per la schermata di volo: servono almeno {} × {} px per \
         la cornice, qui ce ne sono {} × {}. Ingrandisci la finestra.",
        whole(FRAME_MIN_W),
        whole(FRAME_MIN_H),
        whole(area.width()),
        whole(area.height()),
    )
}

/// La riga «Finestra troppo piccola…» al centro dell'area `area`, al posto della
/// cornice: l'icona di avviso (ambra, triangolo) e il testo intero, a capo fra le
/// parole.
fn too_small(ui: &Ui, t: &Tokens, area: Rect) {
    let painter = ui.painter_at(area);
    let room = area.width() - 2.0 * PANEL_SIDE - TOO_SMALL_ICON - TOO_SMALL_ICON_GAP;
    let wrap = room.clamp(1.0, TOO_SMALL_WRAP);
    let text = painter.layout(too_small_text(area), Face::Body.font(14.0), t.tx, wrap);
    let size = vec2(
        TOO_SMALL_ICON + TOO_SMALL_ICON_GAP + text.size().x,
        text.size().y.max(TOO_SMALL_ICON),
    );
    let at = area.center() - size / 2.0;
    // L'icona sta a metà della prima riga del testo.
    let line = text.size().y / text.rows.len().max(1) as f32;
    let icon = Rect::from_center_size(
        pos2(at.x + TOO_SMALL_ICON / 2.0, at.y + line / 2.0),
        vec2(TOO_SMALL_ICON, TOO_SMALL_ICON),
    );
    widgets::paint_icon(&painter, icon, Icon::Alert, t.warn);
    painter.galley(
        pos2(at.x + TOO_SMALL_ICON + TOO_SMALL_ICON_GAP, at.y),
        text,
        t.tx,
    );
}

/// Margine della riga «Finestra troppo piccola…» dai lati della pagina.
const PANEL_SIDE: f32 = 24.0;

/// Un valore della riga di stato: l'icona nel suo tono e il testo.
struct Item {
    icon: Icon,
    tone: Color32,
    text: String,
}

/// I valori della riga di stato, sempre gli stessi sei: il collegamento con la
/// sua icona e la sua parola, poi modo, armamento, tensione, GPS e il verdetto
/// dell'EKF (`alerts::ekf_value`, spec §3.3), «—» quando non ci sono.
fn items(t: &Tokens, status: &Status) -> [Item; 6] {
    let v = status.vehicle.as_ref();
    let mode = v.and_then(|v| v.mode.as_deref()).unwrap_or(MISSING);
    let (arm_icon, arm_tone, arm_word) = match v.and_then(|v| v.armed) {
        Some(true) => (Icon::Lock, t.bad, "Armato".to_string()),
        Some(false) => (Icon::Lock, t.tx2, "Disarmato".to_string()),
        None => (Icon::Dash, t.off, format!("Armamento {MISSING}")),
    };
    let volt = num(v.and_then(|v| v.battery_volt).map(f64::from), 2);
    let gps = match v.and_then(|v| v.gps) {
        Some(g) => {
            let sats = g
                .sats
                .map_or_else(|| MISSING.to_string(), |n| n.to_string());
            format!("GPS {} · {sats} sat", fix_name(g.fix))
        }
        None => format!("GPS {MISSING}"),
    };
    // L'icona del GPS in rosso con l'HDOP sopra la soglia per armare; il numero è nella
    // pill del GPS della barra in alto, sopra questa riga, e qui non ruba spazio alla mappa.
    let gps_tone = match v {
        Some(v) if hdop_high(v.gps.and_then(|g| g.hdop), v.hdop_good) => t.bad,
        _ => t.tx2,
    };
    let (ekf_tone, ekf_icon, ekf_text) = alerts::ekf_value(t, &status.data.link, &status.data.ekf);
    [
        Item {
            icon: link_icon(&status.link),
            tone: state_color(t, &status.link),
            text: if status.simulated {
                format!("{} · {SIM_MARK}", state_word(&status.link))
            } else {
                state_word(&status.link)
            },
        },
        Item {
            icon: Icon::Mode,
            tone: t.tx2,
            text: format!("Modo {mode}"),
        },
        Item {
            icon: arm_icon,
            tone: arm_tone,
            text: arm_word,
        },
        Item {
            icon: Icon::Battery,
            tone: t.tx2,
            text: format!("{volt} V"),
        },
        Item {
            icon: Icon::Gps,
            tone: gps_tone,
            text: gps,
        },
        Item {
            icon: ekf_icon,
            tone: ekf_tone,
            text: ekf_text,
        },
    ]
}

/// L'icona dei valori della riga di stato e lo spazio dopo di lei.
const ITEM_ICON: f32 = 14.0;
const ITEM_ICON_GAP: f32 = 6.0;
/// Lo spazio fra due valori sulla stessa riga e fra due righe.
const ITEM_GAP: f32 = 18.0;
const ROW_GAP: f32 = 6.0;

/// I valori di `items` messi in fila nella colonna `column`, ognuno intero, che vanno a
/// capo a valori interi quando non ci stanno (un valore più largo della colonna va a capo
/// fra le sue parole): per ognuno il testo impaginato e il suo posto; poi l'altezza usata.
fn flow(
    painter: &eframe::egui::Painter,
    t: &Tokens,
    items: Vec<Item>,
    column: Rect,
) -> (Vec<Flowed>, f32) {
    let font = Face::Medium.font(13.0);
    let mut x = column.left();
    let mut y = column.top();
    let mut row_h: f32 = 0.0;
    let mut out = Vec::new();
    for item in items {
        let room = column.width() - ITEM_ICON - ITEM_ICON_GAP;
        let text = painter.layout(item.text.clone(), font.clone(), t.tx, room.max(1.0));
        let w = ITEM_ICON + ITEM_ICON_GAP + text.size().x;
        if x > column.left() && x + w > column.right() {
            x = column.left();
            y += row_h + ROW_GAP;
            row_h = 0.0;
        }
        let h = text.size().y.max(ITEM_ICON);
        out.push((item, text, pos2(x, y)));
        x += w + ITEM_GAP;
        row_h = row_h.max(h);
    }
    (out, y + row_h - column.top())
}

/// Un valore messo in fila: il valore, il suo testo impaginato e dove comincia.
type Flowed = (
    Item,
    std::sync::Arc<eframe::egui::Galley>,
    eframe::egui::Pos2,
);

/// I valori più larghi che la riga di stato può dover scrivere, uno per posto: per ognuno
/// il più largo dei suoi testi possibili (le parole del collegamento con il segno del
/// simulatore, un modo con il nome più lungo o il numero più grande, l'armamento, la
/// tensione, il nome del fix più largo con tre cifre di satelliti, il verdetto dell'EKF
/// più lungo con la varianza più lunga).
fn widest_items(ui: &Ui, t: &Tokens, column: Rect) -> Vec<Item> {
    let painter = ui.painter_at(column);
    let font = Face::Medium.font(13.0);
    let width = |s: &str| {
        painter
            .layout_no_wrap(s.to_string(), font.clone(), t.tx)
            .size()
            .x
    };
    // Il più largo di un elenco, misurato una volta per testo.
    let widest = |all: Vec<String>| {
        all.into_iter()
            .map(|s| (width(&s), s))
            .max_by(|a, b| a.0.total_cmp(&b.0))
            .map(|(_, s)| s)
            .unwrap_or_default()
    };
    let words = [
        LinkState::Disconnected,
        LinkState::Connecting,
        LinkState::WaitingForVehicle,
        LinkState::Connected,
        LinkState::Lost,
        LinkState::Failed(gc_core::transport::LinkError::Other(String::new())),
    ]
    .iter()
    .map(|s| format!("{} · {SIM_MARK}", state_word(s)))
    .collect();
    let mut modes: Vec<String> = (0..=u8::MAX)
        .filter_map(|n| gc_core::modes::copter_mode_name(u32::from(n)))
        .map(|n| format!("Modo {n}"))
        .collect();
    modes.push(format!("Modo modo {}", u32::MAX));
    let gps = (0..=7)
        .map(|fix| format!("GPS {} · {} sat", fix_name(fix), u8::MAX - 1))
        .collect();
    let ekf = [
        Variance::Velocity,
        Variance::PosHoriz,
        Variance::PosVert,
        Variance::Compass,
    ]
    .iter()
    .flat_map(|&which| {
        [
            EkfVerdict::Over {
                which,
                value: 0.99,
                threshold: 0.8,
            },
            EkfVerdict::Fault { which },
        ]
    })
    .map(|v| alerts::ekf_value(t, &LinkPhase::Connected, &v).2)
    .chain([format!("EKF {:.2} senza soglia", 0.99)])
    .collect();
    [
        (Icon::Dash, widest(words)),
        (Icon::Mode, widest(modes)),
        (
            Icon::Lock,
            widest(vec![
                "Armato".into(),
                "Disarmato".into(),
                format!("Armamento {MISSING}"),
            ]),
        ),
        (Icon::Battery, "88,88 V".to_string()),
        (Icon::Gps, widest(gps)),
        (Icon::Dash, widest(ekf)),
    ]
    .into_iter()
    .map(|(icon, text)| Item {
        icon,
        tone: t.tx,
        text,
    })
    .collect()
}

/// L'altezza che la riga di stato prende sempre nella colonna `column`: quella dei suoi
/// valori più larghi (`widest_items`). Il rettangolo della mappa comincia sotto di lei, e
/// non si muove quando un valore cambia e la riga va a capo in un altro modo.
fn status_height(ui: &Ui, t: &Tokens, column: Rect) -> f32 {
    flow(
        &ui.painter_at(column),
        t,
        widest_items(ui, t, column),
        column,
    )
    .1
}

/// La riga di stato in cima alla colonna `column`: i valori di `items`, ognuno intero.
/// Restituisce l'altezza usata, mai più di `status_height`.
fn status_line(ui: &Ui, t: &Tokens, status: &Status, column: Rect) -> f32 {
    let painter = ui.painter_at(column);
    let (placed, used) = flow(&painter, t, Vec::from(items(t, status)), column);
    for (item, text, at) in placed {
        // L'icona sta a metà della prima riga del testo.
        let line = text.size().y / text.rows.len().max(1) as f32;
        let icon = Rect::from_center_size(
            pos2(at.x + ITEM_ICON / 2.0, at.y + line / 2.0),
            vec2(ITEM_ICON, ITEM_ICON),
        );
        widgets::paint_icon(&painter, icon, item.icon, item.tone);
        painter.galley(pos2(at.x + ITEM_ICON + ITEM_ICON_GAP, at.y), text, t.tx);
    }
    used
}

#[cfg(test)]
mod tests {
    use std::time::Duration;

    use eframe::egui::{self, Vec2};
    use gc_core::flight::session::FlightSession;
    use gc_core::link::LinkStats;
    use gc_core::pilot::FlightMode;
    use gc_core::transport::LinkError;
    use gc_core::vehicle::{Attitude, Battery, Gps};
    use mavlink::dialects::ardupilotmega::{MavParamType, MavType, PARAM_VALUE_DATA};
    use mavlink::types::CharArray;

    use super::*;
    use crate::testkit::{self, Chrome, Shot, SCALES, SIZES};
    use crate::theme::{tokens, ThemeKind};
    use crate::tiles::fake::FakeServer;
    use crate::tiles::TileEngine;
    use eframe::egui::Pos2;
    use gc_core::flight::telemetry::Variance;
    use gc_core::flight::tiles::{provider, Layer};
    use gc_core::flight::view::{EkfVerdict, Fix};

    /// La parola dei riquadri delle parti non ancora costruite, che nessuna parte
    /// mostra più.
    const IN_DEVELOPMENT: &str = "In sviluppo";

    /// Lo stato condiviso del core in un certo stato del collegamento.
    pub(super) fn shared(state: LinkState) -> Shared {
        let mut s = Shared::default();
        s.link = LinkStats {
            state,
            heartbeat_age: Some(Duration::from_millis(400)),
            ..LinkStats::default()
        };
        s
    }

    /// Collegato, disarmato, al banco senza fix (non armabile): i valori veri che la
    /// scheda manda, mai l'armamento come condizione per vederli.
    pub(super) fn bench() -> Shared {
        let mut s = shared(LinkState::Connected);
        s.vehicle.mav_type = Some(MavType::MAV_TYPE_QUADROTOR);
        s.vehicle.custom_mode = Some(0);
        s.vehicle.mode = Some("Stabilize");
        s.vehicle.armed = false;
        s.vehicle.battery = Some(Battery {
            volt: 12.34,
            current_a: None,
            consumed_mah: None,
            remaining_pct: None,
            volt_at: Instant::now(),
            current_at: None,
        });
        s.vehicle.gps = Some(Gps {
            fix: 1,
            sats: Some(0),
            hdop: None,
        });
        s
    }

    /// Collegato, ma i flussi di batteria e GPS si sono fermati e il core li ha tolti.
    fn expired() -> Shared {
        let mut s = bench();
        s.vehicle.battery = None;
        s.vehicle.gps = None;
        s
    }

    /// Lo stato con i valori più larghi della riga di stato, per le prove della mappa
    /// (l'altezza della riga decide il rettangolo della mappa).
    pub(super) fn widest_status() -> Status {
        settled(&widest())
    }

    /// Armato in volo, con i valori più larghi che la riga può dover scrivere: «modo
    /// N» con il numero più grande, la tensione a quattro cifre, il fix con il nome
    /// più largo («Nessun fix») e i satelliti a tre cifre (254: 255 vuol dire «non
    /// noto» e diventa «—»).
    fn widest() -> Shared {
        let mut s = bench();
        s.vehicle.mav_type = Some(MavType::MAV_TYPE_FIXED_WING);
        s.vehicle.custom_mode = Some(u32::MAX);
        s.vehicle.mode = None;
        s.vehicle.armed = true;
        s.vehicle.battery = Some(Battery {
            volt: 88.88,
            current_a: None,
            consumed_mah: None,
            remaining_pct: None,
            volt_at: Instant::now(),
            current_at: None,
        });
        s.vehicle.gps = Some(Gps {
            fix: 1,
            sats: Some(254),
            hdop: None,
        });
        s
    }

    /// Tutti gli stati della pagina, con il loro nome: i sei stati del collegamento
    /// (con «Errore di collegamento», la parola più larga) e, da collegati, il banco,
    /// i valori scaduti e i valori più larghi.
    fn states() -> Vec<(&'static str, Shared)> {
        vec![
            ("non collegato", shared(LinkState::Disconnected)),
            ("collegamento in corso", shared(LinkState::Connecting)),
            ("in attesa del drone", shared(LinkState::WaitingForVehicle)),
            ("collegamento perso", shared(LinkState::Lost)),
            (
                "errore di collegamento",
                shared(LinkState::Failed(LinkError::Other(
                    "porta 14550 già usata da un'altra ground station su questo PC".into(),
                ))),
            ),
            ("collegato, disarmato, al banco", bench()),
            ("collegato, valori scaduti", expired()),
            ("armato, valori più larghi", widest()),
        ]
    }

    pub(super) fn texts(shot: &Shot) -> Vec<String> {
        shot.texts.iter().map(|d| d.text.clone()).collect()
    }

    /// Il testo `what` disegnato intero, anche se va a capo.
    pub(super) fn find<'a>(shot: &'a Shot, what: &str) -> Option<&'a testkit::Drawn> {
        let squeeze = |s: &str| s.split_whitespace().collect::<String>();
        shot.texts
            .iter()
            .find(|d| squeeze(&d.text) == squeeze(what))
    }

    /// La capacità della batteria del profilo, come la passa `Page::ui`.
    const CAPACITY: Option<f32> = Some(5000.0);

    /// Lo stato della pagina a binario fermo, adesso.
    pub(super) fn settled(s: &Shared) -> Status {
        status(s, CAPACITY, Instant::now(), SystemTime::now(), true)
    }

    /// Il rettangolo della pagina per un'area di `w` × `h` dentro `Chrome::FLIGHT`: la
    /// finestra con il binario stretto, i margini di 14 px, la barra in alto e il piè
    /// di pagina (la finestra 1000 × 640 dà l'area 908 × 526).
    fn window_for(w: f32, h: f32) -> Vec2 {
        vec2(w + 1000.0 - 908.0, h + 640.0 - 526.0)
    }

    #[test]
    fn the_flight_page_has_14_px_margins() {
        let page = Volo::new();
        assert_eq!(page.margins(), Some(Margin::same(14)));
        assert_eq!(page.id(), "volo");
        assert_eq!(page.title(), "Schermata di volo");
    }

    /// La copia della traccia segue la revisione: si rifà quando la traccia cambia, non
    /// quando è la stessa; una sessione nuova (un'altra scheda, un collegamento nuovo)
    /// la sostituisce con la sua traccia, anche vuota.
    #[test]
    fn the_track_copy_follows_the_revision() {
        let at = |lat: f64| LatLon::new(lat, 9.0).unwrap_or_else(|| panic!("{lat}"));
        let mut s = bench();
        let mut copy = TrackCopy::default();
        // Nessun punto ancora: la copia vuota è già quella giusta.
        assert!(!copy.refresh(&s.vehicle.session.track));
        assert!(copy.segments().is_empty());
        s.vehicle.session.track.push(at(45.0));
        s.vehicle.session.track.push(at(45.001));
        assert!(copy.refresh(&s.vehicle.session.track));
        assert_eq!(copy.segments(), [vec![at(45.0), at(45.001)]]);
        // La stessa traccia: niente copia.
        assert!(!copy.refresh(&s.vehicle.session.track));
        assert!(!copy.refresh(&s.vehicle.session.track.clone()));
        s.vehicle.session.track.push(at(45.002));
        assert!(copy.refresh(&s.vehicle.session.track));
        assert_eq!(copy.segments()[0].len(), 3);
        // Un'altra scheda o un collegamento nuovo: sessione nuova, traccia vuota.
        s.vehicle.session = FlightSession::default();
        assert!(copy.refresh(&s.vehicle.session.track));
        assert!(copy.segments().is_empty());
        assert!(!copy.refresh(&s.vehicle.session.track));
    }

    /// La mappa sa se l'HUD mostra gli angoli, dove sta il tempo da armato (spec §5.5,
    /// §9.3): alle due finestre di riferimento no (HUD 540 × 212 e 540 × 303,75), su
    /// uno schermo largo sì (848 × 477, da 760 × 400 in su).
    #[test]
    fn the_map_knows_whether_the_hud_shows_the_corners() {
        let hud = |w: f32, h: f32| {
            parts(
                Rect::from_min_size(pos2(78.0, 70.0), vec2(w, h)),
                Split::default(),
            )
            .map(|p| hud_corners(p.hud))
            .unwrap_or_else(|| panic!("{w} × {h}"))
        };
        assert!(!hud(908.0, 526.0));
        assert!(!hud(1268.0, 746.0));
        assert!(hud(1828.0, 966.0));
        assert!(!hud_corners(Rect::from_min_size(
            Pos2::ZERO,
            vec2(759.0, 477.0)
        )));
        assert!(!hud_corners(Rect::from_min_size(
            Pos2::ZERO,
            vec2(848.0, 399.0)
        )));
        assert!(hud_corners(Rect::from_min_size(
            Pos2::ZERO,
            vec2(760.0, 400.0)
        )));
    }

    /// `registry` crea la pagina con `Volo::new()` (con il campo `alt`, `Volo` non si
    /// scrive più come valore: il compilatore non lascia altre strade), e la pagina
    /// nuova parte dalla scala della quota di `AltScale::new()`.
    #[test]
    fn registry_builds_the_flight_page_with_new() {
        assert!(super::super::registry()
            .iter()
            .any(|p| p.id() == FLIGHT_PAGE && p.title() == "Schermata di volo"));
        let page = Volo::new();
        assert_eq!(format!("{:?}", page.alt), format!("{:?}", AltScale::new()));
    }

    /// Lo stato porta i dati del volo con le regole di freschezza del core: da
    /// collegati `data` è quella di `flight_data` e `params` quelli letti dalla scheda;
    /// da scollegati `data` dice `Closed` e niente dal vivo.
    #[test]
    fn the_status_carries_the_flight_data() {
        let mut s = bench();
        let now = Instant::now();
        s.params.set_target((1, 1));
        s.params.start_download(now);
        let values = [("BATT_LOW_VOLT", 10.5), ("BATT_CRT_VOLT", 9.9)];
        for (index, (name, value)) in values.into_iter().enumerate() {
            s.params.on_param_value(
                &PARAM_VALUE_DATA {
                    param_value: value,
                    param_count: values.len() as u16,
                    param_index: index as u16,
                    param_id: CharArray::from(name),
                    param_type: MavParamType::MAV_PARAM_TYPE_REAL32,
                },
                now,
            );
        }
        let live = status(&s, CAPACITY, now, SystemTime::now(), false);
        assert_eq!(live.data.link, LinkPhase::Connected);
        assert_eq!(live.params, FlightParams::read(&s.params));
        assert_eq!(live.params.batt_low_volt, Some(10.5));
        assert_eq!(
            live.data,
            flight_data(&s.link, &s.vehicle, &live.params, CAPACITY, now)
        );
        assert!(!live.rail_settled);
        assert!(status(&s, CAPACITY, now, SystemTime::now(), true).rail_settled);
        let closed = status(
            &shared(LinkState::Disconnected),
            CAPACITY,
            now,
            SystemTime::now(),
            true,
        );
        assert_eq!(closed.data.link, LinkPhase::Closed);
        assert_eq!(closed.data.armed, None);
        assert_eq!(closed.data.volt, None);
        assert!(closed.vehicle.is_none());
    }

    /// Nessuna parte, finché è un riquadro, chiede di aprire un'altra pagina: con la
    /// cornice, con il solo fondo e con la riga «troppo piccola», in ogni stato.
    #[test]
    fn draw_asks_for_no_page_while_the_parts_are_panels() {
        let t = tokens(ThemeKind::Dark);
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let views = [
            (SIZES[0], true),
            (window_for(760.0, 526.0), false),
            (window_for(908.0, 130.0), true),
        ];
        for (size, rail_settled) in views {
            for (name, s) in states() {
                let st = status(
                    &s,
                    CAPACITY,
                    Instant::now(),
                    SystemTime::now(),
                    rail_settled,
                );
                let mut page = Volo::new();
                let mut placed = None;
                testkit::draw_fixed(&ctx, size, Chrome::FLIGHT, |ui| {
                    placed = Some(draw(ui, &t, &mut page, &st));
                });
                let placed = placed.unwrap_or_else(|| panic!("{name}: pagina non disegnata"));
                assert_eq!(placed.goto, None, "{size:?}, {name}");
            }
        }
    }

    /// Entrando nella pagina alla finestra minima il binario passa da 232 a 64 px: per
    /// qualche quadro l'area è sotto i 794 px della cornice. Lì si disegna solo il
    /// fondo (quello del guscio): nessun testo, nessuna forma, nessuna parte.
    #[test]
    fn the_page_is_blank_while_the_rail_narrows() {
        let t = tokens(ThemeKind::Dark);
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        // Le forme di un disegno di `body` in un pannello senza fondo.
        let shapes = |body: &mut dyn FnMut(&mut Ui)| {
            let input = egui::RawInput {
                screen_rect: Some(Rect::from_min_size(Pos2::ZERO, vec2(760.0, 526.0))),
                ..Default::default()
            };
            let mut output = ctx.run_ui(input, |ui| {
                egui::CentralPanel::default()
                    .frame(egui::Frame::NONE)
                    .show(ui, |ui| body(ui));
            });
            output.textures_delta.clear();
            output.shapes.len()
        };
        let empty = shapes(&mut |_| {});
        for (name, s) in states() {
            let st = status(&s, CAPACITY, Instant::now(), SystemTime::now(), false);
            let mut page = Volo::new();
            let mut placed = None;
            let size = window_for(760.0, 526.0);
            let shot = testkit::draw_fixed(&ctx, size, Chrome::FLIGHT, |ui| {
                placed = Some(draw(ui, &t, &mut page, &st));
            });
            assert_eq!(shot.area.size(), vec2(760.0, 526.0), "{name}");
            let placed = placed.unwrap_or_else(|| panic!("{name}: pagina non disegnata"));
            assert_eq!((placed.parts, placed.map), (None, None), "{name}");
            assert!(shot.texts.is_empty(), "{name}: {:?}", texts(&shot));
            // Nel rettangolo della pagina c'è solo il fondo del guscio, che lo contiene.
            let mine = shot.cut(shot.area);
            assert!(
                mine.frames.iter().all(|f| f.contains_rect(shot.area)),
                "{name}: {:?}",
                mine.frames
            );
            assert!(mine.lines.is_empty() && mine.icons.is_empty(), "{name}");
            // Nessuna forma di nessun tipo: la pagina non aggiunge niente al fondo.
            let blank = shapes(&mut |ui| {
                draw(ui, &t, &mut page, &st);
            });
            assert_eq!(blank, empty, "{name}");
        }
    }

    /// La cornice che non ci sta, a binario fermo: al posto delle parti la riga della
    /// spec §7, intera, con i minimi della cornice e l'area per difetto, l'icona di
    /// avviso e le regole dei pannelli; nessuna parte e nessuna riga di stato.
    #[test]
    fn a_frame_that_does_not_fit_says_so() {
        let line = "Finestra troppo piccola per la schermata di volo: servono almeno \
                    794 × 370 px per la cornice, qui ce ne sono 908 × 80. Ingrandisci \
                    la finestra.";
        // La fascia dei messaggi, fissa in fondo, toglie il suo posto alla cornice: la riga
        // conta i pixel che restano alla cornice (130 − 50).
        let area = |w: f32, h: f32| Rect::from_min_size(pos2(78.0, 70.0), vec2(w, h));
        assert_eq!(too_small_text(area(908.0, 80.0)), line);
        assert!(too_small_text(area(907.9, 369.99)).contains("qui ce ne sono 907 × 369."));
        for kind in [ThemeKind::Dark, ThemeKind::Light] {
            let t = tokens(kind);
            for ppp in SCALES {
                let ctx = testkit::context(kind, ppp);
                let size = window_for(908.0, 130.0);
                for (name, s) in states() {
                    let case = testkit::case(size, kind, ppp, &format!("troppo piccola, {name}"));
                    let st = settled(&s);
                    let mut page = Volo::new();
                    let mut placed = None;
                    let shot = testkit::draw_fixed(&ctx, size, Chrome::FLIGHT, |ui| {
                        placed = Some(draw(ui, &t, &mut page, &st));
                    });
                    assert_eq!(shot.area.size(), vec2(908.0, 130.0), "{case}");
                    let placed = placed.unwrap_or_else(|| panic!("{case}: pagina non disegnata"));
                    assert_eq!((placed.parts, placed.map), (None, None), "{case}");
                    testkit::check(&shot, &case);
                    testkit::check_overlay(&shot, &case);
                    check_band(&shot, &placed, &case);
                    // Quello che resta alla cornice: la finestra meno la fascia fissa e il suo
                    // posto (50 px a scala 1: l'altezza della riga segue i pixel veri).
                    assert!(
                        (shot.area.height() - placed.area.height() - 50.0).abs() < 4.0,
                        "{case}: area della cornice {}",
                        placed.area.height()
                    );
                    let line = too_small_text(placed.area);
                    let d =
                        find(&shot, &line).unwrap_or_else(|| panic!("{case}: {:?}", texts(&shot)));
                    assert!(placed.area.contains_rect(d.rect), "{case}: fuori dall'area");
                    let squeezed: String = d.text.split_whitespace().collect();
                    assert!(squeezed.contains("794×370"), "{case}: manca 794×370");
                    let above = shot.cut(placed.area);
                    assert_eq!(above.texts.len(), 1, "{case}: {:?}", texts(&above));
                    // L'icona di avviso (le sue tre forme), nell'area, prima del testo.
                    assert!(!above.icons.is_empty(), "{case}: senza l'icona di avviso");
                    for icon in &above.icons {
                        assert!(placed.area.contains_rect(*icon), "{case}: icona fuori");
                        assert!(icon.right() <= d.rect.left(), "{case}: icona sul testo");
                    }
                }
            }
        }
    }

    /// Mentre il binario si stringe, la cornice compare appena ci sta: area 800 × 526,
    /// binario non ancora fermo, le parti e la riga di stato ci sono, pulite.
    #[test]
    fn the_frame_appears_as_soon_as_it_fits() {
        let t = tokens(ThemeKind::Dark);
        for ppp in SCALES {
            let ctx = testkit::context(ThemeKind::Dark, ppp);
            let size = window_for(800.0, 526.0);
            for (name, s) in states() {
                let case = testkit::case(size, ThemeKind::Dark, ppp, name);
                let st = status(&s, CAPACITY, Instant::now(), SystemTime::now(), false);
                let placed = check_page(&ctx, &t, size, &st, &case);
                assert_eq!(placed.parts.map(|p| p.left.width()), Some(246.0), "{case}");
            }
        }
    }

    /// Le misure della spec §2.4 alle due finestre, con il binario stretto: mappa
    /// 354 e 714, colonna destra 540, HUD 540 × 212 e 540 × 303,75, strumenti 300 e
    /// 428,25; 14 px fra le parti.
    #[test]
    fn the_frame_has_the_spec_proportions() {
        let at = |w: f32, h: f32| {
            parts(
                Rect::from_min_size(pos2(78.0, 70.0), vec2(w, h)),
                Split::default(),
            )
            .unwrap_or_else(|| panic!("{w} × {h}: la cornice non ci sta"))
        };
        let small = at(908.0, 526.0);
        assert_eq!(small.left.width(), 354.0);
        assert_eq!(small.hud.size(), vec2(540.0, 212.0));
        assert_eq!(small.gauges.size(), vec2(540.0, 300.0));
        let start = at(1268.0, 746.0);
        assert_eq!(start.left.width(), 714.0);
        assert_eq!(start.hud.size(), vec2(540.0, 303.75));
        assert_eq!(start.gauges.size(), vec2(540.0, 428.25));
        // Con la cornice più bassa e il piè di pagina su due righe.
        let low = at(908.0, 370.0);
        assert_eq!(low.hud.height(), 140.0);
        assert_eq!(low.gauges.height(), 216.0);
        // Uno schermo largo: la mappa è quadrata.
        let wide = at(1828.0, 966.0);
        assert_eq!(wide.left.width(), 966.0);
        assert_eq!(wide.hud.width(), 848.0);
        assert_eq!(wide.hud.height(), 477.0);
        // Il minimo esatto, 794 × 370, ci sta; un punto in meno per lato no.
        let least = at(794.0, 370.0);
        assert_eq!(least.left.width(), 240.0);
        assert_eq!(least.hud.size(), vec2(540.0, 140.0));
        assert_eq!(least.gauges.height(), 216.0);
        let area = |w: f32, h: f32| Rect::from_min_size(pos2(78.0, 70.0), vec2(w, h));
        assert_eq!(parts(area(793.0, 526.0), Split::default()), None);
        assert_eq!(parts(area(908.0, 369.0), Split::default()), None);
        for p in [small, start, low, wide, least] {
            assert_eq!(p.hud.left() - p.left.right(), GAP);
            assert_eq!(p.gauges.top() - p.hud.bottom(), GAP);
            assert_eq!(p.gauges.left(), p.hud.left());
        }
    }

    /// La riga di stato non supera mai l'altezza riservata (quella dei suoi valori più
    /// larghi), a 240, 354 e più px di colonna e a ogni scala, e il costo della riserva
    /// resta nei tetti misurati. Che la mappa non scenda sotto il suo minimo con la riga
    /// riservata lo prova `the_page_never_gives_the_map_less_than_its_floor`.
    #[test]
    fn the_status_line_never_outgrows_its_reserved_height() {
        let t = tokens(ThemeKind::Dark);
        for ppp in [1.0, 2.0] {
            let ctx = testkit::context(ThemeKind::Dark, ppp);
            for width in [240.0, 354.0, 420.0, 600.0, 900.0] {
                let column = Rect::from_min_size(pos2(78.0, 70.0), vec2(width, 526.0));
                let mut all: Vec<Status> = statuses().into_iter().map(|(_, s)| s).collect();
                all.push(six_alerts());
                all.push(widest_status());
                let mut out = ctx.run_ui(Default::default(), |ui| {
                    let reserved = status_height(ui, &t, column);
                    // Il costo della riserva, nelle colonne più strette (px, a ogni scala).
                    let cost = [(240.0, 120.5), (354.0, 82.5), (420.0, 60.5)];
                    for (w, most) in cost {
                        assert!(width != w || reserved <= most, "{width}: {reserved}");
                    }
                    for st in &all {
                        let used = status_line(ui, &t, st, column);
                        assert!(used <= reserved + 0.01, "{width}: {used} su {reserved}");
                    }
                });
                out.textures_delta.clear();
            }
        }
    }

    /// La mappa vera è la colonna meno la riga di stato e lo spazio sotto; con una
    /// riga di stato più alta della colonna la mappa è vuota, mai capovolta.
    #[test]
    fn the_map_is_the_column_below_the_status_line() {
        let left = Rect::from_min_size(pos2(78.0, 70.0), vec2(354.0, 526.0));
        let map = map_rect(left, 60.0);
        assert_eq!(map.min, pos2(78.0, 70.0 + 60.0 + GAP));
        assert_eq!(map.max, left.max);
        let none = map_rect(left, 600.0);
        assert_eq!(none.height(), 0.0);
        assert_eq!(none.width(), 354.0);
    }

    /// Lo stato si legge dal core così com'è: valori solo da collegati.
    #[test]
    fn the_status_comes_from_the_core_only_when_connected() {
        let live = settled(&bench());
        let v = live.vehicle.as_ref().expect("collegato");
        assert_eq!(v.mode.as_deref(), Some("Stabilize"));
        assert_eq!(v.armed, Some(false));
        assert_eq!(v.battery_volt, Some(12.34));
        // Perso: il veicolo del core ha ancora i valori, ma sono di prima.
        let mut lost = bench();
        lost.link.state = LinkState::Lost;
        assert!(settled(&lost).vehicle.is_none());
        let t = tokens(ThemeKind::Dark);
        let words: Vec<String> = items(&t, &settled(&lost)).map(|i| i.text).into();
        assert_eq!(
            words,
            [
                "Collegamento perso",
                "Modo —",
                "Armamento —",
                "— V",
                "GPS —",
                "EKF —"
            ]
        );
    }

    /// Ogni stato si dice con un'icona e una parola, mai con il solo colore.
    #[test]
    fn every_value_has_an_icon_and_a_word() {
        let t = tokens(ThemeKind::Dark);
        for (name, s) in states() {
            for item in items(&t, &settled(&s)) {
                assert!(!item.text.trim().is_empty(), "{name}");
            }
        }
        let armed = items(&t, &settled(&widest()));
        assert_eq!(
            (armed[2].icon, armed[2].text.as_str()),
            (Icon::Lock, "Armato")
        );
        let off = items(&t, &settled(&bench()));
        assert_eq!(
            (off[2].icon, off[2].text.as_str()),
            (Icon::Lock, "Disarmato")
        );
        assert_eq!(off[0].icon, Icon::Check);
    }

    /// Entrando nella pagina a metà sessione il primo disegno mostra già i valori
    /// che il core tiene: nessuna attesa, nessun «in attesa dell'armamento».
    #[test]
    fn entering_the_page_shows_the_current_values_in_the_first_frame() {
        let t = tokens(ThemeKind::Dark);
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let s = settled(&bench());
        let input = egui::RawInput {
            screen_rect: Some(Rect::from_min_size(Pos2::ZERO, vec2(908.0, 526.0))),
            ..Default::default()
        };
        let mut output = ctx.run_ui(input, |ui| {
            draw(ui, &t, &mut Volo::new(), &s);
        });
        output.textures_delta.clear();
        let shown: Vec<String> = testkit::shapes(&output.shapes)
            .texts
            .into_iter()
            .map(|d| d.text)
            .collect();
        for word in [
            "Collegato",
            "Modo Stabilize",
            "Disarmato",
            "12,34 V",
            "GPS Nessun fix · 0 sat",
        ] {
            assert!(shown.iter().any(|d| d == word), "manca {word}: {shown:?}");
        }
    }

    // Un controllo per parte, ognuno con le sue regole sul suo pezzo del disegno: il
    // task che costruisce una parte sostituisce solo il suo (le regole dei pannelli
    // diventano le prove di geometria della parte, la sua pastiglia diventa zero).

    /// Le parti e la mappa vera di un disegno con la cornice.
    pub(super) fn framed(placed: &Placed, case: &str) -> (Parts, Rect) {
        placed
            .parts
            .zip(placed.map)
            .unwrap_or_else(|| panic!("{case}: senza cornice"))
    }

    /// La mappa (task 15): le sue prove di geometria (`map::tests::check_map`: ogni
    /// testo intero dentro la mappa, nessuno sopra un altro o sopra un'icona,
    /// l'attribuzione di Strade intera e libera) al posto delle regole dei pannelli;
    /// nessun «In sviluppo». Nessuna pastiglia.
    fn check_map_part(shot: &Shot, placed: &Placed, case: &str) -> usize {
        let (_, map) = framed(placed, case);
        map::tests::check_map(shot, map, Layer::Streets, case);
        let chip = IN_DEVELOPMENT.to_uppercase();
        assert!(
            !shot
                .texts
                .iter()
                .any(|d| d.text == chip && map.intersects(d.rect)),
            "{case}: «In sviluppo» nella mappa"
        );
        0
    }

    /// L'HUD (task 12): le sue prove di geometria (`hud::check_hud`: ogni testo nel
    /// rettangolo del suo elemento di `HudLayout`) al posto delle regole dei pannelli,
    /// che il contorno dei testi non passa; nessun «In sviluppo» e la finestrella della
    /// prua con il suo valore. Nessuna pastiglia.
    pub(super) fn check_hud_part(shot: &Shot, placed: &Placed, case: &str) -> usize {
        let (parts, _) = framed(placed, case);
        hud::check_hud(shot, parts.hud, case);
        let in_hud = |d: &&testkit::Drawn| parts.hud.intersects(d.rect);
        assert!(
            !shot
                .texts
                .iter()
                .filter(in_hud)
                .any(|d| d.text == IN_DEVELOPMENT.to_uppercase()),
            "{case}: «In sviluppo» nell'HUD"
        );
        let l = layout::hud(parts.hud.width(), parts.hud.height())
            .unwrap_or_else(|| panic!("{case}: HUD senza disposizione"));
        let b = l.heading_box;
        let heading = Rect::from_min_size(parts.hud.min + vec2(b.x, b.y), vec2(b.w, b.h));
        assert!(
            shot.texts.iter().any(|d| heading.contains_rect(d.rect)),
            "{case}: senza la finestrella della prua"
        );
        0
    }

    /// Gli strumenti (task 13): le prove di geometria al posto delle regole dei pannelli
    /// (le scritte dei quadranti stanno sopra le loro forme, come l'HUD). Nel rettangolo
    /// degli strumenti nessun «In sviluppo», gli otto nomi interi e ogni testo che lo tocca
    /// dentro una delle otto celle di `gauge_cells`. Nessuna pastiglia.
    pub(super) fn check_gauges_part(shot: &Shot, placed: &Placed, case: &str) -> usize {
        let (parts, _) = framed(placed, case);
        let gauges = parts.gauges;
        let cells = layout::gauge_cells(Box2 {
            x: gauges.left(),
            y: gauges.top(),
            w: gauges.width(),
            h: gauges.height(),
        })
        .unwrap_or_else(|| panic!("{case}: le celle degli strumenti non ci stanno"));
        let chip = IN_DEVELOPMENT.to_uppercase();
        for d in shot.texts.iter().filter(|d| gauges.intersects(d.rect)) {
            assert_ne!(d.text, chip, "{case}: «In sviluppo» negli strumenti");
            let inside = cells.iter().any(|c| {
                let cell = Rect::from_min_size(pos2(c.x, c.y), vec2(c.w, c.h));
                cell.expand(0.5).contains_rect(d.rect)
            });
            assert!(inside, "{case}: \"{}\" fuori dalle celle", d.text);
        }
        for name in gauges::NAMES {
            let d = find(shot, &name.to_uppercase())
                .unwrap_or_else(|| panic!("{case}: manca il nome \"{name}\""));
            assert!(
                gauges.contains_rect(d.rect),
                "{case}: \"{name}\" fuori ({:?} fuori da {gauges:?})",
                d.rect
            );
        }
        0
    }

    /// Collegati, disarmati e non armabili (al banco senza fix) gli strumenti mostrano i
    /// valori veri, senza aspettare l'armamento (spec §2.6): la tensione della scheda
    /// nell'Energia, «—» dove la scheda non ha mandato niente, a tutte e due le finestre
    /// (quadranti e forma compatta).
    #[test]
    fn the_gauges_draw_for_a_disarmed_not_armable_vehicle() {
        let t = tokens(ThemeKind::Dark);
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let st = settled(&bench());
        assert_eq!(st.data.armed, Some(false));
        for size in SIZES {
            let mut page = Volo::new();
            let mut placed = None;
            let shot = testkit::draw_fixed(&ctx, size, Chrome::FLIGHT, |ui| {
                placed = Some(draw(ui, &t, &mut page, &st));
            });
            let placed = placed.unwrap_or_else(|| panic!("{size:?}: pagina non disegnata"));
            let (parts, _) = framed(&placed, "banco");
            let gauges = parts.gauges;
            let inside = |what: &str| {
                shot.texts
                    .iter()
                    .any(|d| d.text == what && gauges.contains_rect(d.rect))
            };
            assert!(inside("12,34 V"), "{size:?}: {:?}", texts(&shot));
            assert!(inside("—"), "{size:?}: {:?}", texts(&shot));
        }
    }

    /// La riga di stato: le regole dei pannelli sul suo pezzo (la colonna sinistra
    /// sopra la mappa), i cinque valori interi nella colonna e sopra il rettangolo
    /// vero della mappa (`map_rect`).
    pub(super) fn check_status_part(
        shot: &Shot,
        t: &Tokens,
        st: &Status,
        placed: &Placed,
        case: &str,
    ) {
        let (Parts { left, .. }, map) = framed(placed, case);
        let line = Rect::from_min_max(left.min, pos2(left.right(), map.top() - GAP));
        testkit::check(&shot.cut(line), &format!("{case}: riga di stato"));
        for item in items(t, st) {
            let d = find(shot, &item.text)
                .unwrap_or_else(|| panic!("{case}: manca \"{}\" intero", item.text));
            assert!(
                left.contains_rect(d.rect),
                "{case}: \"{}\" fuori dalla colonna",
                item.text
            );
            assert!(
                d.rect.bottom() <= map.top() - GAP + 0.5,
                "{case}: \"{}\" non sta sopra la mappa",
                item.text
            );
        }
    }

    /// Le regole di tutta la pagina: `check_overlay` (nessun testo accorciato, fuori
    /// posto, sopra un altro o sopra un'icona, con il contorno ammesso), nessuno
    /// scorrimento, la cornice di `parts`, la mappa nella colonna.
    pub(super) fn check_whole(shot: &Shot, placed: &Placed, case: &str) {
        testkit::check_overlay(shot, case);
        assert!(
            shot.height <= shot.area.height() + 0.5,
            "{case}: la pagina scorre ({} su {})",
            shot.height,
            shot.area.height()
        );
        let (parts_now, map) = framed(placed, case);
        match placed.actions {
            None => assert_eq!(
                placed.parts,
                parts(placed.area, placed.split),
                "{case}: cornice"
            ),
            Some(at) => check_actions_part(shot, placed, &parts_now, at, case),
        }
        assert!(parts_now.left.contains_rect(map), "{case}: mappa");
        check_band(shot, placed, case);
    }

    /// Le altezze di HUD e strumenti che `draw` deve dare con il riquadro delle azioni e
    /// le preferenze `prefs`, con gli strumenti che vogliono `want` (task 36, giro 2): l'HUD
    /// dell'utente o, senza, quello che lascia agli strumenti quanto vogliono (mai meno di
    /// `GAUGES_MIN`), anche oltre il 16:9; mai più basso di così (nessun vuoto nelle celle,
    /// 09/12), sempre da `HUD_MIN` al limite del trascinamento (`layout::hud_max`); gli
    /// strumenti il resto. `None` senza riquadro.
    fn expected_column(placed: &Placed, prefs: FlightPrefs, want: f32) -> Option<(f32, f32)> {
        let area = placed.area;
        let at = placed.actions?;
        let upper = Rect::from_min_max(area.min, pos2(area.right(), at.top() - layout::GAUGE_GAP));
        let split = prefs.split(boxed(upper));
        parts(area, split)?;
        let room = upper.height() - GAP - want.max(layout::GAUGES_MIN);
        let hud = split
            .hud_h
            .unwrap_or(room)
            .max(room)
            .max(layout::HUD_MIN)
            .min(layout::hud_max(upper.height(), want));
        Some((hud, upper.height() - GAP - hud))
    }

    /// Il riquadro delle azioni (task 32): in fondo alla colonna destra, largo come gli
    /// strumenti e `GAP` sotto di loro, con la colonna sinistra intera; HUD e strumenti
    /// sopra con i loro minimi; i suoi testi con le regole dei pannelli, dentro di lui, e
    /// i quattro pulsanti sempre.
    fn check_actions_part(shot: &Shot, placed: &Placed, p: &Parts, at: Rect, case: &str) {
        let whole = parts(placed.area, placed.split)
            .unwrap_or_else(|| panic!("{case}: senza cornice c'è il riquadro"));
        assert_eq!(
            (p.left, p.v_split),
            (whole.left, whole.v_split),
            "{case}: colonna sinistra"
        );
        assert!(
            (at.left() - p.gauges.left()).abs() < 0.5,
            "{case}: riquadro a sinistra"
        );
        assert!(
            (at.width() - p.gauges.width()).abs() < 0.5,
            "{case}: larghezza del riquadro"
        );
        assert!(
            at.top() >= p.gauges.bottom() + layout::GAUGE_GAP - 0.5,
            "{case}: sotto gli strumenti"
        );
        assert!(
            (at.bottom() - placed.area.bottom()).abs() < 0.5,
            "{case}: in fondo"
        );
        assert!(p.hud.height() >= layout::HUD_MIN - 0.5, "{case}: HUD");
        assert!(p.gauges.height() >= 216.0 - 0.5, "{case}: strumenti");
        // «Atterra» e «Disarma» in fondo a destra del riquadro, sempre (task 36).
        for word in [actions::LAND, actions::DISARM] {
            let d = shot
                .texts
                .iter()
                .find(|d| d.text == word)
                .unwrap_or_else(|| panic!("{case}: manca «{word}»"));
            assert!(
                d.rect.bottom() <= at.bottom() && d.rect.top() >= at.bottom() - 40.0,
                "{case}: «{word}» non è sul fondo"
            );
            assert!(
                d.rect.left() > at.center().x,
                "{case}: «{word}» non è a destra"
            );
        }
        let part = shot.cut(at);
        testkit::check(&part, case);
        for d in &part.texts {
            assert!(
                at.expand(0.5).contains_rect(d.rect),
                "{case}: «{}» fuori dal riquadro",
                d.text
            );
        }
        for word in [
            actions::ARM,
            actions::DISARM,
            actions::TAKE_OFF,
            actions::LAND,
        ] {
            assert!(
                part.texts.iter().any(|d| d.text == word),
                "{case}: manca «{word}»"
            );
        }
    }

    /// La fascia dei messaggi: in fondo alla pagina, `GAUGE_GAP` sotto la cornice, con
    /// le regole dei pannelli (`testkit::check`: nessun testo accorciato, a cavallo di una
    /// riga o sopra un'icona); nessun testo di fuori la tocca, e quelli di dentro non ne
    /// escono.
    pub(super) fn check_band(shot: &Shot, placed: &Placed, case: &str) {
        assert_eq!(placed.strip.bottom(), shot.area.bottom(), "{case}: fondo");
        assert_eq!(placed.area.top(), shot.area.top(), "{case}: cima");
        assert!(
            (placed.strip.top() - placed.area.bottom() - layout::GAUGE_GAP).abs() < 0.01,
            "{case}: la cornice non finisce sopra la fascia"
        );
        testkit::check(&shot.cut(placed.strip), &format!("{case}: fascia"));
        for d in shot
            .texts
            .iter()
            .filter(|d| d.rect.bottom() > placed.area.bottom() + 0.5)
        {
            assert!(
                placed.strip.expand(0.5).contains_rect(d.rect),
                "{case}: \"{}\" fra la fascia e la cornice",
                d.text
            );
        }
    }

    /// La pagina intera in uno stato, a una finestra, tema e scala: le regole di
    /// tutta la pagina, poi un controllo per parte; nessuna parte chiede di aprire
    /// un'altra pagina, e le pastiglie disegnate sono la somma di quelle delle parti.
    /// Restituisce dove sono finite le parti.
    fn check_page(ctx: &egui::Context, t: &Tokens, size: Vec2, st: &Status, case: &str) -> Placed {
        check_page_with(ctx, t, size, st, case, FlightPrefs::default())
    }

    /// Come `check_page`, con la pagina aperta con le preferenze `prefs` (i divisori
    /// trascinati, lo zoom e il livello salvati).
    fn check_page_with(
        ctx: &egui::Context,
        t: &Tokens,
        size: Vec2,
        st: &Status,
        case: &str,
        prefs: FlightPrefs,
    ) -> Placed {
        check_page_on(ctx, t, size, st, case, with_prefs(prefs))
    }

    /// Come `check_page`, con la pagina `page` già costruita.
    fn check_page_on(
        ctx: &egui::Context,
        t: &Tokens,
        size: Vec2,
        st: &Status,
        case: &str,
        mut page: Volo,
    ) -> Placed {
        let mut placed = None;
        let shot = testkit::draw_fixed(ctx, size, Chrome::FLIGHT, |ui| {
            placed = Some(draw(ui, t, &mut page, st));
        });
        let placed = placed.unwrap_or_else(|| panic!("{case}: pagina non disegnata"));
        check_whole(&shot, &placed, case);
        assert_eq!(
            placed.goto, None,
            "{case}: una parte chiede un'altra pagina"
        );
        check_status_part(&shot, t, st, &placed, case);
        let chips = check_map_part(&shot, &placed, case)
            + check_hud_part(&shot, &placed, case)
            + check_gauges_part(&shot, &placed, case);
        let drawn = shot
            .texts
            .iter()
            .filter(|d| d.text == IN_DEVELOPMENT.to_uppercase())
            .count();
        assert_eq!(drawn, chips, "{case}: {:?}", texts(&shot));
        placed
    }

    /// Le regole di tutta la pagina e quelle delle altre parti lasciano a una parte
    /// disegnata le sue: un testo con il contorno (nove copie a ±1,2 px, come quelli
    /// dell'HUD) nel rettangolo dell'HUD non fa fallire né `check_whole` né i
    /// controlli della riga di stato, della mappa e degli strumenti.
    #[test]
    fn a_haloed_text_in_one_part_passes_the_other_rules() {
        let t = tokens(ThemeKind::Dark);
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let st = settled(&bench());
        let mut page = Volo::new();
        let mut placed = None;
        let shot = testkit::draw_fixed(&ctx, SIZES[0], Chrome::FLIGHT, |ui| {
            let p = draw(ui, &t, &mut page, &st);
            let (parts, _) = framed(&p, "contorno");
            // In basso a destra, dove l'HUD di 540 × 212 non scrive niente.
            let at = parts.hud.right_bottom() - vec2(60.0, 30.0);
            for dx in [-1.2, 0.0, 1.2] {
                for dy in [-1.2, 0.0, 1.2] {
                    ui.painter().text(
                        at + vec2(dx, dy),
                        egui::Align2::LEFT_TOP,
                        "033°",
                        Face::NumStrong.font(15.0),
                        Color32::WHITE,
                    );
                }
            }
            placed = Some(p);
        });
        let placed = placed.unwrap_or_else(|| panic!("pagina non disegnata"));
        check_whole(&shot, &placed, "contorno");
        check_status_part(&shot, &t, &st, &placed, "contorno");
        check_map_part(&shot, &placed, "contorno");
        check_gauges_part(&shot, &placed, "contorno");
        // Le regole dell'HUD, invece, un testo fuori dai suoi elementi non lo
        // ammettono.
        let hud = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            check_hud_part(&shot, &placed, "contorno")
        }));
        assert!(hud.is_err());
    }

    /// Lo stato `s` a binario fermo con l'assetto `attitude` (e la prua del suo
    /// ultimo campione, se fresco), come lo dà `flight::view`.
    pub(super) fn with_attitude(s: &Shared, attitude: Att) -> Status {
        let mut st = settled(s);
        st.data.heading_deg = match attitude {
            Att::Fresh { newest, .. } => Some(newest.yaw.to_degrees().rem_euclid(360.0)),
            Att::Stale { .. } | Att::Missing => None,
        };
        st.data.attitude = attitude;
        st
    }

    /// Un assetto fresco: rollio 12°, beccheggio 4°, prua 33°.
    pub(super) fn fresh() -> Att {
        let a = Attitude {
            roll: 12f32.to_radians(),
            pitch: 4f32.to_radians(),
            yaw: 33f32.to_radians(),
        };
        Att::Fresh {
            newest: a,
            drawn: a,
        }
    }

    /// Gli stati della pagina: quelli di `states` (l'assetto mancante) e l'HUD con
    /// l'assetto fresco e fermo, al banco e con i valori più larghi.
    pub(super) fn statuses() -> Vec<(&'static str, Status)> {
        let mut all: Vec<_> = states()
            .into_iter()
            .map(|(name, s)| (name, settled(&s)))
            .collect();
        let stale = Att::Stale {
            age: Duration::from_millis(1440),
        };
        all.extend([
            ("al banco, assetto fresco", with_attitude(&bench(), fresh())),
            ("al banco, assetto fermo", with_attitude(&bench(), stale)),
            (
                "più larghi, assetto fresco",
                with_attitude(&widest(), fresh()),
            ),
            ("più larghi, assetto fermo", with_attitude(&widest(), stale)),
        ]);
        all
    }

    /// Da disarmati, senza fix (non armabile), con l'assetto fresco: l'HUD c'è,
    /// con l'orizzonte a tutta larghezza e senza l'avviso dell'assetto (spec §2.6).
    #[test]
    fn the_hud_draws_for_a_disarmed_not_armable_vehicle() {
        let t = tokens(ThemeKind::Dark);
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let level = Attitude {
            roll: 0.0,
            pitch: 0.0,
            yaw: 0.0,
        };
        let st = with_attitude(
            &bench(),
            Att::Fresh {
                newest: level,
                drawn: level,
            },
        );
        assert_eq!(st.data.armed, Some(false));
        let placed = check_page(&ctx, &t, SIZES[0], &st, "disarmato, non armabile");
        let (parts, _) = framed(&placed, "disarmato, non armabile");
        let mut page = Volo::new();
        let shot = testkit::draw_fixed(&ctx, SIZES[0], Chrome::FLIGHT, |ui| {
            draw(ui, &t, &mut page, &st);
        });
        let hud = parts.hud;
        assert!(
            shot.lines
                .iter()
                .any(|[a, b]| (a.y - hud.center().y).abs() < 0.5
                    && (b.x - a.x).abs() >= hud.width() - 1.0),
            "senza la linea dell'orizzonte"
        );
        assert!(find(&shot, "Assetto non disponibile").is_none());
    }

    fn sweep(kind: ThemeKind, scales: &[f32]) {
        let t = tokens(kind);
        for &ppp in scales {
            let ctx = testkit::context(kind, ppp);
            for size in SIZES {
                for (name, st) in statuses() {
                    let case = testkit::case(size, kind, ppp, name);
                    check_page(&ctx, &t, size, &st, &case);
                }
            }
        }
    }

    /// I due temi alle scale 1 e 2, a tutte e due le finestre, in ogni stato.
    #[test]
    fn the_flight_page_draws_clean_in_every_link_state() {
        sweep(ThemeKind::Dark, &[1.0, 2.0]);
        sweep(ThemeKind::Light, &[1.0, 2.0]);
    }

    // Le prove intere (due temi, quattro scale) le fa girare il coordinatore
    // all'unione dei rami, con `cargo test -- --ignored`.
    #[test]
    #[ignore = "lenta: la fa girare il coordinatore all'unione"]
    fn the_flight_page_draws_clean_dark_every_scale() {
        sweep(ThemeKind::Dark, &SCALES);
    }

    #[test]
    #[ignore = "lenta: la fa girare il coordinatore all'unione"]
    fn the_flight_page_draws_clean_light_every_scale() {
        sweep(ThemeKind::Light, &SCALES);
    }

    /// La fascia chiede un quadro al secondo solo mentre conta i secondi della perdita
    /// del collegamento; senza la durata, o senza la riga, nessuno.
    #[test]
    fn the_band_repaints_only_while_counting_the_lost_seconds() {
        let mut st = settled(&shared(LinkState::Lost));
        st.alerts = vec![Alert::LinkLost { secs: Some(4) }];
        let now = SystemTime::now();
        assert_eq!(band_repaint(&st, now), Some(LOST_STEP));
        st.alerts = vec![Alert::LinkLost { secs: None }];
        assert_eq!(band_repaint(&st, now), None);
        assert_eq!(band_repaint(&flying(), now), None);
    }

    /// Un messaggio della scheda scade 30 s dopo l'arrivo senza che arrivi altro: la
    /// fascia chiede un solo quadro per quel momento (poco dopo), non un ridisegno
    /// continuo, e sceglie il più vicino fra la scadenza e il conto dei secondi.
    #[test]
    fn the_band_repaints_once_when_a_board_message_expires() {
        let now = SystemTime::UNIX_EPOCH + Duration::from_secs(1_800_000_000);
        let board = |ago: u64| Alert::BoardText {
            at: now - Duration::from_secs(ago),
            severity: 2,
            text: "messaggio".into(),
        };
        let mut st = flying();
        st.alerts = vec![board(10)];
        let at = band_repaint(&st, now).unwrap_or_default();
        assert!(
            at > Duration::from_secs(20) && at < Duration::from_secs(21),
            "{at:?}"
        );
        // Il più vecchio scade prima: conta il più vicino.
        st.alerts = vec![board(10), board(25)];
        let at = band_repaint(&st, now).unwrap_or_default();
        assert!(
            at > Duration::from_secs(5) && at < Duration::from_secs(6),
            "{at:?}"
        );
        // Col conto dei secondi persi (1 s) vince il conto.
        st.alerts.push(Alert::LinkLost { secs: Some(4) });
        assert_eq!(band_repaint(&st, now), Some(LOST_STEP));
        // Già scaduto (l'orologio è andato avanti): subito un quadro, mai un ritardo
        // negativo.
        st.alerts = vec![board(40)];
        assert_eq!(band_repaint(&st, now), Some(BOARD_SLACK));
        // Senza messaggi, niente.
        st.alerts.clear();
        assert_eq!(band_repaint(&st, now), None);
    }

    #[test]
    fn the_horizon_repaints_only_connected_with_a_fresh_attitude() {
        let stale = Att::Stale {
            age: Duration::from_millis(1440),
        };
        let step = Some(Duration::from_millis(16));
        assert_eq!(horizon_repaint(&with_attitude(&bench(), fresh())), step);
        assert_eq!(horizon_repaint(&with_attitude(&bench(), stale)), None);
        assert_eq!(
            horizon_repaint(&with_attitude(&bench(), Att::Missing)),
            None
        );
        let closed = shared(LinkState::Disconnected);
        assert_eq!(horizon_repaint(&with_attitude(&closed, fresh())), None);
    }

    // ---------------------------------------------------------------------------
    // La mappa nella pagina (task 15), con il servizio delle tessere finto.
    // ---------------------------------------------------------------------------

    /// Collegati, disarmati, mai armati, con la posizione qui e casa 60 m a nord.
    fn placed_on_the_map() -> Status {
        let mut st = settled(&bench());
        st.data.fix = Fix::Live(map::tests::here());
        st.data.home = Some(map::tests::north(60.0));
        st.data.home_distance_m = Some(60.0);
        st.data.home_bearing_deg = Some(0.0);
        st
    }

    /// Un quadro della pagina intera (senza il guscio) su uno schermo di `size`, con
    /// gli eventi dati: l'uscita di egui e dove sono finite le parti.
    pub(super) fn page_frame(
        ctx: &egui::Context,
        t: &Tokens,
        size: Vec2,
        page: &mut Volo,
        st: &Status,
        events: Vec<egui::Event>,
    ) -> (egui::FullOutput, Placed) {
        let id = egui::Id::NULL.with("tempo-prove-pagina");
        let time = ctx.data_mut(|d| {
            let t = d.get_temp::<f64>(id).unwrap_or(0.0) + 1.0 / 60.0;
            d.insert_temp(id, t);
            t
        });
        let mut input = egui::RawInput {
            screen_rect: Some(Rect::from_min_size(Pos2::ZERO, size)),
            time: Some(time),
            events,
            ..Default::default()
        };
        input
            .viewports
            .entry(egui::ViewportId::ROOT)
            .or_default()
            .native_pixels_per_point = Some(testkit::ppp(ctx));
        let mut placed = None;
        let mut out = ctx.run_ui(input, |ui| {
            placed = Some(draw(ui, t, page, st));
            // Come a fine di `GcApp::ui`: il tooltip è uno solo e lo mostra `show_tips`.
            crate::widgets::show_tips(ui.ctx());
        });
        out.textures_delta.clear();
        let placed = placed.unwrap_or_else(|| panic!("pagina non disegnata"));
        (out, placed)
    }

    /// Disegna la pagina finché `done` è vero, al più per `WAIT_LIMIT`.
    fn page_until(
        ctx: &egui::Context,
        t: &Tokens,
        page: &mut Volo,
        st: &Status,
        mut done: impl FnMut(&egui::FullOutput, &Placed, &mut Volo) -> bool,
    ) -> bool {
        let end = Instant::now() + testkit::WAIT_LIMIT;
        while Instant::now() < end {
            let (out, placed) = page_frame(ctx, t, SIZES[1], page, st, Vec::new());
            if done(&out, &placed, page) {
                return true;
            }
            std::thread::sleep(Duration::from_millis(5));
        }
        false
    }

    /// Da disarmati, mai armati, con la posizione: la mappa c'è, con il drone e
    /// senza traccia, a tutte e due le finestre (spec §2.6).
    #[test]
    fn the_map_draws_for_a_disarmed_not_armable_vehicle() {
        let t = tokens(ThemeKind::Dark);
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let st = placed_on_the_map();
        assert_eq!(st.data.armed, Some(false));
        for size in SIZES {
            check_page(&ctx, &t, size, &st, "disarmato, con la posizione");
            let mut page = Volo::new();
            let (out, _) = page_frame(&ctx, &t, size, &mut page, &st, Vec::new());
            assert_eq!(map::tests::drones(&out).len(), 1, "{size:?}");
            assert!(map::tests::tracks(&out, &t).is_empty(), "{size:?}");
        }
    }

    /// Il pulsante «Apri Impostazioni» di Satellite senza chiave porta la pagina
    /// Impostazioni in `Placed::goto`.
    #[test]
    fn the_map_asks_for_the_settings() {
        let t = tokens(ThemeKind::Dark);
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let st = placed_on_the_map();
        let mut page = Volo::new();
        let (out, placed) = page_frame(&ctx, &t, SIZES[1], &mut page, &st, Vec::new());
        assert_eq!(placed.goto, None);
        let at = testkit::shapes(&out.shapes)
            .texts
            .into_iter()
            .find(|d| d.text == map::OPEN_SETTINGS)
            .map(|d| d.rect.center())
            .unwrap_or_else(|| panic!("manca «{}»", map::OPEN_SETTINGS));
        let button = |pressed| egui::Event::PointerButton {
            pos: at,
            button: egui::PointerButton::Primary,
            pressed,
            modifiers: egui::Modifiers::NONE,
        };
        let down = vec![egui::Event::PointerMoved(at), button(true)];
        let (_, first) = page_frame(&ctx, &t, SIZES[1], &mut page, &st, down);
        let (_, second) = page_frame(&ctx, &t, SIZES[1], &mut page, &st, vec![button(false)]);
        assert_eq!(first.goto.or(second.goto), Some("impostazioni"));
    }

    /// Le tessere che arrivano dal servizio si disegnano: quella che contiene il
    /// drone, al suo posto.
    #[test]
    fn the_page_draws_the_tiles_that_arrive() {
        let t = tokens(ThemeKind::Dark);
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let st = placed_on_the_map();
        let server = FakeServer::tiles();
        let mut page = Volo::new();
        page.map = map::MapMemory::with_engine(server.engine());
        let drawn = page_until(&ctx, &t, &mut page, &st, |out, placed, page| {
            let Some(rect) = placed.map else {
                return false;
            };
            let zoom = page.map.state.zoom;
            let Some(&(tile, want)) =
                map::tiles_on_screen(map::tests::here(), zoom, 1.0, rect).first()
            else {
                return false;
            };
            let Some(id) = page
                .map
                .engine()
                .and_then(|e| e.texture(Layer::Streets, tile).map(egui::TextureHandle::id))
            else {
                return false;
            };
            map::tests::images(out)
                .iter()
                .any(|(tex, r)| *tex == id && (r.min - want.min).length() < 0.01)
        });
        assert!(drawn, "la tessera del drone non si disegna");
    }

    /// Con il motore vero e il servizio finto: a zoom 20 e 21 la pagina chiede e disegna solo
    /// tessere del livello 19, ingrandite di ×2 e ×4, e nessuna richiesta parte per i
    /// livelli 20 e 21.
    #[test]
    fn beyond_level_19_the_engine_asks_only_for_level_19() {
        use gc_core::flight::geo::{MAX_TILE_ZOOM, MAX_ZOOM};
        let t = tokens(ThemeKind::Dark);
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let st = placed_on_the_map();
        for zoom in MAX_TILE_ZOOM + 1..=MAX_ZOOM {
            let server = FakeServer::tiles();
            let mut page = Volo::new();
            page.map = map::MapMemory::with_engine(server.engine());
            page.map.state.zoom = zoom;
            let mut wanted = Vec::new();
            let drawn = page_until(&ctx, &t, &mut page, &st, |out, placed, page| {
                let Some(rect) = placed.map else {
                    return false;
                };
                let tiles = map::tiles_on_screen(map::tests::here(), zoom, 1.0, rect);
                wanted = tiles
                    .iter()
                    .map(|(tile, _)| gc_core::flight::tiles::tile_path(Layer::Streets, *tile))
                    .collect();
                let Some(&(tile, want)) = tiles.first() else {
                    return false;
                };
                assert_eq!(tile.z, MAX_TILE_ZOOM, "zoom {zoom}");
                let side = 256.0 * 2f32.powi(i32::from(zoom - MAX_TILE_ZOOM));
                assert!((want.width() - side).abs() < 0.01, "zoom {zoom}: {want:?}");
                let Some(id) = page
                    .map
                    .engine()
                    .and_then(|e| e.texture(Layer::Streets, tile).map(egui::TextureHandle::id))
                else {
                    return false;
                };
                map::tests::images(out)
                    .iter()
                    .any(|(tex, r)| *tex == id && (r.min - want.min).length() < 0.01)
            });
            assert!(
                drawn,
                "zoom {zoom}: la tessera del 19 non si disegna ingrandita"
            );
            // Chiudere la pagina ferma il motore (i suoi thread finiscono): le richieste
            // lette dopo sono tutte quelle partite.
            drop(page);
            let asked = server.asked();
            assert!(!asked.is_empty(), "zoom {zoom}: nessuna richiesta");
            // Il livello di ogni percorso («/z/x/y.png»), chiesto o voluto: mai oltre il 19.
            let level = |path: &str| {
                path.split('/')
                    .nth(1)
                    .and_then(|z| z.parse::<u8>().ok())
                    .unwrap_or(u8::MAX)
            };
            assert!(
                wanted.iter().all(|p| level(p) == MAX_TILE_ZOOM),
                "zoom {zoom}: {wanted:?}"
            );
            for a in &asked {
                assert_eq!(
                    level(&a.path),
                    MAX_TILE_ZOOM,
                    "zoom {zoom}: {} non è del livello 19",
                    a.path
                );
                assert!(
                    wanted.contains(&a.path),
                    "zoom {zoom}: {} non è di una tessera della vista",
                    a.path
                );
            }
        }
    }

    /// Le tessere chieste sono quelle della vista in vigore quando la richiesta
    /// parte: dopo un cambio di vista, nessuna della vista di prima.
    #[test]
    fn the_page_asks_only_for_visible_tiles() {
        let t = tokens(ThemeKind::Dark);
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let st = placed_on_the_map();
        let server = FakeServer::held();
        let mut page = Volo::new();
        page.map = map::MapMemory::with_engine(server.engine());
        let mut rect = None;
        assert!(page_until(&ctx, &t, &mut page, &st, |_, placed, _| {
            rect = placed.map;
            server.holding(2)
        }));
        let rect = rect.unwrap_or_else(|| panic!("senza mappa"));
        let paths = |zoom: u8| -> Vec<String> {
            let size = (f64::from(rect.width()), f64::from(rect.height()));
            gc_core::flight::geo::visible_tiles(map::tests::here(), zoom, size)
                .into_iter()
                .map(|tile| gc_core::flight::tiles::tile_path(Layer::Streets, tile))
                .collect()
        };
        let before = paths(page.map.state.zoom);
        page.map.state.zoom -= 2;
        let after = paths(page.map.state.zoom);
        page_frame(&ctx, &t, SIZES[1], &mut page, &st, Vec::new());
        server.release();
        assert!(page_until(&ctx, &t, &mut page, &st, |_, _, _| server
            .asked()
            .len()
            >= 4
            && server.holding(2)));
        server.open();
        drop(page);
        let asked = server.asked();
        for a in &asked[..2] {
            assert!(
                before.contains(&a.path),
                "{} fuori dalla prima vista",
                a.path
            );
        }
        for a in &asked[2..] {
            assert!(
                after.contains(&a.path),
                "{} fuori dalla vista nuova",
                a.path
            );
        }
    }

    /// Quando la pagina non si disegna più, il motore smette di chiedere: le due
    /// richieste in volo finiscono e nessun'altra parte, con tante tessere ancora da
    /// chiedere. L'istante di «gc-tiles» lo sposta la prova.
    #[test]
    fn leaving_the_page_lets_the_engine_rest() {
        use std::sync::atomic::{AtomicU64, Ordering};
        use std::sync::Arc;
        let t = tokens(ThemeKind::Dark);
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let st = placed_on_the_map();
        let server = FakeServer::held();
        let base = Instant::now();
        let elapsed = Arc::new(AtomicU64::new(0));
        let e = Arc::clone(&elapsed);
        let engine = server.engine_with_mono(Arc::new(move || {
            base + Duration::from_millis(e.load(Ordering::SeqCst))
        }));
        let mut page = Volo::new();
        page.map = map::MapMemory::with_engine(engine);
        assert!(page_until(&ctx, &t, &mut page, &st, |_, _, _| server.holding(1)));
        elapsed.store(130, Ordering::SeqCst);
        assert!(page_until(&ctx, &t, &mut page, &st, |_, _, _| server.holding(2)));
        // La pagina non si disegna più. L'ultimo quadro può arrivare a «gc-tiles» dopo
        // questo passo dell'istante: un messaggio (una chiave qualunque: il finto non
        // la guarda) e il suo stato dicono che «gc-tiles» li ha letti tutti.
        elapsed.store(1_000, Ordering::SeqCst);
        let mut held = page.map.engine().unwrap_or_else(|| panic!("senza motore"));
        let engine = &mut *held;
        let end = Instant::now() + testkit::WAIT_LIMIT;
        let answered = |engine: &mut TileEngine, missing: bool| {
            while engine.key_missing() != missing && Instant::now() < end {
                engine.collect_without_frame();
                std::thread::sleep(Duration::from_millis(5));
            }
            engine.key_missing() == missing
        };
        engine.set_key(Some(crate::tiles::Secret::new("prova".to_owned())), 0);
        assert!(answered(engine, false), "il motore non risponde");
        // Passa l'attesa dell'ultimo quadro (500 ms), poi le due in volo finiscono.
        elapsed.store(2_000, Ordering::SeqCst);
        server.open();
        while engine.collect_without_frame() < 2 && Instant::now() < end {
            std::thread::sleep(Duration::from_millis(5));
        }
        // Un altro messaggio dopo le due risposte chiude il giro che avrebbe fatto
        // partire la terza.
        engine.set_key(None, 0);
        assert!(answered(engine, true), "il motore non risponde");
        // Il motore si ferma e i thread di rete escono solo dopo aver finito ogni
        // lavoro ricevuto: da qui l'elenco del finto non cambia più.
        drop(held);
        drop(page);
        while !server.alone() && Instant::now() < end {
            std::thread::sleep(Duration::from_millis(5));
        }
        assert!(server.alone(), "i thread di rete non escono");
        assert_eq!(server.asked().len(), 2, "{:?}", server.asked());
    }

    /// Senza chiave nessuna tessera Satellite si chiede, anche se la mappa predefinita
    /// (di fabbrica Satellite) la vorrebbe: la mappa passa a Strade.
    #[test]
    fn without_a_key_the_page_asks_nothing_of_esri() {
        let t = tokens(ThemeKind::Dark);
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let st = placed_on_the_map();
        let server = FakeServer::tiles();
        let mut page = Volo::new();
        page.map = map::MapMemory::with_engine(server.engine());
        assert_eq!(page.map.state.layer, Layer::Satellite);
        assert!(page_until(&ctx, &t, &mut page, &st, |_, _, _| !server
            .asked()
            .is_empty()));
        assert_eq!(page.map.state.layer, Layer::Streets);
        let esri = provider(Layer::Satellite).host;
        assert!(server.asked().iter().all(|a| a.host != esri));
    }

    /// Con Strade predefinita Esri non si chiede da soli, nemmeno con una chiave: la
    /// mappa si apre su Strade, e il ritorno a Satellite è una scelta dell'utente.
    #[test]
    fn with_streets_by_default_the_page_never_asks_esri_by_itself() {
        use crate::keystore::{ApiKey, MapKey, MemoryStore};
        use gc_core::flight::prefs::DefaultMap;
        let t = tokens(ThemeKind::Dark);
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let st = placed_on_the_map();
        let server = FakeServer::tiles();
        let tiles = TileSlot::with_engine(server.engine());
        tiles.set_default_map(DefaultMap::Streets);
        let mut page = Volo::new();
        page.map = map::MapMemory::sharing(tiles);
        let mut map_key = MapKey::open(Box::new(MemoryStore::default()));
        map_key
            .save(ApiKey::parse("chiave-di-prova").unwrap_or_else(|_| panic!("formato")))
            .unwrap_or_else(|_| panic!("salvataggio"));
        page.map.sync_key(&ctx, &map_key);
        assert_eq!(page.map.state.layer, Layer::Streets);
        assert!(page_until(&ctx, &t, &mut page, &st, |_, _, _| !server
            .asked()
            .is_empty()));
        // Dopo la prima richiesta altri quadri, il tempo che una richiesta a Esri
        // avrebbe per partire: nessuna.
        let mut more = 0;
        assert!(page_until(&ctx, &t, &mut page, &st, |_, _, _| {
            more += 1;
            more >= 120
        }));
        assert_eq!(page.map.state.layer, Layer::Streets);
        let esri = provider(Layer::Satellite).host;
        let asked = server.asked();
        assert!(asked.len() > 1, "la vista di Strade si chiede: {asked:?}");
        assert!(asked.iter().all(|a| a.host != esri), "{asked:?}");
    }

    /// Il ciclo intero: Esri non risponde, la pagina passa a Strade con la sua nota; Esri
    /// torna, la prova (dopo l'attesa, a tempo finto) lo scopre e la pagina riporta
    /// Satellite da sola, senza nota.
    #[test]
    fn the_page_goes_back_to_satellite_when_esri_answers_again() {
        use crate::keystore::{ApiKey, MapKey, MemoryStore};
        use std::sync::atomic::{AtomicU64, Ordering};
        use std::sync::Arc;
        let t = tokens(ThemeKind::Dark);
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let st = placed_on_the_map();
        let server = FakeServer::esri_mute();
        let base = Instant::now();
        let elapsed = Arc::new(AtomicU64::new(0));
        let clock = Arc::clone(&elapsed);
        let mono = Arc::new(move || base + Duration::from_millis(clock.load(Ordering::SeqCst)));
        let note_shown = |out: &egui::FullOutput| {
            let shot = testkit::shapes(&out.shapes);
            shot.texts.iter().any(|d| {
                d.text
                    .split_whitespace()
                    .eq(map::ESRI_OFFLINE.split_whitespace())
            })
        };
        let mut page = Volo::new();
        page.map = map::MapMemory::with_engine(server.engine_with_mono(mono));
        let mut map_key = MapKey::open(Box::new(MemoryStore::default()));
        map_key
            .save(ApiKey::parse("chiave-di-prova").unwrap_or_else(|_| panic!("formato")))
            .unwrap_or_else(|_| panic!("salvataggio"));
        page.map.sync_key(&ctx, &map_key);
        assert_eq!(page.map.state.layer, Layer::Satellite);
        // Esri tace: tre richieste, poi Strade con la nota.
        assert!(page_until(&ctx, &t, &mut page, &st, |out, _, page| {
            elapsed.fetch_add(130, Ordering::SeqCst);
            page.map.state.layer == Layer::Streets && note_shown(out)
        }));
        // Esri torna, ma la mappa non lo sa finché la prova non lo dice, dopo l'attesa.
        server.esri_back();
        elapsed.fetch_add(31_000, Ordering::SeqCst);
        assert!(page_until(&ctx, &t, &mut page, &st, |out, _, page| {
            elapsed.fetch_add(130, Ordering::SeqCst);
            page.map.state.layer == Layer::Satellite && !note_shown(out)
        }));
    }

    /// Un PC che parte senza rete: Esri e Strade non rispondono dall'inizio. La pagina
    /// non passa mai a Strade con la nota di Esri, nemmeno per un quadro: Strade non ha
    /// mai risposto, quindi non si sa se ha qualcosa da dare; resta Satellite, con le
    /// tessere del disco, e Strade si prova con una tessera finché non risponde.
    #[test]
    fn a_page_without_a_network_never_shows_the_fallback_note() {
        use crate::keystore::{ApiKey, MapKey, MemoryStore};
        use std::sync::atomic::{AtomicU64, Ordering};
        use std::sync::Arc;
        let t = tokens(ThemeKind::Dark);
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let st = placed_on_the_map();
        let server = FakeServer::silent();
        let base = Instant::now();
        let elapsed = Arc::new(AtomicU64::new(0));
        let clock = Arc::clone(&elapsed);
        let mono = Arc::new(move || base + Duration::from_millis(clock.load(Ordering::SeqCst)));
        let note_shown = |out: &egui::FullOutput| {
            let shot = testkit::shapes(&out.shapes);
            shot.texts.iter().any(|d| {
                d.text
                    .split_whitespace()
                    .eq(map::ESRI_OFFLINE.split_whitespace())
            })
        };
        let mut page = Volo::new();
        page.map = map::MapMemory::with_engine(server.engine_with_mono(mono));
        let mut map_key = MapKey::open(Box::new(MemoryStore::default()));
        map_key
            .save(ApiKey::parse("chiave-di-prova").unwrap_or_else(|_| panic!("formato")))
            .unwrap_or_else(|_| panic!("salvataggio"));
        page.map.sync_key(&ctx, &map_key);
        let streets = provider(Layer::Streets).host;
        let tried =
            |server: &FakeServer| server.asked().iter().filter(|a| a.host == streets).count();
        // Tempo finto: ogni quadro ne fa passare 400 ms, finché Strade ha avuto le sue tre
        // richieste a vuoto (ognuna dopo l'attesa di 30 s della tessera).
        let (mut frames, mut with_note) = (0, 0);
        assert!(page_until(&ctx, &t, &mut page, &st, |out, _, page| {
            elapsed.fetch_add(400, Ordering::SeqCst);
            frames += 1;
            with_note += usize::from(note_shown(out));
            assert_eq!(page.map.state.layer, Layer::Satellite, "quadro {frames}");
            tried(&server) >= 3
        }));
        assert_eq!(with_note, 0, "quadri con la nota di Esri, su {frames}");
    }

    /// La schermata di volo non tiene la chiave: dopo averla data al motore, nel suo
    /// stato ci sono solo «c'è» e la versione delle Impostazioni.
    #[test]
    fn the_key_is_not_in_the_flight_page_state() {
        use crate::keystore::{ApiKey, MapKey, MemoryStore};
        const FINTA: &str = "nonunachiave";
        let ctx = egui::Context::default();
        let server = FakeServer::tiles();
        let mut page = Volo::new();
        page.map = map::MapMemory::with_engine(server.engine());
        let mut map_key = MapKey::open(Box::new(MemoryStore::default()));
        map_key
            .save(ApiKey::parse(FINTA).unwrap_or_else(|_| panic!("formato")))
            .unwrap_or_else(|_| panic!("salvataggio"));
        page.map.sync_key(&ctx, &map_key);
        let state = format!("{:?}", page.map);
        assert!(!state.contains(FINTA), "{state}");
        // Neanche una chiave dentro un tipo dal `Debug` mascherato (`ApiKey`, `Secret`).
        for masked in ["ApiKey", "‹chiave›", "nascosta", "Secret"] {
            assert!(!state.contains(masked), "{masked} in {state}");
        }
        assert!(state.contains("key_present: true"), "{state}");
        assert!(
            state.contains(&format!("given: Some(Some((true, {})))", map_key.version())),
            "{state}"
        );
    }

    /// La pagina con le preferenze `prefs`, in memoria (mai la cartella dell'utente).
    pub(super) fn with_prefs(prefs: FlightPrefs) -> Volo {
        let mut p = prefs::Prefs::open(None);
        p.current = prefs;
        Volo::with_prefs(p, TileSlot::program())
    }

    /// Gli avvisi di `st` rifatti dal core sui suoi dati, come in `status`.
    fn with_core_alerts(mut st: Status) -> Status {
        let texts = std::collections::VecDeque::new();
        st.alerts = flight_alerts(&st.data, &st.params, &texts, SystemTime::now());
        st
    }

    /// Le soglie lette dalla scheda, valide.
    pub(super) fn read_params() -> FlightParams {
        FlightParams {
            battery_read: true,
            batt_low_volt: Some(10.5),
            batt_crt_volt: Some(10.0),
            fs_ekf_thresh: Some(0.8),
            ..FlightParams::default()
        }
    }

    /// In volo con tutti i dati: assetto fresco, posizione, casa, fix 3D, EKF ok,
    /// soglie lette, nessun avviso.
    pub(super) fn flying() -> Status {
        let mut st = with_attitude(&bench(), fresh());
        st.params = read_params();
        st.data.armed = Some(true);
        st.data.armed_for = Some(Duration::from_secs(263));
        st.data.fix = Fix::Live(map::tests::here());
        st.data.home = Some(map::tests::north(60.0));
        st.data.home_distance_m = Some(60.0);
        st.data.home_bearing_deg = Some(0.0);
        st.data.gps = Some((3, Some(14)));
        st.data.volt = Some(12.34);
        st.data.ground_speed = Some(4.2);
        st.data.rel_alt = Some(25.0);
        st.data.climb = Some(0.4);
        st.data.ekf = EkfVerdict::Ok;
        with_core_alerts(st)
    }

    /// Sei avvisi insieme, con i testi più larghi di ogni riga: tre righe e «Altri
    /// avvisi».
    fn six_alerts() -> Status {
        let mut st = flying();
        st.data.system_status = Some(6);
        st.data.attitude = Att::Stale {
            age: Duration::from_millis(2900),
        };
        st.data.rc_unhealthy = true;
        st.data.ekf = EkfVerdict::Fault {
            which: Variance::PosHoriz,
        };
        st.data.volt = Some(88.88);
        st.data.battery_unhealthy = true;
        st.data.gps_glitch = true;
        st.data.gps = Some((1, Some(0)));
        st.params.batt_crt_volt = Some(99.9);
        with_core_alerts(st)
    }

    /// Gli stati della pagina del task 16 (brief, passo 1), oltre a quelli di
    /// `statuses`: ognuno con gli avvisi che il core gli dà.
    fn alert_states() -> Vec<(&'static str, Status)> {
        let mut lost = settled(&shared(LinkState::Lost));
        lost.data.fix = Fix::Last {
            at: map::tests::here(),
            wall: SystemTime::now(),
            age: Duration::from_secs(12),
        };
        let lost = with_core_alerts(lost);
        let mut unread = with_attitude(&bench(), fresh());
        unread.data.ekf = EkfVerdict::NoVerdict { worst: 0.07 };
        unread.data.volt = Some(11.2);
        let unread = with_core_alerts(unread);
        let mut wide = six_alerts();
        wide.vehicle = settled(&widest()).vehicle;
        vec![
            (
                "(a) nessun collegamento",
                settled(&shared(LinkState::Disconnected)),
            ),
            (
                "(b) al banco, senza fix, non armabile",
                with_core_alerts(settled(&bench())),
            ),
            ("(c) in volo con tutti i dati", flying()),
            (
                "(d) assetto fermo",
                with_core_alerts(with_attitude(
                    &bench(),
                    Att::Stale {
                        age: Duration::from_millis(1440),
                    },
                )),
            ),
            ("(e) collegamento perso, ultima posizione nota", lost),
            ("(f) sei avvisi insieme", six_alerts()),
            ("(g) parametri non letti", unread),
            ("(k) i valori più larghi", wide),
        ]
    }

    /// Le preferenze dei divisori provate: le misure iniziali, i divisori ai minimi
    /// (colonna sinistra 240, HUD 140) e ai massimi (colonna destra 540, strumenti
    /// 216), più lo zoom salvato con Satellite predefinita senza chiave (stato h: la
    /// mappa passa a Strade con la sua nota).
    fn split_prefs() -> Vec<(&'static str, FlightPrefs)> {
        let at = |map_w, hud_h| FlightPrefs {
            map_w: Some(map_w),
            hud_h: Some(hud_h),
            ..FlightPrefs::default()
        };
        vec![
            ("divisori iniziali", FlightPrefs::default()),
            ("divisori al minimo", at(0.01, 0.01)),
            ("divisori al massimo", at(1.0, 1.0)),
            (
                "(h) Satellite senza chiave",
                FlightPrefs {
                    zoom: 12,
                    ..FlightPrefs::default()
                },
            ),
        ]
    }

    fn sweep_alerts(kind: ThemeKind, scales: &[f32]) {
        let t = tokens(kind);
        for &ppp in scales {
            let ctx = testkit::context(kind, ppp);
            for size in SIZES {
                for (name, st) in alert_states() {
                    for (split, prefs) in split_prefs() {
                        let case = testkit::case(size, kind, ppp, &format!("{name}, {split}"));
                        let placed = check_page_with(&ctx, &t, size, &st, &case, prefs);
                        // Alla finestra minima, anche con sei avvisi, la cornice c'è
                        // con tutti gli strumenti.
                        framed(&placed, &case);
                    }
                }
            }
        }
    }

    /// Ogni stato della pagina (a-k, brief del task 16) con i divisori al minimo,
    /// iniziali e al massimo: `check_overlay` sulla pagina, le regole di ogni parte,
    /// la fascia sopra la cornice senza toccarla, la riga di stato intera sopra la
    /// mappa, nessuno scorrimento. I due temi alle scale 1 e 2; le altre scale le
    /// prove lente qui sotto. Gli stati (i) mappa non in linea e (j) chiave rifiutata
    /// sono della mappa, con le sue prove (`map::tests`, task 15).
    #[test]
    fn every_state_of_the_page_draws_clean() {
        sweep_alerts(ThemeKind::Dark, &[1.0, 2.0]);
        sweep_alerts(ThemeKind::Light, &[1.0, 2.0]);
    }

    #[test]
    #[ignore = "lenta: la fa girare il coordinatore all'unione"]
    fn every_state_of_the_page_draws_clean_every_scale() {
        sweep_alerts(ThemeKind::Dark, &SCALES);
        sweep_alerts(ThemeKind::Light, &SCALES);
    }

    /// La pagina in `prefs`, con o senza la nota delle preferenze illeggibili.
    fn with_note(note: bool) -> Volo {
        let mut p = if note {
            prefs::Prefs::unreadable()
        } else {
            prefs::Prefs::open(None)
        };
        p.current = FlightPrefs::default();
        Volo::with_prefs(p, TileSlot::program())
    }

    /// Una pagina di `w` × `h` (area del guscio): qualunque altezza dalla minima del
    /// guscio (168) in su. O la cornice con tutte le sue parti, gli strumenti interi
    /// se ci sono, oppure la riga «Finestra troppo piccola» a parole: mai testo
    /// tagliato, sovrapposto o fuori dalla pagina.
    fn check_height(
        ctx: &egui::Context,
        t: &Tokens,
        w: f32,
        h: f32,
        st: &Status,
        case: &str,
        note: bool,
    ) {
        let size = window_for(w, h);
        let mut page = with_note(note);
        let mut placed = None;
        let shot = testkit::draw_fixed(ctx, size, Chrome::FLIGHT, |ui| {
            placed = Some(draw(ui, t, &mut page, st));
        });
        let placed = placed.unwrap_or_else(|| panic!("{case}: pagina non disegnata"));
        assert_eq!(shot.area.size(), vec2(w, h), "{case}: area");
        if placed.parts.is_some() {
            check_whole(&shot, &placed, case);
            check_status_part(&shot, t, st, &placed, case);
            check_map_part(&shot, &placed, case);
            check_hud_part(&shot, &placed, case);
            check_gauges_part(&shot, &placed, case);
        } else {
            testkit::check_overlay(&shot, case);
            assert!(
                shot.height <= shot.area.height() + 0.5,
                "{case}: la pagina scorre"
            );
            check_band(&shot, &placed, case);
            let line = too_small_text(placed.area);
            let d = find(&shot, &line).unwrap_or_else(|| panic!("{case}: {:?}", texts(&shot)));
            assert!(
                shot.area.contains_rect(d.rect),
                "{case}: riga fuori dalla pagina"
            );
        }
    }

    /// Spazzata dell'altezza della pagina, a passi di 1 px da 168 a 700, a tutte e due
    /// le larghezze, con gli stati (f) sei avvisi e (k) i valori più larghi, con e
    /// senza la nota delle preferenze illeggibili (stato l).
    fn sweep_heights(kind: ThemeKind, scales: &[f32]) {
        let t = tokens(kind);
        let states: Vec<_> = alert_states()
            .into_iter()
            .filter(|(name, _)| name.starts_with("(f)") || name.starts_with("(k)"))
            .collect();
        for &ppp in scales {
            let ctx = testkit::context(kind, ppp);
            for w in [908.0, 1268.0] {
                for h in 168..=700 {
                    for (name, st) in &states {
                        for note in [false, true] {
                            let case = format!("{w}x{h} {kind:?} x{ppp} {name} nota {note}");
                            check_height(&ctx, &t, w, h as f32, st, &case, note);
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn every_page_height_draws_clean() {
        sweep_heights(ThemeKind::Dark, &[1.0]);
    }

    #[test]
    #[ignore = "lenta: la fa girare il coordinatore all'unione"]
    fn every_page_height_draws_clean_every_scale() {
        sweep_heights(ThemeKind::Dark, &SCALES);
        sweep_heights(ThemeKind::Light, &SCALES);
    }

    /// La pagina non scorre in nessuno stato, nemmeno con la fascia più alta e i
    /// divisori ai limiti: quello che `draw` occupa è l'area della pagina.
    #[test]
    fn the_page_never_scrolls() {
        let t = tokens(ThemeKind::Dark);
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        for size in SIZES {
            for (name, st) in alert_states() {
                for (split, prefs) in split_prefs() {
                    let mut page = with_prefs(prefs);
                    let shot = testkit::draw_fixed(&ctx, size, Chrome::FLIGHT, |ui| {
                        draw(ui, &t, &mut page, &st);
                    });
                    assert!(
                        shot.height <= shot.area.height() + 0.5,
                        "{size:?} {name} {split}: {} su {}",
                        shot.height,
                        shot.area.height()
                    );
                }
            }
        }
    }

    /// Il valore «EKF» della riga di stato in ognuno dei cinque casi, e il più largo
    /// insieme ai valori più larghi degli altri: la riga di stato con le regole dei
    /// pannelli e la pagina con `check_overlay`, alle due finestre, nei due temi, alle
    /// scale 1 e 2; il valore intero, che va a capo, sopra la mappa.
    #[test]
    fn every_ekf_value_draws_clean() {
        let verdicts = [
            EkfVerdict::Missing,
            EkfVerdict::Ok,
            EkfVerdict::NoVerdict { worst: 0.07 },
            EkfVerdict::Over {
                which: Variance::Compass,
                value: 0.9,
                threshold: 0.8,
            },
            EkfVerdict::Fault {
                which: Variance::PosHoriz,
            },
        ];
        for kind in [ThemeKind::Dark, ThemeKind::Light] {
            let t = tokens(kind);
            for ppp in [1.0, 2.0] {
                let ctx = testkit::context(kind, ppp);
                for size in SIZES {
                    for (i, v) in verdicts.iter().enumerate() {
                        let base = if i == 4 { widest() } else { bench() };
                        let mut st = with_attitude(&base, fresh());
                        st.data.ekf = *v;
                        let st = with_core_alerts(st);
                        let (_, _, word) = alerts::ekf_value(&t, &st.data.link, v);
                        let case = testkit::case(size, kind, ppp, &word);
                        check_page(&ctx, &t, size, &st, &case);
                    }
                }
            }
        }
    }

    /// `draw` si chiama con uno `Status` costruito a mano, senza `Gcs` né stato
    /// condiviso: il disegno non può mandare comandi.
    #[test]
    fn the_draw_function_has_no_gcs() {
        let t = tokens(ThemeKind::Dark);
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let st = Status {
            link: LinkState::Connected,
            vehicle: None,
            data: flying().data,
            params: read_params(),
            rail_settled: true,
            simulated: false,
            alerts: vec![Alert::GpsGlitch],
            feed: training::Feed::idle(Instant::now()),
            screen: actions::Screen::unknown(PILOT_STARTING),
            pad: std::sync::Arc::default(),
            pad_live: None,
            unmodelled: Vec::new(),
        };
        let placed = check_page(&ctx, &t, SIZES[1], &st, "a mano");
        assert!(placed.strip.height() > 0.0);
    }

    /// Tre valori che il finto non modella, dai parametri: il tetto della riga.
    fn unmodelled() -> Vec<NotModelled> {
        let params: std::collections::HashMap<String, f32> = [
            ("FS_THR_ENABLE", 5.0),
            ("FS_EKF_ACTION", 2.0),
            ("BATT_FS_LOW_ACT", 7.0),
        ]
        .into_iter()
        .map(|(n, v)| (n.to_string(), v))
        .collect();
        let list = not_modelled(&params);
        assert_eq!(list.len(), 3, "{list:?}");
        list
    }

    /// I valori che il finto non modella con la scheda configurata del simulatore, quella
    /// che l'app avvia davvero: la riga «Il finto non modella» che ne viene.
    fn configured_unmodelled() -> Vec<NotModelled> {
        let params: std::collections::HashMap<String, f32> =
            gc_core::sim::simulator_board(gc_core::sim::SimBoard::Configured)
                .into_iter()
                .collect();
        not_modelled(&params)
    }

    /// Task 32: il riquadro «Azioni di volo» sta sotto gli strumenti alle due finestre,
    /// nei due temi, alle scale 1 e 2, con e senza simulatore, anche con tutti gli avvisi
    /// alla finestra minima (la fascia dei messaggi è fissa e lo lascia: 474 px alla cornice). Con il simulatore cede
    /// prima la sua parte: alla finestra di partenza le caselle dei guasti, alla minima il
    /// menu o niente, mai la parte del drone. Nessuna finestra «Volo finto».
    #[test]
    fn the_actions_sit_below_the_gauges_and_cede_in_order() {
        for kind in [ThemeKind::Dark, ThemeKind::Light] {
            let t = tokens(kind);
            for ppp in [1.0, 2.0] {
                let ctx = testkit::context(kind, ppp);
                let mut cases: Vec<(&str, Status)> = alert_states()
                    .into_iter()
                    .filter(|(name, _)| name.contains("sei avvisi"))
                    .collect();
                cases.push(("in volo", flying()));
                // Senza modi (il pilota non ancora partito), con quelli predefiniti del
                // joypad e con tutti (task 36: la riga dei modi più larga).
                let all: Vec<FlightMode> = FlightMode::ALL
                    .into_iter()
                    .filter(|m| *m != FlightMode::Land)
                    .collect();
                let modes = [Vec::new(), joypad_modes(), all];
                for ((name, st), modes) in cases
                    .into_iter()
                    .flat_map(|c| modes.clone().into_iter().map(move |m| (c.clone(), m)))
                {
                    for (simulated, fake) in [(false, false), (true, false), (true, true)] {
                        let mut st = Status {
                            simulated,
                            unmodelled: if fake { unmodelled() } else { Vec::new() },
                            ..st.clone()
                        };
                        st.screen.modes = modes.clone();
                        for size in SIZES {
                            let case = testkit::case(
                                size,
                                kind,
                                ppp,
                                &format!(
                                    "{name}, sim {simulated}, non modellati {fake}, {} modi",
                                    modes.len()
                                ),
                            );
                            let mut page = Volo::new();
                            let mut placed = None;
                            let shot = testkit::draw_fixed(&ctx, size, Chrome::FLIGHT, |ui| {
                                placed = Some(draw(ui, &t, &mut page, &st));
                            });
                            let placed = placed.unwrap_or_else(|| panic!("{case}: niente"));
                            assert!(placed.actions.is_some(), "{case}: manca il riquadro");
                            check_whole(&shot, &placed, &case);
                            let has = |w: &str| shot.texts.iter().any(|d| d.text == w);
                            assert!(!has("Volo finto"), "{case}: la finestra di prima");
                            if simulated && size == SIZES[1] && name == "in volo" {
                                assert!(has(simpanel::NOTE), "{case}: la frase del simulatore");
                                assert!(
                                    has(&actions::faults_label(0)),
                                    "{case}: il menu dei guasti"
                                );
                            }
                            if !simulated {
                                assert!(!has(simpanel::NOTE), "{case}: la frase del simulatore");
                            }
                            let said = shot
                                .texts
                                .iter()
                                .any(|d| d.text.starts_with(actions::UNMODELLED));
                            if fake && size == SIZES[1] && name == "in volo" {
                                assert!(said, "{case}: la riga dei valori non modellati");
                            }
                            if !fake {
                                assert!(!said, "{case}: la riga senza valori");
                            }
                        }
                    }
                }
            }
        }
    }

    /// La riga dell'attivazione nei tre stati del joypad scelto: non attivato e attivato per
    /// la prova al banco la offrono, attivato per il volo no; senza un joypad scelto non
    /// c'è. Il passaggio fermato va nella riga.
    #[test]
    fn the_quick_row_follows_the_activation() {
        use gc_core::pilot::Activation;
        let mut p = crate::banner::tests::quiet();
        p.activation = None;
        p.activate_blocker = None;
        assert!(matches!(
            screen_of(&p, true, None).quick,
            Some(actions::Quick {
                offer: Offer::Activate { .. },
                stopped: None
            })
        ));
        assert_eq!(
            screen_of(&p, false, None).quick,
            None,
            "nessun joypad scelto"
        );
        p.activation = Some(Activation::Bench);
        let q = screen_of(&p, true, Some("Passaggio fermato: x".into())).quick;
        assert!(matches!(
            q,
            Some(actions::Quick {
                offer: Offer::Switch { .. },
                stopped: Some(_)
            })
        ));
        p.activation = Some(Activation::Flight);
        assert_eq!(
            screen_of(&p, true, None).quick,
            None,
            "attivato per il volo"
        );
    }

    /// Il pulsante della riga premuto: non attivato manda l'attivazione per il volo (una,
    /// anche con il doppio clic), al banco il passaggio («Disattiva» e poi, visto spento,
    /// l'attivazione); spento non manda niente; con un effetto da confermare non manda
    /// niente e porta alla pagina Joypad → Volo.
    #[test]
    fn the_quick_press_sends_what_the_joypad_page_sends() {
        use gc_core::pilot::{Activation, Intent};
        let mut off = crate::banner::tests::quiet();
        off.activation = None;
        off.activate_blocker = None;
        off.activate_effect = None;
        let press = |a: &mut Activator, s: &PilotStatus, now: f64, frame: u64| {
            let mut sent = Vec::new();
            let open = quick_press(a, s, now, frame, &mut |i| sent.push(i));
            (open, sent)
        };
        let mut a = Activator::default();
        assert_eq!(
            press(&mut a, &off, 0.0, 1),
            (false, vec![Intent::Activate(Activation::Flight, None)])
        );
        assert_eq!(press(&mut a, &off, 0.1, 2), (false, vec![]), "doppio clic");
        let mut blocked = off.clone();
        blocked.activate_blocker = Some(gc_core::pilot::safety::PAD_NOT_ALIVE.into());
        assert_eq!(
            press(&mut Activator::default(), &blocked, 0.0, 1),
            (false, vec![])
        );
        let mut effect = off.clone();
        effect.activate_effect = Some(crate::pages::joypad::flight::tests::EFFECT);
        assert_eq!(
            press(&mut Activator::default(), &effect, 0.0, 1),
            (true, vec![])
        );
        let mut bench = off.clone();
        bench.activation = Some(Activation::Bench);
        bench.activate_blocker = Some(gc_core::pilot::safety::ALREADY_ACTIVE.into());
        bench.deactivate_blocker = None;
        let mut a = Activator::default();
        assert_eq!(
            press(&mut a, &bench, 0.0, 1),
            (false, vec![Intent::Deactivate])
        );
        let mut sent = Vec::new();
        a.step(&off, 0.1, 2, &mut |i| sent.push(i));
        assert_eq!(sent, [Intent::Activate(Activation::Flight, None)]);
        let mut flight = off.clone();
        flight.activation = Some(Activation::Flight);
        assert_eq!(
            press(&mut Activator::default(), &flight, 0.0, 1),
            (false, vec![])
        );
    }

    /// Lavoro 1 del giro del 08/12 (richiesta del proprietario): la riga dell'attivazione
    /// nella pagina intera a 1000 × 640 e 1360 × 860, nei due temi e a due scale, con il
    /// simulatore e senza: nessun testo tagliato o sovrapposto, e «Disarma» sta nello stesso
    /// posto che senza la riga. A 1360 × 860 la riga c'è, con il simulatore insieme alla sua
    /// parte (con la griglia 4 + 4 i quadranti vogliono meno altezza: con la 3 + 3, misurato,
    /// le due non ci stavano insieme e la riga cedeva, m2-6); a 1000 × 640 la
    /// cornice minima lascia al riquadro 98 px, quanti ne vuole la sua forma più bassa, la
    /// riga cede e i motivi dicono dove si attiva (I-2: «Joypad» nel riquadro).
    #[test]
    fn the_quick_row_fits_the_page_and_leaves_disarm_in_place() {
        for kind in [ThemeKind::Dark, ThemeKind::Light] {
            let t = tokens(kind);
            for ppp in [1.0, 2.0] {
                let ctx = testkit::context(kind, ppp);
                for size in SIZES {
                    for simulated in [false, true] {
                        for (name, q, _) in actions::tests::quick_cases() {
                            let case =
                                testkit::case(size, kind, ppp, &format!("{name}, sim {simulated}"));
                            let mut st = Status {
                                simulated,
                                ..flying()
                            };
                            st.screen.modes = joypad_modes();
                            // Lo stato vero con la riga: non attivato per il volo.
                            let not_flying = gc_core::pilot::safety::SCREEN_NOT_FLYING;
                            st.screen.arm_blocker = Some(not_flying.into());
                            st.screen.takeoff_blocker = Some(not_flying.into());
                            st.screen.mode_blocker = Some(not_flying.into());
                            st.screen.bench = matches!(q.offer, Offer::Switch { .. });
                            let disarm_of = |st: &Status| {
                                let mut page = Volo::new();
                                let mut placed = None;
                                let shot = testkit::draw_fixed(&ctx, size, Chrome::FLIGHT, |ui| {
                                    placed = Some(draw(ui, &t, &mut page, st));
                                });
                                let placed = placed.unwrap_or_else(|| panic!("{case}: niente"));
                                check_whole(&shot, &placed, &case);
                                let disarm = shot
                                    .texts
                                    .iter()
                                    .find(|d| d.text == actions::DISARM)
                                    .map(|d| d.rect)
                                    .unwrap_or_else(|| panic!("{case}: manca Disarma"));
                                (shot, disarm, placed.actions)
                            };
                            let (_, before, _) = disarm_of(&st);
                            st.screen.quick = Some(q.clone());
                            let (shot, after, panel) = disarm_of(&st);
                            assert_eq!(before, after, "{case}: Disarma si sposta");
                            let has = |w: &str| shot.texts.iter().any(|d| d.text == w);
                            let label = actions::quick_label(&q.offer);
                            let panel = panel.unwrap_or_else(|| panic!("{case}: riquadro"));
                            let there = shot
                                .texts
                                .iter()
                                .any(|d| panel.contains_rect(d.rect) && d.text.contains("Joypad"));
                            if size == SIZES[0] {
                                assert!(!has(label), "{case}: «{label}»");
                                assert!(there, "{case}: manca il rimando «Joypad … → Volo»");
                            } else {
                                assert!(has(label), "{case}: «{label}»");
                                if simulated {
                                    assert!(has(simpanel::NOTE), "{case}: la parte del simulatore");
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    /// Task 36 (richiesta del proprietario: «fai gli strumenti più vicini, dimensione
    /// lasciala invariata»; giri 1 e 2) e la fascia fissa dei messaggi (04/12): gli
    /// strumenti sono a `GAUGE_GAP` (8 px) fra loro in orizzontale e in verticale e dal
    /// riquadro delle azioni, e il riquadro c'è sempre. I quadranti a 1360 × 860, con la
    /// griglia 4 + 4 (09/12): senza simulatore larghi quanto la cella li lascia, 113 px; con il
    /// simulatore, che tiene la sua parte e la riga dell'attivazione, 101,5 (con la 3 + 3
    /// erano 146 e 133,5); a 1000 × 640 compatti come allora. Negli
    /// strumenti non resta vuoto quando l'HUD è sopra il minimo, e l'HUD non scende mai sotto
    /// il suo minimo (140).
    /// Richiesta del proprietario del 09/12, dalla finestra grande (1720 × 1392): gli
    /// strumenti prendono solo l'altezza che vogliono (`gauges_want`, nessun vuoto sopra e
    /// sotto i quadranti), lo spazio che avanza va all'HUD, oltre il suo 16:9, e la fascia dei
    /// messaggi ha `STRIP_LINES_MAX` righe, con più messaggi interi che a 1360 × 860. Nei due
    /// temi, a scala 1 e 2 (a scala 2 la pagina è più bassa in punti e la fascia più corta),
    /// con sei avvisi: nessun testo tagliato o sovrapposto.
    #[test]
    fn a_tall_window_gives_its_room_to_the_hud_and_the_messages() {
        let big = vec2(1720.0, 1392.0);
        for kind in [ThemeKind::Dark, ThemeKind::Light] {
            let t = tokens(kind);
            for ppp in [1.0, 2.0] {
                let ctx = testkit::context(kind, ppp);
                let shown = |size: Vec2| {
                    let st = six_alerts();
                    let mut page = Volo::new();
                    let mut placed = None;
                    let mut lines = 0;
                    let shot = testkit::draw_fixed(&ctx, size, Chrome::FLIGHT, |ui| {
                        let p = draw(ui, &t, &mut page, &st);
                        lines = alerts::strip_lines(ui, p.strip.bottom() - p.area.top());
                        placed = Some(p);
                    });
                    let case = testkit::case(size, kind, ppp, "sei avvisi");
                    let placed = placed.unwrap_or_else(|| panic!("{case}: niente"));
                    check_whole(&shot, &placed, &case);
                    let in_strip = shot
                        .texts
                        .iter()
                        .filter(|d| placed.strip.contains_rect(d.rect))
                        .count();
                    (placed, page.gauges_want, lines, in_strip, case)
                };
                let (placed, want, lines, many, case) = shown(big);
                let (_, _, two, few, _) = shown(SIZES[1]);
                let p = placed
                    .parts
                    .unwrap_or_else(|| panic!("{case}: senza cornice"));
                assert!(
                    (p.gauges.height() - want).abs() < 0.5,
                    "{case}: strumenti {} contro {want}",
                    p.gauges.height()
                );
                assert!(
                    p.hud.height() > p.hud.width() * 9.0 / 16.0,
                    "{case}: HUD {:?}",
                    p.hud
                );
                assert_eq!(two, alerts::STRIP_LINES, "{case}");
                if ppp == 1.0 {
                    assert_eq!(lines, alerts::STRIP_LINES_MAX, "{case}");
                    assert!(many > few, "{case}: {many} testi nella fascia contro {few}");
                }
            }
        }
    }

    #[test]
    fn the_gauges_sit_closer_and_keep_their_dials() {
        const { assert!(layout::GAUGE_GAP < GAP) };
        let t = tokens(ThemeKind::Dark);
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        // Il lato dei quadranti (minimo e massimo ammessi), `None` per la forma compatta. Con
        // quattro colonne il lato lo dà la larghezza della cella (colonna di 540 px: 113), e
        // l'altezza che resta va all'HUD; con il simulatore il riquadro più alto lo porta a 101,5.
        let before = [
            (SIZES[1], false, Some((113.0, 113.0)), 140.0),
            (SIZES[1], true, Some((101.0, 113.0)), 140.0),
            (SIZES[0], false, None, 140.0),
            (SIZES[0], true, None, 140.0),
        ];
        for (size, simulated, master, hud_before) in before {
            let mut st = Status {
                simulated,
                // Col simulatore, la scheda configurata e la sua riga «non modella».
                unmodelled: if simulated {
                    configured_unmodelled()
                } else {
                    Vec::new()
                },
                ..flying()
            };
            st.screen.modes = joypad_modes();
            let mut page = Volo::new();
            let mut placed = None;
            let mut side = None;
            let mut want = f32::NAN;
            testkit::draw_fixed(&ctx, size, Chrome::FLIGHT, |ui| {
                let p = draw(ui, &t, &mut page, &st);
                side = p.parts.and_then(|q| gauges::dial_side(ui, q.gauges));
                want = page.gauges_want;
                placed = Some(p);
            });
            let case = format!("{size:?}, simulatore {simulated}");
            let placed = placed.unwrap_or_else(|| panic!("{case}: niente"));
            let p = placed
                .parts
                .unwrap_or_else(|| panic!("{case}: senza cornice"));
            let at = placed
                .actions
                .unwrap_or_else(|| panic!("{case}: senza riquadro"));
            match master {
                Some((lo, hi)) => {
                    let s = side.unwrap_or_else(|| panic!("{case}: quadranti compatti"));
                    assert!(
                        s >= lo - 0.5 && s <= hi + 0.5,
                        "{case}: quadranti di {s} px, fra {lo} e {hi}"
                    );
                }
                None => assert_eq!(side, None, "{case}"),
            }
            assert!(
                p.hud.height() >= hud_before - 0.5,
                "{case}: HUD {}",
                p.hud.height()
            );
            // Nessun vuoto negli strumenti con l'HUD sopra il minimo: hanno l'altezza dei loro
            // quadranti, o della forma compatta, e il resto è dell'HUD.
            assert!(
                p.hud.height() <= layout::HUD_MIN + 0.5 || (p.gauges.height() - want).abs() < 0.5,
                "{case}: strumenti {} contro {want}",
                p.gauges.height()
            );
            let cells =
                layout::gauge_cells(boxed(p.gauges)).unwrap_or_else(|| panic!("{case}: celle"));
            let close = |a: f32, b: f32| (a - b).abs() < 0.01;
            let cols = layout::GAUGE_COLS;
            for row in [0, cols] {
                for i in row..row + cols - 1 {
                    let gap = cells[i + 1].x - cells[i].right();
                    assert!(close(gap, layout::GAUGE_GAP), "{case}: {i} {gap}");
                }
            }
            for i in 0..cols {
                let gap = cells[i + cols].y - cells[i].bottom();
                assert!(close(gap, layout::GAUGE_GAP), "{case}: {i} {gap}");
            }
            assert!(
                close(at.top() - p.gauges.bottom(), layout::GAUGE_GAP),
                "{case}: riquadro"
            );
        }
    }

    /// I modi dei pulsanti predefiniti del joypad.
    fn joypad_modes() -> Vec<FlightMode> {
        gc_core::pilot::config::PadConfig::defaults("g", "n")
            .buttons
            .screen_modes()
    }

    /// Nessun riquadro «In sviluppo» torna, in nessuno stato: né la pastiglia né le
    /// righe dei riquadri (spec §2.7).
    #[test]
    fn no_in_development_panel_is_left() {
        let lines = [
            "Mappa con la posizione del drone, casa e traccia",
            "HUD: orizzonte artificiale, rotta, quota e velocità",
            "Strumenti: Comando motori, Velocità al suolo, Quota sopra casa, Rotta, \
             Variometro, Energia",
        ];
        let t = tokens(ThemeKind::Dark);
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        for (name, st) in alert_states().into_iter().chain(statuses()) {
            let mut page = Volo::new();
            let shot = testkit::draw_fixed(&ctx, SIZES[0], Chrome::FLIGHT, |ui| {
                draw(ui, &t, &mut page, &st);
            });
            assert!(
                find(&shot, &IN_DEVELOPMENT.to_uppercase()).is_none()
                    && find(&shot, IN_DEVELOPMENT).is_none(),
                "{name}"
            );
            for line in lines {
                assert!(find(&shot, line).is_none(), "{name}: «{line}»");
            }
        }
    }

    /// Gli avvisi del core arrivano nella fascia fissa in fondo: il più grave si legge
    /// intero, gli altri si contano con la gravità peggiore fra loro; senza avvisi la
    /// fascia c'è e lo dice a parole.
    #[test]
    fn the_band_shows_the_core_alerts() {
        let t = tokens(ThemeKind::Dark);
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let st = six_alerts();
        assert!(st.alerts.len() >= 6, "{:?}", st.alerts);
        let mut page = Volo::new();
        let mut placed = None;
        let shot = testkit::draw_fixed(&ctx, SIZES[1], Chrome::FLIGHT, |ui| {
            placed = Some(draw(ui, &t, &mut page, &st));
        });
        let placed = placed.unwrap_or_else(|| panic!("pagina non disegnata"));
        let first = alerts::alert_text(&Alert::Emergency);
        let d = find(&shot, &first).unwrap_or_else(|| panic!("manca «{first}»"));
        assert!(placed.strip.contains_rect(d.rect), "{first}");
        assert!(
            shot.texts.iter().any(|d| placed.strip.contains_rect(d.rect)
                && d.text.starts_with('+')
                && d.text.contains("peggiore: ")),
            "manca il contatore: {:?}",
            texts(&shot)
        );
        let calm = flying();
        assert!(calm.alerts.is_empty(), "{:?}", calm.alerts);
        let mut page = Volo::new();
        let mut placed = None;
        let shot = testkit::draw_fixed(&ctx, SIZES[1], Chrome::FLIGHT, |ui| {
            placed = Some(draw(ui, &t, &mut page, &calm));
        });
        let placed = placed.unwrap_or_else(|| panic!("pagina non disegnata"));
        assert!(
            find(&shot, alerts::NO_MESSAGES).is_some(),
            "{:?}",
            texts(&shot)
        );
        assert!(placed.strip.height() > 0.0);
    }

    /// Alla finestra minima la cornice che resta sopra la fascia fissa dei messaggi ha
    /// sempre i 474 px di HUD (140), divisore (14), strumenti (216), `GAUGE_GAP` e parte del
    /// drone del riquadro «Azioni di volo» (96), a ogni scala: l'altezza di una riga di
    /// testo segue i pixel veri, e un cambio di carattere deve farlo vedere qui.
    #[test]
    fn the_frame_keeps_its_474_px_at_every_scale() {
        let t = tokens(ThemeKind::Dark);
        let floor = layout::FRAME_MIN_H + layout::GAUGE_GAP + actions::REAL_MIN_H;
        assert_eq!(floor, 474.0);
        for ppp in SCALES {
            let ctx = testkit::context(ThemeKind::Dark, ppp);
            for (name, st) in alert_states() {
                let case = testkit::case(SIZES[0], ThemeKind::Dark, ppp, name);
                let mut page = Volo::new();
                let mut placed = None;
                testkit::draw_fixed(&ctx, SIZES[0], Chrome::FLIGHT, |ui| {
                    placed = Some(draw(ui, &t, &mut page, &st));
                });
                let placed = placed.unwrap_or_else(|| panic!("{case}: non disegnata"));
                assert!(
                    placed.area.height() >= floor,
                    "{case}: {}",
                    placed.area.height()
                );
                assert!(placed.actions.is_some(), "{case}: senza il riquadro");
            }
        }
    }

    /// Un messaggio della scheda di gravità `severity` con il testo `text`.
    fn board_text(severity: u8, text: &str) -> Alert {
        Alert::BoardText {
            at: SystemTime::UNIX_EPOCH + Duration::from_secs(1_800_000_000),
            severity,
            text: text.to_string(),
        }
    }

    /// Il testo lungo di un messaggio della scheda che non sta nelle due righe della fascia.
    const LONG_TEXT: &str = "Il testo di un messaggio della scheda lunghissimo, che a capo \
        occupa molte righe e non deve spostare niente della pagina né uscire dalla fascia fissa \
        in fondo alla finestra, anche se arriva in più pezzi uno dopo l'altro, uno dopo l'altro, \
        uno dopo l'altro";

    /// I messaggi di una prova: nessuno, uno, molti (sei avvisi, tre messaggi della scheda e
    /// uno lunghissimo), e un «Emergenza» della scheda dietro due avvisi rossi.
    fn message_sets() -> Vec<(&'static str, Status)> {
        let none = flying();
        let mut one = flying();
        one.alerts = vec![board_text(2, "PreArm: Compass not calibrated")];
        let mut many = six_alerts();
        many.alerts.insert(0, board_text(3, LONG_TEXT));
        many.alerts.insert(1, board_text(1, "Crash: Disarming"));
        many.alerts.push(board_text(0, "Failsafe: motori fermi"));
        let mut behind = flying();
        behind.alerts = vec![
            Alert::LinkLost { secs: Some(4) },
            Alert::RcUnhealthy,
            board_text(0, "Emergenza: motori fermi"),
        ];
        vec![
            ("nessuno", none),
            ("uno", one),
            ("molti", many),
            ("emergenza dietro due avvisi", behind),
        ]
    }

    /// Gli stati del riquadro delle azioni che si provano, senza i modi del selettore (li
    /// dà il chiamante): com'è appena aperto, con un comando senza risposta, con uno in
    /// corso e i pulsanti accesi.
    fn screens() -> Vec<(&'static str, actions::Screen)> {
        use gc_core::link::CommandRecord;
        use gc_core::pilot::{CommandId, CommandResult, VehicleCommand};
        let record = |result| CommandRecord {
            id: CommandId(7),
            cmd: VehicleCommand::Disarm,
            attempts: 1,
            result,
            answered_at: None,
        };
        let base = actions::Screen::unknown(PILOT_STARTING);
        let mut no_ack = base.clone();
        no_ack.last = Some(record(Some(CommandResult::NoAck)));
        let mut running = base.clone();
        running.last = Some(record(None));
        running.arm_blocker = None;
        running.takeoff_blocker = None;
        running.mode_blocker = None;
        vec![
            ("riquadro nuovo", base),
            ("comando senza risposta", no_ack),
            ("comando in corso, pulsanti accesi", running),
        ]
    }

    /// La disposizione della pagina non cambia mai al comparire o sparire di un messaggio
    /// (la richiesta del 04/12): stessi rettangoli di strumenti, mappa, HUD, azioni e
    /// fascia, alle due misure, nei due temi, a scala 1 e 1,5, con e senza il riquadro del
    /// simulatore, con i valori del finto che compaiono dopo, con e senza la nota delle
    /// preferenze, con ogni stato del riquadro delle azioni, con e senza i modi del joypad
    /// (le forme `Row` e `SimRow` del riquadro) e con l'HUD trascinato ai limiti. Le regole di disegno (`check_page_on`) si guardano a scala 1 e senza nota.
    #[test]
    fn the_layout_does_not_move_with_the_messages() {
        let dragged = FlightPrefs {
            hud_h: Some(10_000.0),
            ..FlightPrefs::default()
        };
        for kind in [ThemeKind::Dark, ThemeKind::Light] {
            let t = tokens(kind);
            for ppp in [1.0, 1.5] {
                let ctx = testkit::context(kind, ppp);
                for size in SIZES {
                    for simulated in [false, true] {
                        for (prefs, modes) in [
                            (FlightPrefs::default(), Vec::new()),
                            (dragged, Vec::new()),
                            (FlightPrefs::default(), joypad_modes()),
                            (dragged, joypad_modes()),
                        ] {
                            // I modi del selettore (una scelta del joypad) cambiano la forma
                            // del riquadro: ogni insieme di modi ha la sua disposizione.
                            let mut first: Option<Placed> = None;
                            for note in [false, true] {
                                for (set, st) in message_sets() {
                                    for (screen, pilot) in screens() {
                                        for late in [false, true] {
                                            let mut st = st.clone();
                                            st.simulated = simulated;
                                            st.screen = actions::Screen {
                                                modes: modes.clone(),
                                                ..pilot.clone()
                                            };
                                            if late {
                                                st.unmodelled = unmodelled();
                                            }
                                            let case = format!(
                                                "{}, {set}, {screen}, nota {note}, sim {simulated}, finto {late}",
                                                testkit::case(size, kind, ppp, "messaggi")
                                            );
                                            let mut page = if note {
                                                let mut p = prefs::Prefs::unreadable();
                                                p.current = prefs;
                                                Volo::with_prefs(p, TileSlot::program())
                                            } else {
                                                with_prefs(prefs)
                                            };
                                            let placed = if ppp == 1.0 && !note && !late {
                                                check_page_on(&ctx, &t, size, &st, &case, page)
                                            } else {
                                                let mut placed = None;
                                                testkit::draw_fixed(
                                                    &ctx,
                                                    size,
                                                    Chrome::FLIGHT,
                                                    |ui| {
                                                        placed = Some(draw(ui, &t, &mut page, &st));
                                                    },
                                                );
                                                placed.unwrap_or_else(|| {
                                                    panic!("{case}: non disegnata")
                                                })
                                            };
                                            match first {
                                                None => first = Some(placed),
                                                Some(f) => assert_eq!(
                                                    placed, f,
                                                    "{case}: la pagina si è mossa"
                                                ),
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    /// La fascia ha sempre la stessa misura e lo stesso posto, e ogni testo di messaggio,
    /// anche lunghissimo o in numero, sta dentro di lei senza coprire altro.
    #[test]
    fn the_strip_keeps_its_size_and_holds_every_message() {
        let t = tokens(ThemeKind::Dark);
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        for size in SIZES {
            let mut seen = Vec::new();
            for (name, st) in message_sets() {
                let case = testkit::case(size, ThemeKind::Dark, 1.0, name);
                let mut page = Volo::new();
                let mut placed = None;
                let shot = testkit::draw_fixed(&ctx, size, Chrome::FLIGHT, |ui| {
                    placed = Some(draw(ui, &t, &mut page, &st));
                });
                let placed = placed.unwrap_or_else(|| panic!("{case}: non disegnata"));
                check_band(&shot, &placed, &case);
                let inside = shot
                    .texts
                    .iter()
                    .filter(|d| placed.strip.intersects(d.rect))
                    .count();
                assert!(inside > 0, "{case}: fascia senza testo");
                seen.push(placed.strip);
            }
            assert!(seen.windows(2).all(|w| w[0] == w[1]), "{seen:?}");
        }
    }

    /// I messaggi di sicurezza stanno nella fascia con la loro evidenza di prima: il
    /// failsafe con la croce rossa e il testo intero, il messaggio della scheda con la
    /// parola della gravità.
    #[test]
    fn the_safety_messages_show_in_the_strip() {
        let t = tokens(ThemeKind::Dark);
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        for size in SIZES {
            let mut st = flying();
            st.data.system_status = Some(5);
            let st = with_core_alerts(st);
            assert_eq!(st.alerts, vec![Alert::Failsafe]);
            let mut page = Volo::new();
            let mut placed = None;
            let shot = testkit::draw_fixed(&ctx, size, Chrome::FLIGHT, |ui| {
                placed = Some(draw(ui, &t, &mut page, &st));
            });
            let placed = placed.unwrap_or_else(|| panic!("non disegnata"));
            let said = alerts::alert_text(&Alert::Failsafe);
            let d = find(&shot, &said).unwrap_or_else(|| panic!("{:?}", texts(&shot)));
            assert!(placed.strip.contains_rect(d.rect), "{size:?}");
            let mut st = flying();
            st.alerts = vec![board_text(2, "PreArm: Compass not calibrated")];
            let mut page = Volo::new();
            let mut placed = None;
            let shot = testkit::draw_fixed(&ctx, size, Chrome::FLIGHT, |ui| {
                placed = Some(draw(ui, &t, &mut page, &st));
            });
            let placed = placed.unwrap_or_else(|| panic!("non disegnata"));
            let d = shot
                .texts
                .iter()
                .find(|d| d.text.contains("Critico: PreArm: Compass not calibrated"))
                .unwrap_or_else(|| panic!("{:?}", texts(&shot)));
            assert!(placed.strip.contains_rect(d.rect), "{size:?}");
        }
    }

    /// Un «Emergenza» della scheda dietro due avvisi rossi si legge intero nella fascia,
    /// alle due misure e nei due temi, con le regole di disegno della pagina.
    #[test]
    fn an_emergency_behind_two_alerts_is_in_the_strip() {
        let (_, st) = message_sets()
            .into_iter()
            .find(|(n, _)| n.starts_with("emergenza"))
            .unwrap_or_else(|| panic!("senza lo stato"));
        for kind in [ThemeKind::Dark, ThemeKind::Light] {
            let t = tokens(kind);
            let ctx = testkit::context(kind, 1.0);
            for size in SIZES {
                let case = testkit::case(size, kind, 1.0, "emergenza dietro due avvisi");
                let mut page = Volo::new();
                let mut placed = None;
                let shot = testkit::draw_fixed(&ctx, size, Chrome::FLIGHT, |ui| {
                    placed = Some(draw(ui, &t, &mut page, &st));
                });
                let placed = placed.unwrap_or_else(|| panic!("{case}: non disegnata"));
                check_band(&shot, &placed, &case);
                let d = shot
                    .texts
                    .iter()
                    .find(|d| d.text.ends_with("Emergenza: Emergenza: motori fermi"))
                    .unwrap_or_else(|| panic!("{case}: {:?}", texts(&shot)));
                assert!(placed.strip.contains_rect(d.rect), "{case}");
            }
        }
    }

    /// Un messaggio troppo lungo per la fascia si taglia con «…» e tiene ora e gravità; non
    /// si sostituisce con una frase generica, e col puntatore sulla fascia il tooltip lo
    /// dà intero.
    #[test]
    fn a_long_message_is_cut_in_the_strip_and_whole_in_the_tooltip() {
        let long = LONG_TEXT.repeat(3);
        let mut st = flying();
        st.alerts = vec![board_text(2, &long), Alert::RcUnhealthy];
        for kind in [ThemeKind::Dark, ThemeKind::Light] {
            let t = tokens(kind);
            let ctx = testkit::context(kind, 1.0);
            for size in SIZES {
                let case = testkit::case(size, kind, 1.0, "messaggio lungo");
                let mut page = Volo::new();
                let mut placed = None;
                let shot = testkit::draw_fixed(&ctx, size, Chrome::FLIGHT, |ui| {
                    placed = Some(draw(ui, &t, &mut page, &st));
                });
                let placed = placed.unwrap_or_else(|| panic!("{case}: non disegnata"));
                check_band(&shot, &placed, &case);
                let cut = shot
                    .texts
                    .iter()
                    .find(|d| d.text.contains(" Critico: ") && d.text.ends_with('…'))
                    .unwrap_or_else(|| panic!("{case}: {:?}", texts(&shot)));
                assert!(placed.strip.contains_rect(cut.rect), "{case}");
                assert!(shot.texts.iter().all(|d| !d.text.contains("troppo lungo")));
                // Il puntatore sulla fascia (nel disegno di `page_frame`, senza il guscio): il
                // tooltip ha il testo intero.
                let hover_ctx = testkit::context(kind, 1.0);
                hover_ctx.all_styles_mut(|s| s.interaction.tooltip_delay = 0.0);
                let mut page = Volo::new();
                let (_, framed) = page_frame(&hover_ctx, &t, size, &mut page, &st, Vec::new());
                let at = framed.strip.center();
                let mut whole = false;
                for n in 0..12 {
                    let events = if n == 0 {
                        vec![egui::Event::PointerMoved(at)]
                    } else {
                        Vec::new()
                    };
                    let (out, _) = page_frame(&hover_ctx, &t, size, &mut page, &st, events);
                    // Il tooltip va a capo: le righe si confrontano senza gli spazi.
                    let squeeze = |s: &str| s.split_whitespace().collect::<String>();
                    whole |= testkit::shapes(&out.shapes)
                        .texts
                        .iter()
                        .any(|d| squeeze(&d.text).contains(&squeeze(&long)));
                }
                assert!(whole, "{case}: il tooltip non ha il testo intero");
            }
        }
    }

    /// La riga dei modi diventa il menu «Modo» solo dove così gli strumenti tengono i quadranti
    /// invece di passare alla forma compatta (`first_form`), con o senza simulatore: a ogni
    /// altezza da 530 a 760 px (area della pagina) e alle due larghezze, con i modi del
    /// joypad, la pagina passa le regole di disegno (compresi «Atterra» e «Disarma» in fondo a
    /// destra, sempre nello stesso posto), il selettore del modo c'è (la riga dei modi con
    /// tutti i modi, o il menu «Modo»), e quando la forma salta la riga dei modi i quadranti
    /// ci sono. Succede in una fascia di altezze, più larga col simulatore che senza (la prova
    /// conta i casi: almeno uno senza, di più con).
    #[test]
    fn the_mode_selector_stays_reachable_while_the_dials_are_kept() {
        let t = tokens(ThemeKind::Dark);
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let modes = joypad_modes();
        let mut skipped = [0, 0];
        for w in [908.0f32, 1268.0] {
            for simulated in [false, true] {
                for h in (530..=760).step_by(10) {
                    let size = window_for(w, h as f32);
                    let mut st = Status {
                        simulated,
                        ..flying()
                    };
                    st.screen.modes = modes.clone();
                    let case = format!("area {w} × {h}, sim {simulated}");
                    let placed =
                        check_page_with(&ctx, &t, size, &st, &case, FlightPrefs::default());
                    let at = placed
                        .actions
                        .unwrap_or_else(|| panic!("{case}: senza riquadro"));
                    let mut page = Volo::new();
                    let mut k = 0;
                    let mut compact = true;
                    let shot = testkit::draw_fixed(&ctx, size, Chrome::FLIGHT, |ui| {
                        let p = draw(ui, &t, &mut page, &st);
                        let forms = actions::forms(
                            ui,
                            p.parts.map_or(0.0, |q| q.gauges.width()),
                            simulated,
                            &modes,
                            false,
                        );
                        k = first_form(ui, &page, p.area, &forms);
                        compact = p
                            .parts
                            .is_none_or(|q| gauges::dial_side(ui, q.gauges).is_none());
                    });
                    let part = shot.cut(at);
                    let names = modes
                        .iter()
                        .all(|m| part.texts.iter().any(|d| d.text == m.name()));
                    let menu = part.texts.iter().any(|d| d.text == actions::MODE);
                    assert!(names || menu, "{case}: il selettore del modo non c'è");
                    if k > 0 {
                        assert!(
                            !compact,
                            "{case}: salta la riga dei modi senza tenere i quadranti"
                        );
                        skipped[usize::from(simulated)] += 1;
                    }
                }
            }
        }
        assert!(skipped[0] > 0 && skipped[1] > skipped[0], "{skipped:?}");
    }

    /// Un clic del tasto sinistro in `at`, premuto e lasciato.
    fn press(at: Pos2, pressed: bool) -> egui::Event {
        egui::Event::PointerButton {
            pos: at,
            button: egui::PointerButton::Primary,
            pressed,
            modifiers: Default::default(),
        }
    }

    /// Trascina da `from` a `to` in pochi quadri; restituisce dove sono finite le parti
    /// nel quadro prima di lasciare e in quello dopo.
    fn drag(
        ctx: &egui::Context,
        t: &Tokens,
        page: &mut Volo,
        st: &Status,
        from: Pos2,
        to: Pos2,
    ) -> (Placed, Placed) {
        let size = SIZES[1];
        page_frame(
            ctx,
            t,
            size,
            page,
            st,
            vec![egui::Event::PointerMoved(from)],
        );
        page_frame(ctx, t, size, page, st, vec![press(from, true)]);
        let mut held = None;
        for k in 1..=4 {
            let at = from + (to - from) * (k as f32 / 4.0);
            let (_, p) = page_frame(ctx, t, size, page, st, vec![egui::Event::PointerMoved(at)]);
            held = Some(p);
            assert!(page.drag.is_some(), "trascinamento non preso");
        }
        let (_, after) = page_frame(ctx, t, size, page, st, vec![press(to, false)]);
        assert_eq!(page.drag, None);
        (held.unwrap_or_else(|| panic!("nessun quadro")), after)
    }

    /// Il divisore verticale segue il puntatore senza saltare (la distanza presa alla
    /// pressione resta), e il quadro è già disegnato con la misura nuova; quello
    /// orizzontale lo stesso. Il trascinamento non scrive niente a ogni punto: scrive
    /// `Prefs`, dopo la quiete.
    #[test]
    fn a_divider_follows_the_pointer() {
        let t = tokens(ThemeKind::Dark);
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let st = flying();
        let mut page = Volo::new();
        let (_, first) = page_frame(&ctx, &t, SIZES[1], &mut page, &st, Vec::new());
        let p = first.parts.unwrap_or_else(|| panic!("senza cornice"));
        let from = p.v_split.center() + vec2(3.0, 0.0);
        let (held, after) = drag(&ctx, &t, &mut page, &st, from, from - vec2(120.0, 0.0));
        let moved = |pl: &Placed| pl.parts.map(|p| p.left.right()).unwrap_or(f32::NAN);
        assert!((moved(&held) - (p.left.right() - 120.0)).abs() < 0.5);
        assert!((moved(&after) - moved(&held)).abs() < 0.01);
        assert!(page.prefs.current.map_w.is_some());
        let p = after.parts.unwrap_or_else(|| panic!("senza cornice"));
        let from = p.h_split.center();
        // In giù: l'HUD cresce (in su si ferma dove gli strumenti avrebbero vuoto, 09/12).
        let (_, after) = drag(&ctx, &t, &mut page, &st, from, from + vec2(0.0, 40.0));
        let hud = after.parts.map(|p| p.hud.bottom()).unwrap_or(f32::NAN);
        assert!((hud - (p.hud.bottom() + 40.0)).abs() < 0.5, "{hud}");
    }

    /// Se la cornice sparisce durante un trascinamento (la finestra si riduce), il
    /// trascinamento è finito: le preferenze non restano «occupate» e si salvano.
    #[test]
    fn a_drag_ends_when_the_frame_disappears() {
        let t = tokens(ThemeKind::Dark);
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let st = flying();
        let mut page = Volo::new();
        let size = SIZES[1];
        let (_, first) = page_frame(&ctx, &t, size, &mut page, &st, Vec::new());
        let from = first
            .parts
            .map_or(Pos2::ZERO, |p| p.v_split.center() + vec2(3.0, 0.0));
        page_frame(
            &ctx,
            &t,
            size,
            &mut page,
            &st,
            vec![egui::Event::PointerMoved(from)],
        );
        page_frame(&ctx, &t, size, &mut page, &st, vec![press(from, true)]);
        let to = from - vec2(40.0, 0.0);
        page_frame(
            &ctx,
            &t,
            size,
            &mut page,
            &st,
            vec![egui::Event::PointerMoved(to)],
        );
        assert!(page.drag.is_some(), "trascinamento non preso");
        let (_, gone) = page_frame(
            &ctx,
            &t,
            window_for(908.0, 130.0),
            &mut page,
            &st,
            Vec::new(),
        );
        assert_eq!(gone.parts, None);
        assert_eq!(page.drag, None);
    }

    /// Trascinato oltre ogni limite, un divisore si ferma ai limiti di
    /// `flight::layout`: la cornice c'è sempre (mai «Finestra troppo piccola»), la
    /// mappa non scende sotto 240, la colonna destra sotto 540, l'HUD sotto 140 e gli
    /// strumenti sotto 216.
    #[test]
    fn dragging_never_leaves_the_limits() {
        let t = tokens(ThemeKind::Dark);
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let st = flying();
        let mut page = Volo::new();
        for dx in [-2000.0, 2000.0] {
            let (_, first) = page_frame(&ctx, &t, SIZES[1], &mut page, &st, Vec::new());
            let p = first.parts.unwrap_or_else(|| panic!("senza cornice"));
            let from = p.v_split.center();
            let (_, after) = drag(&ctx, &t, &mut page, &st, from, from + vec2(dx, 0.0));
            let p = after.parts.unwrap_or_else(|| panic!("{dx}: senza cornice"));
            assert!(p.left.width() >= 240.0 - 0.01, "{dx}");
            assert!(p.hud.width() >= 540.0 - 0.01, "{dx}");
        }
        for dy in [-2000.0, 2000.0] {
            let (_, first) = page_frame(&ctx, &t, SIZES[1], &mut page, &st, Vec::new());
            let p = first.parts.unwrap_or_else(|| panic!("senza cornice"));
            let h = p.h_split;
            let (_, after) = drag(
                &ctx,
                &t,
                &mut page,
                &st,
                h.center(),
                h.center() + vec2(0.0, dy),
            );
            let p = after.parts.unwrap_or_else(|| panic!("{dy}: senza cornice"));
            assert!(p.hud.height() >= 140.0 - 0.01, "{dy}");
            assert!(p.gauges.height() >= 216.0 - 0.01, "{dy}");
        }
    }

    /// Il doppio clic su un divisore lo riporta alla misura iniziale (`None`), e la
    /// cornice torna quella delle misure iniziali.
    #[test]
    fn a_double_click_on_a_divider_restores_the_default() {
        let t = tokens(ThemeKind::Dark);
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let st = flying();
        let mut page = with_prefs(FlightPrefs {
            map_w: Some(0.25),
            hud_h: Some(0.3),
            ..FlightPrefs::default()
        });
        // Alla finestra di partenza e a quella minima, dove l'HUD di partenza supera il
        // limite di `page` (giro 2, R2).
        for (size, vertical) in [
            (SIZES[1], true),
            (SIZES[1], false),
            (SIZES[0], true),
            (SIZES[0], false),
        ] {
            if vertical {
                page.prefs.current.map_w = Some(0.25);
                page.prefs.current.hud_h = Some(0.3);
            }
            let (_, first) = page_frame(&ctx, &t, size, &mut page, &st, Vec::new());
            let p = first.parts.unwrap_or_else(|| panic!("senza cornice"));
            let at = if vertical {
                p.v_split.center()
            } else {
                p.h_split.center()
            };
            page_frame(
                &ctx,
                &t,
                size,
                &mut page,
                &st,
                vec![egui::Event::PointerMoved(at)],
            );
            // Mezzo secondo senza clic: i due dopo non sono un triplo clic con quelli
            // del divisore di prima.
            for _ in 0..30 {
                page_frame(&ctx, &t, size, &mut page, &st, Vec::new());
            }
            for _ in 0..2 {
                page_frame(&ctx, &t, size, &mut page, &st, vec![press(at, true)]);
                page_frame(&ctx, &t, size, &mut page, &st, vec![press(at, false)]);
            }
            let (_, after) = page_frame(&ctx, &t, size, &mut page, &st, Vec::new());
            let prefs = page.prefs.current;
            if vertical {
                assert_eq!(prefs.map_w, None);
                assert_eq!(prefs.hud_h, Some(0.3));
            } else {
                assert_eq!(prefs.hud_h, None);
            }
            let case = format!("{size:?}, verticale {vertical}");
            let now = after
                .parts
                .unwrap_or_else(|| panic!("{case}: senza cornice"));
            let whole = parts(after.area, after.split).unwrap_or_else(|| panic!("{case}"));
            assert_eq!(
                (now.left, now.v_split),
                (whole.left, whole.v_split),
                "{case}"
            );
            // La misura degli strumenti in un contesto suo: quello della pagina ha già
            // il suo tempo.
            let mut want = f32::NAN;
            let measure = testkit::context(ThemeKind::Dark, 1.0);
            let heights: Vec<f32> = after.actions.iter().map(|r| r.height()).collect();
            let upper = after.actions.map_or(after.area, |r| {
                Rect::from_min_max(
                    after.area.min,
                    pos2(after.area.right(), r.top() - layout::GAUGE_GAP),
                )
            });
            testkit::draw_fixed(&measure, size, Chrome::FLIGHT, |ui| {
                want = gauges_want(ui, after.area, prefs.split(boxed(upper)), &heights);
            });
            let (hud, gauges_h) =
                expected_column(&after, prefs, want).unwrap_or_else(|| panic!("{case}"));
            assert!(
                (now.hud.height() - hud).abs() < 0.5,
                "{case}: HUD {}",
                now.hud.height()
            );
            assert!(
                (now.gauges.height() - gauges_h).abs() < 0.5,
                "{case}: strumenti {}",
                now.gauges.height()
            );
        }
        assert_eq!(
            page.prefs.current.split(boxed(Rect::ZERO)),
            Split::default()
        );
    }

    /// Il puntatore sopra un divisore mostra la freccia del ridimensionamento e la
    /// maniglia diventa dell'accento; altrove la maniglia è del filetto forte.
    #[test]
    fn a_divider_shows_the_resize_arrow_and_lights_up() {
        let t = tokens(ThemeKind::Dark);
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let st = flying();
        let mut page = Volo::new();
        let size = SIZES[1];
        let (_, first) = page_frame(&ctx, &t, size, &mut page, &st, Vec::new());
        let p = first.parts.unwrap_or_else(|| panic!("senza cornice"));
        let handle_color = |out: &egui::FullOutput, band: Rect| {
            out.shapes.iter().find_map(|c| match &c.shape {
                egui::Shape::Rect(r) if band.contains_rect(r.rect) && r.rect.width() < 60.0 => {
                    Some(r.fill)
                }
                _ => None,
            })
        };
        let (out, _) = page_frame(&ctx, &t, size, &mut page, &st, Vec::new());
        assert_eq!(handle_color(&out, p.v_split), Some(t.line2));
        let over = vec![egui::Event::PointerMoved(p.v_split.center())];
        page_frame(&ctx, &t, size, &mut page, &st, over.clone());
        let (out, _) = page_frame(&ctx, &t, size, &mut page, &st, over);
        assert_eq!(
            out.platform_output.cursor_icon,
            egui::CursorIcon::ResizeHorizontal
        );
        assert_eq!(handle_color(&out, p.v_split), Some(t.acc));
    }

    /// Lo zoom scelto dall'utente va nelle preferenze, il livello no: quello scelto sul
    /// selettore vale solo per la sessione. All'apertura la mappa riparte dallo zoom
    /// salvato e dalla mappa predefinita delle Impostazioni (di fabbrica Satellite).
    #[test]
    fn the_map_zoom_is_saved_and_the_layer_is_not() {
        let page = with_prefs(FlightPrefs {
            zoom: 12,
            ..FlightPrefs::default()
        });
        assert_eq!(page.map.state.zoom, 12);
        assert_eq!(page.map.state.layer, Layer::Satellite);
        let mut prefs = FlightPrefs::default();
        let mut state = map::MapState::new(10, Layer::Satellite);
        state.choose(Layer::Streets);
        remember_map(&mut prefs, &state);
        assert_eq!(
            prefs,
            FlightPrefs {
                zoom: 10,
                ..FlightPrefs::default()
            }
        );
        // Senza chiave la mappa passa a Strade con il suo motivo; il file resta com'è.
        let t = tokens(ThemeKind::Dark);
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let st = placed_on_the_map();
        let mut page = with_prefs(FlightPrefs {
            zoom: 12,
            ..FlightPrefs::default()
        });
        let shot = testkit::draw_fixed(&ctx, SIZES[1], Chrome::FLIGHT, |ui| {
            draw(ui, &t, &mut page, &st);
        });
        assert!(find(&shot, NO_KEY).is_some(), "{:?}", texts(&shot));
        assert_eq!(page.map.state.layer, Layer::Streets);
        assert_eq!(page.prefs.current.zoom, 12);
    }

    /// La mappa predefinita delle Impostazioni, cambiata a pagina aperta, vale subito e
    /// sostituisce la scelta fatta a mano sul selettore.
    #[test]
    fn the_page_follows_the_default_map_of_the_settings() {
        use gc_core::flight::prefs::DefaultMap;
        let tiles = TileSlot::program();
        let mut page = Volo::with_prefs(prefs::Prefs::open(None), tiles.clone());
        assert_eq!(page.map.state.layer, Layer::Satellite);
        page.map.state.choose(Layer::Streets);
        page.map.follow_default();
        assert_eq!(
            page.map.state.layer,
            Layer::Streets,
            "la scelta a mano resta"
        );
        tiles.set_default_map(DefaultMap::Streets);
        page.map.follow_default();
        assert_eq!(page.map.state.layer, Layer::Streets);
        tiles.set_default_map(DefaultMap::Satellite);
        page.map.follow_default();
        assert_eq!(page.map.state.layer, Layer::Satellite);
    }

    // ---------------------------------------------------------------------------
    // La vista 3D del simulatore nel posto della mappa (addestramento, task 21).
    // ---------------------------------------------------------------------------

    /// `st` con il simulatore come collegamento.
    pub(super) fn simulated(mut st: Status) -> Status {
        st.simulated = true;
        st
    }

    /// Le forme dei richiami (`Shape::Callback`) di un quadro: i loro rettangoli.
    pub(super) fn callbacks(out: &egui::FullOutput) -> Vec<Rect> {
        fn walk(shape: &egui::Shape, out: &mut Vec<Rect>) {
            match shape {
                egui::Shape::Vec(v) => v.iter().for_each(|s| walk(s, out)),
                egui::Shape::Callback(c) => out.push(c.rect),
                _ => {}
            }
        }
        let mut found = Vec::new();
        for c in &out.shapes {
            walk(&c.shape, &mut found);
        }
        found
    }

    /// La pagina con il servizio finto delle tessere, che le dà subito, e la scheda
    /// video `gpu`.
    pub(super) fn page_with(
        server: &FakeServer,
        gpu: Result<(), crate::scene3d::Unavailable>,
    ) -> Volo {
        let mut page = Volo::new().with_gpu(gpu);
        page.map = map::MapMemory::with_engine(server.engine());
        page
    }

    /// Con il simulatore e la scheda video che la permette, nel rettangolo della mappa
    /// c'è la vista: una forma `Shape::Callback` grande quanto `Placed::map`, con il
    /// fondo del cielo della scena, e l'etichetta «Ambiente simulato · senza vento»
    /// intera dentro il rettangolo. Nessuna tessera chiesta, nessun drone della mappa; la
    /// scena si muove, quindi la vista chiede un quadro ogni 16 ms; giro dopo giro la
    /// stessa scena.
    #[test]
    fn the_simulator_gets_the_viewport() {
        for kind in [ThemeKind::Dark, ThemeKind::Light] {
            let t = tokens(kind);
            let ctx = testkit::context(kind, 1.0);
            let st = simulated(placed_on_the_map());
            let server = FakeServer::tiles();
            let mut page = page_with(&server, Ok(()));
            let mut scenes = Vec::new();
            let mut delays = Vec::new();
            for _ in 0..8 {
                let (out, placed) = page_frame(&ctx, &t, SIZES[1], &mut page, &st, Vec::new());
                let map = placed
                    .map
                    .unwrap_or_else(|| panic!("{kind:?}: senza mappa"));
                assert_eq!(callbacks(&out), vec![map], "{kind:?}");
                assert!(
                    map::tests::drones(&out).is_empty(),
                    "{kind:?}: drone della mappa"
                );
                let delay = out
                    .viewport_output
                    .get(&egui::ViewportId::ROOT)
                    .map(|v| v.repaint_delay);
                delays.push(delay);
                scenes.push(page.last_scene());
            }
            // La scena si muove: la vista chiede un quadro ogni 16 ms (60 al secondo).
            assert!(
                delays
                    .iter()
                    .all(|d| matches!(d, Some(d) if *d <= Duration::from_millis(16))),
                "{kind:?}: ridisegno chiesto {delays:?}"
            );
            let map = page_frame(&ctx, &t, SIZES[1], &mut page, &st, Vec::new())
                .1
                .map;
            let want = map.map(|rect| crate::scene3d::Viewport3d {
                rect,
                clear: t.train_sky,
            });
            assert!(scenes.iter().all(|s| *s == want), "{kind:?}: {scenes:?}");
            assert!(server.asked().is_empty(), "{kind:?}: {:?}", server.asked());
            let shot = testkit::draw_fixed(&ctx, SIZES[1], Chrome::FLIGHT, |ui| {
                draw(ui, &t, &mut page, &st);
            });
            testkit::check_overlay(&shot, &format!("{kind:?}"));
            let tag = world_tag(gc_core::training::Environment::Field);
            let label = find(&shot, &tag).unwrap_or_else(|| panic!("{kind:?}: manca «{tag}»"));
            let map = map.unwrap_or_else(|| panic!("senza mappa"));
            assert!(map.contains_rect(label.rect), "{kind:?}: etichetta fuori");
        }
    }

    /// Con una scheda vera la mappa resta, anche con la scheda video che permette la
    /// vista: nessun richiamo 3D fra le forme, il drone della mappa e le tessere
    /// chieste.
    #[test]
    fn a_real_board_keeps_the_map() {
        let t = tokens(ThemeKind::Dark);
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let st = placed_on_the_map();
        let server = FakeServer::tiles();
        let mut page = page_with(&server, Ok(()));
        let (out, _) = page_frame(&ctx, &t, SIZES[1], &mut page, &st, Vec::new());
        assert!(callbacks(&out).is_empty());
        assert_eq!(map::tests::drones(&out).len(), 1);
        assert_eq!(page.last_scene(), None);
        assert!(page_until(&ctx, &t, &mut page, &st, |_, _, _| !server
            .asked()
            .is_empty()));
    }

    /// Senza wgpu, o con la scheda video che ha rifiutato la vista, la pagina lo dice
    /// in cima al rettangolo, con il perché e l'icona di avviso, e sotto torna la
    /// mappa con il drone; nessun richiamo 3D.
    #[test]
    fn without_wgpu_the_page_says_so() {
        use crate::scene3d::Unavailable;
        let t = tokens(ThemeKind::Dark);
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let st = simulated(placed_on_the_map());
        for why in [
            Unavailable::NoWgpu,
            Unavailable::Device("Out of memory".into()),
        ] {
            let server = FakeServer::tiles();
            let mut page = page_with(&server, Err(why.clone()));
            let (out, placed) = page_frame(&ctx, &t, SIZES[1], &mut page, &st, Vec::new());
            assert!(callbacks(&out).is_empty(), "{why:?}");
            assert_eq!(map::tests::drones(&out).len(), 1, "{why:?}");
            let map = placed.map.unwrap_or_else(|| panic!("senza mappa"));
            let shot = testkit::draw_fixed(&ctx, SIZES[1], Chrome::FLIGHT, |ui| {
                draw(ui, &t, &mut page, &st);
            });
            let note = find(&shot, &why.text()).unwrap_or_else(|| panic!("{why:?}: testo"));
            assert!(map.contains_rect(note.rect), "{why:?}: testo fuori");
            assert!(
                shot.icons
                    .iter()
                    .any(|i| i.center().y <= note.rect.bottom() && map.contains_rect(*i)),
                "{why:?}: senza icona"
            );
            testkit::check_overlay(&shot, &format!("{why:?}"));
        }
    }

    /// Uno shader che la scheda video non compila (l'errore vero, su WARP): nessun
    /// panico, la pagina dice il perché in cima al rettangolo e sotto c'è la mappa;
    /// l'orizzonte dell'HUD e gli avvisi della fascia restano.
    #[test]
    #[cfg_attr(not(windows), ignore = "WARP è il disegnatore software di Windows")]
    fn a_shader_that_does_not_compile_leaves_the_map_the_horizon_and_the_alerts() {
        let why = crate::scene3d::broken_shader_error();
        assert!(
            matches!(why, crate::scene3d::Unavailable::Device(_)),
            "{why:?}"
        );
        let t = tokens(ThemeKind::Dark);
        let ctx = testkit::context(ThemeKind::Dark, 1.0);
        let level = Attitude {
            roll: 0.0,
            pitch: 0.0,
            yaw: 0.0,
        };
        let mut st = with_attitude(
            &bench(),
            Att::Fresh {
                newest: level,
                drawn: level,
            },
        );
        st.data.fix = Fix::Live(map::tests::here());
        st.alerts = vec![Alert::LinkLost { secs: Some(4) }];
        let st = simulated(st);
        let server = FakeServer::tiles();
        let mut page = page_with(&server, Err(why.clone()));
        let (out, _) = page_frame(&ctx, &t, SIZES[1], &mut page, &st, Vec::new());
        assert!(callbacks(&out).is_empty());
        assert_eq!(map::tests::drones(&out).len(), 1, "mappa");
        let mut placed = None;
        let shot = testkit::draw_fixed(&ctx, SIZES[1], Chrome::FLIGHT, |ui| {
            placed = Some(draw(ui, &t, &mut page, &st));
        });
        let placed = placed.unwrap_or_else(|| panic!("pagina non disegnata"));
        let (parts, map) = framed(&placed, "shader rotto");
        let note = find(&shot, &why.text()).unwrap_or_else(|| panic!("testo"));
        assert!(map.contains_rect(note.rect));
        let hud = parts.hud;
        assert!(
            shot.lines
                .iter()
                .any(|[a, b]| (a.y - hud.center().y).abs() < 0.5
                    && (b.x - a.x).abs() >= hud.width() - 1.0),
            "senza l'orizzonte"
        );
        assert!(
            shot.texts
                .iter()
                .any(|d| d.text.starts_with("Collegamento perso da 4")
                    && placed.strip.contains_rect(d.rect)),
            "senza l'avviso: {:?}",
            texts(&shot)
        );
        testkit::check_overlay(&shot, "shader rotto");
    }

    /// La vista o il suo testo in ogni stato della pagina con il simulatore: le regole
    /// di tutta la pagina e delle altre parti; nel rettangolo della mappa le scritte della
    /// vista di addestramento (con l'etichetta del mondo) intere dentro di lei, oppure il
    /// testo della vista che non c'è e sotto la mappa con le sue regole. Le fasi della
    /// prova le prova `training_tests`.
    fn sweep_simulator(kind: ThemeKind, scales: &[f32]) {
        use crate::scene3d::Unavailable;
        let t = tokens(kind);
        let long = Unavailable::Device(
            "Not enough memory left to allocate the texture of the 3D view on this adapter".into(),
        );
        for &ppp in scales {
            let ctx = testkit::context(kind, ppp);
            for size in SIZES {
                for (name, st) in statuses() {
                    let st = simulated(st);
                    for gpu in [Ok(()), Err(Unavailable::NoWgpu), Err(long.clone())] {
                        let case = format!("{}, {gpu:?}", testkit::case(size, kind, ppp, name));
                        let mut page = Volo::new().with_gpu(gpu.clone());
                        let mut placed = None;
                        let shot = testkit::draw_fixed(&ctx, size, Chrome::FLIGHT, |ui| {
                            placed = Some(draw(ui, &t, &mut page, &st));
                        });
                        let placed = placed.unwrap_or_else(|| panic!("{case}: non disegnata"));
                        check_whole(&shot, &placed, &case);
                        check_status_part(&shot, &t, &st, &placed, &case);
                        check_hud_part(&shot, &placed, &case);
                        check_gauges_part(&shot, &placed, &case);
                        let (_, map) = framed(&placed, &case);
                        match gpu {
                            Ok(()) => {
                                let inside: Vec<_> = shot
                                    .texts
                                    .iter()
                                    .filter(|d| map.intersects(d.rect))
                                    .collect();
                                assert!(
                                    inside.iter().any(|d| d.text
                                        == world_tag(gc_core::training::Environment::Field)),
                                    "{case}: senza l'etichetta: {inside:?}"
                                );
                                for d in &inside {
                                    assert!(map.contains_rect(d.rect), "{case}: {}", d.text);
                                }
                            }
                            Err(why) => {
                                let note = why
                                    .texts()
                                    .iter()
                                    .find_map(|text| find(&shot, text))
                                    .unwrap_or_else(|| panic!("{case}: testo"));
                                assert!(map.contains_rect(note.rect), "{case}: testo fuori");
                                if let Some(tiles) = placed.tiles {
                                    assert!(note.rect.bottom() < tiles.top(), "{case}");
                                    map::tests::check_map(&shot, tiles, Layer::Streets, &case);
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    /// I due temi alle scale 1 e 2, a tutte e due le finestre.
    #[test]
    fn the_simulator_view_draws_clean_in_every_state() {
        sweep_simulator(ThemeKind::Dark, &[1.0, 2.0]);
        sweep_simulator(ThemeKind::Light, &[1.0, 2.0]);
    }

    #[test]
    #[ignore = "lenta: la fa girare il coordinatore all'unione"]
    fn the_simulator_view_draws_clean_every_scale() {
        sweep_simulator(ThemeKind::Dark, &SCALES);
        sweep_simulator(ThemeKind::Light, &SCALES);
    }

    /// La mappa più bassa che la pagina può dare, fissata: alla finestra più bassa
    /// (1000 × 640), a tutte le scale, con la colonna sinistra al minimo e gli avvisi
    /// che alzano la fascia, con una scheda vera, con la vista 3D e con il testo della
    /// vista che non c'è (anche un motivo lunghissimo della scheda video), la mappa
    /// delle tessere, quando c'è, non è mai più bassa di `map::MIN_HEIGHT` e ha le sue
    /// regole; il testo della vista è intero, sopra di lei o da solo.
    #[test]
    fn the_page_never_gives_the_map_less_than_its_floor() {
        use crate::scene3d::Unavailable;
        let endless = Unavailable::Device(
            "Validation error: the texture of the 3D view exceeds the limits of this adapter "
                .repeat(8),
        );
        let gpus = [
            None,
            Some(Ok(())),
            Some(Err(Unavailable::NoWgpu)),
            Some(Err(Unavailable::Device("Out of memory".into()))),
            Some(Err(endless)),
        ];
        let narrow = FlightPrefs {
            map_w: Some(0.01),
            hud_h: Some(0.01),
            ..FlightPrefs::default()
        };
        let t = tokens(ThemeKind::Dark);
        let mut lowest = f32::MAX;
        let (mut above, mut alone) = (0, 0);
        // La fascia dei messaggi ha sempre il suo posto, anche alla finestra minima: la
        // mappa più bassa si trova sotto la finestra minima, con le altezze dell'area
        // che la pagina accetta.
        for size in [
            SIZES[0],
            vec2(1000.0, 600.0),
            vec2(1000.0, 580.0),
            vec2(1000.0, 540.0),
        ] {
            for &ppp in &SCALES {
                let ctx = testkit::context(ThemeKind::Dark, ppp);
                for gpu in &gpus {
                    for (name, st) in alert_states() {
                        let case = format!(
                            "{}, {gpu:?}",
                            testkit::case(size, ThemeKind::Dark, ppp, name)
                        );
                        let mut page = with_prefs(narrow);
                        let st = match gpu {
                            None => st,
                            Some(gpu) => {
                                page = page.with_gpu(gpu.clone());
                                simulated(st)
                            }
                        };
                        let mut placed = None;
                        let shot = testkit::draw_fixed(&ctx, size, Chrome::FLIGHT, |ui| {
                            placed = Some(draw(ui, &t, &mut page, &st));
                        });
                        let placed = placed.unwrap_or_else(|| panic!("{case}: non disegnata"));
                        check_whole(&shot, &placed, &case);
                        let (_, map) = framed(&placed, &case);
                        if let Some(tiles) = placed.tiles {
                            assert!(map.contains_rect(tiles), "{case}");
                            assert!(tiles.height() >= map::MIN_HEIGHT, "{case}: {tiles:?}");
                            map::tests::check_map(&shot, tiles, Layer::Streets, &case);
                            lowest = lowest.min(tiles.height());
                        }
                        if let Some(Err(why)) = gpu {
                            let note = why
                                .texts()
                                .iter()
                                .find_map(|text| find(&shot, text))
                                .unwrap_or_else(|| panic!("{case}: testo"));
                            assert!(!note.elided && map.contains_rect(note.rect), "{case}");
                            match placed.tiles {
                                Some(tiles) => {
                                    assert!(
                                        note.rect.bottom() < tiles.top(),
                                        "{case}: sulla mappa"
                                    );
                                    above += 1;
                                }
                                None => alone += 1,
                            }
                        }
                    }
                }
            }
        }
        // La prova arriva davvero al pavimento e passa per le due forme del testo.
        assert!(lowest < map::MIN_HEIGHT + 40.0, "{lowest}");
        assert!(
            above > 0 && alone > 0,
            "{above} sopra la mappa, {alone} da soli"
        );
    }
}
