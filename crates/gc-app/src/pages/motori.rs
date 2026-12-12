//! La pagina «ESC e motori» (pezzo `esc` del profilo): due schede, la prova
//! motori (`test`) e la calibrazione degli ESC (`esc`), sotto la sicurezza
//! comune della pagina (`safety`). Le schede si scelgono con un segmentato in
//! cima, fuori dallo scorrimento, spento con il motivo in parole mentre un
//! motore può essere comandato o un avvio aspetta.
//!
//! In fondo alla pagina, fuori dallo scorrimento, la barra dello STOP: in vista
//! senza scorrere a ogni misura della finestra, mai coperta (la pagina non apre
//! finestre) e ancorata al fondo dell'area della pagina, che non si sposta
//! quando il guscio mette un avviso sopra o quando la pagina aggiunge righe:
//! lo STOP sta nello stesso rettangolo dalla partenza all'arresto, e nessun
//! altro controllo ci va mai. Accanto (due colonne) o sopra (una colonna) lo
//! stato della prova, in uno spazio alto quanto il suo caso più alto: la barra
//! ha la stessa altezza in ogni stato, e la parte del corpo a schermo non cambia
//! quando una prova parte o arma la scheda. Il resto scorre sopra la barra.
//! Ogni giro, mentre una fase è attiva, il segnale di vita al worker; un tasto,
//! la finestra senza fuoco o la pagina lasciata fermano. La calibrazione degli
//! ESC è l'altro corpo, sotto lo stesso STOP e con la stessa sicurezza.
//!
//! Il tempo del giro (`Inputs::now`) è l'orologio vero (`Instant::now`), non il
//! tempo di egui come nel guscio: le età delle uscite e il conto alla rovescia
//! si misurano con gli istanti del worker. Le prove lo danno fisso.

mod esc;
mod safety;
mod test;
#[cfg(test)]
mod tests;

pub use esc::EscStore;
#[cfg(test)]
pub(crate) use esc::{
    today as esc_today, BOARD_NO_UID as ESC_BOARD_NO_UID, LEFT_POWERED as ESC_LEFT_POWERED,
    LEFT_UNPOWERED as ESC_LEFT_UNPOWERED, NO_APPDATA as ESC_NO_APPDATA,
    SIM_REGISTER as ESC_SIM_REGISTER,
};

use std::collections::HashMap;
use std::time::{Instant, SystemTime};

use eframe::egui::scroll_area::{DragScroll, ScrollBarVisibility, ScrollSource};
use eframe::egui::{pos2, vec2, Align, Layout, Rect, ScrollArea, Sense, Ui, UiBuilder};
use gc_core::calc::motors::{quad_map, rc_params_ok, spin_arm_pwm, MapError, QuadMap, RcCheck};
use gc_core::calib::motors::{MotorRequest, MotorSetup, MotorView};
use gc_core::calib::{CalError, CalRequest, Flow, Refusal};
use gc_core::checks::ParamLookup;
use gc_core::link::{Command, Gcs, Shared};
use gc_core::params::Download;
use gc_core::vehicle::StatusText;

use super::{Page, PageCx, PollCx};
use crate::calib_ui::{
    cal_layout, other_flow, pressed_key, session_texts, stop_button, BoardState, CalLayout,
    STOP_HEIGHT,
};
use crate::theme::{Face, Tokens};
use crate::widgets::ShowSettled;
use crate::widgets::{self, PANEL_GAP, SEGMENTED_H};

/// Quello che la pagina legge dalla copia del worker in un giro. I valori della
/// scheda solo a collegamento `Connected`: senza, «—» e nessun parametro.
#[derive(Debug, Clone)]
pub struct MotorSnapshot {
    /// Lo stato della scheda delle condizioni comuni delle calibrazioni.
    pub board: BoardState,
    /// Un'altra procedura in corso (accelerometri, livello, giroscopi,
    /// bussola, rapporto della bussola che aspetta).
    pub other_flow: Option<Flow>,
    /// Lo scarico dei parametri; `None` senza collegamento.
    pub download: Option<Download>,
    /// Il controllo dei parametri che il worker fa a ogni avvio.
    pub setup: Result<MotorSetup, CalError>,
    pub rc: RcCheck,
    pub map: Result<QuadMap, MapError>,
    /// `MOT_PWM_MIN` e `MOT_PWM_MAX` come letti (`None` se non letti o in dubbio).
    pub pwm_min: Option<f32>,
    pub pwm_max: Option<f32>,
    /// L'ultimo SERVO_OUTPUT_RAW con il suo arrivo (`Vehicle::servo_at`).
    pub servo: Option<([u16; 8], Instant)>,
    pub view: MotorView,
    /// Gli ultimi rifiuti del worker, dal più vecchio.
    pub refusals: Vec<Refusal>,
    /// Gli STATUSTEXT arrivati dalla partenza dell'ultima prova.
    pub texts: Vec<StatusText>,
    /// Quello che la calibrazione degli ESC legge in più.
    pub esc: esc::EscSnap,
}

impl MotorSnapshot {
    /// La copia del giro; `store` è il registro degli ESC, letto per la scheda
    /// collegata (`esc::board_of`), mai con il simulatore (`simulated`).
    pub fn read(s: &Shared, store: &EscStore, simulated: bool) -> MotorSnapshot {
        let board = BoardState::read(s);
        let connected = board.connected;
        let none: HashMap<String, f32> = HashMap::new();
        let params: &dyn ParamLookup = if connected { &s.params } else { &none };
        let view = s.calib.motors.clone();
        let esc_board = esc::board_of(s);
        let (need, last_date) = store.need(esc_board.as_deref().map_err(|e| *e), simulated, params);
        let texts = view.started_at.map_or_else(Vec::new, |since| {
            session_texts(&s.vehicle.texts, since)
                .into_iter()
                .cloned()
                .collect()
        });
        MotorSnapshot {
            board,
            other_flow: other_flow(s, &[Flow::Motors]),
            download: connected.then(|| s.params.state().clone()),
            setup: MotorSetup::from_params(params),
            rc: rc_params_ok(params),
            map: quad_map(params),
            pwm_min: params.value("MOT_PWM_MIN"),
            pwm_max: params.value("MOT_PWM_MAX"),
            servo: s
                .vehicle
                .servo
                .zip(s.vehicle.servo_at)
                .filter(|_| connected),
            view,
            refusals: s.calib.refusals.iter().cloned().collect(),
            texts,
            esc: esc::EscSnap {
                unpowered: s.calib.esc_unpowered,
                pwm_type: params.value("MOT_PWM_TYPE"),
                rc_speed: params.value("RC_SPEED"),
                safe_disarm: params.value("MOT_SAFE_DISARM"),
                esc_calibration: params.value("ESC_CALIBRATION"),
                spin_arm_pwm: spin_arm_pwm(params),
                need,
                last_date,
                board: esc_board,
            },
        }
    }
}

/// Quello che un giro della pagina chiede al worker.
#[derive(Debug, Default)]
pub struct Actions {
    pub requests: Vec<MotorRequest>,
    /// Fra le richieste c'è un avvio (sequenza, motore tenuto, ESC, rampa).
    pub start: bool,
    /// Gli altri comandi del giro: le conferme dell'operatore, la scrittura di
    /// `ESC_CALIBRATION`.
    pub commands: Vec<Command>,
    /// La calibrazione degli ESC è riuscita: si registra.
    pub save: bool,
    /// Il Quad X ha avuto la sua altezza riservata nella parte visibile del
    /// corpo: gli avvii possono partire (per le prove della disposizione).
    #[cfg(test)]
    pub drawn: bool,
}

/// Le due schede della pagina.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Tab {
    #[default]
    Test,
    Esc,
}

/// I nomi delle schede, nell'ordine di `Tab`.
pub const TABS: [&str; 2] = ["Prova motori", "Calibrazione ESC"];
/// Il segmentato spento.
pub const TABS_LOCKED: &str = "Si cambia scheda solo a motori fermi";

/// Quello che la pagina disegna in un giro, già letto.
pub struct Inputs<'a> {
    pub snap: &'a MotorSnapshot,
    /// L'istante del giro: lo stesso per ogni età e ogni conto alla rovescia.
    pub now: Instant,
    /// L'altezza dell'area della pagina, barra dello STOP compresa.
    pub page_h: f32,
}

/// Quello che la barra dello STOP ha disegnato in un giro.
struct Bar {
    /// Lo STOP premuto in questo giro.
    stop: bool,
    /// Il bordo alto della barra (lo stato o lo STOP).
    top: f32,
    /// Lo stato non sta nella barra (pagina più bassa della barra intera): va
    /// in cima al corpo che scorre.
    status_in_body: bool,
}

/// Lo stato della prova in `rect`, disegnato dal basso.
fn status_in(ui: &mut Ui, t: &Tokens, s: &MotorSnapshot, shifted: bool, rect: Rect) {
    let mut status_ui = ui.new_child(
        UiBuilder::new()
            .id_salt("motori, stato")
            .max_rect(rect)
            .layout(Layout::bottom_up(Align::Min)),
    );
    safety::status(
        &mut status_ui,
        t,
        &s.view,
        s.board.armed == Some(true),
        shifted,
    );
}

pub struct Motori {
    tab: Tab,
    test: test::MotorTest,
    esc: esc::EscCal,
    guard: safety::Guard,
    /// L'ultimo avvio mandato: i rifiuti da lì in poi sono suoi.
    asked_at: Option<Instant>,
    /// Un avvio mandato che il worker non ha ancora mostrato (`started_at`
    /// ancora quello di prima, nessun rifiuto): vale come una prova in corso.
    pending: Option<Option<SystemTime>>,
    /// L'ultima vista diceva una prova in corso o motori che possono girare.
    busy: bool,
}

impl Motori {
    pub fn new() -> Self {
        Motori {
            tab: Tab::Test,
            test: test::MotorTest::default(),
            esc: esc::EscCal::default(),
            guard: safety::Guard::default(),
            asked_at: None,
            pending: None,
            busy: false,
        }
    }

    /// Una prova in corso, motori che possono girare o un avvio mandato e non
    /// ancora visto: la pagina trattiene all'armamento, i tasti fermano, i giri
    /// non si fermano.
    fn running(&self) -> bool {
        self.busy || self.pending.is_some()
    }

    /// I giri continui (per il segnale di vita) solo con un motore che può
    /// girare, un avvio in attesa o la sequenza fra un motore e l'altro;
    /// altrimenti quelli del guscio.
    fn keeps_drawing(&self, view: &MotorView) -> bool {
        safety::live(view) || self.pending.is_some() || self.test.run.is_some()
    }

    /// L'avvio mandato è arrivato al worker: l'ha mostrato (un `started_at`
    /// nuovo) o l'ha rifiutato.
    fn settle(&mut self, s: &MotorSnapshot) {
        self.busy = s.view.busy().is_some();
        if let Some(before) = self.pending {
            let refused = test::refusal_since(s, self.asked_at).is_some();
            if s.view.started_at != before || refused {
                self.pending = None;
            }
        }
    }

    /// La barra dello STOP in fondo a `page`: lo STOP nell'angolo in basso (a
    /// destra con due colonne, a tutta larghezza con una), lo stato accanto o
    /// sopra, disegnato dal basso in uno spazio alto quanto il suo caso più
    /// alto (`safety::status_height`). Con una pagina più bassa della barra
    /// intera (la fascia del joypad può prendere più di metà della finestra)
    /// lo stato passa in cima al corpo che scorre, e la barra è il solo STOP:
    /// niente si disegna sopra la pagina. Niente qui dipende da quello che sta
    /// sopra né dallo stato della prova: solo dall'altezza e dalla larghezza
    /// della pagina.
    fn bar(
        ui: &mut Ui,
        t: &Tokens,
        s: &MotorSnapshot,
        shifted: bool,
        layout: CalLayout,
        page: Rect,
    ) -> Bar {
        let bottom = page.bottom();
        let (stop_rect, status_rect) = match layout {
            CalLayout::Side { main } => {
                let status_h = safety::status_height(ui, t, main);
                (
                    Rect::from_min_max(
                        pos2(page.left() + main + PANEL_GAP, bottom - STOP_HEIGHT),
                        page.right_bottom(),
                    ),
                    (status_h <= page.height()).then(|| {
                        Rect::from_min_max(
                            pos2(page.left(), bottom - status_h),
                            pos2(page.left() + main, bottom),
                        )
                    }),
                )
            }
            CalLayout::Stacked => {
                let status_h = safety::status_height(ui, t, page.width());
                let status_bottom = bottom - STOP_HEIGHT - PANEL_GAP;
                (
                    Rect::from_min_max(
                        pos2(page.left(), bottom - STOP_HEIGHT),
                        page.right_bottom(),
                    ),
                    (status_bottom - status_h >= page.top()).then(|| {
                        Rect::from_min_max(
                            pos2(page.left(), status_bottom - status_h),
                            pos2(page.right(), status_bottom),
                        )
                    }),
                )
            }
        };
        let mut stop_ui =
            ui.new_child(UiBuilder::new().id_salt("motori, STOP").max_rect(stop_rect));
        let stop = stop_button(&mut stop_ui, t, safety::live(&s.view));
        let mut top = stop_rect.top();
        if let Some(status_rect) = status_rect {
            status_in(ui, t, s, shifted, status_rect);
            top = top.min(status_rect.top());
        }
        Bar {
            stop,
            top,
            status_in_body: status_rect.is_none(),
        }
    }

    /// Disegna la pagina: la barra dello STOP in fondo, poi il corpo sopra, che
    /// scorre. Restituisce le richieste del giro: lo STOP prima di tutto, e con
    /// lo STOP nessun avvio.
    fn draw(&mut self, ui: &mut Ui, t: &Tokens, inp: &Inputs, gcs: &Gcs) -> Actions {
        let ctx = ui.ctx().clone();
        // Nessun controllo della pagina tiene il fuoco da tastiera: un tasto è
        // lo STOP, mai un clic su quello che ha il fuoco.
        if !ctx.text_edit_focused() {
            if let Some(id) = ctx.memory(|m| m.focused()) {
                ctx.memory_mut(|m| m.surrender_focus(id));
            }
        }
        let s = inp.snap;
        let area = ui.available_rect_before_wrap();
        let page = Rect::from_min_max(area.left_top(), pos2(area.right(), area.top() + inp.page_h));
        let layout = cal_layout(page.width());
        let shifted = self.test.shifted;
        let bar = Self::bar(ui, t, s, shifted, layout, page);
        let mut out = Actions::default();
        // Le schede in cima, fuori dallo scorrimento, se stanno sopra la barra.
        let tabs_rect = Rect::from_min_size(page.left_top(), vec2(page.width(), SEGMENTED_H));
        let tabs = tabs_rect.bottom() + PANEL_GAP <= bar.top;
        if tabs {
            self.tabs(ui, t, s, tabs_rect, &mut out);
        }
        let body_top = if tabs {
            tabs_rect.bottom() + PANEL_GAP
        } else {
            page.top()
        };
        // La parte visibile del corpo, sopra la barra (mai rovesciata).
        let body_bottom = (bar.top - PANEL_GAP).max(body_top);
        let body_rect =
            Rect::from_min_max(pos2(page.left(), body_top), pos2(page.right(), body_bottom));
        // Lo stato nel corpo, in cima, alto quanto il suo caso più alto: la
        // vista utile per il disegno e i comandi è quella sotto.
        let in_body = bar.status_in_body.then(|| {
            let width = match layout {
                CalLayout::Side { main } => main,
                CalLayout::Stacked => page.width(),
            };
            safety::status_height(ui, t, width)
        });
        let viewport_h = (body_rect.height() - in_body.map_or(0.0, |h| h + PANEL_GAP)).max(0.0);
        let refusal = test::refusal_since(s, self.asked_at);
        let body = test::Body {
            snap: s,
            now: inp.now,
            viewport_h,
            refusal,
            pending: self.pending.is_some(),
        };
        let tab = self.tab;
        let status_slot = |ui: &mut Ui| {
            if in_body.is_some() {
                // Misurato alla larghezza vera, dentro la barra di scorrimento.
                let width = ui.available_width();
                let h = safety::status_height(ui, t, width);
                let (rect, _) = ui.allocate_exact_size(vec2(width, h), Sense::hover());
                status_in(ui, t, s, shifted, rect);
            }
        };
        let columns = |ui: &mut Ui| match layout {
            CalLayout::Side { main } => {
                ui.horizontal_top(|ui| {
                    ui.spacing_mut().item_spacing.x = PANEL_GAP;
                    ui.vertical(|ui| {
                        ui.set_width(main);
                        ui.spacing_mut().item_spacing.y = PANEL_GAP;
                        status_slot(ui);
                        match tab {
                            Tab::Test => self.test.main(ui, t, &body, gcs, &mut out),
                            Tab::Esc => self.esc.main(ui, t, &body, &mut out),
                        }
                    });
                    ui.vertical(|ui| {
                        ui.set_width(ui.available_width());
                        ui.spacing_mut().item_spacing.y = PANEL_GAP;
                        match tab {
                            Tab::Test => self.test.side(ui, t, s),
                            Tab::Esc => self.esc.side(ui, t, s),
                        }
                    });
                });
            }
            CalLayout::Stacked => {
                ui.spacing_mut().item_spacing.y = PANEL_GAP;
                status_slot(ui);
                match tab {
                    Tab::Test => {
                        self.test.main(ui, t, &body, gcs, &mut out);
                        self.test.side(ui, t, s);
                    }
                    Tab::Esc => {
                        self.esc.main(ui, t, &body, &mut out);
                        self.esc.side(ui, t, s);
                    }
                }
            }
        };
        let body_ui = UiBuilder::new()
            .id_salt("motori, corpo")
            .max_rect(body_rect);
        // Niente scorrimento trascinando: una pressione su «Tieni premuto»
        // resta del pulsante. La barra sempre a schermo: la larghezza del corpo
        // non cambia quando una prova aggiunge righe, e i pulsanti non si
        // spostano sotto il puntatore.
        ui.scope_builder(body_ui, |ui| {
            // Alta quanto la vista anche sotto il minimo di egui (64 px): con
            // una pagina bassa non scende sopra lo STOP.
            ScrollArea::vertical()
                .auto_shrink([false, false])
                .min_scrolled_height(body_rect.height())
                .scroll_bar_visibility(ScrollBarVisibility::AlwaysVisible)
                .scroll_source(ScrollSource {
                    drag: DragScroll::Never,
                    ..ScrollSource::ALL
                })
                .show_settled(ui, columns);
        });
        ui.advance_cursor_after_rect(page);
        let watch = safety::Watch {
            displayed: !ctx.input(|i| i.viewport().minimized.unwrap_or(false)),
            focused: ctx.input(|i| i.focused),
            key: pressed_key(&ctx),
            stop_clicked: bar.stop,
            start_pending: self.pending.is_some() || out.start,
        };
        // Un tasto, il fuoco o la vista persi chiudono anche la sequenza, pure
        // fra un motore e l'altro, quando nessun motore gira.
        if watch.key.is_some() || !watch.displayed || !watch.focused {
            self.test.interrupt();
        }
        let mut requests = self.guard.requests(&s.view, watch);
        if requests.contains(&MotorRequest::Stop) {
            out.start = false;
            self.esc.local.asked_esc = false;
            self.test.interrupt();
        } else {
            requests.append(&mut out.requests);
        }
        Actions {
            requests,
            start: out.start,
            commands: out.commands,
            save: out.save,
            #[cfg(test)]
            drawn: out.drawn,
        }
    }

    /// Il segmentato delle schede in `rect`, spento con il motivo mentre un
    /// motore può essere comandato o un avvio aspetta. Il passaggio alla
    /// calibrazione degli ESC ritira la conferma delle eliche tolte (e con lei
    /// quella degli ESC spenti): per questa procedura si chiede di nuovo.
    fn tabs(&mut self, ui: &mut Ui, t: &Tokens, s: &MotorSnapshot, rect: Rect, out: &mut Actions) {
        let locked = safety::live(&s.view) || self.pending.is_some();
        let options: Vec<(Option<widgets::Icon>, &str)> = TABS.iter().map(|l| (None, *l)).collect();
        let selected = match self.tab {
            Tab::Test => 0,
            Tab::Esc => 1,
        };
        let mut row = ui.new_child(
            UiBuilder::new()
                .id_salt("motori, schede")
                .max_rect(rect)
                .layout(Layout::left_to_right(Align::Center)),
        );
        row.spacing_mut().item_spacing.x = 10.0;
        let chosen = row
            .add_enabled_ui(!locked, |ui| {
                widgets::segmented(ui, t, &options, selected, true)
            })
            .inner;
        if locked {
            row.add(
                eframe::egui::Label::new(
                    eframe::egui::RichText::new(TABS_LOCKED)
                        .font(Face::Body.font(12.5))
                        .color(t.tx2),
                )
                .wrap(),
            );
        }
        match chosen.filter(|_| !locked) {
            Some(0) => self.tab = Tab::Test,
            Some(_) => {
                self.tab = Tab::Esc;
                out.commands
                    .push(Command::Calib(CalRequest::PropsRemoved(false)));
            }
            None => {}
        }
    }
}

impl Default for Motori {
    fn default() -> Self {
        Self::new()
    }
}

impl Page for Motori {
    fn id(&self) -> &'static str {
        "esc"
    }

    fn title(&self) -> &'static str {
        "ESC e motori"
    }

    fn poll(&mut self, cx: &PollCx) {
        let snap = cx
            .gcs
            .read(|s| MotorSnapshot::read(s, cx.esc, cx.sim.is_some()));
        self.settle(&snap);
    }

    /// La prova motori arma la scheda da sola: mentre una prova può essere in
    /// corso la pagina resta (lasciarla manderebbe lo STOP). Se l'armamento è
    /// della prova lo dice il worker (`MotorView::armed_by_test`), e il guscio
    /// non mette l'avviso; ogni altro armamento ha l'avviso sopra la pagina.
    fn holds_on_arm(&self) -> bool {
        self.running()
    }

    fn ui(&mut self, ui: &mut Ui, cx: &mut PageCx) {
        let snap = cx
            .gcs
            .read(|s| MotorSnapshot::read(s, cx.esc, cx.sim.is_some()));
        self.settle(&snap);
        let now = cx.now;
        let inp = Inputs {
            snap: &snap,
            now,
            page_h: ui.available_height(),
        };
        let out = self.draw(ui, cx.tokens, &inp, cx.gcs);
        if out.start {
            self.test.shifted = false;
            self.asked_at = Some(now);
            self.pending = Some(snap.view.started_at);
        }
        for r in out.requests {
            cx.gcs.send(Command::Calib(CalRequest::Motor(r)));
        }
        for c in out.commands {
            cx.gcs.send(c);
        }
        if out.save {
            let date = esc::today();
            let store = &mut *cx.esc;
            let simulated = cx.sim.is_some();
            let start = self.esc.local.board.as_ref();
            let saved = cx.gcs.read(|s| {
                let board = esc::session_board(start, esc::board_of(s));
                esc::save(store, &s.params, &date, board, simulated)
            });
            self.esc.local.saved = Some(saved);
            self.esc.local.save_asked = false;
        }
        // Il segnale di vita va a ogni giro: i giri non si fermano finché una
        // prova può essere in corso.
        if self.keeps_drawing(&snap.view) {
            ui.ctx().request_repaint();
        }
    }

    /// Lasciando la pagina, lo STOP se una prova può essere in corso; il
    /// guscio manda subito dopo il ritiro delle eliche tolte.
    fn on_leave(&mut self, _gcs: &Gcs) -> Vec<Command> {
        let stop = self.running();
        self.test.holding = None;
        self.test.interrupt();
        self.pending = None;
        if stop {
            vec![Command::Calib(CalRequest::Motor(MotorRequest::Stop))]
        } else {
            Vec::new()
        }
    }
}
