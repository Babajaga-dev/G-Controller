//! Prove dell'applicazione intera, senza finestra: `GcApp` disegnato giro dopo giro
//! in un contesto egui, come lo disegna eframe. Il puntatore sui bordi (nessuna
//! freccia di ridimensionamento dove niente si ridimensiona), la stabilità dei
//! disegni (lo sfarfallio: due giri con lo stesso ingresso danno lo stesso disegno) e
//! il simulatore scelto nel riquadro di collegamento. La mappa della schermata di volo
//! fa partire il suo motore delle tessere come nel programma (`map::start_engine`),
//! con il servizio finto e una cartella della prova al posto di WinHTTP e della
//! cartella dell'utente.

use eframe::egui::epaint::{ClippedShape, TextShape};
use eframe::egui::{self, pos2, vec2, CursorIcon, Event, FullOutput, Pos2, Rect, Shape, Vec2};

use super::{GcApp, FLIGHT_PAGE, RAIL_NARROW, RAIL_WIDTH};
use crate::theme::{self, ThemeKind};
use crate::tiles::fake::{FakeServer, TempDir};

/// L'id della pagina Impostazioni.
const SETTINGS_PAGE: &str = "impostazioni";

/// Un passo di 60 Hz: il tempo di egui va avanti di tanto a ogni giro.
const STEP: f64 = 1.0 / 60.0;

/// Il servizio finto delle tessere e la cartella della cache della mappa di un
/// `Run`. Alla fine le richieste ferme nel finto si lasciano andare: i thread di rete
/// del motore escono.
pub(super) struct Tiles {
    pub(super) server: FakeServer,
    /// Il finto tiene ferme le richieste: la mappa si guarda mentre le tessere
    /// arrivano (le prime due arrivate, le due dopo in viaggio).
    arriving: bool,
    released: bool,
    /// Il posto del motore, lo stesso della mappa e delle Impostazioni, con la mappa
    /// predefinita salvata in `prefs` (dentro la cartella della prova).
    pub(super) slot: crate::pages::volo::TileSlot,
    pub(super) prefs: std::path::PathBuf,
    _cache: TempDir,
}

impl Drop for Tiles {
    fn drop(&mut self) {
        self.server.open();
    }
}

/// L'applicazione e il suo contesto, con il tempo di egui che va avanti a passi.
pub(super) struct Run {
    pub(super) ctx: egui::Context,
    pub(super) app: GcApp,
    window: eframe::Frame,
    time: f64,
    pub(super) size: Vec2,
    /// I pixel per punto dello schermo finto.
    ppp: f32,
    /// Il prossimo giro porta la richiesta di chiusura della finestra (`request_close`,
    /// `request_close_hidden`).
    closing: bool,
    /// Di quanto va avanti il tempo di egui a ogni giro: `STEP`, o il periodo del pilota
    /// nelle prove del joypad a passi (un giro dell'app per giro del pilota).
    pub(super) step: f64,
    pub(super) tiles: Tiles,
    /// Il collegamento e il veicolo finto a passi (`Run::with_bench`,
    /// `Run::with_simulator`): `None` con il collegamento vero.
    stepped: Option<Stepped>,
}

/// Il collegamento e il veicolo finto a passi di un `Run`, con l'ora da cui partono:
/// a ogni giro vanno all'ora del giro (la partenza più il tempo di egui), e l'app legge
/// quella (`GcApp::test_clock`). Un'ora sola per giro, nessun thread.
struct Stepped {
    net: gc_core::stepped::SteppedNet,
    start: (std::time::Instant, std::time::SystemTime),
}

impl Stepped {
    /// L'ora del giro al tempo di egui `time`.
    fn at(&self, time: f64) -> std::time::Instant {
        self.start.0 + std::time::Duration::from_secs_f64(time)
    }
}

impl Run {
    pub(super) fn new(kind: ThemeKind, size: Vec2) -> Run {
        Run::with_tiles(kind, size, FakeServer::tiles(), None)
    }

    /// Come `new`, con la mappa servita da `server` e, con `look_at`, ferma lì
    /// invece di seguire il drone.
    pub(super) fn with_tiles(
        kind: ThemeKind,
        size: Vec2,
        server: FakeServer,
        look_at: Option<gc_core::flight::geo::LatLon>,
    ) -> Run {
        shared();
        Run::without_lock(kind, size, server, look_at)
    }

    /// Come `with_tiles`, senza il lucchetto delle prove a tempo vero (`realtime`): per
    /// il thread aiutante di una prova che lo tiene già da sola e aspetta il thread
    /// (un lucchetto in comune preso dall'aiutante aspetterebbe la prova, e la prova
    /// lui).
    fn without_lock(
        kind: ThemeKind,
        size: Vec2,
        server: FakeServer,
        look_at: Option<gc_core::flight::geo::LatLon>,
    ) -> Run {
        let ctx = egui::Context::default();
        let cc = eframe::CreationContext::_new_kittest(ctx.clone());
        let mut app = GcApp::new(&cc, crate::Options::default());
        app.theme = kind;
        theme::apply(&ctx, kind);
        // Nessun tooltip entra per caso in una prova di disposizione: le prove che li
        // vogliono li rimettono (`with_tooltips`).
        ctx.all_styles_mut(|s| s.interaction.tooltip_delay = f32::INFINITY);
        let cache = TempDir::new("applicazione");
        // Un motore solo, come in `pages::registry`: la mappa e le Impostazioni.
        let prefs = cache.path().join("preferenze");
        std::fs::create_dir_all(&prefs).unwrap_or_else(|e| panic!("cartella della prova: {e}"));
        let tiles =
            crate::pages::volo::TileSlot::fake(server.fetchers(), cache.path().to_path_buf())
                .with_prefs_dir(Some(prefs.clone()));
        // La scheda video c'è, come nel programma: con il simulatore la schermata di
        // volo disegna la vista 3D (il contesto delle prove non la esegue).
        let mut volo =
            Some(crate::pages::volo::Volo::with_tiles(tiles.clone(), look_at).with_gpu(Ok(())));
        let mut settings = Some(crate::pages::impostazioni::Impostazioni::new(tiles.clone()));
        for page in &mut app.pages {
            if page.id() == FLIGHT_PAGE {
                if let Some(v) = volo.take() {
                    *page = Box::new(v);
                }
            } else if page.id() == SETTINGS_PAGE {
                if let Some(s) = settings.take() {
                    *page = Box::new(s);
                }
            }
        }
        Run {
            ctx,
            app,
            window: eframe::Frame::_new_kittest(),
            time: 0.0,
            size,
            ppp: 1.0,
            closing: false,
            step: STEP,
            tiles: Tiles {
                arriving: false,
                released: false,
                server,
                slot: tiles,
                prefs,
                _cache: cache,
            },
            stepped: None,
        }
    }

    /// Come `new`, collegata al veicolo finto con i parametri `params` (e `setup`
    /// chiamata prima che parta), tutti e due a passi sull'ora dei giri
    /// (`gc_core::stepped::SteppedNet`): nessun thread del collegamento, nessuna porta.
    /// Con `simulator` il finto è il simulatore del riquadro di collegamento, come dopo
    /// «Simulatore» e «Collega», e lo tiene il riquadro (`ConnPanel::simulator`);
    /// senza, lo tiene la prova.
    pub(super) fn stepped(
        kind: ThemeKind,
        size: Vec2,
        params: Vec<(String, f32)>,
        simulator: bool,
        setup: impl FnOnce(&gc_core::sim::FakeVehicle),
    ) -> (Run, gc_core::sim::FakeVehicle) {
        let mut run = Run::new(kind, size);
        let start = (std::time::Instant::now(), std::time::SystemTime::now());
        let (gcs, vehicle, net) =
            gc_core::stepped::SteppedNet::start(params, setup, simulator, start.0);
        // Il runtime del pilota parla con il collegamento nuovo.
        run.app.joypad = super::Joypad::start(&gcs, crate::Options::default(), &run.app.profile);
        run.app.gcs = gcs;
        run.stepped = Some(Stepped { net, start });
        (run, vehicle)
    }

    /// Come `new`, collegata al veicolo finto a passi (`stepped`), che la prova tiene.
    pub(super) fn with_bench(
        kind: ThemeKind,
        size: Vec2,
        params: Vec<(String, f32)>,
        setup: impl FnOnce(&gc_core::sim::FakeVehicle),
    ) -> (Run, gc_core::sim::FakeVehicle) {
        Run::stepped(kind, size, params, false, setup)
    }

    /// Come `new`, con il simulatore a passi già collegato (`stepped`): la scheda
    /// configurata del simulatore, senza memoria.
    pub(super) fn with_simulator(kind: ThemeKind, size: Vec2) -> Run {
        use gc_core::sim::{simulator_board, SimBoard};
        let (mut run, vehicle) = Run::stepped(
            kind,
            size,
            simulator_board(SimBoard::Configured),
            true,
            |_| {},
        );
        run.app.conn.attach_simulator(vehicle);
        run
    }

    /// L'ora del giro con il collegamento a passi (`stepped`): quella che l'app legge.
    pub(super) fn clock(&self) -> Option<std::time::Instant> {
        self.stepped.as_ref().map(|s| s.at(self.time))
    }

    /// Il collegamento e il finto a passi vanno all'ora del giro, e l'app la legge.
    fn advance_net(&mut self) {
        let time = self.time;
        if let Some(s) = &mut self.stepped {
            let now = s.at(time);
            s.net.run_to(now);
            self.app.test_clock = Some((now, s.start.1 + (now - s.start.0)));
        }
    }

    /// L'ora del collegamento: quella dei suoi passi, o quella vera con i thread veri.
    pub(super) fn net_now(&self) -> std::time::Instant {
        self.stepped
            .as_ref()
            .map_or_else(std::time::Instant::now, |s| s.net.now())
    }

    /// Aspetta `cond` senza giri dell'app (un'interfaccia ferma): il collegamento e il
    /// finto a passi vanno avanti da soli, e l'ora dell'app resta quella dell'ultimo giro;
    /// con i thread veri passa il tempo vero. Al più `limit` dell'ora del collegamento;
    /// `false` se non arriva.
    pub(super) fn net_until(
        &mut self,
        limit: std::time::Duration,
        cond: impl Fn(&Run) -> bool,
    ) -> bool {
        let end = self.net_now() + limit;
        loop {
            if cond(self) {
                return true;
            }
            let now = self.net_now();
            if now >= end {
                return false;
            }
            match &mut self.stepped {
                Some(s) => s.net.run_to(now + gc_core::stepped::NET_STEP),
                None => std::thread::sleep(std::time::Duration::from_millis(1)),
            }
        }
    }

    /// Lascia passare `d`: a passi, giri per `d` del tempo dei giri; con i thread veri,
    /// `d` di tempo vero.
    fn idle(&mut self, d: std::time::Duration) {
        if self.stepped.is_some() {
            self.wait(d.as_secs_f64());
        } else {
            std::thread::sleep(d);
        }
    }

    /// Un'attesa fra due giri di una prova che aspetta il collegamento: niente a passi
    /// (il giro dopo porta l'ora avanti), un attimo di tempo vero con i thread veri.
    fn breathe(&self) {
        if self.stepped.is_none() {
            std::thread::sleep(std::time::Duration::from_millis(5));
        }
    }

    /// Con i tooltip, che `new` toglie, dopo il ritardo di egui.
    pub(super) fn with_tooltips(self) -> Run {
        let delay = egui::style::Interaction::default().tooltip_delay;
        self.ctx
            .all_styles_mut(|s| s.interaction.tooltip_delay = delay);
        self
    }

    /// Giri per `secs` secondi del tempo di egui, senza eventi.
    pub(super) fn wait(&mut self, secs: f64) {
        let until = self.time + secs;
        while self.time < until {
            self.frame(Vec::new());
        }
    }

    /// Le tessere della mappa ancora senza texture nell'ultima vista.
    pub(super) fn map_missing(&self) -> Option<usize> {
        self.app
            .pages
            .iter()
            .find(|p| p.id() == FLIGHT_PAGE)
            .and_then(|p| p.map_missing())
    }

    /// Giri (con la schermata di volo aperta) finché `want` è vero: al più
    /// `WAIT_LIMIT` senza un passo avanti delle tessere (una richiesta nuova al finto, una
    /// tessera in meno da disegnare, una richiesta ferma in più o in meno), come
    /// `until_drawn`. Una scadenza sull'attesa intera cadeva sotto carico (otto
    /// applicazioni in parallelo nella prova lenta dello sfarfallio, ognuna con le sue
    /// tessere da fare e decodificare) mentre le tessere arrivavano ancora; una mappa
    /// ferma cade lo stesso, e una che non finisce mai cade a dieci volte `WAIT_LIMIT`.
    fn pump_until(&mut self, what: &str, mut want: impl FnMut(&Run) -> bool) {
        let progress = |run: &Run| {
            let held =
                (0..=gc_core::flight::tiles::MAX_IN_FLIGHT).find(|&n| run.tiles.server.holding(n));
            (run.tiles.server.asked().len(), run.map_missing(), held)
        };
        let mut seen = progress(self);
        let start = std::time::Instant::now();
        let mut end = start + crate::testkit::WAIT_LIMIT;
        while !want(self) {
            let step = progress(self);
            if step != seen {
                seen = step;
                end = std::time::Instant::now() + crate::testkit::WAIT_LIMIT;
            }
            let now = std::time::Instant::now();
            assert!(
                now < end && now < start + 10 * crate::testkit::WAIT_LIMIT,
                "{what}: tessere mai pronte ({seen:?})"
            );
            self.frame(Vec::new());
            std::thread::sleep(std::time::Duration::from_millis(5));
        }
    }

    /// Porta la mappa nello stato da guardare: tutte le tessere arrivate, oppure
    /// (`Tiles::arriving`) le prime due arrivate e le due dopo ferme in viaggio.
    pub(super) fn prepare_tiles(&mut self, what: &str) {
        if !self.tiles.arriving {
            self.pump_until(what, |run| run.map_missing() == Some(0));
            return;
        }
        if !self.tiles.released {
            self.pump_until(what, |run| run.tiles.server.holding(2));
            self.tiles.server.release();
            self.tiles.released = true;
        }
        self.pump_until(what, |run| {
            run.tiles.server.holding(2) && run.tiles.server.asked().len() >= 4
        });
    }

    /// Come `new`, su uno schermo con `ppp` pixel per punto.
    pub(super) fn scaled(kind: ThemeKind, size: Vec2, ppp: f32) -> Run {
        let mut run = Run::new(kind, size);
        run.ppp = ppp;
        run
    }

    /// Un clic sul testo `text`, che c'è una volta sola nel disegno.
    pub(super) fn click(&mut self, text: &str) {
        let out = self.frame(Vec::new());
        let at = only(&out, text)
            .unwrap_or_else(|| panic!("«{text}» non c'è o non è solo"))
            .center();
        let button = |pressed| Event::PointerButton {
            pos: at,
            button: egui::PointerButton::Primary,
            pressed,
            modifiers: egui::Modifiers::NONE,
        };
        self.frame(vec![Event::PointerMoved(at), button(true)]);
        self.frame(vec![button(false)]);
        // Il puntatore se ne va: nessun tooltip resta aperto sopra il disegno.
        self.frame(vec![Event::PointerGone]);
    }

    /// Giri finché il collegamento non è nello stato `want`.
    pub(super) fn until(&mut self, want: impl Fn(&gc_core::link::LinkState) -> bool) {
        for _ in 0..2000 {
            self.frame(Vec::new());
            if self.app.gcs.read(|s| want(&s.link.state)) {
                return;
            }
            self.breathe();
        }
        panic!("stato del collegamento non raggiunto");
    }

    /// Un giro con gli eventi dati.
    pub(super) fn frame(&mut self, events: Vec<Event>) -> FullOutput {
        self.time += self.step;
        self.advance_net();
        let mut input = egui::RawInput {
            screen_rect: Some(Rect::from_min_size(Pos2::ZERO, self.size)),
            time: Some(self.time),
            predicted_dt: self.step as f32,
            events,
            ..Default::default()
        };
        let root = input.viewports.entry(egui::ViewportId::ROOT).or_default();
        root.native_pixels_per_point = Some(self.ppp);
        if std::mem::take(&mut self.closing) {
            root.events.push(egui::ViewportEvent::Close);
        }
        let Self {
            ctx, app, window, ..
        } = self;
        // Come eframe: `App::logic` e poi `App::ui`, nello stesso passo.
        let mut output = ctx.run_ui(input, |ui| {
            eframe::App::logic(app, ui.ctx(), window);
            eframe::App::ui(app, ui, window);
        });
        output.textures_delta.clear();
        output
    }

    /// Un giro con la finestra ridotta a icona: eframe 0.37 chiama solo `App::logic`, senza
    /// un passo di egui (`update_logic_only` di `native/epi_integration.rs`).
    pub(super) fn hidden(&mut self) -> egui::LogicOutput {
        self.time += self.step;
        self.advance_net();
        let mut input = egui::RawInput {
            screen_rect: Some(Rect::from_min_size(Pos2::ZERO, self.size)),
            time: Some(self.time),
            ..Default::default()
        };
        let root = input.viewports.entry(egui::ViewportId::ROOT).or_default();
        root.native_pixels_per_point = Some(self.ppp);
        root.minimized = Some(true);
        if std::mem::take(&mut self.closing) {
            root.events.push(egui::ViewportEvent::Close);
        }
        let Self {
            ctx, app, window, ..
        } = self;
        ctx.run_logic(&input, |ctx| eframe::App::logic(app, ctx, window))
    }

    /// Un giro con la richiesta di chiusura della finestra (il clic sulla X, Alt+F4),
    /// simulata: nessuna finestra vera.
    pub(super) fn request_close(&mut self) -> FullOutput {
        self.closing = true;
        self.frame(Vec::new())
    }

    /// Come `request_close`, con la finestra ridotta a icona («Chiudi finestra» dalla barra
    /// delle applicazioni): solo `App::logic`, come `hidden`.
    pub(super) fn request_close_hidden(&mut self) -> egui::LogicOutput {
        self.closing = true;
        self.hidden()
    }

    /// Apre la pagina `id` e lascia finire le animazioni (il binario, lo scorrimento
    /// della sua lista): un secondo.
    pub(super) fn open(&mut self, id: &str) {
        self.app.current = id.to_string();
        for _ in 0..60 {
            self.frame(Vec::new());
        }
    }

    /// Apre la pagina `id` e gira finché il disegno è fermo (`settle`), di solito
    /// in meno di 15 giri invece dei 60 di `open`: il giro fermo.
    pub(super) fn open_settled(&mut self, id: &str, case: &str) -> FullOutput {
        self.app.current = id.to_string();
        self.settle(case)
    }

    /// Giri finché il disegno è fermo: egui non chiede un altro giro subito (nessuna
    /// animazione in corso: ogni animazione di egui lo chiede finché dura) e il giro
    /// è uguale a quello prima, fermo anche lui. Vale solo con un `Gcs` che non
    /// chiede giri lui (`quiet_gcs`): altrimenti ogni pubblicazione del
    /// collegamento sembra un'animazione. L'impronta (`print`) si fa solo dei giri
    /// fermi. Il giro fermo; dopo `SETTLE_LIMIT` giri il disegno che non si ferma è
    /// uno sfarfallio.
    pub(super) fn settle(&mut self, case: &str) -> FullOutput {
        let mut before: Option<Vec<String>> = None;
        for _ in 0..SETTLE_LIMIT {
            let out = self.frame(Vec::new());
            if repaint_now(&out) {
                before = None;
                continue;
            }
            let now = print(&out);
            if before.as_ref() == Some(&now) {
                return out;
            }
            before = Some(now);
        }
        panic!("{case}: il disegno non si ferma in {SETTLE_LIMIT} giri");
    }
}

/// I giri al più per fermarsi: due secondi del tempo dei giri, il doppio di `open`.
const SETTLE_LIMIT: usize = 120;

/// Il giro chiede a egui il giro dopo subito: un'animazione è in corso.
fn repaint_now(output: &FullOutput) -> bool {
    output
        .viewport_output
        .get(&egui::ViewportId::ROOT)
        .is_some_and(|v| v.repaint_delay.is_zero())
}

/// Le forme di un disegno in parole, nell'ordine in cui si disegnano: tipo, posto,
/// colore e testo. Due disegni uguali danno la stessa impronta.
pub(super) fn print(output: &FullOutput) -> Vec<String> {
    fn walk(clip: Rect, shape: &Shape, out: &mut Vec<String>) {
        match shape {
            Shape::Vec(shapes) => {
                for s in shapes {
                    walk(clip, s, out);
                }
            }
            Shape::Text(TextShape {
                pos,
                galley,
                fallback_color,
                override_text_color,
                ..
            }) => out.push(format!(
                "testo {:?} {:?} {:?} {:?} {:?} {:?}",
                clock_free(galley.text()),
                // Un testo che conta i secondi cambia larghezza con le sue cifre:
                // conta solo dove comincia.
                if counts_seconds(galley.text()) {
                    format!("{:?}", galley.rect.translate(pos.to_vec2()).min)
                } else {
                    format!("{:?}", galley.rect.translate(pos.to_vec2()))
                },
                fallback_color,
                override_text_color,
                clip,
                galley.rows.len()
            )),
            other => out.push(format!("{other:?} {clip:?}")),
        }
    }
    let mut out = Vec::new();
    for ClippedShape {
        clip_rect, shape, ..
    } in &output.shapes
    {
        walk(*clip_rect, shape, &mut out);
    }
    out
}

/// Il messaggio della fascia dei messaggi del volo che conta i secondi dalla perdita del
/// collegamento: va avanti da sola, come l'orologio.
const LOST_FOR: &str = "Collegamento perso da ";

/// Il testo conta i secondi (`LOST_FOR`): la sua larghezza cambia con le cifre.
pub(super) fn counts_seconds(text: &str) -> bool {
    text.starts_with(LOST_FOR)
}

/// L'orologio del piè di pagina va avanti da solo: le sue cifre non contano; nemmeno
/// quelle dei secondi della riga «Collegamento perso da N s» della fascia del volo.
pub(super) fn clock_free(text: &str) -> String {
    if let Some(rest) = text.strip_prefix(LOST_FOR) {
        let tail = rest.trim_start_matches(|c: char| c.is_ascii_digit());
        return format!("{LOST_FOR}N{tail}");
    }
    let b = text.as_bytes();
    let clock = b.len() == 8
        && b.iter().enumerate().all(|(i, c)| match i {
            2 | 5 => *c == b':',
            _ => c.is_ascii_digit(),
        });
    if clock {
        "hh:mm:ss".to_string()
    } else {
        text.to_string()
    }
}

/// Il primo punto in cui due impronte si separano, per il messaggio di una prova.
pub(super) fn first_difference(a: &[String], b: &[String]) -> String {
    let at = a.iter().zip(b).position(|(x, y)| x != y);
    match at {
        Some(i) => format!("forma {i}:\n  prima {}\n  dopo  {}", a[i], b[i]),
        None => format!("numero di forme: {} contro {}", a.len(), b.len()),
    }
}

/// Una delle frecce del ridimensionamento.
fn resizing(icon: CursorIcon) -> bool {
    format!("{icon:?}").starts_with("Resize")
}

/// Il cursore con il puntatore portato in `at`.
fn cursor_at(run: &mut Run, at: Pos2) -> CursorIcon {
    run.frame(vec![Event::PointerMoved(at)])
        .platform_output
        .cursor_icon
}

/// Una pagina finta che conta i giri del suo lavoro (`Page::poll`) e dice se ne ha ancora a
/// finestra nascosta.
struct Probe {
    polls: std::rc::Rc<std::cell::Cell<u32>>,
    busy: std::rc::Rc<std::cell::Cell<bool>>,
}

impl crate::pages::Page for Probe {
    fn id(&self) -> &'static str {
        "sonda"
    }
    fn title(&self) -> &'static str {
        "Sonda"
    }
    fn poll(&mut self, _cx: &crate::pages::PollCx) {
        self.polls.set(self.polls.get() + 1);
    }
    fn busy_while_hidden(&self) -> bool {
        self.busy.get()
    }
    fn ui(&mut self, _ui: &mut egui::Ui, _cx: &mut crate::pages::PageCx) {}
}

/// n5-2 della ri-revisione 5 del task 25: con la finestra ridotta a icona eframe chiama solo
/// `App::logic`. Il lavoro di ogni giro delle pagine (la prova al banco del joypad compresa)
/// va avanti anche allora, e il guscio chiede il giro dopo solo se una pagina ne ha ancora
/// bisogno: nessun giro continuo senza lavoro.
#[test]
fn a_minimized_window_keeps_the_pages_work_going() {
    let mut run = Run::new(ThemeKind::Dark, vec2(1360.0, 860.0));
    run.app.gcs = quiet_gcs();
    let polls = std::rc::Rc::new(std::cell::Cell::new(0));
    let busy = std::rc::Rc::new(std::cell::Cell::new(true));
    run.app.pages.push(Box::new(Probe {
        polls: polls.clone(),
        busy: busy.clone(),
    }));
    run.frame(Vec::new());
    // Un giro per passo di egui (un giro scartato e rifatto ne fa due).
    let shown = polls.get();
    assert!(shown >= 1, "a finestra visibile");
    for _ in 0..3 {
        let _ = run.hidden();
    }
    assert_eq!(
        polls.get(),
        shown + 3,
        "a finestra ridotta a icona, un giro per `logic`"
    );
    assert!(
        run.ctx.has_requested_repaint(),
        "una pagina ha lavoro: il giro dopo"
    );
    busy.set(false);
    let _ = run.hidden();
    assert_eq!(polls.get(), shown + 4);
    assert!(
        !run.ctx.has_requested_repaint(),
        "nessun lavoro: nessun giro chiesto"
    );
}

/// Il lavoro delle pagine a icona vale anche per la vista 3D del volo: eframe chiama solo
/// `App::logic`, e il `poll` di Volo vi fa il suo giro (libera il bersaglio della vista che
/// non si disegna più). Disegno, due giri a icona, disegno: dopo il disegno la scena c'è, i
/// giri a icona chiudono il suo giro, e il primo disegno al ritorno la rimette.
#[test]
fn a_minimized_window_runs_the_flight_view_round() {
    let mut run = simulating(ThemeKind::Dark, vec2(1360.0, 860.0), 1.0, FLIGHT_PAGE);
    let scene = |run: &Run| {
        run.app
            .pages
            .iter()
            .find(|p| p.id() == FLIGHT_PAGE)
            .and_then(|p| p.scene3d())
            .map(|(scene, _)| scene.rect)
    };
    run.frame(Vec::new());
    assert!(scene(&run).is_some(), "disegnata a finestra visibile");
    for _ in 0..2 {
        let _ = run.hidden();
        assert!(scene(&run).is_none(), "il giro a icona ha chiuso il giro");
    }
    run.frame(Vec::new());
    assert!(
        scene(&run).is_some(),
        "al ritorno il primo disegno la rimette"
    );
}

/// Niente in G-Controller si ridimensiona trascinando (DESIGN.md): né il bordo del
/// binario, largo o stretto, né un altro bordo di una pagina, tranne i due divisori
/// della schermata di volo (DESIGN.md, Divisori trascinabili). Il puntatore passa
/// sul bordo del binario e su una griglia fitta di tutta la finestra, in ogni pagina:
/// la freccia del ridimensionamento solo sopra un divisore, e sopra ogni divisore.
#[test]
fn no_border_shows_the_resize_arrow() {
    let size = vec2(1360.0, 860.0);
    let mut run = Run::new(ThemeKind::Dark, size);
    for page in &pages(&run) {
        run.open(page);
        let rail = if page == FLIGHT_PAGE {
            RAIL_NARROW
        } else {
            RAIL_WIDTH
        };
        for dx in [-3.0, -1.0, 0.0, 1.0, 3.0] {
            for y in [120.0, 430.0, 700.0] {
                let at = pos2(rail + dx, y);
                let icon = cursor_at(&mut run, at);
                assert!(
                    !resizing(icon),
                    "{page}: {icon:?} sul bordo del binario a {at:?}"
                );
            }
        }
        let dividers = dividers(&run, page);
        assert_eq!(dividers.is_empty(), page != FLIGHT_PAGE, "{page}: divisori");
        let mut y = 4.0;
        while y < size.y {
            let mut x = 4.0;
            while x < size.x {
                let at = pos2(x, y);
                let icon = cursor_at(&mut run, at);
                // egui prende il puntatore fino a `interact_radius` dal bordo di una
                // fascia: anche lì la freccia è del divisore.
                let near = run.ctx.global_style().interaction.interact_radius;
                let on_divider = dividers.iter().any(|d| d.expand(near).contains(at));
                assert!(
                    !resizing(icon) || on_divider,
                    "{page}: {icon:?} a ({x}, {y})"
                );
                x += 48.0;
            }
            y += 48.0;
        }
        for d in &dividers {
            let icon = cursor_at(&mut run, d.center());
            assert!(resizing(icon), "{page}: {icon:?} sul divisore {d:?}");
        }
    }
}

/// Le fasce dei divisori della pagina `id` nell'ultimo disegno.
fn dividers(run: &Run, id: &str) -> Vec<Rect> {
    run.app
        .pages
        .iter()
        .find(|p| p.id() == id)
        .map(|p| p.dividers())
        .unwrap_or_default()
}

/// Le pagine provate: tutte quelle registrate, una per voce del binario.
pub(super) fn pages(run: &Run) -> Vec<String> {
    run.app.pages.iter().map(|p| p.id().to_string()).collect()
}

/// Il lucchetto delle prove a tempo vero. Quelle che aprono un collegamento (un
/// finto sulla porta, il simulatore) hanno finestre in tempo vero (heartbeat a
/// 200 ms, `REARM_WATCH` di 5 s, la chiusura da sola della prova motori, la
/// pazienza dei giri), con il worker e il finto che sono thread veri. Lanciate
/// insieme alle altre (un thread per prova, quanti i processori, e le prove di
/// disposizione disegnano pagine intere a pieno carico) si rubano la CPU, e una
/// finestra scade perché un thread non ha girato, non perché il codice sbaglia.
/// Le prove a tempo vero (`realtime`) prendono il lucchetto da sole, una alla volta
/// e senza altre prove in corso; ogni altro `Run` lo prende in comune (`Run::with_tiles`),
/// e va avanti insieme agli altri finché nessuna prova a tempo vero aspetta.
static REALTIME: std::sync::RwLock<()> = std::sync::RwLock::new(());

/// Il lucchetto che una prova tiene, dalla prima volta che serve fino alla fine.
enum Held {
    /// In comune con le altre prove di disposizione.
    Shared(
        #[allow(dead_code, reason = "tenuto per la sua vita, mai letto")]
        std::sync::RwLockReadGuard<'static, ()>,
    ),
    /// Da sola.
    Alone(
        #[allow(dead_code, reason = "tenuto per la sua vita, mai letto")]
        std::sync::RwLockWriteGuard<'static, ()>,
    ),
}

thread_local! {
    /// Il lucchetto preso dalla prova di questo thread, lasciato quando il thread
    /// finisce, cioè alla fine della prova (dopo il `drop` del finto e del `Run`).
    static REALTIME_HELD: std::cell::RefCell<Option<Held>> =
        const { std::cell::RefCell::new(None) };
}

/// Il lucchetto in comune, per una prova che disegna e basta (`Run::with_tiles`): non
/// toglie niente a chi lo ha già, in comune o da solo. Un lucchetto avvelenato da una
/// prova fallita si usa lo stesso (non protegge dati, ordina le prove).
fn shared() {
    REALTIME_HELD.with(|held| {
        let mut held = held.borrow_mut();
        if held.is_none() {
            let guard = REALTIME.read().unwrap_or_else(|p| p.into_inner());
            *held = Some(Held::Shared(guard));
        }
    });
}

/// Prende il lucchetto da solo, fino alla fine della prova: aspetta che le altre
/// prove in corso finiscano, e nessuna parte finché c'è. Chi lo ha già non lo
/// riprende; chi ha quello in comune lo lascia prima di chiedere l'altro (due
/// prove che lo chiedessero tenendo il proprio in comune si aspetterebbero
/// per sempre). Da chiamare dal thread della prova, non da un thread aiutante,
/// che resterebbe fermo per sempre.
pub(super) fn realtime() {
    REALTIME_HELD.with(|held| {
        let mut held = held.borrow_mut();
        if matches!(*held, Some(Held::Alone(_))) {
            return;
        }
        *held = None;
        let guard = REALTIME.write().unwrap_or_else(|p| p.into_inner());
        *held = Some(Held::Alone(guard));
    });
}

/// Un indirizzo di loopback con una porta libera adesso, e il lucchetto delle prove
/// a tempo vero (`realtime`): chi prende una porta per un collegamento è una prova
/// a tempo vero. Per un thread della stessa prova, `loopback_port`.
pub(super) fn free_port() -> std::net::SocketAddr {
    realtime();
    loopback_port()
}

/// Come `free_port`, senza il lucchetto: per un thread aiutante di una prova che lo
/// ha già (un altro thread che lo chiedesse resterebbe fermo per sempre).
fn loopback_port() -> std::net::SocketAddr {
    std::net::UdpSocket::bind("127.0.0.1:0")
        .and_then(|s| s.local_addr())
        .expect("porta libera")
}

/// Uno stato del collegamento provato. Per l'attesa del drone, `waited` è da quanto
/// si aspetta all'inizio di ogni prova, nel tempo dei giri (non in quello vero, che
/// sotto carico corre di più): prima dei 5 s senza l'avviso del firewall, dopo con.
#[derive(Clone)]
pub(super) struct LinkCase {
    pub(super) name: &'static str,
    waited: Option<std::time::Duration>,
}

impl LinkCase {
    fn plain(name: &'static str) -> LinkCase {
        LinkCase { name, waited: None }
    }

    /// Prepara il giro dopo: l'attesa del drone riportata a `waited`. Il riquadro di
    /// collegamento deve aver già visto lo stato di adesso (un giro dopo il cambio:
    /// `drive_link_states` cambia stato senza giri).
    fn prepare(&self, run: &mut Run) {
        if let Some(waited) = self.waited {
            run.app.conn.set_waited(waited);
        }
    }
}

/// Se il disegno ha l'avviso del firewall (dopo 5 s di attesa del drone su UDP).
fn firewall_hint(output: &FullOutput) -> bool {
    crate::testkit::shapes(&output.shapes)
        .texts
        .iter()
        .any(|d| d.text.starts_with("Nessun drone da più di 5 s."))
}

/// I collegamenti provati senza dati che cambiano: non collegato, in attesa del drone
/// (UDP su una porta dove nessuno scrive) da poco e da più di 5 s, errore (la porta è
/// già presa) e collegamento perso (il veicolo finto fermato), con i dati che non
/// arrivano più. Il `Gcs` di `run` torna il suo alla fine.
pub(super) fn link_states(run: &mut Run, mut check: impl FnMut(&mut Run, &LinkCase)) {
    let own = run.app.gcs.clone();
    drive_link_states(&own, |case, shown| {
        run.app.gcs = shown.clone();
        check(run, case);
    });
    run.app.gcs = own;
}

/// Un `Gcs` che non chiede giri all'interfaccia: con lui `Run::settle` vede solo le
/// animazioni dell'interfaccia.
pub(super) fn quiet_gcs() -> gc_core::link::Gcs {
    gc_core::link::Gcs::start(Box::new(|| {}))
}

/// Porta il collegamento negli stati di `link_states`, uno dopo l'altro, senza giri,
/// e in ognuno chiama `at` con lo stato e il `Gcs` che lo mostra: `gcs`, o per il
/// collegamento perso un altro (`lost_link`), preparato intanto in un altro thread.
fn drive_link_states(gcs: &gc_core::link::Gcs, mut at: impl FnMut(&LinkCase, &gc_core::link::Gcs)) {
    use gc_core::link::{Command, LinkState};
    use gc_core::transport::Endpoint;
    use std::time::Duration;
    let lost = std::thread::spawn(lost_link);
    at(&LinkCase::plain("non collegato"), gcs);
    let listen = free_port();
    gcs.send(Command::Connect(Endpoint::Udp { listen }));
    wait_link(gcs, |l| l.state == LinkState::WaitingForVehicle);
    at(
        &LinkCase {
            name: "in attesa del drone da poco",
            waited: Some(Duration::ZERO),
        },
        gcs,
    );
    at(
        &LinkCase {
            name: "in attesa del drone da più di 5 s",
            waited: Some(Duration::from_secs(6)),
        },
        gcs,
    );
    gcs.send(Command::Disconnect);
    let taken = std::net::UdpSocket::bind("127.0.0.1:0").expect("porta");
    let listen = taken.local_addr().expect("indirizzo");
    gcs.send(Command::Connect(Endpoint::Udp { listen }));
    wait_link(gcs, |l| matches!(l.state, LinkState::Failed(_)));
    at(&LinkCase::plain("errore"), gcs);
    gcs.send(Command::Disconnect);
    wait_link(gcs, |l| l.state == LinkState::Disconnected);
    let (lost, settled) = lost
        .join()
        .unwrap_or_else(|panic| std::panic::resume_unwind(panic));
    wait_link(&lost, |l| l.heartbeat_age.is_some_and(|age| age > settled));
    at(&LinkCase::plain("collegamento perso"), &lost);
}

/// Il collegamento perso, fermo. Un `Gcs` (`quiet_gcs`) collegato al veicolo finto
/// per tre heartbeat (più del periodo del flusso più lento chiesto, 2 s), poi il
/// finto fermato, fino a Lost. Dopo Lost la telemetria ricevuta scade a pezzi, ogni
/// valore dopo la validità del suo flusso (`streams::valid_for`): con il `Gcs`,
/// l'età dell'ultimo heartbeat oltre la quale anche il valore ricevuto che vale di
/// più è scaduto (`expired_after`, dai messaggi visti nelle frequenze dal
/// collegamento a Lost, letti ogni 5 ms in una finestra di 2 s). Lo stato perso si
/// prova solo oltre quell'età, mai a metà delle scadenze.
fn lost_link() -> (gc_core::link::Gcs, std::time::Duration) {
    use gc_core::link::{Command, LinkState};
    use gc_core::transport::Endpoint;
    let lost = quiet_gcs();
    let listen = loopback_port();
    let fake = gc_core::sim::FakeVehicle::with_params(listen, Vec::new());
    lost.send(Command::Connect(Endpoint::Udp { listen }));
    let mut names = std::collections::BTreeSet::new();
    let mut beats = std::collections::BTreeSet::new();
    wait_link(&lost, |l| {
        names.extend(l.rate_by_msg.keys().copied());
        beats.extend(
            l.last_heartbeat_at
                .filter(|_| l.state == LinkState::Connected),
        );
        beats.len() > 3
    });
    drop(fake);
    wait_link(&lost, |l| {
        names.extend(l.rate_by_msg.keys().copied());
        l.state == LinkState::Lost
    });
    (lost, expired_after(&names))
}

/// Aspetta, senza giri, che le statistiche di `gcs` soddisfino `want`: al più un
/// minuto, più di ogni attesa del collegamento.
fn wait_link(gcs: &gc_core::link::Gcs, mut want: impl FnMut(&gc_core::link::LinkStats) -> bool) {
    let deadline = std::time::Instant::now() + std::time::Duration::from_secs(60);
    while !gcs.read(|s| want(&s.link)) {
        assert!(
            std::time::Instant::now() < deadline,
            "stato del collegamento non raggiunto: {:?}",
            gcs.read(|s| s.link.state.clone())
        );
        std::thread::sleep(std::time::Duration::from_millis(5));
    }
}

/// L'età dell'ultimo heartbeat oltre la quale ogni valore dei messaggi `names` è
/// scaduto: la validità più lunga fra i loro flussi, più due periodi
/// dell'heartbeat, perché l'ultimo messaggio di un flusso può arrivare dopo
/// l'ultimo heartbeat (al più un periodo, con un margine per il ritardo).
fn expired_after(names: &std::collections::BTreeSet<&str>) -> std::time::Duration {
    use gc_core::streams::{valid_for, STREAMS};
    use mavlink::dialects::ardupilotmega::MavMessage;
    use mavlink::Message;
    let longest = names
        .iter()
        .filter_map(|name| MavMessage::message_id_from_name(name))
        .map(valid_for)
        .max()
        .unwrap_or_default();
    let beat = STREAMS
        .iter()
        .find(|&&(id, _)| id == 0)
        .map_or(std::time::Duration::from_secs(1), |&(_, hz)| {
            std::time::Duration::from_secs_f32(1.0 / hz)
        });
    longest + 2 * beat
}

/// Da quando si guarda una pagina appena aperta.
#[derive(Clone, Copy)]
enum Opening {
    /// Dal giro in cui è ferma (`Run::open_settled`).
    Settled,
    /// Dopo i 60 giri di `open`, un secondo del tempo dei giri.
    Second,
}

/// Lo sfarfallio: con lo stesso ingresso e senza dati nuovi, ogni giro disegna la
/// stessa cosa del giro prima, in ogni pagina, senza e con la fascia d'allarme (il
/// caso peggiore, «tutto insieme»), in ogni stato del collegamento senza dati, nei due
/// temi e alle due finestre. Un giro diverso è un disegno che si vede
/// per un attimo (fino a 100 ms, il ridisegno successivo). Il tempo è solo quello dei
/// giri: l'attesa del drone, rimessa all'inizio di ogni pagina, resta sotto i 5 s
/// (nessun avviso del firewall in nessun giro) o sopra (l'avviso c'è) a qualunque
/// velocità della macchina.
///
/// La mappa della schermata di volo guarda un posto fisso in ogni stato (come
/// lasciata dall'utente), così ha le sue tessere anche senza posizione: in metà delle
/// applicazioni le guarda tutte arrivate, nell'altra metà mentre arrivano (due
/// arrivate, due in viaggio).
///
/// Le otto applicazioni (tema × finestra × tessere), ognuna con il suo contesto egui,
/// girano ognuna nel suo thread sullo stesso collegamento (`quiet_gcs`): il thread
/// principale porta il collegamento in ogni stato (`drive_link_states`, che lo
/// prova solo fermo), e le otto lo provano insieme. Niente dipende dai tempi del
/// thread del collegamento.
fn same_input_same_frame(opening: Opening) {
    use std::panic::{catch_unwind, resume_unwind, AssertUnwindSafe};
    use std::sync::{Barrier, Mutex, PoisonError};
    realtime();
    let gcs = quiet_gcs();
    let mut combos = Vec::new();
    for kind in [ThemeKind::Dark, ThemeKind::Light] {
        for size in crate::testkit::SIZES {
            for arriving in [false, true] {
                combos.push((kind, size, arriving));
            }
        }
    }
    // Lo stato da provare, `None` alla fine; la barriera segna l'inizio e la fine di
    // ogni prova.
    let now: Mutex<Option<(LinkCase, gc_core::link::Gcs)>> = Mutex::new(None);
    let barrier = Barrier::new(combos.len() + 1);
    std::thread::scope(|scope| {
        let threads: Vec<_> = combos
            .iter()
            .map(|&(kind, size, arriving)| {
                let (now, barrier) = (&now, &barrier);
                scope.spawn(move || {
                    let server = if arriving {
                        FakeServer::held()
                    } else {
                        FakeServer::tiles()
                    };
                    let mut run = Run::without_lock(kind, size, server, Some(looked_at()));
                    run.tiles.arriving = arriving;
                    let pages = pages(&run);
                    let mut failed = None;
                    loop {
                        barrier.wait();
                        let state = now.lock().unwrap_or_else(PoisonError::into_inner).clone();
                        let Some((case, shown)) = state else {
                            break;
                        };
                        run.app.gcs = shown;
                        if failed.is_none() {
                            let check = || check_state(&mut run, &pages, &case, opening);
                            failed = catch_unwind(AssertUnwindSafe(check)).err();
                        }
                        barrier.wait();
                    }
                    if let Some(panic) = failed {
                        resume_unwind(panic);
                    }
                })
            })
            .collect();
        // Un panico qui (uno stato non raggiunto) arriva quando i thread aspettano
        // l'inizio di una prova: la fine li fa uscire.
        let driven = catch_unwind(AssertUnwindSafe(|| {
            drive_link_states(&gcs, |case, shown| {
                *now.lock().unwrap_or_else(PoisonError::into_inner) =
                    Some((case.clone(), shown.clone()));
                barrier.wait();
                barrier.wait();
            });
        }));
        *now.lock().unwrap_or_else(PoisonError::into_inner) = None;
        barrier.wait();
        for thread in threads {
            if let Err(panic) = thread.join() {
                resume_unwind(panic);
            }
        }
        if let Err(panic) = driven {
            resume_unwind(panic);
        }
    });
}

/// Le pagine `pages` di `run` nello stato `case`, senza e con la fascia d'allarme:
/// ognuna, dal giro scelto da `opening`, sette giri uguali; l'avviso del firewall in
/// ogni giro guardato dell'attesa oltre i 5 s, in nessuno altrimenti.
fn check_state(run: &mut Run, pages: &[String], case: &LinkCase, opening: Opening) {
    let tiles = if run.tiles.arriving {
        "tessere in arrivo"
    } else {
        "tessere arrivate"
    };
    let everything = crate::banner::tests::every_state()
        .into_iter()
        .find(|c| c.name == "tutto insieme")
        .map(|c| c.status)
        .unwrap_or_else(|| unreachable!());
    for band in [None, Some(everything.clone())] {
        let what = format!(
            "{:?} {:?} {tiles} {}{}",
            run.app.theme,
            run.size,
            case.name,
            if band.is_some() {
                ", con la fascia"
            } else {
                ""
            }
        );
        run.app.status_override = band;
        run.app.band_state = crate::banner::BandState::default();
        check_pages(run, pages, case, opening, &what);
    }
    // La scheda «Calibrazione ESC» della pagina dei motori, scelta senza la
    // fascia (che a 1000×640 può lasciare la pagina senza il posto delle
    // schede), poi guardata senza e con la fascia; alla fine di nuovo la prova.
    let tab = |run: &mut Run, name: &str| {
        run.app.status_override = None;
        run.app.band_state = crate::banner::BandState::default();
        run.open_settled("esc", name);
        run.click(name);
    };
    tab(run, crate::pages::motori_tab(1));
    for band in [None, Some(everything)] {
        let what = format!(
            "{:?} {:?} {tiles} {}, calibrazione degli ESC{}",
            run.app.theme,
            run.size,
            case.name,
            if band.is_some() {
                ", con la fascia"
            } else {
                ""
            }
        );
        run.app.status_override = band;
        run.app.band_state = crate::banner::BandState::default();
        check_pages(run, &["esc".to_string()], case, opening, &what);
    }
    tab(run, crate::pages::motori_tab(0));
}

/// Le pagine `pages` di `run` nello stato `case` (detto `what`), come in `check_state`.
/// La pagina del joypad si guarda in ogni sua scheda, scelta con un clic sul selettore.
fn check_pages(run: &mut Run, pages: &[String], case: &LinkCase, opening: Opening, what: &str) {
    use crate::pages::joypad::{self, ui::Tab};
    // Il riquadro di collegamento vede lo stato di adesso.
    run.frame(Vec::new());
    let mut hinted = 0;
    for page in pages {
        case.prepare(run);
        let mut out = match opening {
            Opening::Settled => run.open_settled(page, &format!("{what} {page}")),
            Opening::Second => {
                run.open(page);
                run.frame(Vec::new())
            }
        };
        if page == FLIGHT_PAGE {
            run.prepare_tiles(&format!("{what} {page}"));
            out = run.settle(&format!("{what} {page}, tessere"));
        }
        hinted += same_frames(run, out, &format!("{what} {page}"));
        if page == joypad::ID {
            for tab in Tab::ALL.iter().skip(1).chain(Tab::ALL.first()) {
                // Ogni scheda dall'attesa del caso: le attese delle schede di prima non si
                // sommano (con sei schede passerebbero i 5 s dell'avviso).
                case.prepare(run);
                run.click(tab.label());
                let shown = format!("{what} {page}, scheda {}", tab.label());
                let out = match opening {
                    Opening::Settled => run.settle(&shown),
                    Opening::Second => {
                        run.wait(1.0);
                        run.frame(Vec::new())
                    }
                };
                hinted += same_frames(run, out, &shown);
            }
        }
    }
    match case.waited {
        Some(w) if w.as_secs() >= 5 => assert!(hinted > 0, "{what}: avviso mai disegnato"),
        _ => assert_eq!(hinted, 0, "{what}: avviso"),
    }
}

/// Dal giro `out`, sei giri uguali a lui; quante volte c'è l'avviso del firewall.
fn same_frames(run: &mut Run, out: FullOutput, what: &str) -> usize {
    let mut hinted = usize::from(firewall_hint(&out));
    let mut before = print(&out);
    for n in 0..6 {
        let out = run.frame(Vec::new());
        hinted += usize::from(firewall_hint(&out));
        let now = print(&out);
        assert!(
            now == before,
            "{what}, giro {n}: {}",
            first_difference(&before, &now)
        );
        before = now;
    }
    hinted
}

/// Il posto che la mappa guarda nelle prove dello sfarfallio.
fn looked_at() -> gc_core::flight::geo::LatLon {
    gc_core::flight::geo::LatLon::new(45.0703, 7.6869).unwrap_or_else(|| panic!("punto"))
}

/// La chiave delle Impostazioni arriva alla mappa: senza, Satellite è spento con la
/// sua frase e nessuna tessera Esri si chiede; con una chiave salvata (anche prima
/// del primo quadro) la frase sparisce e la mappa, che di fabbrica è Satellite, chiede
/// da sola le sue tessere con la chiave; tolta mentre la pagina è aperta, si torna a
/// Strade con la sua frase e nessuna richiesta Esri in più.
#[test]
fn the_saved_map_key_reaches_the_map() {
    use crate::keystore::ApiKey;
    use crate::pages::volo::NO_KEY;
    let esri = gc_core::flight::tiles::provider(gc_core::flight::tiles::Layer::Satellite).host;
    let esri_asked = |run: &Run| {
        let asked = run.tiles.server.asked();
        let all: Vec<_> = asked.iter().filter(|a| a.host == esri).cloned().collect();
        all
    };
    for before_first_frame in [false, true] {
        let case = format!("chiave data prima del primo quadro: {before_first_frame}");
        let size = vec2(1360.0, 860.0);
        let mut run = Run::with_tiles(
            ThemeKind::Dark,
            size,
            FakeServer::tiles(),
            Some(looked_at()),
        );
        let key = || ApiKey::parse("prova").unwrap_or_else(|_| panic!("formato"));
        if before_first_frame {
            run.app
                .map_key
                .save(key())
                .unwrap_or_else(|_| panic!("salvataggio"));
        }
        run.open(FLIGHT_PAGE);
        run.pump_until(&case, |run| run.map_missing() == Some(0));
        if !before_first_frame {
            // Senza chiave: la frase, e nessuna tessera Esri.
            assert_eq!(
                count(&run.frame(Vec::new()), NO_KEY),
                1,
                "{case}: senza chiave"
            );
            run.app
                .map_key
                .save(key())
                .unwrap_or_else(|_| panic!("salvataggio"));
        }
        // Con la chiave: niente frase, e la mappa chiede da sola le tessere Satellite
        // con la chiave.
        let out = run.frame(Vec::new());
        assert_eq!(count(&out, NO_KEY), 0, "{case}: «{NO_KEY}» con la chiave");
        run.pump_until(&case, |run| {
            run.map_missing() == Some(0) && !esri_asked(run).is_empty()
        });
        let asked = esri_asked(&run);
        assert!(!asked.is_empty(), "{case}: nessuna tessera Satellite");
        assert!(
            asked.iter().all(|a| a.keyed),
            "{case}: richiesta senza chiave"
        );
        // Tolta mentre la pagina è aperta: la frase, Strade e nessuna richiesta Esri in
        // più.
        run.app
            .map_key
            .remove()
            .unwrap_or_else(|_| panic!("rimozione"));
        let out = run.frame(Vec::new());
        assert_eq!(count(&out, NO_KEY), 1, "{case}: chiave tolta");
        run.pump_until(&case, |run| run.map_missing() == Some(0));
        let before = esri_asked(&run).len();
        for _ in 0..30 {
            run.frame(Vec::new());
        }
        assert_eq!(
            esri_asked(&run).len(),
            before,
            "{case}: Esri chiesto senza chiave"
        );
    }
}

/// Il clic vero sul selettore «Mappa predefinita» delle Impostazioni: la scelta cambia,
/// il file `mappa.json` si scrive (nella cartella della prova) e il segmento scelto si
/// vede nel quadro dopo; un secondo clic la riporta com'era.
#[test]
fn a_click_on_the_default_map_selector_changes_saves_and_shows_the_choice() {
    use gc_core::flight::prefs::{self, DefaultMap};
    const SATELLITE: &str = "Satellite (Esri)";
    const STREETS: &str = "Strade (OpenStreetMap)";
    let mut run = Run::with_tiles(
        ThemeKind::Dark,
        vec2(1360.0, 860.0),
        FakeServer::tiles(),
        None,
    );
    run.open(SETTINGS_PAGE);
    // Il segmento scelto è un rettangolo pieno, alto quanto i segmenti, dietro il testo.
    let shown = |run: &mut Run, label: &str| {
        let out = run.frame(Vec::new());
        let at = only(&out, label)
            .unwrap_or_else(|| panic!("«{label}» non c'è o non è solo"))
            .center();
        crate::testkit::shapes(&out.shapes)
            .frames
            .iter()
            .any(|f| (27.0..=29.0).contains(&f.height()) && f.width() < 400.0 && f.contains(at))
    };
    let file = |run: &Run| prefs::load_default_map(&run.tiles.prefs).0;
    assert_eq!(run.tiles.slot.default_map(), DefaultMap::Satellite);
    assert!(shown(&mut run, SATELLITE) && !shown(&mut run, STREETS));
    assert!(
        !run.tiles.prefs.join(prefs::MAP_FILE).exists(),
        "ancora niente"
    );
    run.click(STREETS);
    assert_eq!(run.tiles.slot.default_map(), DefaultMap::Streets);
    assert!(
        run.tiles.prefs.join(prefs::MAP_FILE).exists(),
        "file scritto"
    );
    assert_eq!(file(&run), DefaultMap::Streets);
    assert!(shown(&mut run, STREETS) && !shown(&mut run, SATELLITE));
    run.click(SATELLITE);
    assert_eq!(run.tiles.slot.default_map(), DefaultMap::Satellite);
    assert_eq!(file(&run), DefaultMap::Satellite);
    assert!(shown(&mut run, SATELLITE) && !shown(&mut run, STREETS));
}

/// Le Impostazioni nell'applicazione intera con la chiave in ogni stato: nessuna,
/// salvata e non ancora provata, accettata, rifiutata, non verificata senza rete.
/// L'esito arriva dal motore che la mappa usa (la mappa guarda Satellite, poi si
/// apre la pagina); con lo stesso ingresso ogni giro disegna lo stesso quadro, nei
/// due temi e alle due finestre, e la chiave finta non compare in nessun testo.
#[test]
fn the_settings_page_draws_the_same_frame_in_every_key_state() {
    use crate::keystore::ApiKey;
    const FINTA: &str = "nonunachiave";
    let squash = |s: &str| -> String { s.chars().filter(|c| !c.is_whitespace()).collect() };
    let esri = gc_core::flight::tiles::provider(gc_core::flight::tiles::Layer::Satellite).host;
    /// Il nome del caso, il servizio finto, se c'è una chiave salvata e la frase attesa.
    type KeyCase = (&'static str, fn() -> FakeServer, bool, &'static str);
    let cases: [KeyCase; 5] = [
        ("nessuna chiave", FakeServer::tiles, false, "NESSUNA CHIAVE"),
        (
            "non provata",
            FakeServer::tiles,
            true,
            "Non ancora provata con Esri",
        ),
        (
            "accettata",
            || FakeServer::accepting(FINTA),
            true,
            "Accettata da Esri",
        ),
        (
            "rifiutata",
            || FakeServer::accepting("unaltra"),
            true,
            "Rifiutata da Esri (HTTP 498)",
        ),
        (
            "non in linea",
            FakeServer::silent,
            true,
            "Non verificata: mappa non in linea.",
        ),
    ];
    for kind in [ThemeKind::Dark, ThemeKind::Light] {
        for size in crate::testkit::SIZES {
            for (name, server, key, want) in cases {
                let what = format!("{kind:?} {size:?} {name}");
                let mut run = Run::with_tiles(kind, size, server(), Some(looked_at()));
                if key {
                    run.app
                        .map_key
                        .save(ApiKey::parse(FINTA).unwrap_or_else(|_| panic!("formato")))
                        .unwrap_or_else(|_| panic!("salvataggio"));
                }
                if key && name != "non provata" {
                    // La mappa guarda Satellite (di fabbrica) finché Esri ha risposto (o
                    // no): un rifiuto ferma le richieste alla prima, «non in linea» ne
                    // vuole tre.
                    run.open(FLIGHT_PAGE);
                    let asks = if name == "non in linea" { 3 } else { 1 };
                    let end = std::time::Instant::now() + crate::testkit::WAIT_LIMIT;
                    while run
                        .tiles
                        .server
                        .asked()
                        .iter()
                        .filter(|a| a.host == esri)
                        .count()
                        < asks
                        || (name == "accettata" && run.map_missing() != Some(0))
                    {
                        assert!(std::time::Instant::now() < end, "{what}: Esri mai chiesto");
                        run.frame(Vec::new());
                        std::thread::sleep(std::time::Duration::from_millis(5));
                    }
                }
                run.open(SETTINGS_PAGE);
                let end = std::time::Instant::now() + crate::testkit::WAIT_LIMIT;
                loop {
                    let joined = squash(&drawn_texts(&run.frame(Vec::new())).concat());
                    if joined.contains(&squash(want)) {
                        break;
                    }
                    assert!(std::time::Instant::now() < end, "{what}: manca «{want}»");
                    std::thread::sleep(std::time::Duration::from_millis(5));
                }
                let out = run.settle(&what);
                let mut before = print(&out);
                for n in 0..6 {
                    let now = print(&run.frame(Vec::new()));
                    assert!(
                        now == before,
                        "{what}, giro {n}: {}",
                        first_difference(&before, &now)
                    );
                    assert!(
                        now.iter().all(|t| !t.contains(FINTA)),
                        "{what}: la chiave si vede"
                    );
                    before = now;
                }
            }
        }
    }
}

/// Ogni pagina guardata dal giro in cui è ferma, sette giri: quella che si muove
/// ancora non è ferma, e una che non si ferma in due secondi del tempo dei giri
/// (`SETTLE_LIMIT`) è uno sfarfallio.
#[test]
fn the_same_input_draws_the_same_frame() {
    same_input_same_frame(Opening::Settled);
}

/// Come `the_same_input_draws_the_same_frame`, ma ogni pagina guardata un secondo
/// dopo l'apertura (60 giri, come prima della prova rapida): copre anche quello che
/// cambiasse da solo fra il giro fermo e il secondo.
#[test]
#[ignore = "lenta: la fa girare il coordinatore all'unione"]
fn the_same_input_draws_the_same_frame_a_second_after_opening() {
    same_input_same_frame(Opening::Second);
}

/// Un tasto del puntatore premuto o lasciato in `at`.
fn button(at: Pos2, pressed: bool) -> Event {
    Event::PointerButton {
        pos: at,
        button: egui::PointerButton::Primary,
        pressed,
        modifiers: Default::default(),
    }
}

/// La schermata di volo con i divisori al minimo, alle misure iniziali (doppio clic) e
/// al massimo, trascinati con il puntatore: in ognuna, fermo il puntatore, lo stesso
/// ingresso dà lo stesso disegno (nessuno sfarfallio della mappa o dell'HUD), nei due
/// temi e alle due finestre; durante il trascinamento due quadri con il puntatore
/// fermo sono uguali, e i quadri senza ingresso non ne chiedono un altro subito.
#[test]
fn the_dividers_draw_the_same_frame_at_min_default_and_max() {
    for kind in [ThemeKind::Dark, ThemeKind::Light] {
        for size in crate::testkit::SIZES {
            let mut run = Run::with_tiles(kind, size, FakeServer::tiles(), Some(looked_at()));
            run.app.gcs = quiet_gcs();
            run.open_settled(FLIGHT_PAGE, "apertura");
            run.prepare_tiles("apertura");
            let what = format!("{kind:?} {size:?}");
            for vertical in [true, false] {
                for far in [-3000.0, 3000.0, 0.0] {
                    let split = dividers(&run, FLIGHT_PAGE);
                    let band = if vertical {
                        split.first()
                    } else {
                        split.get(1)
                    };
                    let at = band
                        .unwrap_or_else(|| panic!("{what}: senza il divisore"))
                        .center();
                    let case = format!("{what} verticale {vertical} a {far}");
                    run.frame(vec![Event::PointerMoved(at)]);
                    if far == 0.0 {
                        // Il doppio clic: le misure iniziali.
                        for _ in 0..2 {
                            run.frame(vec![button(at, true)]);
                            run.frame(vec![button(at, false)]);
                        }
                    } else {
                        let to = if vertical {
                            at + vec2(far, 0.0)
                        } else {
                            at + vec2(0.0, far)
                        };
                        run.frame(vec![button(at, true)]);
                        run.frame(vec![Event::PointerMoved(to)]);
                        let held = print(&run.frame(vec![Event::PointerMoved(to)]));
                        let again = print(&run.frame(vec![Event::PointerMoved(to)]));
                        assert!(
                            held == again,
                            "{case}, trascinando: {}",
                            first_difference(&held, &again)
                        );
                        run.frame(vec![button(to, false)]);
                    }
                    run.prepare_tiles(&case);
                    let mut before = print(&run.settle(&case));
                    for n in 0..6 {
                        let now = print(&run.frame(Vec::new()));
                        assert!(
                            now == before,
                            "{case}, giro {n}: {}",
                            first_difference(&before, &now)
                        );
                        before = now;
                    }
                }
            }
        }
    }
}

/// Il testo `text` nel disegno, se c'è una volta sola.
fn only(output: &FullOutput, text: &str) -> Option<Rect> {
    let shapes = crate::testkit::shapes(&output.shapes);
    let mut found = shapes.texts.iter().filter(|d| d.text == text);
    let first = found.next()?;
    found.next().is_none().then_some(first.rect)
}

/// Lo sfarfallio del riquadro di collegamento: quando cambia altezza (la riga dei
/// messaggi al secondo da collegati, un avviso) il pannello in fondo al binario non
/// deve disegnare nemmeno un giro con l'altezza vecchia. La versione, l'ultima riga
/// del binario, sta sempre allo stesso posto, giro dopo giro, dallo scollegato al
/// collegato e ritorno.
#[test]
fn the_connection_box_never_draws_a_frame_with_its_old_height() {
    use gc_core::link::{Command, LinkState};
    use gc_core::transport::Endpoint;
    let mut run = Run::new(ThemeKind::Dark, vec2(1360.0, 860.0));
    run.open("panoramica");
    let version = super::version_line();
    let at = only(&run.frame(Vec::new()), &version).expect("versione");
    let listen = free_port();
    let fake = gc_core::sim::FakeVehicle::with_params(listen, gc_core::sim::baseline_params());
    run.app.gcs.send(Command::Connect(Endpoint::Udp { listen }));
    let mut states = Vec::new();
    for n in 0..600 {
        let out = run.frame(Vec::new());
        let state = run.app.gcs.read(|s| s.link.state.clone());
        if states.last() != Some(&state) {
            states.push(state.clone());
        }
        let now = only(&out, &version).expect("versione");
        assert_eq!(now, at, "giro {n}, {state:?}");
        if state == LinkState::Connected && n > 120 {
            break;
        }
        std::thread::sleep(std::time::Duration::from_millis(5));
    }
    assert!(states.contains(&LinkState::Connected), "{states:?}");
    run.app.gcs.send(Command::Disconnect);
    drop(fake);
    for n in 0..30 {
        let out = run.frame(Vec::new());
        assert_eq!(only(&out, &version), Some(at), "scollegato, giro {n}");
    }
}

/// Lo stesso con l'avviso del firewall, che compare dopo 5 s di attesa del drone su
/// UDP e allunga il riquadro senza cambiare nient'altro dello schermo.
#[test]
fn the_firewall_hint_does_not_draw_a_frame_with_the_old_height() {
    use gc_core::link::{Command, LinkState};
    use gc_core::transport::Endpoint;
    {
        let mut run = Run::new(ThemeKind::Dark, vec2(1360.0, 860.0));
        run.open("panoramica");
        let version = super::version_line();
        let at = only(&run.frame(Vec::new()), &version).expect("versione");
        run.app.gcs.send(Command::Connect(Endpoint::Udp {
            listen: free_port(),
        }));
        run.until(|s| *s == LinkState::WaitingForVehicle);
        run.frame(Vec::new());
        run.app.conn.set_waited(std::time::Duration::from_secs(6));
        for n in 0..10 {
            let out = run.frame(Vec::new());
            assert!(firewall_hint(&out), "giro {n}: avviso");
            assert_eq!(only(&out, &version), Some(at), "giro {n}");
        }
    }
}

/// Nel binario stretto il riquadro di collegamento è un riquadro sopra la pagina:
/// quando l'avviso del firewall lo allunga, nessun giro lo disegna fuori posto.
#[test]
fn the_narrow_connection_panel_grows_without_a_wrong_frame() {
    use gc_core::link::{Command, LinkState};
    use gc_core::transport::Endpoint;
    let mut run = Run::new(ThemeKind::Dark, vec2(1360.0, 860.0));
    run.open(FLIGHT_PAGE);
    run.app.gcs.send(Command::Connect(Endpoint::Udp {
        listen: free_port(),
    }));
    run.until(|s| *s == LinkState::WaitingForVehicle);
    egui::Popup::open_id(&run.ctx, crate::conn::narrow_popup_id());
    let mut before = None;
    for _ in 0..5 {
        before = only(&run.frame(Vec::new()), "Scollega");
    }
    assert!(before.is_some(), "riquadro aperto");
    run.app.conn.set_waited(std::time::Duration::from_secs(6));
    let mut frames = Vec::new();
    for _ in 0..6 {
        let out = run.frame(Vec::new());
        frames.push(only(&out, "Scollega"));
    }
    for (n, f) in frames.iter().enumerate() {
        assert_eq!(*f, frames[frames.len() - 1], "giro {n}: {frames:?}");
    }
}

/// Il cambio del tema: il giro del clic non si mostra con il binario e la pagina
/// ancora nel tema vecchio sotto una barra già nel nuovo. Il giro del clic è uguale
/// al giro dopo.
#[test]
fn the_theme_switch_draws_no_mixed_frame() {
    for (from, word) in [(ThemeKind::Dark, "Chiaro"), (ThemeKind::Light, "Scuro")] {
        let mut run = Run::new(from, vec2(1360.0, 860.0));
        run.open("panoramica");
        let at = only(&run.frame(Vec::new()), word)
            .expect("scelta del tema")
            .center();
        let button = |pressed| Event::PointerButton {
            pos: at,
            button: egui::PointerButton::Primary,
            pressed,
            modifiers: egui::Modifiers::NONE,
        };
        run.frame(vec![Event::PointerMoved(at), button(true)]);
        let click = print(&run.frame(vec![button(false)]));
        assert_ne!(run.app.theme, from, "tema cambiato");
        let after = print(&run.frame(Vec::new()));
        assert!(
            click == after,
            "{from:?}: {}",
            first_difference(&click, &after)
        );
    }
}

/// Le scritte fisse di un disegno, quelle che compaiono una volta sola, con il loro
/// posto. Non sono fisse i valori (i testi con una cifra: due sensori possono
/// scambiarsi lo stesso numero), le etichette degli assi del drone, che seguono il
/// suo assetto, e i punti cardinali della rosa e del nastro della rotta
/// (`gc_core::flight::gauges::cardinal`), segni di una scala che gira con la prua.
pub(super) fn single_texts(output: &FullOutput) -> std::collections::BTreeMap<String, Rect> {
    let mut seen: std::collections::BTreeMap<String, Option<Rect>> = Default::default();
    let fixed = |text: &str| {
        !text.chars().any(|c| c.is_ascii_digit())
            && crate::drone::AXES.iter().all(|(_, label)| *label != text)
            && (0..4).all(|q| gc_core::flight::gauges::cardinal(q * 90) != Some(text))
    };
    for d in crate::testkit::shapes(&output.shapes)
        .texts
        .into_iter()
        .filter(|d| fixed(&d.text))
    {
        seen.entry(d.text)
            .and_modify(|r| *r = None)
            .or_insert(Some(d.rect));
    }
    seen.into_iter()
        .filter_map(|(text, rect)| rect.map(|r| (text, r)))
        .collect()
}

/// Da collegati, con la telemetria che cambia a ogni giro, cambiano solo i valori:
/// ogni testo che resta uguale (le etichette, i titoli, i pulsanti) resta allo stesso
/// posto, in ogni pagina, così niente salta mentre arrivano i dati. I messaggi della
/// scheda (STATUSTEXT) sono dati, non scritte fisse, e con loro l'intera riga (ora,
/// gravità, testo, nota «×N»): un messaggio nuovo va in cima all'elenco e sposta in giù
/// quelli di prima, e quando arriva dipende dal tempo vero
/// del finto (sotto carico anche nel mezzo dei giri della pagina dei messaggi).
#[test]
fn only_the_values_change_when_the_telemetry_changes() {
    use gc_core::link::LinkState;
    use gc_core::params::Download;
    // La scheda già allineata: con l'accensione a freddo posizione e casa restano «—» e la
    // prova non le vedrebbe cambiare.
    let (mut run, fake) = Run::with_bench(
        ThemeKind::Dark,
        vec2(1360.0, 860.0),
        gc_core::sim::baseline_params(),
        gc_core::sim::FakeVehicle::start_aligned,
    );
    let mut ready = false;
    for _ in 0..3000 {
        run.frame(Vec::new());
        ready = run.app.gcs.read(|s| {
            s.link.state == LinkState::Connected && matches!(s.params.state(), Download::Complete)
        });
        if ready {
            break;
        }
    }
    assert!(ready, "collegato con i parametri letti");
    let pages = pages(&run);
    for page in &pages {
        run.open(page);
        // La mappa segue il drone: le sue tessere arrivano durante il primo giro di
        // prova, poi si riprova con tutte arrivate.
        let rounds = if page == FLIGHT_PAGE { 2 } else { 1 };
        for round in 0..rounds {
            if round == 1 {
                run.prepare_tiles(page);
            }
            still_texts(&mut run, page);
        }
    }
    drop(fake);
}

/// Un giro della pagina aperta e le sue scritte fisse (`single_texts`). I pezzi delle
/// righe dei messaggi della scheda sono valori, non etichette: quando ne arriva uno
/// nuovo ogni riga scende e la stessa frase cambia posto. Si tolgono quelli che lo
/// stato tiene prima e dopo il giro (nei Messaggi la stessa fonte che li disegna,
/// `board_texts`); il titolo e le scritte della pagina restano.
fn fixed_texts(run: &mut Run) -> std::collections::BTreeMap<String, Rect> {
    // Di ogni messaggio della scheda si tolgono tutti i pezzi della riga, in ogni
    // pagina: il testo, la parola della gravità, l'ora e la nota «×N · la prima volta
    // alle …»; nei Messaggi anche le righe della cronologia, che si spostano quando la
    // lista cresce.
    let held = |run: &Run| {
        run.app.gcs.read(|s| {
            let at_now = std::time::SystemTime::now();
            let mut values = crate::pages::messaggi::board_texts(s, at_now);
            for t in &s.vehicle.texts {
                values.extend([
                    t.text.clone(),
                    crate::widgets::severity_word(t.severity).to_string(),
                    crate::fmt::stamp(t.at, at_now),
                    crate::fmt::stamp(t.first_at, at_now),
                ]);
            }
            values
        })
    };
    let is_note = |text: &str| text.starts_with('×') || text.contains("la prima volta alle");
    let mut values = held(run);
    let mut texts = single_texts(&run.frame(Vec::new()));
    values.extend(held(run));
    texts.retain(|text, _| !values.contains(text) && !is_note(text));
    texts
}

/// Dodici giri con la telemetria che cambia: i testi fissi della pagina `page` non
/// si muovono.
fn still_texts(run: &mut Run, page: &str) {
    let mut before = fixed_texts(run);
    // Dei segni che girano con la prua escono solo i punti cardinali: i titoli
    // degli strumenti e le scritte fisse si provano ancora, con quelle della mappa
    // (che seguendo il drone muove solo le tessere, la traccia e il drone).
    if page == "volo" {
        for title in [
            "ROTTA",
            "VARIOMETRO",
            "COMANDO MOTORI",
            "AVANTI",
            "Strade",
            "© OpenStreetMap contributors",
        ] {
            assert!(before.contains_key(title), "volo: «{title}» provato");
        }
    }
    if page == "messaggi" {
        let title = crate::pages::messaggi::HISTORY_TITLE;
        assert!(before.contains_key(title), "messaggi: «{title}» provato");
    }
    for n in 0..12 {
        run.idle(std::time::Duration::from_millis(40));
        let now = fixed_texts(run);
        for (text, rect) in &now {
            if let Some(old) = before.get(text) {
                assert!(
                    (old.min - rect.min).length() < 0.01,
                    "{page}, giro {n}: «{text}» da {old:?} a {rect:?}"
                );
            }
        }
        before = now;
    }
}

// ---------------------------------------------------------------------------
// Il simulatore scelto nel riquadro di collegamento.
// ---------------------------------------------------------------------------

/// Quante volte c'è il testo `text` nel disegno.
fn count(output: &FullOutput, text: &str) -> usize {
    crate::testkit::shapes(&output.shapes)
        .texts
        .iter()
        .filter(|d| d.text == text)
        .count()
}

/// Il pezzo `area` di un disegno, per le regole dei testi (`testkit::check`). Le
/// forme tutte fuori dal loro ritaglio non si vedono (le voci del binario sotto il
/// fondo della sua lista) e non contano.
fn shot(output: &FullOutput, area: Rect) -> crate::testkit::Shot {
    let seen: Vec<ClippedShape> = output
        .shapes
        .iter()
        .filter(|c| c.shape.visual_bounding_rect().intersects(c.clip_rect))
        .cloned()
        .collect();
    let shapes = crate::testkit::shapes(&seen);
    crate::testkit::Shot {
        texts: shapes.texts,
        frames: shapes.frames,
        lines: shapes.lines,
        icons: shapes.icons,
        open: shapes.open,
        area,
        height: area.height(),
    }
    .cut(area)
}

/// Un'applicazione con il simulatore a passi già collegato (`Run::with_simulator`),
/// sulla pagina `page`, con i parametri scaricati e i pezzi valutati.
pub(super) fn simulating(kind: ThemeKind, size: Vec2, ppp: f32, page: &str) -> Run {
    let mut run = Run::with_simulator(kind, size);
    run.ppp = ppp;
    run.open(page);
    if page == FLIGHT_PAGE {
        // Il riquadro di collegamento del binario stretto, aperto come dal clic.
        egui::Popup::open_id(&run.ctx, crate::conn::narrow_popup_id());
    }
    settled_simulator(&mut run);
    run
}

/// Come `simulating`, con il simulatore vero del riquadro di collegamento (scelto su una
/// porta libera di loopback e collegato con «Collega») e la memoria della scheda finta
/// in `memory` (mai la cartella dell'utente: le prove danno una cartella temporanea o
/// nessuna).
pub(super) fn simulating_with(
    kind: ThemeKind,
    size: Vec2,
    ppp: f32,
    page: &str,
    memory: gc_core::sim::SimMemory,
) -> Run {
    use gc_core::link::LinkState;
    let mut run = Run::scaled(kind, size, ppp);
    run.app.conn.set_sim_address(free_port());
    run.app.conn.set_sim_memory(memory);
    run.open(page);
    if page == FLIGHT_PAGE {
        egui::Popup::open_id(&run.ctx, crate::conn::narrow_popup_id());
    }
    run.click("Simulatore");
    run.click("Collega");
    run.until(|s| *s == LinkState::Connected);
    settled_simulator(&mut run);
    run
}

/// Lo stato fisso del simulatore collegato: parametri tutti scaricati e pezzi valutati,
/// poi qualche giro. Senza aspettarlo il giro controllato avrebbe i pezzi o no secondo
/// quanto ci mette lo scaricamento.
fn settled_simulator(run: &mut Run) {
    let mut ready = false;
    for _ in 0..4000 {
        run.frame(Vec::new());
        let complete = run
            .app
            .gcs
            .read(|s| matches!(s.params.state(), gc_core::params::Download::Complete));
        if complete && run.app.pieces.is_some() {
            ready = true;
            break;
        }
        run.breathe();
    }
    assert!(ready, "parametri del simulatore non scaricati");
    for _ in 0..5 {
        run.frame(Vec::new());
    }
}

/// Il cablaggio del pezzo ESC nel guscio: con il simulatore il registro degli
/// ESC veri non si legge (e non vale «nessuna calibrazione»): il pezzo dice
/// «Calibrazioni passate non lette» ed è «In dubbio», mai «Da fare» né «Fatto».
#[test]
fn the_esc_piece_is_not_read_with_the_simulator() {
    use gc_core::checks::PieceStatus;
    let run = simulating(ThemeKind::Dark, vec2(1360.0, 860.0), 1.0, "panoramica");
    let pieces = run.app.pieces.as_ref().expect("pezzi valutati");
    let esc = pieces.iter().find(|p| p.id == "esc").expect("pezzo ESC");
    assert_eq!(esc.status, PieceStatus::InDoubt, "{}", esc.detail);
    assert!(
        esc.detail.starts_with("Calibrazioni passate non lette"),
        "{}",
        esc.detail
    );
}

/// Il selettore ha tre scelte, UDP, TCP e Simulatore; con il simulatore il campo
/// dell'indirizzo lascia il posto all'indirizzo fisso di loopback.
#[test]
fn the_connection_box_offers_udp_tcp_and_the_simulator() {
    let mut run = Run::new(ThemeKind::Dark, vec2(1360.0, 860.0));
    run.open("panoramica");
    let out = run.frame(Vec::new());
    for word in ["UDP", "TCP", "Simulatore"] {
        assert_eq!(count(&out, word), 1, "{word}");
    }
    assert_eq!(count(&out, "ASCOLTA SU"), 1);
    run.click("Simulatore");
    let out = run.frame(Vec::new());
    assert_eq!(count(&out, "VEICOLO FINTO SU QUESTO PC"), 1);
    assert_eq!(count(&out, &super::SIM_ADDRESS.to_string()), 1);
    // Scelto ma non collegato: nessun dato, nessuna scritta.
    assert_eq!(count(&out, crate::conn::SIM_MARK), 0);
    assert!(!run.app.conn.simulating());
    run.click("TCP");
    assert_eq!(count(&run.frame(Vec::new()), "SCHEDA A"), 1);
}

/// Collega avvia il veicolo finto e ci si collega: la scritta «SIMULATORE» sta nel
/// riquadro e nel piè di pagina, e nella riga di stato della schermata di volo.
/// Mentre il simulatore è il collegamento il protocollo non si cambia (mai un
/// collegamento vero e il simulatore insieme). Scollega ferma il finto: il suo socket
/// è chiuso subito (i thread che lo tengono sono finiti) e quello della GCS si chiude
/// con il collegamento; la scritta sparisce.
#[test]
fn the_simulator_starts_with_connect_is_marked_and_stops_with_disconnect() {
    use gc_core::link::LinkState;
    let mut run = simulating_with(
        ThemeKind::Dark,
        vec2(1360.0, 860.0),
        1.0,
        "panoramica",
        gc_core::sim::SimMemory::Off,
    );
    let fake = run
        .app
        .conn
        .simulator()
        .and_then(|v| v.local_addr())
        .expect("veicolo finto acceso");
    assert!(fake.ip().is_loopback(), "{fake}");
    // Il collegamento si sa del simulatore: il runtime del pilota lo legge.
    assert!(run.app.gcs.read(|s| s.link.simulator));
    let out = run.frame(Vec::new());
    assert_eq!(
        count(&out, crate::conn::SIM_MARK),
        2,
        "riquadro e piè di pagina"
    );
    // Il protocollo non si cambia da collegati: il selettore non c'è, resta una riga
    // con l'indirizzo del veicolo finto.
    for word in ["UDP", "TCP", "Simulatore", "ASCOLTA SU"] {
        assert_eq!(count(&out, word), 0, "{word}");
    }
    assert_eq!(
        count(&out, &format!("Veicolo finto su {}", sim_address(&run))),
        1
    );
    assert!(run.app.conn.simulating());
    assert_eq!(
        run.app.conn.address_text(),
        format!("Simulatore {}", sim_address(&run))
    );
    run.open(FLIGHT_PAGE);
    let out = run.frame(Vec::new());
    let line = format!("Collegato · {}", crate::conn::SIM_MARK);
    assert_eq!(count(&out, &line), 1, "riga di stato del volo");
    assert_eq!(count(&out, crate::conn::SIM_MARK), 1, "piè di pagina");
    run.open("panoramica");
    let listen = sim_address(&run);
    run.click("Scollega");
    assert!(!run.app.conn.simulating());
    assert!(
        std::net::UdpSocket::bind(fake).is_ok(),
        "il socket del finto {fake} è ancora aperto"
    );
    run.until(|s| *s == LinkState::Disconnected);
    let mut free = false;
    for _ in 0..400 {
        if std::net::UdpSocket::bind(listen).is_ok() {
            free = true;
            break;
        }
        run.frame(Vec::new());
        std::thread::sleep(std::time::Duration::from_millis(5));
    }
    assert!(free, "il socket della GCS su {listen} è ancora aperto");
    assert_eq!(count(&run.frame(Vec::new()), crate::conn::SIM_MARK), 0);
}

/// L'indirizzo del simulatore del riquadro, letto dal testo del tooltip.
fn sim_address(run: &Run) -> std::net::SocketAddr {
    run.app
        .conn
        .address_text()
        .trim_start_matches("Simulatore ")
        .parse()
        .expect("indirizzo del simulatore")
}

/// Un collegamento al simulatore che non riesce (la porta di loopback è presa)
/// ferma il veicolo finto: resta l'errore, senza la scritta e senza un finto acceso.
#[test]
fn a_failed_simulator_link_stops_the_fake() {
    use gc_core::link::LinkState;
    realtime();
    let mut run = Run::new(ThemeKind::Dark, vec2(1360.0, 860.0));
    let taken = std::net::UdpSocket::bind("127.0.0.1:0").expect("porta");
    run.app
        .conn
        .set_sim_address(taken.local_addr().expect("indirizzo"));
    run.open("panoramica");
    run.click("Simulatore");
    run.click("Collega");
    run.until(|s| matches!(s, LinkState::Failed(_)));
    run.frame(Vec::new());
    assert!(!run.app.conn.simulating());
    assert_eq!(count(&run.frame(Vec::new()), crate::conn::SIM_MARK), 0);
}

/// Il valore di `name` che la GCS ha scaricato dal simulatore.
fn board_value(run: &Run, name: &str) -> Option<f32> {
    run.app.gcs.read(|s| s.params.get(name).map(|p| p.value))
}

/// Giri finché lo scaricamento è finito e `name` vale `value`: la GCS riscarica dopo
/// il riavvio della scheda finta come dopo uno vero.
fn until_board_value(run: &mut Run, name: &str, value: f32) {
    for _ in 0..12_000 {
        run.frame(Vec::new());
        let done = run.app.gcs.read(|s| {
            matches!(s.params.state(), gc_core::params::Download::Complete)
                && s.params.get(name).is_some_and(|p| p.value == value)
        });
        if done {
            return;
        }
        run.breathe();
    }
    panic!("{name} non è {value}: {:?}", board_value(run, name));
}

/// Un clic con il puntatore su `at`, e se un pulsante di egui l'ha preso (un pulsante
/// spento non dà l'evento): `PlatformOutput::events` ne ha il `Clicked`.
fn clicked_at(run: &mut Run, at: Pos2) -> bool {
    let button = |pressed| Event::PointerButton {
        pos: at,
        button: egui::PointerButton::Primary,
        pressed,
        modifiers: egui::Modifiers::NONE,
    };
    let down = run.frame(vec![Event::PointerMoved(at), button(true)]);
    let up = run.frame(vec![button(false)]);
    run.frame(vec![Event::PointerGone]);
    [down, up].iter().any(|o| {
        o.platform_output
            .events
            .iter()
            .any(|e| matches!(e, egui::output::OutputEvent::Clicked(_)))
    })
}

/// Il riquadro del simulatore ha «Scheda configurata» e «Scheda nuova»: la scheda finta
/// parte configurata (i controlli di Configura sono a posto, senza casi speciali), la
/// nuova ha i valori di fabbrica, la configurata torna ai consigliati, la GCS riscarica i
/// parametri e il file della scheda segue. Il clic passa dalla guardia del clic: subito
/// dopo che il pulsante è comparso non vale.
#[test]
fn the_board_buttons_replace_the_parameters_and_the_file_follows() {
    use crate::tiles::fake::TempDir;
    use gc_core::checks::PieceStatus;
    let dir = TempDir::new("scheda");
    let file = dir.path().join("scheda.parm");
    let mut run = simulating_with(
        ThemeKind::Dark,
        vec2(1360.0, 860.0),
        1.0,
        "panoramica",
        gc_core::sim::SimMemory::File(file.clone()),
    );
    let status = |run: &Run, id: &str| {
        run.app
            .pieces
            .as_ref()
            .and_then(|p| p.iter().find(|r| r.id == id))
            .map(|r| r.status)
    };
    assert_eq!(board_value(&run, "FS_GCS_ENABLE"), Some(1.0));
    assert_eq!(status(&run, "batteria"), Some(PieceStatus::Done));
    assert!(!file.exists(), "senza cambiamenti il file non c'è");
    let out = run.frame(Vec::new());
    for word in ["Scheda configurata", "Scheda nuova", "SCHEDA FINTA"] {
        assert_eq!(count(&out, word), 1, "{word}");
    }

    // Il pulsante compare sotto il puntatore fermo (come quando la pagina si sposta):
    // un clic subito dopo non vale; poi sì.
    let at = only(&run.frame(Vec::new()), "Scheda nuova")
        .map(|r| r.center())
        .expect("pulsante");
    run.frame(vec![Event::PointerMoved(at)]);
    run.app.conn.forget_board_buttons();
    run.frame(Vec::new());
    press_at(&mut run, at);
    let out = run.frame(Vec::new());
    assert_eq!(
        count(&out, crate::banner::REFUSED),
        1,
        "le parole del clic scartato"
    );
    assert!(
        !run.app.conn.simulator().is_some_and(|v| v.paused()),
        "il clic scartato ha riavviato la scheda"
    );
    run.wait(crate::banner::CLICK_GUARD + 0.05);
    let at = only(&run.frame(Vec::new()), "Scheda nuova")
        .map(|r| r.center())
        .expect("pulsante");
    // Un cambiamento in attesa, così il cambio di scheda scrive davvero, e lentamente.
    let vehicle = run.app.conn.simulator().expect("veicolo finto");
    vehicle.slow_board_writes(std::time::Duration::from_millis(200));
    vehicle.set_board_param("BATT_CAPACITY", 4300.0);
    vehicle.set_board_param("BATT_CAPACITY", 4400.0);
    assert!(
        clicked_at(&mut run, at),
        "il pulsante acceso non ha preso il clic"
    );
    // La scelta si dice in ogni giro, dal clic all'inizio del riavvio, anche se la scrittura
    // del file è lenta (200 ms, due volte: la scheda di prima e quella nuova).
    let mut said = 0;
    loop {
        let out = run.frame(Vec::new());
        let paused = run.app.conn.simulator().is_some_and(|v| v.paused());
        assert_eq!(
            count(&out, "Scheda riavviata con i valori di fabbrica"),
            1,
            "la scelta si dice mentre la scheda si riavvia (giro {said})"
        );
        said += 1;
        if paused {
            break;
        }
        assert!(said < 2000, "il riavvio non comincia");
        run.breathe();
    }
    until_board_value(&mut run, "FS_GCS_ENABLE", 0.0);
    assert_eq!(board_value(&run, "BATT_CAPACITY"), Some(3300.0));
    assert_ne!(status(&run, "batteria"), Some(PieceStatus::Done));
    let saved = std::fs::read_to_string(&file).expect("file");
    assert!(saved.contains("FS_GCS_ENABLE,0\n"), "{saved}");

    run.wait(crate::banner::CLICK_GUARD + 0.05);
    run.click("Scheda configurata");
    until_board_value(&mut run, "FS_GCS_ENABLE", 1.0);
    assert_eq!(board_value(&run, "BATT_CAPACITY"), Some(5000.0));
    for _ in 0..30 {
        run.frame(Vec::new());
    }
    assert_eq!(status(&run, "batteria"), Some(PieceStatus::Done));
    let saved = std::fs::read_to_string(&file).expect("file");
    assert!(saved.contains("FS_GCS_ENABLE,1\n"), "{saved}");
}

/// Con la scheda finta armata i due pulsanti sono spenti e il motivo è scritto una volta:
/// il clic non cambia niente.
#[test]
fn the_board_buttons_are_off_while_the_board_is_armed() {
    let mut run = armed_simulator(
        ThemeKind::Dark,
        vec2(1360.0, 860.0),
        "panoramica",
        gc_core::sim::SimMemory::Unavailable(long_note()),
    );
    let out = run.frame(Vec::new());
    assert_eq!(count(&out, gc_core::sim::RESET_ARMED), 1);
    assert_eq!(count(&out, &long_note()), 1, "la frase della memoria");
    run.wait(crate::banner::CLICK_GUARD + 0.05);
    let at = only(&run.frame(Vec::new()), "Scheda nuova")
        .map(|r| r.center())
        .expect("pulsante");
    assert!(
        !clicked_at(&mut run, at),
        "il pulsante spento ha preso il clic"
    );
    for _ in 0..30 {
        run.frame(Vec::new());
    }
    let vehicle = run.app.conn.simulator().expect("veicolo finto");
    assert!(!vehicle.reset_pending() && !vehicle.paused());
}

/// Con il simulatore collegato nessun testo del riquadro di collegamento, del piè di
/// pagina e della riga di stato del volo è tagliato o sovrapposto: binario largo e
/// stretto (dove il riquadro è sopra la pagina), le due finestre, i due temi, le
/// scale (100, 125, 150 e 200 %).
#[test]
fn the_simulator_mark_draws_whole() {
    for kind in [ThemeKind::Dark, ThemeKind::Light] {
        for size in crate::testkit::SIZES {
            for ppp in crate::testkit::SCALES {
                simulator_box_draws_whole(kind, size, ppp);
            }
        }
    }
}

/// La frase della memoria che il riquadro mostra al suo più alto: quella di un `APPDATA`
/// mancante.
fn long_note() -> String {
    match crate::conn::ConnPanel::sim_memory_in(None) {
        gc_core::sim::SimMemory::Unavailable(words) => words,
        other => panic!("senza APPDATA la scheda non si ricorda: {other:?}"),
    }
}

/// Il simulatore collegato su `page` con la scheda armata (senza failsafe radio e della
/// GCS, che la disarmerebbero anche con un PC sotto carico), finché la GCS l'ha vista.
fn armed_simulator(
    kind: ThemeKind,
    size: Vec2,
    page: &str,
    memory: gc_core::sim::SimMemory,
) -> Run {
    let mut run = simulating_with(kind, size, 1.0, page, memory);
    let vehicle = run.app.conn.simulator().expect("veicolo finto");
    vehicle.set_board_param("FS_THR_ENABLE", 0.0);
    vehicle.set_board_param("FS_GCS_ENABLE", 0.0);
    vehicle.set_armed(true);
    // Finché la GCS ha visto l'armamento: lo vede il guscio, che apre la schermata di
    // volo.
    for _ in 0..4000 {
        run.frame(Vec::new());
        if run.app.gcs.read(|s| s.vehicle.armed) && run.app.current == FLIGHT_PAGE {
            break;
        }
        run.breathe();
    }
    assert!(
        run.app
            .conn
            .simulator()
            .is_some_and(|v| v.can_reset_board().is_err())
            && run.app.current == FLIGHT_PAGE,
        "la scheda finta non è armata"
    );
    // Si torna alla pagina che si guarda.
    run.open(page);
    if page == FLIGHT_PAGE {
        egui::Popup::open_id(&run.ctx, crate::conn::narrow_popup_id());
    }
    for _ in 0..5 {
        run.frame(Vec::new());
    }
    run
}

/// Il riquadro del binario largo di `out` senza testi tagliati o sovrapposti, dal posto
/// dello stato del collegamento in giù.
fn check_rail_foot(out: &FullOutput, size: Vec2, case: &str) {
    let state = crate::testkit::shapes(&out.shapes)
        .texts
        .into_iter()
        .find(|d| d.text.starts_with("Collegamento") || d.text == "Collegato")
        .filter(|d| d.rect.right() < RAIL_WIDTH)
        .expect("stato nel riquadro")
        .rect;
    let foot = Rect::from_min_max(
        pos2(0.0, state.top() - 12.0),
        pos2(RAIL_WIDTH - 1.0, size.y),
    );
    crate::testkit::check(&shot(out, foot), case);
}

/// Il riquadro del simulatore al suo più alto, alle due misure e nei due temi (scala
/// 100 %, le altre le copre `the_simulator_mark_draws_whole`):
/// 1. file con righe scartate (una frase, con l'elenco dei nomi e «e altri N») o rovinato (la
///    frase con il nome del file messo da parte), un salvataggio che non riesce (la frase
///    del sistema, mai il percorso) e «Scheda riavviata con …»;
/// 2. file rovinato, un salvataggio che non riesce e la scheda armata con i due pulsanti
///    spenti e il motivo.
///
/// Mai insieme: «Scheda riavviata» e «armata» si escludono.
#[test]
fn the_simulator_box_draws_whole_in_its_tallest_states() {
    use crate::tiles::fake::TempDir;
    use gc_core::sim::SimMemory;
    for kind in [ThemeKind::Dark, ThemeKind::Light] {
        for size in crate::testkit::SIZES {
            let case = crate::testkit::case(size, kind, 1.0, "simulatore");
            // 1. Righe scartate o file rovinato, salvataggio fallito, scheda che si riavvia.
            let mut dropped: String = (1..=7).map(|i| format!("NOME_{i},1\n")).collect();
            dropped.push_str("BATT_CAPACITY,nan\nBATT_MONITOR,4\nBATT_MONITOR,5\n");
            for (what, text) in [
                ("righe scartate", dropped),
                ("file rovinato", "questa riga no\n".to_string()),
            ] {
                let dir = TempDir::new("scheda");
                let file = dir.path().join("scheda.parm");
                std::fs::write(&file, text).expect("file");
                let mut run =
                    simulating_with(kind, size, 1.0, "panoramica", SimMemory::File(file.clone()));
                // Il posto del file diventa una cartella: la rinomina del salvataggio non può riuscire.
                let _ = std::fs::remove_file(&file);
                std::fs::create_dir(&file).expect("cartella");
                run.app
                    .conn
                    .simulator()
                    .expect("veicolo finto")
                    .set_board_param("BATT_CAPACITY", 4000.0);
                for _ in 0..4000 {
                    run.frame(Vec::new());
                    if run
                        .app
                        .conn
                        .simulator()
                        .is_some_and(|v| v.board_notes().len() == 2)
                    {
                        break;
                    }
                    run.breathe();
                }
                let notes = run
                    .app
                    .conn
                    .simulator()
                    .expect("veicolo finto")
                    .board_notes();
                assert_eq!(notes.len(), 2, "{case}: {notes:?}");
                assert!(
                    notes[1].contains("Salvataggio della scheda finta non riuscito"),
                    "{case}: {notes:?}"
                );
                assert!(
                    !notes[1].contains(dir.path().to_string_lossy().as_ref()),
                    "{case}: il percorso nella frase: {notes:?}"
                );
                run.wait(crate::banner::CLICK_GUARD + 0.05);
                run.click("Scheda nuova");
                // Il riquadro cambia altezza con la frase che compare: si aspetta il giro fermo.
                for _ in 0..4 {
                    run.frame(Vec::new());
                }
                let out = run.frame(Vec::new());
                let texts = drawn_texts(&out);
                let words = "Scheda riavviata con i valori di fabbrica";
                assert_eq!(
                    texts.iter().filter(|t| t.as_str() == words).count(),
                    1,
                    "{case}: {words}"
                );
                for note in &notes {
                    assert_eq!(count(&out, note), 1, "{case}: {note}");
                }
                check_rail_foot(&out, size, &format!("{case}, {what} e salvataggio"));
                drop(run);
            }
            // 2. File rovinato, salvataggio fallito e scheda armata.
            let dir = TempDir::new("scheda");
            let file = dir.path().join("scheda.parm");
            std::fs::write(&file, "questa riga no\n").expect("file");
            let mut run = armed_simulator(kind, size, "panoramica", SimMemory::File(file.clone()));
            // Il file rovinato è stato messo da parte e l'armo ne ha scritto uno nuovo: al suo
            // posto una cartella, e il salvataggio non può riuscire.
            let _ = std::fs::remove_file(&file);
            std::fs::create_dir(&file).expect("cartella");
            run.app
                .conn
                .simulator()
                .expect("veicolo finto")
                .set_board_param("BATT_CAPACITY", 4000.0);
            for _ in 0..4000 {
                run.frame(Vec::new());
                if run
                    .app
                    .conn
                    .simulator()
                    .is_some_and(|v| v.board_notes().len() == 2)
                {
                    break;
                }
                run.breathe();
            }
            let notes = run
                .app
                .conn
                .simulator()
                .expect("veicolo finto")
                .board_notes();
            assert_eq!(notes.len(), 2, "{case}: {notes:?}");
            for _ in 0..4 {
                run.frame(Vec::new());
            }
            let out = run.frame(Vec::new());
            for words in [
                notes[0].as_str(),
                notes[1].as_str(),
                gc_core::sim::RESET_ARMED,
            ] {
                assert_eq!(count(&out, words), 1, "{case}: {words}");
            }
            check_rail_foot(
                &out,
                size,
                &format!("{case}, file rovinato, salvataggio fallito e armata"),
            );
        }
    }
}

/// All'uscita del programma (`App::on_exit`) la scheda finta scrive sul file i cambiamenti
/// ancora in attesa (a un cambiamento dopo l'altro, entro 300 ms) e il simulatore è fermo.
#[test]
fn leaving_the_app_writes_the_waiting_parameters_of_the_fake_board() {
    use crate::tiles::fake::TempDir;
    let dir = TempDir::new("scheda");
    let file = dir.path().join("scheda.parm");
    let mut run = simulating_with(
        ThemeKind::Dark,
        vec2(1360.0, 860.0),
        1.0,
        "panoramica",
        gc_core::sim::SimMemory::File(file.clone()),
    );
    let vehicle = run.app.conn.simulator().expect("veicolo finto");
    // Il primo cambiamento si scrive subito; il secondo, subito dopo, aspetta.
    vehicle.set_board_param("BATT_CAPACITY", 4100.0);
    let end = std::time::Instant::now() + std::time::Duration::from_secs(60);
    while !std::fs::read_to_string(&file).is_ok_and(|t| t.contains("BATT_CAPACITY,4100\n")) {
        assert!(
            std::time::Instant::now() < end,
            "il file non ha il primo valore"
        );
        std::thread::sleep(std::time::Duration::from_millis(2));
    }
    vehicle.slow_board_writes(std::time::Duration::from_millis(0));
    vehicle.set_board_param("BATT_CAPACITY", 4200.0);
    // Il gancio vale dal prossimo giro del finto: si aspetta che sia valso (un fatto),
    // perché fermato prima del giro il cambiamento non è mai arrivato sulla scheda e
    // non c'è niente da scrivere. Il tetto è solo per non restare fermi.
    let end = std::time::Instant::now() + crate::testkit::WAIT_LIMIT;
    while vehicle.board_param_change_waiting() {
        assert!(
            std::time::Instant::now() < end,
            "il finto non ha preso il valore"
        );
        std::thread::sleep(std::time::Duration::from_millis(1));
    }
    eframe::App::on_exit(&mut run.app);
    assert!(!run.app.conn.simulating());
    let saved = std::fs::read_to_string(&file).expect("file");
    assert!(saved.contains("BATT_CAPACITY,4200\n"), "{saved}");
}

/// Il simulatore scrive il suo registro di debug accanto alla scheda: la versione
/// dell'app, l'attivazione del joypad e lo stato del supervisore, con l'ora locale.
#[test]
fn the_simulator_writes_its_debug_log_next_to_the_board_file() {
    use crate::tiles::fake::TempDir;
    let dir = TempDir::new("registro");
    let file = dir.path().join("scheda.parm");
    let mut run = simulating_with(
        ThemeKind::Dark,
        vec2(1360.0, 860.0),
        1.0,
        "panoramica",
        gc_core::sim::SimMemory::File(file),
    );
    run.frame(Vec::new());
    let text = std::fs::read_to_string(dir.path().join("debug.log")).expect("registro");
    for want in [
        "simulatore avviato",
        "app G-Controller",
        "attivazione del joypad",
        "stato del supervisore",
    ] {
        assert!(text.contains(want), "manca «{want}»: {text}");
    }
    assert_eq!(text.as_bytes()[2], b':', "{text}");
}

fn simulator_box_draws_whole(kind: ThemeKind, size: Vec2, ppp: f32) {
    let case = crate::testkit::case(size, kind, ppp, "simulatore");
    let mut run = simulating(kind, size, ppp, "panoramica");
    let out = run.frame(Vec::new());
    let state = crate::testkit::shapes(&out.shapes)
        .texts
        .into_iter()
        .find(|d| d.text == "Collegato" && d.rect.right() < RAIL_WIDTH)
        .expect("stato nel riquadro")
        .rect;
    let foot = Rect::from_min_max(
        pos2(0.0, state.top() - 12.0),
        pos2(RAIL_WIDTH - 1.0, size.y),
    );
    crate::testkit::check(&shot(&out, foot), &format!("{case}, riquadro"));
    // Il piè di pagina è il pannello in fondo a destra del binario: con
    // l'ultimo messaggio a capo è più alto di `FOOTER_HEIGHT`.
    let footer = crate::testkit::shapes(&out.shapes)
        .frames
        .into_iter()
        .filter(|r| (r.max - size.to_pos2()).length() < 1.0 && r.left() >= RAIL_WIDTH - 1.0)
        .min_by(|a, b| a.height().total_cmp(&b.height()))
        .expect("piè di pagina");
    assert!(
        footer.height() >= crate::shell::FOOTER_HEIGHT - 1.0,
        "{case}"
    );
    let mut bar = shot(&out, footer);
    // Solo le scritte del piè di pagina: una riga della pagina che scorre e
    // finisce sotto il bordo della sua area (ritagliata lì, sopra il piè di
    // pagina) è della pagina, non del piè di pagina.
    bar.texts.retain(|d| d.clip.intersects(footer.shrink(0.5)));
    assert!(
        bar.texts.iter().any(|d| d.text == crate::conn::SIM_MARK),
        "{case}"
    );
    crate::testkit::check_overlay(&bar, &format!("{case}, piè di pagina"));
    drop(run);
    let mut run = simulating(kind, size, ppp, FLIGHT_PAGE);
    let out = run.frame(Vec::new());
    let popup = run
        .ctx
        .memory(|m| m.area_rect(crate::conn::narrow_popup_id()))
        .expect("riquadro aperto");
    // Le forme del riquadro: lo strato più alto, disegnato per ultimo, che
    // comincia con il suo fondo grande quanto lui.
    let start = out
        .shapes
        .iter()
        .position(|c| match &c.shape {
            egui::Shape::Rect(r) => {
                (r.rect.min - popup.min).length() < 1.0 && (r.rect.max - popup.max).length() < 1.0
            }
            _ => false,
        })
        .unwrap_or_else(|| panic!("{case}: manca il fondo del riquadro"));
    let mine = FullOutput {
        shapes: out.shapes[start..].to_vec(),
        ..Default::default()
    };
    let inside = shot(&mine, popup);
    assert!(
        inside.texts.iter().any(|d| d.text == crate::conn::SIM_MARK),
        "{case}: scritta nel riquadro stretto"
    );
    crate::testkit::check(&inside, &format!("{case}, riquadro stretto"));
    assert!(
        Rect::from_min_size(Pos2::ZERO, size).contains_rect(popup),
        "{case}: riquadro fuori dalla finestra {popup:?}"
    );
}

/// I rettangoli dei richiami (`Shape::Callback`) di un disegno.
fn callbacks(out: &FullOutput) -> Vec<Rect> {
    fn walk(shape: &Shape, out: &mut Vec<Rect>) {
        match shape {
            Shape::Vec(v) => v.iter().for_each(|s| walk(s, out)),
            Shape::Callback(c) => out.push(c.rect),
            _ => {}
        }
    }
    let mut found = Vec::new();
    for c in &out.shapes {
        walk(&c.shape, &mut found);
    }
    found
}

/// Con il simulatore collegato la schermata di volo ha la vista 3D nel posto della
/// mappa, in ogni giro mentre la telemetria del finto arriva: un richiamo solo, grande
/// quanto il rettangolo della mappa di quel disegno (`Placed::map`), con la scena
/// chiesta in quel giro uguale (rettangolo e fondo, il cielo della scena) e l'etichetta
/// «Ambiente simulato · senza vento» dentro. La fascia dei messaggi ha una misura fissa e non sposta il
/// rettangolo con gli avvisi del finto: resta lo stesso per 20 giri di fila (al
/// più `WAIT_LIMIT`). Il motore delle tessere non chiede niente. Le due finestre, i
/// due temi.
#[test]
fn the_simulator_flight_page_draws_the_same_3d_view_and_no_tiles() {
    use crate::pages::volo::world_tag;
    const STILL: usize = 20;
    for kind in [ThemeKind::Dark, ThemeKind::Light] {
        let sky = theme::tokens(kind).train_sky;
        for size in crate::testkit::SIZES {
            let case = format!("{kind:?} {size:?}");
            let mut run = simulating(kind, size, 1.0, FLIGHT_PAGE);
            let end = std::time::Instant::now() + crate::testkit::WAIT_LIMIT;
            let (mut last, mut same) = (None, 0);
            while same < STILL {
                assert!(
                    std::time::Instant::now() < end,
                    "{case}: la vista non si ferma"
                );
                let out = run.frame(Vec::new());
                let rects = callbacks(&out);
                assert_eq!(rects.len(), 1, "{case}: {rects:?}");
                let (scene, map) = run
                    .app
                    .pages
                    .iter()
                    .find(|p| p.id() == FLIGHT_PAGE)
                    .and_then(|p| p.scene3d())
                    .unwrap_or_else(|| panic!("{case}: nessuna scena in questo giro"));
                assert_eq!(map, Some(rects[0]), "{case}: richiamo e mappa");
                assert_eq!(scene.rect, rects[0], "{case}: scena e richiamo");
                assert_eq!(scene.clear, sky, "{case}: fondo");
                let label = only(&out, &world_tag(gc_core::training::Environment::Field))
                    .unwrap_or_else(|| panic!("{case}: manca l'etichetta"));
                assert!(rects[0].contains_rect(label), "{case}");
                same = if last == Some(rects[0]) { same + 1 } else { 0 };
                last = Some(rects[0]);
                run.breathe();
            }
            assert!(
                run.tiles.server.asked().is_empty(),
                "{case}: {:?}",
                run.tiles.server.asked()
            );
        }
    }
}

/// I testi che il disegno `out` mette a schermo.
fn drawn_texts(out: &FullOutput) -> Vec<String> {
    crate::testkit::shapes(&out.shapes)
        .texts
        .into_iter()
        .map(|d| d.text)
        .collect()
}

/// Giri finché la pagina disegna quello che `ready` vuole; i testi di quel
/// giro. Il worker e il veicolo finto sono fili veri: si aspetta una
/// condizione, e la scadenza (10 s) riparte a ogni cambio di `progress`,
/// così l'esito non dipende dalla velocità della macchina.
fn until_drawn(
    run: &mut Run,
    what: &str,
    progress: impl Fn(&Run) -> String,
    ready: impl Fn(&[String]) -> bool,
) -> Vec<String> {
    use std::time::{Duration, Instant};
    const STILL: Duration = Duration::from_secs(10);
    let mut deadline = Instant::now() + STILL;
    let mut seen = progress(run);
    loop {
        let texts = drawn_texts(&run.frame(Vec::new()));
        if ready(&texts) {
            return texts;
        }
        let now_at = progress(run);
        if now_at != seen {
            seen = now_at;
            deadline = Instant::now() + STILL;
        }
        assert!(
            Instant::now() < deadline,
            "la pagina non ha mai mostrato: {what} (a: {seen}): {texts:?}"
        );
        run.breathe();
    }
}

/// Dove è la calibrazione della bussola: cambia a ogni passo avanti del
/// worker (la scadenza di `until_drawn` riparte).
fn compass_step(run: &Run) -> String {
    use gc_core::params::Download;
    run.app.gcs.read(|s| {
        format!(
            "{:?} riavvii {} orologio {:?} {} {} {:?} {:?} {} {:?}",
            s.link.state,
            s.link.reboots,
            s.vehicle.board_clock().map(|c| c.0),
            s.link.identity_confirmed,
            *s.params.state() == Download::Complete,
            s.calib.mag.phase,
            s.calib
                .mag
                .progress
                .values()
                .map(|p| (p.completion_pct, p.completion_mask))
                .collect::<Vec<_>>(),
            s.calib.mag.params_after.len(),
            s.calib.reboot
        )
    })
}

/// Il veicolo finto del banco con la bussola veloce, collegato, e la pagina
/// Bussola aperta in una finestra alta quanto la pagina (i testi fuori dalla
/// finestra non si disegnano), con l'identità e i parametri pronti.
fn compass_bench() -> (Run, gc_core::sim::FakeVehicle) {
    compass_bench_with(gc_core::sim::bench_params())
}

/// `compass_bench` con i parametri `params` sulla scheda.
fn compass_bench_with(params: Vec<(String, f32)>) -> (Run, gc_core::sim::FakeVehicle) {
    use gc_core::link::LinkState;
    use gc_core::params::Download;
    use gc_core::sim::SimMotion;

    let (mut run, fake) = Run::with_bench(ThemeKind::Dark, vec2(1360.0, 4800.0), params, |f| {
        f.set_mag_sample_period(std::time::Duration::from_millis(10));
        f.set_motion(SimMotion::Tumble { speed: 10.0 });
    });
    run.until(|s| *s == LinkState::Connected);
    run.open("bussola");
    let ready = |run: &Run| {
        run.app
            .gcs
            .read(|s| s.link.identity_confirmed && *s.params.state() == Download::Complete)
    };
    for _ in 0..2000 {
        if ready(&run) {
            break;
        }
        run.frame(Vec::new());
    }
    assert!(ready(&run), "identità e parametri: {}", compass_step(&run));
    (run, fake)
}

/// Dalla pagina pronta: «Avvia calibrazione bussola», il giro (il finto gira
/// da solo), il rapporto della scheda, «Accetta e salva», l'esito della scheda
/// e il verdetto dei parametri riletti. I testi di quel giro.
fn calibrate_and_accept(run: &mut Run) -> Vec<String> {
    use gc_core::calib::CalRequest;
    use gc_core::link::Command;

    run.app
        .gcs
        .send(Command::Calib(CalRequest::PropsRemoved(true)));
    until_drawn(run, "l'avvio acceso", compass_step, |t| {
        t.iter().any(|d| d == "Avvia calibrazione bussola")
            && !t.iter().any(|d| d.starts_with("Manca: "))
    });
    run.click("Avvia calibrazione bussola");
    until_drawn(run, "il giro", compass_step, |t| {
        t.iter().any(|d| d.starts_with("settori coperti "))
    });
    let report = until_drawn(run, "il rapporto", compass_step, |t| {
        t.iter().any(|d| d == "Accetta e salva")
    });
    for part in ["La scheda: calibrazione riuscita.", "85,9 mG"] {
        assert!(
            report.iter().any(|d| d.contains(part)),
            "«{part}» nel rapporto: {report:?}"
        );
    }
    run.click("Accetta e salva");
    until_drawn(run, "l'esito e la rilettura", compass_step, |t| {
        t.iter()
            .any(|d| d.contains("salvati: i parametri riletti coincidono con il rapporto"))
    })
}

/// Dal worker vero alla pagina, con la bussola del veicolo finto: le
/// condizioni pronte, «Avvia calibrazione bussola», il giro (il finto gira da
/// solo), il rapporto della scheda, «Accetta e salva», l'esito della scheda e
/// il verdetto dei parametri riletti. Campioni ogni 10 ms.
#[test]
fn the_compass_calibration_reaches_the_page_from_the_real_worker() {
    let (mut run, fake) = compass_bench();
    let done = calibrate_and_accept(&mut run);
    assert!(
        done.iter()
            .any(|d| d.starts_with("La scheda ha risposto ACCEPTED all'«Accetta»")),
        "{done:?}"
    );
    assert!(done.iter().any(|d| d == "Riavvia la FC"), "{done:?}");
    assert!(!done.iter().any(|d| d == "Accetta e salva"), "{done:?}");
    drop(fake);
}

/// Dal worker vero alla guida dei movimenti, con la bussola del veicolo
/// finto che gira da solo: mentre gira la frase della guida cambia (la posa
/// cambia), le zone si spuntano, e al rapporto della scheda la guida si
/// ferma e non c'è più. Le attese sono quelle di `until_drawn`: nessun esito
/// dipende dai secondi veri.
#[test]
fn the_movement_guide_follows_the_fake_until_the_board_is_done() {
    use std::cell::RefCell;
    use std::collections::BTreeSet;

    use gc_core::calc::mag_guide::{Movement, Vertical, Zone};
    use gc_core::calib::CalRequest;
    use gc_core::link::Command;

    let (mut run, fake) = compass_bench();
    run.app
        .gcs
        .send(Command::Calib(CalRequest::PropsRemoved(true)));
    until_drawn(&mut run, "l'avvio acceso", compass_step, |t| {
        t.iter().any(|d| d == "Avvia calibrazione bussola")
            && !t.iter().any(|d| d.starts_with("Manca: "))
    });
    run.click("Avvia calibrazione bussola");
    // Il campo del finto scende verso terra (emisfero nord).
    let mut sentences: Vec<&str> = Zone::ALL
        .iter()
        .map(|z| Movement::Pose(*z).sentence(Vertical::Down))
        .collect();
    sentences.extend(
        [Movement::Spin, Movement::Steady, Movement::Wander].map(|m| m.sentence(Vertical::Down)),
    );
    let seen = RefCell::new(BTreeSet::new());
    let zones = RefCell::new(0u32);
    let report = until_drawn(&mut run, "il rapporto", compass_step, |t| {
        for d in t {
            if sentences.contains(&d.as_str()) {
                seen.borrow_mut().insert(d.clone());
            }
            let k = d
                .strip_prefix("Zone coperte ")
                .and_then(|rest| rest.split(' ').next())
                .and_then(|k| k.parse::<u32>().ok());
            if let Some(k) = k {
                let mut most = zones.borrow_mut();
                *most = (*most).max(k);
            }
        }
        t.iter().any(|d| d == "Accetta e salva")
    });
    let seen = seen.into_inner();
    assert!(seen.len() >= 2, "la frase non è mai cambiata: {seen:?}");
    assert!(zones.into_inner() >= 1, "nessuna zona spuntata");
    assert!(
        !report
            .iter()
            .any(|d| sentences.contains(&d.as_str()) || d.starts_with("Zone coperte ")),
        "la guida resta dopo il rapporto: {report:?}"
    );
    drop(fake);
}

/// Come il riavvio della scheda dopo «Riavvia la FC».
#[derive(Clone, Copy)]
enum Restart {
    /// Il riavvio del finto (4 s): il collegamento passa da `Lost`.
    ThroughLost,
    /// Un riavvio che finisce fra i 2 s della ripresa (`RESUME_GAP`) e i 3 s
    /// di `Lost`: il collegamento resta `Connected` e il worker chiede di
    /// nuovo i flussi per la ripresa.
    Between2And3s,
    /// Un riavvio fra 1 e 2 s, sotto la ripresa, con i flussi della scheda a
    /// 0 (`with_board_streams_at_0`): dopo il riavvio arriva solo
    /// l'heartbeat, e il riavvio si vede dai flussi chiesti di nuovo dalla
    /// sorveglianza del worker.
    Within1And2s,
}

/// La pausa del riavvio `Within1And2s`, sull'orologio del finto: sopra 1 s. Il buco
/// che il worker misura è questa pausa, più l'età dell'ultimo heartbeat prima del
/// riavvio (al più un periodo, 200 ms) e il ritardo del primo dopo: sotto i 2 s della
/// ripresa con mezzo secondo di margine.
const QUICK_PAUSE: std::time::Duration = std::time::Duration::from_millis(1_200);

/// Giri finché `ready` è vero; al più `MOTOR_WAIT` del tempo dei giri.
fn frames_until(run: &mut Run, what: &str, ready: impl Fn() -> bool) {
    let end = run.time + MOTOR_WAIT.as_secs_f64();
    while !ready() {
        assert!(run.time < end, "{what}: scaduto");
        run.frame(Vec::new());
    }
}

/// Dopo la calibrazione accettata, `before` sulla scheda, poi «Riavvia la FC»
/// e il riavvio `how`: i testi del primo giro con la tabella della verifica.
fn verify_after_reboot(
    how: Restart,
    before: impl FnOnce(&gc_core::sim::FakeVehicle),
) -> (Run, gc_core::sim::FakeVehicle, Vec<String>) {
    use gc_core::link::LinkState;
    use gc_core::sim::{bench_params, with_board_streams_at_0};
    use mavlink::dialects::ardupilotmega::{MavCmd, MavMessage};
    let (mut run, fake) = match how {
        Restart::Within1And2s => compass_bench_with(with_board_streams_at_0(bench_params())),
        Restart::ThroughLost | Restart::Between2And3s => compass_bench(),
    };
    calibrate_and_accept(&mut run);
    before(&fake);
    if let Restart::Within1And2s = how {
        // L'ultimo heartbeat prima del riavvio al più 200 ms prima: il buco
        // lo misura l'attesa qui sotto, non il periodo dell'heartbeat.
        fake.set_heartbeat_period(std::time::Duration::from_millis(200));
    }
    // Le richieste dei flussi (SET_MESSAGE_INTERVAL) arrivate alla scheda.
    let stream_requests = |fake: &gc_core::sim::FakeVehicle| {
        fake.received()
            .iter()
            .filter(|m| {
                matches!(m, MavMessage::COMMAND_LONG(c)
                    if c.command == MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL)
            })
            .count()
    };
    let resumes = run.app.gcs.read(|s| s.link.resumed_after_gap);
    run.click("Riavvia la FC");
    let mut requests_at_resume = None;
    if let Restart::Within1And2s = how {
        // Il riavvio comandato parte dal worker: al giro in cui il finto lo comincia,
        // la sua pausa diventa quella corta, sul suo orologio, e la fine della pausa la
        // dà il finto.
        frames_until(&mut run, "il riavvio comandato", || fake.paused());
        fake.pause_heartbeat(QUICK_PAUSE);
        frames_until(&mut run, "la fine della pausa", || !fake.paused());
        requests_at_resume = Some(stream_requests(&fake));
    } else {
        for _ in 0..2000 {
            if fake.paused() {
                break;
            }
            run.frame(Vec::new());
        }
        assert!(
            fake.paused(),
            "il finto non è ripartito: {}",
            compass_step(&run)
        );
    }
    if let Restart::Between2And3s = how {
        // La ripresa quando il worker ha visto più di 2 s di silenzio
        // (`RESUME_GAP`, che gli fa chiedere di nuovo i flussi) e prima dei
        // 3 s di `Lost`: decide l'età dell'heartbeat che misura il worker.
        let quiet = |run: &Run| {
            run.app.gcs.read(|s| {
                s.link
                    .heartbeat_age
                    .is_some_and(|a| a > std::time::Duration::from_millis(2_100))
            })
        };
        for _ in 0..2000 {
            if quiet(&run) {
                break;
            }
            run.frame(Vec::new());
        }
        assert!(quiet(&run), "silenzio non visto: {}", compass_step(&run));
        fake.end_pause();
    }
    let lost = std::cell::Cell::new(false);
    let texts = until_drawn(
        &mut run,
        "la verifica",
        |run| {
            if run.app.gcs.read(|s| s.link.state == LinkState::Lost) {
                lost.set(true);
            }
            compass_step(run)
        },
        |t| t.iter().any(|d| d == "Bussola 0: calibrazione"),
    );
    match how {
        Restart::ThroughLost => assert!(lost.get(), "il riavvio lungo passa da Lost"),
        Restart::Between2And3s => assert!(!lost.get(), "il riavvio corto non passa da Lost"),
        Restart::Within1And2s => {
            assert!(!lost.get(), "il riavvio rapido non passa da Lost");
            assert_eq!(
                run.app.gcs.read(|s| s.link.resumed_after_gap),
                resumes,
                "il buco ha superato i 2 s della ripresa: la prova non dice niente"
            );
            let before = requests_at_resume.unwrap_or_default();
            assert!(
                stream_requests(&fake) > before,
                "nessun flusso chiesto di nuovo dopo il riavvio rapido"
            );
        }
    }
    assert_eq!(
        run.app.gcs.read(|s| s.link.reboots),
        1,
        "un riavvio contato"
    );
    (run, fake, texts)
}

/// Il campo di `texts` che segue il testo `after`.
fn next_to(texts: &[String], after: &str) -> String {
    texts
        .iter()
        .skip_while(|d| *d != after)
        .nth(1)
        .cloned()
        .unwrap_or_else(|| panic!("niente dopo «{after}»: {texts:?}"))
}

/// Calibrata, accettata e riavviata con il riavvio del finto (4 s, passa da
/// `Lost`): la verifica sulla pagina dice la calibrazione tenuta, la bussola
/// usata, il campo nella fascia, e il giro lento raccoglie i campioni del
/// finto che gira.
#[test]
#[ignore = "app intera con il worker vero e il riavvio del finto: la lancia il coordinatore all'unione"]
fn the_compass_verification_after_a_long_reboot_reaches_the_page() {
    let (mut run, fake, texts) = verify_after_reboot(Restart::ThroughLost, |_| {});
    assert_eq!(
        next_to(&texts, "Bussola 0: calibrazione"),
        "uguale al rapporto"
    );
    assert_eq!(
        next_to(&texts, "Bussola 0: uso per la prua"),
        "COMPASS_USE = 1"
    );
    assert!(
        texts.iter().any(|d| d == "Campo della bussola 0"),
        "{texts:?}"
    );
    run.click("Gira lentamente il drone");
    let spun = until_drawn(&mut run, "i campioni del giro lento", compass_step, |t| {
        t.iter()
            .skip_while(|d| *d != "Campioni")
            .nth(1)
            .and_then(|n| n.parse::<usize>().ok())
            .is_some_and(|n| n >= 60)
    });
    assert!(spun.iter().any(|d| d == "Fine"), "{spun:?}");
    run.click("Fine");
    let done = until_drawn(&mut run, "il giro lento chiuso", compass_step, |t| {
        t.iter().any(|d| d == "Gira lentamente il drone")
    });
    assert!(done.iter().any(|d| d == "Dispersione di |B|"), "{done:?}");
    drop(fake);
}

/// Calibrata, accettata e riavviata con un riavvio rapido (fra 1 e 2 s, sotto
/// la ripresa) e i flussi della scheda a 0: dopo il riavvio arriva solo
/// l'heartbeat, la sorveglianza del worker chiede di nuovo i flussi, il
/// riavvio si conta una volta, i parametri si rileggono e la pagina dà il
/// verdetto. Vista fallire senza la sorveglianza dei flussi: nessun riavvio
/// contato e la verifica ferma a «Riavvio mandato: aspetto che la scheda torni».
#[test]
#[ignore = "app intera con il worker vero e il riavvio del finto: la lancia il coordinatore all'unione"]
fn the_compass_verification_after_a_quick_reboot_with_the_board_streams_at_0_reaches_the_page() {
    let (_run, fake, texts) = verify_after_reboot(Restart::Within1And2s, |_| {});
    assert_eq!(
        next_to(&texts, "Bussola 0: calibrazione"),
        "uguale al rapporto"
    );
    assert_eq!(
        next_to(&texts, "Bussola 0: uso per la prua"),
        "COMPASS_USE = 1"
    );
    drop(fake);
}

/// Come sopra con un riavvio corto, che resta `Connected`; e la scheda che
/// dopo l'«Accetta» cambia da sé un offset: dopo il riavvio la pagina dice
/// che quella bussola non tiene la calibrazione accettata, con i due valori.
#[test]
#[ignore = "app intera con il worker vero e il riavvio del finto: la lancia il coordinatore all'unione"]
fn a_reread_that_differs_from_the_accepted_report_is_said_per_compass() {
    let (_run, fake, texts) = verify_after_reboot(Restart::Between2And3s, |f| {
        f.set_board_param("COMPASS_OFS_X", 61.5);
    });
    assert_eq!(next_to(&texts, "Bussola 0: calibrazione"), "1 diverso");
    assert!(
        texts
            .iter()
            .any(|d| d.contains("COMPASS_OFS_X 61,5 (rapporto ")),
        "{texts:?}"
    );
    drop(fake);
}
/// Il rollio e il beccheggio dell'anteprima del trim, in gradi.
fn preview(texts: &[String]) -> (f64, f64) {
    let line = texts
        .iter()
        .find(|d| d.starts_with("Trim che calcolerà la scheda: rollio "))
        .unwrap_or_else(|| panic!("nessuna anteprima: {texts:?}"));
    let number = |after: &str| -> f64 {
        let rest = line.split(after).nth(1).unwrap_or_default();
        rest.split('°')
            .next()
            .unwrap_or_default()
            .replace(',', ".")
            .replace('−', "-")
            .parse()
            .unwrap_or_else(|_| panic!("anteprima senza numero dopo «{after}»: {line}"))
    };
    (number("rollio "), number("beccheggio "))
}

/// Dal worker vero alla pagina: il veicolo finto inclinato di 1° e −2°, il
/// livello avviato dal pulsante, e la pagina mostra l'esito del worker, il
/// «Trim OK» della scheda e l'anteprima che torna con quel trim. Il rifiuto
/// del secondo livello con il conto dei secondi sta nelle prove della pagina
/// (`level_shows_the_worker_refusal`, a tempo fermo) e in quelle del worker: qui
/// non c'è nessuna finestra di tempo vero da rispettare.
#[test]
#[ignore = "app intera con il worker vero, 15 s: la lancia il coordinatore all'unione"]
fn the_level_outcome_and_the_board_text_reach_the_page() {
    use gc_core::calib::accel::AccelRequest;
    use gc_core::calib::CalRequest;
    use gc_core::link::{Command, LinkState};
    use gc_core::sim::{bench_params, SimMotion};
    use std::time::Duration;

    // Una finestra alta quanto la pagina: i testi fuori dalla finestra non si
    // disegnano, e il riquadro del livello sta in fondo.
    let (mut run, fake) =
        Run::with_bench(ThemeKind::Dark, vec2(1360.0, 3600.0), bench_params(), |f| {
            f.set_cal_timing(Duration::from_millis(200), Duration::from_millis(100));
            f.set_motion(SimMotion::Still {
                roll_deg: 1.0,
                pitch_deg: -2.0,
                yaw_deg: 0.0,
            });
            // La scheda risulta accesa da più di 5 s: la finestra in cui rifiuta il
            // livello dopo l'accensione è già passata, senza aspettarla.
            f.power_on_earlier(Duration::from_millis(5000));
        });
    run.until(|s| *s == LinkState::Connected);
    run.open("accel");
    // Dove è il livello: cambia a ogni passo avanti del worker.
    let step = |run: &Run| {
        run.app.gcs.read(|s| {
            format!(
                "{} {:?} {}",
                s.link.identity_confirmed,
                s.calib.accel.phase,
                s.calib.refusals.len()
            )
        })
    };
    // L'identità dimostrata: senza, il worker rifiuta ogni comando.
    for _ in 0..1000 {
        run.frame(Vec::new());
        if run.app.gcs.read(|s| s.link.identity_confirmed) {
            break;
        }
        run.breathe();
    }
    assert!(run.app.gcs.read(|s| s.link.identity_confirmed));
    run.app
        .gcs
        .send(Command::Calib(CalRequest::PropsRemoved(true)));
    run.app.gcs.send(Command::Calib(CalRequest::Accel(
        AccelRequest::SetLevelChecked(true),
    )));
    // Il drone fermo si vede dopo 1,3 s di dati del finto: si aspetta la
    // condizione, con una scadenza larga che vale solo se non arriva mai.
    let ready = {
        let deadline = std::time::Instant::now() + LEVEL_WAIT;
        loop {
            let t = drawn_texts(&run.frame(Vec::new()));
            if t.iter().any(|d| d == "Calibra livello")
                && t.iter().any(|d| d.starts_with("Drone fermo"))
                && !t.iter().any(|d| d.starts_with("Manca: "))
            {
                break t;
            }
            assert!(
                std::time::Instant::now() < deadline,
                "il livello pronto: {} {t:?}",
                step(&run)
            );
            run.breathe();
        }
    };
    // L'anteprima viene dal campione del finto, senza rumore da disarmato: lo
    // scarto dall'inclinazione data è lo scarto fisso dell'IMU 1 e
    // l'arrotondamento, non uguale.
    let (roll, pitch) = preview(&ready);
    assert!(
        (roll - 1.0).abs() < 1.0 && (pitch + 2.0).abs() < 1.0,
        "l'anteprima dal finto: {roll}° {pitch}°"
    );
    run.click("Calibra livello");
    until_drawn(
        &mut run,
        "l'esito del livello e il testo della scheda",
        step,
        |t| {
            t.iter().any(|d| d == "Livello calibrato (dalla scheda)")
                && t.iter()
                    .any(|d| d == "Trim OK: roll=1.00 pitch=-2.00 yaw=0.00")
        },
    );
    drop(fake);
}

// ---- La posa in 3D degli accelerometri, con il worker vero e il veicolo finto ----

/// Quello che la posa in 3D dice in un giro: la frase e il numero della cella
/// dell'angolo sulla sua riga (`None` per «—»), e dove stanno titolo e legenda.
struct GuideReading {
    sentence: String,
    angle: Option<f64>,
    labels: Vec<(String, Rect)>,
}

/// La lettura della posa in 3D nel giro `out`; `None` se la frase non c'è.
fn guide_reading(out: &FullOutput) -> Option<GuideReading> {
    use gc_core::calc::pose_guide::GuideKey;
    let texts = crate::testkit::shapes(&out.shapes).texts;
    let sentences: Vec<&str> = GuideKey::all()
        .into_iter()
        .map(GuideKey::sentence)
        .collect();
    let line = texts
        .iter()
        .find(|d| sentences.contains(&d.text.as_str()))?;
    let cell = texts.iter().find(|d| {
        d.rect.top() < line.rect.bottom()
            && line.rect.top() < d.rect.bottom()
            && d.rect.left() > line.rect.right()
            && (d.text.ends_with('°') || d.text == crate::fmt::MISSING)
    });
    let angle = cell.and_then(|c| {
        c.text
            .trim_end_matches('°')
            .replace(',', ".")
            .parse::<f64>()
            .ok()
    });
    let labels = ["Posa in 3D", "posa da raggiungere", "il tuo drone adesso"]
        .iter()
        .filter_map(|l| texts.iter().find(|d| d.text == *l))
        .map(|d| (d.text.clone(), d.rect))
        .collect();
    Some(GuideReading {
        sentence: line.text.clone(),
        angle,
        labels,
    })
}

/// La posa del finto: `pose` inclinata di `deg` gradi (rollio, o beccheggio
/// verso il piano nelle pose di muso, come «Inclina di 20°» della pagina).
fn pose_tilted(pose: gc_core::calc::pose::AccelPose, deg: f64) -> gc_core::sim::SimMotion {
    use gc_core::calc::pose::AccelPose;
    let (roll, pitch) = pose.attitude_rad();
    let (roll, pitch) = (f64::from(roll).to_degrees(), f64::from(pitch).to_degrees());
    let (roll, pitch) = match pose {
        AccelPose::NoseDown => (roll, pitch + deg),
        AccelPose::NoseUp => (roll, pitch - deg),
        _ => (roll + deg, pitch),
    };
    gc_core::sim::SimMotion::Still {
        roll_deg: roll,
        pitch_deg: pitch,
        yaw_deg: 0.0,
    }
}

/// Giri finché la posa in 3D non dice quello che `want` vuole; in ogni giro
/// guardato «In posizione» c'è esattamente quando l'angolo letto è dentro la
/// soglia `limit` del core (a meno dell'arrotondamento al decimo), e titolo e
/// legenda non si spostano. La scadenza riparte a ogni passo del worker.
fn until_guide(
    run: &mut Run,
    what: &str,
    limit: f64,
    labels: &mut Vec<(String, Rect)>,
    want: impl Fn(&GuideReading) -> bool,
) -> GuideReading {
    use gc_core::calc::pose_guide::GuideKey;
    use std::time::{Duration, Instant};
    let progress = |run: &Run| run.app.gcs.read(|s| format!("{:?}", s.calib.accel.phase));
    let mut deadline = Instant::now() + Duration::from_secs(10);
    let mut seen = progress(run);
    loop {
        let out = run.frame(Vec::new());
        if let Some(r) = guide_reading(&out) {
            let inside = r.sentence == GuideKey::InPosition.sentence();
            if let Some(a) = r.angle {
                if a < limit - 0.05 {
                    assert!(inside, "{what}: {a}° dentro {limit}° senza «In posizione»");
                }
                if a > limit + 0.05 {
                    assert!(!inside, "{what}: «In posizione» a {a}°, soglia {limit}°");
                }
            } else {
                assert!(!inside, "{what}: «In posizione» senza angolo");
            }
            for (text, rect) in &r.labels {
                match labels.iter().find(|(t, _)| t == text) {
                    Some((_, was)) => assert_eq!(was, rect, "{what}: «{text}» spostato"),
                    None => labels.push((text.clone(), *rect)),
                }
            }
            if want(&r) {
                return r;
            }
        }
        let now_at = progress(run);
        if now_at != seen {
            seen = now_at;
            deadline = Instant::now() + Duration::from_secs(10);
        }
        assert!(
            Instant::now() < deadline,
            "la posa in 3D non ha mai detto: {what}"
        );
        run.breathe();
    }
}

/// Quanto l'angolo letto può scostarsi da quello del finto: il banco non è
/// calibrato, e gli scarti fissi dell'IMU 1 (-12/8/-3 mG) valgono fino a 0,8° a
/// ogni posa. Senza il rumore del finto fermo lo scarto è sempre lo stesso.
const OFFSET_BIAS_DEG: f64 = 1.0;

/// Dal worker vero alla posa in 3D, con il veicolo finto girato posa per posa:
/// prima dell'avvio la posa è «In piano»; in ogni posa chiesta, da lontano la
/// frase dice la posa intera, inclinato appena oltre la soglia del core non è
/// in posizione e l'angolo segue il finto, appena dentro dice «In posizione»;
/// poi la conferma di sempre («Conferma posizione») passa alla posa dopo, fino
/// a «Sei posizioni fatte». Titolo e legenda non si spostano mai.
#[test]
fn the_pose_guide_follows_the_fake_drone_pose_by_pose() {
    use gc_core::calc::pose::{limit_deg, AccelPose, PROCEDURE};
    use gc_core::calc::pose_guide::GuideKey;
    use gc_core::calib::accel::{AccelPhase, AccelRequest};
    use gc_core::calib::CalRequest;
    use gc_core::link::{Command, LinkState};
    use gc_core::sim::{bench_params, SimMotion};
    use std::time::Duration;

    let (mut run, fake) =
        Run::with_bench(ThemeKind::Dark, vec2(1360.0, 860.0), bench_params(), |f| {
            f.set_cal_timing(Duration::from_millis(200), Duration::from_millis(100));
            f.set_motion(SimMotion::pose(AccelPose::Level));
        });
    run.until(|s| *s == LinkState::Connected);
    run.open("accel");
    for _ in 0..1000 {
        run.frame(Vec::new());
        if run.app.gcs.read(|s| s.link.identity_confirmed) {
            break;
        }
    }
    assert!(run.app.gcs.read(|s| s.link.identity_confirmed));
    run.app
        .gcs
        .send(Command::Calib(CalRequest::PropsRemoved(true)));
    let mut labels = Vec::new();
    let level = limit_deg(AccelPose::Level, &PROCEDURE);
    until_guide(
        &mut run,
        "prima dell'avvio, in piano",
        level,
        &mut labels,
        |r| r.sentence == GuideKey::InPosition.sentence(),
    );
    run.app
        .gcs
        .send(Command::Calib(CalRequest::Accel(AccelRequest::Start)));
    let requested = |run: &Run| {
        run.app.gcs.read(|s| match s.calib.accel.phase {
            AccelPhase::Pose {
                pose, echoed_at, ..
            } if echoed_at.is_none() => Some(pose),
            _ => None,
        })
    };
    for pose in AccelPose::ALL {
        for _ in 0..4000 {
            run.frame(Vec::new());
            if requested(&run) == Some(pose) {
                break;
            }
        }
        assert_eq!(requested(&run), Some(pose), "la scheda chiede {pose:?}");
        if pose == AccelPose::Level {
            run.app.gcs.send(Command::Calib(CalRequest::Accel(
                AccelRequest::SetLevelChecked(true),
            )));
        }
        let limit = limit_deg(pose, &PROCEDURE);
        // Lontano: il finto in una posa a 90° da questa.
        let other = if pose == AccelPose::Level || pose == AccelPose::Back {
            AccelPose::LeftDown
        } else {
            AccelPose::Level
        };
        fake.set_motion(SimMotion::pose(other));
        let far = GuideKey::TurnTo(pose).sentence();
        until_guide(
            &mut run,
            &format!("{pose:?} lontana"),
            limit,
            &mut labels,
            |r| r.sentence == far && r.angle.is_some_and(|a| (a - 90.0).abs() < 1.5),
        );
        // Appena fuori dalla soglia, poi appena dentro: il fantasma segue.
        for (deg, inside) in [(limit + 3.0, false), (limit - 3.0, true)] {
            fake.set_motion(pose_tilted(pose, deg));
            let r = until_guide(
                &mut run,
                &format!("{pose:?} a {deg}°"),
                limit,
                &mut labels,
                |r| r.angle.is_some_and(|a| (a - deg).abs() < OFFSET_BIAS_DEG),
            );
            assert_eq!(
                r.sentence == GuideKey::InPosition.sentence(),
                inside,
                "{pose:?} a {deg}°: {}",
                r.sentence
            );
        }
        // La conferma di sempre, quando la posa è pronta.
        let ready = |run: &Run| {
            run.app.gcs.read(|s| {
                s.calib
                    .accel
                    .verdict
                    .as_ref()
                    .is_some_and(|v| v.pose == pose && v.ready)
            })
        };
        for _ in 0..4000 {
            run.frame(Vec::new());
            if ready(&run) {
                break;
            }
            run.breathe();
        }
        assert!(ready(&run), "{pose:?} pronta");
        run.frame(Vec::new());
        run.click("Conferma posizione");
    }
    until_drawn(
        &mut run,
        "le sei fatte",
        |run| run.app.gcs.read(|s| format!("{:?}", s.calib.accel.phase)),
        |t| t.iter().any(|d| d == "Sei posizioni fatte"),
    );
    drop(fake);
}

// ---- La prova motori, dalla pagina al veicolo finto con il worker vero ----

/// L'attesa più lunga di una condizione nelle prove dei motori: larga, perché
/// il worker e il finto sono fili veri; la condizione decide, non il tempo.
const MOTOR_WAIT: std::time::Duration = std::time::Duration::from_secs(20);

/// L'attesa più lunga del drone fermo nella prova del livello: larga, la
/// condizione decide.
const LEVEL_WAIT: std::time::Duration = std::time::Duration::from_secs(60);

/// Il segnale di vita della pagina nelle prove dei motori che non lo provano
/// (`Command::TestKeepAlive`): un giro di disegno a 1360 × 3000 sotto carico può
/// durare più di `KEEPALIVE`, e lo STOP del worker sarebbe giusto. Il segnale a
/// ogni giro lo prova la pagina (`the_life_signal_goes_every_frame_only_while_a_phase_is_active`),
/// il suo limite il worker con gli istanti dati, e lo STOP del worker a pagina ferma
/// `a_frozen_page_lets_the_worker_stop_the_motor`, che lo mette a zero.
const NO_LAPSE: std::time::Duration = std::time::Duration::from_secs(600);

/// Dove è la prova motori: cambia a ogni passo avanti del worker e della
/// scheda (`until_drawn` riparte con la sua scadenza a ogni cambio).
fn motor_step(run: &Run) -> String {
    run.app.gcs.read(|s| {
        format!(
            "{} {:?} {:?} {} {}",
            s.link.identity_confirmed,
            s.params.state(),
            s.calib.motors.phase,
            s.vehicle.armed,
            s.calib.refusals.len()
        )
    })
}

/// Dopo uno STOP confermato la prova del finto è chiusa, o si chiude al suo
/// giro dopo: uno STOP ripetuto partito prima della conferma che arriva a una
/// scheda già senza prova è un avvio di durata zero (`mavlink_motor_test_start`,
/// chiuso al giro dopo da `motor_test_stop`), come sulla scheda. Si aspetta la
/// condizione, non un tempo; la scadenza vale solo se la prova resta aperta.
/// Poi lo STOP deve essere arrivato: l'ultimo DO_MOTOR_TEST ricevuto dal finto
/// ha il timeout 0 (`param4`), quindi è venuto dopo ogni avvio e ogni rinnovo.
/// Una prova chiusa dalla scheda da sola (`HOLD_TIMEOUT_S`) senza lo STOP
/// lascia ultimo un comando con il timeout e fa fallire.
fn motors_off(fake: &gc_core::sim::FakeVehicle) {
    use mavlink::dialects::ardupilotmega::{MavCmd, MavMessage};
    let deadline = std::time::Instant::now() + MOTOR_WAIT;
    while fake.motor_test_active() {
        assert!(
            std::time::Instant::now() < deadline,
            "la prova motori del finto resta aperta"
        );
        std::thread::sleep(std::time::Duration::from_millis(5));
    }
    let last = fake.received().iter().rev().find_map(|m| match m {
        MavMessage::COMMAND_LONG(c) if c.command == MavCmd::MAV_CMD_DO_MOTOR_TEST => Some(c.param4),
        _ => None,
    });
    assert_eq!(
        last,
        Some(0.0),
        "l'ultimo DO_MOTOR_TEST arrivato non è lo STOP"
    );
}

/// Giri finché la vista dei motori del worker non soddisfa `ready`.
fn until_motors(
    run: &mut Run,
    what: &str,
    ready: impl Fn(&gc_core::calib::motors::MotorView) -> bool,
) {
    let deadline = std::time::Instant::now() + MOTOR_WAIT;
    while std::time::Instant::now() < deadline {
        run.frame(Vec::new());
        if run.app.gcs.read(|s| ready(&s.calib.motors)) {
            return;
        }
        run.breathe();
    }
    let (view, refusals) = run
        .app
        .gcs
        .read(|s| (s.calib.motors.clone(), s.calib.refusals.clone()));
    panic!("{what}: {view:?}, rifiuti {refusals:?}");
}

/// L'applicazione collegata al finto del banco sulla pagina dei motori: scheda
/// riconosciuta, parametri scaricati, eliche confermate con la casella della
/// pagina, nessun motivo sotto i comandi. La finestra è alta: tutta la pagina
/// sta a schermo senza scorrere.
fn motors_ready(
    prepare: impl FnOnce(&gc_core::sim::FakeVehicle),
) -> (Run, gc_core::sim::FakeVehicle) {
    use gc_core::link::{Command, LinkState};
    use gc_core::sim::{bench_params, FakeVehicle};
    use gc_core::transport::Endpoint;
    let mut run = Run::new(ThemeKind::Dark, vec2(1360.0, 3000.0));
    let listen = free_port();
    let fake = FakeVehicle::with_params(listen, bench_params());
    // L'heartbeat del finto più fitto del secondo della scheda: la prova motori si
    // ferma se l'ultimo è più vecchio di `CAL_HEARTBEAT_FRESH` (2 s), e sotto carico
    // uno a 1 Hz arrivato tardi basterebbe. Le prove che vogliono un silenzio lo fanno.
    fake.set_heartbeat_period(std::time::Duration::from_millis(200));
    prepare(&fake);
    run.app.gcs.send(Command::TestKeepAlive(NO_LAPSE));
    run.app.gcs.send(Command::Connect(Endpoint::Udp { listen }));
    run.until(|s| *s == LinkState::Connected);
    run.open("esc");
    until_drawn(&mut run, "solo le eliche da confermare", motor_step, |t| {
        t.iter().any(|d| d == "Manca: Eliche tolte")
    });
    run.click("Ho tolto le eliche");
    until_drawn(&mut run, "i comandi accesi", motor_step, |t| {
        !t.iter().any(|d| d.starts_with("Manca: "))
    });
    (run, fake)
}

/// Preme il testo `text` e lo tiene premuto: il punto premuto.
fn press_and_hold(run: &mut Run, text: &str) -> Pos2 {
    let out = run.frame(Vec::new());
    let at = only(&out, text)
        .unwrap_or_else(|| panic!("«{text}» non c'è o non è solo"))
        .center();
    run.frame(vec![Event::PointerMoved(at)]);
    run.frame(vec![Event::PointerButton {
        pos: at,
        button: egui::PointerButton::Primary,
        pressed: true,
        modifiers: egui::Modifiers::NONE,
    }]);
    at
}

fn release(run: &mut Run, at: Pos2) {
    run.frame(vec![Event::PointerButton {
        pos: at,
        button: egui::PointerButton::Primary,
        pressed: false,
        modifiers: egui::Modifiers::NONE,
    }]);
    run.frame(vec![Event::PointerGone]);
}

/// Tiene premuto A finché l'uscita di A non è comandata: la pagina la mostra
/// da SERVO_OUTPUT_RAW e il finto la porta agli ESC.
fn hold_a(run: &mut Run, fake: &gc_core::sim::FakeVehicle) -> Pos2 {
    let at = press_and_hold(run, "Tieni premuto per far girare A");
    until_drawn(run, "A comandata", motor_step, |t| {
        t.iter().any(|d| d == "Uscita comandata: 1100 µs")
    });
    assert!(
        fake.motor_test_active(),
        "{:?}",
        run.app.gcs.read(|s| s.calib.motors.clone())
    );
    assert_eq!(fake.esc_outputs()[0], 1100);
    at
}

/// Un motore tenuto premuto: l'uscita sale e la pagina la mostra, gira oltre il
/// timeout del comando finché il pulsante resta premuto (i rinnovi del worker,
/// tenuti vivi dal segnale della pagina), e al rilascio lo STOP è confermato
/// dalla scheda.
#[test]
fn holding_a_spins_until_released_and_the_page_shows_the_output() {
    use gc_core::calib::motors::{MotorPhase, StopReason, HOLD_TIMEOUT_S};
    let (mut run, fake) = motors_ready(|_| {});
    let at = hold_a(&mut run, &fake);
    // Oltre il timeout del comando: il motore gira ancora.
    let past = std::time::Instant::now() + std::time::Duration::from_secs_f32(HOLD_TIMEOUT_S);
    while std::time::Instant::now() < past {
        run.frame(Vec::new());
        std::thread::sleep(std::time::Duration::from_millis(5));
    }
    let state = run
        .app
        .gcs
        .read(|s| (s.calib.motors.clone(), s.calib.refusals.clone()));
    assert!(fake.motor_test_active(), "{state:?}");
    release(&mut run, at);
    until_motors(&mut run, "STOP confermato", |v| {
        v.phase == MotorPhase::Stopped(StopReason::User) && v.disarmed_after_stop
    });
    motors_off(&fake);
    until_drawn(&mut run, "la fine detta", motor_step, |t| {
        t.iter()
            .any(|d| d.starts_with("Fermata da G-Controller") && d.contains("ha confermato"))
    });
}

/// Il rettangolo del pulsante dello STOP nel disegno `out`, e quello del suo
/// testo.
fn stop_rect(out: &FullOutput) -> (Rect, Rect) {
    let text = only(out, "STOP").unwrap_or_else(|| panic!("lo STOP non c'è o non è solo"));
    let button = crate::testkit::shapes(&out.shapes)
        .frames
        .into_iter()
        .find(|f| f.contains_rect(text) && (f.height() - 48.0).abs() < 0.5)
        .unwrap_or_else(|| panic!("niente pulsante attorno allo STOP"));
    (button, text)
}

/// Giri finché la vista dei motori non soddisfa `ready`, con lo STOP sempre
/// nel rettangolo `stop`; i testi dell'ultimo giro.
fn until_motors_with_stop_at(
    run: &mut Run,
    stop: (Rect, Rect),
    what: &str,
    ready: impl Fn(&gc_core::calib::motors::MotorView, &[String]) -> bool,
) -> Vec<String> {
    let deadline = std::time::Instant::now() + MOTOR_WAIT;
    loop {
        let out = run.frame(Vec::new());
        assert_eq!(stop_rect(&out), stop, "lo STOP si è spostato: {what}");
        let texts = drawn_texts(&out);
        if run.app.gcs.read(|s| ready(&s.calib.motors, &texts)) {
            return texts;
        }
        assert!(std::time::Instant::now() < deadline, "{what}: {texts:?}");
        std::thread::sleep(std::time::Duration::from_millis(5));
    }
}

/// Lo STOP non si sposta mai, giro dopo giro, dalla pressione su «Tieni
/// premuto» all'arresto confermato: con la scheda armata dalla prova (il
/// guscio non mette il suo avviso dell'armamento, la pagina dice perché è
/// armata), con le righe della prova che compaiono e con l'avviso di cambio
/// scheda del guscio sopra la pagina.
#[test]
fn the_stop_stays_in_place_from_start_to_stop() {
    use gc_core::calib::motors::{MotorPhase, StopReason};
    let (mut run, fake) = motors_ready(|_| {});
    let stop = stop_rect(&run.frame(Vec::new()));
    let at = press_and_hold(&mut run, "Tieni premuto per far girare A");
    let armed = until_motors_with_stop_at(&mut run, stop, "A comandata, scheda armata", |v, t| {
        matches!(v.phase, MotorPhase::Hold { .. })
            && t.iter().any(|d| d == "Uscita comandata: 1100 µs")
            && t.iter().any(|d| d == "Prova motori – ARMATO")
    });
    assert!(fake.motor_test_active());
    assert!(!armed.iter().any(|d| d == super::ARM_HELD), "{armed:?}");
    assert!(
        armed
            .iter()
            .any(|d| d.starts_with("La scheda risulta armata per la prova motori")),
        "{armed:?}"
    );
    assert_eq!(run.app.current, "esc");
    run.app.board.open = true;
    let notice = super::board_notice(run.app.gcs.read(|s| s.link.board));
    let with_notice =
        until_motors_with_stop_at(&mut run, stop, "l'avviso sopra", |_, t| t.contains(&notice));
    assert!(fake.motor_test_active(), "{with_notice:?}");
    release(&mut run, at);
    until_motors_with_stop_at(&mut run, stop, "STOP confermato", |v, _| {
        v.phase == MotorPhase::Stopped(StopReason::User) && v.disarmed_after_stop
    });
    motors_off(&fake);
}

/// Uno STOP confermato e poi un heartbeat armato entro `REARM_WATCH` (il giro
/// armato dato da uno dei nostri STOP ripetuti a una scheda già senza prova, o
/// una conferma falsa): il worker torna in `Stopping`, l'armamento è della
/// prova, e il guscio non apre la schermata di volo né mette il suo avviso
/// sopra lo STOP, che resta dove era fino alla nuova conferma.
#[test]
fn an_armed_heartbeat_after_the_confirmed_stop_does_not_cover_the_stop() {
    use gc_core::calib::motors::{MotorPhase, StopReason};
    // L'heartbeat fitto di `motors_ready` (200 ms): la conferma arriva ben prima
    // che la scheda chiuda la prova da sola, e il riarmo cade nella finestra in
    // cui conta.
    let (mut run, fake) = motors_ready(|_| {});
    let stop = stop_rect(&run.frame(Vec::new()));
    let at = hold_a(&mut run, &fake);
    release(&mut run, at);
    // La finestra in cui un armato conta va dalla conferma alla chiusura della
    // prova da parte della scheda (`REARM_WATCH`, `closed_by_board`), in tempo
    // vero: si aspetta la conferma nello stato del worker, senza giri di
    // disegno che sotto carico la farebbero passare, e il finto si arma subito.
    let deadline = std::time::Instant::now() + MOTOR_WAIT;
    let before = loop {
        let v = run.app.gcs.read(|s| s.calib.motors.clone());
        if v.phase == MotorPhase::Stopped(StopReason::User) && v.disarmed_after_stop {
            break v.stopping_entries;
        }
        assert!(
            std::time::Instant::now() < deadline,
            "STOP confermato: {v:?}"
        );
        std::thread::sleep(std::time::Duration::from_millis(1));
    };
    // L'heartbeat del finto dice armata (subito, come il giro armato di uno
    // STOP); il failsafe della radio la disarma al giro dopo. Il ritorno in
    // `Stopping` si conta dal worker (`MotorView::stopping_entries`, letto
    // nella stessa copia della conferma), non da un giro di disegno che lo
    // vede, né dagli STOP arrivati al finto: sotto carico un giro può durare
    // più dell'intero `Stopping`, e uno STOP ripetuto partito prima della
    // conferma può arrivare dopo.
    fake.set_armed(true);
    let deadline = std::time::Instant::now() + MOTOR_WAIT;
    loop {
        let out = run.frame(Vec::new());
        assert_eq!(stop_rect(&out), stop, "lo STOP si è spostato");
        let texts = drawn_texts(&out);
        assert_eq!(run.app.current, "esc", "{texts:?}");
        assert!(!texts.iter().any(|d| d == super::ARM_HELD), "{texts:?}");
        let view = run.app.gcs.read(|s| s.calib.motors.clone());
        if matches!(view.phase, MotorPhase::Stopping { .. }) {
            assert!(view.armed_by_test, "{view:?}");
        }
        let reopened = view.stopping_entries > before;
        if reopened
            && view.phase == MotorPhase::Stopped(StopReason::User)
            && view.disarmed_after_stop
        {
            break;
        }
        assert!(
            std::time::Instant::now() < deadline,
            "{view:?}, ritorno in Stopping: {reopened}"
        );
        std::thread::sleep(std::time::Duration::from_millis(5));
    }
    motors_off(&fake);
    for _ in 0..5 {
        run.frame(Vec::new());
    }
    assert_eq!(run.app.current, "esc");
}

/// Un giro con gli `events`, con lo STOP nello stesso rettangolo di prima.
fn frame_with_stop_at(run: &mut Run, stop: (Rect, Rect), events: Vec<Event>) -> FullOutput {
    let out = run.frame(events);
    assert_eq!(stop_rect(&out), stop, "lo STOP si è spostato");
    out
}

/// A 1000 × 640, con un motore tenuto e armato dalla prova, l'avviso di cambio scheda
/// compare nella striscia degli avvisi: la pagina non si sposta, il pulsante resta sotto
/// il puntatore e il motore continua a girare finché lo si tiene; lasciato, si ferma.
/// Poi la fascia d'allarme del joypad «tutto insieme» compare, apre il suo elenco e lo
/// richiude: lo STOP è intero nella finestra, sotto la striscia, mai coperto
/// dall'elenco, con lo stesso rettangolo in ogni giro, dalla pressione su «Tieni premuto»
/// all'arresto; i testi in vista della pagina fuori dall'elenco sono interi e separati.
/// Una pressione nuova su «Tieni premuto» fa girare il motore, e la pressione trascinata
/// dentro lo STOP lo ferma.
#[test]
fn the_stop_stays_whole_and_in_place_under_the_joypad_band() {
    use crate::shell::FOOTER_HEIGHT;
    use gc_core::calib::motors::{MotorPhase, StopReason};
    let size = crate::testkit::SIZES[0];
    let (mut run, fake) = motors_ready(|_| {});
    let label = "Tieni premuto per far girare A";
    // Dove sta il pulsante nella pagina alta (il corpo comincia allo stesso
    // posto): nella finestra piccola il corpo scorre finché sta in cima alla vista.
    // Il puntatore della rotella sta dentro il corpo che scorre: sul titolo del
    // disegno, sotto le schede della pagina.
    let tall = run.frame(Vec::new());
    let button = only(&tall, label).unwrap_or_else(|| panic!("«{label}» non c'è"));
    let title = only(&tall, "Motori visti dall'alto")
        .unwrap_or_else(|| panic!("titolo del disegno non c'è"));
    run.size = size;
    let out = run.frame(Vec::new());
    let stop = stop_rect(&out);
    let lift = button.top() - title.top();
    run.frame(vec![Event::PointerMoved(pos2(
        button.center().x,
        title.center().y,
    ))]);
    run.frame(vec![Event::MouseWheel {
        unit: egui::MouseWheelUnit::Point,
        delta: vec2(0.0, -lift),
        phase: egui::TouchPhase::Move,
        source: egui::MouseWheelSource::Unknown,
        modifiers: egui::Modifiers::NONE,
    }]);
    for _ in 0..90 {
        run.frame(Vec::new());
    }
    let at = press_with_stop_at(&mut run, stop, label);
    until_motors_with_stop_at(&mut run, stop, "A comandata, scheda armata", |v, t| {
        matches!(v.phase, MotorPhase::Hold { .. })
            && v.armed_by_test
            && t.iter().any(|d| d == "Prova motori – ARMATO")
    });
    // L'avviso compare nella striscia: il pulsante resta dov'è, sotto il puntatore, e
    // il motore continua a girare.
    let held = only(&run.frame(Vec::new()), label).expect("«Tieni premuto»");
    run.app.board.open = true;
    for _ in 0..10 {
        let out = frame_with_stop_at(&mut run, stop, Vec::new());
        assert!(
            only(&out, "Avvisi (1)").is_some(),
            "l'avviso non è nella striscia"
        );
        assert_eq!(only(&out, label), Some(held), "il pulsante si è spostato");
        let view = run.app.gcs.read(|s| s.calib.motors.clone());
        assert!(
            matches!(view.phase, MotorPhase::Hold { .. }),
            "motore fermato"
        );
    }
    release_with_stop_at(&mut run, stop, at);
    until_motors_with_stop_at(&mut run, stop, "lasciato, STOP confermato", |v, _| {
        v.phase == MotorPhase::Stopped(StopReason::User) && v.disarmed_after_stop
    });
    motors_off(&fake);
    let window = Rect::from_min_size(Pos2::ZERO, size);
    let bands = band_heights();
    for c in bands
        .iter()
        .filter(|c| c.name.starts_with("tutto insieme"))
        .chain(bands.iter().filter(|c| c.name == "tutto insieme"))
    {
        run.app.status_override = Some(c.status.clone());
        run.app.band_state = c.band_state();
        for n in 0..10 {
            let case = format!("{}, giro {n}", c.name);
            let out = frame_with_stop_at(&mut run, stop, Vec::new());
            let (button, _) = stop_rect(&out);
            let band = run
                .app
                .band
                .unwrap_or_else(|| panic!("{case}: nessuna striscia"));
            assert!(
                window.contains_rect(button),
                "{case}: lo STOP esce dalla finestra"
            );
            assert!(
                button.top() >= band.bottom(),
                "{case}: lo STOP sotto la striscia"
            );
            let list = run.app.band_list;
            assert!(
                list.is_none_or(|l| !l.intersects(button)),
                "{case}: l'elenco copre lo STOP"
            );
            let below = Rect::from_min_max(
                pos2(RAIL_WIDTH, band.bottom()),
                pos2(size.x, size.y - FOOTER_HEIGHT),
            );
            let mut page = shot(&out, below);
            page.texts.retain(|d| {
                d.clip.expand(0.5).contains_rect(d.rect)
                    && below.contains_rect(d.rect)
                    && list.is_none_or(|l| !l.intersects(d.rect))
            });
            crate::testkit::check_overlay(&page, &case);
            let view = run.app.gcs.read(|s| s.calib.motors.clone());
            assert_eq!(view.phase, MotorPhase::Stopped(StopReason::User), "{case}");
            motors_off(&fake);
        }
    }
    run.app.board.open = false;
    for _ in 0..10 {
        frame_with_stop_at(&mut run, stop, Vec::new());
    }
    // A 1000 × 640 la pagina sotto la striscia è troppo bassa per il disegno dei
    // motori e gli avvii sono spenti (a ragione): la pressione nuova comincia
    // sotto la stessa fascia in una finestra alta.
    run.size = vec2(size.x, 1300.0);
    let stop = {
        run.frame(Vec::new());
        stop_rect(&run.frame(Vec::new()))
    };
    let at = press_with_stop_at(&mut run, stop, label);
    until_motors_with_stop_at(&mut run, stop, "A comandata sotto la fascia", |v, _| {
        matches!(v.phase, MotorPhase::Hold { .. }) && v.armed_by_test
    });
    assert!(fake.motor_test_active());
    let out = frame_with_stop_at(&mut run, stop, Vec::new());
    let (button, _) = stop_rect(&out);
    // Il bottone ancora giù da «Tieni premuto», il puntatore entra nello STOP.
    assert!(at.y < button.top());
    let press = button.center();
    frame_with_stop_at(&mut run, stop, vec![Event::PointerMoved(press)]);
    release_with_stop_at(&mut run, stop, press);
    until_motors_with_stop_at(&mut run, stop, "STOP confermato", |v, _| {
        v.phase == MotorPhase::Stopped(StopReason::User) && v.disarmed_after_stop
    });
    motors_off(&fake);
}

/// Come `press_and_hold`, con lo STOP fermo in ognuno dei tre giri.
fn press_with_stop_at(run: &mut Run, stop: (Rect, Rect), text: &str) -> Pos2 {
    let out = frame_with_stop_at(run, stop, Vec::new());
    let at = only(&out, text)
        .unwrap_or_else(|| panic!("«{text}» non c'è o non è solo"))
        .center();
    frame_with_stop_at(run, stop, vec![Event::PointerMoved(at)]);
    frame_with_stop_at(
        run,
        stop,
        vec![Event::PointerButton {
            pos: at,
            button: egui::PointerButton::Primary,
            pressed: true,
            modifiers: egui::Modifiers::NONE,
        }],
    );
    at
}

/// Come `release`, con lo STOP fermo in ognuno dei due giri.
fn release_with_stop_at(run: &mut Run, stop: (Rect, Rect), at: Pos2) {
    frame_with_stop_at(
        run,
        stop,
        vec![Event::PointerButton {
            pos: at,
            button: egui::PointerButton::Primary,
            pressed: false,
            modifiers: egui::Modifiers::NONE,
        }],
    );
    frame_with_stop_at(run, stop, vec![Event::PointerGone]);
}

/// Con il rapporto della bussola che aspetta la decisione il guscio mette il
/// suo avviso nella striscia degli avvisi sopra la pagina dei motori, e gli avvii si
/// spengono con la riga dell'altra procedura: lo STOP resta dove era. Lenta per costruzione (il
/// finto fa una calibrazione intera in tempo vero); lo STOP fermo sotto un
/// avviso del guscio lo prova in fretta l'avviso di cambio scheda.
#[test]
#[ignore = "app intera con il worker vero, calibrazione della bussola di circa 18 s: la lancia il coordinatore all'unione"]
fn the_stop_stays_in_place_under_the_compass_report_notice() {
    use gc_core::calc::compass::{cal_mask, compass_slots};
    use gc_core::calib::mag::{MagPhase, MagRequest};
    use gc_core::calib::CalRequest;
    use gc_core::link::Command;
    use gc_core::sim::SimMotion;
    let (mut run, fake) = motors_ready(|f| {
        f.set_mag_sample_period(std::time::Duration::from_millis(10));
        f.set_motion(SimMotion::Tumble { speed: 10.0 });
    });
    let stop = stop_rect(&run.frame(Vec::new()));
    let mask = run.app.gcs.read(|s| cal_mask(&compass_slots(&s.params)));
    run.app
        .gcs
        .send(Command::Calib(CalRequest::Mag(MagRequest::Start { mask })));
    // Una calibrazione della bussola intera nel finto dura circa 18 s di tempo
    // vero da sola: con la suite in parallelo serve più margine di `MOTOR_WAIT`.
    let deadline = std::time::Instant::now() + 3 * MOTOR_WAIT;
    let texts = loop {
        let out = run.frame(Vec::new());
        assert_eq!(stop_rect(&out), stop, "lo STOP si è spostato");
        let texts = drawn_texts(&out);
        let reported = run
            .app
            .gcs
            .read(|s| s.calib.mag.phase == MagPhase::Reported);
        if reported
            && texts.iter().any(|d| d == "Avvisi (1)")
            && texts
                .iter()
                .any(|d| d == "Manca: Nessun'altra procedura in corso")
        {
            break texts;
        }
        assert!(std::time::Instant::now() < deadline, "{texts:?}");
        // Un giro ogni 50 ms: meno disegni, e il finto non resta senza CPU.
        std::thread::sleep(std::time::Duration::from_millis(50));
    };
    assert!(!texts.iter().any(|d| d == super::ARM_HELD), "{texts:?}");
    drop(fake);
}

/// Lasciare la pagina mentre un motore gira manda lo STOP (motivo «tuo», non il
/// segnale di vita scaduto) e ritira le eliche.
#[test]
fn leaving_the_page_while_a_motor_spins_stops_it() {
    use gc_core::calib::motors::{MotorPhase, StopReason};
    let (mut run, fake) = motors_ready(|_| {});
    hold_a(&mut run, &fake);
    run.app.go_to("panoramica".to_string());
    until_motors(&mut run, "STOP confermato", |v| {
        v.phase == MotorPhase::Stopped(StopReason::User)
    });
    assert!(!run.app.gcs.read(|s| s.calib.props_removed));
    motors_off(&fake);
}

/// La pagina che non dà più segni di vita (l'interfaccia ferma: nessun giro)
/// fa partire lo STOP dal worker, senza un altro giro, e il motivo è solo il
/// segnale scaduto. A pagina ferma il worker rinnova ancora la tenuta (un rinnovo
/// con il timeout del comando, non lo STOP, arriva al finto e la prova resta aperta);
/// appena visto il rinnovo il segnale vale zero (il gancio dei test): scade al primo
/// giro del worker dopo il gancio, e nel giro il segnale si guarda prima del rinnovo,
/// così il rinnovo dopo, che vorrebbe le uscite viste in SERVO_OUTPUT_RAW, parte solo
/// se il gancio arriva al worker più di `RENEW` dopo il rinnovo visto. Prima il segnale
/// valeva `RENEW / 2` dall'ultimo segno della pagina: se il worker lo prendeva tardi
/// (sotto carico, anche dopo il rinnovo visto) il rinnovo dopo veniva prima, e con le
/// uscite non ancora lette era `OutputNotSeen`; e lo STOP contava come rinnovo. Il
/// valore vero di `KEEPALIVE` lo provano i test del worker con gli istanti dati.
#[test]
fn a_frozen_page_lets_the_worker_stop_the_motor() {
    use gc_core::calib::motors::{MotorPhase, StopReason};
    use mavlink::dialects::ardupilotmega::{MavCmd, MavMessage};
    let (mut run, fake) = motors_ready(|_| {});
    hold_a(&mut run, &fake);
    // La pagina è ferma da qui: nessun giro, nessun segnale. I DO_MOTOR_TEST arrivati
    // al finto, con il loro timeout (`param4`): 0 è lo STOP.
    let timeouts = || {
        fake.received()
            .iter()
            .filter_map(|m| match m {
                MavMessage::COMMAND_LONG(c) if c.command == MavCmd::MAV_CMD_DO_MOTOR_TEST => {
                    Some(c.param4)
                }
                _ => None,
            })
            .collect::<Vec<_>>()
    };
    let before = timeouts().len();
    let deadline = std::time::Instant::now() + MOTOR_WAIT;
    loop {
        let after = timeouts().split_off(before);
        if after.first().is_some_and(|&t| t > 0.0) {
            break;
        }
        assert!(
            after.is_empty() && std::time::Instant::now() < deadline,
            "nessun rinnovo a pagina ferma: {after:?}, {:?}",
            run.app.gcs.read(|s| s.calib.motors.clone())
        );
        std::thread::sleep(std::time::Duration::from_millis(1));
    }
    assert!(fake.motor_test_active(), "il rinnovo tiene la prova aperta");
    run.app.gcs.send(gc_core::link::Command::TestKeepAlive(
        std::time::Duration::ZERO,
    ));
    let deadline = std::time::Instant::now() + MOTOR_WAIT;
    loop {
        let view = run.app.gcs.read(|s| s.calib.motors.clone());
        if view.phase == MotorPhase::Stopped(StopReason::KeepAliveLapsed) {
            break;
        }
        // Un altro motivo non diventa più quello giusto: si dice subito.
        assert!(
            !matches!(view.phase, MotorPhase::Stopped(_)) && std::time::Instant::now() < deadline,
            "{view:?}, DO_MOTOR_TEST dopo la pagina ferma {:?}",
            timeouts().split_off(before)
        );
        std::thread::sleep(std::time::Duration::from_millis(5));
    }
    motors_off(&fake);
}

/// La scheda che rifiuta l'avvio (l'interruttore di sicurezza): la pagina dice
/// il rifiuto con l'esito e riporta il messaggio della scheda parola per parola.
#[test]
fn a_start_the_board_refuses_shows_its_reason() {
    use gc_core::sim::MotorCondition;
    let (mut run, fake) =
        motors_ready(|f| f.set_motor_condition(MotorCondition::SafetySwitch, true));
    run.click("Avvia sequenza");
    until_drawn(
        &mut run,
        "il rifiuto e il messaggio della scheda",
        motor_step,
        |t| {
            t.iter()
                .any(|d| d.starts_with("La scheda ha rifiutato la prova (FAILED)"))
                && t.iter().any(|d| d == "Motor Test: Safety switch")
        },
    );
    // Il rifiuto non apre la prova: nessuno STOP da aspettare.
    assert!(!fake.motor_test_active(), "la prova rifiutata è partita");
}

/// La sequenza dalla pagina: ogni motore gira finché arriva la risposta sul
/// verso, che lo ferma e fa partire il dopo appena la scheda conferma lo STOP.
/// Le uscite 1, 4, 2 e 3 salgono a 1100 in quest'ordine, una alla volta; dopo D
/// la pagina dice la fine, il riepilogo dice ogni lettera vista sulla sua uscita
/// e il pulsante diventa «Riavvia sequenza».
#[test]
#[ignore = "app intera con il worker vero, quattro arresti confermati: la lancia il coordinatore all'unione"]
fn the_sequence_runs_from_the_page_in_order() {
    let (mut run, fake) = motors_ready(|_| {});
    run.click("Avvia sequenza");
    for (letter, out) in [("A", 0), ("B", 3), ("C", 1), ("D", 2)] {
        let question = format!("Il motore {letter} gira");
        until_drawn(&mut run, &question, motor_step, |t| {
            t.iter().any(|d| d.starts_with(&question))
        });
        // Il motore gira, la pagina lo vede in SERVO_OUTPUT_RAW, e resta
        // acceso finché non arriva la risposta.
        until_drawn(&mut run, "il motore acceso", motor_step, |t| {
            fake.esc_outputs()[out] == 1100 && t.iter().any(|d| d == "Uscita comandata: 1100 µs")
        });
        run.click("Sì");
    }
    until_drawn(&mut run, "la fine della sequenza", motor_step, |t| {
        t.iter()
            .any(|d| d == "Sequenza finita: i quattro motori hanno la loro risposta.")
    });
    // L'ordine in cui le uscite sono salite sopra il minimo, una alla volta.
    let mut order: Vec<usize> = Vec::new();
    for (_, outs) in fake.esc_history() {
        let high: Vec<usize> = (0..4).filter(|&i| outs[i] > 1000).collect();
        assert!(high.len() <= 1, "più uscite insieme: {outs:?}");
        if let [i] = high[..] {
            assert_eq!(outs[i], 1100);
            if order.last() != Some(&(i + 1)) {
                order.push(i + 1);
            }
        }
    }
    assert_eq!(order, vec![1, 4, 2, 3]);
    let t = until_drawn(&mut run, "il riepilogo", motor_step, |t| {
        t.iter().any(|d| d == "Riavvia sequenza")
    });
    for out in [
        "OUT1 · 1100 µs",
        "OUT4 · 1100 µs",
        "OUT2 · 1100 µs",
        "OUT3 · 1100 µs",
    ] {
        assert!(t.iter().any(|d| d == out), "{out}: {t:?}");
    }
    assert!(
        !t.iter().any(|d| d.contains("Errore di cablaggio")),
        "{t:?}"
    );
}

/// La zona degli avvisi in ogni stato della fascia, sulla Panoramica e sulla schermata
/// di volo, nei due temi, alle due finestre e alle scale `scales`: due giri con lo
/// stesso ingresso danno lo stesso disegno (nessuno sfarfallio); la striscia sta sotto
/// la barra in alto, sempre nello stesso rettangolo, con i testi interi e separati e
/// «Spegni i motori» quando ci sono dei pulsanti; l'elenco aperto sta sotto la
/// striscia, dentro `LIST_SHARE` della finestra, con i testi interi; la pagina non si
/// sposta (`assert_page_unmoved`), i suoi testi in vista fuori dalla zona sono interi e
/// separati, e la schermata di volo non dice mai «Finestra troppo piccola».
fn banner_frames(scales: &[f32]) {
    use crate::banner::{self, tests, Actions};
    use crate::shell::{BAR_HEIGHT, FOOTER_HEIGHT};
    for &ppp in scales {
        for kind in [ThemeKind::Dark, ThemeKind::Light] {
            for size in crate::testkit::SIZES {
                let mut run = Run::scaled(kind, size, ppp);
                for page in ["panoramica", FLIGHT_PAGE] {
                    run.open(page);
                    run.app.status_override = Some(tests::quiet());
                    run.app.band_state = Default::default();
                    let calm = run.frame(Vec::new());
                    assert!(run.app.band.is_none(), "striscia senza avvisi");
                    let mut fixed = None;
                    for c in tests::every_state() {
                        let models = banner::banners(&c.status, None, "");
                        run.app.status_override = Some(c.status.clone());
                        run.app.band_state = c.band_state();
                        let case =
                            crate::testkit::case(size, kind, ppp, &format!("{page} {}", c.name));
                        let out = run.frame(Vec::new());
                        let band = run
                            .app
                            .band
                            .unwrap_or_else(|| panic!("{case}: nessuna striscia"));
                        assert!(band.top() >= BAR_HEIGHT - 0.5, "{case}: {band:?}");
                        assert_eq!(
                            *fixed.get_or_insert(band),
                            band,
                            "{case}: la striscia si è mossa"
                        );
                        let zone = run.app.zone().unwrap_or(band);
                        assert_page_unmoved(&calm, &out, zone, &case);
                        // Solo quello che disegna la striscia, sopra la pagina che copre.
                        let mut mine = layer_shot(&out, band, &case);
                        mine.texts.retain(|d| band.contains_rect(d.rect));
                        mine.frames.retain(|f| band.contains_rect(*f));
                        crate::testkit::check(&mine, &case);
                        if banner::emergency(&models) != Actions::None {
                            assert!(
                                mine.texts.iter().any(|d| d.text == "Spegni i motori"),
                                "{case}: manca «Spegni i motori»"
                            );
                        }
                        let list = run.app.band_list;
                        if let Some(list) = list {
                            assert!(list.top() >= band.bottom(), "{case}: elenco {list:?}");
                            let screen = run.ctx.content_rect().height();
                            assert!(
                                list.bottom() <= super::LIST_SHARE * screen + 0.5,
                                "{case}: elenco alto fino a {}",
                                list.bottom()
                            );
                            let mut inside = layer_shot(&out, list, &case);
                            tests::without_scrolled_cuts(&mut inside.texts);
                            crate::testkit::check(&inside, &format!("{case}, elenco"));
                        }
                        // La pagina sotto la striscia, fuori dall'elenco: i testi in vista
                        // interi e separati.
                        let bottom = size.y - FOOTER_HEIGHT;
                        let left = if page == FLIGHT_PAGE {
                            RAIL_NARROW
                        } else {
                            RAIL_WIDTH
                        };
                        let below =
                            Rect::from_min_max(pos2(left, band.bottom()), pos2(size.x, bottom));
                        let mut under = shot(&out, below);
                        if page == FLIGHT_PAGE {
                            assert!(
                                under
                                    .texts
                                    .iter()
                                    .all(|d| !d.text.starts_with("Finestra troppo piccola")),
                                "{case}: la schermata di volo è troppo piccola"
                            );
                        }
                        under.texts.retain(|d| {
                            d.clip.expand(0.5).contains_rect(d.rect)
                                && below.contains_rect(d.rect)
                                && list.is_none_or(|l| !l.intersects(d.rect))
                        });
                        crate::testkit::check_overlay(&under, &format!("{case}, pagina"));
                        let mut before = print(&out);
                        for n in 0..4 {
                            let now = print(&run.frame(Vec::new()));
                            assert!(
                                now == before,
                                "{case}, giro {n}: {}",
                                first_difference(&before, &now)
                            );
                            before = now;
                        }
                    }
                }
            }
        }
    }
}

/// La pagina non si è spostata fra `calm` (senza avvisi) e `now` (con la zona degli
/// avvisi in `zone`): ogni testo che c'è una volta sola in tutti e due i giri, fuori
/// dalla zona e dalla barra in alto, sta nello stesso rettangolo.
fn assert_page_unmoved(calm: &FullOutput, now: &FullOutput, zone: Rect, case: &str) {
    use crate::shell::BAR_HEIGHT;
    let before = single_texts(calm);
    for (text, rect) in single_texts(now) {
        if rect.top() < BAR_HEIGHT || rect.intersects(zone) {
            continue;
        }
        if let Some(was) = before.get(&text) {
            assert_eq!(*was, rect, "{case}: «{text}» si è spostato");
        }
    }
}

#[test]
fn the_banner_draws_the_same_frame_and_whole() {
    banner_frames(&[1.0]);
}

/// Come `the_banner_draws_the_same_frame_and_whole`, a 125, 150 e 200 %.
#[test]
#[ignore = "lenta: tutte le fasce su due pagine alle scale 125, 150 e 200 %"]
fn the_banner_draws_whole_at_every_scale() {
    banner_frames(&crate::testkit::SCALES[1..]);
}

/// A 1000 × 640 con la striscia e l'elenco degli avvisi aperto nessuna pagina si sposta:
/// i testi della pagina fuori dalla zona degli avvisi stanno dove stavano senza avvisi,
/// l'elenco passa sopra la pagina dentro `LIST_SHARE` della finestra, i testi in vista
/// della pagina fuori dalla zona sono interi, e la schermata di volo disegna la sua
/// cornice.
#[test]
fn every_page_stays_put_with_the_open_list() {
    use crate::banner::tests;
    use crate::shell::FOOTER_HEIGHT;
    let size = crate::testkit::SIZES[0];
    let open = tests::every_state()
        .into_iter()
        .find(|c| c.name == "tutto insieme, aperto")
        .unwrap_or_else(|| unreachable!());
    let mut run = Run::new(ThemeKind::Dark, size);
    for page in pages(&run) {
        run.open(&page);
        run.app.status_override = Some(tests::quiet());
        run.app.band_state = Default::default();
        let calm = run.frame(Vec::new());
        run.app.status_override = Some(open.status.clone());
        run.app.band_state = open.band_state();
        let out = run.frame(Vec::new());
        let band = run.app.band.expect("striscia");
        let zone = run.app.zone().unwrap_or(band);
        assert_page_unmoved(&calm, &out, zone, &page);
        let list = run
            .app
            .band_list
            .unwrap_or_else(|| panic!("{page}: elenco chiuso"));
        assert!(
            list.bottom() <= super::LIST_SHARE * size.y + 0.5,
            "{page}: elenco fino a {}",
            list.bottom()
        );
        let bottom = size.y - FOOTER_HEIGHT;
        let flight = page == FLIGHT_PAGE;
        let left = if flight { RAIL_NARROW } else { RAIL_WIDTH };
        let below = Rect::from_min_max(pos2(left, band.bottom()), pos2(size.x, bottom));
        let mut under = shot(&out, below);
        assert!(
            under
                .texts
                .iter()
                .all(|d| !d.text.starts_with("Finestra troppo piccola")),
            "{page}: troppo piccola"
        );
        under.texts.retain(|d| {
            d.clip.expand(0.5).contains_rect(d.rect)
                && below.contains_rect(d.rect)
                && !list.intersects(d.rect)
        });
        // Una pagina corta può stare tutta sotto l'elenco.
        if !under.texts.is_empty() {
            crate::testkit::check_overlay(&under, &format!("{page}, pagina sotto l'elenco aperto"));
        }
    }
}

/// Il rettangolo dell'area `id` (una finestra, un riquadro, un menu) nell'ultimo giro.
fn area_of(run: &Run, id: egui::Id) -> Rect {
    run.ctx
        .memory(|m| m.area_rect(id))
        .unwrap_or_else(|| panic!("area {id:?} chiusa"))
}

/// I testi di quello che si disegna dentro `rect` a partire dal suo fondo (la prima
/// forma grande quanto lui): una finestra o un riquadro sopra la pagina, senza la pagina
/// sotto. Restano solo i testi interi nel loro ritaglio: le righe di un elenco tagliate
/// dal suo bordo scorrono.
fn layer_shot(out: &FullOutput, rect: Rect, case: &str) -> crate::testkit::Shot {
    let start = out
        .shapes
        .iter()
        .position(|c| match &c.shape {
            egui::Shape::Rect(r) => {
                (r.rect.min - rect.min).length() < 1.0 && (r.rect.max - rect.max).length() < 1.0
            }
            _ => false,
        })
        .unwrap_or_else(|| panic!("{case}: manca il fondo di {rect:?}"));
    let mine = FullOutput {
        shapes: out.shapes[start..].to_vec(),
        ..Default::default()
    };
    let mut inside = shot(&mine, rect);
    inside
        .texts
        .retain(|d| d.clip.expand(0.5).contains_rect(d.rect));
    inside
}

/// Gli stati della fascia per le prove delle finestre: una fascia, tutte, tutte con
/// l'elenco aperto.
fn band_heights() -> Vec<crate::banner::tests::Case> {
    use crate::banner::tests;
    let mut cases: Vec<_> = tests::every_state()
        .into_iter()
        .filter(|c| ["perso", "tutto insieme", "tutto insieme, aperto"].contains(&c.name))
        .collect();
    assert_eq!(cases.len(), 3);
    for c in &mut cases {
        c.ask = None;
    }
    cases
}

/// «Spegni i motori», poi la sua conferma: l'arresto parte.
fn kill_from_the_band(run: &mut Run, case: &str) {
    use gc_core::pilot::Intent;
    run.click("Spegni i motori");
    run.wait(crate::banner::CLICK_GUARD + 0.05);
    run.click("Sì, spegni i motori");
    assert_eq!(*run.app.band_sent.borrow(), [Intent::Kill], "{case}");
}

/// Revisione del task 19, C1, e revisione 2, N2: con una finestra di una pagina aperta
/// (le modali della revisione dei Parametri e dell'annullamento della calibrazione degli
/// accelerometri, la finestra del confronto con un file) i pulsanti della fascia
/// rispondono, con una fascia, con tutte e con l'elenco aperto: «Spegni i motori» e la
/// sua conferma mandano l'arresto. La finestra sta intera fra il fondo della striscia e
/// il fondo dello schermo, con il titolo e i testi in vista fuori dall'elenco interi, e
/// resta aperta.
#[test]
fn the_emergency_buttons_work_over_a_page_dialog() {
    use crate::pages::{DialogPage, TestDialog};
    for size in crate::testkit::SIZES {
        for dialog in TestDialog::ALL {
            for state in band_heights() {
                let case = format!("{size:?} {dialog:?} {}", state.name);
                let mut run = Run::new(ThemeKind::Dark, size);
                run.app.pages.push(Box::new(DialogPage(dialog)));
                run.app.status_override = Some(state.status.clone());
                run.app.band_state = state.band_state();
                run.open("finestra");
                let out = run.frame(Vec::new());
                let band = run
                    .app
                    .band
                    .unwrap_or_else(|| panic!("{case}: nessuna fascia"));
                let window = area_of(&run, dialog.area_id());
                assert!(
                    window.top() >= band.bottom() - 0.5 && window.bottom() <= size.y + 0.5,
                    "{case}: finestra {window:?} fuori dallo spazio sotto la striscia {band:?}"
                );
                let mut inside = layer_shot(&out, window, &case);
                assert!(
                    inside.texts.iter().any(|d| d.text == dialog.title()),
                    "{case}: titolo"
                );
                if let Some(list) = run.app.band_list {
                    inside.texts.retain(|d| !list.intersects(d.rect));
                }
                crate::testkit::check(&inside, &case);
                kill_from_the_band(&mut run, &case);
                run.frame(Vec::new());
                assert!(
                    run.ctx.memory(|m| m.area_rect(dialog.area_id())).is_some(),
                    "{case}: chiusa"
                );
            }
        }
    }
}

/// Una finestra di una pagina non si sposta mai con gli avvisi: né quando compare una
/// fascia, né quando ne compare un'altra, né quando spariscono (anche per 11 s), né con
/// l'elenco aperto. La striscia, quando c'è, sta sempre nello stesso rettangolo.
#[test]
fn a_page_dialog_does_not_jump_with_the_band() {
    use crate::banner::tests;
    use crate::pages::{DialogPage, TestDialog};
    let size = crate::testkit::SIZES[0];
    let battery = PilotStatusExt::with_low_battery(tests::lost());
    for dialog in TestDialog::ALL {
        let case = format!("{dialog:?}");
        let mut run = Run::new(ThemeKind::Dark, size);
        run.app.pages.push(Box::new(DialogPage(dialog)));
        run.app.status_override = Some(tests::quiet());
        run.open("finestra");
        let at = area_of(&run, dialog.area_id());
        let mut strip = None;
        let steps: [(&str, gc_core::pilot::runtime::PilotStatus, bool); 4] = [
            ("una fascia", tests::lost(), false),
            ("una fascia in più", battery.clone(), false),
            ("elenco aperto", battery.clone(), true),
            ("fasce sparite", tests::quiet(), false),
        ];
        for (what, status, open) in steps {
            run.app.status_override = Some(status);
            run.app.band_state.open = open;
            run.frame(Vec::new());
            run.frame(Vec::new());
            assert_eq!(area_of(&run, dialog.area_id()), at, "{case}: {what}");
            if let Some(now) = run.app.band {
                assert_eq!(*strip.get_or_insert(now), now, "{case}: {what}");
            }
        }
        run.time += 11.0;
        run.frame(Vec::new());
        run.frame(Vec::new());
        assert_eq!(
            area_of(&run, dialog.area_id()),
            at,
            "{case}: fasce sparite da 11 s"
        );
    }
}

/// Il centro di «Scrivi 1 modifica» della revisione di prova, con il puntatore portato
/// prima in `pointer`, quando la finestra dell'app si allarga di 80 punti: la finestra
/// della revisione, centrata, va a destra. Con `pointer` nessuno, dove la finestra va.
fn review_after_a_resize(pointer: Option<Pos2>) -> (Run, Pos2) {
    use crate::pages::{DialogPage, TestDialog};
    let mut run = Run::new(ThemeKind::Dark, crate::testkit::SIZES[0]);
    run.app
        .pages
        .push(Box::new(DialogPage(TestDialog::ParamReview)));
    run.open("finestra");
    let before = area_of(&run, TestDialog::ParamReview.area_id());
    if let Some(at) = pointer {
        run.frame(vec![Event::PointerMoved(at)]);
    }
    run.size.x += 80.0;
    run.frame(Vec::new());
    let out = run.frame(Vec::new());
    assert!(
        area_of(&run, TestDialog::ParamReview.area_id()).left() > before.left() + 1.0,
        "la finestra non si sposta"
    );
    let write = only(&out, "Scrivi 1 modifica")
        .unwrap_or_else(|| panic!("manca «Scrivi 1 modifica»"))
        .center();
    (run, write)
}

/// Pressione e rilascio in `at`, in due giri.
fn press_release(run: &mut Run, at: Pos2) {
    let button = |pressed| Event::PointerButton {
        pos: at,
        button: egui::PointerButton::Primary,
        pressed,
        modifiers: egui::Modifiers::NONE,
    };
    run.frame(vec![Event::PointerMoved(at), button(true)]);
    run.frame(vec![button(false)]);
}

/// I clic presi da «Scrivi» della revisione di prova.
fn taken(run: &Run) -> u32 {
    run.ctx
        .data(|d| d.get_temp::<u32>(egui::Id::NULL.with(crate::pages::TEST_DIALOG_TAKEN)))
        .unwrap_or(0)
}

/// Revisione 3 del task 19, m1: la revisione dei Parametri aperta si sposta quando la
/// finestra dell'app si allarga. Se «Scrivi» arriva sotto il puntatore fermo, una
/// pressione 0,1 s dopo non vale, e lo dicono le parole del clic scartato; dopo la
/// guardia il clic vale. Se va altrove, il puntatore ci arriva e il primo clic vale.
#[test]
fn a_dialog_button_moved_under_the_pointer_takes_no_early_click() {
    let (_, write) = review_after_a_resize(None);
    let (mut run, at) = review_after_a_resize(Some(write));
    assert_eq!(at, write);
    run.wait(0.1);
    press_release(&mut run, write);
    assert_eq!(taken(&run), 0, "preso nella guardia");
    // Il riquadro delle parole si misura in un giro e si disegna in quello dopo.
    run.frame(Vec::new());
    let out = run.frame(Vec::new());
    assert!(
        only(&out, crate::banner::REFUSED).is_some(),
        "nessun segno del clic scartato"
    );
    run.wait(crate::banner::CLICK_GUARD);
    press_release(&mut run, write);
    assert_eq!(taken(&run), 1, "clic dopo la guardia perso");
    let (mut run, at) = review_after_a_resize(Some(pos2(5.0, 5.0)));
    run.wait(0.1);
    press_release(&mut run, at);
    assert_eq!(taken(&run), 1, "clic voluto perso");
}

/// Lo stato `lost` con anche la batteria del joypad bassa: una fascia in più.
struct PilotStatusExt;

impl PilotStatusExt {
    fn with_low_battery(
        lost: gc_core::pilot::runtime::PilotStatus,
    ) -> gc_core::pilot::runtime::PilotStatus {
        gc_core::pilot::runtime::PilotStatus {
            state: lost.state,
            countdown: lost.countdown,
            planned_fallback: lost.planned_fallback,
            ..crate::banner::tests::with_battery(18, Some(true))
        }
    }
}

/// Revisione 2 del task 19, N2: con tutte le fasce e con l'elenco aperto, il riquadro di
/// collegamento del binario stretto e un menu di una pagina che si apre verso l'alto
/// stanno sotto la zona degli avvisi (la striscia e l'elenco aperto), interi o con
/// quello che non ci sta che scorre; con loro aperti i pulsanti della fascia
/// rispondono.
#[test]
fn the_connection_box_and_the_menus_stay_below_the_band() {
    use crate::pages::{DialogPage, TestDialog};
    use gc_core::link::{Command, LinkState};
    use gc_core::transport::Endpoint;
    for size in crate::testkit::SIZES {
        for state in band_heights() {
            // Il riquadro di collegamento del binario stretto, alto: il collegamento non
            // riuscito, con il suo motivo (la porta già presa).
            let case = format!("{size:?} {} riquadro stretto", state.name);
            let mut run = Run::new(ThemeKind::Dark, size);
            run.app.status_override = Some(state.status.clone());
            run.app.band_state = state.band_state();
            run.open(FLIGHT_PAGE);
            realtime();
            let taken = std::net::UdpSocket::bind("127.0.0.1:0").expect("porta");
            let listen = taken.local_addr().expect("indirizzo");
            run.app.gcs.send(Command::Connect(Endpoint::Udp { listen }));
            run.until(|s| matches!(s, LinkState::Failed(_)));
            egui::Popup::open_id(&run.ctx, crate::conn::narrow_popup_id());
            run.frame(Vec::new());
            let out = run.frame(Vec::new());
            let band = run.app.zone().expect("zona degli avvisi");
            let popup = area_of(&run, crate::conn::narrow_popup_id());
            assert!(
                popup.top() >= band.bottom() - 0.5 && popup.bottom() <= size.y + 0.5,
                "{case}: riquadro {popup:?} sotto la fascia {band:?}"
            );
            assert!(!popup.intersects(band.shrink(0.5)), "{case}: sovrapposti");
            let inside = layer_shot(&out, popup, &case);
            crate::testkit::check(&inside, &case);
            kill_from_the_band(&mut run, &case);
            // Un menu in fondo alla pagina, che si apre verso l'alto.
            let case = format!("{size:?} {} menu", state.name);
            let mut run = Run::new(ThemeKind::Dark, size);
            run.app.pages.push(Box::new(DialogPage(TestDialog::Menu)));
            run.app.status_override = Some(state.status.clone());
            run.app.band_state = state.band_state();
            run.open("finestra");
            run.click(TestDialog::MENU);
            run.frame(Vec::new());
            let out = run.frame(Vec::new());
            let band = run.app.zone().expect("zona degli avvisi");
            let items: Vec<_> = crate::testkit::shapes(&out.shapes)
                .texts
                .into_iter()
                .filter(|d| d.text.starts_with("Voce "))
                .collect();
            assert!(!items.is_empty(), "{case}: menu chiuso");
            for d in &items {
                assert!(
                    d.clip.top() >= band.bottom() - 0.5 && d.clip.bottom() <= size.y + 0.5,
                    "{case}: «{}» in {:?} sotto la fascia {band:?}",
                    d.text,
                    d.clip
                );
            }
            kill_from_the_band(&mut run, &case);
        }
    }
}

/// Revisione 2 del task 19, m7, e revisione di `fix-volo-flicker`, I2: con la fascia
/// alta («tutto insieme») il tooltip di ogni voce del binario stretto (le icone, il
/// punto e il pulsante del collegamento, quest'ultimo in fondo, dove il tooltip cresce
/// verso l'alto), a 1000 × 640 e a 1360 × 860, si apre a destra del binario, dentro la
/// finestra e sotto la fascia, mai sopra di lei. I tooltip si riconoscono dal posto
/// (un testo nuovo che comincia accanto al bordo del binario), non dal titolo di una
/// voce.
#[test]
fn a_rail_tooltip_never_draws_over_the_band() {
    for size in crate::testkit::SIZES {
        let state = band_heights()
            .into_iter()
            .find(|c| c.name == "tutto insieme")
            .unwrap_or_else(|| unreachable!());
        let mut run = Run::new(ThemeKind::Dark, size).with_tooltips();
        run.app.status_override = Some(state.status.clone());
        run.open(FLIGHT_PAGE);
        run.wait(0.5);
        let before = single_texts(&run.frame(vec![Event::PointerGone]));
        let band = run.app.band.expect("fascia");
        let screen = Rect::from_min_size(Pos2::ZERO, size);
        let (mut seen, mut button) = (0, false);
        let mut y = 4.0;
        while y < size.y - 4.0 {
            run.frame(vec![Event::PointerMoved(pos2(RAIL_NARROW / 2.0, y))]);
            run.wait(0.6);
            let out = run.frame(Vec::new());
            for d in crate::testkit::shapes(&out.shapes).texts {
                let beside = d.rect.min.x >= RAIL_NARROW && d.rect.min.x < RAIL_NARROW + 20.0;
                if before.contains_key(&d.text) || !beside {
                    continue;
                }
                seen += 1;
                button |= d.text.ends_with(" · clic: collegamento");
                assert!(
                    !d.rect.intersects(band)
                        && d.rect.top() >= band.bottom() - 0.5
                        && screen.contains_rect(d.rect),
                    "{size:?} y={y}: «{}» {:?} sopra la fascia {band:?} o fuori finestra",
                    d.text,
                    d.rect
                );
            }
            y += 8.0;
        }
        assert!(seen > 0, "{size:?}: nessun tooltip visto");
        assert!(
            button,
            "{size:?}: il pulsante del collegamento non ha il tooltip"
        );
    }
}

/// Il tooltip di una voce del binario stretto ancorato al fondo della zona degli avvisi
/// (la voce sta più in alto) segue l'elenco nello stesso giro in cui si apre o si chiude:
/// il binario si disegna prima della zona e ne legge il fondo del giro prima
/// (`band_bottom`): quando l'elenco si chiude o si riapre il giro si rifà, e il tooltip
/// sta già dove starà a regime, senza un quadro con il posto vecchio.
#[test]
fn a_rail_tooltip_follows_the_band_in_the_same_frame() {
    let size = crate::testkit::SIZES[0];
    let status = band_heights()
        .into_iter()
        .find(|c| c.name == "tutto insieme")
        .unwrap_or_else(|| unreachable!())
        .status;
    let mut run = Run::new(ThemeKind::Dark, size).with_tooltips();
    run.app.status_override = Some(status);
    run.app.band_state.open = true;
    run.open(FLIGHT_PAGE);
    run.frame(Vec::new());
    let band = run.app.band.expect("striscia");
    let at = pos2(RAIL_NARROW / 2.0, band.top() + 20.0);
    let tip = |run: &mut Run, events: Vec<Event>| -> Rect {
        let out = run.frame(events);
        let titles: Vec<String> = run.app.nav.iter().map(|e| e.title.clone()).collect();
        crate::testkit::shapes(&out.shapes)
            .texts
            .into_iter()
            .find(|d| {
                titles.contains(&d.text)
                    && d.rect.min.x >= RAIL_NARROW
                    && d.rect.min.x < RAIL_NARROW + 20.0
            })
            .map(|d| d.rect)
            .unwrap_or_else(|| panic!("nessun tooltip"))
    };
    run.frame(vec![Event::PointerMoved(at)]);
    run.wait(1.0);
    let on = tip(&mut run, Vec::new());
    for (name, open) in [("si chiude", false), ("si riapre", true)] {
        run.app.band_state.open = open;
        let first = tip(&mut run, Vec::new());
        run.wait(1.0);
        let settled = tip(&mut run, Vec::new());
        assert_eq!(
            first, settled,
            "l'elenco {name}: il tooltip salta dopo un quadro"
        );
        if open {
            assert_eq!(settled, on, "l'elenco si è riaperto e il tooltip no");
        } else {
            assert_ne!(settled, on, "senza elenco il tooltip sta dov'era con lui");
        }
    }
}

// ---- La calibrazione degli ESC, dalla pagina al veicolo finto con il worker vero ----

/// Un clic sul testo `text` mezzo secondo dopo, nel tempo dei giri: due clic
/// vicini sarebbero un doppio clic, e il secondo clic di un doppio clic sui
/// pulsanti della calibrazione non conta (di proposito). Il tempo dei giri
/// salta senza giri: trenta giri dell'app intera, su una macchina carica,
/// costerebbero secondi veri, e la discesa automatica del worker (3 s veri dopo
/// «Collegato») arriverebbe prima del clic sui due bip.
fn esc_click(run: &mut Run, text: &str) {
    run.time += 0.5;
    run.click(text);
}

/// Il minimo e il massimo delle uscite dei motori del banco (`MOT_PWM_MIN`,
/// `MOT_PWM_MAX`).
const ESC_MIN: u16 = 1000;
const ESC_MAX: u16 = 2000;

/// Un registro degli ESC tutto suo nella cartella temporanea, vuoto.
fn esc_register_path(name: &str) -> std::path::PathBuf {
    let dir = std::env::temp_dir().join(format!("gc-esc-app-{}-{name}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("cartella temporanea");
    dir.join("esc.json")
}

/// Giri finché il worker non soddisfa `ready` (lo stato condiviso intero).
fn until_shared(run: &mut Run, what: &str, ready: impl Fn(&gc_core::link::Shared) -> bool) {
    let deadline = std::time::Instant::now() + MOTOR_WAIT;
    while std::time::Instant::now() < deadline {
        run.frame(Vec::new());
        if run.app.gcs.read(&ready) {
            return;
        }
        run.breathe();
    }
    panic!("{what}: {:?}", run.app.gcs.read(|s| s.calib.motors.clone()));
}

/// L'app collegata al finto con `params` sulla scheda «Calibrazione ESC», con
/// il registro degli ESC in una cartella temporanea, fino al passo 4: «Serve
/// davvero?» (nessuna registrazione), le tre conferme della sicurezza, il
/// protocollo. Il registro è in `path`.
fn esc_ready(
    params: Vec<(String, f32)>,
    path: &std::path::Path,
) -> (Run, gc_core::sim::FakeVehicle) {
    use gc_core::link::{Command, LinkState};
    let (mut run, fake) = Run::with_bench(ThemeKind::Dark, vec2(1360.0, 3000.0), params, |f| {
        // L'heartbeat più fitto del secondo, come in `motors_ready`: con quello a 1 Hz
        // un battito in ritardo basta a togliere la tenuta (`NoFreshHeartbeat`).
        f.set_heartbeat_period(std::time::Duration::from_millis(200));
        // Una scheda con il suo UID: il registro degli ESC è per scheda.
        f.set_uid(ESC_BOARD_UID);
    });
    run.app.esc = crate::pages::EscStore::load(Some(path.to_path_buf()));
    // Il segnale di vita come nelle altre prove dei motori con l'app intera
    // (`NO_LAPSE`): l'interfaccia ferma la prova `EscAbort::Freeze`, che lo rimette.
    run.app.gcs.send(Command::TestKeepAlive(NO_LAPSE));
    run.until(|s| *s == LinkState::Connected);
    run.open("esc");
    until_drawn(&mut run, "la scheda pronta", motor_step, |t| {
        t.iter().any(|d| d == "Manca: Eliche tolte")
    });
    esc_click(&mut run, crate::pages::motori_tab(1));
    // Il registro si legge con l'identità della scheda confermata.
    until_drawn(&mut run, "passo 1, registro letto", motor_step, |t| {
        t.iter().any(|d| d == "Passo 1 di 8: Serve davvero?")
            && t.iter()
                .any(|d| d == "Nessuna calibrazione registrata: serve.")
    });
    esc_click(&mut run, "Avanti");
    esc_click(&mut run, "Ho tolto le eliche");
    until_shared(&mut run, "eliche confermate", |s| s.calib.props_removed);
    esc_click(
        &mut run,
        "Gli ESC sono spenti: la batteria degli ESC è staccata",
    );
    until_shared(&mut run, "ESC spenti confermati", |s| s.calib.esc_unpowered);
    esc_click(&mut run, "Nessuno è vicino al drone");
    until_drawn(&mut run, "passo 3", motor_step, |t| {
        t.iter().any(|d| d == "Passo 3 di 8: Protocollo")
    });
    esc_click(&mut run, "Avanti");
    until_drawn(&mut run, "passo 4", motor_step, |t| {
        t.iter().any(|d| d == "Passo 4 di 8: Uscite al massimo")
            && !t.iter().any(|d| d.starts_with("Manca: "))
    });
    (run, fake)
}

/// L'UID della scheda del finto nelle prove degli ESC, e la sua scheda nel
/// registro (`esc_register::board_key`).
const ESC_BOARD_UID: u64 = 0x00C0_FFEE_0000_0025;
const ESC_BOARD: &str = "00C0FFEE00000025";

/// Le uscite 1-4 di un giro della scheda.
fn esc_outputs(o: &[u16; 8]) -> [u16; 4] {
    [o[0], o[1], o[2], o[3]]
}

/// Dalla storia delle uscite del finto dopo `since`: le quattro tornano al
/// minimo e nessuna sale più sopra il minimo.
fn assert_left_at_min(fake: &gc_core::sim::FakeVehicle, since: std::time::Instant, what: &str) {
    let history: Vec<[u16; 4]> = fake
        .esc_history()
        .into_iter()
        .filter(|(at, _)| *at >= since)
        .map(|(_, o)| esc_outputs(&o))
        .collect();
    let settled = history
        .iter()
        .position(|o| o.iter().all(|&v| v <= ESC_MIN))
        .unwrap_or_else(|| panic!("{what}: mai tutte al minimo: {history:?}"));
    assert!(
        history[settled..]
            .iter()
            .all(|o| o.iter().all(|&v| v <= ESC_MIN)),
        "{what}: un'uscita sopra il minimo dopo l'arresto: {history:?}"
    );
    assert!(
        fake.esc_outputs()[..4].iter().all(|&v| v <= ESC_MIN),
        "{what}: {:?}",
        fake.esc_outputs()
    );
}

/// Dalla storia delle uscite del finto: dopo che le quattro sono state al
/// massimo insieme, mai una sola o tre al massimo: scendono insieme.
fn assert_descent_together(fake: &gc_core::sim::FakeVehicle) {
    let history: Vec<[u16; 4]> = fake
        .esc_history()
        .into_iter()
        .map(|(_, o)| esc_outputs(&o))
        .collect();
    let all = history
        .iter()
        .position(|o| o.iter().all(|&v| v == ESC_MAX))
        .unwrap_or_else(|| panic!("mai tutte al massimo: {history:?}"));
    for o in &history[all..] {
        let high = o.iter().filter(|&&v| v == ESC_MAX).count();
        assert!(high == 0 || high == 4, "uscite non insieme: {history:?}");
    }
}

/// Le uscite al massimo dalla pagina: la salita, una lettera alla volta, fino
/// al passo 5.
fn esc_to_max(run: &mut Run, fake: &gc_core::sim::FakeVehicle) {
    use gc_core::calib::motors::MotorPhase;
    esc_click(run, "Porta le uscite al massimo");
    until_motors(run, "le quattro al massimo", |v| {
        matches!(v.phase, MotorPhase::EscMax { at_max: true, .. })
    });
    until_drawn(run, "passo 5", motor_step, |t| {
        t.iter().any(|d| d == "Passo 5 di 8: Batteria collegata")
            && t.iter().any(|d| d == "Batteria collegata")
    });
    assert_eq!(esc_outputs(&fake.esc_outputs()), [ESC_MAX; 4]);
}

/// La calibrazione intera dalla pagina: le uscite al massimo, «Batteria
/// collegata» e la discesa che G-Controller dà da solo dopo 2,5 s, vista al
/// minimo, la sola domanda «Calibrazione ok?», la registrazione con la data di
/// oggi e la scheda. Le uscite scendono insieme e restano al minimo.
#[test]
fn the_whole_esc_calibration_runs_from_the_page() {
    use gc_core::calib::motors::{MotorPhase, StopReason};
    let path = esc_register_path("intera");
    let (mut run, fake) = esc_ready(gc_core::sim::bench_params(), &path);
    esc_to_max(&mut run, &fake);
    let lowered = run.net_now();
    esc_click(&mut run, "Batteria collegata");
    until_motors(&mut run, "al minimo", |v| {
        v.phase == MotorPhase::Stopped(StopReason::EscAtMin)
    });
    // La discesa non parte prima del tempo fisso dal clic: nella storia del
    // finto le uscite restano al massimo almeno 2,5 s dopo il clic.
    let down = fake
        .esc_history()
        .into_iter()
        .find(|(at, o)| *at >= lowered && esc_outputs(o).iter().all(|&v| v < ESC_MAX))
        .map(|(at, _)| at)
        .expect("la discesa nella storia");
    let after = down.saturating_duration_since(lowered);
    assert!(
        after >= std::time::Duration::from_millis(2500),
        "discesa dopo {after:?}"
    );
    let t = until_drawn(&mut run, "la domanda dell'esito", motor_step, |t| {
        t.iter().any(|d| d == "Calibrazione ok?")
    });
    assert!(!t.iter().any(|d| d.contains("bip")), "una domanda sui bip");
    esc_click(&mut run, "Sì");
    let date = crate::pages::esc_today();
    until_drawn(&mut run, "registrata", motor_step, |t| {
        t.iter()
            .any(|d| *d == format!("Calibrazione riuscita, registrata il {date}."))
    });
    let register = gc_core::calib::esc_register::load(&path).expect("registro");
    let latest = register.latest_for(ESC_BOARD).expect("una voce");
    assert_eq!((latest.mot_pwm_type, latest.rc_speed), (2.0, 1600.0));
    assert_eq!(latest.date, date);
    assert_eq!(latest.board.as_deref(), Some(ESC_BOARD));
    assert_left_at_min(&fake, lowered, "discesa");
    assert_descent_together(&fake);
    esc_click(&mut run, "Avanti");
    until_drawn(&mut run, "verifica", motor_step, |t| {
        t.iter().any(|d| d == "Passo 7 di 8: Verifica")
    });
}

/// La barra spaziatrice dopo «Batteria collegata», prima della discesa: è lo
/// STOP, come in ogni passo. Le uscite tornano al minimo, la pagina dice di
/// staccare la batteria e di rifare, e la discesa non parte più.
#[test]
fn the_space_bar_stops_the_calibration_after_the_battery() {
    use gc_core::calib::motors::{MotorPhase, StopReason};
    let path = esc_register_path("spazio");
    let (mut run, fake) = esc_ready(gc_core::sim::bench_params(), &path);
    esc_to_max(&mut run, &fake);
    esc_click(&mut run, "Batteria collegata");
    let lowered = run.net_now();
    run.frame(vec![egui::Event::Key {
        key: egui::Key::Space,
        physical_key: None,
        pressed: true,
        repeat: false,
        modifiers: egui::Modifiers::NONE,
    }]);
    until_motors(&mut run, "fermata", |v| {
        matches!(v.phase, MotorPhase::Stopped(_))
    });
    assert_eq!(
        run.app.gcs.read(|s| s.calib.motors.phase),
        MotorPhase::Stopped(StopReason::User)
    );
    until_drawn(&mut run, "la frase dell'arresto", motor_step, |t| {
        t.iter().any(|d| d.contains(crate::pages::ESC_LEFT_POWERED))
    });
    assert_left_at_min(&fake, lowered, "STOP dopo la batteria");
}

/// Una lettera che non sale (il comando di B perso in rete): il worker ferma
/// tutto, la pagina dice perché e che gli ESC spenti non hanno imparato
/// niente, e le uscite restano al minimo.
#[test]
fn a_letter_that_does_not_rise_stops_and_says_so() {
    use gc_core::calc::motors::Letter;
    use gc_core::calib::motors::{MotorPhase, StopReason};
    let path = esc_register_path("lettera");
    let (mut run, fake) = esc_ready(gc_core::sim::bench_params(), &path);
    fake.lose_motor_commands(1, 1);
    let started = run.net_now();
    esc_click(&mut run, "Porta le uscite al massimo");
    until_motors(&mut run, "B non salita", |v| {
        v.phase == MotorPhase::Stopped(StopReason::EscNotRaised { letter: Letter::B })
    });
    until_drawn(&mut run, "la frase dell'arresto", motor_step, |t| {
        t.iter()
            .any(|d| d.contains(crate::pages::ESC_LEFT_UNPOWERED))
            && t.iter().any(|d| d == "Passo 2 di 8: Sicurezza")
    });
    assert_left_at_min(&fake, started, "lettera non salita");
}

/// I rinnovi del massimo persi in rete: niente ACK, il worker manda lo STOP
/// (`AckNotSeen`), la pagina dice che la batteria può essere collegata e di
/// staccarla, e le uscite tornano al minimo.
#[test]
fn lost_renewals_stop_and_say_unplug() {
    use gc_core::calib::motors::{MotorPhase, StopReason};
    let path = esc_register_path("rinnovi");
    let (mut run, fake) = esc_ready(gc_core::sim::bench_params(), &path);
    esc_to_max(&mut run, &fake);
    let lost = run.net_now();
    fake.lose_motor_commands(0, 2);
    until_motors(&mut run, "rinnovi persi", |v| {
        v.phase == MotorPhase::Stopped(StopReason::AckNotSeen)
    });
    until_drawn(&mut run, "la frase dell'arresto", motor_step, |t| {
        t.iter().any(|d| d.contains(crate::pages::ESC_LEFT_POWERED))
    });
    assert_left_at_min(&fake, lost, "rinnovi persi");
}

/// `MOT_SAFE_DISARM` 1 (dopo lo STOP le uscite non tornerebbero al minimo): il
/// passo 4 non parte e dice perché; alla scheda non arriva niente.
#[test]
fn safe_disarm_not_zero_keeps_the_outputs_down() {
    let mut params = gc_core::sim::bench_params();
    if let Some(p) = params.iter_mut().find(|(n, _)| n == "MOT_SAFE_DISARM") {
        p.1 = 1.0;
    }
    let path = esc_register_path("safe-disarm");
    use gc_core::link::LinkState;
    let (mut run, fake) = Run::with_bench(ThemeKind::Dark, vec2(1360.0, 3000.0), params, |_| {});
    run.app.esc = crate::pages::EscStore::load(Some(path));
    run.until(|s| *s == LinkState::Connected);
    run.open("esc");
    until_drawn(&mut run, "la scheda pronta", motor_step, |t| {
        t.iter().any(|d| d == "Manca: Eliche tolte")
    });
    esc_click(&mut run, crate::pages::motori_tab(1));
    until_drawn(&mut run, "MOT_SAFE_DISARM detto", motor_step, |t| {
        t.iter().any(|d| d == "MOT_SAFE_DISARM a 0")
    });
    let out = run.frame(Vec::new());
    let texts = drawn_texts(&out);
    let condition = texts
        .iter()
        .position(|d| d == "MOT_SAFE_DISARM a 0")
        .and_then(|i| texts.get(i + 1));
    assert!(
        condition.is_some_and(|v| v.starts_with("1 · ")),
        "{condition:?}"
    );
    assert!(!fake.motor_test_active());
    assert!(fake
        .esc_history()
        .iter()
        .all(|(_, o)| esc_outputs(o).iter().all(|&v| v <= ESC_MIN)));
}

/// Aspetta un SERVO_OUTPUT_RAW arrivato da meno di `FRESH_NOW` con le quattro
/// uscite al massimo.
fn until_fresh_at_max(run: &mut Run, what: &str) {
    const FRESH_NOW: std::time::Duration = std::time::Duration::from_millis(30);
    let fresh = |run: &Run| {
        let now = run.net_now();
        run.app.gcs.read(|s| {
            s.vehicle
                .servo
                .zip(s.vehicle.servo_at)
                .is_some_and(|(o, at)| {
                    now.saturating_duration_since(at) <= FRESH_NOW
                        && esc_outputs(&o) == [ESC_MAX; 4]
                })
        })
    };
    assert!(
        run.net_until(MOTOR_WAIT, fresh),
        "{what}: uscite mai fresche al massimo"
    );
}

/// Come si interrompe una calibrazione in un passo.
#[derive(Debug, Clone, Copy)]
enum EscAbort {
    Stop,
    Leave,
    Freeze,
}

/// Una calibrazione interrotta al passo `at` (4: in salita; 5: al massimo,
/// prima dei due bip) nel modo `how`: la scheda chiude la prova, le uscite
/// tornano al minimo e ci restano, e la pagina dice come possono essere
/// rimasti gli ESC.
fn esc_abort(at: u8, how: EscAbort) {
    use gc_core::calib::motors::{MotorPhase, StopReason};
    let what = format!("passo {at}, {how:?}");
    let path = esc_register_path(&format!("arresto-{at}-{how:?}"));
    let (mut run, fake) = esc_ready(gc_core::sim::bench_params(), &path);
    match at {
        4 => {
            // La salita trattenuta: C non arriva mai, e prima del suo limite si
            // interrompe.
            fake.lose_motor_commands(2, 1);
            esc_click(&mut run, "Porta le uscite al massimo");
            until_motors(&mut run, &what, |v| {
                matches!(v.phase, MotorPhase::EscMax { at_max: false, .. })
            });
        }
        _ => esc_to_max(&mut run, &fake),
    }
    let since = run.net_now();
    let reason = match how {
        EscAbort::Stop => {
            run.click("STOP");
            StopReason::User
        }
        EscAbort::Leave => {
            // Al passo 5 le uscite viste al massimo fino all'uscita: un
            // SERVO_OUTPUT_RAW appena arrivato con le quattro al massimo, così
            // nessuna `tick` del worker può trovarle vecchie (`EscNotAtMax`)
            // prima dello STOP della pagina lasciata, che parte subito dopo.
            if at == 5 {
                until_fresh_at_max(&mut run, &what);
            }
            run.app.go_to("panoramica".to_string());
            StopReason::User
        }
        EscAbort::Freeze => {
            // Il segnale di vita torna a valere, più corto di `KEEPALIVE` (1 s, quanto
            // `ESC_RISE_WAIT`): al passo 4 la salita trattenuta scadrebbe insieme a lui;
            // così l'arresto è quello dell'interfaccia ferma.
            run.app.gcs.send(gc_core::link::Command::TestKeepAlive(
                std::time::Duration::from_millis(200),
            ));
            // L'interfaccia ferma: nessun giro dell'app finché la prova del finto è
            // aperta.
            run.net_until(MOTOR_WAIT, |_| !fake.motor_test_active());
            StopReason::KeepAliveLapsed
        }
    };
    until_motors(&mut run, &what, |v| v.phase == MotorPhase::Stopped(reason));
    assert!(!fake.motor_test_active(), "{what}");
    if let EscAbort::Leave = how {
        run.open("esc");
    }
    let advice = if at == 4 {
        crate::pages::ESC_LEFT_UNPOWERED
    } else {
        crate::pages::ESC_LEFT_POWERED
    };
    until_drawn(&mut run, &what, motor_step, |t| {
        t.iter().any(|d| d.contains(advice))
    });
    assert_left_at_min(&fake, since, &what);
}

#[test]
fn a_stop_at_max_says_unplug() {
    esc_abort(5, EscAbort::Stop);
}

/// Ogni passo con le uscite comandate, interrotto in ogni modo: STOP, pagina
/// lasciata, interfaccia ferma.
#[test]
#[ignore = "app intera con il worker vero, sei calibrazioni: la lancia il coordinatore all'unione"]
fn every_esc_step_stops_in_every_way() {
    for at in [4, 5] {
        for how in [EscAbort::Stop, EscAbort::Leave, EscAbort::Freeze] {
            esc_abort(at, how);
        }
    }
}

/// I comandi alla finestra mandati nel giro `out`.
fn window_commands(out: &FullOutput) -> Vec<egui::ViewportCommand> {
    out.viewport_output
        .get(&egui::ViewportId::ROOT)
        .map(|v| v.commands.clone())
        .unwrap_or_default()
}

/// Un clic sul testo `text`, che c'è una volta sola, con i comandi alla finestra dei
/// suoi giri.
fn click_commands(run: &mut Run, text: &str) -> Vec<egui::ViewportCommand> {
    let out = run.frame(Vec::new());
    let at = only(&out, text)
        .unwrap_or_else(|| panic!("«{text}» non c'è o non è solo"))
        .center();
    press_at(run, at)
}

/// Pressione e rilascio in `at`, con i comandi alla finestra dei loro giri.
fn press_at(run: &mut Run, at: Pos2) -> Vec<egui::ViewportCommand> {
    let button = |pressed| Event::PointerButton {
        pos: at,
        button: egui::PointerButton::Primary,
        pressed,
        modifiers: egui::Modifiers::NONE,
    };
    let mut sent = window_commands(&run.frame(vec![Event::PointerMoved(at), button(true)]));
    sent.extend(window_commands(&run.frame(vec![button(false)])));
    sent
}

/// Lo stato del pilota con il joypad attivato e la scheda `armed`.
fn active_on(
    mut s: gc_core::pilot::runtime::PilotStatus,
    armed: Option<bool>,
) -> gc_core::pilot::runtime::PilotStatus {
    s.activation = Some(gc_core::pilot::Activation::Flight);
    s.armed = armed;
    s
}

/// Revisione 2 del task 20, fuori ambito: con il flusso del joypad attivo e la scheda
/// armata o di stato ignoto, la richiesta di chiusura è annullata e la domanda dice cosa
/// succede; «Resta» la chiude e la finestra resta, «Chiudi comunque» chiude davvero e la
/// richiesta dopo passa. «Chiudi comunque» comparso sotto il puntatore fermo ha la
/// guardia del clic.
#[test]
fn closing_with_the_joypad_active_on_an_armed_board_asks_first() {
    use super::close::{CLOSE_ANYWAY, CLOSE_TITLE, STAY};
    use egui::ViewportCommand::{CancelClose, Close};
    for armed in [Some(true), None] {
        let case = format!("{armed:?}");
        let mut run = Run::new(ThemeKind::Dark, crate::testkit::SIZES[1]);
        run.app.status_override = Some(active_on(crate::banner::tests::quiet(), armed));
        run.wait(0.2);
        let out = run.request_close();
        // A finestra visibile solo l'annullamento: la finestra non si sposta.
        assert_eq!(window_commands(&out), vec![CancelClose], "{case}");
        let out = run.frame(Vec::new());
        assert!(only(&out, CLOSE_TITLE).is_some(), "{case}: nessuna domanda");
        let words = crate::testkit::shapes(&out.shapes);
        assert!(
            words
                .texts
                .iter()
                .any(|d| d.text.contains("Failsafe radio dopo —: —")),
            "{case}: le parole dei failsafe"
        );
        let anyway = only(&out, CLOSE_ANYWAY)
            .unwrap_or_else(|| panic!("{case}: manca «{CLOSE_ANYWAY}»"))
            .center();
        assert!(!click_commands(&mut run, STAY).contains(&Close), "{case}");
        let out = run.frame(Vec::new());
        assert!(only(&out, CLOSE_TITLE).is_none(), "{case}: «{STAY}»");
        // Il puntatore fermo dove comparirà «Chiudi comunque»: il clic subito è scartato.
        run.frame(vec![Event::PointerMoved(anyway)]);
        run.wait(0.5);
        assert!(
            window_commands(&run.request_close()).contains(&CancelClose),
            "{case}"
        );
        assert!(
            !press_at(&mut run, anyway).contains(&Close),
            "{case}: guardia"
        );
        assert!(!run.app.close.confirmed, "{case}");
        run.wait(crate::banner::CLICK_GUARD + 0.05);
        assert!(
            click_commands(&mut run, CLOSE_ANYWAY).contains(&Close),
            "{case}"
        );
        assert!(
            !window_commands(&run.request_close()).contains(&CancelClose),
            "{case}"
        );
    }
}

/// n6-2 della ri-revisione 6 del task 25: a finestra ridotta a icona eframe 0.37 chiama solo
/// `App::logic` e chiude se lei non annulla la richiesta. Con il flusso attivo e la scheda
/// armata o di stato ignoto la richiesta si annulla anche allora, la finestra torna davanti
/// e la domanda è aperta al ritorno; con la scheda disarmata o il joypad spento la
/// chiusura passa, e la finestra resta dov'è.
#[test]
fn closing_a_minimized_window_with_the_joypad_active_asks_first() {
    use super::close::CLOSE_TITLE;
    use egui::ViewportCommand::{CancelClose, Focus, Minimized};
    let quiet = crate::banner::tests::quiet();
    let mut off = active_on(quiet.clone(), Some(true));
    off.activation = None;
    for (case, s, ask) in [
        ("armata", active_on(quiet.clone(), Some(true)), true),
        ("ignota", active_on(quiet.clone(), None), true),
        ("disarmata", active_on(quiet, Some(false)), false),
        ("spento", off, false),
    ] {
        let mut run = Run::new(ThemeKind::Dark, crate::testkit::SIZES[1]);
        run.app.status_override = Some(s);
        run.wait(0.2);
        let _ = run.hidden();
        let out = run.request_close_hidden();
        let sent = out
            .viewport_commands
            .get(&egui::ViewportId::ROOT)
            .cloned()
            .unwrap_or_default();
        if ask {
            assert_eq!(sent, vec![CancelClose, Minimized(false), Focus], "{case}");
            assert!(run.app.close.open, "{case}");
            // Al primo giro visibile la finestra della domanda si misura, come dopo la X a
            // finestra visibile; al secondo si vede.
            run.frame(Vec::new());
            assert!(run.app.close.open, "{case}");
            let out = run.frame(Vec::new());
            assert!(only(&out, CLOSE_TITLE).is_some(), "{case}: nessuna domanda");
        } else {
            assert!(sent.is_empty(), "{case}: {sent:?}");
            assert!(!run.app.close.open, "{case}");
        }
    }
}

/// Con la scheda disarmata, o il joypad non attivato, la chiusura è immediata.
#[test]
fn closing_with_a_disarmed_board_or_no_joypad_is_immediate() {
    use super::close::CLOSE_TITLE;
    let quiet = crate::banner::tests::quiet();
    let mut off = active_on(quiet.clone(), Some(true));
    off.activation = None;
    for (case, s) in [
        ("disarmata", active_on(quiet, Some(false))),
        ("spento", off),
    ] {
        let mut run = Run::new(ThemeKind::Dark, crate::testkit::SIZES[1]);
        run.app.status_override = Some(s);
        run.wait(0.2);
        let out = run.request_close();
        assert!(window_commands(&out).is_empty(), "{case}");
        assert!(
            only(&run.frame(Vec::new()), CLOSE_TITLE).is_none(),
            "{case}"
        );
    }
}

/// La domanda della chiusura sta intera sotto la striscia degli avvisi, nei due temi,
/// alle due finestre e alle scale, con una fascia, con tutte e con l'elenco aperto (i
/// testi fuori dall'elenco); i pulsanti della fascia rispondono («Spegni i motori» e la
/// sua conferma) e la domanda resta aperta.
#[test]
fn the_band_works_over_the_close_question() {
    use super::close::{area_id, CLOSE_TITLE};
    for kind in [ThemeKind::Dark, ThemeKind::Light] {
        for ppp in crate::testkit::SCALES {
            for size in crate::testkit::SIZES {
                for state in band_heights() {
                    let case = format!("{kind:?} {ppp} {size:?} {}", state.name);
                    let mut run = Run::scaled(kind, size, ppp);
                    run.app.status_override = Some(active_on(state.status.clone(), Some(true)));
                    run.app.band_state = state.band_state();
                    run.wait(0.3);
                    run.request_close();
                    let out = run.settle(&case);
                    let band = run
                        .app
                        .band
                        .unwrap_or_else(|| panic!("{case}: nessuna fascia"));
                    let window = area_of(&run, area_id());
                    assert!(
                        window.top() >= band.bottom() - 0.5 && window.bottom() <= size.y + 0.5,
                        "{case}: domanda {window:?} fuori dallo spazio sotto la striscia {band:?}"
                    );
                    let mut inside = layer_shot(&out, window, &case);
                    assert!(
                        inside.texts.iter().any(|d| d.text == CLOSE_TITLE),
                        "{case}: titolo"
                    );
                    if let Some(list) = run.app.band_list {
                        inside.texts.retain(|d| !list.intersects(d.rect));
                    }
                    crate::testkit::check(&inside, &case);
                    if ppp == 1.0 {
                        kill_from_the_band(&mut run, &case);
                        run.frame(Vec::new());
                        assert!(run.app.close.open, "{case}: chiusa");
                    }
                }
            }
        }
    }
}

/// La conferma «Rimuovi» delle Impostazioni con la guardia dei clic: la finestra dell'app
/// che si stringe fa andare a capo i testi sopra e porta «Rimuovi» sotto il puntatore
/// fermo; un clic subito dopo non toglie la chiave e lo dicono le parole del clic
/// scartato, uno dopo `CLICK_GUARD` la toglie. Vista fallire con il clic di `ask_box`
/// senza guardia.
#[test]
fn the_settings_confirmation_is_guarded_when_it_moves_under_the_pointer() {
    use crate::keystore::ApiKey;
    let (wide, narrow) = (vec2(1360.0, 860.0), vec2(1000.0, 860.0));
    let mut run = Run::new(ThemeKind::Dark, wide);
    run.app
        .map_key
        .save(ApiKey::parse("prova").unwrap_or_else(|_| panic!("formato")))
        .unwrap_or_else(|_| panic!("salvataggio"));
    run.open(SETTINGS_PAGE);
    run.click("Rimuovi la chiave");
    let sized = |run: &mut Run, size: Vec2| {
        run.size = size;
        run.frame(Vec::new());
        run.frame(Vec::new())
    };
    // Dove sarà «Rimuovi» nella finestra stretta, e lì il puntatore, nella larga.
    let out = sized(&mut run, narrow);
    let there = only(&out, "Rimuovi")
        .unwrap_or_else(|| panic!("«Rimuovi» nella finestra stretta"))
        .center();
    let out = sized(&mut run, wide);
    let away = only(&out, "Rimuovi").unwrap_or_else(|| panic!("«Rimuovi» nella larga"));
    assert!(!away.contains(there), "stringere non sposta «Rimuovi»");
    run.wait(crate::banner::CLICK_GUARD + 0.05);
    run.frame(vec![Event::PointerMoved(there)]);
    // La finestra si stringe: «Rimuovi» arriva sotto il puntatore.
    let out = sized(&mut run, narrow);
    assert!(only(&out, "Rimuovi").is_some_and(|r| r.contains(there)));
    press_at(&mut run, there);
    let out = run.frame(Vec::new());
    assert!(
        run.app.map_key.arcgis_key().is_some(),
        "chiave tolta dal clic scartato"
    );
    assert!(
        only(&out, crate::banner::REFUSED).is_some(),
        "le parole del clic scartato"
    );
    run.wait(crate::banner::CLICK_GUARD + 0.05);
    press_at(&mut run, there);
    run.frame(Vec::new());
    assert!(run.app.map_key.arcgis_key().is_none(), "chiave non tolta");
}

/// Lo sfarfallio all'apertura: il primo giro di una pagina, quello che si vede subito dopo
/// il clic, è già quello fermo, senza colonne vuote o colori che cambiano al giro dopo. Si
/// apre ogni pagina, e ogni scheda del joypad, da una pagina ferma, nei due temi e alle due
/// finestre, senza collegamento. La schermata di volo no: lì il binario si stringe in 0,2 s
/// per scelta (DESIGN.md, «Binario stretto»).
#[test]
fn a_page_opens_already_settled() {
    use crate::pages::joypad::{self, ui::Tab};
    let mut found = Vec::new();
    for kind in [ThemeKind::Dark, ThemeKind::Light] {
        for size in crate::testkit::SIZES {
            let mut run = Run::new(kind, size);
            run.app.gcs = quiet_gcs();
            let all = pages(&run);
            // Ogni pagina già vista una volta: i dati che arrivano da un thread (la misura
            // della cache delle Impostazioni) non sono uno sfarfallio.
            for page in &all {
                run.open_settled(page, "prima apertura");
            }
            let mut check = |run: &mut Run, what: String, first: FullOutput| {
                let animated = repaint_now(&first);
                let settled = run.settle(&what);
                let (a, b) = (print(&first), print(&settled));
                if a != b {
                    found.push(format!(
                        "{what} (animato: {animated}): {}",
                        first_difference(&a, &b)
                    ));
                }
            };
            for page in all.iter().filter(|p| p.as_str() != FLIGHT_PAGE) {
                run.open_settled(super::START_PAGE, "partenza");
                run.app.current = page.clone();
                let first = run.frame(Vec::new());
                check(&mut run, format!("{kind:?} {size:?} {page}"), first);
                if page == joypad::ID {
                    for tab in Tab::ALL.iter().skip(1) {
                        run.click(tab.label());
                        let first = run.frame(Vec::new());
                        check(
                            &mut run,
                            format!("{kind:?} {size:?} {page}, {}", tab.label()),
                            first,
                        );
                    }
                }
            }
        }
    }
    assert!(found.is_empty(), "{}", found.join("\n"));
}

/// «Cancella» della pagina Messaggi toglie la storia dei testi della scheda: con il
/// simulatore, dopo i primi testi, il clic la svuota e la pagina dice che non ci sono
/// messaggi; il pulsante allora è spento.
#[test]
fn clear_empties_the_messages() {
    use crate::pages::messaggi::CLEAR;
    let mut run = simulating(ThemeKind::Dark, vec2(1360.0, 860.0), 1.0, "messaggi");
    let has_texts = |run: &Run| run.app.gcs.read(|s| !s.vehicle.texts.is_empty());
    assert!(
        run.net_until(std::time::Duration::from_secs(10), has_texts),
        "nessun testo dal simulatore"
    );
    run.settle("con i testi");
    run.click(CLEAR);
    run.net_until(std::time::Duration::from_secs(1), |run| !has_texts(run));
    let out = run.settle("dopo Cancella");
    assert!(run
        .app
        .gcs
        .read(|s| s.vehicle.texts.is_empty() && s.vehicle.gaps.is_empty()));
    // La storia è vuota: la nota conta zero testi (la frase «nessun messaggio» c'è anche
    // nel piè di pagina).
    let drawn = print(&out);
    assert!(
        drawn.iter().any(|s| s.starts_with("testo \"0 testi ·")),
        "storia non vuota"
    );
}
