use std::time::{Duration, Instant};

use eframe::egui::style::ScrollStyle;
use eframe::egui::{self, vec2, Event, Modifiers, PointerButton, Pos2, RawInput, Rect};
use gc_core::checks::{evaluate, Doubt, EscRegisterFact, PieceReport, PilotFacts};
use gc_core::link::{Command, Gcs, LinkState};
use gc_core::params::meta::MetaDb;
use gc_core::params::Download;
use gc_core::profile::{Profile, SensorOffsets};
use gc_core::sim::{baseline_params, bench_params, FakeVehicle};
use gc_core::transport::Endpoint;
use mavlink::dialects::ardupilotmega::MavParamType;

use super::*;
use crate::pages::Handoff;
use crate::testkit::{self, Drawn, SIZES};
use crate::theme::{tokens, ThemeKind};

// ---- Funzioni pure ----

#[test]
fn flat_yaw_matches_the_in_plane_metadata_values() {
    let expected = [0.0, 45.0, 90.0, 135.0, 180.0, 225.0, 270.0, 315.0];
    for (value, yaw) in expected.iter().enumerate() {
        assert_eq!(flat_yaw_deg(value as f32), Some(*yaw), "valore {value}");
    }
    assert_eq!(flat_yaw_deg(4.0), Some(180.0));
    for other in [8.0, 16.0, 100.0, -1.0, 2.5, f32::NAN, f32::INFINITY] {
        assert_eq!(flat_yaw_deg(other), None, "valore {other}");
    }
}

#[test]
fn the_metadata_names_the_eight_flat_values() {
    let meta = MetaDb::embedded();
    let names: Vec<_> = (0..8)
        .map(|v| meta_name(meta, ORIENTATION, v as f32).unwrap_or("?"))
        .collect();
    assert_eq!(
        names,
        ["None", "Yaw45", "Yaw90", "Yaw135", "Yaw180", "Yaw225", "Yaw270", "Yaw315"]
    );
}

/// La geometria dei sensori del profilo incorporato (la scheda vera).
fn geo() -> SensorOffsets {
    Profile::embedded()
        .sensor_offsets
        .expect("il profilo della scheda ha la geometria dei sensori")
}

/// I nove valori di `origin` come li propone la pagina.
fn nine(origin: [f32; 3]) -> Vec<(String, f32)> {
    offsets_values(origin, &geo()).expect("dentro i limiti")
}

#[test]
fn the_board_oracle_gives_nine_different_values() {
    // O a (0; 0; −6,03) cm: i tre offset fissi del profilo sommati e arrotondati al
    // mm (oracolo del brief, conti a mano):
    //   IMU 1: −0,54 → −5,4 mm → −5 · 1,08 → 10,8 → 11 · −6,03 − 0,04 = −6,07 → −60,7 → −61
    //   IMU 2: 3,89 → 38,9 → 39 · 1,82 → 18,2 → 18 · −6,07 → −61
    //   GNSS: 0,21 → 2,1 → 2 · −1,08 → −10,8 → −11 · −6,03 − 0,35 = −6,38 → −63,8 → −64
    let v = nine([0.0, 0.0, -6.03]);
    let names: Vec<_> = v.iter().map(|(n, _)| n.as_str()).collect();
    assert_eq!(names, OFFSET_NAMES);
    let values: Vec<f32> = v.iter().map(|(_, x)| *x).collect();
    assert_eq!(
        values,
        [-0.005, 0.011, -0.061, 0.039, 0.018, -0.061, 0.002, -0.011, -0.064]
    );
}

#[test]
fn a_position_of_o_moves_all_three_sensors_by_the_same_amount() {
    // O a (2,5; 0; −1) cm:
    //   IMU 1: 1,96 → 19,6 → 20 · 1,08 → 11 · −1,04 → −10,4 → −10
    //   IMU 2: 6,39 → 63,9 → 64 · 1,82 → 18 · −1,04 → −10
    //   GNSS: 2,71 → 27,1 → 27 · −1,08 → −11 · −1,35 → −13,5 → −14 (la metà si
    //   allontana da zero)
    let values: Vec<f32> = nine([2.5, 0.0, -1.0]).iter().map(|(_, x)| *x).collect();
    assert_eq!(
        values,
        [0.020, 0.011, -0.010, 0.064, 0.018, -0.010, 0.027, -0.011, -0.014]
    );
}

#[test]
fn offset_values_carry_no_float_noise_and_no_negative_zero() {
    // 3,3 cm in f32 non è 3,3: IMU 1 sta a 3,3 − 0,54 = 2,76 cm → 28 mm.
    let v = nine([3.3, -7.7, 0.1]);
    assert_eq!(v[0].1, 0.028);
    assert_eq!(v[1].1, -0.066);
    // IMU 1, Z: 0,04 − 0,04 = 0 e IMU 1, X: 0,54 − 0,54 = 0: zero, non −0.
    let zero = nine([0.54, 0.0, 0.04]);
    assert_eq!(zero[0].1.to_bits(), 0);
    assert_eq!(zero[2].1.to_bits(), 0);
}

#[test]
fn the_limits_hold_on_the_computed_positions_not_only_on_the_written_one() {
    let geo = geo();
    // Scritto dentro (±500) ma con l'offset del sensore fuori.
    assert_eq!(sensor_positions([500.0, 0.0, 0.0], &geo), Err(1));
    assert_eq!(sensor_positions([-500.0, 0.0, 0.0], &geo), Err(0));
    assert_eq!(sensor_positions([0.0, -500.0, 0.0], &geo), Err(2));
    assert_eq!(sensor_positions([0.0, 0.0, -500.0], &geo), Err(0));
    // Z in giù è positivo, ma il sensore sta 0,35 cm sopra O al massimo: 500 ci sta.
    assert!(sensor_positions([0.0, 0.0, 500.0], &geo).is_ok());
    // Al limite esatto ci sta: 496,1 + 3,89 = 499,99; 496,12 + 3,89 = 500,01.
    assert!(sensor_positions([496.1, 0.0, 0.0], &geo).is_ok());
    assert_eq!(sensor_positions([496.12, 0.0, 0.0], &geo), Err(1));
    assert_eq!(offsets_values([500.0, 0.0, 0.0], &geo), Err(1));
}

#[test]
fn offset_names_exist_in_the_metadata_with_the_limits_used_here() {
    let meta = MetaDb::embedded();
    for name in OFFSET_NAMES {
        let m = meta
            .get(name)
            .unwrap_or_else(|| panic!("{name} nei metadati"));
        assert_eq!(m.units.as_deref(), Some("m"), "{name}");
        assert_eq!(m.range, Some((-5.0, 5.0)), "{name}");
        assert!(!m.reboot_required, "{name}");
    }
    assert_eq!(MAX_CM, 500.0);
    for name in [FRAME_CLASS, FRAME_TYPE] {
        assert!(meta.get(name).is_some_and(|m| m.reboot_required), "{name}");
    }
    // AHRS_ORIENTATION non ha il flag dei metadati, ma la sua descrizione dice che
    // vale dal prossimo avvio: `MetaDb::needs_reboot` lo sa da un elenco a parte.
    let m = meta
        .get(ORIENTATION)
        .expect("AHRS_ORIENTATION nei metadati");
    assert!(m.description.contains("takes affect on next boot"));
    for name in [FRAME_CLASS, FRAME_TYPE, ORIENTATION] {
        assert!(meta.needs_reboot(name), "{name}");
    }
    for name in OFFSET_NAMES {
        assert!(!meta.needs_reboot(name), "{name}");
    }
}

#[test]
fn centimeters_are_read_with_comma_or_point_and_checked() {
    assert_eq!(parse_cm("2,5"), Ok(2.5));
    assert_eq!(parse_cm(" −1 "), Ok(-1.0));
    assert_eq!(parse_cm("0"), Ok(0.0));
    assert_eq!(parse_cm("500"), Ok(500.0));
    assert!(parse_cm("").is_err());
    assert!(parse_cm(&" ".repeat(3)).is_err());
    assert!(parse_cm("abc").is_err());
    assert!(parse_cm("NaN").is_err());
    assert!(parse_cm("inf").is_err());
    assert!(parse_cm("500,1").is_err());
    // Al più due decimali di cm (i centesimi: la risoluzione della somma).
    assert_eq!(parse_cm("12,5"), Ok(12.5));
    assert_eq!(parse_cm("2,50"), Ok(2.5));
    assert_eq!(parse_cm("−3.3"), Ok(-3.3));
    assert_eq!(parse_cm("12,55"), Ok(12.55));
    assert_eq!(parse_cm("−6,03"), Ok(-6.03));
    assert_eq!(parse_cm("0.01"), Ok(0.01));
    assert_eq!(
        parse_cm("12,555"),
        Err("al più due decimali (il centesimo di cm)")
    );
    assert!(parse_cm("0,001").is_err());
    assert!(parse_cm("−501").is_err());
    // Anche oltre 256 cm, dove f32 non tiene il decimale esatto.
    assert_eq!(parse_cm("499,3"), Ok(499.3));
    assert_eq!(parse_cm("−300,7"), Ok(-300.7));
    assert_eq!(parse_cm("256,1"), Ok(256.1));
    assert_eq!(parse_cm("499,35"), Ok(499.35));
    assert_eq!(parse_cm("−300,07"), Ok(-300.07));
    assert_eq!(
        parse_cm("499,355"),
        Err("al più due decimali (il centesimo di cm)")
    );
}

#[test]
fn degrees_show_a_dash_without_attitude() {
    assert_eq!(live::degrees_text(None), "—");
    assert_eq!(live::degrees_text(Some(20.0_f32.to_radians())), "20,0°");
    assert_eq!(live::degrees_text(Some((-3.0_f32).to_radians())), "−3,0°");
}

#[test]
fn the_observation_holds_only_for_the_orientation_it_was_given_for() {
    let mut page = Telaio::new();
    assert!(!page.observation(Some(4.0)));
    page.observed = Some(4.0);
    assert!(page.observation(Some(4.0)));
    assert!(!page.observation(Some(0.0)), "altro verso letto");
    assert!(!page.observation(None), "verso non letto");
}

#[test]
fn offsets_are_missing_only_when_all_nine_are_read_and_zero() {
    let params = |v: f32, with: usize| {
        let mut all = baseline_params();
        for (i, n) in OFFSET_NAMES.iter().enumerate() {
            if let Some(e) = all.iter_mut().find(|(name, _)| name == n) {
                e.1 = if i == with { v } else { 0.0 };
            }
        }
        all
    };
    let copy = |p: &[(String, f32)]| {
        p.iter()
            .cloned()
            .collect::<std::collections::HashMap<_, _>>()
    };
    assert!(offsets_missing(&copy(&params(0.0, 99))));
    assert!(!offsets_missing(&copy(&params(0.025, 4))));
    let mut partial = copy(&params(0.0, 99));
    partial.remove("GPS1_POS_Z");
    assert!(
        !offsets_missing(&partial),
        "un valore non letto: nessun consiglio"
    );
}

// ---- Il disegno delle tessere ----

#[test]
fn the_board_arrow_follows_the_yaw_clockwise_from_the_nose() {
    let near = |a: [f32; 2], b: [f32; 2]| (a[0] - b[0]).abs() < 1e-4 && (a[1] - b[1]).abs() < 1e-4;
    let len = orient::arrow_tip(0.0)[0];
    assert!(near(orient::arrow_tip(0.0), [len, 0.0]), "0°: avanti");
    assert!(near(orient::arrow_tip(90.0), [0.0, len]), "90°: a destra");
    assert!(
        near(orient::arrow_tip(180.0), [-len, 0.0]),
        "180°: verso la coda"
    );
    assert!(
        near(orient::arrow_tip(270.0), [0.0, -len]),
        "270°: a sinistra"
    );
}

#[test]
fn the_figure_is_the_drone_seen_from_above_nose_up() {
    let rect = Rect::from_min_size(Pos2::new(100.0, 50.0), vec2(120.0, 120.0));
    let cam = orient::camera(rect);
    let at = |x: f32, y: f32| crate::drone::project([x, y, 0.0], &cam);
    let (front, back) = (at(1.0, 0.0), at(-1.0, 0.0));
    let (right, left) = (at(0.0, 1.0), at(0.0, -1.0));
    assert!(
        front.y < rect.center().y && back.y > rect.center().y,
        "muso in alto"
    );
    assert!(
        right.x > rect.center().x && left.x < rect.center().x,
        "destra a destra"
    );
    assert!(
        (front.x - rect.center().x).abs() < 1.5,
        "muso dritto in alto"
    );
    // Eliche, segno del muso e frecce di ogni tessera stanno nel quadrato.
    let inside = rect.shrink(1.0);
    for p in [
        at(1.07, 1.07),
        at(-1.07, 1.07),
        at(1.07, -1.07),
        at(-1.07, -1.07),
    ] {
        assert!(inside.contains(p), "elica fuori: {p:?}");
    }
    assert!(inside.contains(at(1.25, 0.0)), "muso fuori");
    for v in 0..8 {
        let [x, y] = orient::arrow_tip(flat_yaw_deg(v as f32).unwrap_or(0.0));
        assert!(inside.contains(at(x, y)), "freccia fuori, valore {v}");
    }
}

// ---- La pagina intera, su una scheda finta ----

const SCREEN: egui::Vec2 = vec2(1360.0, 3000.0);

struct Bench {
    gcs: Gcs,
    profile: Profile,
    window: eframe::Frame,
    pilot: gc_core::pilot::runtime::PilotHandle,
    /// Il veicolo finto, finché la prova lo usa.
    _fake: Option<FakeVehicle>,
    /// L'assetto che la pagina vede al posto di quello vero (che cambia a ogni
    /// giro e non lascia fermare il disegno): `None` = quello vero.
    attitude: Option<Option<Attitude>>,
    /// I giudizi dei pezzi, come la Panoramica li dà alla pagina (`None` = non
    /// ancora scaricati).
    pieces: Option<Vec<PieceReport>>,
    /// Tutti i parametri della pagina in dubbio (la copia che la pagina legge).
    doubting: bool,
}

/// Una lettura dei parametri in cui nessun nome ha un valore noto: tutti in
/// dubbio, come dopo una scrittura chiusa senza risposta.
struct AllDoubtful;

impl ParamLookup for AllDoubtful {
    fn value(&self, _: &str) -> Option<f32> {
        None
    }
    fn kind(&self, _: &str) -> Option<MavParamType> {
        None
    }
    fn all_read(&self) -> bool {
        true
    }
    fn doubt(&self, _: &str) -> Option<Doubt> {
        Some(Doubt::Uncertain)
    }
}

/// Aspetta che `cond` sia vera, al più `secs` secondi: la sincronizzazione è la
/// condizione, non un tempo fisso.
fn wait_until(what: &str, secs: u64, mut cond: impl FnMut() -> bool) {
    let deadline = Instant::now() + Duration::from_secs(secs);
    while !cond() {
        assert!(
            Instant::now() < deadline,
            "{what}: non avvenuto in {secs} s"
        );
        std::thread::sleep(Duration::from_millis(5));
    }
}

impl Bench {
    /// Senza collegamento: tutto «non letto».
    fn offline() -> Bench {
        Bench::with(Gcs::start(Box::new(|| {})), None)
    }

    /// Collegata a un veicolo finto con `params`, con i parametri scaricati.
    fn connected(params: Vec<(String, f32)>) -> Bench {
        let listen = std::net::UdpSocket::bind("127.0.0.1:0")
            .and_then(|s| s.local_addr())
            .expect("porta libera");
        let fake = FakeVehicle::with_params(listen, params);
        let gcs = Gcs::start(Box::new(|| {}));
        gcs.send(Command::Connect(Endpoint::Udp { listen }));
        wait_until("scheda finta collegata", 60, || {
            gcs.read(|s| {
                s.link.state == LinkState::Connected && *s.params.state() == Download::Complete
            })
        });
        Bench::with(gcs, Some(fake))
    }

    fn with(gcs: Gcs, fake: Option<FakeVehicle>) -> Bench {
        Bench {
            gcs,
            profile: Profile::embedded(),
            window: eframe::Frame::_new_kittest(),
            pilot: crate::banner::tests::stepped_pilot().0,
            _fake: fake,
            attitude: None,
            pieces: None,
            doubting: false,
        }
    }

    /// I giudizi dei pezzi sulla scheda di adesso, con `checks::evaluate` come fa
    /// l'applicazione per la Panoramica.
    fn judged(mut self) -> Bench {
        let reports = self.gcs.read(|s| {
            evaluate(
                &self.profile,
                &s.params,
                &PilotFacts::default(),
                EscRegisterFact::Latest(None),
            )
        });
        self.pieces = Some(reports);
        self
    }

    /// La pagina legge ogni parametro in dubbio.
    fn doubtful(mut self) -> Bench {
        self.doubting = true;
        self
    }

    /// La stessa scheda con un assetto fisso (o nessuno).
    fn seeing(mut self, attitude: Option<Attitude>) -> Bench {
        self.attitude = Some(attitude);
        self
    }

    /// Un `PageCx` fresco sulla scheda di questa prova, con la chiave delle mappe,
    /// il registro degli ESC e lo stato del joypad di chi chiama.
    fn cx<'a>(
        &'a self,
        t: &'a Tokens,
        map_key: &'a mut crate::keystore::MapKey,
        esc: &'a mut crate::pages::EscStore,
        pilot_status: &'a gc_core::pilot::runtime::PilotStatus,
    ) -> PageCx<'a> {
        PageCx {
            board_video: None,
            gcs: &self.gcs,
            profile: &self.profile,
            tokens: t,
            meta: MetaDb::embedded(),
            pieces: self.pieces.as_deref(),
            sim: None,
            window: &self.window,
            goto: None,
            map_key,
            esc,
            rail_settled: true,
            pilot: &self.pilot,
            pilot_status,
            vehicle: None,
            fake_pad: None,
            handoff: None,
            now: std::time::Instant::now(),
            wall: std::time::SystemTime::now(),
        }
    }

    /// La pagina in un `Ui`, con un `PageCx` fresco; dà la consegna e il salto di pagina.
    fn page(
        &self,
        page: &mut Telaio,
        kind: ThemeKind,
        ui: &mut Ui,
    ) -> (Option<Handoff>, Option<String>) {
        self.page_with(page, kind, ui, &mut FromGcs)
    }

    /// `page` con i pannelli disegnati da `show` (`config_ui::Show`).
    fn page_with(
        &self,
        page: &mut Telaio,
        kind: ThemeKind,
        ui: &mut Ui,
        show: &mut dyn Show,
    ) -> (Option<Handoff>, Option<String>) {
        let t = tokens(kind);
        let mut map_key = crate::keystore::MapKey::user();
        let mut esc = crate::pages::EscStore::load(None);
        let status = self.pilot.status();
        let mut cx = self.cx(&t, &mut map_key, &mut esc, &status);
        let mut snap = self.gcs.read(Snap::read);
        if let Some(fixed) = self.attitude {
            snap.attitude = fixed;
        }
        if self.doubting {
            let names = [FRAME_CLASS, FRAME_TYPE, ORIENTATION]
                .into_iter()
                .chain(OFFSET_NAMES)
                .map(str::to_string);
            snap.params = ParamCopy::of(&AllDoubtful, names);
        }
        page.scrolled(ui, &mut cx, &snap, show);
        (cx.handoff, cx.goto)
    }

    /// La proposta di `wanted` come la fa un clic della pagina: prende i valori di
    /// prima della scheda e tiene la proposta per il pannello.
    fn propose(&self, page: &mut Telaio, wanted: Vec<(String, f32)>) {
        let t = tokens(ThemeKind::Dark);
        let mut map_key = crate::keystore::MapKey::user();
        let mut esc = crate::pages::EscStore::load(None);
        let status = self.pilot.status();
        let mut cx = self.cx(&t, &mut map_key, &mut esc, &status);
        page.propose(&mut cx, wanted);
    }
}

fn with_param(mut params: Vec<(String, f32)>, name: &str, value: f32) -> Vec<(String, f32)> {
    match params.iter_mut().find(|(n, _)| n == name) {
        Some(e) => e.1 = value,
        None => params.push((name.to_string(), value)),
    }
    params
}

struct Frame {
    texts: Vec<Drawn>,
    handoff: Option<Handoff>,
    goto: Option<String>,
}

/// Un giro della pagina al tempo `time` con gli eventi `events`.
fn frame(
    ctx: &egui::Context,
    bench: &Bench,
    page: &mut Telaio,
    time: f64,
    events: Vec<Event>,
) -> Frame {
    let mut out = (None, None);
    let input = RawInput {
        screen_rect: Some(Rect::from_min_size(Pos2::ZERO, SCREEN)),
        time: Some(time),
        events,
        ..Default::default()
    };
    let mut output = ctx.run_ui(input, |ui| {
        out = bench.page(page, ThemeKind::Dark, ui);
    });
    output.textures_delta.clear();
    Frame {
        texts: testkit::shapes(&output.shapes).texts,
        handoff: out.0,
        goto: out.1,
    }
}

fn button(pos: Pos2, pressed: bool) -> Event {
    Event::PointerButton {
        pos,
        button: PointerButton::Primary,
        pressed,
        modifiers: Modifiers::NONE,
    }
}

/// Il centro del testo `label` (uno solo) in un giro.
fn find(f: &Frame, label: &str) -> Option<Pos2> {
    let mut all = f.texts.iter().filter(|d| d.text == label);
    let first = all.next()?;
    all.next().is_none().then(|| first.rect.center())
}

/// Un clic su `label`: dà il giro del rilascio, dove la pagina risponde.
fn click(
    ctx: &egui::Context,
    bench: &Bench,
    page: &mut Telaio,
    time: &mut f64,
    label: &str,
) -> Frame {
    let mut next = || {
        *time += 0.5;
        *time
    };
    let seen = frame(ctx, bench, page, next(), Vec::new());
    let at = find(&seen, label).unwrap_or_else(|| panic!("«{label}» non c'è o non è unico"));
    frame(ctx, bench, page, next(), vec![Event::PointerMoved(at)]);
    frame(ctx, bench, page, next(), vec![button(at, true)]);
    frame(ctx, bench, page, next(), vec![button(at, false)])
}

fn has(f: &Frame, part: &str) -> bool {
    f.texts.iter().any(|d| d.text.contains(part))
}

#[test]
fn pick_tile_proposes_the_orientation() {
    let bench = Bench::connected(with_param(bench_params(), ORIENTATION, 0.0));
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let mut page = Telaio::new();
    let mut time = 0.0;
    let f = click(&ctx, &bench, &mut page, &mut time, "180°");
    assert_eq!(
        f.handoff,
        Some(Handoff::Edits {
            from: TITLE.to_string(),
            values: vec![(ORIENTATION.to_string(), 4.0)],
        })
    );
    assert_eq!(f.goto.as_deref(), Some("parametri"));
}

#[test]
fn the_tile_of_the_value_read_proposes_nothing() {
    let bench = Bench::connected(bench_params());
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let mut page = Telaio::new();
    let mut time = 0.0;
    let f = click(&ctx, &bench, &mut page, &mut time, "180°");
    assert_eq!(f.handoff, None);
    assert_eq!(f.goto, None);
}

#[test]
fn non_flat_orientation_is_named_not_drawn() {
    let bench = Bench::connected(with_param(bench_params(), ORIENTATION, 8.0));
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let mut page = Telaio::new();
    let mut time = 0.0;
    let seen = frame(&ctx, &bench, &mut page, 0.1, Vec::new());
    assert!(
        has(&seen, "8 · Roll180 (nome del firmware, senza traduzione): verso non disegnabile qui: si cambia nei Parametri"),
        "{:?}",
        seen.texts.iter().map(|d| d.text.as_str()).collect::<Vec<_>>()
    );
    // Nessuna tessera risponde: un clic su ciascuna non propone niente.
    for yaw in ["0°", "45°", "90°", "135°", "180°", "225°", "270°", "315°"] {
        let f = click(&ctx, &bench, &mut page, &mut time, yaw);
        assert_eq!((f.handoff, f.goto), (None, None), "tessera {yaw}");
    }
}

#[test]
fn without_a_read_orientation_the_tiles_are_off_and_say_why() {
    let bench = Bench::offline();
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let mut page = Telaio::new();
    let mut time = 0.0;
    let seen = frame(&ctx, &bench, &mut page, 0.1, Vec::new());
    assert!(has(
        &seen,
        "AHRS_ORIENTATION non letto: le tessere sono spente"
    ));
    let f = click(&ctx, &bench, &mut page, &mut time, "90°");
    assert_eq!((f.handoff, f.goto), (None, None));
}

#[test]
fn quad_x_is_proposed_only_when_the_board_has_another_frame() {
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let other = Bench::connected(with_param(bench_params(), FRAME_CLASS, 3.0));
    let mut page = Telaio::new();
    let mut time = 0.0;
    let f = click(&ctx, &other, &mut page, &mut time, PROPOSE_QUAD_X);
    assert_eq!(
        f.handoff,
        Some(Handoff::Edits {
            from: TITLE.to_string(),
            values: vec![(FRAME_CLASS.to_string(), 1.0)],
        }),
        "FRAME_TYPE vale già 1: si propone solo la classe"
    );
    let both = Bench::connected(with_param(
        with_param(bench_params(), FRAME_CLASS, 3.0),
        FRAME_TYPE,
        0.0,
    ));
    let mut page = Telaio::new();
    let f = click(&ctx, &both, &mut page, &mut time, PROPOSE_QUAD_X);
    assert_eq!(
        f.handoff,
        Some(Handoff::Edits {
            from: TITLE.to_string(),
            values: vec![
                (FRAME_CLASS.to_string(), 1.0),
                (FRAME_TYPE.to_string(), 1.0)
            ],
        })
    );
    let quad = Bench::connected(bench_params());
    let mut page = Telaio::new();
    let f = click(&ctx, &quad, &mut page, &mut time, PROPOSE_QUAD_X);
    assert_eq!((f.handoff, f.goto), (None, None), "già Quad X");
}

#[test]
fn offsets_are_proposed_in_meters_from_the_three_fields() {
    let bench = Bench::connected(bench_params());
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let mut page = Telaio::new();
    let mut time = 0.0;
    let seen = frame(&ctx, &bench, &mut page, 0.1, Vec::new());
    assert!(has(&seen, "Offset non inseriti"), "tutti 0: il consiglio");
    // Con i campi vuoti il pulsante è spento.
    let f = click(&ctx, &bench, &mut page, &mut time, PROPOSE_OFFSETS);
    assert_eq!((f.handoff, f.goto), (None, None));
    page.offsets = ["2,5".into(), "0".into(), "−1".into()];
    let f = click(&ctx, &bench, &mut page, &mut time, PROPOSE_OFFSETS);
    assert_eq!(
        f.handoff,
        Some(Handoff::Edits {
            from: TITLE.to_string(),
            values: nine([2.5, 0.0, -1.0]),
        }),
        "tutti e nove i valori, diversi fra i tre sensori"
    );
    // Un campo non valido blocca tutto e lo dice.
    page.offsets[1] = "uno".into();
    let f = click(&ctx, &bench, &mut page, &mut time, PROPOSE_OFFSETS);
    assert_eq!((f.handoff.clone(), f.goto.clone()), (None, None));
    assert!(has(&f, "non è un numero"));
}

#[test]
fn the_three_computed_positions_show_before_the_button_and_dash_when_unknown() {
    let bench = Bench::connected(bench_params());
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let mut page = Telaio::new();
    // Campi vuoti: niente da calcolare, «—» ovunque.
    let seen = frame(&ctx, &bench, &mut page, 0.1, Vec::new());
    for line in [
        "Prima IMU (INS_POS1): avanti — · destra — · giù —",
        "Seconda IMU (INS_POS2): avanti — · destra — · giù —",
        "Antenna GNSS di bordo (GPS1_POS): avanti — · destra — · giù —",
    ] {
        assert!(has(&seen, line), "{line}");
    }
    // L'oracolo del brief, scritto nel campo: O a (0; 0; −6,03) cm.
    page.offsets = ["0".into(), "0".into(), "−6,03".into()];
    let seen = frame(&ctx, &bench, &mut page, 0.2, Vec::new());
    for line in [
        "Prima IMU (INS_POS1): avanti −0,005 · destra 0,011 · giù −0,061",
        "Seconda IMU (INS_POS2): avanti 0,039 · destra 0,018 · giù −0,061",
        "Antenna GNSS di bordo (GPS1_POS): avanti 0,002 · destra −0,011 · giù −0,064",
    ] {
        assert!(has(&seen, line), "{line}");
    }
    // E «Proponi gli offset» manda quei nove valori.
    let mut time = 0.0;
    let f = click(&ctx, &bench, &mut page, &mut time, PROPOSE_OFFSETS);
    assert_eq!(
        f.handoff,
        Some(Handoff::Edits {
            from: TITLE.to_string(),
            values: nine([0.0, 0.0, -6.03]),
        })
    );
    // Il centesimo di cm è l'ultimo decimale: il terzo si rifiuta e si dice.
    page.offsets[2] = "−6,035".into();
    let seen = frame(&ctx, &bench, &mut page, time + 1.0, Vec::new());
    assert!(has(&seen, "al più due decimali"));
    // Un campo non valido: di nuovo «—», mai i valori di prima.
    page.offsets[1] = "uno".into();
    let seen = frame(&ctx, &bench, &mut page, time + 2.0, Vec::new());
    assert!(has(
        &seen,
        "Prima IMU (INS_POS1): avanti — · destra — · giù —"
    ));
}

#[test]
fn a_computed_position_out_of_the_limits_blocks_the_proposal_and_says_which() {
    let bench = Bench::connected(bench_params());
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let mut page = Telaio::new();
    let mut time = 0.0;
    // 500 cm è un valore scritto ammesso, ma la seconda IMU sta 3,89 cm più avanti.
    page.offsets = ["500".into(), "0".into(), "0".into()];
    let f = click(&ctx, &bench, &mut page, &mut time, PROPOSE_OFFSETS);
    assert_eq!((f.handoff.clone(), f.goto.clone()), (None, None));
    assert!(has(&f, "la seconda IMU esce dai limiti"));
    // E il pulsante spento dice a parole perché.
    assert!(has(&f, "Una posizione calcolata esce dai limiti"));
    assert!(has(
        &f,
        "Seconda IMU (INS_POS2): avanti — · destra — · giù —"
    ));
}

#[test]
fn without_the_sensor_geometry_in_the_profile_nothing_is_proposed_and_it_says_so() {
    let mut bench = Bench::connected(bench_params());
    bench.profile.sensor_offsets = None;
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let mut page = Telaio::new();
    let mut time = 0.0;
    page.offsets = ["2,5".into(), "0".into(), "−1".into()];
    let f = click(&ctx, &bench, &mut page, &mut time, PROPOSE_OFFSETS);
    assert_eq!((f.handoff.clone(), f.goto.clone()), (None, None));
    assert!(has(&f, "Il profilo della scheda non ha i suoi offset"));
    for line in [
        "Prima IMU (INS_POS1): avanti — · destra — · giù —",
        "Seconda IMU (INS_POS2): avanti — · destra — · giù —",
        "Antenna GNSS di bordo (GPS1_POS): avanti — · destra — · giù —",
    ] {
        assert!(has(&f, line), "{line}");
    }
}

#[test]
fn offsets_already_on_the_board_have_no_advice_and_nothing_to_propose() {
    let mut params = bench_params();
    for (name, value) in nine([2.5, 2.5, 2.5]) {
        params = with_param(params, &name, value);
    }
    let bench = Bench::connected(params);
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let mut page = Telaio::new();
    let mut time = 0.0;
    let seen = frame(&ctx, &bench, &mut page, 0.1, Vec::new());
    assert!(!has(&seen, "Offset non inseriti"));
    page.offsets = ["2,5".into(), "2,5".into(), "2,5".into()];
    let f = click(&ctx, &bench, &mut page, &mut time, PROPOSE_OFFSETS);
    assert_eq!(
        (f.handoff, f.goto),
        (None, None),
        "la scheda ha già i nove valori"
    );
}

#[test]
fn the_live_panel_has_no_drone_without_attitude() {
    let bench = Bench::offline();
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let mut page = Telaio::new();
    let seen = frame(&ctx, &bench, &mut page, 0.1, Vec::new());
    assert!(has(&seen, "Nessun assetto dalla scheda"));
    assert!(has(&seen, live::OBSERVED));
    assert!(has(&seen, "osservazione dell'operatore"));
    assert!(has(&seen, "Alza il muso del drone di circa 20°"));
}

#[test]
fn the_frame_values_have_italian_names_from_one_source() {
    let bench = Bench::connected(bench_params());
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let mut page = Telaio::new();
    let seen = frame(&ctx, &bench, &mut page, 0.1, Vec::new());
    for part in [
        "Classe del telaio: qui Quadricottero",
        "Tipo del telaio: qui X",
        "1 · Quadricottero",
        "1 · X",
    ] {
        assert!(has(&seen, part), "«{part}» manca");
    }
    assert!(!has(&seen, "1 · Quad "), "il nome inglese dei metadati");
    assert_eq!(quad_x_word(FRAME_CLASS), "Quadricottero");
    assert_eq!(quad_x_word(FRAME_TYPE), "X");
}

#[test]
fn a_read_in_doubt_turns_the_tiles_off_and_says_so() {
    let bench = Bench::offline().doubtful();
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let mut page = Telaio::new();
    let mut time = 0.0;
    let seen = frame(&ctx, &bench, &mut page, 0.1, Vec::new());
    assert!(has(
        &seen,
        "AHRS_ORIENTATION in dubbio: le tessere sono spente"
    ));
    let f = click(&ctx, &bench, &mut page, &mut time, "90°");
    assert_eq!((f.handoff, f.goto), (None, None));
}

#[test]
fn the_live_check_waits_for_the_reboot_of_a_written_orientation() {
    let bench = Bench::connected(bench_params()).seeing(Some(tilted()));
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let mut time = 0.0;
    // Il verso letto è già in uso: la casella si usa.
    let mut page = Telaio::new();
    let f = click(&ctx, &bench, &mut page, &mut time, live::OBSERVED);
    assert_eq!(page.observed, Some(4.0));
    assert!(!has(&f, live::PENDING_NOTE));
    // Scritto un altro verso, vale dopo il riavvio: casella spenta, con il motivo.
    write_until_due(&bench, ORIENTATION, 2.0);
    wait_until("verso riletto", 30, || {
        bench.gcs.read(|s| s.params.value(ORIENTATION)) == Some(2.0)
    });
    let mut page = Telaio::new();
    let f = click(&ctx, &bench, &mut page, &mut time, live::OBSERVED);
    assert!(has(&f, live::PENDING_NOTE), "il motivo");
    assert_eq!(page.observed, None, "la casella spenta non si spunta");
}

/// Il posto del testo `label` al secondo giro: il primo assesta la pagina.
fn settled(bench: &Bench, page: &mut Telaio, label: &str) -> Pos2 {
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    frame(&ctx, bench, page, 0.1, Vec::new());
    let f = frame(&ctx, bench, page, 0.2, Vec::new());
    find(&f, label).unwrap_or_else(|| panic!("«{label}» non c'è o non è unico"))
}

#[test]
fn the_tiles_do_not_move_when_the_warning_line_comes_and_goes() {
    let flat = Bench::connected(bench_params());
    let other = Bench::connected(with_param(bench_params(), ORIENTATION, 8.0));
    let ahead = settled(&flat, &mut Telaio::new(), "90°");
    let with_warning = settled(&other, &mut Telaio::new(), "90°");
    assert_eq!(
        ahead, with_warning,
        "la riga «Non disegnabile» sposta le tessere"
    );
}

#[test]
fn the_offsets_button_does_not_move_with_the_chips_and_the_errors() {
    let zero = Bench::connected(bench_params());
    let mut page = Telaio::new();
    let plain = settled(&zero, &mut page, PROPOSE_OFFSETS);
    // Con «Offset non inseriti» (tutti 0) e un campo non valido scritto.
    let mut wrong = Telaio::new();
    wrong.offsets = ["xyz".into(), "12,555".into(), "1".into()];
    assert_eq!(settled(&zero, &mut wrong, PROPOSE_OFFSETS), plain, "errori");
    // Senza il consiglio (offset già scritti).
    let mut written = bench_params();
    for name in OFFSET_NAMES {
        written = with_param(written, name, 0.025);
    }
    let advice_off = Bench::connected(written);
    assert_eq!(
        settled(&advice_off, &mut Telaio::new(), PROPOSE_OFFSETS),
        plain,
        "consiglio"
    );
}

/// Un clic cominciato subito dopo che i controlli sono comparsi sotto il puntatore non
/// vale (guardia dei clic di `app::spot_guard`); dopo `CLICK_GUARD` sì.
fn early_click_is_refused_then_taken(
    bench: &Bench,
    make_page: impl Fn() -> Telaio,
    label: &str,
    expected: Handoff,
) {
    // Dove sta il testo.
    let at = settled(bench, &mut make_page(), label);
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let mut page = make_page();
    // La pagina compare con il puntatore già sopra: un clic subito dopo non vale.
    frame(&ctx, bench, &mut page, 0.0, vec![Event::PointerMoved(at)]);
    frame(&ctx, bench, &mut page, 0.1, vec![Event::PointerMoved(at)]);
    frame(&ctx, bench, &mut page, 0.15, vec![button(at, true)]);
    let early = frame(&ctx, bench, &mut page, 0.2, vec![button(at, false)]);
    assert_eq!(
        (early.handoff, early.goto),
        (None, None),
        "{label}: clic preso"
    );
    // Più tardi lo stesso clic vale.
    frame(&ctx, bench, &mut page, 1.5, vec![button(at, true)]);
    let late = frame(&ctx, bench, &mut page, 1.55, vec![button(at, false)]);
    assert_eq!(
        late.handoff,
        Some(expected),
        "{label}: clic tardivo scartato"
    );
}

#[test]
fn tiles_and_the_offsets_button_take_no_click_started_right_after_they_appear() {
    let bench = Bench::connected(with_param(bench_params(), ORIENTATION, 0.0));
    early_click_is_refused_then_taken(
        &bench,
        Telaio::new,
        "180°",
        Handoff::Edits {
            from: TITLE.to_string(),
            values: vec![(ORIENTATION.to_string(), 4.0)],
        },
    );
    let make = || {
        let mut page = Telaio::new();
        page.offsets = ["2,5".into(), "0".into(), "−1".into()];
        page
    };
    early_click_is_refused_then_taken(
        &bench,
        make,
        PROPOSE_OFFSETS,
        Handoff::Edits {
            from: TITLE.to_string(),
            values: nine([2.5, 0.0, -1.0]),
        },
    );
}

// ---- Fotografie ----

/// Una pagina in ogni stato dei parametri provato, alle finestre e alle scale date.
fn sweep(kinds: &[ThemeKind], scales: &[f32], benches: &[(&str, Bench)]) {
    for (state, bench) in benches {
        for &kind in kinds {
            for &ppp in scales {
                let ctx = testkit::context(kind, ppp);
                for size in SIZES {
                    // Valida (le tre posizioni scritte) e fuori dai limiti sul
                    // sensore (la riga d'errore più lunga).
                    for fields in [["12,5", "−3", "4"], ["500", "0", "0"]] {
                        let mut page = Telaio::new();
                        page.offsets = fields.map(String::from);
                        let shot = testkit::draw(&ctx, size, ScrollStyle::solid(), |ui| {
                            bench.page(&mut page, kind, ui);
                        });
                        testkit::check(&shot, &testkit::case(size, kind, ppp, state));
                    }
                }
            }
        }
    }
}

/// Un assetto di prova: muso in su di 20°, un po' di rollio, rotta qualunque.
fn tilted() -> Attitude {
    Attitude {
        roll: 0.1,
        pitch: 20.0_f32.to_radians(),
        yaw: 1.0,
    }
}

/// La scheda del banco con i giudizi dei pezzi e l'assetto inclinato.
fn bench_state() -> (&'static str, Bench) {
    (
        "banco",
        Bench::connected(bench_params())
            .judged()
            .seeing(Some(tilted())),
    )
}

/// Nella suite normale: parametri non letti e banco, a scala 1,0 e 2,0, con una sola
/// scheda collegata. Le quattro scale e gli altri stati sono nella spazzata completa.
#[test]
fn telaio_fits() {
    sweep(
        &[ThemeKind::Dark, ThemeKind::Light],
        &[1.0, 2.0],
        &[("non letti", Bench::offline().seeing(None)), bench_state()],
    );
}

#[test]
#[ignore = "spazzata completa: la lancia il coordinatore all'unione"]
fn telaio_fits_in_every_state_and_scale() {
    sweep(
        &[ThemeKind::Dark, ThemeKind::Light],
        &testkit::SCALES,
        &[
            ("non letti", Bench::offline().seeing(None)),
            ("in dubbio", Bench::offline().seeing(None).doubtful()),
            (
                "baseline",
                Bench::connected(baseline_params()).judged().seeing(None),
            ),
            bench_state(),
        ],
    );
}

/// Scrive `name` finché la scheda lo conferma e lo mette in `reboot_due` (si
/// rimanda ogni 300 ms: finché l'identità non è confermata la scrittura è rifiutata).
fn write_until_due(bench: &Bench, name: &str, value: f32) {
    let mut sent: Option<Instant> = None;
    wait_until(&format!("{name} in attesa del riavvio"), 60, || {
        if bench.gcs.read(|s| s.reboot_due.contains(name)) {
            return true;
        }
        if sent.is_none_or(|at| at.elapsed() > Duration::from_millis(300)) {
            bench.gcs.send(Command::SetParam {
                name: name.to_string(),
                value,
            });
            sent = Some(Instant::now());
        }
        false
    });
}

/// Il caso peggiore: un altro telaio, un verso non disegnabile e scritto ma non ancora
/// in uso, un riavvio da fare, la scheda armata, gli offset già scritti, i giudizi dei
/// pezzi come la Panoramica e una proposta con dodici modifiche già fatta (con i
/// valori di prima presi dalla scheda).
fn worst_case() -> (Bench, Vec<(String, f32)>) {
    let mut params = with_param(bench_params(), FRAME_CLASS, 3.0);
    params = with_param(params, FRAME_TYPE, 0.0);
    params = with_param(params, ORIENTATION, 9.0);
    // Senza il failsafe radio, che a terra disarmerebbe la scheda al primo giro.
    params = with_param(params, "FS_THR_ENABLE", 0.0);
    for name in OFFSET_NAMES {
        params = with_param(params, name, 1.234);
    }
    let bench = Bench::connected(params).seeing(Some(tilted()));
    wait_until("identità della scheda confermata", 60, || {
        bench.gcs.read(|s| s.link.identity_confirmed)
    });
    write_until_due(&bench, FRAME_TYPE, 1.0);
    write_until_due(&bench, ORIENTATION, 8.0);
    if let Some(fake) = &bench._fake {
        fake.set_armed(true);
    }
    wait_until("scheda armata", 60, || bench.gcs.read(|s| s.vehicle.armed));
    let mut wanted = vec![
        (FRAME_CLASS.to_string(), 1.0),
        (ORIENTATION.to_string(), 4.0),
    ];
    wanted.extend(nine([2.5, -3.0, 4.0]));
    wanted.push((FRAME_TYPE.to_string(), 2.0));
    (bench.judged(), wanted)
}

#[test]
#[ignore = "spazzata completa: la lancia il coordinatore all'unione"]
fn telaio_fits_in_the_worst_case_everywhere() {
    let (bench, wanted) = worst_case();
    assert!(wanted.len() > crate::config_ui::SAVE_ABOVE);
    let report = bench
        .pieces
        .as_ref()
        .and_then(|all| all.iter().find(|r| r.id == ID))
        .expect("il giudizio del pezzo telaio");
    for kind in [ThemeKind::Dark, ThemeKind::Light] {
        // Le pastiglie scrivono la parola in maiuscolo.
        let word = crate::widgets::status_look(&tokens(kind), report.status)
            .word
            .to_uppercase();
        for ppp in testkit::SCALES {
            let ctx = testkit::context(kind, ppp);
            for size in SIZES {
                let mut page = Telaio::new();
                // Il campo peggiore, un errore del decimale e uno non numerico.
                page.offsets = ["−500,00".into(), "12,555".into(), "xyz".into()];
                bench.propose(&mut page, wanted.clone());
                assert!(!page.wanted.is_empty(), "la proposta non è partita");
                let shot = testkit::draw(&ctx, size, ScrollStyle::solid(), |ui| {
                    bench.page_with(&mut page, kind, ui, &mut crate::config_ui::Frozen);
                });
                let case = testkit::case(size, kind, ppp, "caso peggiore");
                testkit::check(&shot, &case);
                let report_detail = report.detail.as_str();
                for part in [
                    "Serve il riavvio",
                    "Più di 5 modifiche",
                    "verso non disegnabile",
                    // Il riquadro dei valori di prima, pieno.
                    "Valori di prima",
                    // L'armato, detto dalla riga delle condizioni.
                    "Armato",
                    // La pastiglia del pezzo: parola e dettaglio come la Panoramica.
                    word.as_str(),
                    report_detail,
                    live::PENDING_NOTE,
                    "al più due decimali",
                    "ultimo heartbeat 7,3 s fa",
                ] {
                    assert!(
                        shot.texts.iter().any(|d| d.text.contains(part)),
                        "{case}: «{part}» manca"
                    );
                }
            }
        }
    }
}
