use std::collections::HashMap;
use std::time::{Duration, Instant};

use eframe::egui::style::ScrollStyle;
use eframe::egui::{self, vec2, Event, Modifiers, PointerButton, Pos2, RawInput, Rect};
use gc_core::calc::notch::NotchError;
use gc_core::checks::{Doubt, ParamLookup};
use gc_core::link::{Command, Gcs, LinkState};
use gc_core::params::Download;
use gc_core::profile::Profile;
use gc_core::sim::{baseline_params, bench_params, FakeVehicle};
use gc_core::transport::Endpoint;
use mavlink::dialects::ardupilotmega::MavParamType;

use super::*;
use crate::pages::Handoff;
use crate::testkit::{self, Drawn, SIZES};
use crate::theme::{tokens, ThemeKind};

// ---- Funzioni pure ----

/// Una scheda a mano per le prove pure: valori, dubbi e se lo scaricamento è finito.
#[derive(Default)]
struct Board {
    values: HashMap<&'static str, f32>,
    doubts: HashMap<&'static str, Doubt>,
    complete: bool,
}

impl Board {
    fn with(mut self, name: &'static str, v: f32) -> Board {
        self.values.insert(name, v);
        self
    }

    fn complete(mut self) -> Board {
        self.complete = true;
        self
    }

    /// Notch acceso con tutti i suoi parametri e il log, hover 0,35.
    fn ready() -> Board {
        let mut b = Board::default().complete();
        for (n, v) in [
            (ENABLE, 1.0),
            (MODE, 1.0),
            (FREQ, 80.0),
            (BANDWIDTH, 40.0),
            (REFERENCE, 0.0),
            (FLOOR_RATIO, 1.0),
            (ATTENUATION, 40.0),
            (HARMONICS, 3.0),
            (OPTIONS, 0.0),
            (LOG_MASK, 1.0),
            (LOG_OPTIONS, 0.0),
            (THRUST, 0.35),
            (LEARN, 2.0),
        ] {
            b = b.with(n, v);
        }
        b
    }
}

impl ParamLookup for Board {
    fn value(&self, name: &str) -> Option<f32> {
        if self.doubts.contains_key(name) {
            return None;
        }
        self.values.get(name).copied()
    }

    fn kind(&self, name: &str) -> Option<MavParamType> {
        self.value(name)
            .map(|_| MavParamType::MAV_PARAM_TYPE_REAL32)
    }

    fn all_read(&self) -> bool {
        self.complete
    }

    fn doubt(&self, name: &str) -> Option<Doubt> {
        self.doubts.get(name).copied()
    }
}

#[test]
fn the_thrust_reaches_the_calculation_only_when_read_and_confirmed() {
    let ready = Board::ready();
    assert_eq!(thrust_for_notch(&ready, Some(0.35)), Ok(0.35));
    assert_eq!(
        thrust_for_notch(&ready, None),
        Err(ThrustBlock::NotConfirmed),
        "senza hover confermato"
    );
    assert_eq!(
        thrust_for_notch(&ready, Some(0.4)),
        Err(ThrustBlock::NotConfirmed),
        "confermato per un altro valore"
    );
    let unread = Board::default();
    assert_eq!(
        thrust_for_notch(&unread, Some(0.35)),
        Err(ThrustBlock::Unknown(Hold::NotRead))
    );
    let absent = Board::default().complete();
    assert_eq!(
        thrust_for_notch(&absent, Some(0.35)),
        Err(ThrustBlock::Unknown(Hold::Absent))
    );
    let mut doubt = Board::ready();
    doubt.doubts.insert(THRUST, Doubt::Writing);
    assert_eq!(
        thrust_for_notch(&doubt, Some(0.35)),
        Err(ThrustBlock::Unknown(Hold::InDoubt(Doubt::Writing)))
    );
    let not_finite = Board::ready().with(THRUST, f32::NAN);
    assert_eq!(
        thrust_for_notch(&not_finite, Some(f32::NAN)),
        Err(ThrustBlock::Unknown(Hold::BoardNotFinite))
    );
}

#[test]
fn the_group_is_found_off_present_missing_or_unknown() {
    assert_eq!(group_state(&Board::ready()), Group::On);
    assert_eq!(
        group_state(&Board::default().complete().with(ENABLE, 0.0)),
        Group::Off
    );
    let mut missing = Board::ready();
    missing.values.remove(MODE);
    missing.values.remove(OPTIONS);
    assert_eq!(group_state(&missing), Group::Missing(vec![MODE, OPTIONS]));
    // Scaricamento non finito: un nome che manca è «non letto», non «assente».
    missing.complete = false;
    assert_eq!(group_state(&missing), Group::Unknown(MODE, Hold::NotRead));
    assert_eq!(
        group_state(&Board::default()),
        Group::Unknown(ENABLE, Hold::NotRead)
    );
}

#[test]
fn the_steps_follow_the_facts() {
    let ready = Board::ready();
    assert_eq!(steps_state(&ready, None, false), (1, [true, false, false]));
    assert_eq!(
        steps_state(&ready, Some(0.35), false),
        (2, [true, true, false])
    );
    assert_eq!(
        steps_state(&ready, Some(0.35), true),
        (2, [true, true, true])
    );
    // Notch spento: il primo passo resta da fare, e il secondo si conferma lo stesso.
    let off = Board::ready().with(ENABLE, 0.0);
    assert_eq!(
        steps_state(&off, Some(0.35), false),
        (0, [false, true, false])
    );
    // Senza log: il primo passo non è fatto.
    let no_log = Board::ready().with(LOG_MASK, 0.0);
    assert!(!steps_state(&no_log, None, false).1[0]);
    // Confermato per un valore che la scheda non ha più: non vale.
    assert!(!steps_state(&ready, Some(0.4), false).1[1]);
}

#[test]
fn frequencies_are_read_with_comma_or_point() {
    assert_eq!(parse_hz("80"), Field::Value(80.0));
    assert_eq!(parse_hz(" 62,5 "), Field::Value(62.5));
    assert_eq!(parse_hz("62.5"), Field::Value(62.5));
    assert_eq!(parse_hz(""), Field::Empty);
    assert_eq!(parse_hz(&" ".repeat(3)), Field::Empty);
    assert!(matches!(parse_hz("abc"), Field::Bad(_)));
    assert!(matches!(parse_hz("NaN"), Field::Bad(_)));
    assert!(matches!(parse_hz("inf"), Field::Bad(_)));
}

#[test]
fn the_bits_are_named_from_the_metadata() {
    let meta = MetaDb::embedded();
    assert_eq!(bits_text(meta, OPTIONS, 8.0), "bit 3 · EnableOnAllIMUs");
    assert_eq!(bits_text(meta, OPTIONS, 0.0), "nessun bit acceso");
    assert_eq!(
        bits_text(meta, HARMONICS, 3.0),
        "bit 0 · 1st harmonic, bit 1 · 2nd harmonic"
    );
    assert_eq!(
        bits_text(meta, LOG_OPTIONS, 1.0),
        "bit 0 · Sensor-Rate Logging (sample at full sensor rate seen by AP)"
    );
    assert_eq!(
        bits_text(meta, OPTIONS, 2.5),
        "valore non scomponibile in bit"
    );
    // Senza maschera: il valore con la sua unità.
    assert_eq!(bits_text(meta, ATTENUATION, 40.0), "40 dB");
}

#[test]
fn the_conditions_name_what_is_missing() {
    let ready = Board::ready();
    let rows = |hover, min, confirmed| {
        let thrust = thrust_for_notch(&ready, confirmed);
        set_conditions(&ready, &group_state(&ready), thrust, hover, min)
    };
    assert_eq!(
        blocked_by(&rows(Field::Value(80.0), Field::Empty, Some(0.35))),
        None
    );
    assert_eq!(
        blocked_by(&rows(Field::Value(80.0), Field::Empty, None)).as_deref(),
        Some("Manca: Hover fatto con questo peso")
    );
    assert_eq!(
        blocked_by(&rows(Field::Empty, Field::Empty, Some(0.35))).as_deref(),
        Some("Manca: Frequenza in hover scritta")
    );
    assert_eq!(
        blocked_by(&rows(Field::Value(80.0), Field::Bad("x"), Some(0.35))).as_deref(),
        Some("Manca: Frequenza minima, se la scrivi, valida")
    );
    // Il rapporto del centro diverso da 1 è un consiglio, non un blocco.
    let ratio = Board::ready().with(FLOOR_RATIO, 1.2);
    let thrust = thrust_for_notch(&ratio, Some(0.35));
    let r = set_conditions(
        &ratio,
        &group_state(&ratio),
        thrust,
        Field::Value(80.0),
        Field::Empty,
    );
    assert_eq!(blocked_by(&r), None);
    assert!(calib_ui::advice_unmet(&r));
}

// ---- La pagina intera, su una scheda finta ----

const SCREEN: egui::Vec2 = vec2(1360.0, 3000.0);

struct Bench {
    gcs: Gcs,
    profile: Profile,
    window: eframe::Frame,
    pilot: gc_core::pilot::runtime::PilotHandle,
    fake: Option<FakeVehicle>,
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
        let bench = Bench::with(gcs, Some(fake));
        bench.wait("scheda finta non collegata", |s| {
            s.link.state == LinkState::Connected && *s.params.state() == Download::Complete
        });
        bench
    }

    fn with(gcs: Gcs, fake: Option<FakeVehicle>) -> Bench {
        Bench {
            gcs,
            profile: Profile::embedded(),
            window: eframe::Frame::_new_kittest(),
            pilot: crate::banner::tests::stepped_pilot().0,
            fake,
        }
    }

    /// Aspetta (al più 60 s) che lo stato condiviso soddisfi `ready`. È un'attesa
    /// su un fatto, non su un tempo: il finto gira nel suo thread e parla con la
    /// GCS su un socket UDP vero, quindi non c'è un orologio virtuale da far
    /// avanzare (come `wait_link` in `app::frames` e le attese di `banner`); la
    /// scadenza larga evita solo che una prova appesa resti appesa.
    fn wait(&self, what: &str, ready: impl Fn(&Shared) -> bool) {
        let deadline = Instant::now() + Duration::from_secs(60);
        while !self.gcs.read(&ready) {
            assert!(Instant::now() < deadline, "{what}");
            std::thread::sleep(Duration::from_millis(5));
        }
    }

    /// Scrive `name` = `value` e aspetta che la scheda lo confermi.
    fn set(&self, name: &str, value: f32) {
        self.set_until(name, value, |s| s.params.value(name) == Some(value));
    }

    /// Scrive `name` = `value`, e lo riscrive, finché `done` non è vero: la
    /// scrittura si rimanda finché l'identità della scheda è confermata (il finto
    /// la dà dopo il suo primo heartbeat, in un suo thread: stessa attesa su un
    /// fatto di `wait`, la pausa è solo il ritmo del nuovo tentativo).
    fn set_until(&self, name: &str, value: f32, done: impl Fn(&Shared) -> bool) {
        let deadline = Instant::now() + Duration::from_secs(60);
        while !self.gcs.read(&done) {
            assert!(Instant::now() < deadline, "{name} non confermato");
            self.gcs.send(Command::SetParam {
                name: name.to_string(),
                value,
            });
            std::thread::sleep(Duration::from_millis(300));
        }
    }

    /// La pagina in un `Ui`, con un `PageCx` fresco; dà la consegna e il salto di pagina.
    fn page(
        &self,
        page: &mut Notch,
        kind: ThemeKind,
        ui: &mut Ui,
    ) -> (Option<Handoff>, Option<String>) {
        self.page_with(page, kind, ui, &mut FromGcs)
    }

    /// `page` con i pannelli disegnati da `show` (`config_ui::Show`).
    fn page_with(
        &self,
        page: &mut Notch,
        kind: ThemeKind,
        ui: &mut Ui,
        show: &mut dyn Show,
    ) -> (Option<Handoff>, Option<String>) {
        let t = tokens(kind);
        let mut map_key = crate::keystore::MapKey::user();
        let status = self.pilot.status();
        let mut esc = crate::pages::EscStore::load(None);
        let mut cx = PageCx {
            board_video: None,
            gcs: &self.gcs,
            profile: &self.profile,
            tokens: &t,
            meta: MetaDb::embedded(),
            pieces: None,
            sim: None,
            window: &self.window,
            goto: None,
            map_key: &mut map_key,
            esc: &mut esc,
            rail_settled: true,
            pilot: &self.pilot,
            pilot_status: &status,
            vehicle: None,
            fake_pad: None,
            handoff: None,
            now: std::time::Instant::now(),
            wall: std::time::SystemTime::now(),
        };
        let snap = self.gcs.read(Snap::read);
        page.scrolled(ui, &mut cx, &snap, show);
        (cx.handoff, cx.goto)
    }
}

fn with_param(mut params: Vec<(String, f32)>, name: &str, value: f32) -> Vec<(String, f32)> {
    match params.iter_mut().find(|(n, _)| n == name) {
        Some(e) => e.1 = value,
        None => params.push((name.to_string(), value)),
    }
    params
}

/// I parametri del banco con il notch acceso (il finto elenca il gruppo
/// all'avvio) e l'hover imparato a 0,35.
fn notch_on() -> Vec<(String, f32)> {
    with_param(bench_params(), ENABLE, 1.0)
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
    page: &mut Notch,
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
    page: &mut Notch,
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

fn edits(values: &[(&str, f32)]) -> Option<Handoff> {
    Some(Handoff::Edits {
        from: TITLE.to_string(),
        values: values.iter().map(|(n, v)| (n.to_string(), *v)).collect(),
    })
}

#[test]
fn absent_notch_params_offer_reread() {
    let bench = Bench::connected(bench_params());
    let fake = bench.fake.as_ref().expect("veicolo finto");
    // La scheda mostra il gruppo alla rilettura dopo la scrittura di ENABLE.
    fake.notch_visible_at_once(true);
    bench.set(ENABLE, 1.0);
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let mut page = Notch::new();
    let mut time = 0.0;
    let seen = frame(&ctx, &bench, &mut page, 0.1, Vec::new());
    assert!(
        has(
            &seen,
            "Il notch è acceso, ma sulla scheda mancano: INS_HNTCH_MODE, INS_HNTCH_FREQ"
        ),
        "{:?}",
        seen.texts
            .iter()
            .map(|d| d.text.as_str())
            .collect::<Vec<_>>()
    );
    assert!(has(
        &seen,
        "Rileggi i parametri; se mancano ancora, riavvia la scheda"
    ));
    assert!(
        !seen
            .texts
            .iter()
            .any(|d| d.text.to_lowercase().contains("non letto")),
        "assenti, non «non letti»"
    );
    assert!(find(&seen, REREAD).is_some(), "il pulsante c'è");
    // Il clic rilegge l'elenco: il gruppo compare e il testo sparisce.
    click(&ctx, &bench, &mut page, &mut time, REREAD);
    bench.wait("gruppo del notch riletto", |s| {
        *s.params.state() == Download::Complete && s.params.value(MODE).is_some()
    });
    let after = frame(&ctx, &bench, &mut page, time + 1.0, Vec::new());
    assert!(!has(&after, "mancano:"), "rilettura riuscita");
    assert!(has(&after, "I parametri del notch sono sulla scheda"));
}

#[test]
fn nothing_to_reread_when_the_group_is_there() {
    let bench = Bench::connected(notch_on());
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let mut page = Notch::new();
    let seen = frame(&ctx, &bench, &mut page, 0.1, Vec::new());
    assert!(has(
        &seen,
        "Niente da rileggere: nessun parametro del notch manca"
    ));
    assert!(has(&seen, "I parametri del notch sono sulla scheda"));
}

#[test]
fn propose_without_hover_confirmation_is_off() {
    let bench = Bench::connected(notch_on());
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let mut page = Notch::new();
    let mut time = 0.0;
    page.hover_text = "90".into();
    let f = click(&ctx, &bench, &mut page, &mut time, PROPOSE_NOTCH);
    assert_eq!(
        (f.handoff.clone(), f.goto.clone()),
        (None, None),
        "senza la casella"
    );
    assert!(has(&f, "Manca: Hover fatto con questo peso"));
    // Spuntata la casella il pulsante risponde; tolta, torna spento.
    click(&ctx, &bench, &mut page, &mut time, HOVER_CHECK);
    assert_eq!(page.confirmed, Some(0.35));
    let on = click(&ctx, &bench, &mut page, &mut time, PROPOSE_NOTCH);
    assert!(on.handoff.is_some());
    click(&ctx, &bench, &mut page, &mut time, HOVER_CHECK);
    assert_eq!(page.confirmed, None);
    let off = click(&ctx, &bench, &mut page, &mut time, PROPOSE_NOTCH);
    assert_eq!((off.handoff, off.goto), (None, None));
}

#[test]
fn a_confirmed_hover_proposes_the_calculated_notch() {
    let bench = Bench::connected(notch_on());
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let mut page = Notch::new();
    let mut time = 0.0;
    page.hover_text = "90".into();
    page.confirmed = Some(0.35);
    let f = click(&ctx, &bench, &mut page, &mut time, PROPOSE_NOTCH);
    // FREQ 80 → 90, BW 40 → 45, REF 0 → 0,35, OPTS 0 → 8; MODE e ENABLE già giusti.
    assert_eq!(
        f.handoff,
        edits(&[
            (FREQ, 90.0),
            (BANDWIDTH, 45.0),
            (REFERENCE, 0.35),
            (OPTIONS, 8.0)
        ])
    );
    assert_eq!(f.goto.as_deref(), Some("parametri"));
}

#[test]
fn the_minimum_frequency_goes_into_the_reference() {
    let bench = Bench::connected(notch_on());
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let mut page = Notch::new();
    let mut time = 0.0;
    page.hover_text = "80".into();
    page.min_text = "60".into();
    page.confirmed = Some(0.35);
    let f = click(&ctx, &bench, &mut page, &mut time, PROPOSE_NOTCH);
    // FREQ 80 → 60, BW 40 già giusta, REF 0,35 × (60/80)², OPTS 8.
    let Some(Handoff::Edits { values, .. }) = f.handoff.clone() else {
        panic!("nessuna proposta: {:?}", f.handoff);
    };
    let reference = values
        .iter()
        .find(|(n, _)| n == REFERENCE)
        .map(|(_, v)| *v)
        .expect("INS_HNTCH_REF proposto");
    // Il risultato scritto a mano (0,35 × 0,5625), non rifatto con la formula.
    let expected = 0.196_875_f32;
    assert!(
        (reference - expected).abs() <= f32::EPSILON * expected,
        "INS_HNTCH_REF {reference}, atteso {expected}"
    );
    assert_eq!(
        f.handoff,
        edits(&[(FREQ, 60.0), (REFERENCE, reference), (OPTIONS, 8.0)])
    );
}

#[test]
fn a_hover_confirmed_for_another_thrust_does_not_count() {
    let bench = Bench::connected(notch_on());
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let mut page = Notch::new();
    let mut time = 0.0;
    page.hover_text = "90".into();
    page.confirmed = Some(0.4);
    let f = click(&ctx, &bench, &mut page, &mut time, PROPOSE_NOTCH);
    assert_eq!((f.handoff, f.goto), (None, None));
    assert_eq!(
        page.confirmed, None,
        "il valore letto è cambiato: la casella si toglie"
    );
}

#[test]
fn the_thrust_reread_is_always_there_and_says_why_when_off() {
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    // Il posto del pulsante, rispetto al titolo del pannello: lo stesso con e senza scheda.
    let place = |bench: &Bench| {
        let mut page = Notch::new();
        let seen = frame(&ctx, bench, &mut page, 0.1, Vec::new());
        let title = find(&seen, "Hover e log").expect("titolo del passo 2");
        let at = find(&seen, REREAD_THRUST).expect("il pulsante c'è sempre");
        (seen, at.y - title.y)
    };
    let (off, off_at) = place(&Bench::offline());
    assert!(has(&off, NO_BOARD), "spento, con il motivo");
    let (on, on_at) = place(&Bench::connected(notch_on()));
    assert!(!has(&on, NO_BOARD), "acceso senza motivo");
    assert_eq!(off_at, on_at, "il pulsante non si sposta");
    assert!(has(&on, "Dopo il volo rileggi i parametri, per confermare"));
}

#[test]
fn rereading_after_the_flight_drops_a_stale_hover_confirmation() {
    let bench = Bench::connected(notch_on());
    let fake = bench.fake.as_ref().expect("veicolo finto");
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let mut page = Notch::new();
    let mut time = 0.0;
    page.hover_text = "90".into();
    click(&ctx, &bench, &mut page, &mut time, HOVER_CHECK);
    assert_eq!(page.confirmed, Some(0.35));
    // In volo la scheda ha imparato un'altra spinta: la GCS la vede solo rileggendo.
    fake.set_board_param(THRUST, 0.42);
    click(&ctx, &bench, &mut page, &mut time, REREAD_THRUST);
    bench.wait("spinta riletta", |s| {
        *s.params.state() == Download::Complete && s.params.value(THRUST) == Some(0.42)
    });
    time += 1.0;
    let after = frame(&ctx, &bench, &mut page, time, Vec::new());
    assert_eq!(page.confirmed, None, "la conferma era per 0,35");
    assert!(has(&after, "Manca: Hover fatto con questo peso"));
    let f = click(&ctx, &bench, &mut page, &mut time, PROPOSE_NOTCH);
    assert_eq!(
        (f.handoff, f.goto),
        (None, None),
        "niente REF su 0,35 vecchio"
    );
    // Confermata sul valore riletto, la proposta riparte con quello.
    click(&ctx, &bench, &mut page, &mut time, HOVER_CHECK);
    assert_eq!(page.confirmed, Some(0.42));
    let f = click(&ctx, &bench, &mut page, &mut time, PROPOSE_NOTCH);
    assert!(f.handoff.is_some());
}

#[test]
fn errors_are_written_in_full_and_block_the_proposal() {
    let bench = Bench::connected(notch_on());
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let mut page = Notch::new();
    let mut time = 0.0;
    page.confirmed = Some(0.35);
    for (hover, min, error) in [
        ("5", "", NotchError::HoverOutOfRange),
        ("80", "90", NotchError::MinAboveHover),
        ("80", "8", NotchError::MinOutOfRange),
        ("100", "20", NotchError::BandOutOfRange),
    ] {
        page.hover_text = hover.into();
        page.min_text = min.into();
        let f = click(&ctx, &bench, &mut page, &mut time, PROPOSE_NOTCH);
        assert_eq!(
            (f.handoff.clone(), f.goto.clone()),
            (None, None),
            "{error:?}"
        );
        assert!(has(&f, &error.to_string()), "{error:?}");
        assert!(has(&f, "Correggi i valori scritti"), "{error:?}");
    }
    page.hover_text = "abc".into();
    page.min_text.clear();
    let f = frame(&ctx, &bench, &mut page, time + 1.0, Vec::new());
    assert!(has(&f, "non è un numero"));
}

#[test]
fn the_notch_is_not_proposed_without_its_parameters() {
    // Notch spento: gli INS_HNTCH_* non ci sono, nemmeno per scriverli.
    let bench = Bench::connected(bench_params());
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let mut page = Notch::new();
    let mut time = 0.0;
    page.hover_text = "90".into();
    page.confirmed = Some(0.35);
    let f = click(&ctx, &bench, &mut page, &mut time, PROPOSE_NOTCH);
    assert_eq!((f.handoff.clone(), f.goto.clone()), (None, None));
    assert!(has(&f, "Manca: Parametri del notch sulla scheda"));
}

#[test]
fn enabling_and_logging_are_proposed_from_the_first_step() {
    let bench = Bench::connected(bench_params());
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let mut page = Notch::new();
    let mut time = 0.0;
    let f = click(&ctx, &bench, &mut page, &mut time, PROPOSE_PREPARE);
    assert_eq!(f.handoff, edits(&[(ENABLE, 1.0), (LOG_MASK, 1.0)]));
    assert_eq!(f.goto.as_deref(), Some("parametri"));
    // Già acceso e registrato: niente da proporre.
    let done = Bench::connected(with_param(notch_on(), LOG_MASK, 1.0));
    let mut page = Notch::new();
    let f = click(&ctx, &done, &mut page, &mut time, PROPOSE_PREPARE);
    assert_eq!((f.handoff, f.goto), (None, None));
}

#[test]
fn nothing_is_proposed_without_a_board() {
    let bench = Bench::offline();
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let mut page = Notch::new();
    let mut time = 0.0;
    let f = click(&ctx, &bench, &mut page, &mut time, PROPOSE_PREPARE);
    assert_eq!((f.handoff, f.goto), (None, None));
    let seen = frame(&ctx, &bench, &mut page, time + 1.0, Vec::new());
    assert!(has(&seen, "INS_HNTCH_ENABLE non letto"));
    assert!(find(&seen, REREAD).is_some());
}

#[test]
fn the_page_shows_three_steps_with_the_firmware_rule_and_no_invented_default() {
    let bench = Bench::connected(with_param(notch_on(), LOG_MASK, 1.0));
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let mut page = Notch::new();
    let seen = frame(&ctx, &bench, &mut page, 0.1, Vec::new());
    assert!(has(&seen, "Passo 2 di 3"), "preparato, hover da fare");
    for panel in ["Prepara", "Hover e log", "Imposta"] {
        assert!(seen.texts.iter().any(|d| d.text == panel), "{panel}");
    }
    assert!(has(&seen, "FREQ × √(gas ÷ REF)"));
    assert!(has(&seen, "imparata in volo solo se hai fatto l'hover"));
    assert!(has(&seen, HOVER_CHECK));
    assert!(has(&seen, "osservazione dell'operatore"));
    // Il 0,35 della scheda non è «di fabbrica» finché non è verificato.
    assert!(
        !seen
            .texts
            .iter()
            .any(|d| d.text.to_lowercase().contains("fabbrica")),
        "nessun valore detto «di fabbrica»"
    );
    assert!(has(&seen, "bit 0 · 1st harmonic, bit 1 · 2nd harmonic"));
}

#[test]
fn the_learning_advice_appears_only_when_the_board_does_not_learn_and_save() {
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let on = Bench::connected(notch_on());
    let mut page = Notch::new();
    assert!(!has(
        &frame(&ctx, &on, &mut page, 0.1, Vec::new()),
        "MOT_HOVER_LEARN è"
    ));
    let off = Bench::connected(with_param(notch_on(), LEARN, 0.0));
    let mut page = Notch::new();
    let seen = frame(&ctx, &off, &mut page, 0.1, Vec::new());
    assert!(has(
        &seen,
        "MOT_HOVER_LEARN è 0 · Disabled: per fidarsi della spinta in hover serve 2"
    ));
}

// ---- Fotografie ----

/// Come si prepara la pagina in uno stato della spazzata e che cosa deve mostrare.
struct Look {
    hover: &'static str,
    min: &'static str,
    confirmed: Option<f32>,
    /// La proposta già fatta, per il pannello «Proposta».
    wanted: Vec<(String, f32)>,
    /// Testi che nel disegno devono esserci, a ogni finestra e scala.
    expect: Vec<String>,
}

impl Look {
    /// I due campi scritti e niente di confermato.
    fn typed() -> Look {
        Look {
            hover: "85",
            min: "60",
            confirmed: None,
            wanted: Vec::new(),
            expect: Vec::new(),
        }
    }
}

/// Una pagina in ogni stato provato, alle finestre e alle scale date.
fn sweep(kinds: &[ThemeKind], scales: &[f32], benches: &[(&str, Bench, Look)]) {
    for (state, bench, look) in benches {
        for &kind in kinds {
            for &ppp in scales {
                let ctx = testkit::context(kind, ppp);
                for size in SIZES {
                    let mut page = Notch::new();
                    page.hover_text = look.hover.into();
                    page.min_text = look.min.into();
                    page.confirmed = look.confirmed;
                    page.wanted = look.wanted.clone();
                    let shot = testkit::draw(&ctx, size, ScrollStyle::solid(), |ui| {
                        bench.page(&mut page, kind, ui);
                    });
                    let case = testkit::case(size, kind, ppp, state);
                    testkit::check(&shot, &case);
                    for part in &look.expect {
                        assert!(
                            shot.texts.iter().any(|d| d.text.contains(part.as_str())),
                            "{case}: «{part}» manca"
                        );
                    }
                }
            }
        }
    }
}

/// Notch acceso e gruppo presente, hover confermato, 85 Hz e minima 60: l'elenco
/// dei valori calcolati e il pannello «Proposta» come li disegna un clic.
fn confirmed_look() -> Look {
    let inputs = NotchInputs {
        hover_hz: 85.0,
        min_hz: Some(60.0),
        hover_thrust: 0.35,
        opts: 0.0,
    };
    Look {
        confirmed: Some(0.35),
        wanted: proposal(&inputs).expect("valori calcolati"),
        expect: vec![
            "la frequenza minima che hai scritto".to_string(),
            "spinta in hover × (minima ÷ hover)²".to_string(),
            "Proposta".to_string(),
        ],
        ..Look::typed()
    }
}

/// Notch acceso, gruppo assente alla prima lettura (compare alla rilettura).
fn absent_bench() -> Bench {
    let bench = Bench::connected(bench_params());
    let fake = bench.fake.as_ref().expect("veicolo finto");
    fake.notch_visible_at_once(true);
    bench.set(ENABLE, 1.0);
    bench
}

fn states() -> Vec<(&'static str, Bench, Look)> {
    vec![
        ("non letti", Bench::offline(), Look::typed()),
        (
            "baseline",
            Bench::connected(baseline_params()),
            Look::typed(),
        ),
        ("notch acceso", Bench::connected(notch_on()), Look::typed()),
        ("confermato", Bench::connected(notch_on()), confirmed_look()),
        (
            "errore",
            Bench::connected(notch_on()),
            Look {
                hover: "100",
                min: "20",
                confirmed: Some(0.35),
                expect: vec![
                    NotchError::BandOutOfRange.to_string(),
                    "Correggi i valori scritti".to_string(),
                ],
                ..Look::typed()
            },
        ),
        (
            "assenti",
            absent_bench(),
            Look {
                expect: vec!["sulla scheda mancano".to_string()],
                ..Look::typed()
            },
        ),
    ]
}

#[test]
fn notch_fits() {
    sweep(
        &[ThemeKind::Dark, ThemeKind::Light],
        &testkit::SCALES,
        &states(),
    );
}

/// Il caso peggiore: notch acceso ma gruppo assente, un riavvio da fare, la scheda
/// armata, l'apprendimento spento, un errore in un campo e una proposta lunga.
fn worst_case() -> Bench {
    let bench = Bench::connected(with_param(bench_params(), LEARN, 0.0));
    let fake = bench.fake.as_ref().expect("veicolo finto");
    bench.set(ENABLE, 1.0);
    // Una scrittura confermata che chiede il riavvio, poi l'armo.
    bench.set_until(LOG_MASK, 1.0, |s| s.reboot_due.contains(LOG_MASK));
    fake.set_armed(true);
    bench.wait("armato", |s| s.vehicle.armed);
    bench
}

#[test]
fn the_worst_case_does_not_read_the_clock() {
    let bench = worst_case();
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let mut page = Notch::new();
    let shot = testkit::draw(&ctx, SIZES[0], ScrollStyle::solid(), |ui| {
        bench.page_with(
            &mut page,
            ThemeKind::Dark,
            ui,
            &mut crate::config_ui::Frozen,
        );
    });
    assert!(shot
        .texts
        .iter()
        .any(|d| d.text.contains("ultimo heartbeat 7,3 s fa")));
}

#[test]
#[ignore = "spazzata completa: la lancia il coordinatore all'unione"]
fn notch_fits_in_the_worst_case_everywhere() {
    let bench = worst_case();
    // Sette nomi che la scheda ha (il gruppo del notch è assente in questo caso).
    let long: Vec<(String, f32)> = [
        ENABLE,
        LOG_MASK,
        LOG_OPTIONS,
        LEARN,
        GYRO_RATE,
        THRUST,
        "INS_LOG_BAT_CNT",
    ]
    .iter()
    .enumerate()
    .map(|(i, n)| (n.to_string(), 2.0 + i as f32))
    .collect();
    assert!(long.len() > crate::config_ui::SAVE_ABOVE);
    for kind in [ThemeKind::Dark, ThemeKind::Light] {
        for ppp in testkit::SCALES {
            let ctx = testkit::context(kind, ppp);
            for size in SIZES {
                let mut page = Notch::new();
                page.hover_text = "100".into();
                page.min_text = "20".into();
                page.confirmed = Some(0.35);
                page.wanted = long.clone();
                let shot = testkit::draw(&ctx, size, ScrollStyle::solid(), |ui| {
                    bench.page_with(&mut page, kind, ui, &mut crate::config_ui::Frozen);
                });
                let case = testkit::case(size, kind, ppp, "caso peggiore");
                testkit::check(&shot, &case);
                for part in [
                    "Serve il riavvio",
                    "Più di 5 modifiche",
                    "sulla scheda mancano",
                    "MOT_HOVER_LEARN è",
                    // L'età fissa: il caso peggiore non legge l'orologio.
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
