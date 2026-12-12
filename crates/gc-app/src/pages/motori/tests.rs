//! Le prove della pagina dei motori: lo STOP dei tasti, del fuoco e della
//! vista, il segnale di vita, il riepilogo per lettera, quello che blocca e
//! quello che la pagina manda, e la disposizione dell'intera pagina in ogni
//! stato.

use std::collections::HashMap;
use std::sync::OnceLock;
use std::time::{Duration, Instant, SystemTime};

use eframe::egui::style::ScrollStyle;
use eframe::egui::{
    pos2, vec2, CentralPanel, Event, Frame, Key, Modifiers, MouseWheelSource, MouseWheelUnit,
    PointerButton, Pos2, RawInput, Rect, TouchPhase, Vec2, ViewportId,
};
use gc_core::calc::motors::{
    quad_map, rc_params_ok, Letter, MapError, MotorSlot, QuadMap, RcCheck, Spin, StartError,
};
use gc_core::calib::motors::{MotorPhase, MotorRequest, MotorSetup, MotorView, StopReason};
use gc_core::calib::CalRequest;
use gc_core::calib::{CalError, Flow, Refusal};
use gc_core::link::{Command, Gcs};
use gc_core::params::Download;
use gc_core::vehicle::StatusText;

use super::esc::{EscLocal, EscSnap, NeedView};
use super::safety::{
    reason_text, stop_trigger, Guard, StopTrigger, Watch, ARMED_BAND, ARMED_BY_TEST,
    REARMED_BY_OTHER, REASONS, STOPPING,
};
use super::test::{
    letter_rows, Guided, MotorTest, ANSWER_WAIT, INTERRUPTED, LOCKED, NO_ANSWER, RESTART_SEQUENCE,
    RUNNING, SEQUENCE_DONE, START_SEQUENCE, SWAP_WIRES, WINDOW_TOO_SMALL, WIRING_ERROR,
};
use super::{Actions, Inputs, MotorSnapshot, Motori, Tab};
use crate::calib_ui::{BoardState, STOP_HEIGHT};
use crate::pages::Page;
use crate::shell::{BAR_HEIGHT, FOOTER_HEIGHT};
use crate::table::Verdict;
use crate::testkit::{self, SIZES};
use crate::theme::{tokens, ThemeKind};

/// L'istante in cui le prove disegnano: uno solo per tutto il processo, così
/// le età e i conti alla rovescia non dipendono dalla velocità della macchina.
fn now() -> Instant {
    static NOW: OnceLock<Instant> = OnceLock::new();
    *NOW.get_or_init(Instant::now)
}

fn ago(ms: u64) -> Instant {
    now() - Duration::from_millis(ms)
}

/// L'ora di sistema della partenza delle prove disegnate.
fn wall() -> SystemTime {
    SystemTime::UNIX_EPOCH + Duration::from_secs(1_800_000_000)
}

/// La mappa del banco: A su OUT1, B su OUT4, C su OUT2, D su OUT3.
fn bench_map() -> QuadMap {
    let slot = |letter, motor, output, position, spin, angle_deg| MotorSlot {
        letter,
        motor,
        outputs: vec![output],
        position,
        spin,
        angle_deg,
    };
    QuadMap {
        slots: [
            slot(Letter::A, 1, 1, "anteriore destro", Spin::Ccw, 45.0),
            slot(Letter::B, 4, 4, "posteriore destro", Spin::Cw, 135.0),
            slot(Letter::C, 2, 2, "posteriore sinistro", Spin::Ccw, -135.0),
            slot(Letter::D, 3, 3, "anteriore sinistro", Spin::Cw, -45.0),
        ],
    }
}

/// Le uscite viste per lettera dalla sequenza, a 1100 µs.
fn seen(outs: [Option<u8>; 4]) -> [Option<(u8, u16)>; 4] {
    outs.map(|o| o.map(|n| (n, 1100)))
}

/// Le uscite 1-8 di SERVO_OUTPUT_RAW: 1-4 al minimo, salvo quelle date.
fn outputs(high: &[(u8, u16)]) -> [u16; 8] {
    let mut v = [1000, 1000, 1000, 1000, 0, 0, 0, 0];
    for &(n, us) in high {
        v[usize::from(n - 1)] = us;
    }
    v
}

fn setup() -> MotorSetup {
    MotorSetup {
        pwm_min: 1000,
        pwm_max: 2000,
        outputs: [1, 4, 2, 3],
        percent_ok: true,
        safe_disarm: Some(0.0),
    }
}

/// La scheda del banco pronta: collegata, riconosciuta, disarmata, parametri
/// letti, eliche tolte confermate, uscite fresche al minimo.
fn ready() -> MotorSnapshot {
    MotorSnapshot {
        board: BoardState {
            connected: true,
            identity_confirmed: true,
            heartbeat_age: Some(Duration::from_millis(400)),
            armed: Some(false),
            writes_open: Some(false),
            props_removed: true,
            interlock: gc_core::calib::Interlock {
                pilot_stream: false,
                calib_busy: false,
            },
            mag_report: false,
        },
        other_flow: None,
        download: Some(Download::Complete),
        setup: Ok(setup()),
        rc: RcCheck::Ok,
        map: Ok(bench_map()),
        pwm_min: Some(1000.0),
        pwm_max: Some(2000.0),
        servo: Some((outputs(&[]), ago(100))),
        view: MotorView::default(),
        refusals: Vec::new(),
        texts: Vec::new(),
        esc: esc_snap(),
    }
}

/// Quello che la calibrazione degli ESC legge della scheda del banco: ESC
/// spenti confermati, protocollo di volo, `MOT_SAFE_DISARM` 0, nessuna
/// calibrazione registrata.
fn esc_snap() -> EscSnap {
    EscSnap {
        unpowered: true,
        pwm_type: Some(2.0),
        rc_speed: Some(1600.0),
        safe_disarm: Some(0.0),
        esc_calibration: Some(0.0),
        spin_arm_pwm: Some(1100),
        need: NeedView::NoRecord,
        last_date: None,
        board: Ok("00000000000000AB".to_string()),
    }
}

/// Senza collegamento: nessun valore della scheda.
fn offline() -> MotorSnapshot {
    let none: HashMap<String, f32> = HashMap::new();
    MotorSnapshot {
        board: BoardState::default(),
        download: None,
        setup: MotorSetup::from_params(&none),
        rc: rc_params_ok(&none),
        map: quad_map(&none),
        pwm_min: None,
        pwm_max: None,
        servo: None,
        esc: EscSnap {
            unpowered: false,
            pwm_type: None,
            rc_speed: None,
            safe_disarm: None,
            esc_calibration: None,
            spin_arm_pwm: None,
            board: Err(super::esc::NoBoard::Unconfirmed),
            ..esc_snap()
        },
        ..ready()
    }
}

fn status(text: &str) -> StatusText {
    StatusText {
        at: wall(),
        first_at: wall(),
        count: 1,
        severity: 6,
        text: text.to_string(),
        arrived: now(),
        board_ms: None,
    }
}

/// Una prova in corso, con la scheda armata come durante ogni prova.
fn running(phase: MotorPhase, high: &[(u8, u16)]) -> MotorSnapshot {
    MotorSnapshot {
        board: BoardState {
            armed: Some(true),
            ..ready().board
        },
        servo: Some((outputs(high), ago(50))),
        view: MotorView {
            phase,
            started_at: Some(wall()),
            armed_by_test: true,
            ..MotorView::default()
        },
        texts: vec![status("starting motor test")],
        ..ready()
    }
}

/// Il motore `letter` della sequenza, chiesto `ms` fa.
fn spin(letter: Letter, ms: u64) -> Option<Guided> {
    Some(Guided::Spin {
        letter,
        since: ago(ms),
    })
}

/// Uno stato della pagina disegnato dalle prove.
struct Case {
    name: String,
    snap: MotorSnapshot,
    asked: Option<Letter>,
    spins: [Option<bool>; 4],
    /// L'ultimo avvio della pagina: i rifiuti da lì in poi sono suoi.
    asked_at: Option<Instant>,
    /// La sequenza della pagina: il passo, le uscite viste, se è già partita e
    /// come è finita.
    run: Option<Guided>,
    seen: [Option<(u8, u16)>; 4],
    ran: bool,
    outcome: Option<&'static str>,
    /// Un «Tieni premuto» si è fermato perché il pulsante si è spostato da sotto
    /// il puntatore (`MotorTest::shifted`).
    shifted: bool,
    /// La scheda della pagina e, nella calibrazione degli ESC, quello che la
    /// pagina ne sa.
    tab: Tab,
    esc: EscLocal,
}

fn case(name: &str, snap: MotorSnapshot) -> Case {
    Case {
        name: name.to_string(),
        snap,
        asked: None,
        spins: [None; 4],
        asked_at: None,
        run: None,
        seen: [None; 4],
        ran: false,
        outcome: None,
        shifted: false,
        tab: Tab::Test,
        esc: EscLocal::default(),
    }
}

fn stopped(r: StopReason) -> MotorSnapshot {
    let mut s = running(MotorPhase::Stopped(r), &[]);
    s.board.armed = Some(false);
    s.view.armed_by_test = false;
    s.view.disarmed_after_stop = true;
    if matches!(
        r,
        StopReason::LinkLost | StopReason::LinkReset | StopReason::BoardChanged
    ) {
        s.view.remaining_after_loss = Some(9.0);
        s.view.disarmed_after_stop = false;
    }
    if matches!(r, StopReason::LinkLost | StopReason::BoardRestarted) {
        s.view.spin_unknown = true;
    }
    s
}

/// Ogni motivo di fine del worker (`safety::REASONS`).
fn reasons() -> Vec<StopReason> {
    REASONS.to_vec()
}

/// Una mappa con B senza uscita o su più uscite.
fn map_with_b(outputs: Vec<u8>) -> QuadMap {
    let mut map = bench_map();
    map.slots[1].outputs = outputs;
    map
}

/// Ogni stato della pagina.
fn cases() -> Vec<Case> {
    let mut all = vec![
        case("non collegata", offline()),
        case("pronta", ready()),
        case(
            "eliche non confermate",
            MotorSnapshot {
                board: BoardState {
                    props_removed: false,
                    ..ready().board
                },
                ..ready()
            },
        ),
        case(
            "armata da altro",
            MotorSnapshot {
                board: BoardState {
                    armed: Some(true),
                    ..ready().board
                },
                ..ready()
            },
        ),
        case(
            "identità da confermare",
            MotorSnapshot {
                board: BoardState {
                    identity_confirmed: false,
                    ..ready().board
                },
                ..ready()
            },
        ),
        case(
            "joypad attivo",
            MotorSnapshot {
                board: BoardState {
                    interlock: gc_core::calib::Interlock {
                        pilot_stream: true,
                        calib_busy: false,
                    },
                    ..ready().board
                },
                ..ready()
            },
        ),
        case(
            "bussola in corso",
            MotorSnapshot {
                other_flow: Some(Flow::Mag),
                ..ready()
            },
        ),
        case(
            "scarico dei parametri",
            MotorSnapshot {
                download: Some(Download::Running {
                    received: 812,
                    total: 1024,
                }),
                ..ready()
            },
        ),
        case(
            "scrittura aperta",
            MotorSnapshot {
                board: BoardState {
                    writes_open: Some(true),
                    ..ready().board
                },
                ..ready()
            },
        ),
        case(
            "motore senza uscita",
            MotorSnapshot {
                setup: Err(CalError::MotorStart(StartError::MotorWithoutOutput {
                    letter: Letter::B,
                    motor: 4,
                })),
                map: Ok(map_with_b(Vec::new())),
                ..ready()
            },
        ),
        case(
            "motore su più uscite",
            MotorSnapshot {
                setup: Err(CalError::MotorStart(StartError::MotorOnSeveralOutputs {
                    letter: Letter::B,
                    motor: 4,
                    outputs: vec![4, 16],
                })),
                map: Ok(map_with_b(vec![4, 16])),
                ..ready()
            },
        ),
        case(
            "mappa rifiutata",
            MotorSnapshot {
                setup: Err(CalError::MissingParam("SERVO1_FUNCTION".to_string())),
                map: Err(MapError::UnreadOutputs((1..=32).collect())),
                ..ready()
            },
        ),
        case(
            "modo PWM",
            MotorSnapshot {
                setup: Ok(MotorSetup {
                    percent_ok: false,
                    ..setup()
                }),
                rc: RcCheck::Refused(vec!["RC3_MIN 1350 > 1300".to_string()]),
                ..ready()
            },
        ),
        case(
            "uscite non aggiornate",
            MotorSnapshot {
                servo: Some((outputs(&[]), ago(2400))),
                ..ready()
            },
        ),
        case(
            "uscite mai ricevute",
            MotorSnapshot {
                servo: None,
                ..ready()
            },
        ),
        Case {
            asked_at: Some(ago(500)),
            ..case(
                "avvio rifiutato dal worker",
                MotorSnapshot {
                    refusals: vec![Refusal {
                        at: ago(400),
                        error: CalError::PilotStream,
                    }],
                    ..ready()
                },
            )
        },
        Case {
            asked: Some(Letter::A),
            run: spin(Letter::A, 500),
            ran: true,
            ..case(
                "sequenza, motore A",
                running(MotorPhase::Hold { letter: Letter::A }, &[(1, 1100)]),
            )
        },
        Case {
            asked: Some(Letter::A),
            run: Some(Guided::Next { after: Letter::A }),
            ran: true,
            spins: [Some(true), None, None, None],
            seen: seen([Some(1), None, None, None]),
            ..case(
                "sequenza, fra A e B",
                running(
                    MotorPhase::Stopping {
                        sends: 1,
                        since: ago(300),
                    },
                    &[],
                ),
            )
        },
        Case {
            asked: Some(Letter::B),
            run: spin(Letter::B, 3300),
            ran: true,
            spins: [Some(false), None, None, None],
            seen: seen([Some(1), None, None, None]),
            ..case(
                "sequenza, motore B",
                running(MotorPhase::Hold { letter: Letter::B }, &[(4, 1100)]),
            )
        },
        Case {
            asked: Some(Letter::A),
            run: spin(Letter::A, 14_900),
            ran: true,
            ..case(
                "sequenza, tempo quasi finito",
                running(MotorPhase::Hold { letter: Letter::A }, &[(1, 1100)]),
            )
        },
        Case {
            asked: Some(Letter::A),
            run: spin(Letter::A, 500),
            ran: true,
            ..case("sequenza in modo PWM", {
                let mut s = running(MotorPhase::Hold { letter: Letter::A }, &[(1, 1100)]);
                s.setup = Ok(MotorSetup {
                    percent_ok: false,
                    ..setup()
                });
                s.rc = RcCheck::Refused(vec!["RC3_MIN 1350 > 1300".to_string()]);
                s
            })
        },
        case(
            "motore C tenuto",
            running(MotorPhase::Hold { letter: Letter::C }, &[(2, 1100)]),
        ),
        Case {
            shifted: true,
            ..case(
                "pulsante spostato da sotto il puntatore",
                stopped(StopReason::User),
            )
        },
        case(
            "arresto richiesto",
            running(
                MotorPhase::Stopping {
                    sends: 3,
                    since: ago(900),
                },
                &[(2, 1100)],
            ),
        ),
        Case {
            asked: Some(Letter::D),
            spins: [Some(true), Some(false), Some(true), None],
            seen: seen([Some(1), Some(2), Some(2), Some(3)]),
            ran: true,
            outcome: Some(NO_ANSWER),
            ..case("sequenza finita con un errore", stopped(StopReason::User))
        },
        Case {
            asked: Some(Letter::D),
            spins: [Some(true); 4],
            seen: seen([Some(1), Some(4), Some(2), Some(3)]),
            ran: true,
            outcome: Some(SEQUENCE_DONE),
            ..case("sequenza finita", stopped(StopReason::User))
        },
    ];
    for r in reasons() {
        all.push(case(&format!("finita: {r:?}"), stopped(r)));
    }
    all.extend(everything_at_once());
    all.extend(esc::esc_cases());
    all
}

/// Il caso peggiore: tutto quello che può allungare la pagina insieme, con i
/// testi più lunghi.
fn everything_at_once() -> Vec<Case> {
    let long = "Motor Test: vehicle not landed, un messaggio della scheda lunghissimo che \
                deve andare a capo nella colonna di supporto senza uscire";
    let mut s = running(
        MotorPhase::Stopping {
            sends: 7,
            since: ago(4000),
        },
        &[(1, 1100), (4, 1100)],
    );
    s.view.spin_unknown = true;
    s.setup = Err(CalError::MotorStart(StartError::MotorOnSeveralOutputs {
        letter: Letter::B,
        motor: 4,
        outputs: vec![4, 16],
    }));
    s.map = Ok(map_with_b(vec![4, 16]));
    s.rc = RcCheck::Refused(vec![
        "RC3_MIN 1350 > 1300".to_string(),
        "RC1_MAX 1650 < 1700".to_string(),
    ]);
    s.board.interlock.pilot_stream = true;
    s.other_flow = Some(Flow::Level);
    s.board.writes_open = Some(true);
    s.download = Some(Download::Running {
        received: 1,
        total: 1024,
    });
    s.board.props_removed = false;
    s.texts = (0..12)
        .map(|i| {
            if i % 3 == 0 {
                status(long)
            } else {
                status("Motor Test: RC not calibrated")
            }
        })
        .collect();
    s.refusals = vec![Refusal {
        at: ago(100),
        error: CalError::MissingParam(
            "RC1_TRIM, RC2_TRIM, RC3_TRIM, RC4_TRIM, RC5_TRIM, RC6_TRIM, RC7_TRIM, RC8_TRIM"
                .to_string(),
        ),
    }];
    let mut pwm = s.clone();
    pwm.setup = Ok(MotorSetup {
        percent_ok: false,
        ..setup()
    });
    pwm.map = Ok(bench_map());
    vec![
        Case {
            asked: Some(Letter::B),
            spins: [Some(false); 4],
            seen: seen([Some(1), Some(2), Some(2), None]),
            ran: true,
            outcome: Some(INTERRUPTED),
            asked_at: Some(ago(200)),
            ..case("tutto insieme", s)
        },
        Case {
            asked: Some(Letter::D),
            spins: [Some(false); 4],
            asked_at: Some(ago(200)),
            ..case("tutto insieme, modo PWM", pwm)
        },
    ]
}

fn inputs(snap: &MotorSnapshot, size_y: f32) -> Inputs<'_> {
    Inputs {
        snap,
        now: now(),
        page_h: size_y - BAR_HEIGHT - FOOTER_HEIGHT - 40.0,
    }
}

fn page_of(c: &Case) -> Motori {
    let mut page = Motori::new();
    page.test.asked = c.asked;
    page.test.spins = c.spins;
    page.test.shifted = c.shifted;
    page.test.run = c.run;
    page.test.seen = c.seen;
    page.test.ran = c.ran;
    page.test.outcome = c.outcome;
    page.asked_at = c.asked_at;
    page.tab = c.tab;
    page.esc.local = c.esc.clone();
    page
}

/// L'altezza della pagina dei disegni senza fine: il corpo e la barra ci
/// stanno sempre.
const TALL_PAGE: f32 = 15_000.0;

/// La pagina nello stato `c` alta `page_h`, nel contesto `ctx` (che ha i
/// caratteri già caricati: crearlo costa quasi quanto disegnare).
fn drawn_at(
    c: &Case,
    ctx: &eframe::egui::Context,
    kind: ThemeKind,
    size: Vec2,
    gcs: &Gcs,
    page_h: f32,
) -> testkit::Shot {
    let t = tokens(kind);
    let mut page = page_of(c);
    let inp = Inputs {
        page_h,
        ..inputs(&c.snap, size.y)
    };
    testkit::draw(ctx, size, ScrollStyle::solid(), |ui| {
        page.draw(ui, &t, &inp, gcs);
    })
}

/// Se nella pagina nello stato `c` alta `page_h` il Quad X ha la sua altezza
/// riservata nella parte visibile del corpo: gli avvii possono partire.
fn fits_at(
    c: &Case,
    ctx: &eframe::egui::Context,
    kind: ThemeKind,
    size: Vec2,
    gcs: &Gcs,
    page_h: f32,
) -> bool {
    let t = tokens(kind);
    let mut page = page_of(c);
    let inp = Inputs {
        page_h,
        ..inputs(&c.snap, size.y)
    };
    let mut drawn = false;
    testkit::draw(ctx, size, ScrollStyle::solid(), |ui| {
        drawn = page.draw(ui, &t, &inp, gcs).drawn;
    });
    drawn
}

/// Il fondo della parte visibile del corpo (sopra la barra dello STOP): il
/// ritaglio più basso dei testi che non stanno nella barra (quelli della barra
/// hanno il ritaglio della pagina intera; i riquadri del corpo ne hanno uno
/// dentro la vista).
fn body_bottom(shot: &testkit::Shot, page_bottom: f32) -> f32 {
    shot.texts
        .iter()
        .map(|d| d.clip.bottom())
        .filter(|&b| b < page_bottom - 0.5)
        .fold(f32::NEG_INFINITY, f32::max)
}

/// La pagina intera nello stato `c`: alta quanto serve perché il corpo stia
/// tutto sopra la barra senza scorrere, misurata con un primo disegno alto.
fn drawn(
    c: &Case,
    ctx: &eframe::egui::Context,
    kind: ThemeKind,
    size: Vec2,
    gcs: &Gcs,
) -> testkit::Shot {
    let tall = drawn_at(c, ctx, kind, size, gcs, TALL_PAGE);
    let page_bottom = tall.area.top() + TALL_PAGE;
    let viewport = body_bottom(&tall, page_bottom);
    let content = tall
        .texts
        .iter()
        .filter(|d| d.clip.bottom() <= viewport + 0.5)
        .map(|d| d.rect.bottom())
        .chain(
            tall.frames
                .iter()
                .filter(|f| f.bottom() <= viewport)
                .map(|f| f.bottom()),
        )
        .fold(tall.area.top(), f32::max);
    let page_h = (content - tall.area.top()) + (page_bottom - viewport) + 1.0;
    drawn_at(c, ctx, kind, size, gcs, page_h.ceil())
}

thread_local! {
    /// Il collegamento e il contesto scuro al 100 % di questo filo di prova.
    static SHARED: (Gcs, eframe::egui::Context) = (
        Gcs::start(Box::new(|| {})),
        testkit::context(ThemeKind::Dark, 1.0),
    );
}

fn texts(c: &Case) -> Vec<String> {
    SHARED.with(|(gcs, ctx)| {
        drawn(c, ctx, ThemeKind::Dark, SIZES[1], gcs)
            .texts
            .into_iter()
            .map(|d| d.text)
            .collect()
    })
}

fn has(texts: &[String], part: &str) -> bool {
    texts.iter().any(|t| t.contains(part))
}

fn by_name(name: &str) -> Case {
    cases()
        .into_iter()
        .find(|c| c.name == name)
        .unwrap_or_else(|| panic!("nessuno stato «{name}»"))
}

/// Un giro dato alla pagina: lo stato della scheda, gli eventi, il fuoco e la
/// finestra ridotta a icona, il tempo di egui.
struct In {
    snap: MotorSnapshot,
    events: Vec<Event>,
    focused: bool,
    minimized: bool,
    time: f64,
}

/// Un giro della pagina, in uno schermo alto quanto serve perché tutta la
/// pagina sia a schermo: i testi, i rettangoli e le richieste.
fn one_frame(page: &mut Motori, ctx: &eframe::egui::Context, i: In) -> (testkit::Shot, Actions) {
    one_frame_at(page, ctx, i, vec2(SIZES[1].x, 20_000.0))
}

/// Un giro della pagina in una finestra di misura `size`.
fn one_frame_at(
    page: &mut Motori,
    ctx: &eframe::egui::Context,
    i: In,
    size: Vec2,
) -> (testkit::Shot, Actions) {
    let t = tokens(ThemeKind::Dark);
    SHARED.with(|(gcs, _)| {
        let inp = inputs(&i.snap, size.y);
        let mut input = RawInput {
            screen_rect: Some(Rect::from_min_size(Pos2::ZERO, size)),
            events: i.events,
            focused: i.focused,
            time: Some(i.time),
            ..Default::default()
        };
        input
            .viewports
            .entry(ViewportId::ROOT)
            .or_default()
            .minimized = Some(i.minimized);
        let mut actions = Actions::default();
        let mut output = ctx.run_ui(input, |ui| {
            CentralPanel::default()
                .frame(Frame::NONE)
                .show(ui, |ui| actions = page.draw(ui, &t, &inp, gcs));
        });
        output.textures_delta.clear();
        let found = testkit::shapes(&output.shapes);
        let shot = testkit::Shot {
            texts: found.texts,
            frames: found.frames,
            lines: found.lines,
            icons: found.icons,
            open: found.open,
            area: Rect::from_min_size(Pos2::ZERO, size),
            height: size.y,
        };
        (shot, actions)
    })
}

/// I giri dati, dopo due giri senza niente nello stato del primo, in un
/// contesto loro (il puntatore resta dove ha premuto); il tempo di egui va
/// avanti di 1/60 s a giro se il giro non lo dice. Per ogni giro dato, il
/// disegno e le richieste.
fn run(page: &mut Motori, ins: Vec<In>) -> Vec<(testkit::Shot, Actions)> {
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let Some(first) = ins.first().map(|i| i.snap.clone()) else {
        return Vec::new();
    };
    for k in 0..2 {
        one_frame(page, &ctx, step(&first, Vec::new(), f64::from(k) / 60.0));
    }
    ins.into_iter().map(|i| one_frame(page, &ctx, i)).collect()
}

/// Un giro con la finestra a fuoco e a schermo.
fn step(snap: &MotorSnapshot, events: Vec<Event>, time: f64) -> In {
    In {
        snap: snap.clone(),
        events,
        focused: true,
        minimized: false,
        time,
    }
}

/// I giri della pagina nello stato `c` con gli ingressi dati (eventi e fuoco
/// della finestra), dopo due giri senza niente; per ogni giro dato, le
/// richieste.
fn frames(c: &Case, page: &mut Motori, ins: Vec<(Vec<Event>, bool)>) -> Vec<Actions> {
    let ins = ins
        .into_iter()
        .enumerate()
        .map(|(k, (events, focused))| In {
            focused,
            ..step(&c.snap, events, (k as f64 + 2.0) / 60.0)
        })
        .collect();
    run(page, ins).into_iter().map(|(_, a)| a).collect()
}

/// Il rettangolo del testo `label` nel disegno `shot`.
fn rect_of(shot: &testkit::Shot, label: &str) -> Rect {
    shot.texts
        .iter()
        .find(|d| d.text == label)
        .unwrap_or_else(|| panic!("\"{label}\" non disegnato"))
        .rect
}

/// Dove sta il testo `label` nella pagina nello stato `c`.
fn place(c: &Case, label: &str) -> Pos2 {
    let mut page = page_of(c);
    let out = run(&mut page, vec![step(&c.snap, Vec::new(), 0.1)]);
    rect_of(&out[0].0, label).center()
}

fn button(at: Pos2, pressed: bool) -> Event {
    Event::PointerButton {
        pos: at,
        button: PointerButton::Primary,
        pressed,
        modifiers: Modifiers::NONE,
    }
}

fn key(key: Key) -> Event {
    Event::Key {
        key,
        physical_key: None,
        pressed: true,
        repeat: false,
        modifiers: Modifiers::NONE,
    }
}

/// Le richieste dei giri, tutte insieme.
fn requests(actions: &[Actions]) -> Vec<MotorRequest> {
    actions.iter().flat_map(|a| a.requests.clone()).collect()
}

/// Un clic sul testo `label`: le richieste partite.
fn press(c: &Case, label: &str) -> Vec<MotorRequest> {
    let at = place(c, label);
    let mut page = page_of(c);
    let ins = vec![
        (vec![Event::PointerMoved(at)], true),
        (vec![button(at, true)], true),
        (vec![button(at, false)], true),
        (Vec::new(), true),
    ];
    requests(&frames(c, &mut page, ins))
}

fn is_start(r: &MotorRequest) -> bool {
    matches!(
        r,
        MotorRequest::Hold { .. } | MotorRequest::EscMax | MotorRequest::Ramp { .. }
    )
}

// ---- Le prove della consegna ----

#[test]
fn leaving_losing_focus_or_any_key_stops() {
    assert_eq!(stop_trigger(false, true, None), StopTrigger::Stop);
    assert_eq!(stop_trigger(true, false, None), StopTrigger::Stop);
    for key in [Key::A, Key::Space, Key::Escape, Key::Enter] {
        assert_eq!(stop_trigger(true, true, Some(key)), StopTrigger::Stop);
    }
    assert_eq!(stop_trigger(true, true, None), StopTrigger::None);
}

#[test]
fn letter_rows_flag_a_wiring_error_and_the_answers() {
    let t = MotorTest {
        seen: seen([Some(1), Some(2), Some(2), None]),
        spins: [Some(true), None, Some(false), None],
        ran: true,
        ..MotorTest::default()
    };
    let rows = letter_rows(&t, &bench_map(), true);
    assert!(rows[1].source.contains(WIRING_ERROR), "{:?}", rows[1]);
    for i in [0, 2, 3] {
        assert!(!rows[i].source.contains(WIRING_ERROR), "{:?}", rows[i]);
    }
    assert_eq!(rows[0].verdict, Some(Verdict::Ok));
    assert_eq!(rows[1].verdict, Some(Verdict::Bad("Uscita")));
    assert_eq!(rows[2].verdict, Some(Verdict::Bad("Verso")));
    assert_eq!(rows[3].verdict, Some(Verdict::Warn("Non provato")));
    // A sequenza in corso un motore senza risposta non ha ancora un esito.
    assert_eq!(letter_rows(&t, &bench_map(), false)[3].verdict, None);
}

// ---- La sicurezza ----

fn watch() -> Watch {
    Watch {
        displayed: true,
        focused: true,
        key: None,
        stop_clicked: false,
        start_pending: false,
    }
}

fn view(phase: MotorPhase) -> MotorView {
    MotorView {
        phase,
        started_at: Some(wall()),
        ..MotorView::default()
    }
}

/// Il segnale di vita parte a ogni giro solo mentre una fase è attiva (STOP in
/// attesa di conferma compreso), mai a riposo o a prova finita.
#[test]
fn the_life_signal_goes_every_frame_only_while_a_phase_is_active() {
    let mut guard = Guard::default();
    for phase in [
        MotorPhase::Hold { letter: Letter::A },
        MotorPhase::Stopping {
            sends: 1,
            since: ago(10),
        },
    ] {
        for _ in 0..3 {
            assert_eq!(
                guard.requests(&view(phase), watch()),
                vec![MotorRequest::KeepAlive],
                "{phase:?}"
            );
        }
    }
    for phase in [MotorPhase::Idle, MotorPhase::Stopped(StopReason::User)] {
        assert!(
            guard.requests(&view(phase), watch()).is_empty(),
            "{phase:?}"
        );
    }
}

/// Il fuoco perso o la pagina non più a schermo fermano una prova una volta
/// sola: dopo, lo STOP lo rimanda il worker finché la scheda non lo conferma.
/// Una prova nuova si ferma di nuovo.
#[test]
fn losing_focus_stops_each_test_once() {
    let stops = |out: Vec<MotorRequest>| out.iter().filter(|r| **r == MotorRequest::Stop).count();
    let lost = Watch {
        focused: false,
        ..watch()
    };
    let hidden = Watch {
        displayed: false,
        ..watch()
    };
    let hold = view(MotorPhase::Hold { letter: Letter::A });
    let mut guard = Guard::default();
    assert_eq!(stops(guard.requests(&hold, lost)), 1);
    assert_eq!(stops(guard.requests(&hold, lost)), 0);
    assert_eq!(stops(guard.requests(&hold, hidden)), 0);
    let next = MotorView {
        started_at: Some(wall() + Duration::from_secs(30)),
        ..hold.clone()
    };
    assert_eq!(stops(guard.requests(&next, hidden)), 1);
    // Un avvio appena mandato, che il worker non mostra ancora, vale come una
    // prova in corso.
    let idle = view(MotorPhase::Idle);
    let pending = Watch {
        start_pending: true,
        ..lost
    };
    assert_eq!(stops(Guard::default().requests(&idle, pending)), 1);
    // A riposo il fuoco perso non manda niente.
    assert!(Guard::default().requests(&idle, lost).is_empty());
}

/// Un tasto qualsiasi ferma, a ogni pressione, mentre lo STOP è rosso o un
/// avvio è appena partito; a riposo non manda niente. Lo STOP premuto manda
/// sempre. La barra spaziatrice è lo STOP in ogni passo, anche con gli ESC al
/// massimo.
#[test]
fn any_key_stops_while_something_can_spin() {
    let mut guard = Guard::default();
    let k = |key| Watch {
        key: Some(key),
        ..watch()
    };
    let hold = view(MotorPhase::Hold { letter: Letter::B });
    for _ in 0..2 {
        assert_eq!(
            guard.requests(&hold, k(Key::Enter)),
            vec![MotorRequest::Stop, MotorRequest::KeepAlive]
        );
    }
    let lost = MotorView {
        spin_unknown: true,
        ..view(MotorPhase::Stopped(StopReason::LinkLost))
    };
    assert_eq!(guard.requests(&lost, k(Key::A)), vec![MotorRequest::Stop]);
    let idle = view(MotorPhase::Idle);
    assert!(guard.requests(&idle, k(Key::Space)).is_empty());
    let pending = Watch {
        start_pending: true,
        ..k(Key::Space)
    };
    assert_eq!(guard.requests(&idle, pending), vec![MotorRequest::Stop]);
    let clicked = Watch {
        stop_clicked: true,
        ..watch()
    };
    assert_eq!(guard.requests(&idle, clicked), vec![MotorRequest::Stop]);
    // Le quattro uscite al massimo e la salita: la barra spaziatrice è lo STOP.
    let at_max = view(MotorPhase::EscMax {
        letter: Letter::D,
        at_max: true,
    });
    assert_eq!(
        guard.requests(&at_max, k(Key::Space)),
        vec![MotorRequest::Stop, MotorRequest::KeepAlive]
    );
    let rising = view(MotorPhase::EscMax {
        letter: Letter::C,
        at_max: false,
    });
    assert_eq!(
        guard.requests(&rising, k(Key::Space)),
        vec![MotorRequest::Stop, MotorRequest::KeepAlive]
    );
    assert_eq!(
        guard.requests(&at_max, k(Key::Escape)),
        vec![MotorRequest::Stop, MotorRequest::KeepAlive]
    );
}

/// Ogni motivo di fine ha la sua frase: non vuota, senza doppi spazi, diversa
/// dalle altre.
#[test]
fn every_stop_reason_has_its_own_short_sentence() {
    let mut seen = Vec::new();
    for r in reasons() {
        let text = reason_text(r, Some(9.0));
        assert!(!text.is_empty() && !text.contains("  "), "{r:?}: «{text}»");
        assert!(text.ends_with('.'), "{r:?}: «{text}»");
        assert!(!seen.contains(&text), "{r:?}: «{text}» già usata");
        seen.push(text);
    }
    assert!(reason_text(StopReason::LinkLost, Some(9.0)).contains("entro circa 9,0 s"));
    // Le uscite che cadono possono voler dire che la scheda ha chiuso da sola.
    assert!(
        reason_text(StopReason::OutputNotSeen { letter: Letter::A }, None)
            .contains("la scheda ha chiuso la prova da sola")
    );
}

// ---- Che cosa dice e che cosa manda la pagina ----

#[test]
fn a_ready_board_offers_the_sequence_and_says_how_it_works() {
    let t = texts(&by_name("pronta"));
    assert!(!has(&t, "Manca: "), "{t:?}");
    assert!(has(&t, "ogni motore gira finché rispondi"), "{t:?}");
    assert!(has(&t, "al più 15 s"), "{t:?}");
    assert!(has(&t, "Nessuna prova in corso."), "{t:?}");
    assert_eq!(
        press(&by_name("pronta"), START_SEQUENCE),
        vec![MotorRequest::Hold {
            letter: Letter::A,
            throttle_pct: 10.0,
        }]
    );
    // Dopo una sequenza il pulsante la rifà da A.
    let t = texts(&by_name("sequenza finita"));
    assert!(has(&t, RESTART_SEQUENCE), "{t:?}");
    assert!(!has(&t, START_SEQUENCE), "{t:?}");
    assert_eq!(
        press(&by_name("sequenza finita"), RESTART_SEQUENCE),
        vec![MotorRequest::Hold {
            letter: Letter::A,
            throttle_pct: 10.0,
        }]
    );
}

/// Solo quello che rende la prova sbagliata o pericolosa blocca, e il motivo
/// sta sotto i comandi. Spenti, i pulsanti non mandano niente.
#[test]
fn every_gate_blocks_with_its_reason() {
    for (name, why) in [
        ("eliche non confermate", "Manca: Eliche tolte"),
        ("armata da altro", "Manca: Drone disarmato"),
        (
            "identità da confermare",
            "Manca: Identità della scheda confermata",
        ),
        ("joypad attivo", "Manca: Joypad fermo"),
        ("bussola in corso", "Manca: Nessun'altra procedura in corso"),
        (
            "scarico dei parametri",
            "Manca: Nessuno scarico dei parametri in corso",
        ),
        (
            "scrittura aperta",
            "Manca: Nessuna scrittura dei parametri aperta",
        ),
        ("non collegata", "Manca: Collegamento con la scheda"),
        (
            "motore senza uscita",
            "Il motore B non ha un'uscita: nessun SERVOn_FUNCTION vale 36.",
        ),
        (
            "motore su più uscite",
            "Il motore B è su più uscite (OUT4, OUT16): una lettera farebbe girare più motori.",
        ),
        ("sequenza, motore A", RUNNING),
        // Fra un motore e l'altro nessun motore gira, ma la sequenza va.
        ("sequenza, fra A e B", RUNNING),
    ] {
        let c = by_name(name);
        let t = texts(&c);
        assert!(has(&t, why), "{name}: «{why}» manca in {t:?}");
        let label = if c.ran {
            RESTART_SEQUENCE
        } else {
            START_SEQUENCE
        };
        assert!(
            press(&c, label).iter().all(|r| !is_start(r)),
            "{name}: partita"
        );
        assert!(
            press(&c, "Tieni premuto per far girare A")
                .iter()
                .all(|r| !is_start(r)),
            "{name}: partito"
        );
    }
}

/// Con i parametri RC che non passano, la riga del modo PWM con il motivo e i
/// µs del gas scelto.
#[test]
fn the_pwm_mode_says_why_and_how_many_microseconds() {
    let t = texts(&by_name("modo PWM"));
    assert!(
        has(
            &t,
            "Parametri RC non validi per la percentuale (RC3_MIN 1350 > 1300): la prova usa il \
             modo PWM con 1100 µs; li accorda la pagina del joypad"
        ),
        "{t:?}"
    );
}

/// Il rifiuto del worker all'ultimo avvio della pagina si vede, con le sue
/// parole; uno più vecchio dell'avvio, o un `Release` arrivato a prova finita,
/// no.
#[test]
fn a_refused_start_shows_its_reason() {
    let c = by_name("avvio rifiutato dal worker");
    let t = texts(&c);
    assert!(has(&t, &CalError::PilotStream.to_string()), "{t:?}");
    assert!(has(&t, "RIFIUTATO"), "{t:?}");
    let older = Case {
        asked_at: Some(ago(300)),
        ..by_name("avvio rifiutato dal worker")
    };
    assert!(!has(&texts(&older), "RIFIUTATO"));
    let mut late_release = by_name("avvio rifiutato dal worker");
    late_release.snap.refusals[0].error = CalError::NotActive;
    assert!(!has(&texts(&late_release), "RIFIUTATO"));
}

/// Durante la prova: la fascia rossa con la scheda armata, la domanda sul
/// verso del motore della sequenza con il tempo per rispondere; fra un motore e
/// l'altro l'attesa della conferma; dopo lo STOP, l'attesa della conferma.
#[test]
fn during_the_test_the_page_says_what_the_board_does() {
    let t = texts(&by_name("sequenza, motore A"));
    assert!(has(&t, ARMED_BAND), "{t:?}");
    assert!(
        has(
            &t,
            "Il motore A gira in senso antiorario (CCW), visto dall'alto?"
        ),
        "{t:?}"
    );
    // I secondi per rispondere in una cella fissa.
    assert!(t.iter().any(|d| d == "14,5 s"), "{t:?}");
    assert!(has(&t, "Uscita comandata: 1100 µs"), "{t:?}");
    assert!(has(&t, "starting motor test"), "{t:?}");
    let t = texts(&by_name("sequenza, fra A e B"));
    assert!(
        has(
            &t,
            "Motore A fermato: il motore B parte appena la scheda conferma l'arresto."
        ),
        "{t:?}"
    );
    let t = texts(&by_name("sequenza, motore B"));
    assert!(
        has(
            &t,
            "Il motore B gira in senso orario (CW), visto dall'alto?"
        ),
        "{t:?}"
    );
    let t = texts(&by_name("arresto richiesto"));
    assert!(has(&t, STOPPING), "{t:?}");
    let t = texts(&by_name("finita: LinkLost"));
    assert!(
        has(
            &t,
            "Collegamento perso: la scheda chiude la prova da sola entro circa 9,0 s"
        ),
        "{t:?}"
    );
    let t = texts(&by_name("sequenza finita"));
    assert!(has(&t, SEQUENCE_DONE), "{t:?}");
    // Le uscite non fresche non dicono un motore comandato.
    let t = texts(&by_name("uscite non aggiornate"));
    assert!(has(&t, "Uscite non aggiornate da 2,4 s"), "{t:?}");
    assert!(!has(&t, "Uscita comandata: 1100"), "{t:?}");
}

/// La risposta sul verso nella sequenza è presa al primo clic: il motore si
/// lascia e la sequenza passa al dopo; «No» dà la correzione dei fili. Dopo D
/// la sequenza è finita.
#[test]
fn an_answer_releases_the_motor_and_moves_on() {
    for (label, yes) in [("Sì", true), ("No", false)] {
        let c = by_name("sequenza, motore A");
        let at = place(&c, label);
        let mut page = page_of(&c);
        let out = frames(
            &c,
            &mut page,
            vec![
                (vec![Event::PointerMoved(at)], true),
                (vec![button(at, true)], true),
                (vec![button(at, false)], true),
            ],
        );
        assert_eq!(page.test.spins, [Some(yes), None, None, None], "{label}");
        assert!(requests(&out).contains(&MotorRequest::Release), "{label}");
        assert_eq!(
            page.test.run,
            Some(Guided::Next { after: Letter::A }),
            "{label}"
        );
    }
    let t = texts(&Case {
        spins: [Some(false), None, None, None],
        ..by_name("sequenza, fra A e B")
    });
    assert!(has(&t, SWAP_WIRES), "{t:?}");
    // La risposta su D chiude la sequenza.
    let mut t = MotorTest {
        run: Some(Guided::Spin {
            letter: Letter::D,
            since: now(),
        }),
        ..MotorTest::default()
    };
    let mut out = Actions::default();
    t.answer(Letter::D, true, &mut out);
    assert_eq!(out.requests, vec![MotorRequest::Release]);
    assert_eq!((t.run, t.outcome), (None, Some(SEQUENCE_DONE)));
    // Una risposta a un motore che non è quello della sequenza resta solo
    // una risposta.
    let mut t = MotorTest {
        run: Some(Guided::Spin {
            letter: Letter::B,
            since: now(),
        }),
        ..MotorTest::default()
    };
    let mut out = Actions::default();
    t.answer(Letter::A, true, &mut out);
    assert!(out.requests.is_empty());
    assert_eq!(t.spins[0], Some(true));
}

/// Il passo della sequenza: il motore dopo parte solo con lo STOP confermato
/// e gli avvii accesi; un motore senza risposta si ferma a `ANSWER_WAIT`; una
/// fase che non è il motore chiesto, un altro motivo di fine o un avvio spento
/// chiudono la sequenza.
#[test]
fn the_sequence_steps_only_on_a_confirmed_stop() {
    let next = |phase, blocked: Option<&str>| {
        let mut t = MotorTest {
            run: Some(Guided::Next { after: Letter::B }),
            ..MotorTest::default()
        };
        let mut s = ready();
        s.view.phase = phase;
        let mut out = Actions::default();
        t.step(&s, blocked, false, now(), &mut out);
        (t, out)
    };
    let (t, out) = next(MotorPhase::Stopped(StopReason::User), None);
    assert_eq!(
        out.requests,
        vec![MotorRequest::Hold {
            letter: Letter::C,
            throttle_pct: 10.0,
        }]
    );
    assert!(out.start);
    assert_eq!(
        t.run,
        Some(Guided::Spin {
            letter: Letter::C,
            since: now()
        })
    );
    // Arresto in corso: si aspetta.
    let (t, out) = next(
        MotorPhase::Stopping {
            sends: 1,
            since: now(),
        },
        None,
    );
    assert!(out.requests.is_empty());
    assert_eq!(t.run, Some(Guided::Next { after: Letter::B }));
    // Un'altra fine o un avvio spento: sequenza interrotta.
    for (phase, blocked) in [
        (MotorPhase::Stopped(StopReason::GateLost), None),
        (
            MotorPhase::Stopped(StopReason::User),
            Some("Manca: Eliche tolte"),
        ),
    ] {
        let (t, out) = next(phase, blocked);
        assert!(out.requests.is_empty(), "{phase:?}");
        assert_eq!((t.run, t.outcome), (None, Some(INTERRUPTED)), "{phase:?}");
    }
    // Il motore che gira: le uscite viste si segnano, a `ANSWER_WAIT` si lascia.
    let spin_at = |ms: u64| {
        let mut t = MotorTest {
            run: Some(Guided::Spin {
                letter: Letter::B,
                since: ago(ms),
            }),
            ..MotorTest::default()
        };
        let s = running(MotorPhase::Hold { letter: Letter::B }, &[(4, 1100)]);
        let mut out = Actions::default();
        t.step(&s, Some(RUNNING), false, now(), &mut out);
        (t, out)
    };
    let (t, out) = spin_at(1000);
    assert!(out.requests.is_empty());
    assert_eq!(t.seen[1], Some((4, 1100)));
    let wait = u64::try_from(ANSWER_WAIT.as_millis()).expect("ms");
    let (t, out) = spin_at(wait);
    assert_eq!(out.requests, vec![MotorRequest::Release]);
    assert_eq!((t.run, t.outcome), (None, Some(NO_ANSWER)));
    // Un avvio non ancora visto: niente si decide.
    let mut t = MotorTest {
        run: Some(Guided::Spin {
            letter: Letter::A,
            since: now(),
        }),
        ..MotorTest::default()
    };
    let mut out = Actions::default();
    t.step(&ready(), None, true, now(), &mut out);
    assert!(t.run.is_some());
    // Visto, ma la scheda non tiene A (un rifiuto, uno STOP): interrotta.
    t.step(&ready(), None, false, now(), &mut out);
    assert_eq!((t.run, t.outcome), (None, Some(INTERRUPTED)));
}

/// STOP, un tasto o la finestra senza fuoco chiudono la sequenza anche fra un
/// motore e l'altro, quando nessun motore gira e lo STOP non partirebbe.
#[test]
fn stop_or_a_key_ends_the_sequence_between_motors() {
    let c = by_name("sequenza, fra A e B");
    let mut page = page_of(&c);
    frames(
        &c,
        &mut page,
        vec![(
            vec![Event::Key {
                key: Key::A,
                physical_key: None,
                pressed: true,
                repeat: false,
                modifiers: Modifiers::NONE,
            }],
            true,
        )],
    );
    assert_eq!(page.test.run, None);
    assert_eq!(page.test.outcome, Some(INTERRUPTED));
}

/// «Tieni premuto»: `Hold` alla pressione, niente altro finché resta premuto
/// dentro il pulsante, `Release` appena il puntatore esce dal pulsante (con il
/// bottone ancora giù); rientrare senza una pressione nuova non riparte, e il
/// rilascio dopo non manda altro.
#[test]
fn hold_runs_a_motor_only_while_pressed_inside_the_button() {
    let c = by_name("pronta");
    let at = place(&c, "Tieni premuto per far girare C");
    let mut page = page_of(&c);
    let away = at + vec2(0.0, 300.0);
    let out = frames(
        &c,
        &mut page,
        vec![
            (vec![Event::PointerMoved(at)], true),
            (vec![button(at, true)], true),
            (Vec::new(), true),
            (vec![Event::PointerMoved(away)], true),
            (vec![Event::PointerMoved(at)], true),
            (Vec::new(), true),
            (vec![button(at, false)], true),
            (Vec::new(), true),
        ],
    );
    assert_eq!(
        requests(&out),
        vec![
            MotorRequest::Hold {
                letter: Letter::C,
                throttle_pct: 10.0
            },
            MotorRequest::Release
        ]
    );
    assert!(out[1].start);
    assert_eq!(out[3].requests, vec![MotorRequest::Release]);
    assert_eq!(page.test.holding, None);
}

/// Il puntatore che esce dalla finestra (egui lo dice con `PointerGone`) con
/// il bottone ancora giù lascia il pulsante tenuto: `Release` nello stesso giro.
#[test]
fn the_pointer_leaving_the_window_releases_the_held_motor() {
    let c = by_name("pronta");
    let at = place(&c, "Tieni premuto per far girare B");
    let mut page = page_of(&c);
    let out = frames(
        &c,
        &mut page,
        vec![
            (vec![Event::PointerMoved(at)], true),
            (vec![button(at, true)], true),
            (vec![Event::PointerGone], true),
            (Vec::new(), true),
        ],
    );
    assert!(out[1].start);
    assert_eq!(out[2].requests, vec![MotorRequest::Release]);
    assert!(out[3].requests.is_empty(), "{:?}", out[3].requests);
}

/// Il «Tieni premuto» resta premuto e fermo sotto il puntatore quando, fra un
/// giro e l'altro, la prova parte: la fascia della scheda armata, la domanda
/// sul verso, il motivo dei comandi spenti e il blocco di gas e tempo
/// compaiono, ma niente sopra il pulsante cambia altezza.
#[test]
fn a_held_button_stays_put_while_the_test_rows_appear() {
    let c = by_name("pronta");
    let label = "Tieni premuto per far girare A";
    let at = place(&c, label);
    let mut page = page_of(&c);
    let held = running(MotorPhase::Hold { letter: Letter::A }, &[(1, 1100)]);
    let out = run(
        &mut page,
        vec![
            step(&c.snap, vec![Event::PointerMoved(at)], 0.1),
            step(&c.snap, vec![button(at, true)], 0.2),
            step(&held, Vec::new(), 0.3),
            step(&held, Vec::new(), 0.4),
        ],
    );
    let before = rect_of(&out[0].0, label);
    for (shot, actions) in &out[2..] {
        assert_eq!(rect_of(shot, label), before);
        assert!(
            !actions.requests.contains(&MotorRequest::Release),
            "{:?}",
            actions.requests
        );
        let texts: Vec<String> = shot.texts.iter().map(|d| d.text.clone()).collect();
        for part in [ARMED_BAND, RUNNING, LOCKED, "Il motore A gira"] {
            assert!(has(&texts, part), "«{part}» manca");
        }
    }
    assert_eq!(page.test.holding, Some(Letter::A));
}

/// Nessun avvio per sbaglio: Invio o la barra spaziatrice non premono «Avvia
/// sequenza» (neanche dopo Tab), un doppio clic parte una volta sola, e un
/// tasto nello stesso giro del clic lascia solo lo STOP.
#[test]
fn no_start_by_keyboard_double_click_or_with_a_key() {
    let c = by_name("pronta");
    let mut page = page_of(&c);
    let keys = vec![
        (vec![key(Key::Tab)], true),
        (vec![key(Key::Enter)], true),
        (vec![key(Key::Space)], true),
        (vec![key(Key::Tab), key(Key::Enter)], true),
    ];
    assert!(requests(&frames(&c, &mut page, keys))
        .iter()
        .all(|r| !is_start(r)));
    let at = place(&c, START_SEQUENCE);
    let mut page = page_of(&c);
    let double = vec![
        (vec![Event::PointerMoved(at)], true),
        (vec![button(at, true)], true),
        (vec![button(at, false)], true),
        (vec![button(at, true)], true),
        (vec![button(at, false)], true),
    ];
    let starts = requests(&frames(&c, &mut page, double))
        .iter()
        .filter(|r| is_start(r))
        .count();
    assert_eq!(starts, 1);
    let mut page = page_of(&c);
    let with_key = vec![
        (vec![Event::PointerMoved(at)], true),
        (vec![button(at, true)], true),
        (vec![button(at, false), key(Key::A)], true),
    ];
    let out = frames(&c, &mut page, with_key);
    assert_eq!(requests(&out), vec![MotorRequest::Stop]);
    assert!(!out[2].start);
}

/// Con la prova in corso un tasto e la finestra senza fuoco mandano lo STOP
/// dalla pagina, insieme al segnale di vita a ogni giro.
#[test]
fn a_key_or_the_focus_stops_the_page_test() {
    let c = by_name("sequenza, motore A");
    let mut page = page_of(&c);
    let out = frames(
        &c,
        &mut page,
        vec![
            (Vec::new(), true),
            (vec![key(Key::Escape)], true),
            (Vec::new(), false),
            (Vec::new(), false),
        ],
    );
    let all = requests(&out);
    let stops = all.iter().filter(|r| **r == MotorRequest::Stop).count();
    assert_eq!(stops, 2, "{all:?}");
    assert!(out
        .iter()
        .all(|a| a.requests.contains(&MotorRequest::KeepAlive)));
}

/// Il gas si legge in una cella fissa: la riga non cambia larghezza fra 5 e
/// 20 %.
#[test]
fn the_throttle_value_sits_in_a_fixed_cell() {
    let place_of = |pct: f32| {
        SHARED.with(|(gcs, ctx)| {
            let c = by_name("pronta");
            let t = tokens(ThemeKind::Dark);
            let mut page = page_of(&c);
            page.test.throttle_pct = pct;
            let inp = inputs(&c.snap, SIZES[1].y);
            let shot = testkit::draw(ctx, SIZES[1], ScrollStyle::solid(), |ui| {
                page.draw(ui, &t, &inp, gcs);
            });
            shot.texts
                .iter()
                .find(|d| d.text == "scelta della procedura")
                .map(|d| d.rect)
                .unwrap_or_else(|| panic!("nessuna etichetta"))
        })
    };
    assert_eq!(place_of(5.0), place_of(20.0));
}

/// Lo STOP parte alla pressione del puntatore, una volta: anche tenuto più
/// di 0,8 s (il limite del clic di egui) o spostato di 20 px prima del
/// rilascio, che non manda altro.
#[test]
fn the_stop_fires_on_the_press_even_when_held_long_or_moved() {
    let c = by_name("motore C tenuto");
    let at = place(&c, "STOP");
    for (name, release_at) in [("lunga", at), ("spostata", at + vec2(20.0, 0.0))] {
        let mut page = page_of(&c);
        let mut moved = vec![button(release_at, false)];
        if release_at != at {
            moved.insert(0, Event::PointerMoved(release_at));
        }
        let out = run(
            &mut page,
            vec![
                step(&c.snap, vec![Event::PointerMoved(at)], 0.1),
                step(&c.snap, vec![button(at, true)], 0.2),
                step(&c.snap, Vec::new(), 0.7),
                step(&c.snap, moved, 1.2),
                step(&c.snap, Vec::new(), 1.3),
            ],
        );
        let stops: Vec<usize> = out
            .iter()
            .enumerate()
            .filter(|(_, (_, a))| a.requests.contains(&MotorRequest::Stop))
            .map(|(k, _)| k)
            .collect();
        assert_eq!(stops, vec![1], "{name}");
    }
}

/// Lo STOP premuto con il puntatore nello stesso giro di una pressione su
/// «Tieni premuto» (la finestra perde il fuoco o la pagina sparisce in quel
/// giro) toglie l'avvio: solo lo STOP parte.
#[test]
fn a_stop_in_the_same_frame_as_a_hold_drops_the_start() {
    let c = by_name("pronta");
    let at = place(&c, "Tieni premuto per far girare D");
    for (focused, minimized) in [(false, false), (true, true)] {
        let mut page = page_of(&c);
        let out = run(
            &mut page,
            vec![
                step(&c.snap, vec![Event::PointerMoved(at)], 0.1),
                In {
                    focused,
                    minimized,
                    ..step(&c.snap, vec![button(at, true)], 0.2)
                },
            ],
        );
        assert_eq!(out[1].1.requests, vec![MotorRequest::Stop]);
        assert!(!out[1].1.start);
    }
}

/// La finestra ridotta a icona (`ViewportInfo::minimized`) ferma una prova:
/// la pagina non è più a schermo.
#[test]
fn a_minimized_window_stops_the_test() {
    let c = by_name("sequenza, motore A");
    let mut page = page_of(&c);
    let out = run(
        &mut page,
        vec![
            step(&c.snap, Vec::new(), 0.1),
            In {
                minimized: true,
                ..step(&c.snap, Vec::new(), 0.2)
            },
        ],
    );
    assert!(!out[0].1.requests.contains(&MotorRequest::Stop));
    assert!(out[1].1.requests.contains(&MotorRequest::Stop));
}

/// Con l'altezza visibile del corpo più bassa di quella riservata al Quad X
/// gli avvii si spengono con il loro motivo e non mandano niente.
#[test]
fn a_page_too_short_for_the_drawing_turns_the_starts_off() {
    SHARED.with(|(gcs, ctx)| {
        let c = by_name("pronta");
        let t = tokens(ThemeKind::Dark);
        let mut page = page_of(&c);
        let inp = Inputs {
            page_h: 300.0,
            ..inputs(&c.snap, SIZES[1].y)
        };
        let shot = drawn_at(&c, ctx, ThemeKind::Dark, SIZES[1], gcs, TALL_PAGE);
        assert!(!shot.texts.iter().any(|d| d.text.contains(WINDOW_TOO_SMALL)));
        // Il corpo scorre: il motivo si cerca scorrendo fino in fondo.
        let mut seen = false;
        let at = pos2(shot.area.center().x, shot.area.top() + 100.0);
        for k in 0..120 {
            let events = vec![
                Event::PointerMoved(at),
                Event::MouseWheel {
                    unit: MouseWheelUnit::Point,
                    delta: vec2(0.0, -40.0),
                    phase: TouchPhase::Move,
                    source: MouseWheelSource::Unknown,
                    modifiers: Modifiers::NONE,
                },
            ];
            let input = RawInput {
                screen_rect: Some(Rect::from_min_size(Pos2::ZERO, SIZES[1])),
                events,
                time: Some(f64::from(k) / 60.0),
                ..Default::default()
            };
            let mut output = ctx.run_ui(input, |ui| {
                CentralPanel::default()
                    .frame(Frame::NONE)
                    .show(ui, |ui| page.draw(ui, &t, &inp, gcs));
            });
            output.textures_delta.clear();
            seen |= testkit::shapes(&output.shapes)
                .texts
                .iter()
                .any(|d| d.text.contains(WINDOW_TOO_SMALL));
        }
        assert!(seen, "nessun motivo");
    });
}

/// Lasciare la pagina: lo STOP con una prova in corso o con un avvio appena
/// mandato e non ancora visto dal worker, niente a riposo; il pulsante tenuto
/// e l'avvio in attesa si dimenticano.
#[test]
fn leaving_the_page_stops_a_pending_start_and_nothing_at_rest() {
    let gcs = Gcs::start(Box::new(|| {}));
    let stop = vec![Command::Calib(CalRequest::Motor(MotorRequest::Stop))];
    let mut page = Motori::new();
    assert!(page.on_leave(&gcs).is_empty());
    page.pending = Some(None);
    page.test.holding = Some(Letter::A);
    assert_eq!(page.on_leave(&gcs), stop);
    assert_eq!(page.test.holding, None);
    assert!(page.pending.is_none());
    assert!(page.on_leave(&gcs).is_empty());
    page.busy = true;
    assert_eq!(page.on_leave(&gcs), stop);
}

/// La pagina trattiene all'armamento, senza l'avviso del guscio, solo con una
/// prova in corso o un avvio in attesa; a riposo la schermata di volo si apre
/// come da ogni altra pagina.
#[test]
fn the_page_holds_on_arm_only_while_a_test_can_run() {
    let mut page = Motori::new();
    assert!(!page.holds_on_arm());
    page.pending = Some(None);
    assert!(page.holds_on_arm());
    page.pending = None;
    page.busy = true;
    assert!(page.holds_on_arm());
}

/// `settle`: l'avvio in attesa cade quando il worker mostra una prova nuova
/// (`started_at` cambiato) o un rifiuto da dopo l'avvio; finché resta, un
/// tasto manda lo STOP anche con la vista a riposo.
#[test]
fn a_pending_start_lasts_until_the_worker_shows_or_refuses_it() {
    let rest = ready();
    let mut page = Motori::new();
    page.asked_at = Some(ago(300));
    page.pending = Some(None);
    page.settle(&rest);
    assert!(page.pending.is_some());
    let mut guard = Guard::default();
    let pending = Watch {
        key: Some(Key::A),
        start_pending: page.pending.is_some(),
        ..watch()
    };
    assert_eq!(
        guard.requests(&rest.view, pending),
        vec![MotorRequest::Stop]
    );
    let shown = running(MotorPhase::Hold { letter: Letter::A }, &[]);
    page.settle(&shown);
    assert!(page.pending.is_none());
    page.pending = Some(None);
    let mut refused = ready();
    refused.refusals = vec![Refusal {
        at: ago(100),
        error: CalError::PilotStream,
    }];
    page.settle(&refused);
    assert!(page.pending.is_none());
    // Un rifiuto di prima dell'avvio non è suo.
    page.pending = Some(None);
    refused.refusals[0].at = ago(1000);
    page.settle(&refused);
    assert!(page.pending.is_some());
}

/// I giri continui solo con un motore che può girare o un avvio in attesa.
#[test]
fn the_page_keeps_drawing_only_while_something_can_spin() {
    let mut page = Motori::new();
    let idle = view(MotorPhase::Idle);
    assert!(!page.keeps_drawing(&idle));
    assert!(!page.keeps_drawing(&view(MotorPhase::Stopped(StopReason::User))));
    assert!(page.keeps_drawing(&view(MotorPhase::Hold { letter: Letter::A })));
    let unknown = MotorView {
        spin_unknown: true,
        ..view(MotorPhase::Stopped(StopReason::LinkLost))
    };
    assert!(page.keeps_drawing(&unknown));
    page.pending = Some(None);
    assert!(page.keeps_drawing(&idle));
    // Fra un motore e l'altro della sequenza: il motore dopo parte da un giro.
    let mut page = Motori::new();
    page.test.run = Some(Guided::Next { after: Letter::A });
    assert!(page.keeps_drawing(&view(MotorPhase::Stopped(StopReason::User))));
}

/// Durante la prova, e per tutta la sequenza, il gas è bloccato (detto in
/// parole).
#[test]
fn the_throttle_is_locked_while_the_test_runs() {
    for name in ["sequenza, motore A", "sequenza, fra A e B"] {
        let t = texts(&by_name(name));
        assert!(has(&t, LOCKED), "{name}: {t:?}");
    }
    assert!(!has(&texts(&by_name("pronta")), LOCKED));
}

/// Una pressione cominciata sul corpo (una sequenza in corso) e trascinata
/// sopra lo STOP lo fa partire quando il puntatore entra, una volta: altri
/// movimenti dentro e il rilascio non mandano altro.
#[test]
fn a_press_dragged_onto_the_stop_fires_it_once() {
    let c = by_name("sequenza, motore A");
    let stop = place(&c, "STOP");
    let body = place(&c, "Motori visti dall'alto");
    let mut page = page_of(&c);
    let out = run(
        &mut page,
        vec![
            step(&c.snap, vec![Event::PointerMoved(body)], 0.1),
            step(&c.snap, vec![button(body, true)], 0.2),
            step(&c.snap, vec![Event::PointerMoved(stop)], 0.3),
            step(
                &c.snap,
                vec![Event::PointerMoved(stop + vec2(5.0, 0.0))],
                0.4,
            ),
            step(&c.snap, vec![button(stop, false)], 0.5),
            step(&c.snap, Vec::new(), 0.6),
        ],
    );
    let stops: Vec<usize> = out
        .iter()
        .enumerate()
        .filter(|(_, (_, a))| a.requests.contains(&MotorRequest::Stop))
        .map(|(k, _)| k)
        .collect();
    assert_eq!(stops, vec![2]);
}

/// Lo STOP con il puntatore parte anche con un avvio solo mandato (la vista
/// ancora a riposo).
#[test]
fn the_pointer_stop_goes_with_a_start_only_sent() {
    let mut c = by_name("pronta");
    c.snap.view.phase = MotorPhase::Idle;
    let at = place(&c, "STOP");
    let mut page = page_of(&c);
    page.pending = Some(None);
    let out = frames(
        &c,
        &mut page,
        vec![
            (vec![Event::PointerMoved(at)], true),
            (vec![button(at, true)], true),
            (vec![button(at, false)], true),
        ],
    );
    assert_eq!(requests(&out), vec![MotorRequest::Stop]);
}

/// La fascia e «armata per la prova motori» solo quando il worker dà
/// l'armamento alla prova; una scheda armata d'altro durante la prova non lo
/// dice, e la fine «armata da altri» ha la sua frase.
#[test]
fn the_page_says_armed_by_the_test_only_with_the_worker_fact() {
    let mut c = by_name("motore C tenuto");
    let t = texts(&c);
    assert!(has(&t, ARMED_BY_TEST) && has(&t, ARMED_BAND));
    c.snap.view.armed_by_test = false;
    let t = texts(&c);
    assert!(!has(&t, ARMED_BY_TEST) && !has(&t, ARMED_BAND));
    let t = texts(&case("riarmata", stopped(StopReason::RearmedByOther)));
    assert!(has(&t, REARMED_BY_OTHER));
}

/// Un «Tieni premuto» premuto in fondo alla parte visibile del corpo (che
/// scorre) non viene lasciato quando la prova parte e arma la scheda: la
/// barra dello STOP non cambia altezza, e il pulsante e il fondo della vista
/// restano dove erano.
#[test]
fn arming_does_not_release_a_hold_at_the_bottom_of_the_view() {
    let c = by_name("pronta");
    let label = "Tieni premuto per far girare A";
    let size = SIZES[0];
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let mut page = page_of(&c);
    let held = running(MotorPhase::Hold { letter: Letter::A }, &[(1, 1100)]);
    let mut time = 0.0;
    let mut frame = |page: &mut Motori, snap: &MotorSnapshot, events: Vec<Event>| {
        time += 1.0 / 60.0;
        one_frame_at(page, &ctx, step(snap, events, time), size)
    };
    let (first, _) = frame(&mut page, &c.snap, Vec::new());
    let page_bottom = first.area.top() + inputs(&c.snap, size.y).page_h;
    let view_bottom = body_bottom(&first, page_bottom);
    // Dove sta il pulsante senza scorrere: la stessa larghezza, alta senza fine.
    let start = {
        let mut whole = page_of(&c);
        let (shot, _) = one_frame_at(
            &mut whole,
            &ctx,
            step(&c.snap, Vec::new(), 0.0),
            vec2(size.x, 20_000.0),
        );
        rect_of(&shot, label)
    };
    assert!(start.bottom() > view_bottom, "il pulsante è già in vista");
    // Il corpo scorre finché il pulsante sta negli ultimi 40 px della vista.
    let over = pos2(start.center().x, view_bottom - 100.0);
    let wheel = Event::MouseWheel {
        unit: MouseWheelUnit::Point,
        delta: vec2(0.0, -(start.bottom() - (view_bottom - 15.0))),
        phase: TouchPhase::Move,
        source: MouseWheelSource::Unknown,
        modifiers: Modifiers::NONE,
    };
    frame(&mut page, &c.snap, vec![Event::PointerMoved(over)]);
    frame(&mut page, &c.snap, vec![wheel]);
    let mut shot = first;
    for _ in 0..90 {
        shot = frame(&mut page, &c.snap, Vec::new()).0;
    }
    let at = rect_of(&shot, label);
    assert!(
        at.bottom() <= view_bottom && at.bottom() >= view_bottom - 40.0,
        "{at:?} non è in fondo alla vista ({view_bottom})"
    );
    let press = pos2(at.center().x, at.bottom() - 4.0);
    frame(&mut page, &c.snap, vec![Event::PointerMoved(press)]);
    let (_, pressed) = frame(&mut page, &c.snap, vec![button(press, true)]);
    assert!(pressed.start, "{:?}", pressed.requests);
    for _ in 0..2 {
        let (shot, actions) = frame(&mut page, &held, Vec::new());
        assert!(
            !actions.requests.contains(&MotorRequest::Release),
            "{:?}",
            actions.requests
        );
        assert_eq!(rect_of(&shot, label), at);
        assert_eq!(body_bottom(&shot, page_bottom), view_bottom);
        assert!(has(
            &shot
                .texts
                .iter()
                .map(|d| d.text.clone())
                .collect::<Vec<_>>(),
            ARMED_BAND
        ));
    }
    assert_eq!(page.test.holding, Some(Letter::A));
}

/// Una pressione cominciata su «Tieni premuto» e trascinata sullo STOP: lo
/// STOP (con il rilascio del comando tenuto) una volta; tornare sul pulsante
/// con il bottone ancora giù non fa ripartire niente, e il rilascio nemmeno.
#[test]
fn a_hold_dragged_onto_the_stop_stops_once_and_does_not_restart() {
    let c = by_name("pronta");
    let label = "Tieni premuto per far girare A";
    let hold = place(&c, label);
    let stop = place(&c, "STOP");
    let held = running(MotorPhase::Hold { letter: Letter::A }, &[(1, 1100)]);
    let mut page = page_of(&c);
    let out = run(
        &mut page,
        vec![
            step(&c.snap, vec![Event::PointerMoved(hold)], 0.1),
            step(&c.snap, vec![button(hold, true)], 0.2),
            step(&held, Vec::new(), 0.3),
            step(&held, vec![Event::PointerMoved(stop)], 0.4),
            step(&held, vec![Event::PointerMoved(stop + vec2(5.0, 0.0))], 0.5),
            step(&held, vec![Event::PointerMoved(hold)], 0.6),
            step(&held, Vec::new(), 0.7),
            step(&held, vec![button(hold, false)], 0.8),
            step(&held, Vec::new(), 0.9),
        ],
    );
    let sent: Vec<(usize, MotorRequest)> = out
        .iter()
        .enumerate()
        .flat_map(|(k, (_, a))| a.requests.iter().map(move |r| (k, r.clone())))
        .filter(|(_, r)| *r != MotorRequest::KeepAlive)
        .collect();
    assert_eq!(
        sent,
        vec![
            (
                1,
                MotorRequest::Hold {
                    letter: Letter::A,
                    throttle_pct: 10.0
                }
            ),
            (3, MotorRequest::Stop),
        ],
        "{:?}",
        out.iter()
            .map(|(_, a)| a.requests.clone())
            .collect::<Vec<_>>()
    );
    assert!(out[1].1.start);
    assert!(out[3..].iter().all(|(_, a)| !a.start));
}

/// Un «Tieni premuto» tenuto che si sposta da sotto il puntatore fermo (qui lo
/// stato che passa in cima al corpo quando la pagina si abbassa, come sotto un
/// avviso o la fascia d'allarme del guscio) ferma il motore subito: il motore
/// gira solo con il bottone giù dentro il pulsante dove sta adesso. La pagina
/// dice perché, nello stato, fino al prossimo avvio; nessun `Hold` senza una
/// pressione nuova.
#[test]
fn a_held_button_moved_under_a_still_pointer_stops_and_says_why() {
    use super::safety::SHIFTED;
    let c = by_name("pronta");
    let label = "Tieni premuto per far girare A";
    let held = running(MotorPhase::Hold { letter: Letter::A }, &[(1, 1100)]);
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let tall = vec2(SIZES[0].x, 20_000.0);
    let low = vec2(
        SIZES[0].x,
        STOP_HEIGHT + 150.0 + BAR_HEIGHT + FOOTER_HEIGHT + 40.0,
    );
    let mut page = page_of(&c);
    let mut time = 0.0;
    let mut frame = |page: &mut Motori, snap: &MotorSnapshot, events: Vec<Event>, size: Vec2| {
        time += 1.0 / 60.0;
        one_frame_at(page, &ctx, step(snap, events, time), size)
    };
    let (first, _) = frame(&mut page, &c.snap, Vec::new(), tall);
    let at = rect_of(&first, label).center();
    frame(&mut page, &c.snap, vec![Event::PointerMoved(at)], tall);
    let (_, pressed) = frame(&mut page, &c.snap, vec![button(at, true)], tall);
    assert!(pressed.start);
    let (shot, _) = frame(&mut page, &held, Vec::new(), tall);
    assert!(!shot.texts.iter().any(|d| d.text == SHIFTED));
    assert!(!page.test.shifted);
    let mut requests = Vec::new();
    let mut said = false;
    for _ in 0..4 {
        let (shot, actions) = frame(&mut page, &held, Vec::new(), low);
        requests.extend(actions.requests);
        said |= shot.texts.iter().any(|d| d.text == SHIFTED);
        assert!(!actions.start);
    }
    assert_eq!(
        requests
            .iter()
            .filter(|r| **r != MotorRequest::KeepAlive)
            .collect::<Vec<_>>(),
        vec![&MotorRequest::Release],
        "{requests:?}"
    );
    assert_eq!(page.test.holding, None);
    assert!(said, "la frase non si vede");
    // Resta, e un bottone ancora giù non fa ripartire il motore.
    for _ in 0..3 {
        let (shot, actions) = frame(&mut page, &c.snap, Vec::new(), low);
        assert!(shot.texts.iter().any(|d| d.text == SHIFTED));
        assert!(!actions.start);
        assert!(!actions
            .requests
            .iter()
            .any(|r| matches!(r, MotorRequest::Hold { .. })));
    }
    // Fino al prossimo avvio: una pressione nuova la toglie.
    frame(&mut page, &c.snap, vec![button(at, false)], tall);
    let (first, _) = frame(&mut page, &c.snap, Vec::new(), tall);
    let at = rect_of(&first, label).center();
    frame(&mut page, &c.snap, vec![Event::PointerMoved(at)], tall);
    let (_, pressed) = frame(&mut page, &c.snap, vec![button(at, true)], tall);
    assert!(pressed.start);
    let (shot, _) = frame(&mut page, &held, Vec::new(), tall);
    assert!(!shot.texts.iter().any(|d| d.text == SHIFTED));
}

/// La pagina più bassa della barra dello STOP (la fascia del joypad può
/// prendere fino al 60 % della finestra): niente si disegna sopra o fuori
/// dalla pagina, lo STOP sta intero in fondo, lo stato passa nel corpo che
/// scorre, e una pressione sullo STOP lo manda. I testi tagliati dalla vista
/// del corpo che scorre sono lo scorrimento; tutti gli altri sono interi e
/// passano `testkit::check`.
#[test]
fn a_page_lower_than_the_stop_bar_draws_nothing_outside_it() {
    let c = by_name("motore C tenuto");
    // Le pressioni in un contesto loro, con il tempo di egui che va avanti.
    let pointer = testkit::context(ThemeKind::Dark, 1.0);
    let mut time = 0.0;
    SHARED.with(|(gcs, ctx)| {
        for window in &SIZES[..2] {
            for extra in [40.0, 150.0] {
                let page_h = STOP_HEIGHT + extra;
                let name = format!("{}×{}, pagina alta {page_h}", window.x, window.y);
                let t = tokens(ThemeKind::Dark);
                let inp = Inputs {
                    page_h,
                    ..inputs(&c.snap, window.y)
                };
                let size = vec2(window.x, page_h + BAR_HEIGHT + FOOTER_HEIGHT + 40.0);
                let mut still = page_of(&c);
                let shot = testkit::draw_fixed(ctx, size, testkit::Chrome::PAGES, |ui| {
                    still.draw(ui, &t, &inp, gcs);
                });
                let area =
                    Rect::from_min_size(shot.area.left_top(), vec2(shot.area.width(), page_h));
                let stop = stop_frame(&shot, &name);
                assert!(
                    area.contains_rect(stop),
                    "{name}: lo STOP {stop:?} fuori da {area:?}"
                );
                assert_eq!(
                    stop.bottom(),
                    area.bottom(),
                    "{name}: lo STOP non è in fondo"
                );
                for d in &shot.texts {
                    let seen = d.rect.intersect(d.clip);
                    assert!(
                        !seen.is_positive() || area.expand(0.5).contains_rect(seen),
                        "{name}: «{}» si vede fuori dalla pagina ({seen:?})",
                        d.text
                    );
                    // Tagliato solo dalla vista del corpo che scorre, sopra lo STOP.
                    let cut = !d.clip.expand(0.5).contains_rect(d.rect);
                    assert!(
                        !cut || (d.clip.top() >= area.top() - 0.5
                            && d.clip.bottom() <= stop.top() + 0.5),
                        "{name}: «{}» è tagliato fuori dalla vista del corpo ({:?} in {:?})",
                        d.text,
                        d.rect,
                        d.clip
                    );
                }
                // Le regole sui testi interi, fra loro, e sulle forme sopra il fondo
                // della vista del corpo: sotto ci sono la barra (lo STOP, provato
                // sopra) e le forme del corpo nascoste dal ritaglio, che i rilievi
                // del testkit non distinguono.
                let page_clip = shot
                    .texts
                    .iter()
                    .map(|d| d.clip.height())
                    .fold(0.0, f32::max);
                let view_bottom = shot
                    .texts
                    .iter()
                    .filter(|d| d.clip.height() < page_clip - 0.5)
                    .map(|d| d.clip.bottom())
                    .fold(f32::NEG_INFINITY, f32::max)
                    .max(area.top());
                let above = |r: &Rect| r.bottom() <= view_bottom + 0.5;
                let whole = testkit::Shot {
                    texts: shot
                        .texts
                        .iter()
                        .filter(|d| d.clip.expand(0.5).contains_rect(d.rect))
                        .cloned()
                        .collect(),
                    frames: shot.frames.iter().copied().filter(above).collect(),
                    lines: shot
                        .lines
                        .iter()
                        .copied()
                        .filter(|[p, q]| above(&Rect::from_two_pos(*p, *q)))
                        .collect(),
                    icons: shot.icons.iter().copied().filter(above).collect(),
                    open: shot.open.iter().copied().filter(above).collect(),
                    area: shot.area,
                    height: shot.height,
                };
                testkit::check(&whole, &name);
                // Una pressione sullo STOP, con la pagina della stessa misura.
                let size = vec2(area.width(), size.y);
                let mut page = page_of(&c);
                time += 0.1;
                let (first, _) =
                    one_frame_at(&mut page, &pointer, step(&c.snap, Vec::new(), time), size);
                let at = stop_frame(&first, &name).center();
                let mut sent = Vec::new();
                for events in [
                    vec![Event::PointerMoved(at)],
                    vec![button(at, true)],
                    vec![button(at, false)],
                ] {
                    time += 0.1;
                    let (_, a) =
                        one_frame_at(&mut page, &pointer, step(&c.snap, events, time), size);
                    sent.extend(a.requests);
                }
                assert!(sent.contains(&MotorRequest::Stop), "{name}: {sent:?}");
            }
        }
    });
}

// ---- La disposizione ----

/// Lo STOP disegnato in `shot`: il rettangolo del suo pulsante.
fn stop_frame(shot: &testkit::Shot, name: &str) -> Rect {
    let stop = shot
        .texts
        .iter()
        .find(|d| d.text == "STOP")
        .unwrap_or_else(|| panic!("{name}: niente STOP"));
    *shot
        .frames
        .iter()
        .find(|f| f.contains_rect(stop.rect) && (f.height() - 48.0).abs() < 0.5)
        .unwrap_or_else(|| panic!("{name}: niente pulsante dello STOP"))
}

/// La pagina intera in ogni stato di `cases`, alle finestre date, con le regole
/// di `testkit::check`; lo STOP in fondo (la barra sotto il corpo). Poi la
/// pagina alta quanto la finestra, che scorre: mai la frase della finestra
/// troppo piccola (le prove possono partire a ogni misura), e lo STOP e il
/// fondo della parte visibile del corpo nello stesso posto in ogni stato (la
/// barra ha un'altezza sola).
fn sweep(kinds: &[ThemeKind], scales: &[f32], sizes: &[Vec2]) {
    let gcs = Gcs::start(Box::new(|| {}));
    let all = cases();
    for &kind in kinds {
        for &ppp in scales {
            // Un contesto per tema e scala.
            let ctx = testkit::context(kind, ppp);
            for &size in sizes {
                let mut fixed = None;
                for c in &all {
                    let shot = drawn(c, &ctx, kind, size, &gcs);
                    let name = testkit::case(size, kind, ppp, &c.name);
                    testkit::check(&shot, &name);
                    let button = stop_frame(&shot, &name);
                    assert!(
                        shot.texts
                            .iter()
                            .all(|d| d.rect.bottom() <= button.bottom() + 0.5),
                        "{name}: un testo sotto lo STOP {button:?}"
                    );
                    let page_h = inputs(&c.snap, size.y).page_h;
                    let real = drawn_at(c, &ctx, kind, size, &gcs, page_h);
                    // Il disegno ha la sua altezza (la frase della finestra troppo
                    // piccola può stare sotto la vista, dove egui non la dipinge).
                    assert!(
                        fits_at(c, &ctx, kind, size, &gcs, page_h),
                        "{name}: finestra troppo piccola"
                    );
                    let place = (
                        stop_frame(&real, &name),
                        body_bottom(&real, real.area.top() + page_h),
                    );
                    let first = *fixed.get_or_insert(place);
                    assert_eq!(place, first, "{name}: la barra cambia altezza");
                }
            }
        }
    }
}

/// Ogni stato alla finestra minima (1000×640), nel tema chiaro al 100 %. La
/// spazzata completa è `every_motor_state_in_every_theme_and_scale`.
#[test]
fn every_motor_state_is_clean() {
    sweep(&[ThemeKind::Light], &[1.0], &SIZES[..1]);
}

#[test]
#[ignore = "spazzata completa: la lancia il coordinatore all'unione"]
fn every_motor_state_in_every_theme_and_scale() {
    sweep(
        &[ThemeKind::Dark, ThemeKind::Light],
        &testkit::SCALES,
        &SIZES,
    );
}

#[path = "esc_tests.rs"]
mod esc;
