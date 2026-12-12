//! Le prove del livello e dei giroscopi: i testi di ogni stato, quello che
//! blocca e quello che consiglia, e la disposizione dell'intera pagina.

use std::time::SystemTime;

use eframe::egui::style::ScrollStyle;
use eframe::egui::{vec2, CentralPanel, Event, Frame, PointerButton, Pos2, RawInput, Rect, Vec2};
use gc_core::checks::PieceStatus;
use gc_core::link::Gcs;
use gc_core::params::meta::MetaDb;
use gc_core::vehicle::StatusText;

use crate::calib_ui::BoardState;

use super::super::{page_need, Accelerometri, Inputs};
use super::*;
use crate::shell::{BAR_HEIGHT, FOOTER_HEIGHT};
use crate::testkit::{self, SIZES};
use crate::theme::{tokens, ThemeKind};

/// L'istante in cui le prove disegnano: uno solo per tutto il processo, così
/// i secondi che mancano non dipendono dalla velocità della macchina.
fn now() -> Instant {
    static NOW: std::sync::OnceLock<Instant> = std::sync::OnceLock::new();
    *NOW.get_or_init(Instant::now)
}

/// `ms` prima dell'istante in cui si disegna.
fn ago(ms: u64) -> Instant {
    now()
        .checked_sub(Duration::from_millis(ms))
        .unwrap_or_else(now)
}

fn imu_at(at_ms: u64, gyro_dps: [f32; 3], acc_g: [f32; 3]) -> Imu {
    Imu {
        at_ms,
        acc_g,
        gyro_dps,
        temp_c: Some(38.6),
    }
}

/// Una scheda collegata, disarmata, con le eliche tolte, in piano, senza
/// nessuna procedura in corso e con la livella già controllata.
fn board() -> AccelSnapshot {
    let sample = imu_at(60_000, [0.3, -0.2, 0.1], [0.0, 0.0, -1.0]);
    AccelSnapshot {
        board: BoardState {
            connected: true,
            identity_confirmed: true,
            heartbeat_age: Some(Duration::from_millis(400)),
            armed: Some(false),
            writes_open: Some(false),
            props_removed: true,
            ..BoardState::default()
        },
        imu_hz: [Some(25.0), Some(25.0)],
        imu: [Some(sample); 2],
        ahrs_orientation: Some(4.0),
        ins_trim_option: Some(1.0),
        accel: AccelView {
            level_checked: true,
            ..AccelView::default()
        },
        ..AccelSnapshot::default()
    }
}

/// La scheda con il piano inclinato di `roll` e `pitch` gradi, la gravità
/// com'è misurata (la formula del trim del firmware, al contrario).
fn tilted_axes(roll: f64, pitch: f64) -> AccelSnapshot {
    let (r, p) = (roll.to_radians(), pitch.to_radians());
    let acc = [
        p.sin() as f32,
        -(r.sin() * p.cos()) as f32,
        -(r.cos() * p.cos()) as f32,
    ];
    AccelSnapshot {
        imu: [Some(imu_at(60_000, [0.3, -0.2, 0.1], acc)); 2],
        ..board()
    }
}

/// La scheda con il piano inclinato di `deg` gradi in beccheggio.
fn tilted(deg: f64) -> AccelSnapshot {
    tilted_axes(0.0, deg)
}

/// 60 campioni a 25 Hz (1,5 s), con il giroscopio dato da `gyro(k)`.
fn level_with(gyro: impl Fn(u64) -> [f32; 3]) -> Level {
    let mut l = Level::default();
    for k in 0..60u64 {
        let m = imu_at(10_000 + k * 40, gyro(k), [0.0, 0.0, -1.0]);
        l.feed(Some([Some(m); 2]));
    }
    l
}

fn still() -> Level {
    level_with(|_| [0.3, -0.2, 0.1])
}

fn shaking() -> Level {
    level_with(|k| [if k % 2 == 0 { 40.0 } else { -40.0 }, 0.0, 0.0])
}

/// Due andamenti di 125 s con la temperatura ferma, o che sale di
/// `rate_c_per_s` gradi al secondo.
fn thermal(rate_c_per_s: f32) -> [ThermalTrend; 2] {
    let mut t = [ThermalTrend::new(), ThermalTrend::new()];
    for s in 0..=125u64 {
        for trend in &mut t {
            trend.push(s * 1000, 30.0 + rate_c_per_s * s as f32);
        }
    }
    t
}

fn status(text: &str) -> StatusText {
    let at = SystemTime::now();
    StatusText {
        at,
        first_at: at,
        count: 1,
        arrived: Instant::now(),
        board_ms: None,
        severity: 6,
        text: text.to_string(),
    }
}

/// Uno stato della pagina: la copia della scheda, il movimento, la
/// temperatura e l'ultima richiesta.
struct Case {
    name: String,
    snap: AccelSnapshot,
    level: Level,
    thermal: [ThermalTrend; 2],
    asked: Asked,
}

fn case(name: &str, snap: AccelSnapshot) -> Case {
    Case {
        name: name.to_string(),
        snap,
        level: still(),
        thermal: thermal(0.0),
        asked: Asked::Accel,
    }
}

fn with_refusal(name: &str, asked: Asked, error: CalError, since_ms: u64) -> Case {
    let mut c = case(name, board());
    c.snap.refusals = vec![Refusal {
        at: ago(since_ms),
        error,
    }];
    c.asked = asked;
    c
}

fn finished(name: &str, ran: Ran, outcome: AccelOutcome, texts: &[&str]) -> Case {
    finished_after(name, ran, outcome, texts, 5000)
}

/// Come `finished`, con la procedura partita `ms` fa.
fn finished_after(name: &str, ran: Ran, outcome: AccelOutcome, texts: &[&str], ms: u64) -> Case {
    let mut c = case(name, board());
    let since = ago(ms);
    c.level.see(&match ran {
        Ran::Gyro => AccelPhase::Gyro { since },
        _ => AccelPhase::Level { since },
    });
    c.snap.accel.phase = AccelPhase::Finished(outcome);
    c.snap.accel.finished_at = Some(ago(300));
    c.snap.texts = texts.iter().map(|t| status(t)).collect();
    c
}

fn running(name: &str, phase: AccelPhase) -> Case {
    let mut c = case(name, board());
    c.snap.accel.phase = phase;
    c
}

/// Senza collegamento: nessun valore della scheda.
fn offline(accel: AccelView) -> AccelSnapshot {
    AccelSnapshot {
        accel,
        ..AccelSnapshot::default()
    }
}

const TRIM: &str = "Trim OK: roll=1.00 pitch=-2.00 yaw=0.00";
const OVER: &str = "trim over maximum of 10 degrees";

fn level_result(result: MavResult, trim_deg: Option<(f32, f32)>) -> AccelOutcome {
    AccelOutcome::Level { result, trim_deg }
}

/// Ogni stato delle due procedure: ogni condizione che blocca, ogni
/// consiglio, ogni PreArm, ogni rifiuto, il "Fermo", ogni esito.
fn cases() -> Vec<Case> {
    let accepted = MavResult::MAV_RESULT_ACCEPTED;
    let failed = MavResult::MAV_RESULT_FAILED;
    let rejected = MavResult::MAV_RESULT_TEMPORARILY_REJECTED;
    let mut v = vec![case("tutto in regola", board())];
    v.push(case("senza collegamento", offline(board().accel)));
    let with = |name: &str, snap: AccelSnapshot| case(name, snap);
    v.push(with(
        "identità da confermare",
        AccelSnapshot {
            board: BoardState {
                identity_confirmed: false,
                ..board().board
            },
            ..board()
        },
    ));
    v.push(with(
        "armato",
        AccelSnapshot {
            board: BoardState {
                armed: Some(true),
                ..board().board
            },
            ..board()
        },
    ));
    v.push(with(
        "heartbeat vecchio",
        AccelSnapshot {
            board: BoardState {
                heartbeat_age: Some(Duration::from_secs(3)),
                ..board().board
            },
            ..board()
        },
    ));
    v.push(with(
        "eliche non confermate",
        AccelSnapshot {
            board: BoardState {
                props_removed: false,
                ..board().board
            },
            ..board()
        },
    ));
    v.push(with(
        "scrittura aperta",
        AccelSnapshot {
            board: BoardState {
                writes_open: Some(true),
                ..board().board
            },
            ..board()
        },
    ));
    v.push(with(
        "bussola in corso",
        AccelSnapshot {
            other_busy: Some(Flow::Mag),
            ..board()
        },
    ));
    v.push(with(
        "rapporto della bussola in attesa",
        AccelSnapshot {
            board: BoardState {
                mag_report: true,
                ..board().board
            },
            other_busy: Some(Flow::MagReport),
            ..board()
        },
    ));
    v.push(with(
        "prova dei motori",
        AccelSnapshot {
            other_busy: Some(Flow::Motors),
            ..board()
        },
    ));
    v.push(with(
        "joypad attivo",
        AccelSnapshot {
            board: BoardState {
                interlock: gc_core::calib::Interlock {
                    pilot_stream: true,
                    calib_busy: false,
                },
                ..board().board
            },
            ..board()
        },
    ));
    let mut moving = case("drone in movimento", board());
    moving.level = shaking();
    v.push(moving);
    let mut filling = case("movimento non ancora noto", board());
    filling.level = Level::default();
    v.push(filling);
    let mut blind = with(
        "senza dati delle IMU",
        AccelSnapshot {
            imu: [None; 2],
            ..board()
        },
    );
    blind.level = Level::default();
    v.push(blind);
    v.push(with("piano inclinato di 8°", tilted(8.0)));
    v.push(with("piano inclinato di 12°", tilted(12.0)));
    v.push(with("piano a 8° e 8°", tilted_axes(8.0, 8.0)));
    v.push(with("piano a 12° in rollio", tilted_axes(-12.0, 3.0)));
    v.push(with(
        "livella non confermata",
        AccelSnapshot {
            accel: AccelView::default(),
            ..board()
        },
    ));
    v.push(with(
        "orientamento sbagliato",
        AccelSnapshot {
            ahrs_orientation: Some(0.0),
            ..board()
        },
    ));
    v.push(with(
        "orientamento non letto",
        AccelSnapshot {
            ahrs_orientation: None,
            ins_trim_option: None,
            ..board()
        },
    ));
    let mut warm = case("temperatura che si muove", board());
    warm.thermal = thermal(0.05);
    v.push(warm);
    for (name, prearm) in [
        (
            "PreArm giroscopi non calibrati",
            vec!["PreArm: Gyros not calibrated"],
        ),
        (
            "PreArm giroscopi incoerenti",
            vec!["PreArm: Gyros inconsistent"],
        ),
        (
            "PreArm giroscopi e riavvio",
            vec![
                "PreArm: Gyros not calibrated",
                "PreArm: Accels calibrated requires reboot",
            ],
        ),
    ] {
        let mut c = case(name, board());
        c.snap.prearm = prearm.iter().map(|t| t.to_string()).collect();
        v.push(c);
    }
    v.push(with_refusal(
        "rifiuto: troppo presto dopo un livello",
        Asked::Level,
        CalError::TooSoon { wait_ms: 3000 },
        100,
    ));
    v.push(with_refusal(
        "rifiuto: attesa finita",
        Asked::Level,
        CalError::TooSoon { wait_ms: 3000 },
        3500,
    ));
    v.push(with_refusal(
        "rifiuto: trim delle sei pose in arrivo",
        Asked::Level,
        CalError::TrimPending { wait_ms: 2000 },
        100,
    ));
    v.push(with_refusal(
        "rifiuto: livella non controllata",
        Asked::Level,
        CalError::LevelNotChecked,
        100,
    ));
    v.push(with_refusal(
        "rifiuto: risposta in ritardo",
        Asked::Gyro,
        CalError::LateAckWindow { wait_ms: 3000 },
        100,
    ));
    v.push(with_refusal(
        "rifiuto: drone armato",
        Asked::Gyro,
        CalError::Armed,
        100,
    ));
    v.push(with_refusal(
        "rifiuto: scheda non confermata",
        Asked::Level,
        CalError::BoardUnconfirmed,
        100,
    ));
    v.push(running(
        "livello in corso",
        AccelPhase::Level { since: ago(4200) },
    ));
    v.push(running(
        "giroscopi in corso",
        AccelPhase::Gyro { since: ago(12_000) },
    ));
    let mut lost = running(
        "giroscopi in corso senza collegamento",
        AccelPhase::Gyro { since: ago(9000) },
    );
    lost.snap = offline(lost.snap.accel);
    v.push(lost);
    v.push(finished(
        "livello riuscito",
        Ran::Level,
        level_result(accepted, Some((1.0, -2.0))),
        &[TRIM],
    ));
    v.push(finished(
        "livello riuscito senza testo",
        Ran::Level,
        level_result(accepted, None),
        &[],
    ));
    v.push(finished(
        "livello fallito, trim oltre 10°",
        Ran::Level,
        level_result(failed, None),
        &[OVER],
    ));
    v.push(finished(
        "livello fallito senza testo",
        Ran::Level,
        level_result(failed, None),
        &[],
    ));
    v.push(finished(
        "livello rifiutato dalla scheda",
        Ran::Level,
        level_result(rejected, None),
        &[],
    ));
    v.push(finished(
        "livello rifiutato con altro risultato",
        Ran::Level,
        level_result(MavResult::MAV_RESULT_DENIED, None),
        &[],
    ));
    v.push(finished(
        "giroscopi riusciti",
        Ran::Gyro,
        AccelOutcome::Gyro(accepted),
        &[],
    ));
    v.push(finished(
        "giroscopi falliti",
        Ran::Gyro,
        AccelOutcome::Gyro(failed),
        &[],
    ));
    v.push(finished_after(
        "giroscopi falliti dopo 36 s",
        Ran::Gyro,
        AccelOutcome::Gyro(failed),
        &[],
        36_000,
    ));
    v.push(finished_after(
        "livello fallito dopo 36 s senza testo",
        Ran::Level,
        level_result(failed, None),
        &[],
        36_000,
    ));
    v.push(finished(
        "giroscopi rifiutati",
        Ran::Gyro,
        AccelOutcome::Gyro(rejected),
        &[],
    ));
    v.push(finished(
        "livello senza risposta",
        Ran::Level,
        AccelOutcome::NoAck,
        &[],
    ));
    v.push(finished(
        "giroscopi senza risposta",
        Ran::Gyro,
        AccelOutcome::NoAck,
        &[],
    ));
    v.extend(everything_at_once());
    v.push(finished(
        "livello interrotto dal riavvio",
        Ran::Level,
        AccelOutcome::Interrupted(InterruptCause::BoardRestart),
        &[],
    ));
    v.push(finished(
        "giroscopi interrotti dal riavvio",
        Ran::Gyro,
        AccelOutcome::Interrupted(InterruptCause::BoardRestart),
        &[],
    ));
    v
}

/// Il caso peggiore per l'altezza: PreArm dei giroscopi, temperatura che si
/// muove, piano storto che consiglia, un rifiuto che non è un'attesa e un
/// esito con la sua spiegazione, tutti insieme, per ognuna delle due
/// procedure.
fn everything_at_once() -> Vec<Case> {
    let failed = MavResult::MAV_RESULT_FAILED;
    let mut level = finished_after(
        "tutto insieme: livello",
        Ran::Level,
        level_result(failed, None),
        &[OVER],
        36_000,
    );
    level.snap.imu = tilted(8.0).imu;
    level.asked = Asked::Level;
    level.snap.refusals = vec![Refusal {
        at: ago(100),
        error: CalError::LevelNotChecked,
    }];
    let mut gyro = finished_after(
        "tutto insieme: giroscopi",
        Ran::Gyro,
        AccelOutcome::Gyro(failed),
        &[],
        36_000,
    );
    gyro.asked = Asked::Gyro;
    gyro.snap.refusals = vec![Refusal {
        at: ago(100),
        error: CalError::Armed,
    }];
    for c in [&mut level, &mut gyro] {
        c.thermal = thermal(0.05);
        c.snap.prearm = vec![
            "PreArm: Gyros not calibrated".to_string(),
            "PreArm: Accels calibrated requires reboot".to_string(),
        ];
    }
    vec![level, gyro]
}

fn inputs(snap: &AccelSnapshot, size_y: f32) -> Inputs<'_> {
    Inputs {
        snap,
        recommended_orientation: Some(4.0),
        need: page_need(snap, Some(PieceStatus::Todo)),
        sim: false,
        now: now(),
        viewport_h: size_y - BAR_HEIGHT - FOOTER_HEIGHT - 40.0,
        meta: MetaDb::embedded(),
    }
}

fn page_of(c: &Case) -> Accelerometri {
    let mut page = Accelerometri::new();
    page.thermal = c.thermal.clone();
    page.level = c.level.clone();
    page.level.asked = c.asked;
    // La fase di cui parlano i rifiuti è già quella disegnata.
    page.phase = Some(super::super::phase_key(&c.snap.accel));
    page.since = Some(ago(2000));
    page
}

/// La pagina intera nello stato `c`, nel contesto `ctx` (che ha i caratteri
/// già caricati: crearlo costa quasi quanto disegnare).
fn drawn(
    c: &Case,
    ctx: &eframe::egui::Context,
    kind: ThemeKind,
    size: Vec2,
    gcs: &Gcs,
) -> testkit::Shot {
    let t = tokens(kind);
    let mut page = page_of(c);
    let inp = inputs(&c.snap, size.y);
    testkit::draw(ctx, size, ScrollStyle::solid(), |ui| {
        page.draw(ui, &t, &inp, gcs);
    })
}

thread_local! {
    /// Il collegamento e il contesto scuro al 100 % di questo filo di prova:
    /// `texts` e `press` li riusano invece di avviare un worker e caricare i
    /// caratteri a ogni disegno.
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

/// Preme il testo `label` della pagina nello stato `c` e dà le richieste che
/// ne sono partite.
fn press(c: &Case, label: &str) -> Vec<CalRequest> {
    // Un contesto suo: il puntatore resta dove ha premuto.
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    SHARED.with(|(gcs, _)| press_in(c, label, &ctx, gcs))
}

fn press_in(c: &Case, label: &str, ctx: &eframe::egui::Context, gcs: &Gcs) -> Vec<CalRequest> {
    let t = tokens(ThemeKind::Dark);
    let size = SIZES[1];
    let mut page = page_of(c);
    let frame = |page: &mut Accelerometri, events: Vec<Event>| {
        let inp = inputs(&c.snap, size.y);
        let input = RawInput {
            screen_rect: Some(Rect::from_min_size(Pos2::ZERO, vec2(size.x, 20_000.0))),
            events,
            ..Default::default()
        };
        let mut actions = Actions::default();
        let mut output = ctx.run_ui(input, |ui| {
            CentralPanel::default()
                .frame(Frame::NONE)
                .show(ui, |ui| actions = page.draw(ui, &t, &inp, gcs));
        });
        output.textures_delta.clear();
        (testkit::shapes(&output.shapes).texts, actions)
    };
    frame(&mut page, Vec::new());
    let (found, _) = frame(&mut page, Vec::new());
    let at = found
        .iter()
        .find(|d| d.text == label)
        .unwrap_or_else(|| panic!("\"{label}\" non disegnato"))
        .rect
        .center();
    let button = |pressed| Event::PointerButton {
        pos: at,
        button: PointerButton::Primary,
        pressed,
        modifiers: Default::default(),
    };
    [
        vec![Event::PointerMoved(at)],
        vec![button(true)],
        vec![button(false)],
        Vec::new(),
    ]
    .into_iter()
    .flat_map(|events| frame(&mut page, events).1.requests)
    .collect()
}

// ---- Le prove della consegna ----

#[test]
fn level_shows_the_worker_refusal() {
    let c = by_name("rifiuto: troppo presto dopo un livello");
    let t = texts(&c);
    let sentence = "La scheda rifiuta il livello per 5 s dopo un altro livello e dopo \
                    l'accensione: aspetta ancora 3 s";
    // Il pulsante dice quanto manca, una volta sola.
    assert_eq!(
        t.iter().filter(|d| d.contains(sentence)).count(),
        1,
        "{t:?}"
    );
    assert!(!has(&t, "Rifiutato"), "{t:?}");
    // E non parte finché manca.
    assert!(press(&c, LEVEL_BUTTON).is_empty());
    // Passata l'attesa il pulsante è di nuovo acceso e il rifiuto tace.
    let over = by_name("rifiuto: attesa finita");
    let t = texts(&over);
    assert!(!has(&t, "aspetta ancora"), "{t:?}");
    assert_eq!(
        press(&over, LEVEL_BUTTON),
        vec![CalRequest::Accel(AccelRequest::StartLevel)]
    );
}

#[test]
fn gyro_panel_is_offered_by_prearm() {
    let y_of = |c: &Case, text: &str| {
        SHARED.with(|(gcs, ctx)| {
            drawn(c, ctx, ThemeKind::Dark, SIZES[1], gcs)
                .texts
                .into_iter()
                .find(|d| d.text == text)
                .unwrap_or_else(|| panic!("«{text}» non disegnato"))
                .rect
                .top()
        })
    };
    let quiet = by_name("tutto in regola");
    assert!(!has(&texts(&quiet), "Dalla scheda: PreArm: Gyros"));
    assert!(y_of(&quiet, "Livello") < y_of(&quiet, "Giroscopi"));
    for (name, prearm) in [
        (
            "PreArm giroscopi non calibrati",
            "PreArm: Gyros not calibrated",
        ),
        ("PreArm giroscopi incoerenti", "PreArm: Gyros inconsistent"),
        ("PreArm giroscopi e riavvio", "PreArm: Gyros not calibrated"),
    ] {
        let c = by_name(name);
        let t = texts(&c);
        assert!(has(&t, &format!("Dalla scheda: {prearm}")), "{name}: {t:?}");
        assert!(has(&t, "La scheda chiede la calibrazione dei giroscopi"));
        assert!(y_of(&c, "Giroscopi") < y_of(&c, "Livello"), "{name}");
    }
    // Un PreArm che non riguarda i giroscopi non li mette in evidenza.
    let mut other = case("altro PreArm", board());
    other.snap.prearm = vec!["PreArm: Accels calibrated requires reboot".to_string()];
    assert!(!has(
        &texts(&other),
        "La scheda chiede la calibrazione dei giroscopi"
    ));
}

// ---- Quello che blocca e quello che consiglia ----

#[test]
fn only_what_makes_the_result_wrong_blocks() {
    // (stato, inizio della condizione che manca, blocca anche i giroscopi)
    for (name, label, gyro_too) in [
        ("senza collegamento", "Collegamento con la scheda", true),
        (
            "identità da confermare",
            "Identità della scheda confermata",
            true,
        ),
        ("armato", "Drone disarmato", true),
        ("heartbeat vecchio", "Collegamento con la scheda", true),
        ("eliche non confermate", "Eliche tolte", true),
        ("joypad attivo", "Joypad fermo", true),
        (
            "scrittura aperta",
            "Nessuna scrittura dei parametri aperta",
            true,
        ),
        ("drone in movimento", "Drone fermo", true),
        ("movimento non ancora noto", "Drone fermo", true),
        ("senza dati delle IMU", "Drone fermo", true),
        ("piano inclinato di 12°", "Piano in bolla", false),
        (
            "livella non confermata",
            "Piano controllato con la livella",
            false,
        ),
        ("orientamento sbagliato", "AHRS_ORIENTATION", false),
    ] {
        let c = by_name(name);
        let t = texts(&c);
        let manca: Vec<&String> = t.iter().filter(|d| d.starts_with("Manca: ")).collect();
        assert!(
            manca
                .iter()
                .any(|d| d.starts_with(&format!("Manca: {label}"))),
            "{name}: {manca:?}"
        );
        assert_eq!(
            press(&c, GYRO_BUTTON).is_empty(),
            gyro_too,
            "{name}: giroscopi"
        );
        assert!(press(&c, LEVEL_BUTTON).is_empty(), "{name}: livello");
    }
    // Un'altra procedura in corso blocca con la sua frase.
    for (name, flow) in [
        ("bussola in corso", Flow::Mag),
        ("rapporto della bussola in attesa", Flow::MagReport),
        ("prova dei motori", Flow::Motors),
    ] {
        let c = by_name(name);
        let t = texts(&c);
        assert!(has(&t, &CalError::Busy(flow).to_string()), "{name}: {t:?}");
        assert!(press(&c, LEVEL_BUTTON).is_empty(), "{name}: livello");
        assert!(press(&c, GYRO_BUTTON).is_empty(), "{name}: giroscopi");
    }
    // Tutto in regola: partono tutti e due, con la richiesta giusta.
    let ok = by_name("tutto in regola");
    assert_eq!(
        press(&ok, LEVEL_BUTTON),
        vec![CalRequest::Accel(AccelRequest::StartLevel)]
    );
    assert_eq!(
        press(&ok, GYRO_BUTTON),
        vec![CalRequest::Accel(AccelRequest::StartGyro)]
    );
    assert!(!has(&texts(&ok), "Manca:"));
}

#[test]
fn the_temperature_is_advice_not_a_block() {
    let warm = by_name("temperatura che si muove");
    let t = texts(&warm);
    assert!(!has(&t, "Manca:"), "{t:?}");
    // La frase di consiglio sta sotto ognuno dei due pulsanti.
    assert_eq!(
        t.iter().filter(|d| *d == GYRO_THERMAL_COST).count(),
        2,
        "{t:?}"
    );
    assert!(has(&t, "consigliato aspettare"));
    assert_eq!(
        press(&warm, GYRO_BUTTON),
        vec![CalRequest::Accel(AccelRequest::StartGyro)]
    );
    assert_eq!(
        press(&warm, LEVEL_BUTTON),
        vec![CalRequest::Accel(AccelRequest::StartLevel)]
    );
    assert!(!has(&texts(&by_name("tutto in regola")), GYRO_THERMAL_COST));
}

#[test]
fn a_tilt_the_board_accepts_is_advice_in_words_not_a_block() {
    // 8°: sopra la tolleranza delle pose (5°) ma sotto i 10° del firmware.
    let c = by_name("piano inclinato di 8°");
    let t = texts(&c);
    assert!(!has(&t, "Manca:"), "{t:?}");
    assert!(has(&t, "CONSIGLIO"), "{t:?}");
    assert!(
        has(&t, "controlla il montaggio della FC"),
        "il consiglio si dice a parole: {t:?}"
    );
    assert_eq!(
        press(&c, LEVEL_BUTTON),
        vec![CalRequest::Accel(AccelRequest::StartLevel)]
    );
    // Oltre i 10° la scheda rifiuta di sicuro: blocca.
    let t = texts(&by_name("piano inclinato di 12°"));
    assert!(has(&t, "Manca: Piano in bolla"), "{t:?}");
    assert!(!has(&t, "controlla il montaggio della FC"), "{t:?}");
}

#[test]
fn the_spirit_level_box_is_not_a_request_the_worker_refuses() {
    let c = by_name("livella non confermata");
    assert_eq!(
        press(&c, SPIRIT_LEVEL),
        vec![CalRequest::Accel(AccelRequest::SetLevelChecked(true))]
    );
    assert!(!asks(&[CalRequest::Accel(AccelRequest::SetLevelChecked(
        true
    ))]));
    assert!(asks(&[CalRequest::Accel(AccelRequest::StartLevel)]));
    assert!(asks(&[CalRequest::Accel(AccelRequest::StartGyro)]));
}

// ---- Quello che mostra ----

#[test]
fn the_level_preview_is_the_firmware_formula_on_raw_imu() {
    // Il finto inclinato di 1° e −2°: la gravità come la misura l'accelerometro.
    let (roll, pitch) = (1.0f64.to_radians(), (-2.0f64).to_radians());
    let acc = [
        pitch.sin() as f32,
        -(roll.sin() * pitch.cos()) as f32,
        -(roll.cos() * pitch.cos()) as f32,
    ];
    let snap = AccelSnapshot {
        imu: [Some(imu_at(60_000, [0.0; 3], acc)); 2],
        ..board()
    };
    let t = texts(&case("anteprima", snap));
    assert!(
        has(&t, "rollio 1,00° · beccheggio −2,00°"),
        "{:?}",
        t.iter()
            .filter(|d| d.contains("rollio"))
            .collect::<Vec<_>>()
    );
    assert!(has(&t, "formula del firmware"));
    assert!(has(&t, "INS_TRIM_OPTION letto sulla scheda: 1"));
    assert!(has(&t, LEVEL_NOTE));
    // Senza dati: «—», mai l'ultimo valore.
    let none = texts(&by_name("senza dati delle IMU"));
    assert!(has(&none, "rollio — · beccheggio —"), "{none:?}");
}

#[test]
fn the_tilt_blocks_only_above_the_firmware_limit() {
    // Fino a 5° in regola; fra 5° e 10° un consiglio; oltre 10° un blocco.
    for (deg, ok, advice) in [
        (4.9, Some(true), false),
        (5.1, Some(false), true),
        (9.9, Some(false), true),
        (10.1, Some(false), false),
    ] {
        let row = tilt_row(&tilted(deg));
        assert_eq!((row.ok, row.advice), (ok, advice), "{deg}°: {}", row.value);
    }
    assert_eq!(TRIM_LIMIT_DEG, 10.0);
    let near = tilt_row(&tilted(4.9));
    assert!(near.value.contains("beccheggio  +4,9°"), "{}", near.value);
    assert!(near.value.contains("10°"), "{}", near.value);
    let unknown = tilt_row(&AccelSnapshot {
        imu: [None; 2],
        ..board()
    });
    assert_eq!(unknown.ok, None);
    assert!(!unknown.advice);
    assert!(
        unknown
            .value
            .starts_with("rollio      — · beccheggio      — dal piano"),
        "{}",
        unknown.value
    );
    // Una gravità che non è un vettore non è «in piano».
    let zero = tilt_row(&AccelSnapshot {
        imu: [Some(imu_at(60_000, [0.0; 3], [0.0; 3])); 2],
        ..board()
    });
    assert_eq!(
        (
            zero.ok,
            zero.advice,
            zero.value.starts_with("rollio      —")
        ),
        (None, false, true)
    );
}

#[test]
fn the_tilt_is_judged_per_axis_like_the_firmware_and_names_the_axis() {
    // 8° di rollio e 8° di beccheggio: 11,3° in tutto, ma ogni asse è sotto i
    // 10° che la scheda controlla, quindi un consiglio e non un blocco.
    let both = tilt_row(&tilted_axes(8.0, 8.0));
    assert_eq!(
        (both.ok, both.advice),
        (Some(false), true),
        "{}",
        both.value
    );
    assert!(
        both.value.contains("rollio  +8,0° · beccheggio  +8,0°"),
        "{}",
        both.value
    );
    assert!(!both.value.contains("oltre il limite"), "{}", both.value);
    // Un solo asse oltre: blocca e lo dice.
    let roll = tilt_row(&tilted_axes(-12.0, 3.0));
    assert_eq!((roll.ok, roll.advice), (Some(false), false));
    assert!(
        roll.value.contains("oltre il limite: rollio"),
        "{}",
        roll.value
    );
    let pitch = tilt_row(&tilted_axes(3.0, 12.0));
    assert!(
        pitch.value.contains("oltre il limite: beccheggio"),
        "{}",
        pitch.value
    );
    let two = tilt_row(&tilted_axes(11.0, -11.0));
    assert!(
        two.value.contains("oltre il limite: rollio e beccheggio"),
        "{}",
        two.value
    );
    // Nella pagina: l'8° e 8° non ferma il pulsante, il rollio a 12° sì.
    let c = by_name("piano a 8° e 8°");
    assert!(!has(&texts(&c), "Manca:"));
    assert_eq!(
        press(&c, LEVEL_BUTTON),
        vec![CalRequest::Accel(AccelRequest::StartLevel)]
    );
    let t = texts(&by_name("piano a 12° in rollio"));
    assert!(has(&t, "Manca: Piano in bolla"), "{t:?}");
    assert!(has(&t, "oltre il limite: rollio"), "{t:?}");
}

#[test]
fn a_start_the_page_did_not_see_never_gives_a_wrong_elapsed_time() {
    let failed = MavResult::MAV_RESULT_FAILED;
    let sentence = "Sono passati";
    // Un livello visto partire 40 s fa, poi la pagina torna in attesa e i
    // giroscopi falliscono senza che la pagina li abbia visti partire.
    let mut c = finished_after(
        "partenza vecchia",
        Ran::Level,
        AccelOutcome::Gyro(failed),
        &[],
        40_000,
    );
    c.level.see(&AccelPhase::Idle);
    c.snap.accel.phase = AccelPhase::Finished(AccelOutcome::Gyro(failed));
    let t = texts(&c);
    assert!(has(&t, "Giroscopi non calibrati"), "{t:?}");
    assert!(!has(&t, sentence), "{t:?}");
    // La partenza di un livello non misura l'esito dei giroscopi.
    let c = finished_after(
        "altra procedura",
        Ran::Level,
        AccelOutcome::Gyro(failed),
        &[],
        40_000,
    );
    assert!(!has(&texts(&c), sentence));
    // Vista, la propria partenza conta come prima.
    let c = finished_after(
        "partenza vista",
        Ran::Gyro,
        AccelOutcome::Gyro(failed),
        &[],
        40_000,
    );
    assert!(has(&texts(&c), "Sono passati 39 s"));
}

#[test]
fn the_motion_window_fills_then_judges_and_forgets_gaps() {
    let row = |l: &Level| still_row(&l.motion);
    assert_eq!(row(&Level::default()).ok, None);
    assert_eq!(row(&still()).ok, Some(true));
    assert_eq!(row(&shaking()).ok, Some(false));
    // Meno di 1,3 s di campioni: non si sa.
    let mut short = Level::default();
    for k in 0..20u64 {
        let m = imu_at(k * 40, [0.0; 3], [0.0, 0.0, -1.0]);
        short.feed(Some([Some(m); 2]));
    }
    assert_eq!(row(&short).ok, None);
    // Un buco più lungo di 500 ms ricomincia, e il dato che manca svuota.
    let mut l = still();
    let m = imu_at(10_000 + 60 * 40 + 900, [0.0; 3], [0.0, 0.0, -1.0]);
    l.feed(Some([Some(m); 2]));
    assert_eq!(row(&l).ok, None);
    let mut l = still();
    l.feed(Some([None; 2]));
    assert_eq!(row(&l).ok, None);
    assert_eq!(row(&l).value, MISSING);
    let mut l = still();
    l.feed(None);
    assert_eq!(row(&l).ok, None);
    // Un riavvio della scheda riconosciuto ricomincia.
    let mut l = still();
    l.reset();
    assert_eq!(row(&l).ok, None);
}

#[test]
fn the_still_stage_says_the_imu_data_stops() {
    for (name, what) in [
        ("livello in corso", STILL_LEVEL),
        ("giroscopi in corso", STILL_GYRO),
    ] {
        let t = texts(&by_name(name));
        assert!(has(&t, what), "{name}: {t:?}");
        assert!(has(&t, NO_IMU_DURING_GYROS), "{name}");
        assert!(has(&t, "Tempo trascorso:"), "{name}");
        // Niente avvii intanto, e le barre dicono «—», non l'ultimo campione.
        assert!(!has(&t, LEVEL_BUTTON) && !has(&t, GYRO_BUTTON), "{name}");
        assert!(!has(&t, "−1,00 g"), "{name}: {t:?}");
        assert!(!has(&t, "Collegamento perso"), "{name}");
    }
    let t = texts(&by_name("giroscopi in corso senza collegamento"));
    assert!(
        has(&t, "Collegamento perso durante la calibrazione"),
        "{t:?}"
    );
}

#[test]
fn outcomes_come_from_the_result_never_from_the_texts() {
    // Un «Trim OK» senza il trim del worker non fa riuscire un livello fallito.
    let mut c = finished(
        "livello fallito con un Trim OK in giro",
        Ran::Level,
        level_result(MavResult::MAV_RESULT_FAILED, None),
        &[TRIM],
    );
    c.snap.texts.push(status(OVER));
    let t = texts(&c);
    assert!(has(&t, "Livello non calibrato (dalla scheda)"), "{t:?}");
    assert!(!has(&t, "Livello calibrato"), "{t:?}");
    assert!(!has(&t, "Dalla scheda: Trim OK"), "{t:?}");
    assert!(has(&t, "Trim rifiutato (oltre 10°)"));
    assert!(has(&t, &format!("Dalla scheda: {OVER}")));
    // Riuscito: il testo della scheda com'è, accanto all'anteprima.
    let t = texts(&by_name("livello riuscito"));
    assert!(has(&t, "Livello calibrato (dalla scheda)"));
    assert!(has(&t, TRIM), "{t:?}");
    // Riuscito ma senza «Trim OK»: lo dice.
    let t = texts(&by_name("livello riuscito senza testo"));
    assert!(has(&t, "Nessun «Trim OK» ricevuto dalla scheda"));
    let t = texts(&by_name("livello fallito senza testo"));
    assert!(has(&t, "Nessun messaggio sul trim ricevuto dalla scheda"));
    let t = texts(&by_name("livello rifiutato dalla scheda"));
    assert!(
        has(
            &t,
            "La scheda ha rifiutato il livello: rifiutato per ora (MAV_RESULT_TEMPORARILY_REJECTED)"
        ),
        "{t:?}"
    );
    let t = texts(&by_name("livello rifiutato con altro risultato"));
    assert!(has(&t, "negato (MAV_RESULT_DENIED)"), "{t:?}");
    let t = texts(&by_name("giroscopi rifiutati"));
    assert!(
        has(
            &t,
            "La scheda ha rifiutato i giroscopi: rifiutato per ora (MAV_RESULT_TEMPORARILY_REJECTED)"
        ),
        "{t:?}"
    );
    let t = texts(&by_name("giroscopi riusciti"));
    assert!(has(&t, "Giroscopi calibrati (dalla scheda)"));
    // Una causa solo se il tempo passato la rende plausibile: dopo pochi
    // secondi la pagina non sa perché la scheda ha detto di no.
    let t = texts(&by_name("giroscopi falliti"));
    assert!(has(&t, "Giroscopi non calibrati (dalla scheda)"));
    assert!(!has(&t, "non trova il drone fermo"), "{t:?}");
    let t = texts(&by_name("giroscopi falliti dopo 36 s"));
    assert!(has(&t, "Sono passati 35 s"), "{t:?}");
    assert!(has(&t, "non trova il drone fermo"), "{t:?}");
    let t = texts(&by_name("livello fallito senza testo"));
    assert!(!has(&t, "convergiti"), "{t:?}");
    let t = texts(&by_name("livello fallito dopo 36 s senza testo"));
    assert!(has(&t, "i giroscopi non sono convergiti"), "{t:?}");
    // Chiudere l'esito rimette la pagina in attesa, senza altro.
    assert_eq!(
        press(&by_name("giroscopi riusciti"), CLOSE),
        vec![CalRequest::Accel(AccelRequest::Clear)]
    );
}

#[test]
fn no_answer_and_restart_say_which_procedure() {
    let t = texts(&by_name("livello senza risposta"));
    assert!(has(&t, "non so se ha calibrato il livello"), "{t:?}");
    let t = texts(&by_name("giroscopi senza risposta"));
    assert!(has(&t, "non so se ha calibrato i giroscopi"), "{t:?}");
    let t = texts(&by_name("livello interrotto dal riavvio"));
    assert!(
        has(&t, "La scheda è ripartita mentre calibrava il livello"),
        "{t:?}"
    );
    let t = texts(&by_name("giroscopi interrotti dal riavvio"));
    assert!(
        has(&t, "La scheda è ripartita mentre calibrava i giroscopi"),
        "{t:?}"
    );
    // Le sei pose restano con le loro parole.
    let mut six = Level::default();
    six.see(&AccelPhase::WaitingFirstPose);
    assert_eq!(six.ended(&Stage::NoAck), None);
    assert_eq!(Level::default().ended(&Stage::NoAck), None);
}

#[test]
fn a_refusal_of_one_procedure_is_shown_once_under_its_own_button() {
    for (name, error) in [
        ("rifiuto: drone armato", CalError::Armed),
        (
            "rifiuto: livella non controllata",
            CalError::LevelNotChecked,
        ),
    ] {
        let t = texts(&by_name(name));
        let sentence = error.to_string();
        assert_eq!(
            t.iter().filter(|d| **d == sentence).count(),
            1,
            "{name}: {t:?}"
        );
    }
}

#[test]
fn the_conditions_the_page_already_shows_are_not_repeated() {
    use super::super::conditions as page;
    let snap = board();
    let trends = thermal(0.0);
    let t = texts(&case("una volta sola", snap.clone()));
    let shown_above = [
        snap.board.link_row(),
        snap.board.identity_row(),
        snap.board.armed_row(),
        snap.board.props_row(),
        snap.board.writes_row(),
        page::thermal_row("IMU 1", "", None, &trends[0]),
        page::thermal_row("IMU 2", "", None, &trends[1]),
    ];
    for row in &shown_above {
        let n = t.iter().filter(|d| **d == row.label).count();
        assert_eq!(n, 1, "«{}» disegnata {n} volte: {t:?}", row.label);
    }
    // Quello che la pagina non ha sopra, il riquadro lo mostra.
    for row in [free_row(&snap), still_row(&still().motion)] {
        let n = t.iter().filter(|d| **d == row.label).count();
        assert_eq!(n, 1, "«{}» disegnata {n} volte", row.label);
    }
    // Non disegnate, le condizioni contano ancora nel motivo del pulsante.
    let t = texts(&by_name("armato"));
    assert!(has(&t, "Manca: Drone disarmato"), "{t:?}");
}

// ---- La disposizione ----

/// La pagina intera in ogni stato di `cases`, alle finestre date, con le regole
/// di `testkit::check`.
fn sweep(kinds: &[ThemeKind], scales: &[f32], sizes: &[Vec2]) {
    let gcs = Gcs::start(Box::new(|| {}));
    let all = cases();
    for &kind in kinds {
        for &ppp in scales {
            // Un contesto per tema e scala, come le spazzate della pagina.
            let ctx = testkit::context(kind, ppp);
            for &size in sizes {
                for c in &all {
                    let shot = drawn(c, &ctx, kind, size, &gcs);
                    let name = testkit::case(size, kind, ppp, &c.name);
                    testkit::check(&shot, &name);
                    let titled = shot.texts.iter().any(|d| d.text == TITLE);
                    let own_stage = matches!(
                        c.snap.accel.phase,
                        AccelPhase::Level { .. } | AccelPhase::Gyro { .. }
                    ) || c.name.contains("senza risposta")
                        || c.name.contains("interrott");
                    assert_eq!(titled, !own_stage, "{name}: riquadro disegnato o no");
                }
            }
        }
    }
}

/// Ogni stato alla finestra minima (1000×640), nel tema chiaro al 100 %. La
/// spazzata completa (tutti e due i temi, 100, 125, 150 e 200 %, tutte e due le
/// finestre) è
/// `every_level_and_gyro_state_in_every_theme_and_scale`.
#[test]
fn every_level_and_gyro_state_is_clean() {
    sweep(&[ThemeKind::Light], &[1.0], &SIZES[..1]);
}

#[test]
#[ignore = "spazzata completa: la lancia il coordinatore all'unione"]
fn every_level_and_gyro_state_in_every_theme_and_scale() {
    sweep(
        &[ThemeKind::Dark, ThemeKind::Light],
        &testkit::SCALES,
        &SIZES,
    );
}

/// Le celle degli angoli della riga del piano: dal valore fino a «dal piano».
fn tilt_cells(s: &AccelSnapshot) -> String {
    let value = tilt_row(s).value;
    let end = value.find(" dal piano").unwrap_or(value.len());
    value[..end].to_string()
}

#[test]
fn the_tilt_row_shows_the_sign_in_cells_of_a_fixed_width() {
    // Il segno c'è sempre, «+» o «−» vero; i valori diversi e il dato che
    // manca riempiono le stesse celle (il carattere dei numeri è a passo fisso).
    let plus = tilt_cells(&tilted_axes(0.1, 0.1));
    let minus = tilt_cells(&tilted_axes(-9.9, -9.9));
    let missing = tilt_cells(&AccelSnapshot {
        imu: [None; 2],
        ..board()
    });
    assert_eq!(plus, "rollio  +0,1° · beccheggio  +0,1°");
    assert_eq!(minus, "rollio  −9,9° · beccheggio  −9,9°");
    assert_eq!(missing, "rollio      — · beccheggio      —");
    let widest = tilt_cells(&tilted_axes(-89.0, 89.0));
    assert_eq!(widest, "rollio −89,0° · beccheggio +89,0°");
    for cells in [&plus, &minus, &missing, &widest] {
        assert_eq!(cells.chars().count(), plus.chars().count(), "{cells}");
    }
}

#[test]
fn the_tilt_row_does_not_move_anything_when_the_value_changes() {
    // Stessa x del valore e stessa distanza dalla riga sotto, con il segno che cambia e
    // con il dato che manca.
    let place = |snap: AccelSnapshot| {
        let c = case("segno", snap);
        SHARED.with(|(gcs, ctx)| {
            let shot = drawn(&c, ctx, ThemeKind::Dark, SIZES[0], gcs);
            let at = |part: &str| {
                shot.texts
                    .iter()
                    .find(|d| d.text.contains(part))
                    .map(|d| d.rect.min)
                    .unwrap_or_else(|| panic!("niente «{part}»"))
            };
            let (value, below) = (at("dal piano"), at("Piano controllato con la livella"));
            // Il posto della riga sotto rispetto al valore, e la x del valore.
            (value.x, below.y - value.y)
        })
    };
    let plus = place(tilted_axes(0.1, 0.1));
    let minus = place(tilted_axes(-0.2, -0.2));
    let missing = place(AccelSnapshot {
        imu: [None; 2],
        ..board()
    });
    assert_eq!(plus, minus);
    assert_eq!(plus, missing);
}
