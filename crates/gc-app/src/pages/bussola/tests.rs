//! Le prove della pagina della bussola: le condizioni (che cosa blocca e che
//! cosa consiglia), il ritmo, l'avanzamento, le righe del rapporto, quello che
//! la pagina dice dopo l'«Accetta», e la disposizione dell'intera pagina in
//! ogni stato.

use std::collections::{BTreeMap, HashMap};
use std::time::{Duration, Instant, SystemTime};

use eframe::egui::style::ScrollStyle;
use eframe::egui::{vec2, CentralPanel, Event, Frame, PointerButton, Pos2, RawInput, Rect, Vec2};
use gc_core::calc::compass::{
    check_report, compass_slots, judge, slot_of, Limits, MagReport, DISAGREEMENT,
};
use gc_core::calc::wmm::expected_field;
use gc_core::calib::mag::{
    AcceptRecord, AcceptState, MagOutcome, MagPhase, MagProgress, MagRequest, MagView,
    EARLIER_ACCEPT_WARNING,
};
use gc_core::calib::{CalError, CalRequest, Flow, Refusal};
use gc_core::checks::PieceStatus;
use gc_core::link::{BoardIdentity, BoardUid, Command, Gcs};
use gc_core::sim::bench_params;
use gc_core::vehicle::{Attitude, GpsPosition, SensorState, StatusText};
use mavlink::dialects::ardupilotmega::{MagCalStatus, MavResult};

use super::conditions::mag_conditions;
use super::progress::{
    guide_note, guide_sentence, guide_view, pace, progress_text, zones_line, Pace, GAP, GUIDE_W,
};
use super::report::{report_rows, ACCEPT, ALTERNATIVES, DISCARD};
use super::*;
use crate::table::Verdict;
use crate::testkit::{self, SIZES};
use crate::theme::{tokens, ThemeKind};
use gc_core::calc::mag_guide::{zone_of_section, MagGuide, Movement, NoGuide, Vertical, Zone};

/// L'istante in cui le prove disegnano: uno solo per tutto il processo.
fn now() -> Instant {
    static NOW: std::sync::OnceLock<Instant> = std::sync::OnceLock::new();
    *NOW.get_or_init(Instant::now)
}

/// I parametri del banco (il dump del 18/11 con lo stato del 01/12): la
/// bussola della priorità 0 è esterna, soglia 16, `MAV1_EXTRA3` 2.
fn bench() -> HashMap<String, f32> {
    bench_params().into_iter().collect()
}

fn with(changes: &[(&str, f32)]) -> HashMap<String, f32> {
    let mut p = bench();
    for (name, value) in changes {
        p.insert(name.to_string(), *value);
    }
    p
}

fn copy(p: &HashMap<String, f32>) -> ParamCopy {
    ParamCopy::of(p, param_names())
}

fn board() -> BoardState {
    BoardState {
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
    }
}

/// La scheda pronta, all'aperto, con il fix e la batteria.
fn ready() -> MagSnapshot {
    MagSnapshot {
        board: board(),
        gps_fix: Some(3),
        gps_sats: Some(14),
        mag_health: Some(SensorState::Healthy),
        volt: Some(12.4),
        attitude: Some(Attitude {
            roll: 0.4,
            pitch: -0.3,
            yaw: 1.2,
        }),
        rates: Some([1.0, 0.3, 0.2]),
        field: Some([180.0, -40.0, 420.0]),
        gps_position: Some(BENCH_SPOT),
        year: Some(YEAR),
        params: copy(&bench()),
        ..MagSnapshot::default()
    }
}

/// La posizione del banco (quella del finto) e una data fissa: le prove non
/// seguono il calendario.
const BENCH_SPOT: GpsPosition = GpsPosition {
    lat_deg: 45.4384,
    lon_deg: 10.9916,
    alt_msl_m: 98.0,
};
const YEAR: f64 = 2026.92;

/// Il rapporto del finto: SUCCESS, fitness 8,4, ofs (62, −48, 35).
fn fake_report(compass_id: u8) -> MagReport {
    MagReport {
        compass_id,
        status: MagCalStatus::MAG_CAL_SUCCESS,
        autosaved: false,
        fitness: 8.4,
        ofs: [62.0, -48.0, 35.0],
        diag: [1.02, 0.99, 1.01],
        offdiag: [0.01, -0.02, 0.005],
        orientation_confidence: 12.5,
        old_orientation: 0,
        new_orientation: 0,
        scale_factor: 1.03,
    }
}

/// Una maschera con i primi `n` settori coperti.
fn sectors(n: usize) -> [u8; 10] {
    let mut m = [0u8; 10];
    for i in 0..n {
        m[i / 8] |= 1 << (i % 8);
    }
    m
}

fn progress(n: usize, pct: u8, status: MagCalStatus) -> MagProgress {
    MagProgress {
        status,
        attempt: 1,
        completion_pct: pct,
        completion_mask: sectors(n),
        at: now(),
    }
}

fn started() -> Option<SystemTime> {
    Some(SystemTime::UNIX_EPOCH + Duration::from_secs(1_780_000_000))
}

fn view(phase: MagPhase, mask: u8) -> MagView {
    MagView {
        phase,
        mask,
        started_at: started(),
        ..MagView::default()
    }
}

fn running(n: usize, pct: u8) -> MagSnapshot {
    let mut v = view(MagPhase::Running, 1);
    v.progress
        .insert(0, progress(n, pct, MagCalStatus::MAG_CAL_RUNNING_STEP_ONE));
    MagSnapshot { mag: v, ..ready() }
}

fn reported(reports: &[MagReport]) -> MagSnapshot {
    let mask = reports.iter().fold(0, |m, r| m | (1 << r.compass_id));
    let mut v = view(MagPhase::Reported, mask);
    for r in reports {
        v.progress.insert(
            r.compass_id,
            progress(55, 100, MagCalStatus::MAG_CAL_RUNNING_STEP_TWO),
        );
        v.reports.insert(r.compass_id, r.clone());
    }
    MagSnapshot { mag: v, ..ready() }
}

fn identity() -> BoardIdentity {
    BoardIdentity {
        system: 1,
        component: 1,
        uid: BoardUid::NotReported,
    }
}

fn record(state: AcceptState) -> AcceptRecord {
    AcceptRecord {
        state,
        maybe_saved: 1,
        sent_at: now(),
        board: identity(),
        merged: false,
        earlier_saved: 0,
    }
}

/// Quello che la scheda tiene dopo l'«Accetta», uguale al rapporto `r`
/// nell'istanza 0.
fn reread_of(r: &MagReport) -> BTreeMap<String, f32> {
    let mut after: BTreeMap<String, f32> = gc_core::calib::mag::compared_values(r, 0)
        .into_iter()
        .map(|(n, v)| (n.to_string(), v))
        .collect();
    after.insert("COMPASS_DEV_ID".to_string(), 658_953.0);
    for name in ["COMPASS_DEV_ID2", "COMPASS_DEV_ID3"] {
        if let Some(v) = bench().get(name) {
            after.insert(name.to_string(), *v);
        }
    }
    after
}

fn saved(outcome: MagOutcome, after: BTreeMap<String, f32>) -> MagSnapshot {
    let mut s = reported(&[fake_report(0)]);
    s.mag.phase = MagPhase::Finished(outcome);
    s.mag.accept = Some(record(match outcome {
        MagOutcome::Accepted => AcceptState::Accepted,
        MagOutcome::AcceptFailed { .. } => AcceptState::Failed,
        _ => AcceptState::Unknown,
    }));
    s.mag.params_after = after;
    s
}

/// I dispositivi delle bussole 1 e 2 dei casi a tre bussole: UAVCAN e SPI,
/// con i nomi lunghi di `describe_dev_id`.
const DEV_B: f32 = 883_979.0;
const DEV_C: f32 = 604_962.0;

/// I parametri del banco con tre bussole usate: la 0 del banco, la 1 esterna
/// su UAVCAN, la 2 interna su SPI con i suoi parametri d'istanza.
fn three() -> HashMap<String, f32> {
    let mut p = with(&[
        ("COMPASS_PRIO1_ID", 658_953.0),
        ("COMPASS_DEV_ID", 658_953.0),
        ("COMPASS_USE", 1.0),
        ("COMPASS_EXTERNAL", 1.0),
        ("COMPASS_PRIO2_ID", DEV_B),
        ("COMPASS_DEV_ID2", DEV_B),
        ("COMPASS_USE2", 1.0),
        ("COMPASS_EXTERN2", 1.0),
        ("COMPASS_PRIO3_ID", DEV_C),
        ("COMPASS_DEV_ID3", DEV_C),
        ("COMPASS_USE3", 1.0),
        ("COMPASS_EXTERN3", 0.0),
        ("COMPASS_ORIENT3", 0.0),
        ("COMPASS_SCALE3", 0.0),
    ]);
    for axis in ["X", "Y", "Z"] {
        for (name, v) in [("OFS3", 0.0), ("DIA3", 1.0), ("ODI3", 0.0)] {
            p.insert(format!("COMPASS_{name}_{axis}"), v);
        }
    }
    p
}

/// Quello che la scheda tiene dopo l'«Accetta» per i rapporti `reports`,
/// ognuno nell'istanza della sua priorità, con i `COMPASS_DEV_ID*` di
/// `three`.
fn reread_three(reports: &[&MagReport]) -> BTreeMap<String, f32> {
    let mut after = BTreeMap::new();
    for r in reports {
        for (n, v) in gc_core::calib::mag::compared_values(r, r.compass_id) {
            after.insert(n.to_string(), v);
        }
    }
    for (name, v) in [
        ("COMPASS_DEV_ID", 658_953.0),
        ("COMPASS_DEV_ID2", DEV_B),
        ("COMPASS_DEV_ID3", DEV_C),
    ] {
        after.insert(name.to_string(), v);
    }
    after
}

/// Un «Accetta» FAILED con tre bussole: la 0 salvata, la 1 diversa dal
/// rapporto, la 2 non ancora riletta e senza le diagonali in questo firmware.
fn failed_three() -> MagSnapshot {
    let reports = [fake_report(0), fake_report(1), fake_report(2)];
    let mut s = reported(&reports);
    let mut listed = three();
    for axis in ["X", "Y", "Z"] {
        listed.remove(&format!("COMPASS_DIA3_{axis}"));
    }
    s.params = copy(&listed);
    s.mag.phase = MagPhase::Finished(MagOutcome::AcceptFailed { maybe_saved: 0b101 });
    s.mag.accept = Some(AcceptRecord {
        maybe_saved: 0b101,
        ..record(AcceptState::Failed)
    });
    let mut after = reread_three(&[&reports[0], &reports[1]]);
    after.insert("COMPASS_OFS2_X".to_string(), 12.5);
    s.mag.params_after = after;
    s
}

/// Le tessere «Fatto» della mappa dei passi.
fn steps_marked_done(t: &[String]) -> usize {
    t.iter().filter(|d| *d == "Fatto").count()
}

fn status(text: &str) -> StatusText {
    let at = started().unwrap_or(SystemTime::UNIX_EPOCH) + Duration::from_secs(5);
    StatusText {
        at,
        first_at: at,
        count: 1,
        arrived: now(),
        board_ms: None,
        severity: 6,
        text: text.to_string(),
    }
}

/// Uno stato della pagina: la copia della scheda e quello che la pagina
/// ricorda (le alternative, l'osservazione sul posto, l'ultima richiesta).
struct Case {
    name: String,
    snap: MagSnapshot,
    alternatives: bool,
    outdoors: bool,
    sim: bool,
    /// La verifica della calibrazione già salvata è aperta.
    verifying: bool,
    checks: verify::Checks,
    /// La memoria della guida con cui la pagina comincia.
    guide: MagGuide,
}

fn case(name: &str, snap: MagSnapshot) -> Case {
    Case {
        name: name.to_string(),
        snap,
        alternatives: false,
        outdoors: true,
        sim: false,
        verifying: false,
        checks: verify::Checks::default(),
        guide: MagGuide::default(),
    }
}

fn cases() -> Vec<Case> {
    let mut out = vec![
        case("senza collegamento", MagSnapshot::default()),
        case("pronta", ready()),
        case(
            "identità da confermare",
            MagSnapshot {
                board: BoardState {
                    identity_confirmed: false,
                    ..board()
                },
                ..ready()
            },
        ),
        case(
            "parametri non letti",
            MagSnapshot {
                params: ParamCopy::default(),
                ..ready()
            },
        ),
        case(
            "avvio mandato",
            MagSnapshot {
                mag: view(MagPhase::Starting { since: now() }, 1),
                ..ready()
            },
        ),
        case("in corso", running(47, 63)),
        case("rapporto riuscito", reported(&[fake_report(0)])),
        case(
            "accettando",
            MagSnapshot {
                mag: MagView {
                    accept: Some(record(AcceptState::InFlight)),
                    ..view(MagPhase::Accepting { since: now() }, 1)
                },
                ..ready()
            },
        ),
        case(
            "accettata e salvata",
            saved(MagOutcome::Accepted, reread_of(&fake_report(0))),
        ),
        case(
            "accetta fallita",
            saved(MagOutcome::AcceptFailed { maybe_saved: 1 }, {
                let mut a = reread_of(&fake_report(0));
                a.insert("COMPASS_OFS_X".to_string(), 12.5);
                a
            }),
        ),
        case(
            "accetta senza risposta",
            saved(
                MagOutcome::AcceptUnknown { maybe_saved: 1 },
                BTreeMap::new(),
            ),
        ),
        case(
            "annullata dopo l'accetta",
            saved(MagOutcome::Cancelled { accept_sent: true }, BTreeMap::new()),
        ),
        case(
            "interrotta dopo l'accetta",
            saved(MagOutcome::Interrupted { accept_sent: true }, {
                let mut a = reread_of(&fake_report(0));
                a.insert("COMPASS_DEV_ID".to_string(), 1.0);
                a
            }),
        ),
    ];
    for (name, outcome) in [
        ("annullata", MagOutcome::Cancelled { accept_sent: false }),
        (
            "rifiutata",
            MagOutcome::Refused(MavResult::MAV_RESULT_FAILED),
        ),
        ("senza risposta all'avvio", MagOutcome::NoAck),
        ("interrotta", MagOutcome::Interrupted { accept_sent: false }),
        ("scartato all'armamento", MagOutcome::Armed),
    ] {
        out.push(case(
            name,
            MagSnapshot {
                mag: view(MagPhase::Finished(outcome), 1),
                ..ready()
            },
        ));
    }
    // Le condizioni tutte false insieme.
    out.push(case(
        "condizioni tutte false",
        MagSnapshot {
            board: BoardState {
                armed: Some(true),
                writes_open: Some(true),
                props_removed: false,
                interlock: gc_core::calib::Interlock {
                    pilot_stream: true,
                    calib_busy: false,
                },
                ..board()
            },
            other_flow: Some(Flow::Accel),
            gps_fix: Some(2),
            mag_health: Some(SensorState::Unhealthy),
            volt: Some(0.0),
            params: copy(&with(&[("MAV1_EXTRA3", 0.0)])),
            ..ready()
        },
    ));
    // In corso: senza campo e assetto, due bussole, fermo e silenzioso.
    let mut two = running(12, 8);
    two.mag.mask = 3;
    two.field = None;
    two.attitude = None;
    two.rates = None;
    out.push(case("in corso, due bussole, senza campo", two));
    let mut quiet = running(0, 0);
    quiet.mag.progress.clear();
    quiet.mag.stale = true;
    out.push(case("in corso, la scheda non ha avviato", quiet));
    let mut stale = running(30, 40);
    stale.mag.stale = true;
    stale.rates = Some([3.0, 0.0, 0.0]);
    out.push(case("in corso, avanzamenti fermi, veloce", stale));
    let mut lost = running(30, 40);
    lost.board = BoardState::default();
    out.push(case("in corso senza collegamento", lost));
    // Il rapporto con un calcolo in disaccordo e uno fallito.
    let mut far = fake_report(0);
    far.fitness = 20.0;
    out.push(case("rapporto in disaccordo", reported(&[far])));
    let mut bad = fake_report(0);
    bad.status = MagCalStatus::MAG_CAL_FAILED_RESIDUALS_HIGH;
    bad.fitness = 22.0;
    let mut failed = case("rapporto fallito, alternative", reported(&[bad]));
    failed.alternatives = true;
    out.push(failed);
    let mut odd = fake_report(0);
    odd.status = MagCalStatus::MAG_CAL_RUNNING_STEP_TWO;
    out.push(case("rapporto con un codice intermedio", reported(&[odd])));
    let mut unknown = reported(&[fake_report(0)]);
    unknown.params = copy(&with(&[("COMPASS_PRIO1_ID", 0.0)]));
    out.push(case("rapporto di una bussola non identificata", unknown));
    out.extend(everything_at_once());
    out.extend(three_compasses());
    out.extend(verify_cases());
    out.extend(saved_check_cases());
    out.extend(guide_cases().into_iter().map(|(c, _)| c));
    out
}

// ---- La guida dei movimenti ----

/// La maschera con le zone `zones` coperte tutte.
fn zones_mask(zones: &[Zone]) -> [u8; 10] {
    let mut m = [0u8; 10];
    for i in 0..gc_core::calc::geodesic::SECTIONS {
        if zone_of_section(i).is_some_and(|z| zones.contains(&z)) {
            m[i / 8] |= 1 << (i % 8);
        }
    }
    m
}

/// Il campo della terra con l'inclinazione `dip` (gradi, positiva verso il
/// basso), 480 mG verso il nord, negli assi del corpo con rollio, beccheggio
/// e rotta in radianti (come `Pose::mag_mgauss` del finto).
fn body_field(dip: f32, (roll, pitch, yaw): (f32, f32, f32)) -> [f32; 3] {
    let d = dip.to_radians();
    let (n, z) = (480.0 * d.cos(), 480.0 * d.sin());
    let (sr, cr) = roll.sin_cos();
    let (sp, cp) = pitch.sin_cos();
    let (sy, cy) = yaw.sin_cos();
    [
        cp * cy * n - sp * z,
        (sr * sp * cy - cr * sy) * n + sr * cp * z,
        (cr * sp * cy + sr * sy) * n + cr * cp * z,
    ]
}

/// In corso con le zone `zones` coperte, il passo `status` e l'assetto
/// `roll`, `pitch` in gradi con il muso a nord, con il campo
/// dell'inclinazione `dip`.
fn guided_at(
    zones: &[Zone],
    status: MagCalStatus,
    (roll, pitch): (f32, f32),
    dip: f32,
) -> MagSnapshot {
    let mut s = running(0, 40);
    if let Some(p) = s.mag.progress.get_mut(&0) {
        p.completion_mask = zones_mask(zones);
        p.status = status;
    }
    let att = (roll.to_radians(), pitch.to_radians(), 0.0);
    s.attitude = Some(Attitude {
        roll: att.0,
        pitch: att.1,
        yaw: att.2,
    });
    s.field = Some(body_field(dip, att));
    s
}

/// Come `guided_at`, con l'inclinazione italiana del finto (60°).
fn guided(zones: &[Zone], status: MagCalStatus, att: (f32, f32)) -> MagSnapshot {
    guided_at(zones, status, att, 60.0)
}

const ONE: MagCalStatus = MagCalStatus::MAG_CAL_RUNNING_STEP_ONE;

/// La pagina in piano senza zone coperte, dopo che l'avanzamento della
/// scheda è salito fino a 100 senza che nessuna zona guadagnasse settori:
/// ogni zona è fatta per ora.
fn steady() -> Case {
    let mut s = guided(&[], ONE, (0.0, 0.0));
    let mut memory = MagGuide::default();
    for pct in 0..=100 {
        if let Some(p) = s.mag.progress.get_mut(&0) {
            p.completion_pct = pct;
        }
        guide_view(&mut memory, &s);
    }
    let mut c = case("guida: zone ferme", s);
    c.guide = memory;
    c
}

/// Gli stati della guida, ognuno con la frase che deve dire: ogni
/// movimento, l'assetto o il campo che manca, l'emisfero sud e l'equatore,
/// le zone ferme, il secondo passo, la fine, la bussola ancora al lavoro
/// seguita, l'attesa dell'avvio e il caso peggiore.
fn guide_cases() -> Vec<(Case, String)> {
    let level = [Zone::Level];
    let down = |m: Movement| m.sentence(Vertical::Down).to_string();
    let pose = |z: Zone| down(Movement::Pose(z));
    let mut out = vec![
        (
            case("guida: giro su te stesso", guided(&[], ONE, (0.0, 0.0))),
            down(Movement::Spin),
        ),
        (
            case(
                "guida: in piano",
                guided(&Zone::ALL[1..], ONE, (0.0, -80.0)),
            ),
            pose(Zone::Level),
        ),
        (
            case("guida: muso giù", guided(&level, ONE, (0.0, 0.0))),
            pose(Zone::NoseDown),
        ),
        (
            case("guida: fianco destro", guided(&level, ONE, (40.0, 0.0))),
            pose(Zone::RightDown),
        ),
        (
            case("guida: muso su", guided(&level, ONE, (0.0, 40.0))),
            pose(Zone::NoseUp),
        ),
        (
            case("guida: fianco sinistro", guided(&level, ONE, (-40.0, 0.0))),
            pose(Zone::LeftDown),
        ),
        (
            case(
                "guida: sottosopra",
                guided(&Zone::ALL[..5], ONE, (0.0, 0.0)),
            ),
            pose(Zone::Upside),
        ),
        (
            case(
                "guida: zone tutte coperte",
                guided(&Zone::ALL, ONE, (0.0, 0.0)),
            ),
            down(Movement::Wander),
        ),
        (steady(), down(Movement::Steady)),
        (
            case(
                "guida: emisfero sud",
                guided_at(&[Zone::Upside], ONE, (0.0, 0.0), -60.0),
            ),
            "Alza il muso verso il cielo".to_string(),
        ),
        (
            case(
                "guida: campo orizzontale",
                guided_at(&[Zone::NoseDown], ONE, (0.0, 0.0), 0.0),
            ),
            "Segui la freccia".to_string(),
        ),
        (
            case(
                "guida: secondo passo",
                guided(&level, MagCalStatus::MAG_CAL_RUNNING_STEP_TWO, (0.0, 0.0)),
            ),
            pose(Zone::NoseDown),
        ),
        (
            case(
                "guida: la scheda ha finito",
                guided(&level, MagCalStatus::MAG_CAL_SUCCESS, (0.0, 0.0)),
            ),
            "Fatto: la scheda ha finito, puoi fermarti".to_string(),
        ),
        (
            case(
                "guida: in attesa dell'avvio",
                guided(&[], MagCalStatus::MAG_CAL_WAITING_TO_START, (0.0, 0.0)),
            ),
            "Aspetta: la scheda non ha ancora cominciato".to_string(),
        ),
    ];
    let mut blind = guided(&level, ONE, (0.0, 0.0));
    blind.attitude = None;
    blind.rates = None;
    out.push((
        case("guida: assetto assente", blind),
        NoGuide::Attitude.sentence().to_string(),
    ));
    let mut fieldless = guided(&level, ONE, (0.0, 0.0));
    fieldless.field = None;
    out.push((
        case("guida: campo assente", fieldless),
        NoGuide::Field.sentence().to_string(),
    ));
    // La bussola 0 finita e la 1 ancora al lavoro: la guida segue la 1.
    let mut others = guided(&Zone::ALL, MagCalStatus::MAG_CAL_SUCCESS, (0.0, 0.0));
    others.mag.mask = 0b11;
    let mut one = progress(0, 30, ONE);
    one.completion_mask = zones_mask(&level);
    others.mag.progress.insert(1, one);
    out.push((
        case("guida: segue la bussola al lavoro", others),
        pose(Zone::NoseDown),
    ));
    // Il caso peggiore della rotazione: tre bussole dai nomi lunghi, il
    // secondo passo, gli avanzamenti fermi, il ritmo veloce, un rifiuto, un
    // messaggio lungo e i comandi del finto, con la frase più lunga.
    let mut worst = guided(&level, MagCalStatus::MAG_CAL_RUNNING_STEP_TWO, (-40.0, 0.0));
    worst.params = copy(&three());
    worst.mag.mask = 0b111;
    for id in 1..3 {
        worst
            .mag
            .progress
            .insert(id, progress(20 * id as usize, 30, ONE));
    }
    worst.mag.stale = true;
    worst.rates = Some([3.0, 0.0, 0.0]);
    worst.refusals = vec![Refusal {
        at: now(),
        error: CalError::Busy(Flow::Accel),
    }];
    worst.texts = vec![status(&"MagCalibrazioneSenzaSpazi".repeat(8))];
    let mut c = case("tutto insieme: rotazione", worst);
    c.sim = true;
    out.push((c, pose(Zone::LeftDown)));
    out
}

/// Ogni stato della guida dice la sua frase, la bussola seguita con il
/// passo e le zone coperte; la frase viene dal core (una sola fonte).
#[test]
fn the_guide_says_the_movement_the_compass_and_the_zones() {
    for (c, want) in guide_cases() {
        let t = texts(&c);
        assert!(t.contains(&want), "{}: «{want}» in {t:?}", c.name);
        let mut memory = c.guide;
        let view = guide_view(&mut memory, &c.snap);
        assert_eq!(guide_sentence(&view), want, "{}", c.name);
        assert!(has(&t, &guide_note(&view)), "{}: {t:?}", c.name);
        assert!(has(&t, &zones_line(&view)), "{}: {t:?}", c.name);
        for z in Zone::ALL {
            let word = z.word(view.vertical);
            assert!(t.iter().any(|d| d == word), "{}: {word}", c.name);
        }
    }
    // Nell'emisfero sud le zone hanno il nome della posa che le copre lì.
    let south = by_guide("guida: emisfero sud");
    let t = texts(&south);
    for word in ["Muso su", "Muso giù", "In piano", "Sottosopra"] {
        assert!(t.iter().any(|d| d == word), "{word}: {t:?}");
    }
    let note = |name: &str| {
        let c = guide_cases()
            .into_iter()
            .find(|(c, _)| c.name == name)
            .map(|(c, _)| c)
            .unwrap_or_else(|| panic!("{name}"));
        guide_note(&guide_view(&mut MagGuide::default(), &c.snap))
    };
    assert_eq!(
        note("guida: secondo passo"),
        "Bussola 0 · passo 2 di 2: la scheda raccoglie di nuovo i campioni"
    );
    assert_eq!(
        note("guida: muso giù"),
        "Bussola 0 · passo 1 di 2 della scheda"
    );
    assert_eq!(
        note("guida: la scheda ha finito"),
        "Bussola 0 · la scheda ha finito: la guida si ferma"
    );
    assert_eq!(
        note("guida: segue la bussola al lavoro"),
        "Bussola 1 · passo 1 di 2 della scheda"
    );
    let zones = |name: &str| {
        let c = guide_cases()
            .into_iter()
            .find(|(c, _)| c.name == name)
            .map(|(c, _)| c)
            .unwrap_or_else(|| panic!("{name}"));
        zones_line(&guide_view(&mut MagGuide::default(), &c.snap))
    };
    assert_eq!(zones("guida: giro su te stesso"), "Zone coperte 0 di 6");
    assert_eq!(zones("guida: muso giù"), "Zone coperte 1 di 6");
    assert_eq!(zones("guida: zone tutte coperte"), "Zone coperte 6 di 6");
    assert_eq!(
        zones("guida: la scheda ha finito"),
        "Zone coperte 1 di 6 · alla scheda è bastato"
    );
}

/// Quando la scheda ha finito, o senza assetto, la guida si ferma: nessun
/// movimento, nessuna freccia, e la memoria non va avanti.
#[test]
fn the_guide_stops_when_the_board_is_done_or_the_attitude_is_missing() {
    for name in [
        "guida: la scheda ha finito",
        "guida: assetto assente",
        "guida: campo assente",
        "guida: in attesa dell'avvio",
    ] {
        let (c, _) = guide_cases()
            .into_iter()
            .find(|(c, _)| c.name == name)
            .unwrap_or_else(|| panic!("{name}"));
        let mut memory = MagGuide::default();
        assert_eq!(guide_view(&mut memory, &c.snap).guide(), None, "{name}");
        assert_eq!(memory, MagGuide::default(), "{name}");
    }
}

/// La guida è di misura fissa e le sue parti stanno sempre negli stessi
/// posti: la parola di ogni zona, la riga delle zone e l'inizio della frase
/// non si spostano fra uno stato e l'altro, a ogni finestra.
#[test]
fn the_guide_keeps_its_places() {
    SHARED.with(|(gcs, ctx)| {
        for size in SIZES {
            let mut first: Option<(String, Vec<Rect>)> = None;
            for (c, sentence) in guide_cases() {
                if c.name == "tutto insieme: rotazione" {
                    continue;
                }
                let shot = drawn(&c, ctx, ThemeKind::Dark, size, gcs);
                let mut memory = c.guide;
                let vertical = guide_view(&mut memory, &c.snap).vertical;
                let at = |text: &str| {
                    shot.texts
                        .iter()
                        .find(|d| d.text == text || d.text.starts_with(text))
                        .map(|d| d.rect.min)
                        .unwrap_or_else(|| panic!("{}: «{text}»", c.name))
                };
                // Le parole delle zone stanno sotto la loro riga: «Coda» o
                // «Dorso» possono stare anche altrove nella pagina.
                let head = at("Zone coperte ");
                let word = |text: &str| {
                    shot.texts
                        .iter()
                        .find(|d| {
                            d.text == text && d.rect.top() > head.y && d.rect.left() >= head.x
                        })
                        .map(|d| d.rect.min)
                        .unwrap_or_else(|| panic!("{}: zona «{text}»", c.name))
                };
                let mut places: Vec<Rect> = Zone::ALL
                    .iter()
                    .map(|z| Rect::from_min_size(word(z.word(vertical)), Vec2::ZERO))
                    .collect();
                places.push(Rect::from_min_size(at("Zone coperte "), Vec2::ZERO));
                places.push(Rect::from_min_size(at(&sentence), Vec2::ZERO));
                match &first {
                    None => first = Some((c.name.clone(), places)),
                    Some((name, want)) => assert_eq!(
                        &places, want,
                        "{size:?}: «{}» non ha la guida al posto di «{name}»",
                        c.name
                    ),
                }
            }
        }
    });
}

/// Lo stesso ingresso dà lo stesso disegno, e la memoria della guida non
/// cambia ridisegnando.
#[test]
fn the_same_guide_input_draws_the_same_frame() {
    SHARED.with(|(gcs, ctx)| {
        for (c, _) in guide_cases() {
            let t = tokens(ThemeKind::Dark);
            let mut page = page_of(&c);
            let inp = inputs(&c);
            let frame = |page: &mut Bussola| {
                testkit::draw(ctx, SIZES[1], ScrollStyle::solid(), |ui| {
                    page.draw(ui, &t, &inp, gcs);
                })
                .texts
            };
            let first = frame(&mut page);
            let memory = page.guide;
            for n in 0..3 {
                assert!(frame(&mut page) == first, "{}, giro {n}", c.name);
            }
            assert_eq!(page.guide, memory, "{}", c.name);
        }
    });
}

/// Con il posto la guida sta accanto alla sfera; senza, sotto. Il pannello
/// da solo a 900 e 520 punti, e la pagina intera alle due finestre (1000×640
/// e 1360×860), dove la guida sta accanto: la riga delle zone comincia oltre
/// il lato destro della sfera più piccola.
#[test]
fn the_guide_sits_beside_the_sphere_or_below() {
    let c = by_name("guida: muso giù");
    let t = tokens(ThemeKind::Light);
    let g = guide_view(&mut MagGuide::default(), &c.snap);
    let line = "Zone coperte 1 di 6";
    let zone_of = |shot: &testkit::Shot, what: &str| {
        shot.texts
            .iter()
            .find(|d| d.text == line)
            .map(|d| d.rect)
            .unwrap_or_else(|| panic!("{what}: «{line}»"))
    };
    SHARED.with(|(gcs, ctx)| {
        for (width, beside) in [(900.0, true), (520.0, false)] {
            let shot = testkit::draw(ctx, SIZES[1], ScrollStyle::solid(), |ui| {
                ui.allocate_ui(vec2(width, 4000.0), |ui| {
                    ui.set_width(width);
                    super::progress::running_panel(ui, &t, &c.snap, &g);
                });
            });
            let zone = zone_of(&shot, &format!("{width}"));
            let left = shot.area.left();
            if beside {
                assert!(zone.left() >= left + 300.0 + GAP, "{width}: {zone:?}");
            } else {
                assert!(zone.left() < left + 60.0, "{width}: {zone:?}");
                let top = shot
                    .texts
                    .iter()
                    .map(|d| d.rect.top())
                    .fold(f32::INFINITY, f32::min);
                assert!(
                    zone.top() >= top + 300.0,
                    "{width}: sotto la sfera {zone:?}"
                );
            }
            testkit::check(&shot, &format!("larghezza {width}"));
        }
        for size in SIZES {
            let shot = drawn(&c, ctx, ThemeKind::Light, size, gcs);
            let zone = zone_of(&shot, &format!("{size:?}"));
            assert!(
                zone.left() >= shot.area.left() + 300.0 + GAP,
                "{size:?}: la guida non sta accanto alla sfera, {zone:?} in {:?}",
                shot.area
            );
            testkit::check(&shot, &format!("pagina intera {size:?}"));
        }
    });
}

/// La guida in ogni stato, nelle due finestre, nei due temi e a ogni scala
/// di `testkit::SCALES`, con le regole di `testkit::check`.
#[test]
fn every_guide_state_in_every_theme_and_scale() {
    let gcs = Gcs::start(Box::new(|| {}));
    let all = guide_cases();
    for kind in [ThemeKind::Dark, ThemeKind::Light] {
        for &ppp in &testkit::SCALES {
            let ctx = testkit::context(kind, ppp);
            for size in SIZES {
                for (c, _) in &all {
                    let shot = drawn(c, &ctx, kind, size, &gcs);
                    testkit::check(&shot, &testkit::case(size, kind, ppp, &c.name));
                }
            }
        }
    }
}

/// I casi peggiori con tre bussole: nomi lunghi in corso; un rapporto con
/// una riuscita, una fallita per l'orientamento e una in disaccordo, con le
/// alternative, un rifiuto e gli avvisi d'«Accetta»; un «Accetta» FAILED a
/// verdetti misti; le condizioni con la soglia non nota per una bussola.
fn three_compasses() -> Vec<Case> {
    let mut run = running(40, 52);
    run.params = copy(&three());
    run.mag.mask = 0b111;
    for id in 1..3 {
        run.mag.progress.insert(
            id,
            progress(20 * id as usize, 30, MagCalStatus::MAG_CAL_RUNNING_STEP_ONE),
        );
    }
    let mut bad = fake_report(1);
    bad.status = MagCalStatus::MAG_CAL_FAILED_ORIENTATION;
    bad.new_orientation = 42;
    bad.orientation_confidence = 3.4;
    let mut far = fake_report(2);
    far.fitness = 40.0;
    let mut rep = reported(&[fake_report(0), bad, far]);
    rep.params = copy(&three());
    rep.mag.earlier_accept = Some(record(AcceptState::Unknown));
    rep.mag.accept = Some(record(AcceptState::NotExecuted(
        MavResult::MAV_RESULT_TEMPORARILY_REJECTED,
    )));
    rep.refusals = vec![Refusal {
        at: now(),
        error: CalError::ReportNotGood,
    }];
    rep.texts = vec![status(&"MagCalibrazioneSenzaSpazi".repeat(8))];
    let mut report = case("rapporto, tre bussole", rep);
    report.alternatives = true;
    report.sim = true;
    let mut cond = ready();
    let mut p = three();
    p.remove("COMPASS_EXTERN3");
    cond.params = copy(&p);
    cond.refusals = vec![Refusal {
        at: now(),
        error: CalError::Busy(Flow::MagReport),
    }];
    let mut conditions = case("condizioni, tre bussole", cond);
    conditions.outdoors = false;
    vec![
        case("in corso, tre bussole", run),
        report,
        case("accetta fallita, tre bussole", failed_three()),
        conditions,
    ]
}

/// Il caso peggiore: due bussole, una fallita e una con un calcolo in
/// disaccordo, le alternative, gli avvisi di un «Accetta» di prima e di uno
/// non eseguito, un rifiuto, messaggi lunghi e i comandi del finto.
fn everything_at_once() -> Vec<Case> {
    let mut bad = fake_report(0);
    bad.status = MagCalStatus::MAG_CAL_FAILED_ORIENTATION;
    bad.new_orientation = 42;
    bad.orientation_confidence = 3.4;
    bad.ofs = [700.0, -480.0, 350.0];
    let mut far = fake_report(1);
    far.fitness = 40.0;
    let mut s = reported(&[bad, far]);
    s.params = copy(&with(&[
        ("COMPASS_PRIO2_ID", 1_000_001.0),
        ("COMPASS_DEV_ID2", 1_000_001.0),
    ]));
    s.mag.earlier_accept = Some(record(AcceptState::Unknown));
    s.mag.accept = Some(record(AcceptState::NotExecuted(
        MavResult::MAV_RESULT_TEMPORARILY_REJECTED,
    )));
    s.refusals = vec![Refusal {
        at: now(),
        error: CalError::ReportNotGood,
    }];
    s.texts = vec![
        status("PreArm: Compass calibration running"),
        status(&"MagCalibrazioneSenzaSpazi".repeat(8)),
    ];
    s.prearm = vec!["PreArm: Compass not calibrated".to_string()];
    let mut c = case("tutto insieme", s);
    c.alternatives = true;
    c.sim = true;
    let mut cond = case("tutto insieme: condizioni", ready());
    cond.snap.mag.earlier_accept = Some(record(AcceptState::Unknown));
    cond.snap.refusals = vec![Refusal {
        at: now(),
        error: CalError::Busy(Flow::Accel),
    }];
    cond.outdoors = false;
    cond.sim = true;
    vec![c, cond]
}

fn inputs(c: &Case) -> Inputs<'_> {
    Inputs {
        snap: &c.snap,
        need: page_need(&c.snap, Some(PieceStatus::Todo)),
        sim: c.sim,
    }
}

fn page_of(c: &Case) -> Bussola {
    let mut page = Bussola::new();
    page.outdoors = c.outdoors;
    page.alternatives = c.alternatives;
    // Il rapporto è già contato: il disegno non lo conta di nuovo.
    page.counted = Some(c.snap.mag.started_at);
    page.phase = Some(phase_key(&c.snap.mag));
    page.since = Some(now() - Duration::from_millis(500));
    page.verifying = c.verifying;
    page.checks = c.checks.clone();
    page.guide = c.guide;
    page
}

/// La pagina intera nello stato `c`, nel contesto `ctx`.
fn drawn(
    c: &Case,
    ctx: &eframe::egui::Context,
    kind: ThemeKind,
    size: Vec2,
    gcs: &Gcs,
) -> testkit::Shot {
    let t = tokens(kind);
    let mut page = page_of(c);
    let inp = inputs(c);
    testkit::draw(ctx, size, ScrollStyle::solid(), |ui| {
        page.draw(ui, &t, &inp, gcs);
    })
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

fn by_guide(name: &str) -> Case {
    guide_cases()
        .into_iter()
        .map(|(c, _)| c)
        .find(|c| c.name == name)
        .unwrap_or_else(|| panic!("nessuno stato della guida «{name}»"))
}

/// Preme il testo `label` della pagina nello stato `c` e dà le richieste che
/// ne sono partite.
fn press(c: &Case, label: &str) -> Vec<CalRequest> {
    press_on(c, label).1
}

/// Come `press`, con la pagina dopo il clic.
fn press_on(c: &Case, label: &str) -> (Bussola, Vec<CalRequest>) {
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let t = tokens(ThemeKind::Dark);
    let size = SIZES[1];
    let mut page = page_of(c);
    let requests = SHARED.with(|(gcs, _)| {
        let frame = |page: &mut Bussola, events: Vec<Event>| {
            let inp = inputs(c);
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
    });
    (page, requests)
}

fn row<'a>(rows: &'a [crate::calib_ui::Condition], label: &str) -> &'a crate::calib_ui::Condition {
    rows.iter()
        .find(|r| r.label.contains(label))
        .unwrap_or_else(|| panic!("nessuna riga «{label}»"))
}

fn conditions(s: &MagSnapshot, outdoors: bool) -> Vec<crate::calib_ui::Condition> {
    let slots = s.slots();
    mag_conditions(
        s,
        &slots,
        gc_core::calc::compass::extra3_rate(&s.params),
        outdoors,
    )
}

// ---- Le prove della consegna ----

#[test]
fn conditions_need_a_3d_fix_and_extra3() {
    let ok = conditions(&ready(), true);
    assert_eq!(row(&ok, "Fix GPS 3D").ok, Some(true));
    assert_eq!(row(&ok, "Flusso EXTRA3").ok, Some(true));
    let s = MagSnapshot {
        gps_fix: Some(2),
        params: copy(&with(&[("MAV1_EXTRA3", 0.0)])),
        ..ready()
    };
    let rows = conditions(&s, true);
    assert_eq!(row(&rows, "Fix GPS 3D").ok, Some(false));
    let extra3 = row(&rows, "Flusso EXTRA3");
    assert_eq!(extra3.ok, Some(false));
    assert_eq!(extra3.value, "MAV1_EXTRA3 = 0");
}

#[test]
fn pace_band() {
    assert_eq!(pace(25.0), Pace::Slow);
    assert_eq!(pace(60.0), Pace::Good);
    assert_eq!(pace(95.0), Pace::Fast);
    assert_eq!(pace(30.0), Pace::Good);
    assert_eq!(pace(90.0), Pace::Good);
}

#[test]
fn progress_text_counts_sectors_percent_and_attempt() {
    let p = progress(47, 63, MagCalStatus::MAG_CAL_RUNNING_STEP_ONE);
    assert_eq!(
        progress_text(&p),
        "settori coperti 47/80 · 63 % · tentativo 1"
    );
}

/// Le righe del rapporto di `r` con i parametri del banco.
fn rows_of(r: &MagReport) -> Vec<crate::table::Row> {
    let p = bench();
    let slots = compass_slots(&p);
    let slot = slot_of(&slots, r);
    let limits = Limits::from_params(&p, slot.expect("la bussola del banco"));
    assert_eq!(limits.threshold, Some(16.0));
    report_rows(
        r,
        &check_report(r, &limits),
        &judge(r, &limits),
        slot,
        &limits,
    )
}

#[test]
fn report_rows_show_both_verdicts() {
    let mut r = fake_report(0);
    r.fitness = 20.0;
    let rows = rows_of(&r);
    let fitness = rows
        .iter()
        .find(|row| row.check == "Fitness")
        .expect("riga della fitness");
    assert_eq!(fitness.verdict, Some(Verdict::Bad("Fuori limite")));
    assert!(fitness.source.contains(DISAGREEMENT), "{}", fitness.source);
    assert!(
        fitness.source.contains("scheda: riuscita"),
        "{}",
        fitness.source
    );
    // Solo la riga in disaccordo lo dice.
    let others = rows
        .iter()
        .filter(|r| r.source.contains(DISAGREEMENT))
        .count();
    assert_eq!(others, 1);
    // L'esito resta quello della scheda: «Accetta» è acceso e manda.
    let c = case("disaccordo", reported(&[r]));
    assert_eq!(press(&c, ACCEPT), vec![CalRequest::Mag(MagRequest::Accept)]);
}

#[test]
fn report_rows_of_the_fake_report() {
    let rows = rows_of(&fake_report(0));
    let judged: Vec<_> = rows.iter().filter(|r| r.check != "Bussola").collect();
    assert!(judged.len() >= 6, "{rows:?}");
    for r in &judged {
        assert_eq!(r.verdict, Some(Verdict::Ok), "{r:?}");
    }
    assert!(rows.iter().any(|r| r.value.contains("85,9 mG")), "{rows:?}");
    assert!(!rows.iter().any(|r| r.source.contains(DISAGREEMENT)));
}

#[test]
fn accept_outcomes_show_their_text_and_reread() {
    for outcome in [
        MagOutcome::Accepted,
        MagOutcome::AcceptFailed { maybe_saved: 1 },
        MagOutcome::AcceptUnknown { maybe_saved: 1 },
        MagOutcome::Cancelled { accept_sent: true },
        MagOutcome::Interrupted { accept_sent: true },
    ] {
        let c = case("dopo l'accetta", saved(outcome, reread_of(&fake_report(0))));
        let t = texts(&c);
        assert!(has(&t, &outcome.text()), "{outcome:?}: {t:?}");
        // Mai «salvata» dal solo ACK: il verdetto viene dai parametri riletti.
        assert!(
            has(
                &t,
                "salvati: i parametri riletti coincidono con il rapporto"
            ),
            "{outcome:?}: {t:?}"
        );
        assert!(has(
            &t,
            "Offset: riletti 62; −48; 35 · rapporto 62; −48; 35 mG"
        ));
        assert!(has(&t, "Riavvia la FC"), "{outcome:?}");
        assert!(!has(&t, ACCEPT), "{outcome:?}: un secondo «Accetta»");
    }
}

#[test]
fn saved_verdict_comes_from_save_check() {
    let base = reread_of(&fake_report(0));
    let mut differs = base.clone();
    differs.insert("COMPASS_OFS_X".to_string(), 12.5);
    let mut not_reread = base.clone();
    not_reread.remove("COMPASS_SCALE");
    let mut no_instance = base.clone();
    no_instance.insert("COMPASS_DEV_ID".to_string(), 1.0);
    let accepted = |after| case("verdetto", saved(MagOutcome::Accepted, after));
    let t = texts(&accepted(base.clone()));
    assert!(has(
        &t,
        "salvati: i parametri riletti coincidono con il rapporto"
    ));
    let t = texts(&accepted(differs));
    assert!(
        has(&t, "non salvati: diversi dal rapporto COMPASS_OFS_X"),
        "{t:?}"
    );
    assert!(has(
        &t,
        "Offset: riletti 12,5; −48; 35 · rapporto 62; −48; 35 mG"
    ));
    let t = texts(&accepted(not_reread));
    assert!(has(&t, "non riletto: COMPASS_SCALE"), "{t:?}");
    assert!(!has(&t, "salvati:"), "{t:?}");
    let t = texts(&accepted(no_instance));
    assert!(has(&t, "istanza non trovata: rileggi i parametri"), "{t:?}");
    // Le diagonali non compilate: assenti dall'elenco completo della scheda.
    let mut c = accepted(base);
    let mut p = bench();
    for n in ["COMPASS_DIA_X", "COMPASS_DIA_Y", "COMPASS_DIA_Z"] {
        p.remove(n);
        c.snap.mag.params_after.remove(n);
    }
    c.snap.params = copy(&p);
    let t = texts(&c);
    assert!(
        has(
            &t,
            "Non presenti in questo firmware: COMPASS_DIA_X, COMPASS_DIA_Y, COMPASS_DIA_Z"
        ),
        "{t:?}"
    );
}

#[test]
fn earlier_accept_is_not_shown_as_this_board() {
    let mut c = case("«Accetta» di prima", ready());
    c.snap.mag.earlier_accept = Some(record(AcceptState::Unknown));
    let t = texts(&c);
    assert!(has(&t, EARLIER_ACCEPT_WARNING), "{t:?}");
    // Non è un esito di questa scheda: nessun verdetto, nessun avviso suo.
    assert!(!has(&t, "Un «Accetta» è rimasto senza risposta"), "{t:?}");
    assert!(!has(&t, "salvati"), "{t:?}");
    assert!(has(&t, START));
}

/// «Salvataggio» è fatto solo se ogni bussola della maschera è salvata
/// secondo i parametri riletti: mai dal solo ACK. Vista fallire con la
/// mappa che segnava fatto ogni passo con ACCEPTED.
#[test]
fn the_save_step_is_done_only_when_every_compass_is_saved() {
    let base = reread_of(&fake_report(0));
    let mut differs = base.clone();
    differs.insert("COMPASS_OFS_X".to_string(), 12.5);
    let mut not_reread = base.clone();
    not_reread.remove("COMPASS_SCALE");
    let done = |o, after| steps_marked_done(&texts(&case("passi", saved(o, after))));
    assert_eq!(done(MagOutcome::Accepted, base.clone()), 4);
    assert_eq!(done(MagOutcome::Accepted, differs), 3);
    assert_eq!(done(MagOutcome::Accepted, not_reread), 3);
    // Un FAILED con i parametri riletti uguali al rapporto: la scheda tiene
    // la calibrazione, e la mappa lo dice.
    assert_eq!(done(MagOutcome::AcceptFailed { maybe_saved: 1 }, base), 4);
    // Tre bussole, una sola non salvata: il passo non è fatto.
    assert_eq!(
        steps_marked_done(&texts(&by_name("accetta fallita, tre bussole"))),
        3
    );
}

/// Un «Accetta» FAILED con tre bussole: ognuna ha il suo verdetto dai
/// parametri riletti, con la sua pastiglia: salvata, non salvata, non
/// riletta (e i parametri che questo firmware non ha).
#[test]
fn a_failed_accept_judges_each_compass_on_its_own() {
    let t = texts(&by_name("accetta fallita, tre bussole"));
    let line = |id: u8, words: &str| {
        t.iter()
            .any(|d| d.starts_with(&format!("Bussola {id} (")) && d.contains(words))
    };
    assert!(
        line(0, "): salvati: i parametri riletti coincidono"),
        "{t:?}"
    );
    assert!(
        line(1, "): non salvati: diversi dal rapporto COMPASS_OFS2_X"),
        "{t:?}"
    );
    assert!(line(2, "): non riletto: COMPASS_OFS3_X"), "{t:?}");
    for chip in ["SALVATI", "NON SALVATI", "—", "FAILED"] {
        assert!(t.iter().any(|d| d == chip), "pastiglia «{chip}»: {t:?}");
    }
    assert!(
        has(
            &t,
            "Non presenti in questo firmware: COMPASS_DIA3_X, COMPASS_DIA3_Y, COMPASS_DIA3_Z"
        ),
        "{t:?}"
    );
    assert!(has(&t, "Riavvia la FC"), "{t:?}");
}

/// Con il rapporto che aspetta la decisione, la pagina dice che lasciarla non
/// salva e non scarta niente, e che le altre calibrazioni aspettano.
#[test]
fn the_report_says_what_leaving_the_page_does() {
    let t = texts(&by_name("rapporto riuscito"));
    assert!(has(&t, report::LEAVE_NOTE), "{t:?}");
    // Il rifiuto del worker a un'altra pagina dice dove decidere.
    let busy = CalError::Busy(Flow::MagReport).to_string();
    assert!(busy.contains("pagina Bussola"), "{busy}");
    assert!(on_leave_commands(MagPhase::Reported).is_empty());
}

/// Dopo un «Accetta» la scheda è cambiata: nessuna bussola di questa scheda
/// da confrontare, quindi nessun riavvio da offrire, solo il testo e
/// «Nuova calibrazione».
#[test]
fn another_board_after_accept_offers_no_reboot() {
    let mut s = ready();
    s.mag = MagView {
        phase: MagPhase::Finished(MagOutcome::Interrupted { accept_sent: true }),
        ..MagView::default()
    };
    let t = texts(&case("altra scheda", s));
    assert!(!has(&t, "Riavvia la FC"), "{t:?}");
    assert!(
        has(&t, "Nessuna bussola di questa scheda da confrontare"),
        "{t:?}"
    );
    assert!(has(&t, NEW), "{t:?}");
}

/// Sfera e suggerimento seguono la prima bussola della maschera: senza la
/// bussola 0 (COMPASS_USE a 0) non aspettano per sempre la bussola 0.
#[test]
fn the_sphere_follows_the_first_compass_of_the_mask() {
    let mut s = running(30, 40);
    let p = s.mag.progress.remove(&0);
    s.mag.mask = 0b10;
    if let Some(p) = p {
        s.mag.progress.insert(1, p);
    }
    let t = texts(&case("solo la bussola 1", s));
    assert!(!has(&t, "della bussola 0"), "{t:?}");
    assert!(
        has(&t, "Sfera, guida e suggerimento seguono la bussola 1"),
        "{t:?}"
    );
    // Il campo di RAW_IMU è sempre quello della bussola 0 (`send_raw_imu`).
    assert!(has(&t, "dalla bussola 0 (RAW_IMU)"), "{t:?}");
}

/// La soglia della fitness accanto alla bussola è il testo del core, lo
/// stesso della tabella: con `COMPASS_CAL_FIT` frazionario si legge uguale.
#[test]
fn the_compass_line_takes_the_fitness_limit_from_the_core() {
    let mut s = ready();
    s.params = copy(&with(&[("COMPASS_CAL_FIT", 12.5)]));
    let t = texts(&case("soglia frazionaria", s));
    assert!(
        has(&t, "fitness: fino a 12,5 mG (COMPASS_CAL_FIT)"),
        "{t:?}"
    );
    assert!(!has(&t, "13 mG"), "{t:?}");
    // L'attesa dell'avvio viene da START_DELAY_S.
    assert!(
        has(&t, &format!("la scheda aspetta {} s", START_DELAY_S as u32)),
        "{t:?}"
    );
}

// ---- Le altre prove ----

#[test]
fn only_what_makes_the_result_wrong_blocks() {
    let worst = by_name("condizioni tutte false");
    let rows = conditions(&worst.snap, false);
    let advice: Vec<&str> = rows
        .iter()
        .filter(|r| r.advice)
        .map(|r| r.label.as_str())
        .collect();
    for label in [
        "Bussola presente e sana",
        "Fix GPS 3D",
        "Batteria collegata",
        "Flusso EXTRA3",
        OUTDOORS,
    ] {
        assert!(
            advice.iter().any(|a| a.contains(label)),
            "{label}: {advice:?}"
        );
    }
    for label in [
        "Collegamento con la scheda",
        "Identità della scheda",
        "Drone disarmato",
        "Nessuna scrittura",
        "Nessun'altra procedura",
        "Joypad fermo",
        "Bussole da calibrare",
        "Eliche tolte",
    ] {
        assert!(!row(&rows, label).advice, "{label} deve bloccare");
    }
    // Con le sole buone pratiche false l'avvio resta acceso e manda la maschera.
    let mut c = case("consigli non seguiti", ready());
    c.snap.gps_fix = Some(1);
    c.snap.volt = None;
    c.snap.mag_health = Some(SensorState::Unhealthy);
    c.snap.params = copy(&with(&[("MAV1_EXTRA3", 0.0)]));
    c.outdoors = false;
    assert_eq!(
        press(&c, START),
        vec![CalRequest::Mag(MagRequest::Start { mask: 1 })]
    );
    let t = texts(&c);
    assert!(has(&t, "Puoi partire lo stesso"), "{t:?}");
    // Armato: spento, con il motivo.
    let t = texts(&worst);
    assert!(
        has(&t, "È già in corso la calibrazione degli accelerometri"),
        "{t:?}"
    );
    let mut armed = case("armata", ready());
    armed.snap.board.armed = Some(true);
    assert!(has(&texts(&armed), "Manca: Drone disarmato"));
}

#[test]
fn an_empty_mask_blocks_with_the_reason() {
    let mut c = case("nessuna bussola usata", ready());
    c.snap.params = copy(&with(&[("COMPASS_USE", 0.0)]));
    let rows = conditions(&c.snap, true);
    assert_eq!(row(&rows, "Bussole da calibrare").ok, Some(false));
    assert!(has(&texts(&c), "Manca: Bussole da calibrare"));
}

#[test]
fn the_progress_and_the_truth_are_the_board_s() {
    let t = texts(&by_name("in corso"));
    assert!(
        has(&t, "settori coperti 47/80 · 63 % · tentativo 1"),
        "{t:?}"
    );
    assert!(has(&t, "63 %"));
    assert!(has(&t, "non a sfera piena"), "{t:?}");
    assert!(has(&t, "Punta "), "il suggerimento: {t:?}");
    assert!(has(&t, "GIUSTO"), "61 °/s: {t:?}");
    assert!(has(&t, CANCEL));
    assert_eq!(
        press(&by_name("in corso"), CANCEL),
        vec![CalRequest::Mag(MagRequest::Cancel)]
    );
}

#[test]
fn stale_says_whether_the_board_ever_started() {
    let t = texts(&by_name("in corso, la scheda non ha avviato"));
    assert!(has(&t, "la scheda non ha avviato la calibrazione"), "{t:?}");
    let t = texts(&by_name("in corso, avanzamenti fermi, veloce"));
    assert!(
        has(
            &t,
            "MAG_CAL_PROGRESS non arriva da 3 s: controlla il flusso EXTRA3"
        ),
        "{t:?}"
    );
    assert!(has(&t, "VELOCE"));
}

#[test]
fn a_failure_gives_causes_advice_and_after_two_the_alternatives() {
    let c = by_name("rapporto fallito, alternative");
    let t = texts(&c);
    assert!(has(&t, "La scheda: residui oltre la soglia."), "{t:?}");
    assert!(has(
        &t,
        "Residui: Disturbi, copertura, cavi che si muovono (consiglio di G-Controller)"
    ));
    assert!(has(&t, ALTERNATIVES[3]), "{t:?}");
    // «Accetta» spento: solo con la riuscita della scheda.
    assert!(has(&t, "«Accetta» solo con la calibrazione riuscita"));
    assert_eq!(
        press(&c, DISCARD),
        vec![
            CalRequest::Mag(MagRequest::Cancel),
            CalRequest::Mag(MagRequest::Clear)
        ]
    );
    // Il primo fallimento non mostra le alternative, il secondo con una
    // causa in comune sì; una riuscita le dimentica.
    let mut page = Bussola::new();
    let s = c.snap.clone();
    let slots = s.slots();
    page.count_reports(&s.mag, &slots, &s.params);
    assert!(!page.alternatives);
    page.count_reports(&s.mag, &slots, &s.params);
    assert!(!page.alternatives, "la stessa sessione si conta una volta");
    let mut next = s.mag.clone();
    next.started_at = next.started_at.map(|t| t + Duration::from_secs(90));
    page.count_reports(&next, &slots, &s.params);
    assert!(page.alternatives);
    let ok = reported(&[fake_report(0)]);
    let mut ok_view = ok.mag.clone();
    ok_view.started_at = next.started_at.map(|t| t + Duration::from_secs(90));
    page.count_reports(&ok_view, &slots, &s.params);
    assert!(!page.alternatives);
}

#[test]
fn an_intermediate_code_is_not_an_outcome() {
    let t = texts(&by_name("rapporto con un codice intermedio"));
    assert!(has(&t, "non riconosciuto come esito"), "{t:?}");
    assert!(has(&t, "«Accetta» solo con la calibrazione riuscita"));
    let t = texts(&by_name("rapporto di una bussola non identificata"));
    assert!(has(&t, "bussola non identificata"), "{t:?}");
    assert!(has(&t, "Soglia non nota"), "{t:?}");
}

#[test]
fn an_ended_session_says_the_worker_s_reason() {
    for (name, o) in [
        ("annullata", MagOutcome::Cancelled { accept_sent: false }),
        ("senza risposta all'avvio", MagOutcome::NoAck),
        ("interrotta", MagOutcome::Interrupted { accept_sent: false }),
        ("scartato all'armamento", MagOutcome::Armed),
    ] {
        let c = by_name(name);
        assert!(has(&texts(&c), &o.text()), "{name}");
        assert_eq!(press(&c, RETRY), vec![CalRequest::Mag(MagRequest::Clear)]);
    }
}

#[test]
fn leaving_cancels_only_while_the_board_calibrates() {
    let cancel = vec![Command::Calib(CalRequest::Mag(MagRequest::Cancel))];
    assert_eq!(on_leave_commands(MagPhase::Running), cancel);
    assert_eq!(
        on_leave_commands(MagPhase::Starting { since: now() }),
        cancel
    );
    for phase in [
        MagPhase::Idle,
        MagPhase::Reported,
        MagPhase::Accepting { since: now() },
        MagPhase::Finished(MagOutcome::Accepted),
    ] {
        assert!(on_leave_commands(phase).is_empty(), "{phase:?}");
    }
}

#[test]
fn the_page_need_comes_from_the_board_prearm() {
    let mut s = ready();
    s.prearm = vec!["PreArm: Compass not calibrated".to_string()];
    assert_eq!(page_need(&s, Some(PieceStatus::Done)), Need::Mandatory);
    s.prearm = vec!["PreArm: Compass calibrated requires reboot".to_string()];
    assert_eq!(page_need(&s, Some(PieceStatus::Done)), Need::Reboot);
    assert_eq!(
        page_need(&MagSnapshot::default(), Some(PieceStatus::Done)),
        Need::Unknown
    );
}

// ---- La disposizione ----

/// La sfera resta almeno 300×300 nel pannello della rotazione a ogni
/// larghezza della colonna principale delle due finestre (da quella minima
/// delle calibrazioni, `MAIN_MIN`, a quella di 1000 px a colonna sola), e la
/// colonna delle bussole le sta accanto solo con il posto.
#[test]
fn the_sphere_stays_at_least_300_wide() {
    use super::progress::sphere_edge;
    // Il pannello toglie 16 px per lato alla colonna.
    let mut w = crate::calib_ui::MAIN_MIN - 32.0;
    while w <= 1100.0 {
        let (edge, side) = sphere_edge(w);
        assert!(edge >= 300.0, "{w}: lato {edge}");
        assert!(edge <= w, "{w}: lato {edge} oltre il pannello");
        if side {
            assert!(
                w - edge >= GUIDE_W + super::progress::GAP,
                "{w}: la guida accanto non ci sta"
            );
        }
        w += 7.0;
    }
}

/// La pagina intera in ogni stato di `cases`, alle due finestre, con le
/// regole di `testkit::check`; la sfera resta almeno 300×300.
fn sweep(kinds: &[ThemeKind], scales: &[f32]) {
    let gcs = Gcs::start(Box::new(|| {}));
    let all = cases();
    for &kind in kinds {
        for &ppp in scales {
            let ctx = testkit::context(kind, ppp);
            for size in SIZES {
                for c in &all {
                    let shot = drawn(c, &ctx, kind, size, &gcs);
                    let name = testkit::case(size, kind, ppp, &c.name);
                    testkit::check(&shot, &name);
                }
            }
        }
    }
}

#[test]
fn every_compass_state_is_clean() {
    sweep(&[ThemeKind::Light], &[1.0]);
}

#[test]
#[ignore = "spazzata completa: la lancia il coordinatore all'unione"]
fn every_compass_state_in_every_theme_and_scale() {
    sweep(&[ThemeKind::Dark, ThemeKind::Light], &testkit::SCALES);
}

// ---- La verifica dopo il riavvio ----

/// I parametri di questo avvio con il rapporto `r` salvato nell'istanza 0.
fn kept(r: &MagReport) -> HashMap<String, f32> {
    let mut p = bench();
    for (n, v) in gc_core::calib::mag::compared_values(r, 0) {
        p.insert(n.to_string(), v);
    }
    p
}

/// L'«Accetta» del rapporto del finto, poi il riavvio tornato e provato
/// dall'orologio della scheda, i parametri di questo avvio `params` riletti
/// per intero, la scheda in piano con il campo del finto.
fn verified(params: HashMap<String, f32>) -> MagSnapshot {
    let r = fake_report(0);
    let mut s = saved(MagOutcome::Accepted, reread_of(&r));
    s.params = copy(&params);
    s.reboot = RebootTrack {
        sent_at: Some(now() + Duration::from_secs(2)),
        back: true,
    };
    s.board_clock = Some((1_500, now() + Duration::from_secs(10)));
    s.download = Some(Download::Complete);
    s.imu_ms = Some(9_000);
    s
}

fn row_of<'a>(rows: &'a [crate::table::Row], check: &str) -> &'a crate::table::Row {
    rows.iter()
        .find(|r| r.check == check)
        .unwrap_or_else(|| panic!("nessuna riga «{check}»"))
}

#[test]
fn the_verification_waits_for_this_boot() {
    let ok = verified(kept(&fake_report(0)));
    assert!(verify::after_accept(&ok));
    assert_eq!(verify::Mode::AfterReboot.waiting(&ok), None);
    // Un riavvio di prima dell'«Accetta» non conta.
    let mut before = ok.clone();
    before.reboot.sent_at = Some(now() - Duration::from_secs(1));
    assert!(!verify::after_accept(&before));
    let mut not_back = ok.clone();
    not_back.reboot.back = false;
    assert!(verify::Mode::AfterReboot
        .waiting(&not_back)
        .is_some_and(|w| w.contains("aspetto che la scheda torni")));
    let mut no_clock = ok.clone();
    no_clock.board_clock = None;
    assert!(verify::Mode::AfterReboot
        .waiting(&no_clock)
        .is_some_and(|w| w.starts_with("Riavvio non provato")));
    let mut old = ok.clone();
    old.board_clock = Some((60_000, now() + Duration::from_secs(10)));
    assert!(verify::Mode::AfterReboot
        .waiting(&old)
        .is_some_and(|w| w.starts_with("Riavvio non avvenuto")));
    let mut running = ok.clone();
    running.download = Some(Download::Running {
        received: 300,
        total: 1200,
    });
    assert_eq!(
        verify::Mode::AfterReboot.waiting(&running).as_deref(),
        Some("Aspetto i parametri riletti dopo il riavvio: 300 di 1200.")
    );
    let mut lost = ok.clone();
    lost.board = BoardState::default();
    assert_eq!(
        verify::Mode::AfterReboot.waiting(&lost).as_deref(),
        Some(verify::LINK_LOST)
    );
    let mut who = ok;
    who.board.identity_confirmed = false;
    assert!(verify::Mode::AfterReboot
        .waiting(&who)
        .is_some_and(|w| w.starts_with("Identità della scheda")));
}

#[test]
fn the_parameters_of_this_boot_against_the_accepted_report() {
    let r = fake_report(0);
    let rows = verify::compass_rows(&verified(kept(&r)));
    let saved = row_of(&rows, "Bussola 0: calibrazione");
    assert_eq!(
        (saved.value.as_str(), saved.verdict),
        ("uguale al rapporto", Some(Verdict::Ok))
    );
    assert_eq!(
        row_of(&rows, "Bussola 0: uso per la prua").verdict,
        Some(Verdict::Ok)
    );
    assert_eq!(row_of(&rows, "Bussola 0: orientamento").verdict, None);
    // La scheda dopo il riavvio tiene altri offset: la riga lo dice con i
    // due valori.
    let mut p = kept(&r);
    p.insert("COMPASS_OFS_X".to_string(), 61.5);
    let rows = verify::compass_rows(&verified(p));
    let saved = row_of(&rows, "Bussola 0: calibrazione");
    assert_eq!(saved.verdict, Some(Verdict::Bad("Diversa")));
    assert_eq!(saved.value, "1 diverso");
    assert!(
        saved.source.contains("COMPASS_OFS_X 61,5 (rapporto 62)"),
        "{}",
        saved.source
    );
    // L'ID del sensore cambiato: nessuna istanza tiene la calibrazione.
    let mut p = kept(&r);
    p.insert("COMPASS_DEV_ID".to_string(), 1.0);
    let rows = verify::compass_rows(&verified(p));
    assert_eq!(
        row_of(&rows, "Bussola 0: calibrazione").verdict,
        Some(Verdict::Bad("Diversa"))
    );
    // Una bussola calibrata e poi esclusa: un consiglio, non un errore.
    let mut p = kept(&r);
    p.insert("COMPASS_USE".to_string(), 0.0);
    let rows = verify::compass_rows(&verified(p));
    assert_eq!(
        row_of(&rows, "Bussola 0: uso per la prua").verdict,
        Some(Verdict::Warn("Non usata"))
    );
}

#[test]
fn the_orientation_is_judged_only_where_the_accept_writes_it() {
    let mut r = fake_report(0);
    r.new_orientation = 4;
    let mut s = verified(kept(&r));
    s.mag.reports.insert(0, r.clone());
    // La bussola 0 del banco è esterna, COMPASS_AUTO_ROT 2: la rotazione
    // trovata si scrive.
    let mut p = kept(&r);
    p.insert("COMPASS_AUTO_ROT".to_string(), 2.0);
    p.insert("COMPASS_EXTERNAL".to_string(), 1.0);
    p.insert("COMPASS_ORIENT".to_string(), 4.0);
    s.params = copy(&p);
    let rows = verify::compass_rows(&s);
    assert_eq!(
        row_of(&rows, "Bussola 0: orientamento").verdict,
        Some(Verdict::Ok)
    );
    p.insert("COMPASS_ORIENT".to_string(), 0.0);
    s.params = copy(&p);
    let rows = verify::compass_rows(&s);
    assert_eq!(
        row_of(&rows, "Bussola 0: orientamento").verdict,
        Some(Verdict::Bad("Diverso"))
    );
}

#[test]
fn the_board_verdict_comes_from_its_prearm() {
    let rows = verify::verdict_rows(&[], Some(true), verify::Mode::AfterReboot);
    assert_eq!(rows.len(), 1);
    assert_eq!(
        (rows[0].value.as_str(), rows[0].verdict),
        (verify::NO_PREARM, None)
    );
    let rows = verify::verdict_rows(
        &[
            "PreArm: Compass not calibrated".to_string(),
            "PreArm: Compass not calibrated".to_string(),
            "PreArm: Throttle below failsafe".to_string(),
            "PreArm: Compasses inconsistent".to_string(),
        ],
        Some(false),
        verify::Mode::AfterReboot,
    );
    let got: Vec<_> = rows.iter().map(|r| (r.value.as_str(), r.verdict)).collect();
    assert_eq!(
        got,
        [
            ("Compass not calibrated", Some(Verdict::Bad("Da calibrare"))),
            ("Compasses inconsistent", Some(Verdict::Bad("Incoerenti"))),
        ]
    );
}

#[test]
fn the_live_field_against_the_firmware_limits() {
    let mut s = verified(kept(&fake_report(0)));
    s.field = Some([180.0, -40.0, 420.0]);
    s.attitude = Some(Attitude {
        roll: 0.0,
        pitch: 0.0,
        yaw: 0.0,
    });
    let rows = verify::live_rows(&s);
    let f = row_of(&rows, "Campo della bussola 0");
    assert_eq!((f.value.as_str(), f.verdict), ("459 mG", Some(Verdict::Ok)));
    let i = row_of(&rows, "Inclinazione misurata");
    assert_eq!((i.value.as_str(), i.verdict), ("+66,3°", None));
    // Una sola bussola nell'elenco: nessun accordo da giudicare.
    assert!(!rows
        .iter()
        .any(|r| r.check == "Accordo fra le bussole 0 e 1"));
    s.field = Some([900.0, 0.0, 0.0]);
    let rows = verify::live_rows(&s);
    assert_eq!(
        row_of(&rows, "Campo della bussola 0").verdict,
        Some(Verdict::Bad("Fuori"))
    );
    // Tre bussole: la 1 con la prua a 90° dalla 0.
    let mut s = verified(three());
    s.field = Some([200.0, 0.0, 400.0]);
    s.field2 = Some([0.0, 200.0, 400.0]);
    let rows = verify::live_rows(&s);
    let a = row_of(&rows, "Accordo fra le bussole 0 e 1");
    assert_eq!(a.verdict, Some(Verdict::Bad("Incoerenti")), "{}", a.value);
    assert_eq!(a.value, "37° · prua 90° · Δ 283 mG");
    s.field2 = None;
    let rows = verify::live_rows(&s);
    assert_eq!(row_of(&rows, "Accordo fra le bussole 0 e 1").verdict, None);
    assert_eq!(
        row_of(&rows, "Campo della bussola 1").value,
        verify::NOT_READ
    );
}

/// Il giro lento con `n` campioni del finto in piano, |B| da 470 a 490.
fn spun(n: u64) -> verify::Checks {
    let mut c = verify::Checks::default();
    c.apply(verify::CheckAction::SpinStart);
    let mut s = verified(kept(&fake_report(0)));
    s.attitude = Some(Attitude {
        roll: 0.0,
        pitch: 0.0,
        yaw: 0.0,
    });
    for k in 0..n {
        let b = 470.0 + (k % 3) as f32 * 10.0;
        s.field = Some([b * 0.5, 0.0, b * 0.866_025_4]);
        s.imu_ms = Some(10_000 + k * 40);
        c.feed(&s);
        // Lo stesso campione ridisegnato non conta di nuovo.
        c.feed(&s);
    }
    c
}

#[test]
fn the_slow_spin_counts_each_sample_once_and_judges_with_enough() {
    let few = spun(10);
    assert_eq!(few.spin.stats().map(|s| s.samples), Some(10));
    let rows = verify::spin_rows(few.spin.stats());
    assert!(rows.iter().all(|r| r.verdict.is_none()), "{rows:?}");
    let enough = spun(60);
    let rows = verify::spin_rows(enough.spin.stats());
    let b = row_of(&rows, "Dispersione di |B|");
    assert_eq!((b.value.as_str(), b.verdict), ("4,2 %", Some(Verdict::Ok)));
    assert!(
        b.source.contains("tolleranza della procedura"),
        "{}",
        b.source
    );
    // «Fine» ferma la raccolta: i campioni dopo non contano.
    let mut c = enough;
    c.apply(verify::CheckAction::SpinStop);
    let mut s = verified(kept(&fake_report(0)));
    s.field = Some([900.0, 0.0, 0.0]);
    s.attitude = Some(Attitude {
        roll: 0.0,
        pitch: 0.0,
        yaw: 0.0,
    });
    s.imu_ms = Some(99_000);
    c.feed(&s);
    assert_eq!(c.spin.stats().map(|s| s.samples), Some(60));
}

#[test]
fn walking_compares_heading_and_gps_course_with_a_3d_fix() {
    let mut c = verify::Checks::default();
    c.apply(verify::CheckAction::WalkStart);
    let mut s = verified(kept(&fake_report(0)));
    for k in 0..60u64 {
        s.course = Some(gc_core::vehicle::GpsCourse {
            at_ms: 20_000 + k * 200,
            cog_deg: Some(90.0),
            speed_m_s: Some(1.3),
        });
        s.attitude = Some(Attitude {
            roll: 0.0,
            pitch: 0.0,
            yaw: 104f32.to_radians(),
        });
        c.feed(&s);
    }
    let rows = verify::walk_rows(&c.walk);
    let h = row_of(&rows, "Prua contro rotta GPS");
    assert_eq!(
        (h.value.as_str(), h.verdict),
        ("+14,0°", Some(Verdict::Warn("Oltre")))
    );
    // Senza il fix 3D nessun campione.
    let mut c = verify::Checks::default();
    c.apply(verify::CheckAction::WalkStart);
    s.gps_fix = Some(2);
    c.feed(&s);
    assert_eq!(c.walk.samples(), 0);
}

#[test]
fn the_page_shows_the_verification_after_the_reboot() {
    let t = texts(&by_name(
        "verifica: parametri diversi dal rapporto, tre bussole",
    ));
    assert!(has(&t, verify::TITLE), "{t:?}");
    assert!(has(&t, "Compass not calibrated"), "{t:?}");
    assert!(has(&t, "Bussola 1: calibrazione"), "{t:?}");
    assert!(has(&t, "3 diversi"), "{t:?}");
    let t = texts(&by_name("verifica in attesa dei parametri"));
    assert!(has(&t, verify::NOT_YET), "{t:?}");
    assert!(!has(&t, "Bussola 0: calibrazione"), "{t:?}");
}

/// I casi della verifica: in attesa, riuscita con il giro lento a metà, e il
/// caso peggiore con tre bussole, parametri diversi, PreArm, accordo rotto,
/// giro lento giudicato e la prua senza fix.
fn verify_cases() -> Vec<Case> {
    let mut wait = verified(kept(&fake_report(0)));
    wait.download = Some(Download::Running {
        received: 512,
        total: 1187,
    });
    let mut ok = case("verifica riuscita", verified(kept(&fake_report(0))));
    ok.snap.prearm_ok = Some(true);
    ok.checks = spun(12);
    let reports = [fake_report(0), fake_report(1), fake_report(2)];
    let mut worst = verified(three());
    for r in &reports {
        worst.mag.reports.insert(r.compass_id, r.clone());
    }
    worst.mag.mask = 0b111;
    let mut p = three();
    for r in &reports {
        for (n, v) in gc_core::calib::mag::compared_values(r, r.compass_id) {
            p.insert(n.to_string(), v);
        }
    }
    p.insert("COMPASS_OFS2_X".to_string(), -1234.567);
    p.insert("COMPASS_DIA2_Y".to_string(), 0.987_654_3);
    p.insert("COMPASS_SCALE2".to_string(), 1.234_567);
    p.insert("COMPASS_USE3".to_string(), 0.0);
    worst.params = copy(&p);
    worst.field = Some([-650.0, 120.0, 540.0]);
    worst.field2 = Some([10.0, -640.0, 520.0]);
    worst.gps_fix = Some(1);
    worst.gps_position = None;
    worst.prearm = vec![
        "PreArm: Compass not calibrated".to_string(),
        "PreArm: Check mag field: 912, max 875, min 185".to_string(),
        "PreArm: Compasses inconsistent".to_string(),
    ];
    let mut bad = case(
        "verifica: parametri diversi dal rapporto, tre bussole",
        worst,
    );
    bad.checks = spun(60);
    bad.checks.apply(verify::CheckAction::SpinStop);
    bad.checks.apply(verify::CheckAction::WalkStart);
    bad.sim = true;
    let mut expired = case("verifica: modello scaduto", verified(kept(&fake_report(0))));
    expired.snap.year = Some(2031.2);
    vec![
        case("verifica in attesa dei parametri", wait),
        ok,
        bad,
        expired,
    ]
}

/// Le righe del modello nella verifica: inclinazione attesa e |ΔI| contro
/// 3° (oltre è un consiglio, mai «sbagliato»), l'intensità del modello
/// accanto alla misurata senza giudizio; senza fix 3D «Serve il fix GPS
/// 3D» e «—»; fuori dal 2025,0–2030,0 «modello scaduto» in parole.
#[test]
fn the_model_rows_of_the_verification() {
    let f = expected_field(
        BENCH_SPOT.lat_deg,
        BENCH_SPOT.lon_deg,
        f64::from(BENCH_SPOT.alt_msl_m) / 1000.0,
        YEAR,
    )
    .unwrap();
    let mut s = verified(kept(&fake_report(0)));
    s.attitude = Some(Attitude {
        roll: 0.0,
        pitch: 0.0,
        yaw: 0.0,
    });
    let at = |dip: f64| {
        let d = dip.to_radians();
        Some([(480.0 * d.cos()) as f32, 0.0, (480.0 * d.sin()) as f32])
    };
    s.field = at(f.inclination_deg + 1.3);
    let rows = verify::live_rows(&s);
    let want = format!("+{}°", crate::fmt::num(Some(f.inclination_deg), 1));
    let expected = row_of(&rows, "Inclinazione attesa");
    assert_eq!(expected.value, want);
    assert!(
        expected.source.contains("modello WMM2025 (NOAA)"),
        "{}",
        expected.source
    );
    assert_eq!(expected.verdict, None);
    let d = row_of(&rows, "Differenza d'inclinazione");
    assert_eq!((d.value.as_str(), d.verdict), ("+1,3°", Some(Verdict::Ok)));
    let b = row_of(&rows, "Intensità del modello");
    assert_eq!(
        b.value,
        format!("{} mG", crate::fmt::num(Some(f.total_mgauss()), 0))
    );
    assert!(b.source.contains("non è un controllo"), "{}", b.source);
    assert_eq!(b.verdict, None);
    s.field = at(f.inclination_deg - 3.5);
    let rows = verify::live_rows(&s);
    let d = row_of(&rows, "Differenza d'inclinazione");
    assert_eq!(
        (d.value.as_str(), d.verdict),
        ("−3,5°", Some(Verdict::Warn("Oltre")))
    );
    // Senza fix 3D.
    let mut none = s.clone();
    none.gps_position = None;
    for r in verify::live_rows(&none).iter().filter(|r| {
        r.check.contains("modello") || r.check.contains("attesa") || r.check.contains("Differenza")
    }) {
        assert_eq!(r.value, "—", "{}", r.check);
        assert!(r.source.starts_with(verify::NEEDS_FIX), "{}", r.source);
        assert_eq!(r.verdict, None);
    }
    // Modello scaduto, e prima della sua epoca: detto in parole.
    for (year, words) in [(2030.0, "modello scaduto"), (2024.9, "prima del 2025,0")] {
        let mut old = s.clone();
        old.year = Some(year);
        let rows = verify::live_rows(&old);
        let r = row_of(&rows, "Inclinazione attesa");
        assert_eq!(r.value, "—");
        assert!(r.source.contains(words), "{year}: {}", r.source);
        assert_eq!(row_of(&rows, "Differenza d'inclinazione").verdict, None);
    }
}

/// La riga della linea del campo nella rotazione guidata: solo con il fix
/// 3D e dentro il modello, altrimenti non c'è; a sud dell'equatore
/// magnetico scende verso sud. La posizione non si scrive mai.
#[test]
fn the_field_line_needs_a_fix_and_the_model() {
    let f = expected_field(
        BENCH_SPOT.lat_deg,
        BENCH_SPOT.lon_deg,
        f64::from(BENCH_SPOT.alt_msl_m) / 1000.0,
        YEAR,
    )
    .unwrap();
    let want = format!(
        "La linea del campo scende verso nord di {}° sotto l'orizzonte (modello WMM2025 (NOAA) alla posizione GPS e alla data del PC)",
        crate::fmt::num(Some(f.inclination_deg), 1)
    );
    let run = by_guide("guida: muso giù");
    let t = texts(&run);
    assert!(t.contains(&want), "«{want}» in {t:?}");
    let line = |c: &Case| {
        texts(c)
            .into_iter()
            .any(|d| d.starts_with("La linea del campo"))
    };
    let mut nofix = by_guide("guida: muso giù");
    nofix.snap.gps_position = None;
    assert!(!line(&nofix));
    let mut old = by_guide("guida: muso giù");
    old.snap.year = Some(2030.5);
    assert!(!line(&old));
    let mut south = by_guide("guida: muso giù");
    south.snap.gps_position = Some(GpsPosition {
        lat_deg: -45.0,
        lon_deg: 170.0,
        alt_msl_m: 0.0,
    });
    assert!(
        texts(&south)
            .iter()
            .any(|d| d.starts_with("La linea del campo scende verso sud di ")),
        "{:?}",
        texts(&south)
    );
    // La posizione non compare in nessun testo della pagina.
    let mut all = vec![run];
    all.extend(verify_cases());
    for c in &all {
        for d in texts(c) {
            for spot in ["45,43", "45.43", "10,99", "10.99", "45,4", "10,9"] {
                assert!(!d.contains(spot), "{}: «{d}»", c.name);
            }
        }
    }
}

/// Lo stesso ingresso dà lo stesso disegno: ogni stato della verifica,
/// ridisegnato con la stessa pagina (che ricorda il giro lento e la prua)
/// nello stesso contesto, mette gli stessi testi negli stessi posti, e un
/// campione già contato non si conta di nuovo. Gli stati della verifica
/// vogliono la telemetria che arriva: la prova di `app::frames`, che porta il
/// collegamento solo negli stati senza dati che cambiano, non li raggiunge.
#[test]
fn the_same_verification_input_draws_the_same_frame() {
    SHARED.with(|(gcs, ctx)| {
        for c in verify_cases() {
            let t = tokens(ThemeKind::Dark);
            let mut page = page_of(&c);
            let inp = inputs(&c);
            let frame = |page: &mut Bussola| {
                testkit::draw(ctx, SIZES[1], ScrollStyle::solid(), |ui| {
                    page.draw(ui, &t, &inp, gcs);
                })
                .texts
            };
            let first = frame(&mut page);
            let counted = page.checks.clone();
            for n in 0..3 {
                assert!(frame(&mut page) == first, "{}, giro {n}", c.name);
            }
            assert_eq!(page.checks, counted, "{}", c.name);
        }
    });
}

// ---- Giro di correzione 1 ----

/// I campi della bussola 0 e 1 a 90° uno dall'altro: l'accordo è rotto.
fn apart(s: &mut MagSnapshot) {
    s.field = Some([200.0, 0.0, 400.0]);
    s.field2 = Some([0.0, 200.0, 400.0]);
}

/// L'accordo fra le bussole 0 e 1 di `s`.
fn agreement(s: &MagSnapshot) -> (String, String, Option<Verdict>) {
    let rows = verify::live_rows(s);
    let a = row_of(&rows, "Accordo fra le bussole 0 e 1");
    (a.value.clone(), a.source.clone(), a.verdict)
}

#[test]
fn the_use_row_reads_the_parameter_of_the_priority_not_of_the_instance() {
    // La priorità 0 sta sul secondo sensore (istanza 1): `COMPASS_USE` è
    // della priorità, quindi per la bussola 0 vale `COMPASS_USE`, non
    // `COMPASS_USE2` (`_use_for_yaw` per `Priority`, master).
    let r = fake_report(0);
    let mut p = three();
    p.insert("COMPASS_PRIO1_ID".to_string(), DEV_B);
    p.insert("COMPASS_PRIO2_ID".to_string(), 658_953.0);
    p.insert("COMPASS_USE".to_string(), 1.0);
    p.insert("COMPASS_USE2".to_string(), 0.0);
    for (n, v) in gc_core::calib::mag::compared_values(&r, 1) {
        p.insert(n.to_string(), v);
    }
    let rows = verify::compass_rows(&verified(p));
    assert_eq!(
        row_of(&rows, "Bussola 0: calibrazione").verdict,
        Some(Verdict::Ok)
    );
    let used = row_of(&rows, "Bussola 0: uso per la prua");
    assert_eq!(
        (used.value.as_str(), used.verdict),
        ("COMPASS_USE = 1", Some(Verdict::Ok))
    );
}

#[test]
fn a_compass_the_board_does_not_use_gets_no_verdict() {
    // Il campo: con `COMPASS_USE` 0 la scheda non controlla la fascia
    // (`compass_checks` esce subito, master).
    let mut p = kept(&fake_report(0));
    p.insert("COMPASS_USE".to_string(), 0.0);
    let mut s = verified(p.clone());
    s.field = Some([900.0, 0.0, 0.0]);
    let rows = verify::live_rows(&s);
    let f = row_of(&rows, "Campo della bussola 0");
    assert_eq!((f.value.as_str(), f.verdict), ("900 mG", None));
    assert!(
        f.source
            .contains("non usa la bussola 0 per la prua (COMPASS_USE = 0) e non la controlla"),
        "{}",
        f.source
    );
    // Il parametro non letto non dà un verdetto.
    p.remove("COMPASS_USE");
    let mut s = verified(p);
    s.field = Some([900.0, 0.0, 0.0]);
    let rows = verify::live_rows(&s);
    let f = row_of(&rows, "Campo della bussola 0");
    assert_eq!(f.verdict, None);
    assert!(f.source.contains("COMPASS_USE non letto"), "{}", f.source);
    // L'accordo: la scheda salta le bussole con `COMPASS_USE*` 0
    // (`Compass::consistent`, master).
    let mut both = verified(three());
    apart(&mut both);
    assert_eq!(agreement(&both).2, Some(Verdict::Bad("Incoerenti")));
    for (name, which) in [("COMPASS_USE2", 1), ("COMPASS_USE", 0)] {
        let mut p = three();
        p.insert(name.to_string(), 0.0);
        let mut s = verified(p);
        apart(&mut s);
        let (value, source, verdict) = agreement(&s);
        assert_eq!(verdict, None, "{name}");
        assert_eq!(value, "37° · prua 90° · Δ 283 mG", "{name}");
        assert!(
            source.contains(&format!(
                "non usa la bussola {which} per la prua ({name} = 0) e non la controlla"
            )),
            "{source}"
        );
    }
}

#[test]
fn the_third_compass_says_its_agreement_is_not_checked() {
    let mut s = verified(three());
    apart(&mut s);
    let rows = verify::live_rows(&s);
    let c = row_of(&rows, "Accordo con la bussola 2");
    assert_eq!((c.value.as_str(), c.verdict), ("non controllato", None));
    assert!(c.source.contains("SCALED_IMU3 non chiesto"), "{}", c.source);
    assert!(
        c.source.contains("«Compasses inconsistent»"),
        "{}",
        c.source
    );
    // Con due bussole la riga non c'è.
    let mut p = three();
    p.remove("COMPASS_PRIO3_ID");
    let mut s = verified(p);
    apart(&mut s);
    assert!(!verify::live_rows(&s)
        .iter()
        .any(|r| r.check == "Accordo con la bussola 2"));
}

#[test]
fn the_board_numbers_its_compasses_from_one_and_the_walk_names_its_heading() {
    let rows = verify::verdict_rows(
        &["PreArm: Compass 1 not healthy".to_string()],
        None,
        verify::Mode::AfterReboot,
    );
    assert!(rows[0].source.contains("da 1"), "{}", rows[0].source);
    let rows = verify::walk_rows(&gc_core::calc::mag_check::HeadingCheck::default());
    let h = row_of(&rows, "Prua contro rotta GPS");
    assert!(h.source.contains("EKF"), "{}", h.source);
}

#[test]
fn no_text_of_the_page_has_two_spaces_in_a_row() {
    for c in cases() {
        for t in texts(&c) {
            assert!(!t.contains("  "), "{}: «{t}»", c.name);
        }
    }
}

#[test]
fn the_collections_reset_when_the_phase_changes() {
    SHARED.with(|(gcs, ctx)| {
        let t = tokens(ThemeKind::Dark);
        let c = by_name("verifica riuscita");
        let mut page = page_of(&c);
        assert!(page.checks.spin.stats().is_some());
        let other = by_name("pronta");
        testkit::draw(ctx, SIZES[1], ScrollStyle::solid(), |ui| {
            page.draw(ui, &t, &inputs(&other), gcs);
        });
        assert_eq!(page.checks, verify::Checks::default());
    });
}

#[test]
fn the_collections_reset_when_leaving() {
    SHARED.with(|(gcs, _)| {
        let mut page = page_of(&by_name("verifica riuscita"));
        assert!(page.checks.spin.stats().is_some());
        page.on_leave(gcs);
        assert_eq!(page.checks, verify::Checks::default());
    });
}

#[test]
fn the_collections_wait_for_the_verification() {
    SHARED.with(|(gcs, ctx)| {
        let t = tokens(ThemeKind::Dark);
        let mut snap = verified(kept(&fake_report(0)));
        snap.download = Some(Download::Running {
            received: 1,
            total: 2,
        });
        snap.field = Some([180.0, -40.0, 420.0]);
        snap.attitude = Some(Attitude {
            roll: 0.0,
            pitch: 0.0,
            yaw: 0.0,
        });
        let mut c = case("verifica in attesa", snap);
        c.checks.apply(verify::CheckAction::SpinStart);
        let mut page = page_of(&c);
        let draw = |page: &mut Bussola, c: &Case| {
            testkit::draw(ctx, SIZES[1], ScrollStyle::solid(), |ui| {
                page.draw(ui, &t, &inputs(c), gcs);
            });
        };
        draw(&mut page, &c);
        assert_eq!(page.checks.spin.stats(), None, "in attesa non si raccoglie");
        c.snap.download = Some(Download::Complete);
        draw(&mut page, &c);
        assert_eq!(page.checks.spin.stats().map(|s| s.samples), Some(1));
    });
}

// ---- La verifica della calibrazione già salvata ----

/// La scheda pronta con i parametri scaricati per intero, senza «Accetta»
/// né riavvio in questa sessione.
fn downloaded() -> MagSnapshot {
    MagSnapshot {
        download: Some(Download::Complete),
        imu_ms: Some(9_000),
        ..ready()
    }
}

/// La verifica della calibrazione salvata aperta: riuscita con il giro lento
/// a metà, e in attesa dei parametri.
fn saved_check_cases() -> Vec<Case> {
    let mut ok = case("verifica della calibrazione salvata", downloaded());
    ok.snap.prearm_ok = Some(true);
    ok.verifying = true;
    ok.checks = spun(12);
    let mut wait = case(
        "verifica della calibrazione salvata in attesa dei parametri",
        MagSnapshot {
            download: Some(Download::Running {
                received: 512,
                total: 1187,
            }),
            ..downloaded()
        },
    );
    wait.verifying = true;
    vec![ok, wait]
}

#[test]
fn the_saved_check_waits_only_for_the_link_and_the_parameters() {
    let s = downloaded();
    assert_eq!(verify::Mode::Saved.waiting(&s), None);
    // Dopo il riavvio la stessa scheda aspetterebbe il riavvio.
    assert!(verify::Mode::AfterReboot.waiting(&s).is_some());
    let mut running = s.clone();
    running.download = Some(Download::Running {
        received: 300,
        total: 1200,
    });
    assert_eq!(
        verify::Mode::Saved.waiting(&running).as_deref(),
        Some("Aspetto i parametri della scheda: 300 di 1200.")
    );
    let mut none = s.clone();
    none.download = None;
    assert_eq!(
        verify::Mode::Saved.waiting(&none).as_deref(),
        Some("Aspetto lo scaricamento dei parametri della scheda.")
    );
    let mut lost = s.clone();
    lost.board = BoardState::default();
    assert_eq!(
        verify::Mode::Saved.waiting(&lost).as_deref(),
        Some(verify::LINK_LOST)
    );
    let mut who = s;
    who.board.identity_confirmed = false;
    assert!(verify::Mode::Saved
        .waiting(&who)
        .is_some_and(|w| w.starts_with("Identità della scheda")));
}

#[test]
fn the_saved_check_reads_the_prearm_of_now() {
    let rows = verify::verdict_rows(&[], None, verify::Mode::Saved);
    assert!(
        rows[0].source.contains("in questo momento"),
        "{}",
        rows[0].source
    );
    assert!(!rows[0].source.contains("riavvio"), "{}", rows[0].source);
}

#[test]
fn the_saved_check_opens_from_its_button_and_closes() {
    let c = by_name("pronta");
    let (page, requests) = press_on(&c, verify::CHECK);
    assert!(page.verifying);
    assert!(requests.is_empty(), "la verifica non manda comandi");
    let open = by_name("verifica della calibrazione salvata");
    let (page, requests) = press_on(&open, verify::CLOSE);
    assert!(!page.verifying);
    assert_eq!(page.checks, verify::Checks::default());
    assert!(requests.is_empty());
}

#[test]
fn the_page_shows_the_saved_check_without_the_report() {
    let t = texts(&by_name("pronta"));
    assert!(has(&t, verify::CHECK), "{t:?}");
    assert!(has(&t, START), "{t:?}");
    let t = texts(&by_name("verifica della calibrazione salvata"));
    for part in [
        verify::SAVED_TITLE,
        verify::CLOSE,
        verify::NO_PREARM,
        "Campo della bussola 0",
        "Differenza d'inclinazione",
        verify::SPIN_TITLE,
        verify::WALK_TITLE,
    ] {
        assert!(has(&t, part), "{part}: {t:?}");
    }
    // Nessun rapporto da confrontare, e niente avvio a verifica aperta.
    assert!(!has(&t, "Bussola 0: calibrazione"), "{t:?}");
    assert!(!has(&t, START), "{t:?}");
    let t = texts(&by_name(
        "verifica della calibrazione salvata in attesa dei parametri",
    ));
    assert!(has(&t, verify::NOT_YET), "{t:?}");
    assert!(!has(&t, "Campo della bussola 0"), "{t:?}");
    let t = texts(&by_name("senza collegamento"));
    assert!(has(&t, verify::OFFLINE), "{t:?}");
}

#[test]
fn the_saved_check_collects_only_while_open() {
    SHARED.with(|(gcs, ctx)| {
        let t = tokens(ThemeKind::Dark);
        let mut c = case("verifica aperta", downloaded());
        c.verifying = true;
        c.checks.apply(verify::CheckAction::SpinStart);
        let mut page = page_of(&c);
        testkit::draw(ctx, SIZES[1], ScrollStyle::solid(), |ui| {
            page.draw(ui, &t, &inputs(&c), gcs);
        });
        assert_eq!(page.checks.spin.stats().map(|s| s.samples), Some(1));
        // Chiusa, la stessa pagina non raccoglie.
        let mut closed = page_of(&c);
        closed.verifying = false;
        closed.checks.apply(verify::CheckAction::SpinStart);
        testkit::draw(ctx, SIZES[1], ScrollStyle::solid(), |ui| {
            closed.draw(ui, &t, &inputs(&c), gcs);
        });
        assert_eq!(closed.checks.spin.stats(), None);
        // Uscendo dalla pagina la verifica si chiude.
        page.on_leave(gcs);
        assert!(!page.verifying);
    });
}

#[test]
fn the_saved_check_closes_when_the_phase_changes() {
    SHARED.with(|(gcs, ctx)| {
        let t = tokens(ThemeKind::Dark);
        let mut page = page_of(&by_name("verifica della calibrazione salvata"));
        assert!(page.verifying);
        let other = by_name("in corso");
        testkit::draw(ctx, SIZES[1], ScrollStyle::solid(), |ui| {
            page.draw(ui, &t, &inputs(&other), gcs);
        });
        assert!(!page.verifying);
    });
}

/// I parametri di questo avvio con `COMPASS_DEV_ID` non noto: non riletto,
/// o in dubbio.
struct NoDevId {
    values: HashMap<String, f32>,
    doubt: Option<gc_core::checks::Doubt>,
}

impl gc_core::checks::ParamLookup for NoDevId {
    fn value(&self, name: &str) -> Option<f32> {
        self.values
            .get(name)
            .filter(|_| name != "COMPASS_DEV_ID")
            .copied()
    }
    fn kind(&self, name: &str) -> Option<mavlink::dialects::ardupilotmega::MavParamType> {
        self.value(name)
            .map(|_| mavlink::dialects::ardupilotmega::MavParamType::MAV_PARAM_TYPE_REAL32)
    }
    fn all_read(&self) -> bool {
        false
    }
    fn doubt(&self, name: &str) -> Option<gc_core::checks::Doubt> {
        self.doubt.filter(|_| name == "COMPASS_DEV_ID")
    }
}

#[test]
fn the_saved_row_without_a_verdict_when_the_id_is_not_known_or_not_found() {
    use gc_core::checks::Doubt;
    let r = fake_report(0);
    for (doubt, word) in [
        (None, verify::NOT_READ),
        (Some(Doubt::Uncertain), verify::IN_DOUBT),
    ] {
        let mut s = verified(kept(&r));
        s.params = copy_of(&NoDevId {
            values: kept(&r),
            doubt,
        });
        let rows = verify::compass_rows(&s);
        let saved = row_of(&rows, "Bussola 0: calibrazione");
        assert_eq!((saved.value.as_str(), saved.verdict), (word, None));
    }
    let mut p = kept(&r);
    p.insert("COMPASS_DEV_ID".to_string(), 1.0);
    let rows = verify::compass_rows(&verified(p));
    let saved = row_of(&rows, "Bussola 0: calibrazione");
    assert_eq!(
        (saved.value.as_str(), saved.verdict),
        ("ID non trovato", Some(Verdict::Bad("Diversa")))
    );
}

fn copy_of(p: &dyn gc_core::checks::ParamLookup) -> ParamCopy {
    ParamCopy::of(p, param_names())
}

#[test]
fn the_verification_says_why_it_waits_in_words() {
    let ok = verified(kept(&fake_report(0)));
    // Il riavvio non è avvenuto: i due tempi e che cosa fare.
    let mut old = ok.clone();
    old.board_clock = Some((60_000, now() + Duration::from_secs(10)));
    let w = verify::Mode::AfterReboot.waiting(&old).unwrap_or_default();
    assert!(w.contains("accesa da 60,0 s"), "{w}");
    assert!(w.ends_with("Riavvia la FC di nuovo."), "{w}");
    // Il collegamento caduto dopo il ritorno: la pagina lo dice e non
    // mostra la tabella.
    let mut lost = ok;
    lost.board.connected = false;
    let t = texts(&case("verifica senza collegamento", lost));
    assert!(has(&t, verify::LINK_LOST), "{t:?}");
    assert!(!has(&t, "Bussola 0: calibrazione"), "{t:?}");
}

#[test]
fn a_prearm_while_arming_is_the_board_verdict_too() {
    let rows = verify::verdict_rows(
        &["Arm: Compass not calibrated".to_string()],
        None,
        verify::Mode::AfterReboot,
    );
    assert_eq!(
        (rows[0].value.as_str(), rows[0].verdict),
        ("Compass not calibrated", Some(Verdict::Bad("Da calibrare")))
    );
}

/// L'altra procedura della pagina viene da `calib_ui::other_flow`, come nelle
/// altre pagine: la bussola e il suo rapporto sono della pagina, gli
/// accelerometri e la prova dei motori no.
#[test]
fn the_other_flow_is_the_common_one() {
    use gc_core::calib::accel::AccelPhase;
    use gc_core::calib::motors::MotorPhase;
    use gc_core::link::Shared;
    let mut s = Shared::default();
    assert_eq!(MagSnapshot::read(&s, SystemTime::now()).other_flow, None);
    s.calib.mag.phase = MagPhase::Reported;
    assert_eq!(MagSnapshot::read(&s, SystemTime::now()).other_flow, None);
    s.calib.motors.phase = MotorPhase::Stopping {
        sends: 1,
        since: Instant::now(),
    };
    assert_eq!(
        MagSnapshot::read(&s, SystemTime::now()).other_flow,
        Some(Flow::Motors)
    );
    s.calib.accel.phase = AccelPhase::WaitingFirstPose;
    assert_eq!(
        MagSnapshot::read(&s, SystemTime::now()).other_flow,
        Some(Flow::Accel)
    );
}
