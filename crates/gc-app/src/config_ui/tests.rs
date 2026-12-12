use std::collections::{BTreeSet, HashMap};
use std::time::{Duration, SystemTime};

use eframe::egui::style::ScrollStyle;
use eframe::egui::{self, Event, Modifiers, PointerButton, Pos2, RawInput, Rect, Vec2};
use gc_core::checks::{Doubt, ParamLookup, PieceReport, PieceStatus};
use gc_core::config::{plan, Before, Refusal};
use gc_core::link::{BoardIdentity, BoardUid, Gcs};
use gc_core::params::meta::MetaDb;
use gc_core::profile::{Profile, Recommended};
use mavlink::dialects::ardupilotmega::MavParamType;

use super::*;
use crate::calib_ui::CalLayout;
use crate::testkit::{self, SIZES};
use crate::theme::{tokens, ThemeKind};
use crate::widgets::PANEL_GAP;

const TELAIO: &str = "Telaio e verso della scheda";

/// Parametri di prova: valori, dubbi e «tutti letti».
struct Lookup {
    values: HashMap<String, f32>,
    doubt: HashMap<String, Doubt>,
    all_read: bool,
}

impl Lookup {
    fn new(values: &[(&str, f32)], all_read: bool) -> Lookup {
        Lookup {
            values: values.iter().map(|(n, v)| (n.to_string(), *v)).collect(),
            doubt: HashMap::new(),
            all_read,
        }
    }

    fn doubting(mut self, name: &str, d: Doubt) -> Lookup {
        self.doubt.insert(name.to_string(), d);
        self
    }
}

impl ParamLookup for Lookup {
    fn value(&self, name: &str) -> Option<f32> {
        if self.doubt.contains_key(name) {
            return None;
        }
        self.values.get(name).copied()
    }
    fn kind(&self, name: &str) -> Option<MavParamType> {
        self.value(name)
            .map(|_| MavParamType::MAV_PARAM_TYPE_REAL32)
    }
    fn all_read(&self) -> bool {
        self.all_read
    }
    fn doubt(&self, name: &str) -> Option<Doubt> {
        self.doubt.get(name).copied()
    }
}

fn board(uid: u64) -> Option<BoardIdentity> {
    Some(BoardIdentity {
        system: 1,
        component: 1,
        uid: BoardUid::Known { uid, uid2: [0; 18] },
    })
}

fn wanted(items: &[(&str, f32)]) -> Vec<(String, f32)> {
    items.iter().map(|(n, v)| (n.to_string(), *v)).collect()
}

/// Quello che serve a un `PageCx` di prova: il collegamento fermo, il profilo,
/// la finestra finta, il pilota a passi.
struct Bench {
    gcs: Gcs,
    profile: Profile,
    window: eframe::Frame,
    pilot: gc_core::pilot::runtime::PilotHandle,
}

impl Bench {
    fn new() -> Bench {
        Bench {
            gcs: Gcs::start(Box::new(|| {})),
            profile: Profile::embedded(),
            window: eframe::Frame::_new_kittest(),
            pilot: crate::banner::tests::stepped_pilot().0,
        }
    }

    /// `f` con un `PageCx` di prova; dà quello che la pagina ha lasciato in
    /// `handoff` e `goto`.
    fn with_cx(&self, f: impl FnOnce(&mut PageCx)) -> (Option<Handoff>, Option<String>) {
        let t = tokens(ThemeKind::Dark);
        let mut map_key = crate::keystore::MapKey::user();
        let status = self.pilot.status();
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
            esc: &mut crate::pages::EscStore::load(None),
            rail_settled: true,
            pilot: &self.pilot,
            pilot_status: &status,
            vehicle: None,
            fake_pad: None,
            handoff: None,
            now: std::time::Instant::now(),
            wall: std::time::SystemTime::now(),
        };
        f(&mut cx);
        (cx.handoff, cx.goto)
    }
}

#[test]
fn propose_sends_the_handoff_and_opens_parametri() {
    let bench = Bench::new();
    let params = Lookup::new(&[("AHRS_ORIENTATION", 0.0), ("FRAME_CLASS", 1.0)], true);
    let mut p = Proposer::default();
    let (handoff, goto) = bench.with_cx(|cx| {
        p.propose_with(
            cx,
            TELAIO,
            &wanted(&[("AHRS_ORIENTATION", 4.0), ("FRAME_CLASS", 1.0)]),
            &params,
            board(7),
            SystemTime::UNIX_EPOCH,
        );
    });
    assert_eq!(
        handoff,
        Some(Handoff::Edits {
            from: TELAIO.to_string(),
            values: wanted(&[("AHRS_ORIENTATION", 4.0)]),
        })
    );
    assert_eq!(goto.as_deref(), Some("parametri"));
    // I valori di prima sono presi, con la scheda confermata.
    assert!(p.before.is_some() && !p.unkept);
    assert_eq!(p.last.as_ref().map(|l| l.changes.len()), Some(1));
    // Senza identità confermata la proposta parte lo stesso, ma i valori di
    // prima non si prendono e il pannello lo dice.
    let mut fresh = Proposer::default();
    let (handoff, _) = bench.with_cx(|cx| {
        fresh.propose_with(
            cx,
            TELAIO,
            &wanted(&[("AHRS_ORIENTATION", 4.0)]),
            &params,
            None,
            SystemTime::UNIX_EPOCH,
        );
    });
    assert!(handoff.is_some());
    assert!(fresh.before.is_none() && fresh.unkept);
}

/// `Proposer::propose` legge i fatti dal `Gcs` del `PageCx`: con un `Gcs` non
/// collegato nessun parametro è letto, quindi non consegna niente (mai una
/// modifica contro una scheda che non si conosce) e non prende valori di prima.
/// La consegna con la scheda vera è nella prova col finto della pagina Batteria.
#[test]
fn propose_reads_the_shared_state_and_hands_nothing_off_without_a_board() {
    let bench = Bench::new();
    let mut p = Proposer::default();
    let (handoff, goto) = bench.with_cx(|cx| {
        p.propose(cx, TELAIO, &wanted(&[("AHRS_ORIENTATION", 4.0)]));
    });
    assert_eq!(handoff, None);
    assert_eq!(goto, None);
    assert!(p.before.is_none() && p.last.is_none());
}

/// Due proposte di fila sulla stessa scheda: i valori di prima si uniscono per
/// nome, e per un nome già preso vince il valore di prima più vecchio.
/// «Riproponi» riporta ai valori ORIGINALI, non a quelli della prima proposta.
#[test]
fn two_proposals_in_a_row_keep_the_original_values() {
    let bench = Bench::new();
    let mut p = Proposer::default();
    let start = SystemTime::UNIX_EPOCH;
    let later = start + Duration::from_secs(60);
    bench.with_cx(|cx| {
        p.propose_with(
            cx,
            TELAIO,
            &wanted(&[("AHRS_ORIENTATION", 4.0)]),
            &Lookup::new(&[("AHRS_ORIENTATION", 0.0), ("FRAME_CLASS", 1.0)], true),
            board(7),
            start,
        );
    });
    // Scritta la prima; la seconda cambia ancora lo stesso nome e uno nuovo.
    bench.with_cx(|cx| {
        p.propose_with(
            cx,
            TELAIO,
            &wanted(&[("AHRS_ORIENTATION", 6.0), ("FRAME_CLASS", 2.0)]),
            &Lookup::new(&[("AHRS_ORIENTATION", 4.0), ("FRAME_CLASS", 1.0)], true),
            board(7),
            later,
        );
    });
    let before = p.before.as_ref().unwrap();
    assert_eq!(before.taken_at, start);
    assert_eq!(p.added_at, Some(later));
    assert!(!p.unkept && !p.restarted);
    // Scritta anche la seconda: si torna ai valori di prima della prima.
    let written = Lookup::new(&[("AHRS_ORIENTATION", 6.0), ("FRAME_CLASS", 2.0)], true);
    let (handoff, _) = bench.with_cx(|cx| p.revert_with(cx, TELAIO, &written, board(7)));
    assert_eq!(
        handoff,
        Some(Handoff::Edits {
            from: format!("{TELAIO}, valori di prima"),
            values: wanted(&[("AHRS_ORIENTATION", 0.0), ("FRAME_CLASS", 1.0)]),
        })
    );
}

/// A scritta (X 0 → 4), B (X 4 → `second`) NON scritta: «Riproponi» riporta X
/// al valore originale e il pannello non dice «cambiati altrove».
fn unwritten_second_proposal(second: f32) -> Revert {
    let bench = Bench::new();
    let mut p = Proposer::default();
    for (to, now, at) in [(4.0, 0.0, 0), (second, 4.0, 60)] {
        bench.with_cx(|cx| {
            p.propose_with(
                cx,
                TELAIO,
                &wanted(&[("AHRS_ORIENTATION", to)]),
                &Lookup::new(&[("AHRS_ORIENTATION", now)], true),
                board(7),
                SystemTime::UNIX_EPOCH + Duration::from_secs(at),
            );
        });
    }
    let on_board = Lookup::new(&[("AHRS_ORIENTATION", 4.0)], true);
    p.before.as_ref().unwrap().revert(&on_board, board(7))
}

#[test]
fn an_unwritten_proposal_back_to_the_old_value_still_reverts() {
    let r = unwritten_second_proposal(0.0);
    assert_eq!(r.values, wanted(&[("AHRS_ORIENTATION", 0.0)]));
    assert!(r.changed_elsewhere.is_empty());
}

#[test]
fn an_unwritten_second_proposal_is_not_changed_elsewhere() {
    let r = unwritten_second_proposal(6.0);
    assert_eq!(r.values, wanted(&[("AHRS_ORIENTATION", 0.0)]));
    assert!(r.changed_elsewhere.is_empty());
}

/// Una proposta con l'identità non confermata non azzera i valori di prima
/// già presi; una proposta su un'altra scheda riparte da capo, e lo dice.
#[test]
fn an_unconfirmed_proposal_keeps_the_values_and_another_board_restarts() {
    let bench = Bench::new();
    let mut p = Proposer::default();
    let board_now = Lookup::new(&[("AHRS_ORIENTATION", 0.0), ("FRAME_CLASS", 1.0)], true);
    let propose = |p: &mut Proposer, name: &str, id: Option<BoardIdentity>| {
        bench.with_cx(|cx| {
            p.propose_with(
                cx,
                TELAIO,
                &wanted(&[(name, 5.0)]),
                &board_now,
                id,
                SystemTime::UNIX_EPOCH,
            );
        })
    };
    propose(&mut p, "AHRS_ORIENTATION", board(7));
    let kept = p.before.clone();
    assert!(kept.is_some());
    let (handoff, _) = propose(&mut p, "FRAME_CLASS", None);
    assert!(handoff.is_some(), "la proposta parte lo stesso");
    assert_eq!(p.before, kept, "un Some non diventa mai None");
    assert!(p.unkept && !p.restarted);
    // Un'altra scheda: i valori di prima della scheda di prima non valgono più.
    propose(&mut p, "FRAME_CLASS", board(8));
    let before = p.before.as_ref().unwrap();
    assert_eq!(before.board, board(8).unwrap());
    let names: Vec<&str> = before.changes.iter().map(|c| c.name.as_str()).collect();
    assert_eq!(names, ["FRAME_CLASS"]);
    assert!(p.restarted && !p.unkept && p.added_at.is_none());
}

#[test]
fn nothing_to_propose_disables_the_button() {
    let bench = Bench::new();
    let params = Lookup::new(&[("AHRS_ORIENTATION", 4.0)], false);
    // Già uguale, o senza valore noto: il pulsante è spento con il motivo.
    let same = plan(&wanted(&[("AHRS_ORIENTATION", 4.0)]), &params);
    assert_eq!(
        propose_block(&same),
        Some("Niente da proporre: la scheda ha già i valori voluti")
    );
    let held = plan(&wanted(&[("FRAME_CLASS", 1.0)]), &params);
    assert_eq!(
        propose_block(&held),
        Some("Niente da proporre: i nomi senza valore noto restano fermi")
    );
    assert_eq!(propose_block(&Plan::default()), Some("Niente da proporre"));
    // E «propose» non manda niente.
    let mut p = Proposer::default();
    let (handoff, goto) = bench.with_cx(|cx| {
        p.propose_with(
            cx,
            TELAIO,
            &wanted(&[("AHRS_ORIENTATION", 4.0), ("FRAME_CLASS", 1.0)]),
            &params,
            board(7),
            SystemTime::UNIX_EPOCH,
        );
    });
    assert_eq!((handoff, goto), (None, None));
    assert!(p.before.is_none() && p.last.is_none() && !p.unkept);
    // Una modifica vera lo accende.
    let diff = plan(&wanted(&[("AHRS_ORIENTATION", 0.0)]), &params);
    assert_eq!(propose_block(&diff), None);
}

#[test]
fn revert_after_write_proposes_the_old_value() {
    let bench = Bench::new();
    let mut p = Proposer::default();
    bench.with_cx(|cx| {
        p.propose_with(
            cx,
            TELAIO,
            &wanted(&[("AHRS_ORIENTATION", 4.0)]),
            &Lookup::new(&[("AHRS_ORIENTATION", 0.0)], true),
            board(7),
            SystemTime::UNIX_EPOCH,
        );
    });
    // Scritto: la scheda ha il valore nuovo.
    let written = Lookup::new(&[("AHRS_ORIENTATION", 4.0)], true);
    let (handoff, goto) = bench.with_cx(|cx| p.revert_with(cx, TELAIO, &written, board(7)));
    assert_eq!(
        handoff,
        Some(Handoff::Edits {
            from: format!("{TELAIO}, valori di prima"),
            values: wanted(&[("AHRS_ORIENTATION", 0.0)]),
        })
    );
    assert_eq!(goto.as_deref(), Some("parametri"));
    // Un'altra scheda o una non confermata: niente parte, e il motivo è a
    // parole accanto al pulsante spento.
    for (now, refusal) in [
        (board(8), Refusal::OtherBoard),
        (None, Refusal::BoardNotConfirmed),
    ] {
        let (handoff, goto) = bench.with_cx(|cx| p.revert_with(cx, TELAIO, &written, now));
        assert_eq!((handoff, goto), (None, None));
        let r = p.before.as_ref().unwrap().revert(&written, now);
        assert_eq!(r.refused, Some(refusal));
        // Il rifiuto lo dice la pastiglia; accanto al pulsante, una volta sola,
        // che non c'è niente da riproporre.
        assert_eq!(revert_block(&r), Some(NOTHING_TO_REVERT));
    }
    // Cambiato altrove: niente da riproporre, e lo dice.
    let elsewhere = Lookup::new(&[("AHRS_ORIENTATION", 2.0)], true);
    let (handoff, _) = bench.with_cx(|cx| p.revert_with(cx, TELAIO, &elsewhere, board(7)));
    assert_eq!(handoff, None);
    let r = p.before.as_ref().unwrap().revert(&elsewhere, board(7));
    assert_eq!(revert_block(&r), Some("Niente da riproporre"));
}

#[test]
fn row_states_follow_the_proposal_rules() {
    let rec = Some(4.0);
    let read =
        Lookup::new(&[("A", 4.0), ("B", 0.0), ("N", f32::NAN)], true).doubting("D", Doubt::Writing);
    assert_eq!(row_state(&read, "A", rec), RowState::Same);
    assert_eq!(row_state(&read, "B", rec), RowState::Different);
    assert_eq!(row_state(&read, "B", None), RowState::Read);
    assert_eq!(
        row_state(&read, "D", rec),
        RowState::Held(Hold::InDoubt(Doubt::Writing))
    );
    assert_eq!(row_state(&read, "X", rec), RowState::Held(Hold::Absent));
    assert_eq!(
        row_state(&read, "N", None),
        RowState::Held(Hold::BoardNotFinite)
    );
    let partial = Lookup::new(&[], false);
    assert_eq!(row_state(&partial, "X", rec), RowState::Held(Hold::NotRead));
    // Ogni parola dello stato sta nella colonna delle pastiglie.
    let t = tokens(ThemeKind::Dark);
    for s in [
        RowState::Same,
        RowState::Different,
        RowState::Read,
        RowState::Held(Hold::NotRead),
        RowState::Held(Hold::InDoubt(Doubt::Uncertain)),
        RowState::Held(Hold::Absent),
        RowState::Held(Hold::NotFinite),
        RowState::Held(Hold::BoardNotFinite),
    ] {
        assert!(ROW_WORDS.contains(&row_look(&t, s).2), "{s:?}");
    }
}

#[test]
fn values_carry_the_unit_or_the_choice_name() {
    let meta = MetaDb::embedded();
    assert_eq!(value_text(meta, "AHRS_ORIENTATION", 4.0), "4 · Yaw180");
    assert_eq!(value_text(meta, "BATT_ARM_VOLT", 11.3), "11,3 V");
    assert_eq!(value_text(meta, "BATT_ARM_VOLT", f32::NAN), MISSING);
    assert_eq!(value_text(meta, "NON_ESISTE", 2.5), "2,5");
}

#[test]
fn the_quad_x_values_have_italian_names_and_the_others_keep_the_metadata() {
    let meta = MetaDb::embedded();
    assert_eq!(value_text(meta, "FRAME_CLASS", 1.0), "1 · Quadricottero");
    assert_eq!(value_text(meta, "FRAME_TYPE", 1.0), "1 · X");
    assert_eq!(italian_name("FRAME_CLASS", 1.0), Some("Quadricottero"));
    assert_eq!(italian_name("FRAME_CLASS", 2.0), None);
    // Un altro valore: il nome dei metadati, senza traduzione inventata.
    assert_eq!(value_text(meta, "FRAME_CLASS", 2.0), "2 · Hexa");
}

#[test]
fn layout_is_the_calibration_one() {
    for w in [1084.0, 928.0, 927.9, 724.0] {
        assert_eq!(layout(w), calib_ui::cal_layout(w));
    }
}

// ---- Guardia dei clic del riavvio ----

/// Una scheda con tutte le condizioni del riavvio a posto.
fn ready() -> BoardState {
    BoardState {
        connected: true,
        identity_confirmed: true,
        heartbeat_age: Some(Duration::from_millis(100)),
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

/// La riga dell'armato con `armed` dall'HEARTBEAT.
fn armed(armed: Option<bool>) -> calib_ui::Condition {
    super::armed_row(&BoardState { armed, ..ready() })
}

const SCREEN: Vec2 = Vec2::new(900.0, 900.0);

/// Un giro al tempo `time` con gli eventi `events`; con `show` il pannello del
/// riavvio. Dà se «Riavvia la FC» è stato preso e i testi disegnati.
fn reboot_frame(
    ctx: &egui::Context,
    gcs: &Gcs,
    time: f64,
    events: Vec<Event>,
    show: bool,
) -> (bool, Vec<testkit::Drawn>) {
    let t = tokens(ThemeKind::Dark);
    let due: BTreeSet<String> = ["INS_HNTCH_ENABLE".to_string()].into();
    let mut pressed = false;
    let input = RawInput {
        screen_rect: Some(Rect::from_min_size(Pos2::ZERO, SCREEN)),
        time: Some(time),
        events,
        ..Default::default()
    };
    let mut out = ctx.run_ui(input, |ui| {
        if show {
            pressed = reboot_view(ui, &t, gcs, &due, &ready(), &RebootTrack::default());
        }
    });
    out.textures_delta.clear();
    (pressed, testkit::shapes(&out.shapes).texts)
}

fn button(pos: Pos2, pressed: bool) -> Event {
    Event::PointerButton {
        pos,
        button: PointerButton::Primary,
        pressed,
        modifiers: Modifiers::NONE,
    }
}

/// «Riavvia la FC» che ricompare sotto il puntatore fermo, nello stesso posto di
/// prima, non prende un clic cominciato subito dopo; dopo `CLICK_GUARD` sì.
#[test]
fn a_reboot_button_appeared_under_the_pointer_takes_no_early_click() {
    let gcs = Gcs::start(Box::new(|| {}));
    // Dove sta il pulsante.
    let probe = testkit::context(ThemeKind::Dark, 1.0);
    let (_, texts) = reboot_frame(&probe, &gcs, 0.0, Vec::new(), true);
    let at = texts
        .iter()
        .find(|d| d.text == calib_ui::REBOOT)
        .map(|d| d.rect.center())
        .unwrap();
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    // Il pannello c'è, con il puntatore altrove, poi sparisce.
    let away = Pos2::new(SCREEN.x - 5.0, SCREEN.y - 5.0);
    reboot_frame(&ctx, &gcs, 0.0, vec![Event::PointerMoved(away)], true);
    reboot_frame(&ctx, &gcs, 0.1, Vec::new(), true);
    reboot_frame(&ctx, &gcs, 0.2, Vec::new(), false);
    reboot_frame(&ctx, &gcs, 1.0, vec![Event::PointerMoved(at)], false);
    // Ricompare nello stesso posto, sotto il puntatore.
    reboot_frame(&ctx, &gcs, 1.5, Vec::new(), true);
    let (taken, _) = reboot_frame(&ctx, &gcs, 1.6, vec![button(at, true)], true);
    assert!(!taken);
    let (taken, _) = reboot_frame(&ctx, &gcs, 1.65, vec![button(at, false)], true);
    assert!(!taken, "preso nella guardia");
    let (taken, _) = reboot_frame(&ctx, &gcs, 2.5, vec![button(at, true)], true);
    assert!(!taken);
    let (taken, _) = reboot_frame(&ctx, &gcs, 2.55, vec![button(at, false)], true);
    assert!(taken, "dopo la guardia il clic vale");
}

// ---- Clic del pannello della proposta ----

/// Un giro di `Proposer::ui_with` al tempo `time` con gli eventi `events`, con i
/// parametri `params` della scheda 7. Dà la consegna lasciata nel `PageCx` e i
/// testi disegnati.
fn proposal_frame(
    ctx: &egui::Context,
    bench: &Bench,
    p: &mut Proposer,
    params: &Lookup,
    time: f64,
    events: Vec<Event>,
) -> (Option<Handoff>, Vec<testkit::Drawn>) {
    let mut texts = Vec::new();
    let (handoff, _) = bench.with_cx(|cx| {
        let input = RawInput {
            screen_rect: Some(Rect::from_min_size(Pos2::ZERO, SCREEN)),
            time: Some(time),
            events,
            ..Default::default()
        };
        let mut out = ctx.run_ui(input, |ui| {
            let w = wanted(&[("AHRS_ORIENTATION", 4.0)]);
            let now = SystemTime::UNIX_EPOCH;
            p.ui_with(ui, cx, TELAIO, &w, params, board(7), &ready(), now);
        });
        out.textures_delta.clear();
        texts = testkit::shapes(&out.shapes).texts;
    });
    (handoff, texts)
}

/// Un clic su `label`, cercato nei testi del giro prima: dà la consegna.
fn click_on(
    ctx: &egui::Context,
    bench: &Bench,
    p: &mut Proposer,
    params: &Lookup,
    time: f64,
    label: &str,
) -> Option<Handoff> {
    let (_, texts) = proposal_frame(ctx, bench, p, params, time, Vec::new());
    let at = texts
        .iter()
        .find(|d| d.text == label)
        .map(|d| d.rect.center())
        .unwrap();
    proposal_frame(
        ctx,
        bench,
        p,
        params,
        time + 0.1,
        vec![Event::PointerMoved(at)],
    );
    proposal_frame(ctx, bench, p, params, time + 0.2, vec![button(at, true)]);
    proposal_frame(ctx, bench, p, params, time + 0.25, vec![button(at, false)]).0
}

/// I pulsanti del pannello passano davvero da `propose_with` e `revert_with`.
#[test]
fn the_panel_buttons_propose_and_revert() {
    let bench = Bench::new();
    let ctx = testkit::context(ThemeKind::Dark, 1.0);
    let mut p = Proposer::default();
    let old = Lookup::new(&[("AHRS_ORIENTATION", 0.0)], true);
    assert_eq!(
        click_on(&ctx, &bench, &mut p, &old, 0.0, PROPOSE),
        Some(Handoff::Edits {
            from: TELAIO.to_string(),
            values: wanted(&[("AHRS_ORIENTATION", 4.0)]),
        })
    );
    let written = Lookup::new(&[("AHRS_ORIENTATION", 4.0)], true);
    assert_eq!(
        click_on(&ctx, &bench, &mut p, &written, 5.0, REVERT),
        Some(Handoff::Edits {
            from: format!("{TELAIO}, valori di prima"),
            values: wanted(&[("AHRS_ORIENTATION", 0.0)]),
        })
    );
}

// ---- Fotografie ----

fn rec(param: &str, value: f32, verify: bool) -> Recommended {
    Recommended {
        param: param.to_string(),
        value,
        why: "Il consigliato del profilo, con il suo perché scritto per intero, \
              abbastanza lungo da andare a capo nella colonna stretta"
            .to_string(),
        source: "Piano_Prove_FC_RPi3.md §9.5".to_string(),
        verify,
        kind: None,
    }
}

const TWELVE: [&str; 12] = [
    "AHRS_ORIENTATION",
    "FRAME_CLASS",
    "FRAME_TYPE",
    "BATT_MONITOR",
    "BATT_VOLT_MULT",
    "BATT_AMP_PERVLT",
    "BATT_ARM_VOLT",
    "BATT_LOW_VOLT",
    "BATT_CRT_VOLT",
    "FS_THR_ENABLE",
    "INS_HNTCH_ENABLE",
    "INS_HNTCH_FREQ",
];

/// Tutti i pezzi comuni in una colonna: l'intestazione con e senza giudizio,
/// le righe in ogni stato, la proposta con 12 modifiche e i valori di prima
/// rifiutati, quella senza valori di prima presi, quella vuota, il riavvio.
fn all_panels(ui: &mut Ui, t: &Tokens, gcs: &Gcs, profile: &Profile) {
    let meta = MetaDb::embedded();
    let spec = profile.pieces.iter().find(|p| p.id == "telaio");
    let report = PieceReport {
        id: "telaio".to_string(),
        number: 1,
        title: TELAIO.to_string(),
        plan_ref: "8.1".to_string(),
        status: PieceStatus::Partial,
        detail: "AHRS_ORIENTATION diverso dal consigliato (0 invece di 4); offset dal \
                 baricentro non inseriti (prova 8.2)"
            .to_string(),
        reread: false,
    };
    ui.spacing_mut().item_spacing.y = PANEL_GAP;
    header(ui, t, "telaio", spec, Some(&report));
    header(ui, t, "telaio", spec, None);

    let recs: Vec<Recommended> = [
        ("INS_HNTCH_OPTS", 8.0, true),
        ("AHRS_ORIENTATION", 4.0, false),
        ("BATT_ARM_VOLT", 11.3, false),
        ("BATT_LOW_VOLT", 10.5, false),
        ("FS_THR_ENABLE", 1.0, false),
    ]
    .iter()
    .map(|(n, v, verify)| rec(n, *v, *verify))
    .collect();
    let long = "Un significato molto lungo che deve andare a capo senza tagli né puntini, \
                anche nella colonna stretta delle calibrazioni";
    let row = |name: &'static str, i: Option<usize>, tag| ParamRow {
        name,
        label: long,
        recommended: i.map(|i| &recs[i]),
        tag,
    };
    let due: BTreeSet<String> =
        ["AHRS_ORIENTATION".to_string(), "INS_HNTCH_OPTS".to_string()].into();
    let read = Lookup::new(
        &[
            ("INS_HNTCH_OPTS", 8.0),
            ("AHRS_ORIENTATION", 0.0),
            ("BATT_ARM_VOLT", f32::NAN),
            ("FS_THR_ENABLE", 1.0),
        ],
        true,
    );
    let partial = Lookup::new(&[], false).doubting("BATT_LOW_VOLT", Doubt::Uncertain);
    widgets::titled_panel(
        ui,
        t,
        "Parametri",
        "",
        |_| {},
        |ui| {
            rows_view(
                ui,
                t,
                meta,
                &read,
                &due,
                &[
                    row("INS_HNTCH_OPTS", Some(0), Some(TagKind::Choice)),
                    row("AHRS_ORIENTATION", Some(1), Some(TagKind::Operator)),
                    row("BATT_ARM_VOLT", Some(2), None),
                    row("FS_THR_ENABLE", None, None),
                    row("NOT_ON_BOARD", Some(4), None),
                ],
            );
            rows_view(
                ui,
                t,
                meta,
                &partial,
                &due,
                &[
                    row("BATT_LOW_VOLT", Some(3), None),
                    row("FS_THR_ENABLE", Some(4), Some(TagKind::Tolerance)),
                ],
            );
        },
    );

    // La proposta con 12 modifiche, un nome uguale e due fermi.
    let before_values: Vec<(&str, f32)> = TWELVE.iter().map(|n| (*n, 0.0)).collect();
    let mut board_now = Lookup::new(&before_values, true);
    board_now.values.insert("COMPASS_USE".to_string(), 1.0);
    let mut wanted: Vec<(String, f32)> = TWELVE.iter().map(|n| (n.to_string(), 4.0)).collect();
    wanted.push(("COMPASS_USE".to_string(), 1.0));
    wanted.push(("NOT_ON_BOARD".to_string(), 1.0));
    wanted.push(("BATT_CAPACITY".to_string(), f32::NAN));
    let p = plan(&wanted, &board_now);
    assert_eq!(p.changes.len(), 12);
    let before = Before::of(&p, SystemTime::UNIX_EPOCH, board(7)).unwrap();
    // Dopo: due nomi cambiati altrove, due non scritti, uno in dubbio.
    let mut after: Vec<(&str, f32)> = TWELVE.iter().map(|n| (*n, 4.0)).collect();
    after[0].1 = 2.0;
    after[1].1 = 3.0;
    after[2].1 = 0.0;
    after[3].1 = 0.0;
    let after = Lookup::new(&after, true).doubting("INS_HNTCH_FREQ", Doubt::Writing);
    let views = [
        ProposalView {
            label: PROPOSE,
            revert: Some(before.revert(&after, board(8))),
            plan: p.clone(),
            before: Some(&before),
            armed: armed(Some(true)),
            unkept: true,
            restarted: false,
            added_at: Some(SystemTime::UNIX_EPOCH + Duration::from_secs(3600)),
            last: Some(&p),
        },
        ProposalView {
            label: PROPOSE,
            revert: Some(before.revert(&after, board(7))),
            plan: p.clone(),
            before: Some(&before),
            armed: armed(Some(false)),
            unkept: false,
            restarted: true,
            added_at: None,
            last: None,
        },
        ProposalView {
            label: PROPOSE,
            plan: plan(&wanted[12..], &board_now),
            before: None,
            revert: None,
            armed: armed(None),
            unkept: true,
            restarted: false,
            added_at: None,
            last: Some(&p),
        },
        ProposalView {
            label: PROPOSE,
            plan: Plan::default(),
            before: None,
            revert: None,
            armed: armed(None),
            unkept: false,
            restarted: false,
            added_at: None,
            last: None,
        },
    ];
    for (i, v) in views.iter().enumerate() {
        ui.push_id(i, |ui| proposal_panel(ui, t, meta, v));
    }

    // Il riavvio: spento (scheda non collegata) e pronto.
    // Una scheda non collegata, eliche non confermate.
    let off = BoardState::default();
    let reboot = RebootTrack::default();
    ui.push_id("spento", |ui| reboot_view(ui, t, gcs, &due, &off, &reboot));
    ui.push_id("pronto", |ui| {
        reboot_view(ui, t, gcs, &due, &ready(), &reboot)
    });
}

/// Ogni pannello alle due finestre, nei due temi e a tutte le scale, nelle
/// due colonne della disposizione (o in quella sola), con le regole di
/// `testkit::check`.
fn sweep(kinds: &[ThemeKind], scales: &[f32]) {
    let gcs = Gcs::start(Box::new(|| {}));
    let profile = Profile::embedded();
    for &kind in kinds {
        let t = tokens(kind);
        for &ppp in scales {
            let ctx = testkit::context(kind, ppp);
            for size in SIZES {
                let shot = testkit::draw(&ctx, size, ScrollStyle::solid(), |ui| {
                    match layout(ui.available_width()) {
                        CalLayout::Side { main } => {
                            ui.horizontal_top(|ui| {
                                ui.spacing_mut().item_spacing.x = PANEL_GAP;
                                ui.push_id("principale", |ui| {
                                    ui.vertical(|ui| {
                                        ui.set_width(main);
                                        all_panels(ui, &t, &gcs, &profile);
                                    });
                                });
                                ui.push_id("supporto", |ui| {
                                    ui.vertical(|ui| {
                                        ui.set_width(ui.available_width());
                                        all_panels(ui, &t, &gcs, &profile);
                                    });
                                });
                            });
                        }
                        CalLayout::Stacked => all_panels(ui, &t, &gcs, &profile),
                    }
                });
                testkit::check(&shot, &testkit::case(size, kind, ppp, "pezzi comuni"));
            }
        }
    }
}

#[test]
fn config_panels_fit() {
    sweep(&[ThemeKind::Light], &[1.0]);
}

#[test]
#[ignore = "spazzata completa: la lancia il coordinatore all'unione"]
fn config_panels_fit_everywhere() {
    sweep(&[ThemeKind::Dark, ThemeKind::Light], &testkit::SCALES);
}
