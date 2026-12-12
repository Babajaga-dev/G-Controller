use std::collections::HashMap;
use std::time::{Instant, SystemTime};

use gc_core::checks::{evaluate, Doubt, EscRegisterFact, PieceStatus, PilotFacts};
use gc_core::config::{hold_text, plan, refusal_text, Before, Change, Hold, Plan, Refusal, Revert};
use gc_core::link::{BoardIdentity, BoardUid};
use gc_core::params::ParamStore;
use gc_core::profile::Profile;
use gc_core::sim::baseline_params;
use mavlink::dialects::ardupilotmega::{MavParamType, PARAM_VALUE_DATA};
use mavlink::types::CharArray;

fn list(items: &[(&str, f32)]) -> HashMap<String, f32> {
    items.iter().map(|(n, v)| (n.to_string(), *v)).collect()
}

fn wanted(items: &[(&str, f32)]) -> Vec<(String, f32)> {
    items.iter().map(|(n, v)| (n.to_string(), *v)).collect()
}

fn board(uid: u64) -> BoardIdentity {
    BoardIdentity {
        system: 1,
        component: 1,
        uid: BoardUid::Known { uid, uid2: [0; 18] },
    }
}

fn board_with(uid: BoardUid) -> BoardIdentity {
    BoardIdentity {
        system: 1,
        component: 1,
        uid,
    }
}

/// Uno store con `FRAME_CLASS` e `AHRS_ORIENTATION` letti (lo scaricamento è
/// completo) e, se `open`, una scrittura aperta su `AHRS_ORIENTATION`.
fn store(open: bool) -> ParamStore {
    let int8 = MavParamType::MAV_PARAM_TYPE_INT8;
    let value = |name: &str, v: f32, index: u16| PARAM_VALUE_DATA {
        param_value: v,
        param_count: 2,
        param_index: index,
        param_id: CharArray::from(name),
        param_type: int8,
    };
    let mut store = ParamStore::new();
    store.set_target((1, 1));
    let t0 = Instant::now();
    store.on_heartbeat(t0, false);
    store.start_download(t0);
    store.on_param_value(&value("FRAME_CLASS", 1.0, 0), t0);
    store.on_param_value(&value("AHRS_ORIENTATION", 0.0, 1), t0);
    assert!(gc_core::checks::ParamLookup::all_read(&store));
    if open {
        store
            .begin_write("AHRS_ORIENTATION", 4.0, false, t0)
            .unwrap();
    }
    store
}

#[test]
fn plan_splits_changes_same_and_held() {
    let params = list(&[("FRAME_CLASS", 1.0), ("AHRS_ORIENTATION", 0.0)]);
    let p = plan(
        &wanted(&[
            ("FRAME_CLASS", 1.0),
            ("AHRS_ORIENTATION", 4.0),
            ("NOT_THERE", 2.0),
        ]),
        &params,
    );
    assert_eq!(p.same, vec!["FRAME_CLASS".to_string()]);
    assert_eq!(
        p.changes,
        vec![Change {
            name: "AHRS_ORIENTATION".into(),
            before: 0.0,
            after: 4.0,
            proposed: vec![4.0],
        }]
    );
    assert_eq!(p.held, vec![("NOT_THERE".to_string(), Hold::Absent)]);
    assert_eq!(p.values(), wanted(&[("AHRS_ORIENTATION", 4.0)]));
}

#[test]
fn plan_holds_a_name_not_read_while_the_download_is_incomplete() {
    let mut store = ParamStore::new();
    store.set_target((1, 1));
    let t0 = Instant::now();
    store.start_download(t0);
    let p = plan(&wanted(&[("FRAME_CLASS", 1.0)]), &store);
    assert_eq!(p.held, vec![("FRAME_CLASS".to_string(), Hold::NotRead)]);
    assert!(p.values().is_empty());
}

#[test]
fn plan_never_proposes_a_value_in_doubt() {
    let store = store(true);
    let p = plan(
        &wanted(&[("AHRS_ORIENTATION", 4.0), ("FRAME_CLASS", 2.0)]),
        &store,
    );
    assert_eq!(
        p.held,
        vec![(
            "AHRS_ORIENTATION".to_string(),
            Hold::InDoubt(Doubt::Writing)
        )]
    );
    assert_eq!(p.values(), wanted(&[("FRAME_CLASS", 2.0)]));
}

fn written() -> Before {
    let first = plan(
        &wanted(&[("AHRS_ORIENTATION", 4.0), ("FRAME_CLASS", 1.0)]),
        &list(&[("FRAME_CLASS", 1.0), ("AHRS_ORIENTATION", 0.0)]),
    );
    Before::of(&first, SystemTime::UNIX_EPOCH, Some(board(7))).unwrap()
}

/// La scheda dei valori di prima, quella di `written`.
fn same_board() -> Option<BoardIdentity> {
    Some(board(7))
}

#[test]
fn before_keeps_only_the_changes_and_the_board() {
    let b = written();
    assert_eq!(b.taken_at, SystemTime::UNIX_EPOCH);
    assert_eq!(b.board, board(7));
    assert_eq!(b.changes.len(), 1);
}

#[test]
fn before_needs_a_confirmed_board() {
    let p = plan(
        &wanted(&[("FRAME_CLASS", 2.0)]),
        &list(&[("FRAME_CLASS", 1.0)]),
    );
    let at = SystemTime::UNIX_EPOCH;
    assert!(Before::of(&p, at, None).is_none());
    for uid in [BoardUid::Unknown, BoardUid::NotReported] {
        assert!(Before::of(&p, at, Some(board_with(uid))).is_none());
    }
    assert!(Before::of(&p, at, Some(board(7))).is_some());
}

#[test]
fn revert_returns_only_what_we_wrote() {
    let r = written().revert(
        &list(&[("FRAME_CLASS", 1.0), ("AHRS_ORIENTATION", 4.0)]),
        same_board(),
    );
    assert_eq!(
        r,
        Revert {
            values: wanted(&[("AHRS_ORIENTATION", 0.0)]),
            ..Revert::default()
        }
    );
}

#[test]
fn revert_refuses_another_board_or_an_unconfirmed_one() {
    // La scheda ha il valore scritto, ma non è quella dei valori di prima.
    let now = list(&[("AHRS_ORIENTATION", 4.0)]);
    let r = written().revert(&now, Some(board(8)));
    assert_eq!(r.refused, Some(Refusal::OtherBoard));
    let other_system = BoardIdentity {
        system: 2,
        ..board(7)
    };
    let r = written().revert(&now, Some(other_system));
    assert_eq!(r.refused, Some(Refusal::OtherBoard));
    assert!(r.values.is_empty() && r.not_written.is_empty());
    assert!(r.changed_elsewhere.is_empty() && r.held.is_empty());
    // Identità non confermata: stessa cosa, con un altro motivo.
    for now_board in [
        None,
        Some(board_with(BoardUid::Unknown)),
        Some(board_with(BoardUid::NotReported)),
    ] {
        let r = written().revert(&now, now_board);
        assert_eq!(r.refused, Some(Refusal::BoardNotConfirmed));
        assert!(r.values.is_empty());
    }
    assert_ne!(
        refusal_text(Refusal::OtherBoard),
        refusal_text(Refusal::BoardNotConfirmed)
    );
}

#[test]
fn revert_skips_values_changed_elsewhere() {
    let r = written().revert(&list(&[("AHRS_ORIENTATION", 2.0)]), same_board());
    assert_eq!(r.changed_elsewhere, vec!["AHRS_ORIENTATION".to_string()]);
    assert!(r.values.is_empty());
    assert!(r.not_written.is_empty());
    let r = written().revert(&list(&[("AHRS_ORIENTATION", 0.0)]), same_board());
    assert_eq!(r.not_written, vec!["AHRS_ORIENTATION".to_string()]);
    assert!(r.values.is_empty());
    assert!(r.changed_elsewhere.is_empty());
}

#[test]
fn revert_holds_a_value_without_a_known_value() {
    let r = written().revert(&store(true), same_board());
    assert_eq!(
        r.held,
        vec![(
            "AHRS_ORIENTATION".to_string(),
            Hold::InDoubt(Doubt::Writing)
        )]
    );
    assert!(r.values.is_empty());
    let r = written().revert(&list(&[("FRAME_CLASS", 1.0)]), same_board());
    assert_eq!(r.held, vec![("AHRS_ORIENTATION".to_string(), Hold::Absent)]);
}

#[test]
fn an_empty_plan_has_no_values() {
    assert_eq!(Plan::default().values(), Vec::new());
}

#[test]
fn plan_never_proposes_a_value_that_is_not_finite() {
    let params = list(&[("FRAME_CLASS", 1.0)]);
    let p = plan(
        &wanted(&[
            ("FRAME_CLASS", f32::NAN),
            ("AHRS_ORIENTATION", f32::INFINITY),
            ("NOT_THERE", f32::NEG_INFINITY),
        ]),
        &params,
    );
    assert!(p.changes.is_empty() && p.same.is_empty());
    assert_eq!(
        p.held,
        vec![
            ("FRAME_CLASS".to_string(), Hold::NotFinite),
            ("AHRS_ORIENTATION".to_string(), Hold::NotFinite),
            ("NOT_THERE".to_string(), Hold::NotFinite),
        ]
    );
    assert!(p.values().is_empty());
}

#[test]
fn plan_keeps_the_last_of_a_repeated_name() {
    let params = list(&[("FRAME_CLASS", 1.0), ("AHRS_ORIENTATION", 0.0)]);
    let p = plan(
        &wanted(&[
            ("AHRS_ORIENTATION", 2.0),
            ("FRAME_CLASS", 3.0),
            ("AHRS_ORIENTATION", 4.0),
        ]),
        &params,
    );
    assert_eq!(
        p.values(),
        wanted(&[("FRAME_CLASS", 3.0), ("AHRS_ORIENTATION", 4.0)])
    );
    // L'ultimo voluto uguale alla scheda: il nome è a posto, niente modifica.
    let p = plan(
        &wanted(&[("AHRS_ORIENTATION", 4.0), ("AHRS_ORIENTATION", 0.0)]),
        &params,
    );
    assert!(p.changes.is_empty());
    assert_eq!(p.same, vec!["AHRS_ORIENTATION".to_string()]);
}

fn telaio(params: &dyn gc_core::checks::ParamLookup) -> gc_core::checks::PieceReport {
    let r = evaluate(
        &Profile::embedded(),
        params,
        &PilotFacts::default(),
        EscRegisterFact::Latest(None),
    );
    r.into_iter().find(|p| p.id == "telaio").unwrap()
}

/// Singolare e plurale vengono dalla stessa fonte: `hold_text` è il singolare.
#[test]
fn hold_words_have_one_source_for_both_numbers() {
    use gc_core::config::hold_words;
    for hold in [
        Hold::NotRead,
        Hold::InDoubt(Doubt::Writing),
        Hold::Absent,
        Hold::NotFinite,
    ] {
        assert_eq!(hold_words(hold, false), hold_text(hold));
    }
    assert_eq!(hold_words(Hold::NotRead, true), "non letti");
    assert_eq!(hold_words(Hold::Absent, true), "assenti sulla scheda");
    assert_eq!(
        hold_words(Hold::InDoubt(Doubt::Uncertain), true),
        "in dubbio"
    );
    assert_eq!(
        hold_words(Hold::NotFinite, true),
        "valori voluti non finiti"
    );
}

/// Le parole dei tre casi sono quelle dei controlli dei pezzi.
#[test]
fn hold_matches_checks_words() {
    assert_eq!(hold_text(Hold::NotRead), "non letto");
    assert_eq!(hold_text(Hold::InDoubt(Doubt::Writing)), "in dubbio");
    assert_eq!(hold_text(Hold::InDoubt(Doubt::Uncertain)), "in dubbio");
    assert_eq!(hold_text(Hold::Absent), "assente sulla scheda");
    // Non letto: il pezzo è Unknown e il dettaglio comincia con le stesse parole.
    let mut incomplete = ParamStore::new();
    incomplete.set_target((1, 1));
    incomplete.start_download(Instant::now());
    let r = telaio(&incomplete);
    assert_eq!(r.status, PieceStatus::Unknown);
    let said = format!("FRAME_CLASS {}", hold_text(Hold::NotRead));
    assert!(r.detail.starts_with(&said), "{}", r.detail);
    // In dubbio: il pezzo è InDoubt (la scrittura aperta è il motivo detto).
    let mut open = store(true);
    let int8 = MavParamType::MAV_PARAM_TYPE_INT8;
    let t0 = Instant::now();
    open.on_param_value(
        &PARAM_VALUE_DATA {
            param_value: 0.0,
            param_count: 3,
            param_index: 2,
            param_id: CharArray::from("FRAME_TYPE"),
            param_type: int8,
        },
        t0,
    );
    open.begin_write("FRAME_TYPE", 1.0, false, t0).unwrap();
    assert_eq!(
        gc_core::checks::ParamLookup::doubt(&open, "FRAME_TYPE"),
        Some(Doubt::Writing)
    );
    let r = telaio(&open);
    assert_eq!(r.status, PieceStatus::InDoubt);
    assert!(r.detail.contains("FRAME_TYPE"), "{}", r.detail);
    // Assente: la stessa frase, nome compreso.
    let mut full: HashMap<String, f32> = baseline_params().into_iter().collect();
    full.remove("FRAME_TYPE");
    let r = telaio(&full);
    let said = format!("FRAME_TYPE {}", hold_text(Hold::Absent));
    assert!(r.detail.starts_with(&said), "{}", r.detail);
    // Valore della scheda non finito: in dubbio, con le stesse parole di
    // `plan`, che lo trattiene.
    let mut nan: HashMap<String, f32> = baseline_params().into_iter().collect();
    nan.insert("FRAME_TYPE".to_string(), f32::NAN);
    let r = telaio(&nan);
    assert_eq!(r.status, PieceStatus::InDoubt);
    let said = format!("FRAME_TYPE {}", hold_text(Hold::BoardNotFinite));
    assert!(r.detail.starts_with(&said), "{}", r.detail);
    let p = plan(&wanted(&[("FRAME_TYPE", 1.0)]), &nan);
    assert_eq!(
        p.held,
        vec![("FRAME_TYPE".to_string(), Hold::BoardNotFinite)]
    );
}

/// Un nome ripetuto con l'ultimo valore non finito: vale l'ultimo, quindi il
/// nome è trattenuto, anche se il primo valore era buono.
#[test]
fn a_repeated_name_ending_not_finite_is_held() {
    let params = list(&[("FRAME_CLASS", 2.0)]);
    let p = plan(
        &wanted(&[("FRAME_CLASS", 1.0), ("FRAME_CLASS", f32::NAN)]),
        &params,
    );
    assert!(p.changes.is_empty() && p.same.is_empty());
    assert_eq!(p.held, vec![("FRAME_CLASS".to_string(), Hold::NotFinite)]);
    assert!(p.values().is_empty());
}

/// Un valore non finito letto dalla scheda non è un valore buono: il nome non
/// entra fra le modifiche (il suo «prima» sarebbe NaN) né fra gli uguali, e
/// nella ripresa dei valori di prima non si ripropone.
#[test]
fn a_board_value_that_is_not_finite_is_not_known() {
    for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
        let params = list(&[("FRAME_CLASS", bad), ("AHRS_ORIENTATION", 0.0)]);
        let p = plan(
            &wanted(&[("FRAME_CLASS", 1.0), ("AHRS_ORIENTATION", 4.0)]),
            &params,
        );
        assert_eq!(
            p.changes,
            vec![Change {
                name: "AHRS_ORIENTATION".to_string(),
                before: 0.0,
                after: 4.0,
                proposed: vec![4.0],
            }]
        );
        assert!(p.same.is_empty());
        assert_eq!(
            p.held,
            vec![("FRAME_CLASS".to_string(), Hold::BoardNotFinite)]
        );
        // Dopo la scrittura la scheda rilegge un valore non finito: si tiene.
        let before = Before::of(&p, SystemTime::UNIX_EPOCH, same_board()).unwrap();
        let now = list(&[("AHRS_ORIENTATION", bad)]);
        let r = before.revert(&now, same_board());
        assert!(r.values.is_empty() && r.changed_elsewhere.is_empty() && r.not_written.is_empty());
        assert_eq!(
            r.held,
            vec![("AHRS_ORIENTATION".to_string(), Hold::BoardNotFinite)]
        );
    }
    assert_eq!(
        hold_text(Hold::BoardNotFinite),
        "valore della scheda non finito"
    );
}

/// I valori di prima dopo due proposte sullo stesso nome: la prima A (0 → 4),
/// la seconda B presa quando la scheda valeva `board_now`.
fn two_proposals(second_wanted: f32, board_now: f32) -> Before {
    let first = plan(&wanted(&[("X", 4.0)]), &list(&[("X", 0.0)]));
    let mut b = Before::of(&first, SystemTime::UNIX_EPOCH, same_board()).unwrap();
    let second = plan(&wanted(&[("X", second_wanted)]), &list(&[("X", board_now)]));
    let newer = Before::of(&second, SystemTime::UNIX_EPOCH, same_board()).unwrap();
    b.merge(newer);
    b
}

/// A scritta (scheda X=4), B (4 → 0) NON scritta: il valore originale 0 serve
/// ancora, e «Riproponi» lo riporta.
#[test]
fn a_proposal_back_to_the_old_value_keeps_the_name() {
    let b = two_proposals(0.0, 4.0);
    assert_eq!(b.changes.len(), 1);
    assert_eq!(b.changes[0].before, 0.0);
    let r = b.revert(&list(&[("X", 4.0)]), same_board());
    assert_eq!(r.values, wanted(&[("X", 0.0)]));
    assert!(r.changed_elsewhere.is_empty() && r.not_written.is_empty());
}

/// A scritta, B (4 → 6) NON scritta: la scheda ha 4, scritto da A: non è
/// «cambiato altrove».
#[test]
fn a_second_unwritten_proposal_does_not_blame_someone_else() {
    let b = two_proposals(6.0, 4.0);
    let r = b.revert(&list(&[("X", 4.0)]), same_board());
    assert_eq!(r.values, wanted(&[("X", 0.0)]));
    assert!(r.changed_elsewhere.is_empty());
}

/// B scritta (X=6): si torna lo stesso al valore originale; e a 0 non c'è
/// niente da riproporre; un valore estraneo resta «cambiato altrove».
#[test]
fn both_proposals_written_or_neither() {
    let b = two_proposals(6.0, 4.0);
    let r = b.revert(&list(&[("X", 6.0)]), same_board());
    assert_eq!(r.values, wanted(&[("X", 0.0)]));
    let r = b.revert(&list(&[("X", 0.0)]), same_board());
    assert_eq!(r.not_written, vec!["X".to_string()]);
    assert!(r.values.is_empty() && r.changed_elsewhere.is_empty());
    let r = b.revert(&list(&[("X", 2.0)]), same_board());
    assert_eq!(r.changed_elsewhere, vec!["X".to_string()]);
    assert!(r.values.is_empty());
}
