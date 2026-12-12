//! Le sotto-azioni dei passi: lo stato di ogni riga lungo la cronologia, e l'accordo con il
//! verdetto. Le sequenze sono quelle delle prove dei giudici; nessuna asserzione dei giudici
//! cambia.

use super::*;

/// Le righe del passo a `now`, come lettere: D fatto, N adesso, T da fare, W sbagliata.
fn codes(j: &StepJudge, now: Instant) -> String {
    j.sub_steps(now)
        .iter()
        .map(|r| match r.state {
            SubState::Done => 'D',
            SubState::Now => 'N',
            SubState::Todo => 'T',
            SubState::Wrong(_) => 'W',
        })
        .collect()
}

fn row(j: &StepJudge, now: Instant, key: SubKey) -> SubStep {
    j.sub_steps(now)
        .into_iter()
        .find(|r| r.key == key)
        .unwrap_or_else(|| panic!("riga {key:?} assente"))
}

fn wrong_text(j: &StepJudge, now: Instant, key: SubKey) -> String {
    match row(j, now, key).state {
        SubState::Wrong(t) => t,
        s => panic!("riga {key:?}: attesa Wrong, avuta {s:?}"),
    }
}

/// Le righe e il verdetto non si contraddicono mai, e il verdetto del rapporto è quello di
/// `verdict`.
#[track_caller]
fn assert_agree(j: &StepJudge, now: Instant) {
    let report = j.report(now);
    assert_eq!(report.verdict, j.verdict(now));
    assert_eq!(report.retries, j.retries(now));
    let gating: Vec<&SubStep> = report
        .subs
        .iter()
        .filter(|r| r.key != SubKey::Ready)
        .collect();
    let all_done = gating.iter().all(|r| r.state == SubState::Done);
    let wrong = report
        .subs
        .iter()
        .any(|r| matches!(r.state, SubState::Wrong(_)));
    let at = |t: Instant| t.saturating_duration_since(base());
    match &report.verdict {
        StepVerdict::Passed => {
            assert!(
                all_done,
                "Passed con righe non viste a {:?}: {:?}",
                at(now),
                report.subs
            );
            assert!(!wrong);
            assert!(report.subs.iter().all(|r| !r.so_far));
        }
        StepVerdict::Failed(why) => {
            assert!(
                report
                    .subs
                    .iter()
                    .any(|r| r.state == SubState::Wrong(why.clone())),
                "Failed senza la riga Wrong con la stessa causa a {:?}: {:?}",
                at(now),
                report.subs
            );
        }
        StepVerdict::Waiting(_) => {
            assert!(
                !all_done,
                "Waiting con tutte le righe viste a {:?}: {:?}",
                at(now),
                report.subs
            );
        }
    }
    // Una riga vista o in corso ha il suo fatto dove il passo lo misura; una non vista no.
    for r in &report.subs {
        if r.state == SubState::Todo {
            assert!(r.facts.is_empty(), "{:?} ha misure ma è da fare", r.key);
        }
    }
}

/// L'accordo a ogni quarto di secondo da `from` a `to`.
#[track_caller]
fn agree_between(j: &StepJudge, from: Instant, to: Instant) {
    let mut t = from;
    while t <= to {
        assert_agree(j, t);
        t += d(250);
    }
}

#[test]
fn every_step_has_a_ready_row_first_and_unique_labelled_rows() {
    let s = setup();
    for step in STEPS {
        let keys = step.subs();
        assert_eq!(keys.first(), Some(&SubKey::Ready), "{step:?}");
        for (i, k) in keys.iter().enumerate() {
            assert!(!keys[..i].contains(k), "{step:?}: {k:?} due volte");
            let label = k.label(step, &s);
            assert!(!label.is_empty() && label.chars().count() <= 66, "{label}");
        }
    }
    // Le note sono fuori dall'elenco, e solo dei passi 5 e 7.
    for step in STEPS {
        for k in step.notes() {
            assert!(
                !step.subs().contains(k),
                "{step:?}: {k:?} anche nell'elenco"
            );
        }
        let expected = match step {
            BenchStep::StopStream => 1,
            BenchStep::MuteAll => 2,
            _ => 0,
        };
        assert_eq!(step.notes().len(), expected, "{step:?}");
    }
}

#[test]
fn sub_fact_words_are_real_values_or_a_dash() {
    assert_eq!(
        SubFact::Stick {
            axis: 1,
            value: -1.0
        }
        .words(),
        "Rollio −100 %"
    );
    assert_eq!(
        SubFact::Stick {
            axis: 2,
            value: 0.424
        }
        .words(),
        "Salita 42 %"
    );
    assert_eq!(
        SubFact::Held {
            ms: 400,
            need_ms: 500
        }
        .words(),
        "tenuta 0,4 s su 0,5 s (mancano 0,1 s)"
    );
    let echo = |us: Option<u16>, limit: Option<i32>| SubFact::Echo {
        ch: 1,
        us,
        limit,
        above: false,
    };
    assert_eq!(
        echo(Some(1100), Some(1180)).words(),
        "canale 1: 1100 µs, serve sotto 1180 µs"
    );
    assert_eq!(echo(None, None).words(), "canale 1: —, serve —");
    assert_eq!(SubFact::Unknown("Assi grezzi").words(), "Assi grezzi: —");
    assert_eq!(
        SubFact::Elapsed {
            ms: 120,
            min_ms: Some(100),
            max_ms: 200
        }
        .words(),
        "dopo 120 ms (fra 100 e 200 ms)"
    );
}

// ---- Passo 1 ----

#[test]
fn echo_rows_tick_in_order_with_the_facts() {
    let all = eight();
    let (j, t0) = echo_run(&all, 600);
    // Prima di tutto: pronto, la prima direzione è quella che serve.
    assert_eq!(codes(&j, t0 + d(500)), "DNTTTTTTTT");
    // Il beccheggio avanti è tenuto, l'eco non è ancora arrivata: «Adesso» con le misure.
    let now = row(&j, t0 + d(1500), SubKey::Echo(Dir::PitchFwd));
    assert_eq!(now.state, SubState::Now);
    assert!(now
        .facts
        .iter()
        .any(|f| matches!(f, SubFact::Stick { axis: 0, value } if *value == 1.0)));
    assert!(now
        .facts
        .iter()
        .any(|f| matches!(f, SubFact::Held { ms: 500, .. })));
    // Eco a +1,6 s: spuntata, e la direzione dopo è quella che serve.
    assert_eq!(codes(&j, t0 + d(1700)), "DDNTTTTTTT");
    assert_eq!(codes(&j, t0 + d(2700)), "DDDNTTTTTT");
    // Tutte viste, la scheda deve ancora restare disarmata fino a un HEARTBEAT dopo.
    assert_eq!(codes(&j, t0 + d(9000)), "DDDDDDDDDN");
    assert_eq!(codes(&j, t0 + d(10_000)), "DDDDDDDDDD");
    agree_between(&j, t0, t0 + d(12_000));
}

#[test]
fn echo_rows_do_not_depend_on_the_feeding_order() {
    let t0 = base();
    let obs = echo_obs(t0, &eight(), 600);
    let a = run(BenchStep::Echo, t0, obs.clone());
    let b = run_in_order(BenchStep::Echo, t0, &shuffled(&obs));
    for ms in [500, 1500, 1700, 4700, 9000, 10_000] {
        assert_eq!(a.sub_steps(t0 + d(ms)), b.sub_steps(t0 + d(ms)), "{ms}");
    }
}

#[test]
fn echo_two_sticks_is_a_wrong_action_not_a_failure() {
    let t0 = base();
    let mut obs = beats(t0 - d(500), t0 + d(20_000), false);
    obs.extend(context(t0));
    // Beccheggio in fondo e salita a 0,42: due levette.
    obs.push(shaped(t0 + d(1000), 1.0, 0.0, 0.42, 0.0));
    let j = run(BenchStep::Echo, t0, obs);
    let now = t0 + d(1500);
    let why = wrong_text(&j, now, SubKey::Echo(Dir::PitchFwd));
    assert!(why.contains("salita") && why.contains("0,42"), "{why}");
    assert!(matches!(j.verdict(now), StepVerdict::Waiting(_)));
    assert_agree(&j, now);
}

#[test]
fn echo_wrong_channel_fails_on_the_held_direction_with_the_same_text() {
    let t0 = base();
    let mut obs = beats(t0 - d(500), t0 + d(20_000), false);
    obs.extend(context(t0));
    obs.extend(sweep_one(
        t0 + d(1000),
        [1.0, 0.0, 0.0, 0.0],
        [1100, 1500, 1500, 1500],
        600,
    ));
    let j = run(BenchStep::Echo, t0, obs);
    let now = t0 + d(2000);
    let StepVerdict::Failed(why) = j.verdict(now) else {
        panic!("atteso Failed");
    };
    assert_eq!(wrong_text(&j, now, SubKey::Echo(Dir::PitchFwd)), why);
    assert_agree(&j, now);
}

#[test]
fn echo_yaw_right_is_now_until_released_in_time_and_wrong_when_held_too_long() {
    let t0 = base();
    let yaw = |release_ms: u64| {
        let mut obs = beats(t0 - d(500), t0 + d(20_000), false);
        obs.extend(context(t0));
        obs.push(shaped(t0 + d(1000), 0.0, 0.0, 0.0, 1.0));
        obs.push(echo(t0 + d(1600), [1500, 1500, 1500, 1900]));
        obs.push(shaped(t0 + d(1000 + release_ms), 0.0, 0.0, 0.0, 0.0));
        run(BenchStep::Echo, t0, obs)
    };
    let j = yaw(1000);
    let r = row(&j, t0 + d(1800), SubKey::Echo(Dir::YawRight));
    assert_eq!(r.state, SubState::Now);
    assert!(r
        .facts
        .iter()
        .any(|f| matches!(f, SubFact::Elapsed { max_ms: 2000, .. })));
    // Lasciata a +2 s (1 s di tenuta): conta.
    assert_eq!(
        row(&j, t0 + d(2100), SubKey::Echo(Dir::YawRight)).state,
        SubState::Done
    );
    // Tenuta 2,5 s: non conta, e la riga lo dice senza fallire.
    let j = yaw(2500);
    let now = t0 + d(3600);
    assert!(wrong_text(&j, now, SubKey::Echo(Dir::YawRight)).contains("2 s"));
    assert!(matches!(j.verdict(now), StepVerdict::Waiting(_)));
}

#[test]
fn echo_board_armed_by_itself_fails_on_the_last_row() {
    let t0 = base();
    let all = eight();
    let mut obs = echo_obs(t0, &all, 600);
    obs.retain(|o| !matches!(o, BenchObs::Vehicle { .. }));
    obs.extend(beats(t0 - d(500), t0 + d(2000), false));
    obs.extend(beats(t0 + d(3500), t0 + d(20_000), true));
    let j = run(BenchStep::Echo, t0, obs);
    let now = t0 + d(10_000);
    let StepVerdict::Failed(why) = j.verdict(now) else {
        panic!("atteso Failed: {:?}", j.verdict(now));
    };
    assert_eq!(wrong_text(&j, now, SubKey::StayDisarmed), why);
    assert_agree(&j, now);
}

// ---- Passo 2 ----

#[test]
fn arm_rows_follow_the_stick_the_command_and_the_board() {
    let t0 = base();
    let j = run(BenchStep::ArmOffCentre, t0, arm_obs(t0, ROLL, refusal(t0)));
    // Il rollio è tenuto, il comando non è ancora partito: la levetta è vista «finora».
    let r = row(&j, t0 + d(700), SubKey::ArmStick);
    assert_eq!((r.state.clone(), r.so_far), (SubState::Done, true));
    assert_eq!(codes(&j, t0 + d(700)), "DDNTTT");
    // Rifiuto con il motivo giusto a +1 s; i 2 s dal rifiuto non sono ancora passati.
    assert_eq!(codes(&j, t0 + d(1100)), "DDDDDN");
    assert_eq!(codes(&j, t0 + d(3500)), "DDDDDD");
    assert_agree(&j, t0 + d(3500));
    let reason = row(&j, t0 + d(1100), SubKey::ArmReason);
    assert!(
        matches!(reason.facts.as_slice(), [SubFact::Elapsed { ms: 0, .. }])
            || matches!(reason.facts.as_slice(), [SubFact::Elapsed { .. }])
    );
    agree_between(&j, t0, t0 + d(6000));
}

#[test]
fn arm_wrong_sticks_are_wrong_rows_before_the_command() {
    let t0 = base();
    let at = |s: [f32; 4]| run(BenchStep::ArmOffCentre, t0, arm_obs(t0, s, Vec::new()));
    // Imbardata a destra e salita in giù: sbagliate.
    for s in [[0.0, 0.0, 0.0, 1.0], [0.0, 0.0, -1.0, 0.0]] {
        let j = at(s);
        assert!(matches!(
            row(&j, t0 + d(800), SubKey::ArmStick).state,
            SubState::Wrong(_)
        ));
        assert_agree(&j, t0 + d(800));
    }
    // Due levette: la causa è quella del giudice.
    let j = at([1.0, 0.0, 0.42, 0.0]);
    let why = wrong_text(&j, t0 + d(800), SubKey::ArmStick);
    assert!(why.contains("0,42"), "{why}");
    // Le levette al centro: serve una levetta.
    let j = at([0.0; 4]);
    assert_eq!(codes(&j, t0 + d(800)), "DNTTTT");
}

#[test]
fn arm_accepted_with_a_stick_out_fails_on_the_refusal_row() {
    let t0 = base();
    let extra = vec![ack(
        t0 + d(1000),
        VehicleCommand::Arm,
        CommandResult::Accepted,
    )];
    let j = run(BenchStep::ArmOffCentre, t0, arm_obs(t0, ROLL, extra));
    let now = t0 + d(1500);
    let StepVerdict::Failed(why) = j.verdict(now) else {
        panic!("atteso Failed");
    };
    assert_eq!(wrong_text(&j, now, SubKey::ArmRefused), why);
    assert_eq!(row(&j, now, SubKey::ArmSent).state, SubState::Done);
    assert_agree(&j, now);
}

#[test]
fn arm_wrong_reason_fails_on_the_reason_row() {
    let t0 = base();
    let extra = vec![
        text(t0 + d(980), "Arm: Pitch (RC2) is not neutral"),
        ack(t0 + d(1000), VehicleCommand::Arm, REJECTED),
    ];
    let j = run(BenchStep::ArmOffCentre, t0, arm_obs(t0, ROLL, extra));
    let now = t0 + d(3500);
    let StepVerdict::Failed(why) = j.verdict(now) else {
        panic!("atteso Failed");
    };
    assert_eq!(wrong_text(&j, now, SubKey::ArmReason), why);
    assert_eq!(row(&j, now, SubKey::ArmRefused).state, SubState::Done);
    assert_agree(&j, now);
}

#[test]
fn arm_discarded_attempt_turns_its_rows_back_to_todo() {
    let t0 = base();
    // Armamento a levette al centro: tentativo scartato, niente righe fatte dopo la levetta.
    let extra = vec![ack(
        t0 + d(1000),
        VehicleCommand::Arm,
        CommandResult::Accepted,
    )];
    let mut obs = arm_obs(t0, [0.0; 4], extra);
    obs.retain(|o| !matches!(o, BenchObs::Shaped { at, .. } if *at > t0));
    let j = run(BenchStep::ArmOffCentre, t0, obs);
    let now = t0 + d(1500);
    assert_eq!(j.retries(now).len(), 1);
    assert_eq!(codes(&j, now), "DNTTTT");
    assert_agree(&j, now);
}

// ---- Passi 3 e 6 ----

#[test]
fn loss_rows_tick_before_and_after_the_event() {
    let t0 = base();
    let l = t0 + d(1000);
    let (j, _) = pad_off(good_loss_extra(l), 400);
    // Il rollio a sinistra è tenuto da -0,6 s con l'eco a +0,5 s: tenuta 1,5 s a +0,9 s.
    let r = row(&j, t0 + d(700), SubKey::RollOnly);
    assert_eq!((r.state, r.so_far), (SubState::Done, true));
    let r = row(&j, t0 + d(900), SubKey::RollHeld);
    assert_eq!(r.state, SubState::Done);
    assert!(r.so_far);
    assert!(r.facts.iter().any(|f| matches!(f, SubFact::Held { .. })));
    assert!(r.facts.iter().any(|f| matches!(
        f,
        SubFact::Echo {
            ch: 1,
            us: Some(1100),
            ..
        }
    )));
    // Prima della tenuta: «Adesso» sulla tenuta, le altre da fare.
    assert_eq!(codes(&j, t0 + d(100)), "DDNTTTTT");
    // Perdita a +1 s: il passo si decide, il flusso e l'eco compaiono.
    assert_eq!(codes(&j, l + d(100)), "DDDDDNTT");
    assert_eq!(codes(&j, l + d(300)), "DDDDDDDN");
    assert_eq!(codes(&j, l + d(1300)), "DDDDDDDD");
    // Il flusso e l'eco dei passi in corso sono «finora».
    let r = row(&j, l + d(300), SubKey::NeutralFlow);
    assert!(r.so_far);
    agree_between(&j, t0, l + d(3000));
}

#[test]
fn loss_with_a_short_hold_is_discarded_and_rows_go_back_to_todo() {
    let t0 = base();
    let l = t0 + d(1000);
    let obs = loss_obs(t0, silent_at(l), l + d(400), good_loss_extra(l));
    // Il rollio è partito 0,5 s prima della perdita invece di 1,6 s.
    let obs: Vec<BenchObs> = obs
        .into_iter()
        .filter(|o| !matches!(o, BenchObs::Shaped { at, .. } if *at == t0 - d(600)))
        .chain([shaped(l - d(500), 0.0, -1.0, 0.0, 0.0)])
        .collect();
    let j = run(BenchStep::PadOff, t0, obs);
    let now = l + d(500);
    assert_eq!(j.retries(now).len(), 1);
    // Il passo ricomincia: le righe dell'evento tornano da fare.
    let c = codes(&j, now);
    assert!(c.ends_with("TTTT"), "{c}");
    assert_ne!(row(&j, now, SubKey::PadLost).state, SubState::Done);
    assert_agree(&j, now);
}

#[test]
fn loss_wrong_roll_is_shown_before_the_loss() {
    let t0 = base();
    let mut obs = beats_until(t0 - d(800), t0 + d(8200), t0 + d(8000));
    obs.extend(context(t0));
    // Salita e rollio insieme.
    obs.push(shaped(t0 - d(600), 0.0, -1.0, 0.42, 0.0));
    let j = run(BenchStep::PadOff, t0, obs);
    assert!(matches!(
        row(&j, t0, SubKey::RollOnly).state,
        SubState::Wrong(_)
    ));
    assert_agree(&j, t0);
    // Un'altra levetta da sola non è il rollio.
    let mut obs = beats_until(t0 - d(800), t0 + d(8200), t0 + d(8000));
    obs.extend(context(t0));
    obs.push(shaped(t0 - d(600), 1.0, 0.0, 0.0, 0.0));
    let j = run(BenchStep::PadOff, t0, obs);
    assert!(matches!(
        row(&j, t0, SubKey::RollOnly).state,
        SubState::Wrong(_)
    ));
}

#[test]
fn loss_failures_fall_on_the_row_that_missed() {
    let t0 = base();
    let l = t0 + d(1000);
    // Disarmo rifiutato.
    let mut extra = good_loss_extra(l);
    extra.retain(|o| {
        !matches!(
            o,
            BenchObs::Ack {
                cmd: VehicleCommand::Disarm,
                ..
            }
        )
    });
    extra.push(ack(l + d(300), VehicleCommand::Disarm, REJECTED));
    let (j, _) = pad_off(extra, 400);
    let now = l + d(1000);
    let StepVerdict::Failed(why) = j.verdict(now) else {
        panic!("atteso Failed: {:?}", j.verdict(now));
    };
    assert_eq!(wrong_text(&j, now, SubKey::DisarmAccepted), why);
    assert_eq!(row(&j, now, SubKey::EchoCentre).state, SubState::Done);
    assert_agree(&j, now);
    // Flusso fermato dopo la perdita.
    let mut extra = good_loss_extra(l);
    extra.push(BenchObs::StreamStopped { at: l + d(100) });
    let (j, _) = pad_off(extra, 400);
    let now = l + d(500);
    let StepVerdict::Failed(why) = j.verdict(now) else {
        panic!("atteso Failed");
    };
    assert_eq!(wrong_text(&j, now, SubKey::NeutralFlow), why);
    assert_agree(&j, now);
}

#[test]
fn stall_rows_tick_with_the_trigger_and_the_stale_reading() {
    let t0 = base();
    let t = t0 + d(1000);
    let mut obs = beats_until(t0 - d(800), t0 + d(8200), t + d(1400));
    obs.extend(context(t0));
    obs.push(shaped(t0 - d(600), 0.0, -1.0, 0.0, 0.0));
    obs.push(sent(t0 - d(600), ManualControl::new(0, -1000, 500, 0)));
    obs.push(echo(t0 + d(500), ROLL_LEFT_CH));
    obs.push(trigger(t, BenchStep::StallReader));
    obs.push(health(t + d(120), PadHealth::Stale, Some(t)));
    obs.push(sent(t + d(120), ManualControl::NEUTRAL));
    obs.push(echo(t + d(300), NEUTRAL_CH));
    obs.push(ack(
        t + d(300),
        VehicleCommand::Disarm,
        CommandResult::Accepted,
    ));
    let j = run(BenchStep::StallReader, t0, obs);
    // Prima del comando: rollio e tenuta (finora), il comando da dare.
    assert_eq!(codes(&j, t0 + d(900)), "DDDNTTTTT");
    // Comando e lettura ferma a 120 ms.
    let r = row(&j, t + d(150), SubKey::StallDetected);
    assert_eq!(r.state, SubState::Done);
    assert!(r.facts.contains(&SubFact::Health(PadHealth::Stale)));
    assert!(r.facts.iter().any(|f| matches!(
        f,
        SubFact::Elapsed {
            ms: 120,
            min_ms: Some(100),
            max_ms: 200
        }
    )));
    assert_eq!(codes(&j, t + d(2300)), "DDDDDDDDD");
    agree_between(&j, t0, t + d(3000));
}

#[test]
fn stall_outside_the_window_fails_on_the_detection_row() {
    let t0 = base();
    let t = t0 + d(1000);
    let mut obs = beats_until(t0 - d(800), t0 + d(8200), t + d(1400));
    obs.extend(context(t0));
    obs.push(shaped(t0 - d(600), 0.0, -1.0, 0.0, 0.0));
    obs.push(echo(t0 + d(500), ROLL_LEFT_CH));
    obs.push(trigger(t, BenchStep::StallReader));
    obs.push(health(t + d(400), PadHealth::Stale, Some(t)));
    let j = run(BenchStep::StallReader, t0, obs);
    let now = t + d(500);
    let StepVerdict::Failed(why) = j.verdict(now) else {
        panic!("atteso Failed");
    };
    assert_eq!(wrong_text(&j, now, SubKey::StallDetected), why);
    assert_agree(&j, now);
}

// ---- Passo 4 ----

#[test]
fn out_of_range_rows_tick_from_still_sticks_to_the_detection() {
    let t0 = base();
    let l = t0 + d(1000);
    let (j, _) = range_run(silent_at(l));
    // Joypad vivo e fermo da prima dell'apertura: «ferme» finora.
    let r = row(&j, t0 + d(300), SubKey::Quiet);
    assert_eq!(r.state, SubState::Done);
    assert!(r.so_far);
    assert!(r.facts.iter().any(|f| matches!(f, SubFact::Held { .. })));
    // Muto a 150 ms dall'ultimo segnale.
    let c = codes(&j, l + d(100));
    assert!(c.starts_with("DDDD"), "{c}");
    let r = row(&j, l + d(100), SubKey::DetectedFast);
    assert!(r
        .facts
        .iter()
        .any(|f| matches!(f, SubFact::Elapsed { ms: 150, .. })));
    agree_between(&j, t0, t0 + d(3200));
    assert_eq!(codes(&j, t0 + d(3200)), "DDDDD");
}

#[test]
fn out_of_range_moved_sticks_discard_the_attempt() {
    let t0 = base();
    let l = t0 + d(1000);
    let mut obs = beats(t0 - d(800), t0 + d(3200), false);
    obs.extend(context(t0));
    obs.push(raw(t0 - d(5000)));
    obs.push(shaped(l - d(300), 0.5, 0.0, 0.0, 0.0));
    obs.push(silent_at(l));
    let j = run(BenchStep::PadOutOfRange, t0, obs);
    let now = l + d(100);
    assert_eq!(j.retries(now).len(), 1);
    assert!(codes(&j, now).ends_with("TTT"), "{}", codes(&j, now));
    assert_agree(&j, now);
}

#[test]
fn out_of_range_disconnected_fails_on_the_silent_row() {
    let t0 = base();
    let l = t0 + d(1000);
    let (j, _) = range_run(health(l, PadHealth::Disconnected, Some(l - d(150))));
    let now = t0 + d(3200);
    let StepVerdict::Failed(why) = j.verdict(now) else {
        panic!("atteso Failed: {:?}", j.verdict(now));
    };
    assert_eq!(wrong_text(&j, now, SubKey::PadSilent), why);
    assert_agree(&j, now);
}

// ---- Passi 5 e 7 ----

#[test]
fn failsafe_rows_tick_and_the_stream_row_only_confirms() {
    let t = base() + d(1000);
    for step in [BenchStep::StopStream, BenchStep::MuteAll] {
        let extra = vec![
            BenchObs::StreamStopped { at: t + d(50) },
            text(t + d(1020), "Radio Failsafe - Disarming"),
            hb_crit(t + d(1250), false),
        ];
        let (j, _) = failsafe_run(step, extra);
        assert_eq!(codes(&j, t - d(100)), "DNTTT");
        assert_eq!(codes(&j, t + d(100)), "DDNTT");
        // Il flusso fermato sta nelle note, con la misura vera.
        let notes = j.report(t + d(100)).notes;
        assert_eq!(notes[0].key, SubKey::StreamStopped);
        assert_eq!(notes[0].state, SubState::Done);
        assert!(notes[0]
            .facts
            .iter()
            .any(|f| matches!(f, SubFact::Elapsed { ms: 50, .. })));
        let r = row(&j, t + d(1100), SubKey::RadioFailsafe);
        assert!(r
            .facts
            .iter()
            .any(|f| matches!(f, SubFact::Elapsed { ms: 1020, .. })));
        agree_between(&j, t - d(200), t + d(6000));
        // Senza flusso fermato il passo passa lo stesso e la nota resta senza misura.
        let (j2, _) = failsafe_run(
            step,
            vec![
                text(t + d(1020), "Radio Failsafe - Disarming"),
                hb_crit(t + d(1250), false),
            ],
        );
        assert_eq!(j2.verdict(t + d(6000)), StepVerdict::Passed);
        let note = &j2.report(t + d(6000)).notes[0];
        assert_eq!((note.state.clone(), note.facts.len()), (SubState::Todo, 0));
        assert_agree(&j2, t + d(6000));
    }
}

#[test]
fn failsafe_gcs_heartbeat_note_has_no_data_and_is_never_ticked() {
    let t = base() + d(1000);
    let (j, _) = failsafe_run(
        BenchStep::MuteAll,
        vec![
            text(t + d(1020), "Radio Failsafe - Disarming"),
            hb_crit(t + d(1250), false),
        ],
    );
    for ms in [0, 1000, 2000, 6000] {
        let notes = j.report(t + d(ms)).notes;
        let r = notes
            .iter()
            .find(|n| n.key == SubKey::GcsHeartbeat)
            .expect("la nota");
        assert_eq!(r.state, SubState::Todo);
        assert!(r.facts.is_empty());
    }
}

#[test]
fn failsafe_missing_text_fails_on_the_radio_row() {
    let t = base() + d(1000);
    let (j, _) = failsafe_run(BenchStep::StopStream, Vec::new());
    let now = t + d(6000);
    let StepVerdict::Failed(why) = j.verdict(now) else {
        panic!("atteso Failed: {:?}", j.verdict(now));
    };
    assert_eq!(wrong_text(&j, now, SubKey::RadioFailsafe), why);
    assert_agree(&j, now);
}

#[test]
fn failsafe_commanded_disarm_discards_the_attempt() {
    let t = base() + d(1000);
    let (j, _) = failsafe_run(
        BenchStep::StopStream,
        vec![
            text(t + d(1020), "Radio Failsafe - Disarming"),
            BenchObs::CommandSent {
                at: t + d(800),
                cmd: VehicleCommand::Disarm,
            },
            hb_crit(t + d(1250), false),
            ack(t + d(1300), VehicleCommand::Disarm, CommandResult::Accepted),
        ],
    );
    let now = t + d(6000);
    assert!(!j.retries(now).is_empty());
    // La scheda è disarmata: «Pronto» chiede di armarla ed è l'unica cosa da fare adesso; il
    // comando di prova resta da dare dopo.
    assert_eq!(codes(&j, now), "NTTTT");
    assert_agree(&j, now);
}

// ---- Passo 8 ----

#[test]
fn background_rows_tick_from_rest_to_the_confirmation() {
    let t0 = base();
    let j = run(BenchStep::Background, t0, background_obs(t0, 500));
    // In primo piano e le levette al centro: al centro è fatto, il fuoco da perdere.
    let c = codes(&j, t0 + d(200));
    assert!(c.starts_with("DDNTTT"), "{c}");
    // Senza fuoco, levette al centro: la levetta da muovere.
    assert!(
        codes(&j, t0 + d(800)).starts_with("DDDN"),
        "{}",
        codes(&j, t0 + d(800))
    );
    // Levetta in fondo da +1 s, eco a +1,6 s e conferma al fotogramma dopo.
    let c = codes(&j, t0 + d(1300));
    assert!(c.starts_with("DDDN"), "{c}");
    assert_eq!(codes(&j, t0 + d(3000)), "DDDDDDD");
    agree_between(&j, t0, t0 + d(4000));
}

#[test]
fn background_back_in_front_is_a_wrong_confirmation() {
    let t0 = base();
    let mut obs = beats(t0 - d(500), t0 + d(5000), false);
    obs.extend(context(t0));
    obs.extend(frames(t0, t0 + d(400), true));
    obs.extend(frames(t0 + d(500), t0 + d(1599), false));
    obs.extend(frames(t0 + d(1700), t0 + d(5000), true));
    obs.extend(sweep_one(
        t0 + d(1000),
        [0.0, 1.0, 0.0, 0.0],
        [1900, 1500, 1500, 1500],
        600,
    ));
    let j = run(BenchStep::Background, t0, obs);
    let now = t0 + d(1750);
    assert!(wrong_text(&j, now, SubKey::FocusConfirmed).contains("primo piano"));
    assert!(matches!(j.verdict(now), StepVerdict::Waiting(_)));
}

// ---- Passo 9 ----

#[test]
fn kill_rows_tick_through_the_two_phases() {
    let t0 = base();
    let mut obs = kill_obs(t0, t0 + d(6100));
    obs.extend(kill_hold(t0, CommandResult::Accepted));
    let j = run(BenchStep::Kill, t0, obs);
    assert_eq!(codes(&j, t0 + d(500)), "DNTTTTT");
    assert_eq!(codes(&j, t0 + d(1200)), "DDNTTTT");
    assert_eq!(codes(&j, t0 + d(1600)), "DDDNTTT");
    assert_eq!(codes(&j, t0 + d(3600)), "DDDDNTT");
    assert_eq!(codes(&j, t0 + d(6200)), "DDDDDDN");
    assert_eq!(codes(&j, t0 + d(7600)), "DDDDDDD");
    let r = row(&j, t0 + d(6200), SubKey::KillAccepted);
    assert!(r
        .facts
        .iter()
        .any(|f| matches!(f, SubFact::Elapsed { ms: 50, .. })));
    agree_between(&j, t0, t0 + d(9000));
}

#[test]
fn kill_fired_in_the_first_phase_fails_on_the_release_row() {
    let t0 = base();
    let mut obs = beats_until(t0 - d(500), t0 + d(9500), t0 + d(9000));
    obs.extend(context(t0));
    obs.push(kill(t0 + d(1100), KillGesture::Started));
    obs.push(kill(t0 + d(2100), KillGesture::Fired));
    let j = run(BenchStep::Kill, t0, obs);
    let now = t0 + d(2200);
    let StepVerdict::Failed(why) = j.verdict(now) else {
        panic!("atteso Failed");
    };
    assert_eq!(wrong_text(&j, now, SubKey::KillRelease), why);
    assert_agree(&j, now);
}

#[test]
fn kill_cancelled_by_a_loss_discards_the_attempt() {
    let t0 = base();
    let mut obs = beats_until(t0 - d(500), t0 + d(9500), t0 + d(9000));
    obs.extend(context(t0));
    obs.push(kill(t0 + d(1100), KillGesture::Started));
    obs.push(kill(
        t0 + d(1500),
        KillGesture::Cancelled(KillCancel::PadLost),
    ));
    let j = run(BenchStep::Kill, t0, obs);
    let now = t0 + d(1600);
    assert_eq!(j.retries(now).len(), 1);
    assert_eq!(codes(&j, now), "DNTTTTT");
}

// ---- Dati ignoti ----

#[test]
fn unknown_data_is_a_dash_and_never_a_tick() {
    let t0 = base();
    // Senza HEARTBEAT: «Pronto» non è fatto e dice perché.
    let mut obs = context(t0);
    obs.push(shaped(t0 + d(500), 1.0, 0.0, 0.0, 0.0));
    let j = run(BenchStep::Echo, t0, obs);
    let r = row(&j, t0 + d(600), SubKey::Ready);
    assert_eq!(r.state, SubState::Now);
    assert!(matches!(r.facts.as_slice(), [SubFact::Text(t)] if t.contains("HEARTBEAT")));
    let c = codes(&j, t0 + d(600));
    assert!(c.starts_with('N') && !c.contains('D'), "{c}");
    // Senza ARMING_RUDDER letto: stesso.
    let mut s = setup();
    s.arming_rudder = None;
    let mut obs = beats(t0 - d(500), t0 + d(5000), false);
    obs.extend(context(t0));
    let j = run_with(BenchStep::Echo, t0, s, &obs);
    assert_eq!(row(&j, t0 + d(600), SubKey::Ready).state, SubState::Now);
    // Senza i canali della scheda l'eco e la soglia sono «—».
    let mut s = setup();
    s.board = None;
    let mut obs = beats(t0 - d(500), t0 + d(5000), false);
    obs.extend(context(t0));
    obs.push(shaped(t0 + d(500), 1.0, 0.0, 0.0, 0.0));
    let j = run_with(BenchStep::Echo, t0, s, &obs);
    let r = row(&j, t0 + d(900), SubKey::Echo(Dir::PitchFwd));
    assert_eq!(r.state, SubState::Now);
    assert!(r.facts.iter().any(|f| matches!(
        f,
        SubFact::Echo {
            us: None,
            limit: None,
            ..
        }
    )));
    // Senza assi grezzi la prova del passo 4 lo dice e non spunta.
    let mut obs = beats(t0 - d(800), t0 + d(3200), false);
    obs.extend(context(t0));
    let j = run(BenchStep::PadOutOfRange, t0, obs);
    let r = row(&j, t0 + d(300), SubKey::Quiet);
    assert_ne!(r.state, SubState::Done);
    assert!(r.facts.contains(&SubFact::Unknown("Assi grezzi")));
}

// ---- Coerenza lungo le sequenze complete ----

#[test]
fn rows_and_verdict_agree_along_the_full_bench_sequence() {
    let t = base();
    let s = |x: f64| t + Duration::from_secs_f64(x);
    let obs = full_obs();
    let plan = [
        (0.0, 9.5),
        (10.0, 14.0),
        (16.0, 18.0),
        (21.0, 23.0),
        (25.5, 29.0),
        (30.5, 32.0),
        (35.5, 39.0),
        (40.0, 42.5),
        (45.0, 51.0),
    ];
    for (step, (open, check)) in STEPS.into_iter().zip(plan) {
        let mut j = StepJudge::new(step, s(open), setup());
        for o in obs.iter().filter(|o| o.at() <= s(check)) {
            j.feed(o);
        }
        // L'accordo a ogni quarto di secondo dall'apertura al controllo.
        let mut x = open;
        while x <= check {
            assert_agree(&j, s(x));
            x += 0.25;
        }
        // La sequenza completa passa, con tutte le righe viste (Pronto compreso).
        assert_eq!(j.verdict(s(check)), StepVerdict::Passed, "{step:?}");
        for r in j.sub_steps(s(check)) {
            assert_eq!(r.state, SubState::Done, "{step:?} {:?}", r.key);
        }
    }
}

#[test]
fn rows_never_contradict_the_verdict_while_the_order_of_the_data_changes() {
    let t = base();
    let s = |x: f64| t + Duration::from_secs_f64(x);
    let obs = full_obs();
    let plan = [
        (0.0, 9.5),
        (10.0, 14.0),
        (16.0, 18.0),
        (21.0, 23.0),
        (25.5, 29.0),
        (30.5, 32.0),
        (35.5, 39.0),
        (40.0, 42.5),
        (45.0, 51.0),
    ];
    for (step, (open, check)) in STEPS.into_iter().zip(plan) {
        let part: Vec<BenchObs> = obs.iter().filter(|o| o.at() <= s(check)).cloned().collect();
        let a = run_with(step, s(open), setup(), &part);
        let b = run_in_order(step, s(open), &shuffled(&part));
        let mut x = open;
        while x <= check {
            assert_eq!(a.sub_steps(s(x)), b.sub_steps(s(x)), "{step:?} a {x}");
            x += 0.5;
        }
    }
}

#[test]
fn arm_accepted_marks_the_stick_only_when_the_judge_reads_one_to_refuse() {
    let t0 = base();
    let accepted = |s: [f32; 4]| {
        let extra = vec![ack(
            t0 + d(1000),
            VehicleCommand::Arm,
            CommandResult::Accepted,
        )];
        let j = run(BenchStep::ArmOffCentre, t0, arm_obs(t0, s, extra));
        (
            j.verdict(t0 + d(1500)),
            row(&j, t0 + d(1500), SubKey::ArmStick),
        )
    };
    // Una levetta da sola (non la discesa): c'è il fatto, e il fallimento cade sul rifiuto.
    let (v, r) = accepted(ROLL);
    assert!(matches!(v, StepVerdict::Failed(_)));
    assert_eq!(r.state, SubState::Done);
    // A riposo, con due levette o con la salita in giù: nessuna spunta alla levetta.
    for s in [[0.0; 4], [1.0, 0.0, 0.42, 0.0], [0.0, 0.0, -1.0, 0.0]] {
        let (_, r) = accepted(s);
        assert_ne!(r.state, SubState::Done, "{s:?}");
    }
}

#[test]
fn ready_does_not_stay_done_when_the_pad_falls_mid_step_unless_the_step_loses_it() {
    let t0 = base();
    let mut obs = beats(t0 - d(500), t0 + d(20_000), false);
    obs.extend(context(t0));
    obs.extend(sweep_one(
        t0 + d(1000),
        [1.0, 0.0, 0.0, 0.0],
        [1500, 1100, 1500, 1500],
        600,
    ));
    obs.push(health(t0 + d(3000), PadHealth::Disconnected, None));
    let j = run(BenchStep::Echo, t0, obs);
    // La prima direzione è fatta, il joypad è caduto: «Pronto» lo dice.
    assert_eq!(row(&j, t0 + d(2000), SubKey::Ready).state, SubState::Done);
    assert_eq!(row(&j, t0 + d(3500), SubKey::Ready).state, SubState::Now);
    // Passo 3: il joypad si perde apposta, e «Pronto» resta com'era.
    let l = t0 + d(1000);
    let (j, _) = pad_off(good_loss_extra(l), 400);
    assert_eq!(row(&j, l + d(300), SubKey::Ready).state, SubState::Done);
}
