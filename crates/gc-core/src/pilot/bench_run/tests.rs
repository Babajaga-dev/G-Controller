use std::time::{Duration, Instant};

use super::*;
use crate::link::{BoardIdentity, BoardUid};
use crate::pilot::bench::tests::{
    ack, base, beats, context, d, echo, eight, full_obs, hb, hb_crit, health, raw, raw_axes, setup,
    shaped, sweep_one, text, trigger, NEUTRAL_CH,
};
use crate::pilot::bench::{raw_still, SubKey, SubState, OVERRIDES_CLEARED};
use crate::pilot::{CommandResult, PadHealth, VehicleCommand, AXES};

/// Il joypad, la configurazione e la scheda delle prove.
fn id() -> BenchIdentity {
    BenchIdentity::new(
        "030000005e040000130b000011050000",
        0x0123_4567_89ab_cdef,
        BoardIdentity {
            system: 1,
            component: 1,
            uid: BoardUid::Known {
                uid: 42,
                uid2: [0; 18],
            },
        },
    )
}

/// Le voci `obs` dalla n. `seq` in poi; il numero della prossima.
fn feed_from(run: &mut BenchRun, seq: u64, obs: &[BenchObs]) -> u64 {
    let mut n = seq;
    for o in obs {
        run.feed(n, o);
        n += 1;
    }
    n
}

/// Una voce che non dice niente al giudice e porta avanti la cronologia: il giudice riceve
/// le voci fino a `PASS_LAG` prima dell'ultima.
fn later(at: Instant) -> BenchObs {
    BenchObs::LateTick { at, missed: 0 }
}

fn meta() -> PassMeta {
    PassMeta {
        date: "2026-12-03".into(),
        gc_version: "0.2.5".into(),
        sdl_version: "3.4.20".into(),
        board: "MAV_SYSID 1 · ArduCopter 4.8.0 dev".into(),
    }
}

#[track_caller]
fn assert_waiting(v: StepVerdict, needles: &[&str]) {
    match v {
        StepVerdict::Waiting(w) => {
            for n in needles {
                assert!(w.contains(n), "«{w}» non contiene «{n}»");
            }
        }
        other => panic!("atteso Waiting con {needles:?}, avuto {other:?}"),
    }
}

/// La prova intera, voce per voce.
fn whole_run(obs: &[BenchObs]) -> BenchRun {
    let mut run = BenchRun::new(base(), setup(), id());
    feed_from(&mut run, 0, obs);
    run
}

/// Lo stato fermo da oltre 30 s (guida, salute, levette) non è più nella cronologia: la
/// prova lo riceve da `seed` e i nove passi vanno avanti. Senza, la guida resta ignota e il
/// passo 1 non parte mai (il difetto visto al banco col simulatore l'08/12).
#[test]
fn the_seeded_state_lets_the_nine_steps_pass() {
    let t0 = base();
    let (state, rest): (Vec<BenchObs>, Vec<BenchObs>) = full_obs().into_iter().partition(|o| {
        o.at() < t0
            && matches!(
                o,
                BenchObs::Drive { .. }
                    | BenchObs::Health { .. }
                    | BenchObs::Shaped { .. }
                    | BenchObs::Raw { .. }
            )
    });
    assert!(state.iter().any(|o| matches!(o, BenchObs::Drive { .. })));
    // Senza lo stato di prima: fermo al passo 1, con il motivo della guida, per tutto il
    // tempo del passo 1 della prova intera (i primi 10 s).
    let first: Vec<BenchObs> = rest
        .iter()
        .filter(|o| o.at() < t0 + d(10_000))
        .cloned()
        .collect();
    let mut run = BenchRun::new(t0, setup(), id());
    feed_from(&mut run, 0, &first);
    assert_eq!(run.current(), Some(BenchStep::Echo));
    assert_waiting(run.poll(), &["Guida (Normale o Cine) non ancora ricevuta"]);
    // Con lo stato di prima la prova intera passa, e in ogni momento di ognuno dei nove passi
    // c'è una cosa da fare adesso: una riga «Adesso» (o sbagliata, con il perché), e mai
    // un'azione «Adesso» insieme a «Pronto» da fare. (Al passo 8 due righe possono essere
    // «Adesso» insieme: la levetta tenuta in secondo piano e l'eco che la segue sono lo
    // stesso gesto.)
    let mut run = BenchRun::new(t0, setup(), id());
    run.seed(&state);
    let mut seen = Vec::new();
    for (n, o) in rest.iter().enumerate() {
        run.feed(n as u64, o);
        let (Some(step), Some(j)) = (run.current(), run.judge()) else {
            continue;
        };
        if seen.last() != Some(&step) {
            seen.push(step);
        }
        let rows = j.sub_steps(run.clock());
        let doing: Vec<_> = rows
            .iter()
            .filter(|r| matches!(r.state, SubState::Now | SubState::Wrong(_)))
            .collect();
        assert!(!doing.is_empty(), "{step:?} senza niente da fare: {rows:?}");
        let ready_now = rows
            .iter()
            .any(|r| r.key == SubKey::Ready && r.state == SubState::Now);
        let actions_now = doing.iter().filter(|r| r.key != SubKey::Ready).count();
        assert!(!(ready_now && actions_now > 0), "{step:?}: {rows:?}");
    }
    assert_eq!(seen, STEPS, "i nove passi, nell'ordine");
    assert_eq!(run.current(), None, "{:?}", run.results());
}

#[test]
fn run_advances_only_on_pass() {
    let obs = full_obs();
    let mut run = BenchRun::new(base(), setup(), id());
    let mut seen = vec![run.current()];
    for (n, o) in obs.iter().enumerate() {
        let before = run.current();
        run.feed(n as u64, o);
        if run.current() != before {
            // Si avanza di un passo alla volta, e il passo lasciato è superato.
            let i = STEPS
                .iter()
                .position(|s| Some(*s) == before)
                .expect("passo");
            assert_eq!(run.current(), STEPS.get(i + 1).copied());
            assert_eq!(run.results().get(i), Some(&(STEPS[i], StepVerdict::Passed)));
            seen.push(run.current());
        }
    }
    assert_eq!(seen.len(), 10, "{seen:?}");
    assert_eq!(run.current(), None);
    // Un passo fallito non avanza: il canale sbagliato al passo 1.
    let t0 = base();
    let mut run = BenchRun::new(t0, setup(), id());
    let mut obs = vec![hb(t0 - d(500), false), hb(t0 + d(500), false)];
    obs.extend(context(t0));
    obs.extend(sweep_one(
        t0 + d(100),
        [1.0, 0.0, 0.0, 0.0],
        [1100, 1100, 1500, 1500],
        600,
    ));
    obs.push(hb(t0 + d(1500), false));
    obs.sort_by_key(BenchObs::at);
    feed_from(&mut run, 0, &obs);
    assert!(
        matches!(run.poll(), StepVerdict::Failed(_)),
        "{:?}",
        run.poll()
    );
    assert_eq!(run.current(), Some(BenchStep::Echo));
}

#[test]
fn pass_needs_all_nine() {
    let obs = full_obs();
    let mut run = BenchRun::new(base(), setup(), id());
    let mut n = 0u64;
    // Fino all'ultimo passo superato escluso: nessun fatto.
    while run.current().is_some() {
        let Some(o) = obs.get(n as usize) else {
            break;
        };
        if run.current() == Some(BenchStep::Kill) {
            assert_eq!(run.pass(meta()), None);
        }
        run.feed(n, o);
        n += 1;
    }
    assert_eq!(run.current(), None, "{:?}", run.results());
    let facts = run.pass(meta()).expect("nove passi superati");
    assert_eq!(facts.date, "2026-12-03");
    assert_eq!(facts.board, "MAV_SYSID 1 · ArduCopter 4.8.0 dev");
    assert_eq!(facts.attempts.len(), 9);
    for (a, s) in facts.attempts.iter().zip(STEPS) {
        assert_eq!(a.step, s.title());
        assert_eq!((a.discarded, a.failures), (0, 0), "{a:?}");
    }
    // Le misure vengono dai passi, con il numero e il titolo del passo.
    assert!(!facts.measures.is_empty());
    for m in &facts.measures {
        assert!(m.what.starts_with("Passo "), "{m:?}");
    }
    for k in [3, 5, 7, 9] {
        assert!(
            facts
                .measures
                .iter()
                .any(|m| m.what.starts_with(&format!("Passo {k} · "))),
            "passo {k}: {:?}",
            facts.measures
        );
    }
}

/// Il pilota sceglie un passo non superato fuori dall'ordine (il passo 2 al chiuso non si
/// può fare): il passo scelto diventa il corrente, quello lasciato torna «da fare» e la
/// prova non è superata finché mancano dei passi. Un passo superato o già corrente non si
/// sceglie.
#[test]
fn a_step_not_passed_can_be_chosen_out_of_order() {
    let t0 = base();
    let mut run = BenchRun::starting_at(t0, setup(), id(), BenchStep::ArmOffCentre);
    run.select(BenchStep::PadOff);
    assert_eq!(run.current(), Some(BenchStep::PadOff));
    let steps: Vec<BenchStep> = run.results().iter().map(|r| r.0).collect();
    assert_eq!(steps, vec![BenchStep::Echo, BenchStep::PadOff]);
    assert_eq!(run.results()[0].1, StepVerdict::Passed);
    run.select(BenchStep::Echo);
    assert_eq!(
        run.current(),
        Some(BenchStep::PadOff),
        "superato: non si sceglie"
    );
    run.select(BenchStep::ArmOffCentre);
    assert_eq!(run.current(), Some(BenchStep::ArmOffCentre));
    assert_eq!(run.pass(meta()), None);
}

/// Il fuoco entra con `feed_focus` all'ora del fotogramma: in anticipo, in ritardo o in
/// disordine rispetto alla cronologia, il verdetto è lo stesso.
#[test]
fn focus_feeds_the_judge() {
    let all = full_obs();
    let (focus, timeline): (Vec<BenchObs>, Vec<BenchObs>) = all
        .iter()
        .cloned()
        .partition(|o| matches!(o, BenchObs::Focus { .. }));
    assert!(!focus.is_empty());
    let with_focus = |lead_ms: i64| {
        let mut run = BenchRun::new(base(), setup(), id());
        let mut pending: Vec<BenchObs> = focus.clone();
        for (n, o) in timeline.iter().enumerate() {
            // I fotogrammi fino all'ora della voce più (o meno) l'anticipo, al contrario.
            let edge = if lead_ms >= 0 {
                o.at() + d(lead_ms as u64)
            } else {
                o.at() - d((-lead_ms) as u64)
            };
            let (now, later): (Vec<BenchObs>, Vec<BenchObs>) =
                pending.into_iter().partition(|f| f.at() <= edge);
            pending = later;
            for f in now.iter().rev() {
                if let BenchObs::Focus { at, focused } = f {
                    run.feed_focus(*at, *focused);
                }
            }
            run.feed(n as u64, o);
        }
        for f in pending.iter().rev() {
            if let BenchObs::Focus { at, focused } = f {
                run.feed_focus(*at, *focused);
            }
        }
        run.results()
    };
    let reference = whole_run(&all).results();
    assert_eq!(reference.len(), 9);
    assert!(reference.iter().all(|r| r.1 == StepVerdict::Passed));
    for lead in [300, 40, -300] {
        assert_eq!(with_focus(lead), reference, "anticipo {lead} ms");
    }
    // Senza fotogrammi il passo 8 non si chiude.
    let mut run = BenchRun::new(base(), setup(), id());
    feed_from(&mut run, 0, &timeline);
    assert_eq!(run.current(), Some(BenchStep::Background));
}

/// Passo 5 con il testo del failsafe a comando + 3,4 s, registrato un giro dopo: con
/// l'orologio dell'interfaccia (comando + 3,52 s) sarebbe un falso «fallito»; con quello
/// della cronologia il passo aspetta e poi passa.
#[test]
fn poll_uses_the_timeline_clock() {
    let t0 = base();
    let t = t0 + d(1000);
    let mut first = vec![
        hb(t - d(1400), false),
        hb(t - d(400), true),
        trigger(t, BenchStep::StopStream),
    ];
    first.extend(context(t0));
    first.extend([
        hb(t + d(600), true),
        hb_crit(t + d(1600), true),
        hb_crit(t + d(2600), true),
    ]);
    first.sort_by_key(BenchObs::at);
    let late = vec![
        text(t + d(3400), "Radio Failsafe - Disarming"),
        hb_crit(t + d(3450), false),
        hb_crit(t + d(4800), false),
        later(t + d(5000)),
    ];
    // Il giudice guardato con l'ora dell'interfaccia sbaglia.
    let mut j = StepJudge::new(BenchStep::StopStream, t0, setup());
    for o in &first {
        j.feed(o);
    }
    assert!(matches!(j.verdict(t + d(3520)), StepVerdict::Failed(_)));
    let mut run = BenchRun::starting_at(t0, setup(), id(), BenchStep::StopStream);
    let n = feed_from(&mut run, 0, &first);
    // Il giudice ha le voci fino a `PASS_LAG` prima dell'ultima.
    assert_eq!(run.clock(), t + d(2600) - PASS_LAG);
    assert_waiting(run.poll(), &["Radio Failsafe"]);
    feed_from(&mut run, n, &late);
    assert_eq!(
        run.current(),
        Some(BenchStep::StallReader),
        "{:?}",
        run.results()
    );
}

/// n5-1 della ri-revisione 5 del task 25: dopo la coda buttata la cronologia riprende dalla
/// voce n. `first` senza un «dati persi»; il cursore non torna mai indietro.
#[test]
fn a_restart_after_a_gap_moves_the_cursor_without_a_data_loss() {
    let t0 = base();
    let mut run = BenchRun::new(t0, setup(), id());
    let mut obs = vec![hb(t0 - d(500), false)];
    obs.extend(context(t0));
    let n = feed_from(&mut run, 10, &obs);
    run.restart_after_gap(id(), setup(), "coda buttata".into(), n + 5);
    run.feed(n + 5, &hb(t0 + d(500), false));
    run.resume(Pause::Gap, "coda buttata");
    assert!(!run.paused(Pause::Gap));
    assert_eq!(run.cursor(), Some(n + 6));
    run.restart_after_gap(id(), setup(), "coda buttata".into(), n + 1);
    assert_eq!(run.cursor(), Some(n + 6));
    run.feed(n + 6, &hb(t0 + d(1500), false));
    run.resume(Pause::Gap, "coda buttata");
    assert!(!matches!(run.poll(), StepVerdict::Waiting(w) if w.contains(DATA_LOST)));
    assert_eq!(run.attempts()[0], (BenchStep::Echo, 0, 0));
}

/// n6-1 della ri-revisione 6 del task 25: dopo la coda buttata il passo 1 si apre oltre il
/// buco, come dopo «Ripeti solo questo passo», con lo stato della cronologia di adesso. Il giro
/// delle otto direzioni dopo il ritorno lo supera: niente fallimento per un buco di HEARTBEAT che
/// il pilota non ha fatto, niente tentativi in più.
#[test]
fn a_restart_after_a_gap_opens_step_one_past_the_gap() {
    let t0 = base();
    let mut run = BenchRun::new(t0, setup(), id());
    let mut obs = vec![hb(t0 - d(500), false)];
    obs.extend(context(t0));
    obs.extend(beats(t0 + d(500), t0 + d(2500), false));
    obs.sort_by_key(BenchObs::at);
    let n = feed_from(&mut run, 0, &obs);
    let before = run.attempts()[0];
    // Sei minuti dopo: la cronologia degli ultimi 30 s, dalla voce n. `n + 1000`.
    let back = t0 + d(360_000);
    let mut kept = context(back);
    kept.extend(beats(back - d(29_500), back, false));
    kept.sort_by_key(BenchObs::at);
    let first = n + 1000;
    // n7-2 della ri-revisione 7: con la cronologia ancora vuota il passo 1 resta fermo,
    // senza contare e senza un giudice aperto prima del buco.
    run.restart_after_gap(id(), setup(), "coda buttata".into(), first);
    run.resume(Pause::Gap, "coda buttata");
    assert!(run.paused(Pause::Gap));
    assert_waiting(run.poll(), &["coda buttata"]);
    feed_from(&mut run, first, &kept);
    run.resume(Pause::Gap, "coda buttata");
    assert!(!run.paused(Pause::Gap));
    assert_eq!(run.current(), Some(BenchStep::Echo));
    assert_eq!(run.cursor(), Some(first + kept.len() as u64));
    assert_waiting(run.poll(), &["coda buttata"]);
    // Il giro delle otto direzioni dopo il ritorno, con un HEARTBEAT al secondo.
    let mut sweep: Vec<BenchObs> = eight()
        .iter()
        .enumerate()
        .flat_map(|(i, (s, ch))| sweep_one(back + d(1000 + 1000 * i as u64), *s, *ch, 600))
        .collect();
    sweep.extend(beats(back + d(1000), back + d(12_000), false));
    sweep.push(later(back + d(14_000)));
    sweep.sort_by_key(BenchObs::at);
    feed_from(&mut run, first + kept.len() as u64, &sweep);
    assert_eq!(
        run.results().first(),
        Some(&(BenchStep::Echo, StepVerdict::Passed)),
        "{:?}",
        run.results()
    );
    assert_eq!(run.attempts()[0], before);
}

/// Nota (3) della ri-revisione 6 del task 25: le voci tenute in coda con la pagina non a
/// schermo arrivano con il passo in corso fermo (`Pause::Away`) e non arrivano al suo
/// giudice, che si riapre dopo l'ultima e si rifà davanti alla pagina; il resto della prova
/// va avanti con le voci nuove, senza tentativi in più. Il giro delle otto direzioni fatto
/// fuori dalla pagina non lo supera.
#[test]
fn an_exit_reopens_the_step_in_progress() {
    let t0 = base();
    let mut run = BenchRun::new(t0, setup(), id());
    let mut obs = vec![hb(t0 - d(500), false)];
    obs.extend(context(t0));
    let n = feed_from(&mut run, 0, &obs);
    let before = run.attempts()[0];
    // Fuori dalla pagina: il giro intero, con un HEARTBEAT al secondo.
    let sweep = |from: Instant| {
        let mut v: Vec<BenchObs> = eight()
            .iter()
            .enumerate()
            .flat_map(|(i, (s, ch))| sweep_one(from + d(1000 * i as u64), *s, *ch, 600))
            .collect();
        v.extend(beats(from, from + d(13_000), false));
        v.push(later(from + d(13_000)));
        v.sort_by_key(BenchObs::at);
        v
    };
    run.pause(Pause::Away, AWAY_RUN);
    let next = feed_from(&mut run, n, &sweep(t0 + d(500)));
    run.resume(Pause::Away, AWAY_RUN);
    assert_eq!(run.current(), Some(BenchStep::Echo));
    assert_waiting(run.poll(), &[AWAY_RUN]);
    assert_eq!(run.cursor(), Some(next));
    assert_eq!(run.attempts()[0], before);
    // Davanti alla pagina il giro si rifà e il passo si supera.
    let next = feed_from(&mut run, next, &sweep(t0 + d(14_500)));
    assert_eq!(
        run.results().first(),
        Some(&(BenchStep::Echo, StepVerdict::Passed)),
        "{:?}",
        run.results()
    );
    assert_eq!(run.attempts()[0], before);
    // Un'uscita senza voci riapre lo stesso il passo in corso (n7-1 della ri-revisione 7);
    // un buco durante l'uscita è un dato perso, che non conta di nuovo: i conti sono già
    // fissati all'uscita.
    let (at, counts) = (run.current(), run.attempts());
    run.pause(Pause::Away, AWAY_RUN);
    run.resume(Pause::Away, AWAY_RUN);
    assert_eq!(run.current(), at);
    assert_waiting(run.poll(), &[AWAY_RUN]);
    assert_eq!(run.attempts(), counts);
    run.pause(Pause::Away, AWAY_RUN);
    run.feed(next + 2, &hb(t0 + d(40_000), false));
    run.resume(Pause::Away, AWAY_RUN);
    assert_waiting(run.poll(), &[DATA_LOST]);
    assert_eq!(run.attempts(), counts);
}

#[test]
fn timeline_gap_is_not_verified() {
    let t0 = base();
    let mut run = BenchRun::new(t0, setup(), id());
    let mut obs = vec![hb(t0 - d(500), false)];
    obs.extend(context(t0));
    let n = feed_from(&mut run, 10, &obs);
    // Mancano due voci.
    run.feed(n + 2, &hb(t0 + d(500), false));
    assert_waiting(run.poll(), &[DATA_LOST, "2 voci"]);
    // Le voci dopo il buco non cambiano niente finché il passo non si ripete.
    obs = eight()
        .iter()
        .enumerate()
        .flat_map(|(i, (s, ch))| sweep_one(t0 + d(1000 + 1000 * i as u64), *s, *ch, 600))
        .collect();
    obs.extend(beats(t0 + d(1500), t0 + d(9500), false));
    obs.sort_by_key(BenchObs::at);
    feed_from(&mut run, n + 3, &obs);
    assert_eq!(run.current(), Some(BenchStep::Echo));
    assert_waiting(run.poll(), &[DATA_LOST]);
    run.retry();
    assert_eq!(run.attempts()[0], (BenchStep::Echo, 1, 0));
    // Voci già viste si ignorano.
    run.feed(n, &hb(t0 + d(500), true));
    assert!(!matches!(run.poll(), StepVerdict::Waiting(w) if w.contains(DATA_LOST)));
}

/// Il passo 4 con le levette ferme dall'apertura: l'ultima `Raw` è di prima, e il giudice
/// nuovo la riceve, anche dopo un «Ripeti».
#[test]
fn new_judge_gets_the_last_state() {
    let t0 = base();
    let l = t0 + d(2000);
    let mut before = beats(t0 - d(800), t0 - d(800), false);
    before.extend(context(t0));
    before.push(raw(t0 - d(5000)));
    before.sort_by_key(BenchObs::at);
    let after = vec![
        hb(t0 + d(200), false),
        hb(t0 + d(1200), false),
        health(l, PadHealth::Silent, Some(l - d(160))),
        hb(l + d(200), false),
        hb(l + d(1200), false),
    ];
    for retry in [false, true] {
        // La prova aperta all'ultima voce di prima: tutto lo stato è già passato.
        let mut run = BenchRun::starting_at(t0, setup(), id(), BenchStep::PadOutOfRange);
        let n = feed_from(&mut run, 0, &before);
        let n = feed_from(&mut run, n, &after[..1]);
        if retry {
            run.retry();
        }
        feed_from(&mut run, n, &after[1..]);
        assert_eq!(
            run.current(),
            Some(BenchStep::StopStream),
            "Ripeti {retry}: {:?}",
            run.results()
        );
    }
    // Un giudice senza lo stato di prima non avrebbe la prova del segnale di vita.
    let mut j = StepJudge::new(BenchStep::PadOutOfRange, t0 + d(200), setup());
    for o in &after {
        j.feed(o);
    }
    assert_ne!(j.verdict(l + d(1200)), StepVerdict::Passed);
}

#[test]
fn param_change_reopens_the_judge() {
    let t0 = base();
    let mut run = BenchRun::starting_at(t0, setup(), id(), BenchStep::PadOff);
    let mut obs = vec![hb(t0 - d(500), false), hb(t0 + d(500), true)];
    obs.extend(context(t0));
    obs.sort_by_key(BenchObs::at);
    feed_from(&mut run, 0, &obs);
    assert_eq!(run.held(), None);
    // La stessa fotografia: niente cambia.
    run.set_setup(setup());
    assert!(!format!("{:?}", run.poll()).contains(PARAMS_CHANGED));
    for change in [
        BenchSetup {
            disarm_delay: Some(Duration::from_secs(10)),
            ..setup()
        },
        BenchSetup {
            arming_rudder: Some(1),
            ..setup()
        },
    ] {
        let mut run = run.clone();
        run.set_setup(change.clone());
        assert_eq!(run.setup(), &change);
        assert_waiting(run.poll(), &[PARAMS_CHANGED]);
        assert_eq!(run.judge().map(StepJudge::step), Some(BenchStep::PadOff));
    }
    let mut board = setup();
    if let Some(b) = board.board.as_mut() {
        b.roll.max = 1950;
    }
    run.set_setup(board);
    assert_waiting(run.poll(), &[PARAMS_CHANGED]);
    run.set_setup(BenchSetup {
        rest_noise: Some(0.05),
        ..run.setup().clone()
    });
    assert_waiting(run.poll(), &[CONFIG_CHANGED]);
}

#[test]
fn overrides_cleared_survives_a_new_judge() {
    let t0 = base();
    let mut run = BenchRun::new(t0, setup(), id());
    let mut obs = vec![hb(t0 - d(500), false)];
    obs.extend(context(t0));
    obs.push(text(t0 + d(300), OVERRIDES_CLEARED));
    obs.push(later(t0 + d(500)));
    feed_from(&mut run, 0, &obs);
    for _ in 0..2 {
        match run.poll() {
            StepVerdict::Failed(why) => assert!(why.contains(OVERRIDES_CLEARED), "{why}"),
            other => panic!("atteso Failed, avuto {other:?}"),
        }
        run.retry();
    }
}

/// Un comando di prova del passo 5 a `t`, con la scheda armata da `t − 1,4 s`.
fn armed_at(t: Instant) -> Vec<BenchObs> {
    vec![
        hb(t - d(1900), false),
        hb(t - d(900), true),
        hb(t - d(100), true),
        trigger(t, BenchStep::StopStream),
    ]
}

#[test]
fn attempts_are_counted() {
    let t0 = base();
    let mut run = BenchRun::starting_at(t0, setup(), id(), BenchStep::StopStream);
    let mut obs = context(t0);
    // Tre disarmi comandati senza un gesto del pilota (causa da difetto): due tentativi
    // scartati, il terzo è il fallimento.
    for k in 0..3u64 {
        let t = t0 + d(2000 + 4000 * k);
        obs.extend(armed_at(t));
        obs.push(ack(
            t + d(300),
            VehicleCommand::Disarm,
            CommandResult::Accepted,
        ));
        obs.push(hb(t + d(500), false));
    }
    obs.push(later(t0 + d(14000)));
    obs.sort_by_key(BenchObs::at);
    let n = feed_from(&mut run, 0, &obs);
    match run.poll() {
        StepVerdict::Failed(why) => assert!(why.contains("3 tentativi"), "{why}"),
        other => panic!("atteso Failed, avuto {other:?}"),
    }
    assert_eq!(run.attempts()[4], (BenchStep::StopStream, 2, 1));
    run.retry();
    assert_eq!(run.attempts()[4], (BenchStep::StopStream, 2, 1));
    // Un comando a scheda disarmata (causa del pilota), poi quello buono.
    let t = t0 + d(16000);
    let mut obs = vec![hb(t - d(500), false), trigger(t, BenchStep::StopStream)];
    let t = t0 + d(20000);
    obs.extend(armed_at(t));
    obs.extend([
        text(t + d(1020), "Radio Failsafe - Disarming"),
        hb_crit(t + d(1200), false),
        hb(t + d(2600), false),
        later(t + d(2800)),
    ]);
    obs.sort_by_key(BenchObs::at);
    feed_from(&mut run, n, &obs);
    assert_eq!(
        run.current(),
        Some(BenchStep::StallReader),
        "{:?}",
        run.results()
    );
    assert_eq!(run.attempts()[4], (BenchStep::StopStream, 3, 1));
}

#[test]
fn passed_stops_feeding() {
    let obs = full_obs();
    let mut run = BenchRun::new(base(), setup(), id());
    let mut n = 0;
    while run.current() == Some(BenchStep::Echo) {
        run.feed(n, &obs[n as usize]);
        n += 1;
    }
    // Un canale sbagliato dopo il superamento: il passo 1 resta superato.
    let at = obs[n as usize].at();
    for o in sweep_one(at, [1.0, 0.0, 0.0, 0.0], [1100, 1100, 1500, 1500], 600) {
        run.feed(n, &o);
        n += 1;
    }
    assert_eq!(run.results()[0], (BenchStep::Echo, StepVerdict::Passed));
}

#[test]
fn a_run_with_late_ticks_is_repeated() {
    let t0 = base();
    let t = t0 + d(1000);
    let good = |late: &[u32]| {
        let mut obs = armed_at(t);
        obs.extend(context(t0));
        obs.extend(late.iter().enumerate().map(|(i, m)| BenchObs::LateTick {
            at: t + d(100 + 100 * i as u64),
            missed: *m,
        }));
        obs.extend([
            text(t + d(1020), "Radio Failsafe - Disarming"),
            hb_crit(t + d(1200), false),
            hb(t + d(2600), false),
            later(t + d(2800)),
        ]);
        obs.sort_by_key(BenchObs::at);
        let mut run = BenchRun::starting_at(t0, setup(), id(), BenchStep::StopStream);
        feed_from(&mut run, 0, &obs);
        run
    };
    for late in [&[6][..], &[3, 3]] {
        let mut run = good(late);
        assert_eq!(run.current(), Some(BenchStep::StopStream));
        assert_waiting(run.poll(), &[PILOT_SLOWED, "6 giri saltati"]);
        run.retry();
        assert_eq!(run.attempts()[4], (BenchStep::StopStream, 1, 0));
    }
    for late in [&[5][..], &[2, 3], &[]] {
        let run = good(late);
        assert_eq!(run.current(), Some(BenchStep::StallReader), "{late:?}");
    }
}

/// Passo 4 con il rumore misurato 0,08: campioni ± 0,08 a levette ferme non lo rompono.
#[test]
fn measured_rest_noise_lets_step_4_pass() {
    let t0 = base();
    let l = t0 + d(2000);
    let s = BenchSetup {
        rest_noise: Some(0.08),
        ..setup()
    };
    assert!((raw_still(s.rest_noise) - 0.16).abs() < 1e-6);
    let mut obs = beats(t0 - d(800), t0 + d(3200), false);
    obs.extend(context(t0));
    obs.push(raw(t0 - d(5000)));
    for (i, v) in [0.08f32, -0.08, 0.08].iter().enumerate() {
        let mut a = [0.0; AXES];
        a[0] = *v;
        obs.push(raw_axes(t0 + d(1100 + 300 * i as u64), a));
    }
    obs.push(health(l, PadHealth::Silent, Some(l - d(160))));
    obs.sort_by_key(BenchObs::at);
    let run_with = |s: BenchSetup| {
        let mut run = BenchRun::starting_at(t0, s, id(), BenchStep::PadOutOfRange);
        feed_from(&mut run, 0, &obs);
        run.current()
    };
    assert_eq!(run_with(s), Some(BenchStep::StopStream));
    assert_eq!(run_with(setup()), Some(BenchStep::PadOutOfRange));
}

/// C-1: la prova vale per il joypad, la configurazione, la scheda e la revisione fissati
/// all'avvio. Un cambio di uno qualunque, anche dopo i nove passi, la fa ricominciare dal
/// passo 1 e la prova non dà più fatti da salvare; lo stesso joypad non cambia niente.
#[test]
fn a_changed_identity_restarts_from_step_1() {
    let obs = full_obs();
    let mut other_pad = id();
    other_pad.guid = "03000000de280000ff11000001000000".into();
    let mut other_config = id();
    other_config.fingerprint ^= 1;
    let mut other_board = id();
    other_board.board.system = 2;
    let mut other_uid = id();
    other_uid.board.uid = BoardUid::NotReported;
    let mut other_revision = id();
    other_revision.safety_revision += 1;
    for (now, words) in [
        (other_pad, "il joypad è un altro"),
        (other_config, "la configurazione del joypad è cambiata"),
        (other_board, "la scheda è un'altra"),
        (other_uid, "la scheda è un'altra"),
        (other_revision, "la revisione di sicurezza"),
    ] {
        let mut run = whole_run(&obs);
        assert_eq!(run.current(), None, "{:?}", run.results());
        assert!(run.pass(meta()).is_some());
        assert!(!run.check_identity(&id(), &setup()));
        assert_eq!(run.current(), None);
        assert!(run.check_identity(&now, &setup()));
        assert_eq!(run.current(), Some(BenchStep::Echo));
        assert_eq!(run.pass(meta()), None, "{words}");
        assert_eq!(run.identity(), &now);
        assert_waiting(run.poll(), &[RESTARTED, words, "durante la prova"]);
        assert_eq!(run.results().len(), 1);
    }
    // A metà prova: i passi superati si rifanno, i conti dei tentativi restano.
    let t0 = base();
    let mut run = BenchRun::starting_at(t0, setup(), id(), BenchStep::StopStream);
    let mut obs = context(t0);
    obs.extend(armed_at(t0 + d(2000)));
    obs.push(later(t0 + d(2500)));
    obs.sort_by_key(BenchObs::at);
    feed_from(&mut run, 0, &obs);
    run.retry();
    assert_eq!(run.attempts()[4], (BenchStep::StopStream, 1, 0));
    let mut changed = id();
    changed.fingerprint ^= 2;
    assert!(run.check_identity(&changed, &setup()));
    assert_eq!(run.current(), Some(BenchStep::Echo));
    assert_eq!(run.attempts()[4], (BenchStep::StopStream, 1, 0));
}

/// Il passo 4 dal suo inizio: le voci in ordine e l'indice della voce con cui il giudice,
/// voce per voce, dà il superamento.
fn pad_out_of_range() -> (Instant, Vec<BenchObs>, usize) {
    let t0 = base();
    // La perdita 50 ms prima dell'HEARTBEAT che chiude il passo.
    let l = t0 + d(2150);
    let mut obs = beats(t0 - d(800), t0 + d(3200), false);
    obs.extend(context(t0));
    obs.push(raw(t0 - d(5000)));
    obs.push(health(l, PadHealth::Silent, Some(l - d(160))));
    obs.push(later(t0 + d(3500)));
    obs.sort_by_key(BenchObs::at);
    let mut j = StepJudge::new(BenchStep::PadOutOfRange, t0, setup());
    let decisive = obs
        .iter()
        .position(|o| {
            j.feed(o);
            j.verdict(o.at()) == StepVerdict::Passed
        })
        .expect("il passo 4 passa con le voci in ordine");
    (t0, obs, decisive)
}

fn at_step_4(t0: Instant, order: &[BenchObs]) -> BenchRun {
    let mut run = BenchRun::starting_at(t0, setup(), id(), BenchStep::PadOutOfRange);
    feed_from(&mut run, 0, order);
    run
}

/// La levetta di rollio a metà.
fn moved() -> [f32; AXES] {
    let mut m = [0.0; AXES];
    m[0] = 0.5;
    m
}

/// I-1: le voci di un giro arrivano con gli istanti mescolati. Una lettura del joypad mossa
/// appena prima dell'istante in cui il passo 4 sarebbe superato, arrivata dopo la voce di
/// quell'istante, smentisce il superamento: il giudice riceve le voci in ordine e solo fino
/// a `PASS_LAG` prima dell'ultima.
#[test]
fn a_late_entry_of_the_same_tick_refutes_a_pass() {
    let (t0, obs, decisive) = pad_out_of_range();
    assert_eq!(at_step_4(t0, &obs).current(), Some(BenchStep::StopStream));
    // La levetta mossa 10 ms prima della perdita, registrata dopo la voce decisiva: in
    // ritardo di meno di `PASS_LAG`.
    let at = t0 + d(2150) - d(10);
    assert!(obs[decisive].at() > at && obs[decisive].at() - at <= PASS_LAG);
    let mut late = obs.clone();
    late.insert(decisive + 1, raw_axes(at, moved()));
    let mut sorted = late.clone();
    sorted.sort_by_key(BenchObs::at);
    for order in [&late, &sorted] {
        let mut run = at_step_4(t0, order);
        assert_eq!(run.current(), Some(BenchStep::PadOutOfRange));
        assert_ne!(run.poll(), StepVerdict::Passed);
        assert_eq!(run.held(), None);
    }
}

/// m-1: una voce con lo stesso istante della voce decisiva, ricevuta dopo di lei, smentisce
/// il superamento: il verdetto si dà solo dopo tutte le voci di quell'istante. Qui un
/// HEARTBEAT armato con l'istante dell'HEARTBEAT disarmato che chiude il passo.
#[test]
fn an_entry_of_the_same_instant_refutes_a_pass() {
    let (t0, obs, decisive) = pad_out_of_range();
    let mut late = obs.clone();
    late.insert(decisive + 1, hb(obs[decisive].at(), true));
    let mut run = at_step_4(t0, &late);
    assert_eq!(run.current(), Some(BenchStep::PadOutOfRange));
    assert_ne!(run.poll(), StepVerdict::Passed);
}

/// R-1: una voce arrivata più di `PASS_LAG` dopo una voce più recente, con l'istante prima
/// di quello già giudicato, ferma il passo come non verificato (anche se arrivano poi le
/// voci del superamento) e conta fra i tentativi scartati.
#[test]
fn an_entry_later_than_the_pass_lag_stops_the_step() {
    let (t0, obs, decisive) = pad_out_of_range();
    let x = obs[decisive].at();
    let mut run = BenchRun::starting_at(t0, setup(), id(), BenchStep::PadOutOfRange);
    let mut n = feed_from(&mut run, 0, &obs[..decisive]);
    // La cronologia va fino a 1 ms prima della voce decisiva: il giudice ha le voci fino a
    // `PASS_LAG` prima.
    run.feed(n, &later(x - d(1)));
    n += 1;
    assert_eq!(run.held(), None);
    // La levetta mossa 50 ms prima di quanto già giudicato.
    let at = x - d(1) - PASS_LAG - d(50);
    run.feed(n, &raw_axes(at, moved()));
    n += 1;
    assert_waiting(run.poll(), &[LATE_ENTRY, "ms dopo una voce più recente"]);
    feed_from(&mut run, n, &obs[decisive..]);
    assert_eq!(run.current(), Some(BenchStep::PadOutOfRange));
    assert_waiting(run.poll(), &[LATE_ENTRY]);
    assert_eq!(run.attempts()[3], (BenchStep::PadOutOfRange, 1, 0));
    run.retry();
    assert_eq!(run.held(), None);
    assert_eq!(run.attempts()[3], (BenchStep::PadOutOfRange, 1, 0));
}

/// R-1: una voce in ritardo con l'istante prima di un superamento già fissato lo rimette in
/// dubbio: si rifà da quel passo, fermo come non verificato, e una prova finita non si
/// salva più.
#[test]
fn an_entry_later_than_a_pass_reopens_the_passed_step() {
    let (t0, obs, _) = pad_out_of_range();
    let mut run = BenchRun::starting_at(t0, setup(), id(), BenchStep::PadOutOfRange);
    let n = feed_from(&mut run, 0, &obs);
    assert_eq!(run.current(), Some(BenchStep::StopStream));
    run.feed(n, &raw_axes(t0 + d(2150) - d(10), moved()));
    assert_eq!(run.current(), Some(BenchStep::PadOutOfRange));
    assert_waiting(run.poll(), &[LATE_ENTRY, "era già superato"]);
    assert_eq!(run.attempts()[3], (BenchStep::PadOutOfRange, 1, 0));
    // A prova finita: niente più fatti da salvare, si rifà dal passo della voce.
    let obs = full_obs();
    let mut run = whole_run(&obs);
    assert!(run.pass(meta()).is_some());
    run.feed(obs.len() as u64, &raw(base() + d(10)));
    assert_eq!(run.pass(meta()), None);
    assert_eq!(run.current(), Some(BenchStep::Echo));
    assert_waiting(run.poll(), &[LATE_ENTRY]);
}

/// R-1 con «Ripeti solo questo passo»: il giudice nuovo si apre all'ultima voce ricevuta, e le voci
/// che arrivano dopo con l'istante prima dell'apertura sono lo stato di prima, anche se
/// erano già state giudicate dal giudice di prima. La soglia del ritardo riparte da quello
/// che il giudice nuovo ha giudicato.
#[test]
fn a_retry_moves_the_late_threshold() {
    let (t0, obs, decisive) = pad_out_of_range();
    let mut run = BenchRun::starting_at(t0, setup(), id(), BenchStep::PadOutOfRange);
    let mut n = feed_from(&mut run, 0, &obs[..decisive]);
    let last = obs[decisive - 1].at();
    run.retry();
    // In ritardo di meno di `PASS_LAG`, e prima di quanto giudicato prima del «Ripeti».
    for at in [last - d(10), last - PASS_LAG - d(10)] {
        run.feed(n, &raw(at));
        n += 1;
        assert_eq!(run.held(), None);
    }
    // Il giudice nuovo giudica fino a 100 ms dopo la sua apertura; una voce di 50 ms dopo
    // l'apertura, arrivata adesso, è in ritardo.
    run.feed(n, &later(last + PASS_LAG + d(100)));
    n += 1;
    assert_eq!(run.held(), None);
    run.feed(n, &raw(last + d(50)));
    assert_waiting(run.poll(), &[LATE_ENTRY]);
}

/// M-b: «Ripeti solo questo passo» del pilota a tentativo cominciato (il comando di prova mandato,
/// il giudice ancora in attesa) vale come tentativo scartato; prima del comando no, e dopo un
/// tentativo che il giudice ha già scartato non si conta due volte. «Ricomincia dal passo
/// 1» tiene i conti (M-a).
#[test]
fn a_pilot_retry_after_the_trigger_is_counted() {
    let t0 = base();
    let t = t0 + d(2000);
    let mut obs = context(t0);
    obs.extend(armed_at(t));
    obs.push(later(t + d(400)));
    obs.sort_by_key(BenchObs::at);
    // Prima dell'armamento e del comando: niente.
    let mut run = BenchRun::starting_at(t0, setup(), id(), BenchStep::StopStream);
    let before: Vec<BenchObs> = obs
        .iter()
        .filter(|o| o.at() < t - d(1000))
        .cloned()
        .collect();
    feed_from(&mut run, 0, &before);
    run.retry();
    assert_eq!(run.attempts()[4], (BenchStep::StopStream, 0, 0));
    // Dopo il comando, in attesa del failsafe: scartato.
    let mut run = BenchRun::starting_at(t0, setup(), id(), BenchStep::StopStream);
    feed_from(&mut run, 0, &obs);
    assert_waiting(run.poll(), &["Radio Failsafe"]);
    run.retry();
    assert_eq!(run.attempts()[4], (BenchStep::StopStream, 1, 0));
    // Un comando a scheda disarmata: lo scarta il giudice, il «Ripeti» non conta di nuovo.
    let mut run = BenchRun::starting_at(t0, setup(), id(), BenchStep::StopStream);
    let mut obs = context(t0);
    obs.extend([hb(t - d(500), false), trigger(t, BenchStep::StopStream)]);
    obs.push(later(t + d(400)));
    obs.sort_by_key(BenchObs::at);
    feed_from(&mut run, 0, &obs);
    assert_eq!(run.attempts()[4], (BenchStep::StopStream, 1, 0));
    run.retry();
    assert_eq!(run.attempts()[4], (BenchStep::StopStream, 1, 0));
    // «Ricomincia dal passo 1»: i conti restano.
    run.restart(id(), setup(), None);
    assert_eq!(run.current(), Some(BenchStep::Echo));
    assert_eq!(run.attempts()[4], (BenchStep::StopStream, 1, 0));
}

// ---- La regola dei fermi (giro 9 del task 25) ----

/// Un fermo della prova: come comincia e come finisce.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Halt {
    /// L'uscita dalla pagina del joypad o la finestra ridotta a icona: per la prova sono lo
    /// stesso fermo (`Pause::Away`).
    Away,
    /// Lo scarico dei parametri.
    Download,
    /// L'attivazione per la prova persa.
    Inactive,
    /// La coda buttata, con la cronologia che ha voci al ritorno.
    GapKept,
    /// La coda buttata, con la cronologia vuota al ritorno.
    GapEmpty,
    /// «Ripeti solo questo passo».
    Retry,
}

const HALTS: [Halt; 6] = [
    Halt::Away,
    Halt::Download,
    Halt::Inactive,
    Halt::GapKept,
    Halt::GapEmpty,
    Halt::Retry,
];

/// Le parole dei fermi nelle prove.
const HALTED: &str = "fermo della prova";

impl Halt {
    /// Il fermo non contato della prova; `None` per la coda buttata e «Ripeti solo questo passo».
    fn pause(self) -> Option<Pause> {
        match self {
            Halt::Away => Some(Pause::Away),
            Halt::Download => Some(Pause::Download),
            Halt::Inactive => Some(Pause::Inactive),
            Halt::GapKept | Halt::GapEmpty | Halt::Retry => None,
        }
    }
}

/// `o` spostata più avanti di `by`, con il suo segnale di vita.
fn shifted(o: &BenchObs, by: Duration) -> BenchObs {
    let mut o = o.clone();
    match &mut o {
        BenchObs::Health { at, life_at, .. } => {
            *at += by;
            if let Some(l) = life_at {
                *l += by;
            }
        }
        BenchObs::Sent { at, .. }
        | BenchObs::StreamStopped { at }
        | BenchObs::Shaped { at, .. }
        | BenchObs::Echo { at, .. }
        | BenchObs::Vehicle { at, .. }
        | BenchObs::Ack { at, .. }
        | BenchObs::Text { at, .. }
        | BenchObs::Focus { at, .. }
        | BenchObs::Drive { at, .. }
        | BenchObs::Kill { at, .. }
        | BenchObs::Gesture { at, .. }
        | BenchObs::Raw { at, .. }
        | BenchObs::Trigger { at, .. }
        | BenchObs::CommandSent { at, .. }
        | BenchObs::LateTick { at, .. } => *at += by,
    }
    o
}

/// L'istante `x` secondi dopo `base()`.
fn sec(x: f64) -> Instant {
    if x >= 0.0 {
        base() + Duration::from_secs_f64(x)
    } else {
        base() - Duration::from_secs_f64(-x)
    }
}

/// Un passo con una scadenza, a metà: le voci ricevute prima del fermo, e quelle che
/// arrivano durante il fermo, fino a molto oltre la scadenza.
struct Scenario {
    name: &'static str,
    step: BenchStep,
    before: Vec<BenchObs>,
    during: Vec<BenchObs>,
    /// Il pilota ha già cominciato il tentativo: ogni fermo lo conta come scartato, una volta.
    begun: bool,
}

/// Le voci della prova intera (`full_obs`) fino a `cut` secondi.
fn until(cut: f64) -> Vec<BenchObs> {
    full_obs()
        .into_iter()
        .filter(|o| o.at() <= sec(cut))
        .collect()
}

/// Passo 1: le otto direzioni fatte, il superamento aspetta l'HEARTBEAT dopo; il silenzio
/// degli HEARTBEAT oltre 1,5 s lo fa fallire. Durante il fermo un HEARTBEAT al secondo per
/// un minuto, che il giudice non riceve.
fn echo_scenario() -> Scenario {
    Scenario {
        name: "passo 1 (HEARTBEAT)",
        step: BenchStep::Echo,
        before: until(9.3),
        during: (9..=69).map(|k| hb(sec(k as f64 + 0.5), false)).collect(),
        begun: false,
    }
}

/// Passo 5: «Ferma l'invio» mandato, il giudice aspetta il failsafe radio «entro …». Durante
/// il fermo la scheda fa il failsafe e disarma, poi un HEARTBEAT al secondo per un minuto.
fn failsafe_scenario() -> Scenario {
    let mut during = vec![
        text(sec(27.0), "Radio Failsafe - Disarming"),
        hb_crit(sec(27.5), false),
        hb_crit(sec(28.5), false),
    ];
    during.extend((29..=89).map(|k| hb(sec(k as f64 + 0.5), false)));
    Scenario {
        name: "passo 5 (failsafe entro …)",
        step: BenchStep::StopStream,
        before: until(26.6),
        during,
        begun: true,
    }
}

/// Passo 3, n10-1 della ri-revisione 10 del task 25: la scadenza dell'eco al centro (1 s
/// dalla perdita, a +18 s) cade negli ultimi `PASS_LAG` prima del fermo, dopo una voce
/// locale a +18,05 s. L'eco al centro della scheda, a +17,99 s, era ancora in viaggio:
/// arriva durante il fermo. Il fermo conta il tentativo cominciato come scartato, non un
/// fallimento che la voce in viaggio smentisce.
fn loss_echo_scenario() -> Scenario {
    let mut before: Vec<BenchObs> = until(18.05)
        .into_iter()
        .filter(|o| !matches!(o, BenchObs::Echo { at, .. } if *at > sec(17.0)))
        .collect();
    before.push(later(sec(18.05)));
    let mut during = vec![
        echo(sec(17.99), NEUTRAL_CH),
        hb(sec(18.5), false),
        health(sec(19.0), PadHealth::Alive, Some(sec(19.0))),
        shaped(sec(19.0), 0.0, 0.0, 0.0, 0.0),
    ];
    during.extend((19..=79).map(|k| hb(sec(k as f64 + 0.5), false)));
    Scenario {
        name: "passo 3 (eco al centro entro …, voce in viaggio)",
        step: BenchStep::PadOff,
        before,
        during,
        begun: true,
    }
}

/// Passo 5, n10-1 della ri-revisione 10 del task 25: failsafe radio e disarmo visti, il
/// superamento viene alla fine della finestra della risposta di un disarmo (+28,76 s), che
/// cade negli ultimi `PASS_LAG` prima del fermo, dopo una voce locale a +28,85 s. Il passo
/// non è superato (le voci fino a quell'istante non sono complete): il tentativo cominciato e
/// interrotto si conta come scartato, una volta.
fn near_pass_scenario() -> Scenario {
    let mut before = until(28.5);
    before.push(later(sec(28.85)));
    Scenario {
        name: "passo 5 (superamento negli ultimi PASS_LAG)",
        step: BenchStep::StopStream,
        before,
        during: (29..=89).map(|k| hb(sec(k as f64 + 0.5), false)).collect(),
        begun: true,
    }
}

/// I conti di ogni passo: tentativi scartati e fallimenti (`BenchRun::attempts`).
type Counts = Vec<(BenchStep, u32, u32)>;

/// La prova intera con il fermo `halt` a metà del passo dello scenario: fino al fermo le
/// voci della prova, durante il fermo quelle dello scenario, poi la ripresa e il resto della
/// prova rifatto dal passo dove è ripresa, più avanti nel tempo. Dà la prova, i conti al
/// fermo e i conti alla ripresa.
fn run_with_halt(halt: Halt, sc: &Scenario) -> (BenchRun, Counts, Counts) {
    let obs = full_obs();
    let mut run = BenchRun::new(base(), setup(), id());
    let mut n = feed_from(&mut run, 0, &sc.before);
    let case = format!("{} con {halt:?}", sc.name);
    assert_eq!(run.current(), Some(sc.step), "{case}");
    assert_waiting(run.poll(), &[]);
    let at_halt = run.attempts();
    match (halt, halt.pause()) {
        (_, Some(p)) => run.pause(p, HALTED),
        (Halt::Retry, None) => run.retry(),
        _ => {
            let first = n + 500;
            run.restart_after_gap(id(), setup(), HALTED.into(), first);
            n = first;
            if halt == Halt::GapEmpty {
                run.resume(Pause::Gap, HALTED);
                assert_waiting(run.poll(), &[HALTED]);
            }
        }
    }
    n = feed_from(&mut run, n, &sc.during);
    match (halt, halt.pause()) {
        (_, Some(p)) => run.resume(p, "ripresa"),
        (Halt::Retry, None) => {}
        _ => run.resume(Pause::Gap, "ripresa"),
    }
    let at_resume = run.attempts();
    // Il resto della prova dal passo dove è ripresa, con gli HEARTBEAT che continuano un
    // secondo dopo l'ultimo del fermo; lo stato di prima (guida, salute, levette) la prova
    // lo ha già.
    let end = sc
        .during
        .last()
        .or(sc.before.last())
        .map_or(base(), BenchObs::at);
    let (from, first_at) = match run.current() {
        Some(BenchStep::Echo) => (sec(-10.0), sec(-0.5)),
        Some(BenchStep::PadOff) => (sec(14.0), sec(14.5)),
        Some(BenchStep::StopStream) => (sec(24.0), sec(24.5)),
        other => panic!("{case}: ripresa al passo {other:?}"),
    };
    let by = (end + d(1000)).saturating_duration_since(first_at);
    let rest: Vec<BenchObs> = obs
        .iter()
        .filter(|o| o.at() >= from)
        .map(|o| shifted(o, by))
        .filter(|o| o.at() > end)
        .collect();
    feed_from(&mut run, n, &rest);
    (run, at_halt, at_resume)
}

/// La regola dei fermi (n8-2 della ri-revisione 8 del task 25, giro 9; n9-2 della
/// ri-revisione 9, giro 10; n10-1 della ri-revisione 10, giro 11): per ogni fermo, a metà di
/// un passo con la scadenza degli HEARTBEAT, di un passo con il failsafe «entro …», di un
/// passo con la scadenza dell'eco caduta negli ultimi `PASS_LAG` e di un passo con il
/// superamento negli ultimi `PASS_LAG`, un fermo lungo oltre ogni scadenza e la ripresa non
/// contano fallimenti, e il passo poi si supera facendo quello che chiede: la prova salvata
/// non ha fallimenti. Il fermo in sé non aggiunge tentativi: al passo 1 (fermo senza
/// tentativo cominciato) i conti restano quelli di prima. Con il tentativo già cominciato
/// ogni fermo, non solo «Ripeti solo questo passo» (M-b), conta quel tentativo vero come scartato,
/// una volta.
#[test]
fn a_halt_never_adds_attempts_or_failures() {
    let scenarios = [
        echo_scenario(),
        failsafe_scenario(),
        loss_echo_scenario(),
        near_pass_scenario(),
    ];
    for sc in scenarios {
        for halt in HALTS {
            let case = format!("{} con {halt:?}", sc.name);
            let (run, at_halt, at_resume) = run_with_halt(halt, &sc);
            let mut expected = at_halt.clone();
            if sc.begun {
                if let Some(c) = expected.iter_mut().find(|c| c.0 == sc.step) {
                    c.1 += 1;
                }
            }
            assert_eq!(at_resume, expected, "{case}: i conti alla ripresa");
            assert_eq!(run.current(), None, "{case}: {:?}", run.results());
            let facts = run
                .pass(meta())
                .unwrap_or_else(|| panic!("{case}: nessuna prova da salvare"));
            for a in &facts.attempts {
                assert_eq!(a.failures, 0, "{case}: fallimento finto in {a:?}");
            }
            let saved: Vec<u32> = facts.attempts.iter().map(|a| a.discarded).collect();
            let wanted: Vec<u32> = expected.iter().map(|(_, d, _)| *d).collect();
            assert_eq!(saved, wanted, "{case}: tentativi salvati");
        }
    }
}

/// n11-1 della ri-revisione 11 del task 25: un PC lento visto fra le voci che un fermo dà al
/// giudice fissa i conti all'istante del fermo, non a quello della voce. Lo scenario del
/// passo 3 con l'eco in viaggio, con un PC lento al posto dell'ultima voce prima del fermo
/// (+18,05 s, oltre la scadenza dell'eco a +18 s): il tentativo cominciato vale come
/// scartato, una volta, e niente fallimento; poi «Ripeti solo questo passo», perché il PC lento è
/// un fermo contato. Con i conti all'istante della voce sarebbe `(0, 1)`.
#[test]
fn a_slow_pc_inside_a_halt_counts_at_the_halt() {
    let sc = loss_echo_scenario();
    let mut before = sc.before.clone();
    assert_eq!(before.pop(), Some(later(sec(18.05))));
    before.push(BenchObs::LateTick {
        at: sec(18.05),
        missed: BENCH_LATE_TICKS_MAX + 1,
    });
    let step = |run: &BenchRun| {
        run.attempts()
            .iter()
            .find(|c| c.0 == BenchStep::PadOff)
            .map(|c| (c.1, c.2))
    };
    for (halt, p) in HALTS.into_iter().filter_map(|h| h.pause().map(|p| (h, p))) {
        let mut run = BenchRun::new(base(), setup(), id());
        let n = feed_from(&mut run, 0, &before);
        assert_eq!(run.current(), Some(BenchStep::PadOff), "{halt:?}");
        assert_waiting(run.poll(), &[]);
        assert_eq!(step(&run), Some((0, 0)), "{halt:?}: prima del fermo");
        run.pause(p, HALTED);
        assert_eq!(step(&run), Some((1, 0)), "{halt:?}: al fermo");
        feed_from(&mut run, n, &sc.during);
        run.resume(p, "ripresa");
        assert_eq!(step(&run), Some((1, 0)), "{halt:?}: alla ripresa");
        run.retry();
        assert_eq!(
            step(&run),
            Some((1, 0)),
            "{halt:?}: dopo «Ripeti solo questo passo»"
        );
    }
}

/// n9-2 della ri-revisione 9 del task 25: a ogni fermo le voci già ricevute vanno al giudice
/// prima di fissare i conti. L'armamento nel passo 5 (che comincia il tentativo) è arrivato
/// negli ultimi `PASS_LAG` e il giudice non l'ha ancora ricevuto: ogni fermo lo conta come
/// tentativo scartato. Senza un tentativo cominciato nessun fermo conta niente.
#[test]
fn a_halt_gives_the_received_entries_before_the_counts() {
    let t0 = base();
    let t = t0 + d(2000);
    let mut begun = context(t0);
    begun.extend([
        hb(t - d(1900), false),
        hb(t - d(900), true),
        later(t - d(850)),
    ]);
    begun.sort_by_key(BenchObs::at);
    let mut idle = context(t0);
    idle.extend([hb(t - d(1900), false), later(t - d(1850))]);
    idle.sort_by_key(BenchObs::at);
    /// Un fermo: il suo nome e come comincia, con il numero della prossima voce.
    type Start = (&'static str, fn(&mut BenchRun, u64));
    let halts: [Start; 6] = [
        ("Away", |r, _| r.pause(Pause::Away, HALTED)),
        ("Download", |r, _| r.pause(Pause::Download, HALTED)),
        ("Inactive", |r, _| r.pause(Pause::Inactive, HALTED)),
        ("Ripeti il passo", |r, _| r.retry()),
        ("Ricomincia", |r, _| r.restart(id(), setup(), None)),
        ("coda buttata", |r, n| {
            r.restart_after_gap(id(), setup(), HALTED.into(), n + 500);
        }),
    ];
    for (obs, wanted) in [(&begun, 1), (&idle, 0)] {
        for (name, halt) in halts {
            let mut run = BenchRun::starting_at(t0, setup(), id(), BenchStep::StopStream);
            let n = feed_from(&mut run, 0, obs);
            assert_waiting(run.poll(), &[]);
            halt(&mut run, n);
            assert_eq!(
                run.attempts()[4],
                (BenchStep::StopStream, wanted, 0),
                "{name}, tentativo cominciato: {}",
                wanted == 1
            );
        }
    }
}

/// I passi superati si salvano e si riprendono (09/12/2026): con le misure e i tentativi, e
/// la prova riparte dal primo passo non superato.
#[test]
fn saved_steps_are_resumed_with_their_measures_and_attempts() {
    let t0 = Instant::now();
    let half = BenchRun::starting_at(t0, setup(), id(), BenchStep::PadOutOfRange);
    let progress = half.progress();
    let titles: Vec<&str> = progress.passed.iter().map(|p| p.step.as_str()).collect();
    let before: Vec<&str> = STEPS[..3].iter().map(|s| s.title()).collect();
    assert_eq!(titles, before);
    assert_eq!(progress.attempts.len(), STEPS.len());
    let mut run = BenchRun::new(t0, setup(), id());
    assert_eq!(run.restore(&progress), 3);
    assert_eq!(run.current(), Some(BenchStep::PadOutOfRange));
    // Tutti i passi, con una misura e dei tentativi sul primo: la prova è finita e si salva
    // con loro.
    let mut all = BenchRun::finished(t0, setup(), id()).progress();
    all.passed[0].measures = vec![Measure {
        what: "eco".into(),
        ms: 120,
    }];
    all.attempts[0].discarded = 2;
    all.attempts[0].failures = 1;
    // Un passo che non c'è si ignora.
    all.passed.push(StepPass {
        step: "Passo che non c'è".into(),
        measures: Vec::new(),
    });
    let mut run = BenchRun::new(t0, setup(), id());
    assert_eq!(run.restore(&all), STEPS.len());
    assert_eq!(run.current(), None);
    let facts = run.pass(meta()).expect("prova finita");
    let first = format!("Passo 1 · {}: eco", STEPS[0].title());
    assert_eq!(
        facts.measures,
        [Measure {
            what: first,
            ms: 120
        }]
    );
    assert_eq!(
        (facts.attempts[0].discarded, facts.attempts[0].failures),
        (2, 1)
    );
    assert_eq!(run.progress().passed.len(), STEPS.len());
}
