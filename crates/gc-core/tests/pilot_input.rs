//! Il lettore del joypad con il joypad finto: fotografie a 200 Hz, segnale di
//! vita, fronti dei pulsanti, scollegamento, stallo e vibrazione.
//!
//! Nessun dispositivo vero: tutto passa dal joypad finto, e questo binario non
//! avvia SDL. Nessuna attesa fissa fa da prova: si aspetta un evento entro
//! `LONG_WAIT`. Nessun test dipende dal ritmo che il sistema concede al
//! lettore: la griglia di 5 ms e le ore esatte si provano nel tempo virtuale
//! (test unitari di `input.rs`) o con la sorgente con il cancello; qui si
//! verificano solo regole che il carico non può smentire, giudicate sulle ore
//! del lettore.

use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

use crossbeam_channel::{Receiver, Sender};
use gc_core::pilot::config::{BenchPass, PadConfig, PassFacts};
use gc_core::pilot::fake::{fake_pad, FakePadHandle, FAKE_GUID, FAKE_MAPPING, FAKE_NAME};
use gc_core::pilot::input::{spawn_reader, PadSlot, ReaderHandle};
use gc_core::pilot::{
    pad_health, ButtonEdge, PadAxis, PadBattery, PadBus, PadButton, PadFactory, PadHealth, PadInfo,
    PadInput, PadPoll, PadReading, PadSnapshot, PadStyle, BENCH_MUTE_MAX, DISCONNECT_HOLD,
    LIFE_SILENCE, READ_PERIOD, SNAPSHOT_MAX_AGE,
};

mod common;
use common::LONG_WAIT;

/// Il lettore con il joypad finto, già scelto se `select`.
fn reader(select: bool) -> (Arc<PadSlot>, ReaderHandle, FakePadHandle) {
    let (factory, pad) = fake_pad();
    let slot = PadSlot::new();
    if select {
        slot.select(Some(FAKE_GUID.into()));
    }
    let handle = spawn_reader(factory, Arc::clone(&slot));
    (slot, handle, pad)
}

/// La prima fotografia per cui `cond` è vera, entro `LONG_WAIT`.
fn wait_snapshot(slot: &PadSlot, cond: impl Fn(&PadSnapshot) -> bool) -> PadSnapshot {
    let deadline = Instant::now() + LONG_WAIT;
    loop {
        if let Some(s) = slot.latest().filter(|s| cond(s)) {
            return s;
        }
        assert!(Instant::now() < deadline, "la fotografia attesa non arriva");
        thread::sleep(Duration::from_millis(1));
    }
}

/// La prima fotografia la cui salute, giudicata alla sua ora, è `want`, entro
/// `LONG_WAIT`: rende la sua ora e la fotografia. Si giudica sui dati del lettore e non
/// sull'ora in cui il test la guarda, che il carico può ritardare.
fn wait_health(slot: &PadSlot, want: PadHealth) -> (Instant, PadSnapshot) {
    let deadline = Instant::now() + LONG_WAIT;
    loop {
        if let Some(s) = slot.latest() {
            if pad_health(Some(&s), s.taken_at) == want {
                return (s.taken_at, s);
            }
        }
        assert!(Instant::now() < deadline, "la salute {want:?} non arriva");
        thread::sleep(Duration::from_millis(1));
    }
}

/// La prima fotografia del joypad scelto, collegato, con un segnale di vita arrivato dopo
/// la chiamata, entro `LONG_WAIT`: il lettore gira e il joypad parla. Non chiede `Alive`,
/// che vuole due letture a meno di `LIFE_SILENCE` l'una dall'altra e quindi dipende da
/// quanto spesso il sistema fa girare il lettore.
fn wait_live(slot: &PadSlot) -> (Instant, PadSnapshot) {
    let from = Instant::now();
    let s = wait_snapshot(slot, |s| {
        s.pad.is_some() && s.disconnected_at.is_none() && s.life_at.is_some_and(|l| l >= from)
    });
    (s.taken_at, s)
}

fn pressed(s: &PadSnapshot, b: PadButton) -> bool {
    s.buttons & b.bit() != 0
}

/// I fronti arrivati finora.
fn edges(slot: &PadSlot) -> Vec<ButtonEdge> {
    slot.drain_edges()
}

/// Letture e ora della fotografia, prese insieme: la fotografia non cambia fra
/// le due letture di `latest`, quindi `reads` le corrisponde. Entro `LONG_WAIT`:
/// un lettore fermo fa fallire, non appendere.
fn consistent_reads(slot: &PadSlot) -> (u64, Instant) {
    let deadline = Instant::now() + LONG_WAIT;
    loop {
        let a = slot.latest().map(|s| s.taken_at);
        let n = slot.reads();
        let b = slot.latest().map(|s| s.taken_at);
        if let (Some(a), Some(b)) = (a, b) {
            if a == b {
                return (n, a);
            }
        }
        assert!(Instant::now() < deadline, "nessuna lettura coerente");
        thread::sleep(Duration::from_millis(1));
    }
}

/// Una fotografia con almeno `n` letture pubblicate fino a lei compresa, entro
/// `LONG_WAIT`.
fn snapshot_after(slot: &PadSlot, n: u64) -> PadSnapshot {
    let deadline = Instant::now() + LONG_WAIT;
    loop {
        let a = slot.latest();
        let k = slot.reads();
        let b = slot.latest();
        if let (Some(a), Some(b)) = (a, b) {
            if a.taken_at == b.taken_at && k >= n {
                return a;
            }
        }
        assert!(Instant::now() < deadline, "la lettura {n} non arriva");
        thread::sleep(Duration::from_millis(1));
    }
}

#[test]
fn reader_is_never_faster_than_asked_and_keeps_reading() {
    // La griglia esatta di 5 ms si prova nel tempo virtuale (test unitari di `input.rs`);
    // qui, con un thread vero, solo quello che il carico non può smentire.
    let (slot, _h, _pad) = reader(true);
    wait_live(&slot);
    // Una serie di almeno 2 s, sulle ore del lettore.
    let (n0, t0) = consistent_reads(&slot);
    let deadline = Instant::now() + LONG_WAIT;
    let (n1, t1) = loop {
        let (n, t) = consistent_reads(&slot);
        if t.duration_since(t0) >= Duration::from_secs(2) {
            break (n, t);
        }
        assert!(Instant::now() < deadline, "il lettore non avanza");
        thread::sleep(Duration::from_millis(20));
    };
    let span = t1 - t0;
    // `n` letture, da quella delle `t0` a quella delle `t1`, coprono almeno (n − 2)
    // periodi: ogni lettura sta su un punto diverso della griglia.
    let n = u32::try_from(n1 - n0 + 1).expect("letture");
    assert!(
        span >= READ_PERIOD * (n - 2),
        "{n} letture in {span:?}: più veloce del chiesto"
    );
    // Le letture arrivano: almeno una al secondo. Con il sistema carico se ne sono
    // misurate anche solo 2,3 al secondo su 2 s: il limite resta largo apposta.
    let rate = f64::from(n - 1) / span.as_secs_f64();
    assert!(rate >= 1.0, "{rate:.1} letture al secondo");
}

#[test]
fn silent_pad_keeps_publishing_but_freezes_life() {
    let (slot, _h, pad) = reader(true);
    let (_, alive) = wait_live(&slot);
    let alive = alive.life_at.expect("il joypad è vivo");
    pad.set_silent(true);
    let set = slot.reads();
    let (seen, _) = wait_health(&slot, PadHealth::Silent);
    // La seconda lettura dopo `set_silent` ha fatto la poll dopo: la vita è ferma.
    let life = snapshot_after(&slot, set + 2)
        .life_at
        .expect("il joypad era vivo");
    // La vita si ferma al silenzio, non prima: c'era almeno fino ad `alive`.
    assert!(life >= alive, "vita tornata indietro");
    assert!(
        seen > alive + LIFE_SILENCE,
        "muto dopo {:?}",
        seen.saturating_duration_since(alive)
    );
    // Il lettore continua a pubblicare anche se il joypad tace.
    let later = wait_snapshot(&slot, |x| x.taken_at >= life + Duration::from_millis(200));
    assert_eq!(later.life_at, Some(life), "la vita resta ferma");
    assert_eq!(pad_health(Some(&later), later.taken_at), PadHealth::Silent);
}

#[test]
fn stall_makes_snapshots_stale() {
    let (slot, _h, pad) = reader(true);
    let stall = Duration::from_millis(300);
    wait_live(&slot);
    edges(&slot);
    let before = Instant::now();
    slot.stall(stall);
    let after = Instant::now();
    // Chiesti durante lo stallo: non arrivano al joypad prima della fine.
    slot.rumble(0.5, 0.5, Duration::from_millis(50));
    pad.set_button(PadButton::South, true);
    loop {
        // Prima il conto, poi l'ora: una vibrazione contata è partita prima di `now`.
        let rumbles = pad.rumbles();
        let now = Instant::now();
        if rumbles > 0 {
            assert!(now >= before + stall, "vibrazione durante lo stallo");
        }
        let s = slot.latest().expect("fotografia");
        if s.taken_at >= before + stall {
            break;
        }
        // Nessuna fotografia è presa durante lo stallo: l'ultima è di prima, e da
        // `SNAPSHOT_MAX_AGE` dopo è vecchia.
        assert!(
            s.taken_at < after,
            "fotografia {:?} dopo l'inizio dello stallo",
            s.taken_at.saturating_duration_since(before)
        );
        if now >= after + SNAPSHOT_MAX_AGE {
            assert_eq!(pad_health(Some(&s), now), PadHealth::Stale);
        }
        assert!(now < before + LONG_WAIT, "il lettore non riparte");
        thread::sleep(Duration::from_millis(1));
    }
    // Il fronte del pulsante premuto durante lo stallo ha l'ora della lettura dopo.
    let e = wait_edges(&slot, 1);
    assert_eq!((e[0].button, e[0].pressed), (PadButton::South, true));
    assert!(e[0].at >= before + stall, "fronte dentro lo stallo");
    // Dopo lo stallo la vita riprende e la vibrazione chiesta arriva.
    assert!(wait_until(|| pad.rumbles() > 0));
    let s = wait_snapshot(&slot, |s| s.life_at.is_some_and(|l| l >= before + stall));
    assert!(s.taken_at >= before + stall);
}

/// Vero se `cond` diventa vera entro `LONG_WAIT`.
fn wait_until(cond: impl Fn() -> bool) -> bool {
    let deadline = Instant::now() + LONG_WAIT;
    while !cond() {
        if Instant::now() >= deadline {
            return false;
        }
        thread::sleep(Duration::from_millis(1));
    }
    true
}

/// Almeno `n` fronti, entro `LONG_WAIT`.
fn wait_edges(slot: &PadSlot, n: usize) -> Vec<ButtonEdge> {
    let deadline = Instant::now() + LONG_WAIT;
    let mut got = Vec::new();
    while got.len() < n {
        got.extend(slot.drain_edges());
        assert!(Instant::now() < deadline, "fronti: {got:?}");
        thread::sleep(Duration::from_millis(1));
    }
    got
}

#[test]
fn stall_is_capped_at_bench_mute_max() {
    let (slot, _h, _pad) = reader(true);
    wait_live(&slot);
    let before = Instant::now();
    slot.stall(Duration::from_secs(3600));
    let after = Instant::now();
    let deadline = after + BENCH_MUTE_MAX + LONG_WAIT;
    loop {
        let s = slot.latest().expect("fotografia");
        // Le fotografie di prima dello stallo sono prese prima che `stall` torni.
        if s.taken_at >= after {
            assert!(s.taken_at >= before + BENCH_MUTE_MAX, "stallo più corto");
            break;
        }
        assert!(Instant::now() < deadline, "lo stallo non finisce");
        thread::sleep(Duration::from_millis(5));
    }
}

#[test]
fn edges_carry_the_reader_time() {
    // Che il fronte porti l'ora della lettura in cui il cambio si vede, e quindi arrivi
    // entro un periodo, lo provano i test unitari nel tempo virtuale; qui si verifica che
    // l'ora sia quella della lettura, non quella del consumo.
    let (slot, _h, pad) = reader(true);
    wait_live(&slot);
    edges(&slot);
    let before = Instant::now();
    pad.set_button(PadButton::East, true);
    let s = wait_snapshot(&slot, |s| pressed(s, PadButton::East));
    // Si consuma il fronte ben dopo la lettura.
    let consumed = s.taken_at + Duration::from_millis(30);
    while Instant::now() < consumed {
        thread::sleep(Duration::from_millis(1));
    }
    let e = edges(&slot);
    assert_eq!(e.len(), 1, "{e:?}");
    let e = e[0];
    assert_eq!((e.button, e.pressed), (PadButton::East, true));
    assert!(e.at > before, "fronte prima della pressione");
    assert!(e.at <= s.taken_at, "fronte dopo la lettura che lo mostra");
    assert!(e.at + Duration::from_millis(30) <= Instant::now());
}

#[test]
fn edges_of_a_series_follow_the_reader_clock() {
    let (slot, _h, pad) = reader(true);
    wait_live(&slot);
    let mut shown = Vec::new();
    for i in 0..10 {
        let down = i % 2 == 0;
        pad.set_button(PadButton::North, down);
        shown.push(wait_snapshot(&slot, |s| pressed(s, PadButton::North) == down).taken_at);
    }
    let e = edges(&slot);
    assert_eq!(e.len(), 10, "{e:?}");
    for (i, (e, shown)) in e.iter().zip(&shown).enumerate() {
        assert_eq!(e.pressed, i % 2 == 0);
        assert!(
            e.at <= *shown,
            "fronte {i} dopo la fotografia che lo mostra"
        );
    }
    for w in e.windows(2) {
        assert!(w[0].at < w[1].at, "ore non crescenti: {w:?}");
    }
}

#[test]
fn trigger_buttons_have_hysteresis() {
    let (slot, _h, pad) = reader(true);
    wait_live(&slot);
    edges(&slot);
    let lt = PadAxis::LeftTrigger;
    let at = |v: f32| move |s: &PadSnapshot| s.axes[lt.index()] == v;
    pad.set_axis(lt, 0.65);
    assert!(pressed(
        &wait_snapshot(&slot, at(0.65)),
        PadButton::LeftTrigger
    ));
    pad.set_axis(lt, 0.5);
    assert!(pressed(
        &wait_snapshot(&slot, at(0.5)),
        PadButton::LeftTrigger
    ));
    pad.set_axis(lt, 0.35);
    assert!(!pressed(
        &wait_snapshot(&slot, at(0.35)),
        PadButton::LeftTrigger
    ));
    // Dalla parte bassa, 0,5 non preme.
    pad.set_axis(lt, 0.5);
    assert!(!pressed(
        &wait_snapshot(&slot, at(0.5)),
        PadButton::LeftTrigger
    ));
    let e: Vec<_> = edges(&slot).iter().map(|e| (e.button, e.pressed)).collect();
    assert_eq!(
        e,
        vec![
            (PadButton::LeftTrigger, true),
            (PadButton::LeftTrigger, false)
        ]
    );
}

/// Lo scollegamento delle fotografie da `from` in poi: ogni fotografia presa prima di
/// `disconnected_at + DISCONNECT_HOLD` lo mostra; poi il joypad torna, con la vita
/// ripresa dopo lo scollegamento, entro `LONG_WAIT`. Rende la prima fotografia senza
/// scollegamento. Se sia anche `Alive` dipende da quanto spesso il sistema fa girare il
/// lettore: non si verifica qui.
fn assert_held_then_back(slot: &PadSlot) -> PadSnapshot {
    let (_, s) = wait_health(slot, PadHealth::Disconnected);
    let at = s.disconnected_at.expect("ora dello scollegamento");
    assert_eq!(s.pad.as_ref().map(|p| p.name.as_str()), Some(FAKE_NAME));
    let deadline = Instant::now() + LONG_WAIT;
    loop {
        let s = slot.latest().expect("fotografia");
        if s.taken_at < at + DISCONNECT_HOLD {
            assert_eq!(
                s.disconnected_at,
                Some(at),
                "scollegamento finito dopo {:?}",
                s.taken_at.saturating_duration_since(at)
            );
        } else if s.disconnected_at.is_none() {
            assert_eq!(s.pad.as_ref().map(|p| p.name.as_str()), Some(FAKE_NAME));
            // La vita della lettura che chiude lo scollegamento si data con la poll prima,
            // che può essere proprio quella dello scollegamento se il sistema ha fermato
            // il lettore: `>=`. Prima dello scollegamento `life_at` sta sempre prima di
            // `at`.
            assert!(
                s.life_at.is_some_and(|l| l >= at),
                "la vita non riprende al ritorno"
            );
            return s;
        }
        assert!(Instant::now() < deadline, "il joypad non torna");
        thread::sleep(Duration::from_millis(1));
    }
}

#[test]
fn disconnect_ends_when_the_pad_returns_after_a_power_cycle() {
    let (slot, _h, pad) = reader(true);
    wait_live(&slot);
    pad.set_connected(false);
    let (_, s) = wait_health(&slot, PadHealth::Disconnected);
    let at = s.disconnected_at.expect("ora dello scollegamento");
    // L'evento arriva una volta sola; lo stato resta finché il joypad non torna.
    let later = wait_snapshot(&slot, |x| x.taken_at >= at + 2 * DISCONNECT_HOLD);
    assert_eq!(later.disconnected_at, Some(at));
    assert_eq!(
        pad_health(Some(&later), later.taken_at),
        PadHealth::Disconnected
    );
    assert!(slot.pads().is_empty());
    pad.set_connected(true);
    let (_, back) = wait_live(&slot);
    assert_eq!(back.disconnected_at, None);
}

#[test]
fn disconnect_in_adjacent_polls_is_held() {
    let (slot, _h, pad) = reader(true);
    wait_live(&slot);
    pad.set_connected(false);
    wait_health(&slot, PadHealth::Disconnected);
    pad.set_connected(true);
    assert_held_then_back(&slot);
}

#[test]
fn removal_and_return_in_the_same_poll_is_held() {
    let (slot, _h, pad) = reader(true);
    wait_live(&slot);
    pad.replug();
    assert_held_then_back(&slot);
}

#[test]
fn a_twin_left_behind_takes_over_only_after_the_hold() {
    let (slot, _h, pad) = reader(true);
    pad.set_twin(true);
    wait_snapshot(&slot, |s| s.twins);
    pad.unplug_leaving_twin();
    let back = assert_held_then_back(&slot);
    assert!(!back.twins);
    assert_eq!(slot.pads().len(), 1);
}

#[test]
fn reselection_ends_a_disconnect_even_within_one_period() {
    let (slot, _h, pad) = reader(true);
    wait_live(&slot);
    pad.set_connected(false);
    let (_, s) = wait_health(&slot, PadHealth::Disconnected);
    let at = s.disconnected_at.expect("ora dello scollegamento");
    wait_snapshot(&slot, |x| x.taken_at >= at + DISCONNECT_HOLD);
    // `None` e poi di nuovo il GUID durante uno stallo: il lettore vede solo il valore
    // finale, ma la nuova scelta vale lo stesso.
    slot.stall(Duration::from_millis(50));
    slot.select(None);
    slot.select(Some(FAKE_GUID.into()));
    // La seconda lettura dopo le due scelte ha di sicuro fatto il suo giro dopo.
    let s = snapshot_after(&slot, slot.reads() + 2);
    assert_eq!(s.disconnected_at, None);
    assert_eq!(pad_health(Some(&s), s.taken_at), PadHealth::Absent);
    pad.set_connected(true);
    wait_live(&slot);
}

#[test]
fn life_on_change_only_pad_goes_silent_at_rest() {
    let (slot, _h, pad) = reader(true);
    wait_live(&slot);
    pad.set_life_on_change_only(true);
    let (_, quiet) = wait_health(&slot, PadHealth::Silent);
    let life = quiet.life_at.expect("era vivo");
    pad.set_axis(PadAxis::RightX, 0.3);
    // Si giudica sui dati del lettore: il cambio fa avanzare la vita, mai oltre la lettura.
    let s = wait_snapshot(&slot, |s| s.life_at.is_some_and(|l| l > life));
    assert!(s.life_at.is_some_and(|l| l < s.taken_at));
    assert_eq!(s.axes[PadAxis::RightX.index()], 0.3);
    // Di nuovo fermo: la vita non avanza più, e il joypad torna muto.
    let moved = s.life_at.expect("vita");
    let later = wait_snapshot(&slot, |x| x.taken_at >= moved + Duration::from_millis(200));
    assert_eq!(later.life_at, Some(moved));
    assert_eq!(pad_health(Some(&later), later.taken_at), PadHealth::Silent);
}

#[test]
fn life_counts_above_one_per_reading_are_summed() {
    let (slot, _h, pad) = reader(true);
    wait_live(&slot);
    pad.set_life_per_read(3);
    // Dalla seconda lettura dopo il cambio, ogni lettura porta 3 segnali; un secondo
    // dopo, la finestra contiene solo quelle.
    let set = slot.reads();
    let first = snapshot_after(&slot, set + 2).taken_at;
    let s = wait_snapshot(&slot, |s| s.taken_at >= first + Duration::from_millis(1100));
    assert!(s.life_hz >= 3.0, "{}", s.life_hz);
    assert_eq!(s.life_hz % 3.0, 0.0, "{}", s.life_hz);
}

#[test]
fn notices_are_not_errors_and_clear_when_the_source_stops_giving_them() {
    let (slot, _h, pad) = reader(true);
    wait_live(&slot);
    assert_eq!(slot.notice(), None);
    pad.set_notice(Some("mappe illeggibili".into()));
    assert!(wait_until(
        || slot.notice().as_deref() == Some("mappe illeggibili")
    ));
    assert_eq!(slot.error(), None, "un avviso non è un errore");
    pad.set_notice(None);
    assert!(wait_until(|| slot.notice().is_none()));
}

#[test]
fn twins_are_reported() {
    let (slot, _h, pad) = reader(true);
    wait_live(&slot);
    assert!(!slot.latest().expect("fotografia").twins);
    pad.set_twin(true);
    wait_snapshot(&slot, |s| s.twins);
    assert_eq!(slot.pads().len(), 2);
    pad.set_twin(false);
    wait_snapshot(&slot, |s| !s.twins);
}

#[test]
fn factory_error_is_published() {
    let slot = PadSlot::new();
    let h = spawn_reader(
        Box::new(|| Err("SDL non avviato".to_string())),
        Arc::clone(&slot),
    );
    assert!(wait_until(|| slot.error().is_some()));
    assert_eq!(slot.error().as_deref(), Some("SDL non avviato"));
    assert_eq!(slot.latest(), None);
    drop(h);
    assert_eq!(
        Arc::strong_count(&slot),
        1,
        "il thread tiene ancora la fessura"
    );
}

#[test]
fn rumble_reaches_the_pad() {
    let (slot, _h, pad) = reader(true);
    wait_live(&slot);
    assert_eq!(pad.rumbles(), 0);
    slot.rumble(0.8, 0.2, Duration::from_millis(200));
    assert!(wait_until(|| pad.rumbles() == 1));
}

#[test]
fn fake_pad_starts_connected_alive_and_charged() {
    let (slot, _h, _pad) = reader(true);
    let (_, s) = wait_live(&slot);
    let info = s.pad.expect("joypad");
    assert_eq!(
        (info.guid.as_str(), info.name.as_str()),
        (FAKE_GUID, FAKE_NAME)
    );
    assert_eq!(
        s.battery,
        PadBattery::Percent {
            pct: 80,
            charging: false
        }
    );
    assert_eq!(slot.selected().as_deref(), Some(FAKE_GUID));
    assert!(slot.error().is_none());
    // Un segnale di vita per lettura. Le letture dell'ultimo secondo stanno in meno di un
    // secondo su punti diversi della griglia: al più 201, carico o no. Il conto esatto
    // della finestra lo provano i test unitari nel tempo virtuale.
    let from = s.taken_at + Duration::from_millis(1100);
    let s = wait_snapshot(&slot, |s| s.taken_at >= from);
    assert!(s.life_hz > 0.0 && s.life_hz <= 201.0, "{}", s.life_hz);
}

#[test]
fn nothing_selected_means_absent() {
    let (slot, _h, _pad) = reader(false);
    let s = wait_snapshot(&slot, |_| true);
    assert_eq!(s.pad, None);
    assert_eq!(pad_health(Some(&s), s.taken_at), PadHealth::Absent);
    assert_eq!(
        slot.pads().len(),
        1,
        "il joypad finto è elencato anche se non scelto"
    );
}

/// Contratto con il motore dei gesti: nessun fronte «giù» inventato per un
/// pulsante già premuto; il primo fronte è la pressione dopo il rilascio.
fn assert_masked_until_released(slot: &PadSlot, pad: &FakePadHandle, b: PadButton) {
    assert_eq!(edges(slot), vec![], "fronti per un pulsante già premuto");
    pad.set_button(b, false);
    wait_snapshot(slot, |s| !pressed(s, b) && s.pad.is_some());
    assert_eq!(
        edges(slot),
        vec![],
        "rilascio di un pulsante mai visto premere"
    );
    pad.set_button(b, true);
    wait_snapshot(slot, |s| pressed(s, b));
    let e: Vec<_> = edges(slot).iter().map(|e| (e.button, e.pressed)).collect();
    assert_eq!(e, vec![(b, true)]);
}

#[test]
fn no_down_edge_for_a_button_held_at_selection() {
    let (slot, _h, pad) = reader(false);
    pad.set_button(PadButton::West, true);
    wait_snapshot(&slot, |_| true);
    slot.select(Some(FAKE_GUID.into()));
    wait_snapshot(&slot, |s| pressed(s, PadButton::West));
    assert_masked_until_released(&slot, &pad, PadButton::West);
}

#[test]
fn no_down_edge_for_a_button_held_at_start() {
    let (factory, pad) = fake_pad();
    pad.set_button(PadButton::South, true);
    let slot = PadSlot::new();
    slot.select(Some(FAKE_GUID.into()));
    let _h = spawn_reader(factory, Arc::clone(&slot));
    wait_snapshot(&slot, |s| pressed(s, PadButton::South));
    assert_masked_until_released(&slot, &pad, PadButton::South);
}

#[test]
fn no_down_edge_for_a_button_held_at_connection() {
    let (factory, pad) = fake_pad();
    pad.set_connected(false);
    let slot = PadSlot::new();
    slot.select(Some(FAKE_GUID.into()));
    let _h = spawn_reader(factory, Arc::clone(&slot));
    wait_snapshot(&slot, |s| s.pad.is_none());
    pad.set_button(PadButton::DpadUp, true);
    pad.set_connected(true);
    wait_snapshot(&slot, |s| pressed(s, PadButton::DpadUp));
    assert_masked_until_released(&slot, &pad, PadButton::DpadUp);
}

#[test]
fn no_down_edge_for_a_button_held_at_reconnection() {
    let (slot, _h, pad) = reader(true);
    wait_live(&slot);
    pad.set_connected(false);
    wait_health(&slot, PadHealth::Disconnected);
    pad.set_button(PadButton::Start, true);
    pad.set_connected(true);
    wait_snapshot(&slot, |s| pressed(s, PadButton::Start));
    assert_masked_until_released(&slot, &pad, PadButton::Start);
}

#[test]
fn release_across_a_disconnection_is_reported_at_the_return() {
    let (slot, _h, pad) = reader(true);
    wait_live(&slot);
    pad.set_button(PadButton::North, true);
    wait_snapshot(&slot, |s| pressed(s, PadButton::North));
    assert_eq!(edges(&slot).len(), 1);
    pad.set_connected(false);
    let (_, gone) = wait_health(&slot, PadHealth::Disconnected);
    // Nessun rilascio inventato allo scollegamento.
    assert_eq!(edges(&slot), vec![]);
    pad.set_button(PadButton::North, false);
    pad.set_connected(true);
    let (_, back) = wait_live(&slot);
    let e = edges(&slot);
    assert_eq!(e.len(), 1, "{e:?}");
    assert_eq!((e[0].button, e[0].pressed), (PadButton::North, false));
    assert!(e[0].at > gone.taken_at && e[0].at <= back.taken_at);
}

#[test]
fn non_finite_axes_are_no_sign_of_life() {
    let (slot, _h, pad) = reader(true);
    for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
        pad.set_axis(PadAxis::LeftY, 0.0);
        wait_live(&slot);
        pad.set_axis(PadAxis::LeftY, 0.7);
        wait_snapshot(&slot, |s| s.axes[PadAxis::LeftY.index()] == 0.7);
        pad.set_axis(PadAxis::LeftY, bad);
        // La seconda lettura pubblicata dopo `set_axis` ha fatto la sua poll dopo: vede
        // l'asse guasto, come tutte quelle dopo.
        let set = slot.reads();
        let s = snapshot_after(&slot, set + 2);
        // Il joypad dà vita a ogni lettura, ma con un asse non finito non conta.
        let life = s.life_at.expect("vivo prima");
        let later = wait_snapshot(&slot, |x| x.taken_at >= life + Duration::from_millis(200));
        assert_eq!(later.life_at, Some(life), "{bad}: la vita avanza");
        assert_eq!(pad_health(Some(&later), later.taken_at), PadHealth::Silent);
        for s in [&s, &later] {
            assert!(s.axes.iter().all(|v| v.is_finite()), "{bad}: {:?}", s.axes);
            assert_eq!(s.axes, [0.0; 6], "{bad}: levette non al neutro");
        }
    }
    pad.set_axis(PadAxis::LeftY, 0.0);
    wait_live(&slot);
}

#[test]
fn bounce_shorter_than_a_read_period_gives_no_edge() {
    let (slot, _h, pad) = reader(true);
    wait_live(&slot);
    edges(&slot);
    // Il silenzio del finto congela ciò che la poll vede: il contatto chiuso e
    // riaperto in mezzo non cade su nessuna lettura, come un rimbalzo più breve
    // del periodo di lettura.
    pad.set_silent(true);
    let frozen = slot.reads();
    pad.set_button(PadButton::South, true);
    pad.set_button(PadButton::South, false);
    pad.set_silent(false);
    wait_live(&slot);
    assert!(wait_until(|| slot.reads() > frozen + 10));
    assert_eq!(edges(&slot), vec![]);
}

/// Lo stato dei pulsanti che il consumatore ricava da `edges`, partendo da `from`.
fn apply(from: u32, edges: &[ButtonEdge]) -> u32 {
    edges.iter().fold(from, |s, e| {
        if e.pressed {
            s | e.button.bit()
        } else {
            s & !e.button.bit()
        }
    })
}

/// Cambia `b` e aspetta la fotografia che lo mostra: rende la sua ora.
fn toggle(slot: &PadSlot, pad: &FakePadHandle, b: PadButton, down: bool) -> Instant {
    pad.set_button(b, down);
    wait_snapshot(slot, |s| pressed(s, b) == down).taken_at
}

/// Svuota la coda piena: i 256 fronti che c'erano e quelli in ritardo, che il lettore
/// rimette nei posti liberati mentre la coda si svuota, più quelli che arrivano dopo,
/// fino a `late` in tutto.
fn drain_full_queue(slot: &PadSlot, late: usize) -> (Vec<ButtonEdge>, Vec<ButtonEdge>) {
    let mut all = edges(slot);
    assert!(all.len() >= 256, "coda non piena: {}", all.len());
    let mut after = all.split_off(256);
    if after.len() < late {
        after.extend(wait_edges(slot, late - after.len()));
    }
    (all, after)
}

#[test]
fn slow_consumer_loses_intermediate_toggles_and_learns_it() {
    let (slot, _h, pad) = reader(true);
    wait_live(&slot);
    edges(&slot);
    // 261 cambi per una coda da 256: i primi 256 entrano; poi due pressioni con il loro
    // rilascio non arrivano mai (4 fronti persi), e l'ultima pressione aspetta posto.
    let mut last = None;
    for i in 0..261 {
        last = Some(toggle(&slot, &pad, PadButton::Back, i % 2 == 0));
    }
    let shown = last.expect("ultima pressione");
    assert_eq!(slot.edges_lost(), 4);
    let (e, late) = drain_full_queue(&slot, 1);
    for (i, e) in e.iter().enumerate() {
        assert_eq!(e.pressed, i % 2 == 0, "si tengono i più vecchi");
    }
    // Svuotata la coda, la pressione in attesa arriva con l'ora di una lettura dopo quella
    // che l'ha vista per prima.
    assert_eq!(late.len(), 1, "{late:?}");
    assert_eq!((late[0].button, late[0].pressed), (PadButton::Back, true));
    assert!(late[0].at > shown);
    let mut all = e;
    all.extend(late);
    assert_eq!(apply(0, &all), PadButton::Back.bit(), "stato finale vero");
    assert_eq!(slot.edges_lost(), 4);
}

#[test]
fn a_release_that_finds_the_queue_full_is_delivered_later() {
    let (slot, _h, pad) = reader(true);
    wait_live(&slot);
    edges(&slot);
    // Back + Start giù (la combinazione di «Spegni i motori»), con la coda piena: 1 fronte
    // di Start e 255 di Back, che finisce giù.
    toggle(&slot, &pad, PadButton::Start, true);
    for i in 0..255 {
        toggle(&slot, &pad, PadButton::Back, i % 2 == 0);
    }
    // Il pilota lascia: i rilasci non trovano posto.
    toggle(&slot, &pad, PadButton::Back, false);
    // Fino a questa lettura la coda è piena: nessun rilascio è entrato.
    let shown = toggle(&slot, &pad, PadButton::Start, false);
    let (full, late) = drain_full_queue(&slot, 2);
    let held = PadButton::Back.bit() | PadButton::Start.bit();
    assert_eq!(apply(0, &full), held);
    // I rilasci arrivano dopo, con l'ora della lettura che li consegna.
    assert_eq!(late.len(), 2, "{late:?}");
    assert!(late.iter().all(|e| !e.pressed && e.at > shown));
    assert_eq!(apply(held, &late), 0, "il motore dei gesti vede i rilasci");
    assert_eq!(slot.edges_lost(), 0);
}

/// GUID della sorgente con il cancello.
const GATED: &str = "gated";

/// Comandi della sorgente con il cancello: con il cancello chiuso, `poll` si ferma finché
/// il test non lo riapre.
struct Gate {
    closed: AtomicBool,
    panic: AtomicBool,
    buttons: AtomicU32,
    /// Ora d'ingresso di ogni poll.
    entries: Mutex<Vec<Instant>>,
    blocked_tx: Sender<()>,
    blocked_rx: Receiver<()>,
    open_tx: Sender<()>,
    open_rx: Receiver<()>,
}

impl Gate {
    fn new() -> Arc<Gate> {
        let (blocked_tx, blocked_rx) = crossbeam_channel::unbounded();
        let (open_tx, open_rx) = crossbeam_channel::unbounded();
        Arc::new(Gate {
            closed: AtomicBool::new(false),
            panic: AtomicBool::new(false),
            buttons: AtomicU32::new(0),
            entries: Mutex::new(Vec::new()),
            blocked_tx,
            blocked_rx,
            open_tx,
            open_rx,
        })
    }

    fn factory(self: &Arc<Gate>) -> PadFactory {
        let gate = Arc::clone(self);
        Box::new(move || Ok(Box::new(GatedPad { gate }) as Box<dyn PadInput>))
    }

    /// Chiude il cancello e aspetta che una poll ci si fermi.
    fn close(&self) {
        self.closed.store(true, Ordering::SeqCst);
        self.blocked_rx
            .recv_timeout(LONG_WAIT)
            .expect("nessuna poll si ferma al cancello");
    }

    /// Riapre il cancello e lascia andare la poll ferma.
    fn open(&self) {
        self.closed.store(false, Ordering::SeqCst);
        self.open_tx.send(()).expect("cancello");
    }

    fn entries(&self) -> Vec<Instant> {
        self.entries.lock().expect("ingressi").clone()
    }
}

struct GatedPad {
    gate: Arc<Gate>,
}

impl PadInput for GatedPad {
    fn poll(&mut self) -> PadPoll {
        self.gate
            .entries
            .lock()
            .expect("ingressi")
            .push(Instant::now());
        assert!(
            !self.gate.panic.load(Ordering::SeqCst),
            "guasto della sorgente di prova"
        );
        if self.gate.closed.load(Ordering::SeqCst) {
            self.gate.blocked_tx.send(()).expect("cancello");
            self.gate.open_rx.recv().expect("cancello");
        }
        let info = PadInfo {
            guid: GATED.into(),
            name: "cancello".into(),
            style: PadStyle::Xbox,
            bus: PadBus::Wired,
            sensors: false,
            sdl_mapping: format!("{GATED},cancello,a:b0,"),
        };
        PadPoll {
            pads: vec![info.clone()],
            selected: Some(PadReading {
                info,
                axes: [0.0; 6],
                buttons: self.gate.buttons.load(Ordering::SeqCst),
                battery: PadBattery::NoBattery,
                life: 1,
            }),
            disconnected: false,
            notice: None,
        }
    }

    fn select(&mut self, _guid: Option<&str>) {}

    fn rumble(&mut self, _low: f32, _high: f32, _d: Duration) {}
}

fn gated_reader() -> (Arc<PadSlot>, ReaderHandle, Arc<Gate>) {
    let gate = Gate::new();
    let slot = PadSlot::new();
    slot.select(Some(GATED.into()));
    let h = spawn_reader(gate.factory(), Arc::clone(&slot));
    (slot, h, gate)
}

/// Esegue `f` su un altro thread: vero se torna entro `LONG_WAIT`.
fn returns(slot: &Arc<PadSlot>, f: impl FnOnce(&PadSlot) + Send + 'static) -> bool {
    let slot = Arc::clone(slot);
    let (tx, rx) = crossbeam_channel::bounded(1);
    thread::spawn(move || {
        f(&slot);
        let _ = tx.send(());
    });
    rx.recv_timeout(LONG_WAIT).is_ok()
}

#[test]
fn a_blocked_poll_holds_no_lock_and_leaves_no_burst() {
    let (slot, _h, gate) = gated_reader();
    wait_live(&slot);
    edges(&slot);
    gate.close();
    // Con la poll ferma nel driver, la fessura risponde.
    assert!(returns(&slot, |s| {
        s.latest();
        s.pads();
        s.select(Some(GATED.into()));
    }));
    // Premuto mentre la poll è ferma; la poll resta ferma per molti periodi.
    gate.buttons.store(PadButton::South.bit(), Ordering::SeqCst);
    let blocked_until = Instant::now() + 20 * READ_PERIOD;
    while Instant::now() < blocked_until {
        thread::sleep(Duration::from_millis(5));
    }
    let released = Instant::now();
    gate.open();
    // Il fronte porta l'ora di dopo la poll, non quella d'ingresso.
    let e = wait_edges(&slot, 1);
    assert_eq!((e[0].button, e[0].pressed), (PadButton::South, true));
    assert!(e[0].at > released);
    // Nessuna raffica: dopo la poll liberata, al più una poll per punto della griglia.
    let deadline = Instant::now() + LONG_WAIT;
    let after = loop {
        let after: Vec<_> = gate
            .entries()
            .into_iter()
            .filter(|t| *t > released)
            .collect();
        if after.len() >= 8 {
            break after;
        }
        assert!(Instant::now() < deadline, "il lettore non riparte");
        thread::sleep(Duration::from_millis(5));
    };
    let span = after[after.len() - 1] - after[0];
    let max = span.as_nanos() / READ_PERIOD.as_nanos() + 1;
    assert!(
        (after.len() as u128 - 1) <= max,
        "{} letture in {span:?}: raffica dopo la poll ferma",
        after.len()
    );
}

#[test]
fn a_reading_in_flight_when_a_stall_starts_is_discarded() {
    let (slot, _h, gate) = gated_reader();
    wait_live(&slot);
    gate.close();
    let stall = Duration::from_millis(300);
    let before = Instant::now();
    assert!(returns(&slot, move |s| s.stall(stall)));
    let reads = slot.reads();
    gate.open();
    assert!(wait_until(|| slot.reads() > reads));
    let s = slot.latest().expect("fotografia");
    assert!(
        s.taken_at >= before + stall,
        "pubblicata la lettura in volo: {:?}",
        s.taken_at.saturating_duration_since(before)
    );
}

#[test]
fn a_panicking_reader_publishes_an_error() {
    let (slot, h, gate) = gated_reader();
    wait_live(&slot);
    assert_eq!(slot.error(), None);
    gate.panic.store(true, Ordering::SeqCst);
    assert!(wait_until(|| slot.error().is_some()));
    let error = slot.error().expect("errore");
    assert!(error.contains("guasto della sorgente di prova"), "{error}");
    drop(h);
    assert_eq!(Arc::strong_count(&slot), 1);
}

#[test]
fn drop_stops_and_joins_the_reader() {
    let (slot, h, _pad) = reader(true);
    wait_live(&slot);
    let before = Instant::now();
    drop(h);
    // Il thread dorme al più un periodo: lo stop non aspetta altro che il giro in corso.
    // Il limite è largo, perché lo può allungare solo il sistema.
    assert!(before.elapsed() < LONG_WAIT);
    // Il thread è finito: non tiene più la fessura e non legge più.
    assert_eq!(Arc::strong_count(&slot), 1);
}

// --- La mappa di SDL del joypad finto: la sorgente letta direttamente, senza lettore.

/// La sorgente del joypad finto, con il joypad già scelto.
fn fake_source() -> (Box<dyn PadInput>, FakePadHandle) {
    let (factory, pad) = fake_pad();
    let mut source = factory().expect("il joypad finto parte sempre");
    source.select(Some(FAKE_GUID));
    (source, pad)
}

/// La mappa della poll, uguale nell'elenco e nella lettura del joypad scelto.
fn polled_mapping(poll: &PadPoll) -> String {
    assert_eq!(poll.pads.len(), 1);
    let selected = poll.selected.as_ref().expect("il joypad scelto si legge");
    assert_eq!(selected.info.sdl_mapping, poll.pads[0].sdl_mapping);
    poll.pads[0].sdl_mapping.clone()
}

/// Una mappa diversa da quella del joypad finto: A e B scambiati.
fn remapped() -> String {
    FAKE_MAPPING.replace("a:b0,b:b1", "a:b1,b:b0")
}

#[test]
fn fake_pad_reports_its_mapping() {
    let (mut source, _pad) = fake_source();
    assert_eq!(polled_mapping(&source.poll()), FAKE_MAPPING);
}

#[test]
fn fake_remap_changes_the_mapping() {
    let (mut source, pad) = fake_source();
    pad.set_life_on_change_only(true);
    let first = source.poll();
    assert_eq!(polled_mapping(&first), FAKE_MAPPING);
    let new = remapped();
    assert_ne!(new, FAKE_MAPPING);
    pad.set_mapping(&new);
    let poll = source.poll();
    assert_eq!(polled_mapping(&poll), new);
    assert!(!poll.disconnected, "la mappa nuova non scollega il joypad");
    let life = poll.selected.as_ref().map(|r| r.life);
    assert_eq!(life, Some(0), "la mappa nuova non è un segnale di vita");
}

#[test]
fn pass_follows_the_fake_mapping() {
    let (mut source, pad) = fake_source();
    let mapping = polled_mapping(&source.poll());
    let mut c = PadConfig::defaults(FAKE_GUID, FAKE_NAME);
    let facts = PassFacts {
        date: "2026-12-01".into(),
        gc_version: "0.1.0".into(),
        sdl_version: "3.4.20".into(),
        board: "FC_RPi3".into(),
        measures: Vec::new(),
        attempts: vec![gc_core::pilot::config::StepAttempts {
            step: "Eco delle levette".into(),
            discarded: 0,
            failures: 0,
        }],
    };
    c.bench = Some(BenchPass::for_config(&c, &mapping, facts).expect("prova registrata"));
    assert!(c.bench_valid(&mapping));
    assert!(c.bench_valid(FAKE_MAPPING));

    pad.set_mapping(&remapped());
    let now = polled_mapping(&source.poll());
    assert!(!c.bench_valid(&now), "la mappa cambiata annulla la prova");
}
