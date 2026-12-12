//! I flussi delle schede «Volo», «Levette», «Curve» e «Pulsanti» nell'applicazione intera,
//! con il runtime del pilota vero e il joypad finto, tutti e due fatti girare a passi su un
//! orologio virtuale (giri da 20 ms, il lettore a 200 Hz, un giro dell'app per giro del
//! pilota): nessuna attesa vera decide qualcosa. Con il veicolo finto anche il
//! collegamento e il finto vanno a passi sulla stessa ora (`Run::with_bench`); le attese
//! sono di eventi, con una scadenza.

use std::sync::Arc;
use std::time::{Duration, Instant};

use eframe::egui::{self, vec2, FullOutput};
use gc_core::pilot::config::{ConfigError, PadStore};
use gc_core::pilot::fake::{fake_pad, FakePadHandle, FAKE_GUID};
use gc_core::pilot::input::{stepped_reader, PadSlot, SteppedReader};
use gc_core::pilot::preflight::EchoVerdict;
use gc_core::pilot::runtime::{PilotRuntime, PilotStatus, PilotStepper, RuntimeOptions};
use gc_core::pilot::{
    Activation, Intent, PadAxis, PadBattery, PadHealth, READ_PERIOD, SEND_PERIOD,
};

use super::frames::{first_difference, print, Run};
use super::Joypad;
use crate::theme::ThemeKind;

/// Una finestra alta: tutta la pagina del joypad sta a schermo, pannello finto compreso.
const TALL: egui::Vec2 = vec2(1360.0, 3200.0);
/// La scadenza delle attese di un evento del collegamento o del finto, nell'ora dei giri.
const LONG: Duration = Duration::from_secs(20);

struct Flow {
    run: Run,
    stepper: PilotStepper,
    reader: SteppedReader,
    fake: FakePadHandle,
    base: Instant,
    ticks: u32,
}

impl Flow {
    /// L'applicazione sulla pagina del joypad, con il runtime a passi sull'archivio
    /// `store` e il joypad finto (`--sim` senza `--sdl`), senza collegamento.
    fn new(store: PadStore) -> Flow {
        Flow::with_run(Run::new(ThemeKind::Dark, TALL), store)
    }

    /// Come `new`, sull'applicazione `run` (con il suo collegamento).
    fn with_run(mut run: Run, store: PadStore) -> Flow {
        run.step = SEND_PERIOD.as_secs_f64();
        let slot = PadSlot::new();
        let (factory, fake) = fake_pad();
        let reader = stepped_reader(factory, Arc::clone(&slot)).expect("joypad finto");
        let (pilot, stepper) = PilotRuntime::stepped(
            run.app.gcs.clone(),
            slot,
            store,
            RuntimeOptions {
                sim: true,
                aux: Vec::new(),
                fake_pad: true,
            },
        );
        run.app.joypad = Joypad::of(pilot, Some(fake.clone()));
        run.app.current = crate::pages::joypad::ID.to_string();
        // Con il collegamento a passi il pilota va sulla stessa ora dei giri dell'app.
        let base = run.clock().unwrap_or_else(Instant::now);
        let mut flow = Flow {
            run,
            stepper,
            reader,
            fake,
            base,
            ticks: 0,
        };
        // Il guscio sceglie il joypad al primo giro; il lettore lo legge dal giro dopo.
        flow.steps(10);
        flow
    }

    /// `n` giri del pilota, ognuno con quattro letture del joypad e un giro dell'app.
    fn steps(&mut self, n: u32) -> FullOutput {
        let mut out = None;
        for _ in 0..n {
            for k in 0..4u32 {
                let at = self.now() + READ_PERIOD * (k + 1);
                self.reader.turn_at(at);
            }
            self.ticks += 1;
            let now = self.now();
            assert!(self.stepper.step(now), "il pilota si è fermato");
            out = Some(self.run.frame(Vec::new()));
        }
        out.unwrap_or_else(|| self.run.frame(Vec::new()))
    }

    fn now(&self) -> Instant {
        self.base + SEND_PERIOD * self.ticks
    }

    /// Un giro come `steps(1)`; se il giro manda un MANUAL_CONTROL, il collegamento e il
    /// finto a passi vanno avanti finché il worker lo prende (`Run::net_until`): il giro
    /// dopo legge il contatore con lui. L'uscita dell'app.
    fn paced(&mut self) -> FullOutput {
        let taken = |s: &gc_core::link::Shared| s.manual.sent + s.manual.dropped_stale;
        let before = self.run.app.gcs.read(taken);
        let out = self.steps(1);
        if self.status().sent.is_some() {
            assert!(
                self.run
                    .net_until(LONG, |run| run.app.gcs.read(taken) > before),
                "il worker non prende l'invio"
            );
        }
        out
    }

    /// Giri `paced` finché `want` vale sullo stato del pilota, entro `LONG` dell'ora dei
    /// giri.
    fn paced_until(&mut self, what: &str, want: impl Fn(&PilotStatus) -> bool) -> FullOutput {
        let deadline = self.now() + LONG;
        loop {
            let out = self.paced();
            if want(&self.status()) {
                return out;
            }
            assert!(self.now() < deadline, "{what}: {:?}", self.status().echo);
        }
    }

    fn status(&self) -> gc_core::pilot::runtime::PilotStatus {
        self.run.app.joypad.pilot.status()
    }
}

/// I testi disegnati.
fn texts(out: &FullOutput) -> Vec<String> {
    crate::testkit::shapes(&out.shapes)
        .texts
        .into_iter()
        .map(|d| d.text)
        .collect()
}

fn shows(out: &FullOutput, text: &str) -> bool {
    texts(out).iter().any(|t| t == text)
}

fn shows_part(out: &FullOutput, part: &str) -> bool {
    texts(out).iter().any(|t| t.contains(part))
}

/// La scheda «Volo» segue il joypad finto comandato dal suo pannello: vivo, muto,
/// gemello (voce 4 da sistemare), batteria e scollegato.
#[test]
fn the_flight_tab_follows_the_fake_pad() {
    let mut f = Flow::new(PadStore::in_memory());
    let out = f.steps(20);
    assert_eq!(f.status().health, PadHealth::Alive);
    assert!(shows(&out, "VIVO"), "{:?}", texts(&out));
    let hz = format!(
        "{} Hz",
        f.status().snapshot.map_or(0.0, |s| s.life_hz).round()
    );
    let life = format!("Segnale di vita: {hz}");
    assert!(shows_part(&out, &life), "{life}: {:?}", texts(&out));
    assert!(shows_part(&out, "Batteria: 80 %"));
    assert!(shows_part(
        &out,
        "Joypad finto (--sim) · Bluetooth · 00000000"
    ));

    f.run.click("Zittisci");
    let out = f.steps(20);
    assert_eq!(f.status().health, PadHealth::Silent);
    assert!(shows(&out, "MUTO"));
    f.run.click("Zittisci");
    f.steps(20);

    f.run.click("Gemello con lo stesso GUID");
    let out = f.steps(20);
    assert!(
        shows_part(&out, "Due joypad con lo stesso GUID collegati"),
        "{:?}",
        texts(&out)
    );
    f.run.click("Gemello con lo stesso GUID");

    f.fake.set_battery(PadBattery::Percent {
        pct: 15,
        charging: false,
    });
    let out = f.steps(20);
    assert!(shows_part(&out, "Batteria: 15 %"));

    f.run.click("Scollega");
    let out = f.steps(30);
    assert!(
        matches!(
            f.status().health,
            PadHealth::Absent | PadHealth::Disconnected
        ),
        "{:?}",
        f.status().health
    );
    assert!(shows(&out, "ASSENTE") || shows(&out, "SCOLLEGATO"));
    assert!(shows_part(&out, "Batteria: —"));
}

/// Revisione del task 20, m2: con il joypad finto vivo e senza flusso la pagina non si
/// ridisegna a 30 Hz: basta il giro del guscio (`REFRESH`).
#[test]
fn a_live_pad_that_does_not_send_needs_no_fast_repaint() {
    let mut f = Flow::new(PadStore::in_memory());
    let out = f.steps(20);
    let s = f.status();
    assert_eq!((s.health, s.sent), (PadHealth::Alive, None));
    let delay = out
        .viewport_output
        .get(&egui::ViewportId::ROOT)
        .map(|v| v.repaint_delay);
    assert!(delay.is_some_and(|d| d >= super::REFRESH), "{delay:?}");
}

/// Con il joypad finto e senza simulatore «Attiva il joypad» è spento con il motivo che
/// il runtime pubblica (il primo blocco) accanto, prima del clic; il clic non attiva
/// niente.
#[test]
fn activation_is_off_with_the_runtime_reason_before_the_click() {
    let mut f = Flow::new(PadStore::in_memory());
    let out = f.steps(20);
    let status = f.status();
    let first = status
        .activate_blocker
        .clone()
        .expect("un blocco: non c'è la scheda");
    assert_eq!(status.flight_blockers.first(), Some(&first));
    assert!(shows(&out, &first), "«{first}» non è accanto al pulsante");
    f.run.click(crate::pages::joypad::flight::ACTIVATE);
    f.steps(10);
    assert_eq!(f.status().activation, None);
}

/// «Ho spento il risparmio energetico del Wi-Fi sul Pi» scrive la data di oggi
/// nell'archivio, e la scheda la mostra.
#[test]
fn the_wifi_confirmation_lands_in_the_store() {
    let mut f = Flow::new(PadStore::in_memory());
    f.steps(5);
    f.run.click(crate::pages::joypad::flight::WIFI_BUTTON);
    let today = crate::pages::joypad::ui::today();
    let facts = f.run.app.joypad.pilot.install().expect("fatti");
    assert_eq!(facts.pi_wifi_powersave_off.as_deref(), Some(today.as_str()));
    let out = f.steps(2);
    assert!(shows(&out, &format!("Il {today}, confermato da te")));
}

/// Una cartella sola per la prova, che si toglie alla fine.
struct TempDir(std::path::PathBuf);

impl TempDir {
    fn new(name: &str) -> TempDir {
        let dir = std::env::temp_dir().join(format!(
            "gc-joypad-{name}-{}-{}",
            std::process::id(),
            Instant::now().elapsed().as_nanos()
        ));
        std::fs::create_dir_all(&dir).expect("cartella temporanea");
        TempDir(dir)
    }
}

impl Drop for TempDir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

/// Un file del joypad guasto: il testo dell'errore in rosso, il joypad non attivabile, e
/// «Riparti dai valori predefiniti» spento con il motivo finché lo stato d'armamento non
/// è noto (senza scheda: vale come armata).
#[test]
fn an_unreadable_config_is_shown_and_reset_waits_for_a_disarmed_board() {
    let dir = TempDir::new("guasto");
    std::fs::write(dir.0.join(format!("{FAKE_GUID}.toml")), "non è toml [").expect("file");
    let mut f = Flow::new(PadStore::read_only(dir.0.clone()));
    let out = f.steps(20);
    let e = f.status().config_error.expect("configurazione guasta");
    assert!(matches!(e, ConfigError::Unreadable { .. }), "{e:?}");
    assert!(shows(&out, &format!("Configurazione del joypad: {e}")));
    assert!(shows(&out, &ConfigError::Armed.to_string()));
    f.run.click(crate::pages::joypad::flight::RESET_BUTTON);
    let out = f.steps(2);
    assert!(!shows(&out, crate::pages::joypad::flight::RESET_QUESTION));
    assert!(f
        .status()
        .flight_blockers
        .iter()
        .any(|b| b.starts_with("Configurazione del joypad")));
}

/// La pagina del joypad con il pannello del joypad finto: due giri con lo stesso
/// ingresso danno lo stesso disegno, nei due temi e alle due finestre.
#[test]
fn the_joypad_page_with_the_fake_pad_draws_the_same_frame() {
    for kind in [ThemeKind::Dark, ThemeKind::Light] {
        for size in crate::testkit::SIZES {
            let mut run = Run::new(kind, size);
            let pilot = run.app.joypad.pilot.clone();
            run.app.joypad = Joypad::of(pilot, Some(fake_pad().1));
            let case = format!("{kind:?} {size:?}");
            let out = run.open_settled(crate::pages::joypad::ID, &case);
            let mut before = print(&out);
            for n in 0..6 {
                let now = print(&run.frame(Vec::new()));
                assert!(
                    now == before,
                    "{case}, giro {n}: {}",
                    first_difference(&before, &now)
                );
                before = now;
            }
        }
    }
}

/// Quante volte il testo `text` è disegnato.
fn count(out: &FullOutput, text: &str) -> usize {
    texts(out).iter().filter(|t| *t == text).count()
}

/// La scheda «Levette» segue il joypad finto: il letto con la mappa (l'alto della levetta
/// in alto), il grilletto, e niente mandato né eco senza flusso; il joypad scollegato
/// lascia solo trattini.
#[test]
fn the_sticks_tab_follows_the_fake_pad() {
    let mut f = Flow::new(PadStore::in_memory());
    f.steps(5);
    f.run.click("Levette");
    f.fake.set_axis(PadAxis::RightY, -0.5);
    f.fake.set_axis(PadAxis::LeftX, 0.25);
    f.fake.set_axis(PadAxis::LeftTrigger, 0.75);
    let out = f.steps(20);
    assert_eq!(f.status().sent, None);
    for value in ["+0,50", "+0,25", "0,75"] {
        assert_eq!(count(&out, value), 1, "{value}: {:?}", texts(&out));
    }
    assert!(shows(&out, crate::pages::joypad::sticks::READ_LABEL));
    assert!(shows(&out, crate::pages::joypad::sticks::TRIGGERS_NOTE));
    assert!(shows_part(
        &out,
        "Nessun confronto: nessun MANUAL_CONTROL inviato"
    ));

    f.run.click("Scollega");
    let out = f.steps(30);
    for value in ["+0,50", "+0,25", "0,75"] {
        assert_eq!(count(&out, value), 0, "{value}");
    }
}

/// L'applicazione collegata al veicolo finto, disarmato, con i parametri tutti letti e
/// l'identità confermata.
fn simulator() -> (Run, gc_core::sim::FakeVehicle) {
    use gc_core::link::LinkState;
    let (mut run, vehicle) = Run::stepped(
        ThemeKind::Dark,
        TALL,
        gc_core::sim::joypad_params(),
        true,
        |v| {
            v.start_aligned();
            v.set_calibrated(true);
            v.set_mode(2);
            v.set_gps_fix(3);
            v.set_uid(0x5EA_C0DE);
            v.answer_version(true);
        },
    );
    let end = run.clock().expect("a passi") + LONG;
    while !run.app.gcs.read(|s| {
        s.link.state == LinkState::Connected
            && matches!(s.params.state(), gc_core::params::Download::Complete)
            && s.link.identity_confirmed
    }) {
        assert!(run.clock() < Some(end), "il finto non si collega");
        run.frame(Vec::new());
    }
    (run, vehicle)
}

impl Flow {
    /// Il joypad attivato al banco, fino al primo MANUAL_CONTROL.
    fn bench_on(&mut self) {
        self.run
            .app
            .joypad
            .pilot
            .send(Intent::ConfirmPropsOff(true));
        self.paced_until("blocchi del banco", |s| s.bench_blockers.is_empty());
        self.run
            .app
            .joypad
            .pilot
            .send(Intent::Activate(Activation::Bench, None));
        self.paced_until("flusso", |s| s.sent.is_some());
    }

    /// `n` giri `paced`: il tempo dei giri va avanti di `n` × 20 ms.
    fn paced_for(&mut self, n: u32) -> FullOutput {
        let mut out = self.paced();
        for _ in 1..n {
            out = self.paced();
        }
        out
    }

    /// Il clic su un pulsante appena comparso, dopo la guardia dei clic.
    fn click_after_guard(&mut self, text: &str) {
        self.paced_for(30);
        self.run.click(text);
    }

    /// «Assegna il rollio» e la levetta destra spinta a sinistra: il rollio dalla levetta
    /// destra orizzontale invertita, nella bozza.
    fn assign_inverted_roll(&mut self) {
        use crate::pages::joypad::curves::Function;
        self.run.click(Function::Roll.assign());
        self.fake.set_axis(PadAxis::RightX, -0.9);
        self.paced_for(5);
        self.fake.set_axis(PadAxis::RightX, 0.0);
        let out = self.paced_for(5);
        assert!(
            shows(&out, "Asse: levetta destra orizzontale, invertita"),
            "{:?}",
            texts(&out)
        );
    }

    /// «Applica la modifica» e il sì, dopo la guardia; il salvataggio arrivato.
    fn apply(&mut self) -> FullOutput {
        use crate::pages::joypad::curves::{APPLY, CONFIRM, SAVING};
        self.run.click(APPLY);
        self.click_after_guard(CONFIRM);
        let deadline = self.now() + LONG;
        loop {
            let out = self.paced();
            if !shows(&out, &SAVING.to_uppercase()) {
                return out;
            }
            assert!(self.now() < deadline, "il salvataggio non arriva");
        }
    }
}

/// La configurazione predefinita del joypad finto con una prova al banco valida per la
/// sua mappa di SDL.
fn passed_config() -> gc_core::pilot::config::PadConfig {
    use gc_core::pilot::config::{BenchPass, PadConfig, PassFacts};
    use gc_core::pilot::fake::{FAKE_MAPPING, FAKE_NAME};
    let mut c = PadConfig::defaults(FAKE_GUID, FAKE_NAME);
    c.bench = Some(
        BenchPass::for_config(
            &c,
            FAKE_MAPPING,
            PassFacts {
                date: "2026-12-03".into(),
                gc_version: "0.2.4".into(),
                sdl_version: "3.4.20".into(),
                board: "finto".into(),
                measures: Vec::new(),
                attempts: vec![gc_core::pilot::config::StepAttempts {
                    step: "Eco delle levette".into(),
                    discarded: 0,
                    failures: 0,
                }],
            },
        )
        .expect("prova"),
    );
    c
}

/// La scheda «Curve» con il runtime vero e il veicolo finto disarmato: la bozza cambia
/// l'anteprima ma non quello che si manda (anche a joypad attivato, quando la scheda è in
/// sola lettura con il motivo del runtime); confermata, quello che si manda segue la forma
/// nuova e la prova al banco, che aveva la mappa vecchia nell'impronta, è da rifare, anche
/// nella scheda «Volo».
#[test]
fn the_curves_tab_previews_then_applies_on_the_simulator() {
    use crate::pages::joypad::curves::{BENCH_REDO, BENCH_WILL_REDO, MODIFIED};
    use gc_core::pilot::config::ConfigError;
    let (run, vehicle) = simulator();
    let mut store = PadStore::in_memory();
    store.save(&passed_config()).expect("salvata");
    let mut f = Flow::with_run(run, store);
    f.paced_until("prova valida, scheda disarmata", |s| {
        s.bench_valid == Some(true) && s.armed == Some(false)
    });
    f.run.click("Curve");
    f.assign_inverted_roll();
    f.fake.set_axis(PadAxis::RightX, 0.6);
    let out = f.paced_for(5);
    assert!(shows(&out, &MODIFIED.to_uppercase()), "{:?}", texts(&out));
    // L'anteprima del rollio è negativa (la bozza lo inverte); niente si manda e la
    // configurazione salvata è quella di prima.
    assert_eq!(f.status().sent, None);
    let saved = f.run.app.joypad.pilot.config().expect("configurazione");
    assert!(!saved.shaping.map.roll.invert);
    let preview = |c: &gc_core::pilot::config::PadConfig, st: &PilotStatus| {
        use crate::pages::joypad::curves::Function;
        let axes = st.snapshot.as_ref().map(|x| x.axes).unwrap_or_default();
        let sticks = c.shaping.preview(&axes, st.board_yaw_expo, st.drive_blend);
        let first = st
            .compensation
            .map_or(gc_core::pilot::runtime::NO_COMPENSATION, |b| b.first_live());
        Function::Roll.units(&gc_core::pilot::shaping::to_units(&sticks, &first))
    };
    let mut draft = saved.clone();
    draft.shaping.map.roll.invert = true;
    let shaped = preview(&draft, &f.status());
    assert!(shaped < 0, "{shaped}");
    let text = crate::pages::joypad::sticks::signed_units(shaped);
    assert!(shows(&out, &text), "{text}: {:?}", texts(&out));
    // A joypad attivato si manda la forma salvata, e la scheda è in sola lettura.
    f.bench_on();
    let out = f.paced_until("rollio mandato", |s| s.sent.is_some_and(|m| m.y() > 0));
    let why = format!("Sola lettura: {}", ConfigError::Active);
    assert!(shows(&out, &why), "{:?}", texts(&out));
    assert!(shows(&out, &MODIFIED.to_uppercase()));
    f.run.app.joypad.pilot.send(Intent::Deactivate);
    f.paced_until("disattivato", |s| s.activation.is_none());
    // La conferma dice prima che la prova andrà rifatta; poi la forma nuova si manda.
    f.run.click(crate::pages::joypad::curves::APPLY);
    let out = f.paced_for(2);
    assert!(shows(&out, BENCH_WILL_REDO), "{:?}", texts(&out));
    f.click_after_guard(crate::pages::joypad::curves::CONFIRM);
    let out = f.paced_until("prova da rifare", |s| s.bench_valid == Some(false));
    let saved = f.run.app.joypad.pilot.config().expect("configurazione");
    assert!(saved.shaping.map.roll.invert);
    let out = if shows(&out, &BENCH_REDO.to_uppercase()) {
        out
    } else {
        f.paced_for(2)
    };
    assert!(shows(&out, &BENCH_REDO.to_uppercase()), "{:?}", texts(&out));
    f.run.click("Volo");
    let out = f.paced_for(2);
    assert!(
        shows_part(&out, crate::pages::joypad::flight::BENCH_ADVISED),
        "{:?}",
        texts(&out)
    );
    f.bench_on();
    f.paced_until("rollio mandato con la forma nuova", |s| {
        s.sent.is_some_and(|m| m.y() < 0)
    });
    vehicle.stop();
}

/// Una prova al banco registrata mentre si modifica non si perde applicando: la domanda
/// la vede (andrà rifatta, per la mappa invertita) e il file salvato la porta ancora.
#[test]
fn applying_keeps_a_pass_recorded_while_editing() {
    use crate::pages::joypad::curves::{APPLY, BENCH_WILL_REDO, CONFIRM};
    let (run, vehicle) = simulator();
    let mut f = Flow::with_run(run, PadStore::in_memory());
    f.paced_until("scheda disarmata", |s| s.armed == Some(false));
    f.run.click("Curve");
    f.assign_inverted_roll();
    let pass = passed_config();
    f.run
        .app
        .joypad
        .pilot
        .save_config(pass.clone())
        .expect("prova registrata");
    f.paced_until("prova valida", |s| s.bench_valid == Some(true));
    f.run.click(APPLY);
    let out = f.paced_for(2);
    assert!(shows(&out, BENCH_WILL_REDO), "{:?}", texts(&out));
    f.click_after_guard(CONFIRM);
    f.paced_until("prova da rifare", |s| s.bench_valid == Some(false));
    let saved = f.run.app.joypad.pilot.config().expect("configurazione");
    assert_eq!(saved.bench, pass.bench);
    assert!(saved.shaping.map.roll.invert);
    vehicle.stop();
}

/// Un valore che il runtime rifiuta (una calibrazione fatta senza muovere le levette:
/// nessuna corsa) torna con il motivo del runtime, e la configurazione resta.
#[test]
fn the_runtime_refuses_a_value_out_of_its_limits_with_its_reason() {
    use crate::pages::joypad::curves::{cal_still_text, CALIBRATE, CAL_TRAVEL, DONE};
    let (run, vehicle) = simulator();
    let mut f = Flow::with_run(run, PadStore::in_memory());
    f.paced_until("scheda disarmata", |s| s.armed == Some(false));
    f.run.click("Curve");
    f.run.click(CALIBRATE);
    let out = f.paced_for(2);
    assert!(shows(&out, &cal_still_text()), "{:?}", texts(&out));
    let out = f.paced_for(110);
    assert!(shows(&out, CAL_TRAVEL), "{:?}", texts(&out));
    f.run.click(DONE);
    let out = f.apply();
    assert!(
        shows_part(
            &out,
            "Modifica non applicata: valori non validi: calibrazione della"
        ),
        "{:?}",
        texts(&out)
    );
    let saved = f.run.app.joypad.pilot.config().expect("configurazione");
    assert_eq!(
        saved.shaping.cal,
        gc_core::pilot::shaping::ShapingConfig::default().cal
    );
    vehicle.stop();
}

/// La configurazione applicata si rilegge dal disco dopo un riavvio dell'applicazione.
#[test]
fn the_applied_curves_are_read_back_after_a_restart() {
    let dir = TempDir::new("curve");
    {
        let (run, vehicle) = simulator();
        let mut f = Flow::with_run(run, PadStore::on_disk(dir.0.clone()));
        f.paced_until("scheda disarmata", |s| s.armed == Some(false));
        f.run.click("Curve");
        f.assign_inverted_roll();
        f.apply();
        assert!(f
            .run
            .app
            .joypad
            .pilot
            .config()
            .is_some_and(|c| c.shaping.map.roll.invert));
        vehicle.stop();
    }
    let mut f = Flow::new(PadStore::on_disk(dir.0.clone()));
    f.run.click("Curve");
    let out = f.steps(5);
    assert!(
        shows(&out, "Asse: levetta destra orizzontale, invertita"),
        "{:?}",
        texts(&out)
    );
    assert!(f
        .run
        .app
        .joypad
        .pilot
        .config()
        .is_some_and(|c| c.shaping.map.roll.invert));
}

/// Con il simulatore e il joypad finto attivato al banco: il flusso a 50 al secondo,
/// la tabella dell'eco con le quattro pastiglie Ok; una levetta spinta in fondo si vede
/// nel mandato, il confronto va via mentre l'uscita cambia e torna Ok con l'uscita ferma.
#[test]
fn the_sticks_tab_shows_the_echo_and_the_stream_with_the_simulator() {
    let (run, vehicle) = simulator();
    let mut f = Flow::with_run(run, PadStore::in_memory());
    f.run.click("Levette");
    f.bench_on();
    let out = f.paced_until("eco giusta", |s| s.echo == EchoVerdict::Ok);
    assert_eq!(count(&out, "OK"), 4, "{:?}", texts(&out));
    // Il ritmo mostrato è «50» solo se il worker ha preso ogni invio in tempo: un invio
    // può cadere come vecchio e il contatore degli invii cresce di meno. Si aspetta, con
    // una scadenza, una finestra di giri in cui il contatore del runtime (lo stato
    // pubblicato) è cresciuto di uno per giro: lì il ritmo è quello del periodo.
    const WINDOW: usize = 60;
    let sent = |f: &Flow| f.run.app.gcs.read(|s| s.manual.sent);
    let mut counters = std::collections::VecDeque::from([sent(&f)]);
    let deadline = f.now() + LONG;
    let out = loop {
        let out = f.paced();
        counters.push_back(sent(&f));
        if counters.len() > WINDOW + 1 {
            counters.pop_front();
        }
        let steady = counters.len() == WINDOW + 1
            && counters
                .back()
                .zip(counters.front())
                .is_some_and(|(b, a)| b - a == WINDOW as u64);
        if steady {
            break out;
        }
        assert!(
            f.now() < deadline,
            "nessuna finestra di {WINDOW} invii senza perdite: {counters:?}"
        );
    };
    assert!(
        shows_part(&out, "MANUAL_CONTROL al secondo: 50"),
        "{:?}",
        texts(&out)
    );

    f.fake.set_axis(PadAxis::RightX, 1.0);
    f.paced_until("uscita che cambia", |s| {
        matches!(s.echo, EchoVerdict::Unknown(_)) && s.sent.is_some_and(|m| m.y() > 0)
    });
    let out = f.paced_until("eco giusta con la levetta in fondo", |s| {
        s.echo == EchoVerdict::Ok && s.echo_sent.is_some_and(|m| m.y() > 0)
    });
    let roll = f.status().echo_sent.map_or(0, |m| m.y());
    assert_eq!(
        count(&out, &format!("+{roll}")),
        2,
        "mandato in tabella e sotto la levetta: {:?}",
        texts(&out)
    );
    assert_eq!(count(&out, "OK"), 4, "{:?}", texts(&out));
    vehicle.stop();
}

impl Flow {
    /// Un clic sul testo `text` numero `nth` dall'alto, fra quelli uguali.
    fn click_nth(&mut self, text: &str, nth: usize) {
        let out = self.run.frame(Vec::new());
        let mut found: Vec<egui::Rect> = crate::testkit::shapes(&out.shapes)
            .texts
            .into_iter()
            .filter(|d| d.text == text)
            .map(|d| d.rect)
            .collect();
        found.sort_by(|a, b| a.top().total_cmp(&b.top()));
        let at = found
            .get(nth)
            .unwrap_or_else(|| panic!("«{text}» n. {nth} non c'è"))
            .center();
        let button = |pressed| egui::Event::PointerButton {
            pos: at,
            button: egui::PointerButton::Primary,
            pressed,
            modifiers: egui::Modifiers::NONE,
        };
        self.run
            .frame(vec![egui::Event::PointerMoved(at), button(true)]);
        self.run.frame(vec![button(false)]);
        self.run.frame(vec![egui::Event::PointerGone]);
    }

    /// «Cambia» per l'azione `a` e i pulsanti `buttons` premuti sul joypad finto uno dopo
    /// l'altro (entro la finestra delle combinazioni), poi lasciati; il tipo di gesto
    /// `kind` scelto, se c'è. L'uscita dopo la scelta.
    fn remap(
        &mut self,
        a: &gc_core::pilot::Action,
        buttons: &[gc_core::pilot::PadButton],
        kind: Option<gc_core::pilot::GestureKind>,
    ) -> FullOutput {
        use crate::pages::joypad::buttons::{all_actions, kind_label, CHANGE};
        let stored = self.run.app.joypad.pilot.config().expect("configurazione");
        let nth = all_actions(&[], &[&stored.buttons])
            .iter()
            .position(|x| x == a)
            .expect("azione");
        self.click_nth(CHANGE, nth);
        for b in buttons {
            self.fake.set_button(*b, true);
            self.paced_for(2);
        }
        for b in buttons {
            self.fake.set_button(*b, false);
        }
        self.paced_for(25);
        if let Some(kind) = kind {
            self.run.click(kind_label(kind));
        }
        self.paced_for(2)
    }

    /// «Applica la modifica», la domanda e il sì dopo la guardia; il salvataggio arrivato.
    fn apply_buttons(&mut self, question: &str) -> FullOutput {
        use crate::pages::joypad::curves::{APPLY, CONFIRM, SAVING};
        self.run.click(APPLY);
        let out = self.paced_for(2);
        assert!(shows(&out, question), "{question}: {:?}", texts(&out));
        self.click_after_guard(CONFIRM);
        let deadline = self.now() + LONG;
        loop {
            let out = self.paced();
            if !shows(&out, &SAVING.to_uppercase()) {
                return out;
            }
            assert!(self.now() < deadline, "il salvataggio non arriva");
        }
    }
}

/// La scheda «Pulsanti» con il runtime vero e il simulatore: un pulsante premuto sul
/// joypad finto si accende con la parola; a joypad attivato al banco la tenuta di
/// «Riprendi il comando» si legge dall'avanzamento che il runtime pubblica, e rilasciata
/// prima del tempo non riconosce niente.
#[test]
fn the_buttons_tab_lights_and_shows_the_runtime_progress() {
    use crate::pages::joypad::buttons::{HELD, PRESSED};
    use gc_core::pilot::PadButton;
    let (run, vehicle) = simulator();
    let mut f = Flow::with_run(run, PadStore::in_memory());
    f.paced_until("scheda disarmata", |s| s.armed == Some(false));
    f.run.click("Pulsanti");
    let out = f.paced_for(2);
    assert_eq!(count(&out, PRESSED), 0, "{:?}", texts(&out));
    f.fake.set_button(PadButton::North, true);
    let out = f.paced_for(3);
    assert_eq!(count(&out, PRESSED), 1, "{:?}", texts(&out));
    f.fake.set_button(PadButton::North, false);
    let out = f.paced_for(3);
    assert_eq!(count(&out, PRESSED), 0);
    f.bench_on();
    // Il motore dei gesti osserva dal giro dell'attivazione: si preme dopo.
    f.paced_until("attivato", |s| s.activation.is_some());
    f.paced_for(5);
    f.fake.set_button(PadButton::South, true);
    let out = f.paced_until("tenuta in corso", |s| {
        s.progress.iter().any(|p| p.fraction > 0.2)
    });
    let shown = f.status().progress.first().map(|p| p.fraction);
    let held = texts(&out).into_iter().find(|t| t.starts_with(HELD));
    assert!(held.is_some(), "{shown:?}: {:?}", texts(&out));
    f.fake.set_button(PadButton::South, false);
    f.paced_until("tenuta finita", |s| s.progress.is_empty());
    assert_eq!(f.status().last_gesture, None);
    vehicle.stop();
}

/// Un pulsante già giù quando il joypad si attiva al banco è ignorato fino al rilascio: la
/// scheda «Pulsanti» lo dice con la parola e la frase «premuto, ignorato: rilascia e
/// ripremi» dallo stato del runtime, e al rilascio la frase sparisce.
#[test]
fn a_button_down_at_activation_says_release_and_press_again() {
    use crate::pages::joypad::buttons::{IGNORED, RELEASE_AGAIN};
    use gc_core::pilot::PadButton;
    let (run, vehicle) = simulator();
    let mut f = Flow::with_run(run, PadStore::in_memory());
    f.paced_until("scheda disarmata", |s| s.armed == Some(false));
    f.run.click("Pulsanti");
    f.fake.set_button(PadButton::South, true);
    f.paced_for(3);
    f.bench_on();
    f.paced_until("ignorato", |s| s.muted == vec![PadButton::South]);
    let out = f.paced_for(2);
    assert_eq!(count(&out, IGNORED), 1, "{:?}", texts(&out));
    let phrase = format!("A · {RELEASE_AGAIN}");
    assert!(texts(&out).contains(&phrase), "{:?}", texts(&out));
    f.fake.set_button(PadButton::South, false);
    f.paced_until("rilasciato", |s| s.muted.is_empty());
    let out = f.paced_for(2);
    assert_eq!(count(&out, IGNORED), 0);
    assert!(!texts(&out).iter().any(|t| t.contains(RELEASE_AGAIN)));
    assert_eq!(f.status().last_gesture, None);
    vehicle.stop();
}

/// Un gesto cambiato sul simulatore: Loiter sul Touchpad si applica e la prova al banco
/// resta valida; «Arma / disarma» su una combinazione nuova la invalida, detto prima del
/// sì; «Spegni i motori» su un pulsante solo ha il motivo del nucleo e nessuna bozza.
#[test]
fn a_remap_on_the_simulator_keeps_or_voids_the_bench_as_said() {
    use crate::pages::joypad::buttons::{choices, Capture, BENCH_STAYS, BENCH_WILL_REDO};
    use gc_core::pilot::{Action, FlightMode, Gesture, GestureKind, PadButton};
    let (run, vehicle) = simulator();
    let mut store = PadStore::in_memory();
    store.save(&passed_config()).expect("salvata");
    let mut f = Flow::with_run(run, store);
    f.paced_until("prova valida, scheda disarmata", |s| {
        s.bench_valid == Some(true) && s.armed == Some(false)
    });
    f.run.click("Pulsanti");
    f.paced_for(2);
    let loiter = Action::Mode(FlightMode::Loiter);
    f.remap(&loiter, &[PadButton::Touchpad], Some(GestureKind::Press));
    f.apply_buttons(BENCH_STAYS);
    let saved = f.run.app.joypad.pilot.config().expect("configurazione");
    assert!(saved
        .buttons
        .bindings
        .iter()
        .any(|b| b.action == loiter && b.gesture == Gesture::Press(PadButton::Touchpad)));
    f.paced_for(5);
    assert_eq!(f.status().bench_valid, Some(true));

    let out = f.remap(&Action::Kill, &[PadButton::DpadRight], None);
    let why = choices(&Action::Kill, Capture::One(PadButton::DpadRight)).expect_err("no");
    assert!(shows(&out, &why), "{:?}", texts(&out));
    f.run.click(crate::pages::joypad::buttons::CANCEL);

    f.remap(
        &Action::ArmDisarm,
        &[PadButton::LeftStick, PadButton::RightStick],
        Some(GestureKind::Combo),
    );
    f.apply_buttons(BENCH_WILL_REDO);
    f.paced_until("prova da rifare", |s| s.bench_valid == Some(false));
    vehicle.stop();
}

/// Lavoro B (08/12/2026): col simulatore interno, collegato con «Collega», il joypad scelto
/// si attiva per il volo da solo, a scheda disarmata, con lo stesso intento del pulsante.
/// Disattivato a mano non si riattiva. Visto fallire senza `sim_flight`: l'attivazione
/// restava `None` fino alla scadenza.
#[test]
fn the_simulator_activates_the_pad_for_flight_once() {
    let run = super::frames::simulating(ThemeKind::Dark, TALL, 1.0, crate::pages::joypad::ID);
    let mut f = Flow::with_run(run, PadStore::in_memory());
    f.paced_until("attivato per il volo da solo", |s| {
        s.activation == Some(Activation::Flight)
    });
    assert_eq!(f.status().armed, Some(false));
    f.run.app.joypad.pilot.send(Intent::Deactivate);
    f.paced_until("disattivato a mano", |s| s.activation.is_none());
    f.paced_for(50);
    assert_eq!(f.status().activation, None, "non si riattiva da solo");
}

/// Il disarmo dal joypad dopo un atterraggio morbido nell'addestramento (09/12/2026, dal
/// registro del simulatore): con il drone posato e la levetta del gas tornata al centro
/// (l'atterraggio di precisione) la scheda simulata non dava mai `land_complete`, rifiutava
/// il disarmo da GCS (come ArduCopter in volo) e non disarmava da sola; solo «Atterra»
/// disarmava. Ora il gas va al minimo come sulla scheda, il rilevatore conta e «Arma /
/// disarma» tenuto dal joypad disarma.
#[test]
fn the_pad_disarms_after_a_soft_landing_with_the_stick_back_to_centre() {
    use gc_core::pilot::PadButton::{LeftShoulder, RightShoulder};
    use gc_core::pilot::{CommandResult, VehicleCommand};
    let (run, vehicle) = simulator();
    vehicle.set_sticks_flight(true);
    vehicle.set_world(Some(gc_core::training::world_in(
        gc_core::training::Environment::Garden,
        gc_core::training::ExerciseId::PrecisionLanding,
    )));
    assert!(vehicle.place_on_pad());
    let mut store = PadStore::in_memory();
    store.save(&passed_config()).expect("salvata");
    let mut f = Flow::with_run(run, store);
    f.paced_until("prova valida, scheda disarmata", |s| {
        s.bench_valid == Some(true) && s.armed == Some(false)
    });
    f.run
        .app
        .joypad
        .pilot
        .send(Intent::Activate(Activation::Flight, None));
    f.paced_until("attivato", |s| s.activation == Some(Activation::Flight));
    f.paced_for(5);
    let gesture = |f: &mut Flow, what: &str, want: Option<bool>| {
        f.fake.set_button(LeftShoulder, true);
        f.fake.set_button(RightShoulder, true);
        f.paced_until(what, |s| s.armed == want);
        f.fake.set_button(LeftShoulder, false);
        f.fake.set_button(RightShoulder, false);
    };
    gesture(&mut f, "armata dal gesto", Some(true));
    // Su a 1 m e più, poi giù piano fino all'appoggio.
    let alt_mm = |f: &Flow| {
        f.run
            .app
            .gcs
            .read(|g| g.vehicle.flight.position.map(|p| p.relative_alt_mm))
    };
    f.fake.set_axis(PadAxis::LeftY, -1.0);
    f.paced_until("in volo", |_| vehicle.copter().flying);
    let deadline = f.now() + LONG;
    while alt_mm(&f).is_none_or(|a| a < 1000) {
        f.paced();
        assert!(f.now() < deadline, "non sale: {:?}", alt_mm(&f));
    }
    f.fake.set_axis(PadAxis::LeftY, 0.35);
    let deadline = f.now() + LONG + LONG;
    while alt_mm(&f).is_none_or(|a| a > 0) {
        f.paced();
        assert!(f.now() < deadline, "non tocca: {:?}", alt_mm(&f));
    }
    // Posato: la levetta torna al centro prima che il rilevatore finisca di contare.
    f.fake.set_axis(PadAxis::LeftY, 0.0);
    assert!(vehicle.copter().flying, "il rilevatore conta ancora");
    f.paced_until("atterrato con la levetta al centro", |_| {
        !vehicle.copter().flying
    });
    assert!(
        vehicle.copter().armed,
        "ancora armato: il disarmo è del pilota"
    );
    gesture(&mut f, "disarmata dal gesto", Some(false));
    let last = f.status().commands.last().cloned().expect("comandi");
    assert_eq!(last.cmd, VehicleCommand::Disarm);
    assert_eq!(last.result, Some(CommandResult::Accepted));
    vehicle.stop();
}

/// L'allarme con il joypad scollegato a scheda disarmata (09/12/2026, dal banco): attivato
/// per la prova o per il volo, con la scheda collegata e disarmata, scollegare il joypad
/// non lascia un allarme che suona.
#[test]
fn unplugging_the_pad_with_the_board_disarmed_does_not_alarm() {
    for activation in [Activation::Bench, Activation::Flight] {
        let (run, vehicle) = simulator();
        let mut store = PadStore::in_memory();
        store.save(&passed_config()).expect("salvata");
        let mut f = Flow::with_run(run, store);
        f.paced_until("prova valida, scheda disarmata", |s| {
            s.bench_valid == Some(true) && s.armed == Some(false)
        });
        if activation == Activation::Bench {
            f.run.app.joypad.pilot.send(Intent::ConfirmPropsOff(true));
        }
        f.run
            .app
            .joypad
            .pilot
            .send(Intent::Activate(activation, None));
        f.paced_until("attivato", |s| s.activation == Some(activation));
        f.paced_for(10);
        f.fake.set_connected(false);
        for _ in 0..300 {
            f.paced();
            let s = f.status();
            let bad: Vec<String> = crate::banner::banners(&s, None, "")
                .into_iter()
                .filter(|m| m.tone == crate::banner::BannerTone::Bad)
                .map(|m| format!("{}: {}", m.title, m.detail))
                .collect();
            assert!(bad.is_empty(), "{activation:?}, {:?}: {bad:?}", s.health);
        }
        vehicle.stop();
    }
}
