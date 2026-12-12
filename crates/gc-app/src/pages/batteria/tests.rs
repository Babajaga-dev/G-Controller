use std::collections::{BTreeSet, HashMap};
use std::time::{Duration, Instant, SystemTime};

use eframe::egui::style::ScrollStyle;
use eframe::egui::{self, Event, Modifiers, PointerButton, Pos2, RawInput, Rect, Vec2};
use gc_core::calc::battery::{AverageError, Mean};
use gc_core::calib::RebootTrack;
use gc_core::checks::Doubt;
use gc_core::link::{BoardIdentity, BoardUid, Gcs};
use gc_core::params::meta::MetaDb;
use gc_core::profile::Profile;
use gc_core::vehicle::Battery;
use mavlink::dialects::ardupilotmega::MavParamType;

use super::tare::Point;
use super::*;
use crate::calib_ui::BoardState;
use crate::config_ui::ParamRow;
use crate::testkit::{self, Drawn, SIZES};
use crate::theme::{tokens, ThemeKind};

/// I parametri della scheda per le prove: i moltiplicatori della scheda vera
/// (rapporto del 01/12) e le soglie del profilo, tutte diverse dai consigliati.
fn board() -> HashMap<String, f32> {
    [
        ("BATT_VOLT_MULT", 15.7),
        ("BATT_VLT_OFFSET", 0.0),
        ("BATT_AMP_PERVLT", 27.32),
        ("BATT_AMP_OFFSET", 0.0),
        ("BATT_MONITOR", 3.0),
        ("BATT_CAPACITY", 0.0),
        ("BATT_ARM_VOLT", 0.0),
        ("BATT_LOW_VOLT", 10.0),
        ("BATT_CRT_VOLT", 9.0),
        ("BATT_FS_LOW_ACT", 0.0),
        ("BATT_FS_CRT_ACT", 0.0),
        ("MOT_BAT_VOLT_MAX", 0.0),
        ("MOT_BAT_VOLT_MIN", 0.0),
    ]
    .iter()
    .map(|(n, v)| (n.to_string(), *v))
    .collect()
}

/// Un messaggio di BATTERY_STATUS arrivato a `t0 + ms`.
fn message(t0: Instant, ms: u64, volt: f32, amps: Option<f32>) -> Battery {
    let at = t0 + Duration::from_millis(ms);
    Battery {
        volt,
        current_a: amps,
        consumed_mah: amps.map(|_| 120.0),
        remaining_pct: None,
        volt_at: at,
        current_at: amps.map(|_| at),
    }
}

fn inputs<'a>(params: &'a dyn ParamLookup, battery: Option<Battery>, now: Instant) -> Inputs<'a> {
    Inputs {
        connected: true,
        battery,
        params,
        now,
    }
}

/// Una pagina che ha visto `volt` (e `amps`) per 5,5 s, un messaggio ogni
/// 500 ms, con il tempo virtuale: dà la pagina, l'ultimo messaggio e l'istante
/// del suo arrivo.
fn watched(
    params: &dyn ParamLookup,
    t0: Instant,
    volt: f32,
    amps: Option<f32>,
) -> (Batteria, Battery, Instant) {
    let mut page = Batteria::default();
    let mut last = message(t0, 0, volt, amps);
    for i in 0..=11u64 {
        last = message(t0, i * 500, volt, amps);
        page.step(&inputs(
            params,
            Some(last),
            t0 + Duration::from_millis(i * 500),
        ));
    }
    let now = t0 + Duration::from_millis(5500);
    (page, last, now)
}

// ---- Il banco: una finestra, la scheda, il tempo di egui ----

fn button(pos: Pos2, pressed: bool) -> Event {
    Event::PointerButton {
        pos,
        button: PointerButton::Primary,
        pressed,
        modifiers: Modifiers::NONE,
    }
}

/// Dove sta la pagina: abbastanza alta da non scorrere.
const SCREEN: Vec2 = Vec2::new(1360.0, 4000.0);

struct Rig {
    ctx: egui::Context,
    gcs: Gcs,
    profile: Profile,
    window: eframe::Frame,
    pilot: gc_core::pilot::runtime::PilotHandle,
    time: f64,
}

impl Rig {
    fn new(kind: ThemeKind, ppp: f32) -> Rig {
        Rig {
            ctx: testkit::context(kind, ppp),
            gcs: Gcs::start(Box::new(|| {})),
            profile: Profile::embedded(),
            window: eframe::Frame::_new_kittest(),
            pilot: crate::banner::tests::stepped_pilot().0,
            time: 0.0,
        }
    }

    /// `f` con un `PageCx` di prova nel tema `kind`.
    fn with_cx<R>(&self, kind: ThemeKind, f: impl FnOnce(&mut PageCx) -> R) -> R {
        let t = tokens(kind);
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
        f(&mut cx)
    }

    /// Un giro della pagina con gli eventi `events`: quello che chiede e i
    /// testi disegnati. Il tema è sempre quello scuro: le prove di
    /// comportamento non ne dipendono, i due temi li fotografa la spazzata.
    fn frame(
        &mut self,
        page: &mut Batteria,
        inp: &Inputs,
        events: Vec<Event>,
    ) -> (Out, Vec<Drawn>) {
        self.time += 0.1;
        let input = RawInput {
            screen_rect: Some(Rect::from_min_size(Pos2::ZERO, SCREEN)),
            time: Some(self.time),
            events,
            ..Default::default()
        };
        let mut out = Out::default();
        let mut output = self.ctx.run_ui(input, |ui| {
            out = self.with_cx(ThemeKind::Dark, |cx| page.draw(ui, cx, inp));
        });
        output.textures_delta.clear();
        (out, testkit::shapes(&output.shapes).texts)
    }

    /// I testi di un giro senza eventi.
    fn texts(&mut self, page: &mut Batteria, inp: &Inputs) -> Vec<Drawn> {
        self.frame(page, inp, Vec::new()).1
    }

    /// Un clic sull'`n`-esimo testo uguale a `label` (il pulsante, cercato nei
    /// testi del giro prima). Dà quello che la pagina chiede al rilascio.
    fn click(&mut self, page: &mut Batteria, inp: &Inputs, label: &str, n: usize) -> Out {
        let texts = self.texts(page, inp);
        let at = texts
            .iter()
            .filter(|d| d.text == label)
            .nth(n)
            .unwrap_or_else(|| panic!("nessun pulsante «{label}» numero {n}"))
            .rect
            .center();
        self.frame(page, inp, vec![Event::PointerMoved(at)]);
        self.frame(page, inp, vec![button(at, true)]);
        self.frame(page, inp, vec![button(at, false)]).0
    }
}

/// Le righe dal vivo senza valore: «— · fonte».
fn dashed(texts: &[Drawn]) -> usize {
    texts
        .iter()
        .filter(|d| {
            d.text.starts_with("— · ")
                && (d.text.contains("BATTERY_STATUS") || d.text.contains("calcolata"))
        })
        .count()
}

fn has(texts: &[Drawn], part: &str) -> bool {
    texts.iter().any(|d| d.text.contains(part))
}

/// Come `has`, senza guardare le maiuscole: le pastiglie di stato sono in
/// maiuscolo («DIVERSO»).
fn has_ci(texts: &[Drawn], part: &str) -> bool {
    let part = part.to_lowercase();
    texts.iter().any(|d| d.text.to_lowercase().contains(&part))
}

// ---- La media riparte ----

#[test]
fn average_resets_when_the_multiplier_changes() {
    let t0 = Instant::now();
    let mut params = board();
    let (mut page, last, now) = watched(&params, t0, 11.9, Some(0.5));
    assert!(page.volt.mean(now).is_ok());
    assert!(page.amp.mean(now).is_ok());
    page.volt_point.taken = page.volt.mean(now).ok();
    page.amp_first.taken = page.amp.mean(now).ok();

    // La scheda ha un BATT_VOLT_MULT nuovo (riletto dopo la scrittura): la
    // media della tensione riparte e il punto preso non vale più; la corrente
    // non c'entra. Il messaggio di prima non rientra.
    params.insert("BATT_VOLT_MULT".into(), 15.9);
    page.step(&inputs(&params, Some(last), now));
    assert!(matches!(
        page.volt.mean(now),
        Err(AverageError::TooFew { have: 0, .. })
    ));
    assert!(page.volt_point.taken.is_none());
    assert!(page.amp.mean(now).is_ok());
    assert!(page.amp_first.taken.is_some());
    // I messaggi nuovi ricominciano la media.
    for i in 1..=11u64 {
        let at = 5500 + i * 500;
        page.step(&inputs(
            &params,
            Some(message(t0, at, 12.0, Some(0.5))),
            t0 + Duration::from_millis(at),
        ));
    }
    let later = t0 + Duration::from_millis(11_000);
    assert!(page.volt.mean(later).is_ok(), "{:?}", page.volt.mean(later));

    // Lo stesso per la corrente: un BATT_AMP_OFFSET nuovo.
    params.insert("BATT_AMP_OFFSET".into(), 0.02);
    page.step(&inputs(
        &params,
        Some(message(t0, 11_000, 12.0, Some(0.5))),
        later,
    ));
    assert!(page.amp.mean(later).is_err());
    assert!(page.amp_first.taken.is_none());
}

// ---- Dal vivo ----

#[test]
fn live_values_come_from_the_battery_with_the_cell_voltage() {
    let t0 = Instant::now();
    let params = board();
    let (mut page, last, now) = watched(&params, t0, 11.9, Some(0.5));
    let mut rig = Rig::new(ThemeKind::Dark, 1.0);
    let texts = rig.texts(&mut page, &inputs(&params, Some(last), now));
    assert!(has(&texts, "11,9 V · BATTERY_STATUS"), "{texts:#?}");
    // 11,9 V su 3 celle del profilo.
    assert!(has(&texts, "3,97 V · calcolata: tensione ÷ 3 celle"));
    assert!(has(&texts, "0,5 A · BATTERY_STATUS"));
    assert!(has(&texts, "120 mAh · BATTERY_STATUS"));
    // Il fatto sul sensore di corrente, e quello sui mAh.
    assert!(has(
        &texts,
        "Il sensore di corrente vede solo il ramo della FC"
    ));
    assert!(has(&texts, "Nessuna soglia sui mAh consumati"));
    assert!(!has(&texts, "Nessuna lettura recente"));
}

#[test]
fn stale_battery_shows_dash() {
    let t0 = Instant::now();
    let params = board();
    let (mut page, last, now) = watched(&params, t0, 11.9, Some(0.5));
    // Preso un punto mentre la lettura era viva, con il valore del multimetro.
    page.volt_point = Point {
        taken: page.volt.mean(now).ok(),
        meter: "12,02".to_string(),
    };
    let mut rig = Rig::new(ThemeKind::Dark, 1.0);
    // BATTERY_STATUS tace da più di 6 s.
    let silent = now + STALE_AFTER + Duration::from_secs(1);
    let inp = inputs(&params, Some(last), silent);
    page.step(&inp);
    let texts = rig.texts(&mut page, &inp);
    assert_eq!(dashed(&texts), 4, "tensione, per cella, corrente, consumo");
    assert!(has(&texts, "Nessuna lettura recente"));
    // Il ripiego su SYS_STATUS scade con BATTERY_STATUS: il testo dice tutti e due.
    assert!(has(&texts, "né BATTERY_STATUS né SYS_STATUS"));
    assert!(!has(&texts, "11,9 V"));
    // La taratura non propone: il punto preso non vale più e «Proponi» è spento.
    assert!(page.volt_point.taken.is_none());
    let out = rig.click(&mut page, &inp, "Proponi", 0);
    assert_eq!(out.propose, None);
    let out = rig.click(&mut page, &inp, "Proponi", 1);
    assert_eq!(out.propose, None);
    // Senza collegamento: lo stesso.
    let off = Inputs {
        connected: false,
        ..inputs(&params, Some(last), now)
    };
    assert_eq!(dashed(&rig.texts(&mut page, &off)), 4);
}

// ---- La taratura della tensione ----

#[test]
fn voltage_tare_proposes_the_multiplier() {
    let t0 = Instant::now();
    let params = board();
    // La scheda legge 11,90 V; il multimetro 12,02 V.
    let (mut page, last, now) = watched(&params, t0, 11.9, Some(0.5));
    let mut rig = Rig::new(ThemeKind::Dark, 1.0);
    let inp = inputs(&params, Some(last), now);
    // Senza il valore del multimetro, «Proponi» non fa niente.
    assert_eq!(rig.click(&mut page, &inp, "Proponi", 0).propose, None);
    let got = rig.click(&mut page, &inp, "Prendi la media", 0);
    assert_eq!(got, Out::default());
    let taken = page.volt_point.taken.expect("media presa");
    assert!((taken.value - 11.9).abs() < 0.001, "{taken:?}");
    // Ancora senza il valore del multimetro.
    assert_eq!(rig.click(&mut page, &inp, "Proponi", 0).propose, None);
    page.volt_point.meter = "12,02".to_string();
    let texts = rig.texts(&mut page, &inp);
    assert!(has(
        &texts,
        "BATT_VOLT_MULT nuovo = vecchio × multimetro ÷ scheda = 15,7 × 12,02 ÷ 11,9 = 15,858"
    ));
    let out = rig.click(&mut page, &inp, "Proponi", 0);
    let edits = out.propose.expect("proposta");
    assert_eq!(edits.len(), 1);
    assert_eq!(edits[0].0, "BATT_VOLT_MULT");
    assert!((edits[0].1 - 15.858).abs() < 0.001, "{edits:?}");
}

#[test]
fn the_meter_field_says_what_is_wrong_in_words() {
    let t0 = Instant::now();
    let params = board();
    let (mut page, last, now) = watched(&params, t0, 11.9, Some(0.5));
    let mut rig = Rig::new(ThemeKind::Dark, 1.0);
    let inp = inputs(&params, Some(last), now);
    page.volt_point = Point {
        taken: page.volt.mean(now).ok(),
        meter: "1202".to_string(),
    };
    let texts = rig.texts(&mut page, &inp);
    assert!(has(
        &texts,
        "1202 V è fuori dall'intervallo sensato, da 1 a 60 V"
    ));
    assert_eq!(rig.click(&mut page, &inp, "Proponi", 0).propose, None);
    // La virgola e il punto valgono uguale.
    for text in ["12,02", "12.02"] {
        page.volt_point.meter = text.to_string();
        let out = rig.click(&mut page, &inp, "Proponi", 0);
        assert!(out.propose.is_some(), "{text}");
    }
}

// ---- La taratura della corrente ----

#[test]
fn the_current_tare_with_the_fc_alone_is_refused_and_explained() {
    let t0 = Instant::now();
    let params = board();
    // La sola FC: la scheda legge 0,04 A (rapporto del 01/12).
    let (mut page, last, now) = watched(&params, t0, 11.9, Some(0.04));
    let mut rig = Rig::new(ThemeKind::Dark, 1.0);
    let inp = inputs(&params, Some(last), now);
    rig.click(&mut page, &inp, "Prendi la media", 1);
    assert!(page.amp_first.taken.is_some());
    page.amp_first.meter = "8".to_string();
    let texts = rig.texts(&mut page, &inp);
    assert!(has(
        &texts,
        "Non si può calcolare: la corrente letta dalla scheda è nulla"
    ));
    // Detto prima, a parole, perché succede e perché è giusto.
    assert!(has(&texts, "con la sola FC la scheda legge circa 0,04 A"));
    assert_eq!(rig.click(&mut page, &inp, "Proponi", 1).propose, None);
}

#[test]
fn one_point_changes_the_slope_and_two_points_the_offset_too() {
    let t0 = Instant::now();
    let params = board();
    let (mut page, last, now) = watched(&params, t0, 11.9, Some(7.95));
    let mut rig = Rig::new(ThemeKind::Dark, 1.0);
    let inp = inputs(&params, Some(last), now);
    rig.click(&mut page, &inp, "Prendi la media", 1);
    page.amp_first.meter = "8".to_string();
    let one = rig
        .click(&mut page, &inp, "Proponi", 1)
        .propose
        .expect("un punto");
    assert_eq!(one.len(), 1);
    assert_eq!(one[0].0, "BATT_AMP_PERVLT");
    assert!((one[0].1 - 27.32 * 8.0 / 7.95).abs() < 0.001, "{one:?}");
    // Il punto 2: la scheda legge 0,04 A con il multimetro a 0 (ora il punto 1).
    page.amp_first = Point {
        taken: Some(Mean {
            value: 0.04,
            spread: 0.0,
            samples: 10,
        }),
        meter: "0".to_string(),
    };
    rig.click(&mut page, &inp, "Prendi la media", 2);
    assert!(page.amp_second.taken.is_some());
    page.amp_second.meter = "8".to_string();
    let two = rig
        .click(&mut page, &inp, "Proponi", 1)
        .propose
        .expect("due punti");
    let names: Vec<&str> = two.iter().map(|(n, _)| n.as_str()).collect();
    assert_eq!(names, ["BATT_AMP_PERVLT", "BATT_AMP_OFFSET"]);
    // «Azzera» toglie il punto 2: torna a un punto.
    rig.click(&mut page, &inp, "Azzera", 2);
    assert!(page.amp_second.is_empty());
    let back = rig.click(&mut page, &inp, "Proponi", 1);
    assert_eq!(back.propose, None, "il punto 1 vale 0 A: lettura nulla");
}

// ---- Le soglie ----

#[test]
fn the_recommended_thresholds_are_proposed_with_the_cell_voltage_beside() {
    let t0 = Instant::now();
    let params = board();
    let (mut page, last, now) = watched(&params, t0, 11.9, Some(0.5));
    let mut rig = Rig::new(ThemeKind::Dark, 1.0);
    let inp = inputs(&params, Some(last), now);
    let texts = rig.texts(&mut page, &inp);
    // La soglia di batteria bassa: 10 V sono 3,33 V per cella, il consigliato
    // 10,5 V sono 3,5 V.
    assert!(
        has(&texts, "per cella: scheda 3,33 V, consigliato 3,5 V"),
        "{texts:#?}"
    );
    // BATT_ARM_VOLT a 0 è spenta.
    assert!(has(&texts, "per cella: scheda spenta, consigliato 3,77 V"));
    let out = rig.click(&mut page, &inp, "Proponi i consigliati", 0);
    let wanted = out.propose.expect("consigliati");
    let names: Vec<&str> = wanted.iter().map(|(n, _)| n.as_str()).collect();
    assert_eq!(
        names,
        [
            "BATT_MONITOR",
            "BATT_CAPACITY",
            "BATT_ARM_VOLT",
            "BATT_LOW_VOLT",
            "BATT_CRT_VOLT",
            "BATT_FS_LOW_ACT",
            "BATT_FS_CRT_ACT",
            "MOT_BAT_VOLT_MAX",
            "MOT_BAT_VOLT_MIN"
        ]
    );
    // Con la scheda già ai consigliati non c'è niente da proporre.
    let mut same = board();
    for (name, value) in &wanted {
        same.insert(name.clone(), *value);
    }
    let inp = inputs(&same, Some(last), now);
    assert_eq!(
        rig.click(&mut page, &inp, "Proponi i consigliati", 0)
            .propose,
        None
    );
}

#[test]
fn the_advice_is_advice_and_blocks_nothing() {
    let t0 = Instant::now();
    let mut params = board();
    // La soglia critica sopra la bassa: un consiglio.
    params.insert("BATT_CRT_VOLT".into(), 10.9);
    let (mut page, last, now) = watched(&params, t0, 11.9, Some(0.5));
    let mut rig = Rig::new(ThemeKind::Dark, 1.0);
    let inp = inputs(&params, Some(last), now);
    let texts = rig.texts(&mut page, &inp);
    let advice = gc_core::calc::battery::threshold_advice(&params, 3);
    assert!(!advice.is_empty());
    for a in &advice {
        assert!(has(&texts, a), "{a}");
    }
    // Il pulsante resta acceso.
    assert!(rig
        .click(&mut page, &inp, "Proponi i consigliati", 0)
        .propose
        .is_some());
}

// ---- La guardia dei clic ----

/// Un pulsante che si sposta sotto il puntatore fermo perché una riga sopra di
/// lui cambia altezza non prende il clic cominciato subito dopo; dopo
/// `CLICK_GUARD` sì. `before` e `after` portano la pagina nello stato di prima
/// e di dopo lo spostamento; `done` dice se il clic ha avuto effetto. Dà
/// (effetto del clic subito dopo lo spostamento, effetto dopo la guardia) e
/// controlla che il pulsante si sia spostato davvero.
fn click_after_move(
    label: &str,
    n: usize,
    before: impl Fn(&mut Batteria),
    after: impl Fn(&mut Batteria),
    done: impl Fn(&Batteria, &Out) -> bool,
) -> (bool, bool) {
    let t0 = Instant::now();
    let params = board();
    let build = || {
        let (mut page, last, now) = watched(&params, t0, 11.9, Some(7.95));
        before(&mut page);
        (page, last, now)
    };
    let at = |rig: &mut Rig, page: &mut Batteria, inp: &Inputs| {
        rig.texts(page, inp)
            .iter()
            .filter(|d| d.text == label)
            .nth(n)
            .map(|d| d.rect.center())
            .unwrap_or_else(|| panic!("nessun pulsante «{label}» numero {n}"))
    };
    // Dove sta il pulsante dopo lo spostamento, e dove stava prima.
    let (mut probe, last, now) = build();
    let inp = inputs(&params, Some(last), now);
    let mut rig = Rig::new(ThemeKind::Dark, 1.0);
    rig.texts(&mut probe, &inp);
    let old = at(&mut rig, &mut probe, &inp);
    after(&mut probe);
    rig.texts(&mut probe, &inp);
    let new = at(&mut rig, &mut probe, &inp);
    assert!(
        new.y > old.y + 4.0,
        "«{label}» non si è spostato: {old:?} {new:?}"
    );

    // Il puntatore è fermo nel posto nuovo, dove ancora non c'è il pulsante.
    let (mut page, last, now) = build();
    let inp = inputs(&params, Some(last), now);
    let mut rig = Rig::new(ThemeKind::Dark, 1.0);
    for _ in 0..3 {
        rig.texts(&mut page, &inp);
    }
    rig.frame(&mut page, &inp, vec![Event::PointerMoved(new)]);
    for _ in 0..3 {
        rig.texts(&mut page, &inp);
    }
    after(&mut page);
    rig.texts(&mut page, &inp);
    // Il pulsante è sotto il puntatore da un attimo: il clic non vale.
    rig.frame(&mut page, &inp, vec![button(new, true)]);
    let out = rig.frame(&mut page, &inp, vec![button(new, false)]).0;
    let early = done(&page, &out);
    // Passata la guardia sì.
    for _ in 0..5 {
        rig.texts(&mut page, &inp);
    }
    rig.frame(&mut page, &inp, vec![button(new, true)]);
    let out = rig.frame(&mut page, &inp, vec![button(new, false)]).0;
    (early, done(&page, &out))
}

fn mean_of(value: f32) -> Mean {
    Mean {
        value,
        spread: 0.031,
        samples: 10,
    }
}

#[test]
fn propose_moved_under_the_pointer_takes_no_early_click() {
    // Un multimetro che porta il moltiplicatore lontano dal vecchio fa
    // comparire il consiglio sopra «Proponi»: il pulsante scende.
    let (early, late) = click_after_move(
        "Proponi",
        0,
        |page| {
            page.volt_point = Point {
                taken: Some(mean_of(11.9)),
                meter: "12".to_string(),
            };
        },
        |page| page.volt_point.meter = "16".to_string(),
        |_, out| out.propose.is_some(),
    );
    assert!(!early, "preso nella guardia");
    assert!(late, "dopo la guardia il clic vale");
}

#[test]
fn take_moved_under_the_pointer_takes_no_early_click() {
    // Un errore nel campo del punto 1 sposta in giù i pulsanti del punto 2.
    let (early, late) = click_after_move(
        "Prendi la media",
        2,
        |_| {},
        |page| page.amp_first.meter = "abc".to_string(),
        |page, _| page.amp_second.taken.is_some(),
    );
    assert!(!early, "preso nella guardia");
    assert!(late, "dopo la guardia il clic vale");
}

#[test]
fn clear_moved_under_the_pointer_takes_no_early_click() {
    let (early, late) = click_after_move(
        "Azzera",
        2,
        |page| {
            page.amp_second = Point {
                taken: Some(mean_of(7.95)),
                meter: "8".to_string(),
            };
        },
        |page| page.amp_first.meter = "abc".to_string(),
        |page, _| page.amp_second.is_empty(),
    );
    assert!(!early, "preso nella guardia");
    assert!(late, "dopo la guardia il clic vale");
}

// ---- La consegna ai Parametri ----

#[test]
fn applying_keeps_the_proposal_and_hands_nothing_off_without_a_board() {
    // Il `Gcs` di prova non è collegato: nessun parametro è letto, quindi
    // `Proposer::propose` non consegna niente (mai una modifica contro una
    // scheda che non si conosce), ma la pagina tiene la proposta per il
    // pannello. La consegna con la scheda vera è nella prova col finto.
    let rig = Rig::new(ThemeKind::Dark, 1.0);
    let mut page = Batteria::default();
    let wanted = vec![("BATT_VOLT_MULT".to_string(), 15.858)];
    let (handoff, goto) = rig.with_cx(ThemeKind::Dark, |cx| {
        page.apply(
            cx,
            Out {
                propose: Some(wanted.clone()),
            },
        );
        (cx.handoff.take(), cx.goto.take())
    });
    assert_eq!(page.wanted, wanted);
    assert_eq!(handoff, None);
    assert_eq!(goto, None);
    // Senza richiesta non cambia niente.
    rig.with_cx(ThemeKind::Dark, |cx| page.apply(cx, Out::default()));
    assert_eq!(page.wanted, wanted);
}

// ---- Fotografie ----

/// Parametri di prova con i dubbi: i valori, i nomi in dubbio e «tutti letti».
#[derive(Clone)]
struct Lookup {
    values: HashMap<String, f32>,
    doubt: HashMap<String, Doubt>,
}

impl Lookup {
    fn of(values: &HashMap<String, f32>) -> Lookup {
        Lookup {
            values: values.clone(),
            doubt: HashMap::new(),
        }
    }

    fn with(mut self, name: &str, value: f32) -> Lookup {
        self.values.insert(name.to_string(), value);
        self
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
        true
    }
    fn doubt(&self, name: &str) -> Option<Doubt> {
        self.doubt.get(name).copied()
    }
}

/// I fatti che i pannelli leggono dal `Gcs` (di solito): i parametri della
/// scheda, il suo stato, la sua identità e i nomi che aspettano il riavvio.
/// Disegna i pannelli al posto di `FromGcs`.
struct Wired {
    params: Lookup,
    state: BoardState,
    board: Option<BoardIdentity>,
    due: BTreeSet<String>,
    /// I parametri con cui si è già proposto, per avere i valori di prima.
    primed: Option<Lookup>,
}

/// L'ora dei pannelli: fissa, non conta.
fn at() -> SystemTime {
    SystemTime::UNIX_EPOCH + Duration::from_secs(3600)
}

impl Show for Wired {
    fn rows(&mut self, ui: &mut Ui, cx: &PageCx, rows: &[ParamRow]) {
        config_ui::rows_view(ui, cx.tokens, cx.meta, &self.params, &self.due, rows);
    }

    fn proposal(
        &mut self,
        proposer: &mut Proposer,
        ui: &mut Ui,
        cx: &mut PageCx,
        from: &str,
        wanted: &[(String, f32)],
    ) {
        proposer.ui_with(
            ui,
            cx,
            from,
            wanted,
            &self.params,
            self.board,
            &self.state,
            at(),
        );
    }

    fn reboot(&mut self, ui: &mut Ui, cx: &PageCx, names: &[&str]) {
        let due: BTreeSet<String> = self
            .due
            .iter()
            .filter(|d| names.contains(&d.as_str()))
            .cloned()
            .collect();
        if !due.is_empty() {
            config_ui::reboot_view(
                ui,
                cx.tokens,
                cx.gcs,
                &due,
                &self.state,
                &RebootTrack::default(),
            );
        }
    }
}

fn identity(uid: u64) -> Option<BoardIdentity> {
    Some(BoardIdentity {
        system: 1,
        component: 1,
        uid: BoardUid::Known { uid, uid2: [0; 18] },
    })
}

/// Lo stato di una scheda collegata, con `armed` dall'HEARTBEAT.
fn ready(armed: Option<bool>) -> BoardState {
    BoardState {
        connected: true,
        identity_confirmed: true,
        heartbeat_age: Some(Duration::from_millis(100)),
        armed,
        writes_open: Some(false),
        props_removed: true,
        interlock: gc_core::calib::Interlock {
            pilot_stream: false,
            calib_busy: false,
        },
        mag_report: false,
    }
}

/// Un caso della spazzata: la pagina con quello che ha visto, i parametri su
/// cui si disegna e, se la pagina legge una scheda collegata, i suoi fatti.
struct Case {
    name: &'static str,
    page: Batteria,
    last: Battery,
    now: Instant,
    params: Lookup,
    wired: Option<Wired>,
}

/// I consigliati del pezzo, come «Proponi i consigliati».
fn recommended() -> Vec<(String, f32)> {
    let profile = Profile::embedded();
    profile
        .pieces
        .iter()
        .find(|p| p.id == PIECE)
        .map(|p| p.params.clone())
        .unwrap_or_default()
        .iter()
        .filter_map(|n| profile.recommended_for(n).map(|r| (n.clone(), r.value)))
        .collect()
}

/// I casi da fotografare: dal vivo con un calcolo pronto, scaduto con un punto
/// preso, l'errore della taratura, due punti; e, con la scheda collegata ai
/// pannelli dei fatti, i casi peggiori: valori diversi dai consigliati e una
/// proposta con differenze, più di cinque modifiche con il riavvio dovuto, il
/// drone armato e i consigli (`BATT_CRT_VOLT` 10,9), i valori di prima cambiati
/// altrove, tutto in dubbio.
fn cases(t0: Instant) -> Vec<Case> {
    let params = board();
    let plain = Lookup::of(&params);
    let (mut live, last, now) = watched(&plain, t0, 11.9, Some(0.5));
    live.volt_point = Point {
        taken: Some(mean_of(11.9)),
        meter: "12,02".into(),
    };
    live.amp_first = Point {
        taken: Some(mean_of(0.5)),
        meter: "0,5".into(),
    };
    let (mut stale, last_stale, now_stale) = watched(&plain, t0, 11.9, Some(0.5));
    stale.volt_point = Point {
        taken: Some(mean_of(11.9)),
        meter: "12,02".into(),
    };
    let silent = now_stale + STALE_AFTER + Duration::from_secs(2);
    let (mut error, last_error, now_error) = watched(&plain, t0, 11.9, Some(0.04));
    error.volt_point = Point {
        taken: Some(mean_of(0.2)),
        meter: "1202".into(),
    };
    error.amp_first = Point {
        taken: Some(mean_of(0.04)),
        meter: "8".into(),
    };
    let (mut two, last_two, now_two) = watched(&plain, t0, 11.9, Some(7.95));
    two.volt_point = Point {
        taken: Some(mean_of(8.0)),
        meter: "12,02".into(),
    };
    two.amp_first = Point {
        taken: Some(mean_of(0.04)),
        meter: "0".into(),
    };
    two.amp_second = Point {
        taken: Some(mean_of(7.95)),
        meter: "12".into(),
    };
    let mut cases = vec![
        Case {
            name: "dal vivo",
            page: live,
            last,
            now,
            params: plain.clone(),
            wired: None,
        },
        Case {
            name: "scaduto",
            page: stale,
            last: last_stale,
            now: silent,
            params: plain.clone(),
            wired: None,
        },
        Case {
            name: "errore",
            page: error,
            last: last_error,
            now: now_error,
            params: plain.clone(),
            wired: None,
        },
        Case {
            name: "due punti",
            page: two,
            last: last_two,
            now: now_two,
            params: plain.clone(),
            wired: None,
        },
    ];

    // Con la scheda collegata: `params` sono i parametri della scheda, letti
    // sia dalla pagina sia dai pannelli.
    let mut wired = |name: &'static str,
                     params: Lookup,
                     wanted: Vec<(String, f32)>,
                     state: BoardState,
                     board: Option<BoardIdentity>,
                     due: &[&str],
                     primed: Option<Lookup>| {
        let (mut page, last, now) = watched(&params, t0, 11.9, Some(0.5));
        page.wanted = wanted;
        cases.push(Case {
            name,
            page,
            last,
            now,
            params: params.clone(),
            wired: Some(Wired {
                params,
                state,
                board,
                due: due.iter().map(|n| n.to_string()).collect(),
                primed,
            }),
        });
    };
    let volt = vec![("BATT_VOLT_MULT".to_string(), 15.858)];
    wired(
        "collegata, differenze",
        plain.clone(),
        volt,
        ready(Some(false)),
        identity(7),
        &[],
        None,
    );
    // Più di cinque modifiche, soglie fuori ordine (i consigli), il riavvio
    // dovuto per due nomi, il drone armato.
    let out_of_order = plain.clone().with("BATT_CRT_VOLT", 10.9);
    wired(
        "collegata, più di cinque modifiche, consigli, riavvio, armata",
        out_of_order.clone(),
        recommended(),
        ready(Some(true)),
        identity(7),
        &["BATT_MONITOR", "BATT_CAPACITY"],
        None,
    );
    // Si è già proposto con i parametri di prima, e altrove due valori sono
    // cambiati: restano i valori di prima.
    let elsewhere = plain
        .clone()
        .with("BATT_LOW_VOLT", 11.0)
        .with("BATT_VOLT_MULT", 15.2);
    wired(
        "collegata, valori di prima cambiati altrove, armata",
        elsewhere,
        recommended(),
        ready(Some(true)),
        identity(7),
        &["BATT_MONITOR"],
        Some(plain.clone()),
    );
    // Tutto in dubbio, senza HEARTBEAT.
    let mut doubtful = plain.clone();
    for name in Batteria::names(&Profile::embedded()) {
        doubtful = doubtful.doubting(&name, Doubt::Uncertain);
    }
    let silent_board = BoardState {
        heartbeat_age: None,
        armed: None,
        ..ready(None)
    };
    wired(
        "collegata, tutto in dubbio, senza armato",
        doubtful,
        recommended(),
        silent_board,
        None,
        &[],
        Some(plain),
    );
    cases
}

/// Un frame della pagina con `case`: i pannelli dei fatti leggono quelli del
/// caso (o, senza, la scheda ferma del banco, mai collegata).
fn draw_case(
    rig: &Rig,
    kind: ThemeKind,
    size: Vec2,
    scroll: ScrollStyle,
    case: &mut Case,
) -> testkit::Shot {
    let inp = inputs(&case.params, Some(case.last), case.now);
    if let Some(w) = case.wired.as_ref().filter(|w| w.primed.is_some()) {
        // Si è già proposto con i parametri `primed`: restano i valori di prima.
        let before = w.primed.clone().unwrap_or_else(|| w.params.clone());
        let wanted = case.page.wanted.clone();
        rig.with_cx(kind, |cx| {
            case.page
                .proposer
                .propose_with(cx, FROM, &wanted, &before, w.board, at());
        });
    }
    testkit::draw(&rig.ctx, size, scroll, |ui| {
        rig.with_cx(kind, |cx| match &mut case.wired {
            Some(w) => {
                case.page.body_with(ui, cx, &inp, w);
            }
            None => {
                case.page.draw(ui, cx, &inp);
            }
        });
    })
}

/// Ogni caso alle finestre, ai temi e alle scale dati, con le regole di
/// `testkit::check`; la pagina è alta quanto serve.
fn sweep(kinds: &[ThemeKind], scales: &[f32], sizes: &[Vec2]) {
    let t0 = Instant::now();
    for &kind in kinds {
        for &ppp in scales {
            let rig = Rig::new(kind, ppp);
            for &size in sizes {
                for mut c in cases(t0) {
                    let shot = draw_case(&rig, kind, size, ScrollStyle::solid(), &mut c);
                    testkit::check(&shot, &testkit::case(size, kind, ppp, c.name));
                }
            }
        }
    }
}

/// Ogni caso alla finestra minima, nel tema chiaro al 100 %. La spazzata
/// completa è `batteria_fits_everywhere`.
#[test]
fn batteria_fits() {
    sweep(&[ThemeKind::Light], &[1.0], &SIZES[..1]);
}

#[test]
#[ignore = "spazzata completa: la lancia il coordinatore all'unione"]
fn batteria_fits_everywhere() {
    sweep(
        &[ThemeKind::Dark, ThemeKind::Light],
        &testkit::SCALES,
        &SIZES,
    );
}

/// La spazzata non vale se i casi peggiori non arrivano a schermo: ogni caso
/// con la scheda collegata mostra i suoi pannelli pieni. Le pastiglie sono in
/// maiuscolo (`has_ci`); il valore della riga dell'armato («Armato») si cerca
/// con le maiuscole, perché la sua etichetta dice «Drone disarmato».
#[test]
fn the_worst_cases_really_reach_the_page() {
    let t0 = Instant::now();
    let rig = Rig::new(ThemeKind::Dark, 1.0);
    let seen = |name: &str| -> Vec<Drawn> {
        let mut c = cases(t0)
            .into_iter()
            .find(|c| c.name.starts_with(name))
            .unwrap_or_else(|| panic!("nessun caso «{name}»"));
        draw_case(
            &rig,
            ThemeKind::Dark,
            SIZES[1],
            ScrollStyle::solid(),
            &mut c,
        )
        .texts
    };

    // Valori della scheda diversi dai consigliati, con il valore per cella.
    let diff = seen("collegata, differenze");
    assert!(has_ci(&diff, "Da cambiare: valore della scheda → proposto"));
    assert!(has_ci(&diff, "Diverso"));
    assert!(has_ci(&diff, "per cella: scheda 3,33 V, consigliato 3,5 V"));
    assert!(has(&diff, "Disarmato"));
    assert!(!has_ci(&diff, "Serve il riavvio"));

    // Più di cinque modifiche, i consigli, il riavvio dovuto, l'armato.
    let many = seen("collegata, più di cinque");
    assert!(has_ci(&many, "Più di 5 modifiche"));
    assert!(has(&many, "Armato"));
    assert!(has_ci(&many, "da armato la scrittura sarà rifiutata"));
    assert!(has_ci(&many, "Serve il riavvio"));
    assert!(has_ci(&many, "BATT_CAPACITY, BATT_MONITOR"));
    let mut sorted = board();
    sorted.insert("BATT_CRT_VOLT".to_string(), 10.9);
    let advice = gc_core::calc::battery::threshold_advice(&sorted, 3);
    assert!(!advice.is_empty());
    for a in &advice {
        assert!(has_ci(&many, a), "{a}");
    }

    // I valori di prima, con un nome cambiato altrove.
    let before = seen("collegata, valori di prima");
    assert!(has_ci(&before, "Riproponi i valori di prima"));
    assert!(has_ci(&before, "Ultima proposta mandata ai Parametri"));
    assert!(has_ci(&before, "Cambiati altrove"));
    assert!(has(&before, "Armato"));

    // Tutto in dubbio, senza armato.
    let none = seen("collegata, tutto in dubbio");
    assert!(has_ci(&none, "In dubbio"));
    assert!(has_ci(&none, "Fermi, non si propongono"));
    assert!(!has(&none, "Armato") && !has(&none, "Disarmato"));
}

// ---- Dal finto vero ----

/// Un giro della pagina con la scheda vera: legge lo stato condiviso e fa
/// avanzare la media con l'istante di adesso.
fn spin(rig: &Rig, page: &mut Batteria, names: &[String]) -> Snapshot {
    let snap = rig.gcs.read(|s| Snapshot::read(s, names));
    let inp = Inputs {
        connected: snap.connected,
        battery: snap.battery,
        params: &snap.params,
        now: Instant::now(),
    };
    page.step(&inp);
    snap
}

/// Gira finché `done` è vero, con un limite largo (la media di 5 s è quella
/// vera del finto, e sotto carico corre più piano).
fn spin_until(
    rig: &Rig,
    page: &mut Batteria,
    names: &[String],
    what: &str,
    mut done: impl FnMut(&Batteria, &Snapshot) -> bool,
) -> Snapshot {
    let deadline = Instant::now() + Duration::from_secs(120);
    loop {
        let snap = spin(rig, page, names);
        if done(page, &snap) {
            return snap;
        }
        assert!(Instant::now() < deadline, "scaduto: {what}");
        std::thread::sleep(Duration::from_millis(20));
    }
}

/// La pagina con il finto del banco: la tensione vera è 12,0 V ma la scheda
/// legge con il moltiplicatore di fabbrica; la taratura guidata propone il
/// moltiplicatore vero, e dopo la scrittura la media riparte e legge 12,0 V.
#[test]
#[ignore = "worker e finto veri, circa 17 s: la lancia il coordinatore all'unione"]
fn the_guided_tare_brings_the_reading_to_the_true_value() {
    use gc_core::link::Command;
    use gc_core::sim::{bench_params, FakeVehicle, TRUE_AMPS, TRUE_VOLT, TRUE_VOLT_MULT};
    use gc_core::transport::Endpoint;

    let listen = std::net::UdpSocket::bind("127.0.0.1:0")
        .and_then(|s| s.local_addr())
        .expect("porta libera");
    let _fake = FakeVehicle::with_setup(listen, bench_params(), |v| {
        v.set_true_battery(TRUE_VOLT, TRUE_AMPS);
    });
    let mut rig = Rig::new(ThemeKind::Dark, 1.0);
    rig.gcs.send(Command::Connect(Endpoint::Udp { listen }));
    let names = rig.with_cx(ThemeKind::Dark, |cx| Batteria::names(cx.profile));
    let mut page = Batteria::default();

    // La media di 5 s pronta, con i parametri scaricati.
    spin_until(
        &rig,
        &mut page,
        &names,
        "la media di tensione",
        |page, snap| {
            snap.connected && snap.params.all_read() && page.volt.mean(Instant::now()).is_ok()
        },
    );
    // Prendere la media e scrivere il valore del multimetro (il vero: 12,0 V).
    let now = Instant::now();
    page.volt_point = Point {
        taken: page.volt.mean(now).ok(),
        meter: "12".to_string(),
    };
    let snap = spin(&rig, &mut page, &names);
    let old = snap.params.value("BATT_VOLT_MULT").expect("moltiplicatore");
    let inp = Inputs {
        connected: snap.connected,
        battery: snap.battery,
        params: &snap.params,
        now: Instant::now(),
    };
    let out = rig.click(&mut page, &inp, "Proponi", 0);
    // Dalla proposta ai Parametri: la consegna con il moltiplicatore vero.
    let (handoff, goto) = rig.with_cx(ThemeKind::Dark, |cx| {
        page.apply(cx, out);
        (cx.handoff.take(), cx.goto.take())
    });
    assert_eq!(goto.as_deref(), Some("parametri"));
    let Some(crate::pages::Handoff::Edits { from, values }) = handoff else {
        panic!("nessuna consegna ai Parametri");
    };
    assert_eq!(from, "Batteria");
    assert_eq!(values.len(), 1);
    let (name, new) = (values[0].0.clone(), values[0].1);
    assert_eq!(name, "BATT_VOLT_MULT");
    assert!(
        (new - TRUE_VOLT_MULT).abs() < 0.05,
        "{new} contro il vero {TRUE_VOLT_MULT} (vecchio {old})"
    );

    // La scrittura (la fanno i Parametri): la media riparte e legge il vero.
    let mut last_send = None::<Instant>;
    spin_until(&rig, &mut page, &names, "la scrittura", |_, snap| {
        if snap
            .params
            .value(&name)
            .is_some_and(|v| (v - new).abs() < 0.0001)
        {
            return true;
        }
        if last_send.is_none_or(|at| at.elapsed() > Duration::from_secs(2)) {
            rig.gcs.send(Command::SetParam {
                name: name.clone(),
                value: new,
            });
            last_send = Some(Instant::now());
        }
        false
    });
    assert!(
        page.volt_point.taken.is_none(),
        "il punto di prima non vale più"
    );
    spin_until(
        &rig,
        &mut page,
        &names,
        "la media dopo la taratura",
        |page, _| page.volt.mean(Instant::now()).is_ok(),
    );
    let mean = page.volt.mean(Instant::now()).expect("media");
    assert!(
        (mean.value - TRUE_VOLT).abs() < 0.03,
        "la scheda legge {} V dopo la taratura, il vero è {TRUE_VOLT} V",
        mean.value
    );
}
