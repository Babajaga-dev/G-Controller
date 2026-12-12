use std::sync::Arc;
use std::time::{Duration, Instant};

use eframe::egui;
use gc_core::pilot::fake::{fake_pad, FAKE_GUID};
use gc_core::pilot::input::stepped_reader;
use gc_core::pilot::safety::SafetyState;
use gc_core::pilot::{PadBus, PadHealth};

use super::guide::{BLOCK_ACTIVE, BLOCK_ARMED};
use super::*;
use crate::banner::tests::quiet;
use crate::pages::joypad::flight::tests::alive;
use crate::pages::joypad::ui::Tab;
use crate::testkit::{self, SIZES};
use crate::theme::{self, ThemeKind};

fn pad(now: Instant) -> Seen {
    Seen {
        now,
        present: true,
        gone_at: None,
        touched: false,
        name: Some("Pro Controller".into()),
        bus: Some(PadBus::Wireless),
        blocked: None,
    }
}

/// Le guide da disegnare: ogni passo, più le misure in corso e la domanda aperta.
fn guides(t0: Instant) -> Vec<(&'static str, Guide, Seen)> {
    let mut out = Vec::new();
    let mut g = Guide::new();
    for step in Step::ALL {
        while g.step() != step {
            g.skip();
        }
        out.push((step_name(step), g.clone(), pad(t0)));
    }
    let mut idle = out[2].1.clone();
    idle.tick(&pad(t0));
    idle.tick(&Seen {
        touched: true,
        ..pad(t0 + Duration::from_secs(5))
    });
    out.push((
        "da fermo in corso",
        idle,
        pad(t0 + Duration::from_secs(800)),
    ));
    let mut rumble = out[5].1.clone();
    rumble.choose_period(15);
    rumble.tick(&pad(t0));
    let mut asked = rumble.clone();
    out.push((
        "vibrazione in corso",
        rumble,
        pad(t0 + Duration::from_secs(40)),
    ));
    asked.tick(&Seen {
        present: false,
        gone_at: Some(t0 + Duration::from_secs(700)),
        ..pad(t0 + Duration::from_secs(700))
    });
    out.push(("la senti in mano?", asked, pad(t0)));
    out.push((
        "ferma, scheda armata",
        out[2].1.clone(),
        Seen {
            blocked: Some(BLOCK_ACTIVE),
            bus: Some(PadBus::Wired),
            ..pad(t0)
        },
    ));
    out
}

/// Ogni passo alle due finestre, nei due temi: nessun testo tagliato o sovrapposto.
#[test]
fn every_step_fits_both_windows_and_themes() {
    let t0 = Instant::now();
    for kind in [ThemeKind::Dark, ThemeKind::Light] {
        let t = theme::tokens(kind);
        let ctx = testkit::context(kind, 1.0);
        for size in SIZES {
            for (name, g, s) in guides(t0) {
                let mut tab = SleepTab {
                    guide: g,
                    saved: None,
                };
                let case = testkit::case(size, kind, 1.0, name);
                let shot = testkit::draw(&ctx, size, egui::style::ScrollStyle::solid(), |ui| {
                    let options: Vec<(Option<Icon>, &str)> =
                        Tab::ALL.iter().map(|x| (None, x.label())).collect();
                    widgets::segmented(ui, &t, &options, 6, true);
                    ui.add_space(PANEL_GAP);
                    tab.draw(ui, &t, &s);
                });
                testkit::check(&shot, &case);
            }
        }
    }
}

/// La guida legge dallo stato del pilota il joypad, i tocchi e i blocchi.
#[test]
fn seen_reads_the_pilot_status() {
    let now = Instant::now();
    let mut s = alive(gc_core::pilot::PadBattery::Unknown);
    s.state = SafetyState::Off;
    let x = seen(&s, now);
    assert!(x.present && !x.touched);
    assert_eq!(x.blocked, None);
    assert_eq!(x.bus, Some(PadBus::Wireless));
    if let Some(snap) = s.snapshot.as_mut() {
        snap.axes[0] = 0.5;
    }
    assert!(seen(&s, now).touched);
    s.armed = Some(true);
    assert_eq!(seen(&s, now).blocked, Some(BLOCK_ARMED));
    s.armed = Some(false);
    s.state = SafetyState::Ready;
    assert_eq!(seen(&s, now).blocked, Some(BLOCK_ACTIVE));
    s.health = PadHealth::Disconnected;
    assert!(!seen(&s, now).present);
    assert!(!seen(&quiet(), now).present);
}

/// Il giro chiede la micro-vibrazione al lettore solo nel passo della vibrazione: la
/// conta il joypad finto, dietro il lettore a passi.
#[test]
fn the_tab_rumbles_through_the_reader_only_in_its_step() {
    let t0 = Instant::now();
    let slot = PadSlot::new();
    let (factory, fake) = fake_pad();
    let mut reader =
        stepped_reader(factory, Arc::clone(&slot)).unwrap_or_else(|| panic!("joypad finto"));
    slot.select(Some(FAKE_GUID.into()));
    reader.turn_at(t0);
    let mut s = alive(gc_core::pilot::PadBattery::Unknown);
    s.state = SafetyState::Off;
    let mut tab = SleepTab::new();
    let mut sec = 0;
    let mut run = |tab: &mut SleepTab, secs: u64, sec: &mut u64| {
        for _ in 0..secs {
            *sec += 1;
            let now = t0 + Duration::from_secs(*sec);
            tab.watch(&s, &slot, now);
            reader.turn_at(now);
        }
    };
    while tab.guide.step() != Step::Rumble {
        run(&mut tab, 120, &mut sec);
        assert_eq!(
            fake.rumbles(),
            0,
            "vibrazione nel passo {:?}",
            tab.guide.step()
        );
        tab.guide.skip();
    }
    run(&mut tab, 120, &mut sec);
    assert_eq!(fake.rumbles(), 0, "vibrazione senza periodo scelto");
    tab.guide.choose_period(15);
    run(&mut tab, 46, &mut sec);
    assert_eq!(fake.rumbles(), 3);
    tab.guide.skip();
    run(&mut tab, 120, &mut sec);
    assert_eq!(fake.rumbles(), 3, "vibrazione dopo il passo");
}

#[test]
fn the_report_goes_in_a_dated_file() {
    let dir = std::env::temp_dir().join(format!("gc-prova-del-sonno-{}", std::process::id()));
    let path = save_in(&dir, "2026-12-08-213000", "riepilogo\n")
        .unwrap_or_else(|e| panic!("salvataggio: {e}"));
    assert_eq!(
        path.file_name().and_then(|n| n.to_str()),
        Some("prova-del-sonno-2026-12-08-213000.txt")
    );
    let text = std::fs::read_to_string(&path).unwrap_or_else(|e| panic!("{e}"));
    assert_eq!(text, "riepilogo\n");
    let _ = std::fs::remove_dir_all(&dir);
}

/// Al passo del cavo il joypad via cavo è un altro joypad: la pagina dice di sceglierlo,
/// sia con quello in Bluetooth ancora scelto sia con quello sparito.
#[test]
fn the_cable_step_says_to_pick_the_wired_pad() {
    let t0 = Instant::now();
    let wireless = waiting_text(Step::Cable, &pad(t0));
    assert!(wireless.contains("Bluetooth"), "{wireless}");
    assert!(wireless.contains("scegli quello via cavo"), "{wireless}");
    let gone = Seen {
        present: false,
        ..pad(t0)
    };
    let gone = waiting_text(Step::Cable, &gone);
    assert!(gone.contains("non c'è"), "{gone}");
    assert!(gone.contains("scegli quello via cavo"), "{gone}");
    let idle = waiting_text(Step::Idle, &pad(t0));
    assert!(!idle.contains("cavo"), "{idle}");
}
