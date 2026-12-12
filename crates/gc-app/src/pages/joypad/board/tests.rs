use std::cell::Cell;
use std::collections::HashMap;

use eframe::egui::{self, Event, Pos2, Rect};
use gc_core::checks::Doubt;
use gc_core::params::file::parse_param_file;
use gc_core::pilot::preflight::{gate, identity_item, GateItem, IDENTITY_ITEM, IDENTITY_NOT_YET};
use gc_core::pilot::runtime::PilotStatus;
use gc_core::sim::BASELINE_PARAMS;
use mavlink::dialects::ardupilotmega::MavParamType;

use super::*;
use crate::banner::tests::quiet;
use crate::pages::joypad::flight::tests::view;
use crate::testkit;
use crate::theme::{self, ThemeKind};

/// I parametri letti dalla scheda il 18/11/2026.
fn board_params() -> HashMap<String, f32> {
    parse_param_file(BASELINE_PARAMS)
        .unwrap_or_else(|e| panic!("file dei parametri: {e:?}"))
        .into_iter()
        .collect()
}

/// I parametri della scheda con `name` letto ma in dubbio.
struct Doubtful {
    map: HashMap<String, f32>,
    name: &'static str,
    doubt: Doubt,
}

impl ParamLookup for Doubtful {
    fn value(&self, name: &str) -> Option<f32> {
        (name != self.name).then(|| self.map.value(name)).flatten()
    }
    fn kind(&self, name: &str) -> Option<MavParamType> {
        (name != self.name).then(|| self.map.kind(name)).flatten()
    }
    fn all_read(&self) -> bool {
        true
    }
    fn doubt(&self, name: &str) -> Option<Doubt> {
        (name == self.name).then_some(self.doubt)
    }
}

/// Le uscite annotate.
#[derive(Default)]
struct Rec {
    rereads: Cell<u32>,
}

impl BoardControls for Rec {
    fn reread_params(&self) {
        self.rereads.set(self.rereads.get() + 1);
    }
}

/// Il cancello come lo pubblica il runtime: le voci dei parametri e l'identità.
fn status_with(params: &dyn ParamLookup, identity: bool, reread: bool) -> PilotStatus {
    let mut s = quiet();
    s.gate = gate(params);
    s.gate.push(identity_item(identity));
    s.reread_params = reread;
    s
}

/// I fatti della scheda sui parametri `params`, senza blocchi.
fn facts_of(params: &dyn ParamLookup) -> Facts {
    Facts::of(&gc_core::profile::Profile::embedded(), params, None)
}

/// Un giro di egui sulla scheda, in una finestra alta senza fine.
struct Drive {
    ctx: egui::Context,
    time: f64,
    shift: f32,
}

impl Drive {
    fn new() -> Drive {
        Drive {
            ctx: testkit::context(ThemeKind::Dark, 1.0),
            time: 0.0,
            shift: 0.0,
        }
    }

    fn frame(
        &mut self,
        events: Vec<Event>,
        tab: &mut BoardTab,
        s: &PilotStatus,
        f: &Facts,
        ctl: &dyn BoardControls,
    ) -> (testkit::Shapes, Option<Vec<(String, f32)>>) {
        self.time += 1.0 / 60.0;
        let input = egui::RawInput {
            screen_rect: Some(Rect::from_min_size(Pos2::ZERO, egui::vec2(1100.0, 4000.0))),
            time: Some(self.time),
            events,
            ..Default::default()
        };
        let t = theme::tokens(ThemeKind::Dark);
        let shift = self.shift;
        let mut taken = None;
        let mut out = self.ctx.run_ui(input, |ui| {
            ui.add_space(shift);
            taken = tab.draw(ui, &t, &view(s, 1024.0), f, ctl);
        });
        out.textures_delta.clear();
        (testkit::shapes(&out.shapes), taken)
    }

    /// Il clic sul testo `text`, che c'è una volta sola: quello che la scheda ha dato.
    fn click(
        &mut self,
        text: &str,
        tab: &mut BoardTab,
        s: &PilotStatus,
        f: &Facts,
        ctl: &dyn BoardControls,
    ) -> Option<Vec<(String, f32)>> {
        let (shapes, _) = self.frame(vec![Event::PointerGone], tab, s, f, ctl);
        let at = find(&shapes, text)
            .unwrap_or_else(|| panic!("«{text}» non c'è"))
            .center();
        self.time += 1.0;
        self.frame(
            vec![Event::PointerMoved(at), primary(at, true)],
            tab,
            s,
            f,
            ctl,
        );
        let (_, taken) = self.frame(vec![primary(at, false)], tab, s, f, ctl);
        self.frame(vec![Event::PointerGone], tab, s, f, ctl);
        taken
    }
}

fn primary(at: Pos2, pressed: bool) -> Event {
    Event::PointerButton {
        pos: at,
        button: egui::PointerButton::Primary,
        pressed,
        modifiers: egui::Modifiers::NONE,
    }
}

/// Il posto del testo `text`, che c'è al più una volta.
fn find(shapes: &testkit::Shapes, text: &str) -> Option<Rect> {
    let found: Vec<Rect> = shapes
        .texts
        .iter()
        .filter(|d| d.text == text)
        .map(|d| d.rect)
        .collect();
    assert!(found.len() <= 1, "«{text}» c'è {} volte", found.len());
    found.first().copied()
}

/// Tutti i testi disegnati, uno per riga.
fn all_text(shapes: &testkit::Shapes) -> String {
    shapes
        .texts
        .iter()
        .map(|d| d.text.as_str())
        .collect::<Vec<_>>()
        .join("\n")
}

#[test]
fn proposals_on_board_params() {
    let got: Vec<(String, Option<f32>, f32)> = proposals(&Profile::embedded(), &board_params())
        .into_iter()
        .map(|p| (p.name, p.current, p.proposed))
        .collect();
    let want: Vec<(String, Option<f32>, f32)> = [
        ("RC_OPTIONS", 32.0, 33.0),
        ("RC_PROTOCOLS", 1.0, 0.0),
        ("FLTMODE_CH", 5.0, 0.0),
        ("ARMING_RUDDER", 2.0, 0.0),
        ("FS_GCS_ENABLE", 0.0, 1.0),
        ("FS_OPTIONS", 16.0, 8.0),
        ("PILOT_THR_BHV", 0.0, 1.0),
        ("PILOT_SPD_UP", 2.5, 1.5),
        ("PILOT_SPD_DN", 0.0, 1.0),
        ("LOIT_SPEED_MS", 12.5, 5.0),
        ("PILOT_TKO_ALT_M", 0.0, 1.5),
    ]
    .into_iter()
    .map(|(n, c, p)| (n.to_string(), Some(c), p))
    .collect();
    assert_eq!(got, want);
}

#[test]
fn preselection_is_only_safety() {
    let all = proposals(&Profile::embedded(), &board_params());
    let picked: Vec<&str> = all
        .iter()
        .filter(|p| preselected(p))
        .map(|p| p.name.as_str())
        .collect();
    assert_eq!(
        picked,
        [
            "RC_OPTIONS",
            "RC_PROTOCOLS",
            "FLTMODE_CH",
            "ARMING_RUDDER",
            "FS_GCS_ENABLE",
            "FS_OPTIONS",
            "PILOT_THR_BHV",
        ]
    );
    for name in [
        "LOIT_SPEED_MS",
        "PILOT_SPD_UP",
        "PILOT_SPD_DN",
        "PILOT_TKO_ALT_M",
    ] {
        let p = all.iter().find(|p| p.name == name);
        assert_eq!(p.map(|p| p.kind), Some(Kind::Procedure), "{name}");
    }
    // Un valore non noto non si sceglie mai da solo, anche se di sicurezza.
    let doubtful = Doubtful {
        map: board_params(),
        name: "FS_OPTIONS",
        doubt: Doubt::Uncertain,
    };
    let unknown = proposals(&Profile::embedded(), &doubtful);
    let fs = unknown.iter().find(|p| p.name == "FS_OPTIONS");
    assert_eq!(fs.map(|p| (p.current, p.kind)), Some((None, Kind::Safety)));
    assert!(fs.is_some_and(|p| !preselected(p)));
}

#[test]
fn gate_doubt_offers_reread() {
    let uncertain = Doubtful {
        map: board_params(),
        name: "FS_GCS_ENABLE",
        doubt: Doubt::Uncertain,
    };
    let s = status_with(&uncertain, true, true);
    let item: &GateItem = s
        .gate
        .iter()
        .find(|g| g.doubt == Some(Doubt::Uncertain))
        .unwrap_or_else(|| panic!("nessuna voce incerta"));
    let f = facts_of(&uncertain);
    let rec = Rec::default();
    let mut tab = BoardTab::new();
    let mut d = Drive::new();
    let (shapes, _) = d.frame(vec![Event::PointerGone], &mut tab, &s, &f, &rec);
    let text = all_text(&shapes);
    assert!(text.contains(&item.read), "{text}");
    assert!(item.text().contains("in dubbio"), "{}", item.text());
    assert!(!text.contains("non letto"), "{text}");
    d.click(REREAD, &mut tab, &s, &f, &rec);
    assert_eq!(rec.rereads.get(), 1);

    let writing = Doubtful {
        map: board_params(),
        name: "FS_GCS_ENABLE",
        doubt: Doubt::Writing,
    };
    let s = status_with(&writing, true, false);
    let f = facts_of(&writing);
    let (shapes, _) = Drive::new().frame(vec![], &mut BoardTab::new(), &s, &f, &rec);
    let text = all_text(&shapes);
    assert!(find(&shapes, REREAD).is_none(), "{text}");
    assert!(text.contains("aspetta la risposta della scheda"), "{text}");
    assert!(text.contains("in dubbio"), "{text}");
    assert!(!text.contains("non letto"), "{text}");
}

#[test]
fn gate_shows_the_identity_item() {
    let rec = Rec::default();
    for (confirmed, word) in [(true, "Ok"), (false, "Da sistemare")] {
        let s = status_with(&board_params(), confirmed, false);
        let f = facts_of(&board_params());
        let (shapes, _) = Drive::new().frame(vec![], &mut BoardTab::new(), &s, &f, &rec);
        let name =
            find(&shapes, IDENTITY_ITEM).unwrap_or_else(|| panic!("la voce dell'identità non c'è"));
        // La pastiglia della voce (in maiuscolo) sta alla sua altezza, a sinistra del nome.
        let chip = shapes
            .texts
            .iter()
            .filter(|d| d.text == word.to_uppercase())
            .find(|d| {
                (d.rect.center().y - name.center().y).abs() < 8.0 && d.rect.right() < name.left()
            });
        assert!(
            chip.is_some(),
            "{confirmed}: manca «{word}» accanto alla voce"
        );
        let text = all_text(&shapes);
        assert_eq!(text.contains(IDENTITY_NOT_YET), !confirmed, "{text}");
    }
}

/// «Porta N modifiche nei Parametri» dà le proposte scelte, ed è spento con il motivo.
#[test]
fn bringing_the_chosen_proposals_to_the_parameters() {
    let rec = Rec::default();
    let s = status_with(&board_params(), true, false);
    let f = facts_of(&board_params());
    let mut tab = BoardTab::new();
    let mut d = Drive::new();
    let taken = d.click(&bring_label(7), &mut tab, &s, &f, &rec);
    let names: Vec<String> = taken
        .unwrap_or_default()
        .into_iter()
        .map(|(n, _)| n)
        .collect();
    assert_eq!(
        names,
        [
            "RC_OPTIONS",
            "RC_PROTOCOLS",
            "FLTMODE_CH",
            "ARMING_RUDDER",
            "FS_GCS_ENABLE",
            "FS_OPTIONS",
            "PILOT_THR_BHV",
        ]
    );
    let blocked = Facts::of(
        &Profile::embedded(),
        &board_params(),
        Some("Il drone è armato: disarma prima di scrivere".into()),
    );
    let mut tab = BoardTab::new();
    let (shapes, _) = Drive::new().frame(vec![], &mut tab, &s, &blocked, &rec);
    assert!(all_text(&shapes).contains("Il drone è armato"));
    let taken = Drive::new().click(&bring_label(7), &mut tab, &s, &blocked, &rec);
    assert_eq!(taken, None);
}

/// I pulsanti che fanno, spostati sotto il puntatore fermo: un clic subito dopo non
/// fa niente.
#[test]
fn a_button_moved_under_the_pointer_is_not_pressed() {
    let uncertain = Doubtful {
        map: board_params(),
        name: "FS_GCS_ENABLE",
        doubt: Doubt::Uncertain,
    };
    let s = status_with(&uncertain, true, true);
    let f = facts_of(&uncertain);
    for text in [REREAD.to_string(), bring_label(6)] {
        let rec = Rec::default();
        let mut tab = BoardTab::new();
        let mut d = Drive::new();
        let (shapes, _) = d.frame(vec![Event::PointerGone], &mut tab, &s, &f, &rec);
        let at = find(&shapes, &text)
            .unwrap_or_else(|| panic!("«{text}» non c'è"))
            .center()
            + egui::vec2(0.0, 40.0);
        d.frame(vec![Event::PointerMoved(at)], &mut tab, &s, &f, &rec);
        d.shift = 40.0;
        d.frame(Vec::new(), &mut tab, &s, &f, &rec);
        d.time += 0.1;
        d.frame(vec![primary(at, true)], &mut tab, &s, &f, &rec);
        let (_, taken) = d.frame(vec![primary(at, false)], &mut tab, &s, &f, &rec);
        assert_eq!(rec.rereads.get(), 0, "{text}");
        assert_eq!(taken, None, "{text}");
    }
}

/// Revisione del task 24, I2: `THR_DZ` (tipo «—», compensato da G-Controller) non si
/// propone mai, anche diverso dal consigliato.
#[test]
fn thr_dz_is_never_proposed() {
    let mut params = board_params();
    params.insert("THR_DZ".into(), 50.0);
    let all = proposals(&Profile::embedded(), &params);
    assert!(all.iter().all(|p| p.name != "THR_DZ"), "{all:?}");
    // THR_DZ diverso non aggiunge niente alle proposte della stessa scheda.
    assert_eq!(all, proposals(&Profile::embedded(), &board_params()));
}

/// Revisione del task 24, M1: `MAV_OPTIONS` detto a parole, con il valore.
#[test]
fn mav_options_says_bit_zero() {
    let mut params = board_params();
    params.insert("MAV_OPTIONS".into(), 1.0);
    assert_eq!(mav_options_text(&params), "bit 0 acceso (valore 1)");
    params.insert("MAV_OPTIONS".into(), 6.0);
    assert_eq!(mav_options_text(&params), "bit 0 spento (valore 6)");
    params.remove("MAV_OPTIONS");
    assert_eq!(mav_options_text(&params), ABSENT);
    let doubtful = Doubtful {
        map: board_params(),
        name: "MAV_OPTIONS",
        doubt: Doubt::Writing,
    };
    assert_eq!(mav_options_text(&doubtful), IN_DOUBT);
    assert_eq!(mav_options_text(&NotRead), MISSING);
}

/// Il testo del pulsante che porta le proposte, qualunque sia il numero.
fn bring_text(shapes: &testkit::Shapes) -> String {
    let found: Vec<&str> = shapes
        .texts
        .iter()
        .map(|d| d.text.as_str())
        .filter(|t| t.starts_with("Porta ") && t.ends_with(" nei Parametri"))
        .collect();
    assert_eq!(found.len(), 1, "{found:?}");
    found[0].to_string()
}

/// Revisione del task 24, M4: MIN, MAX e TRIM di un canale si scelgono insieme, e un
/// canale con un valore non noto non si sceglie: dopo la scrittura il cancello non
/// trova un TRIM incoerente.
#[test]
fn a_channel_is_chosen_as_a_whole() {
    let mut map = board_params();
    map.insert("RC1_MIN".into(), 1000.0);
    map.insert("RC1_MAX".into(), 2000.0);
    map.insert("RC2_MIN".into(), 1000.0);
    let params = Doubtful {
        map,
        name: "RC2_TRIM",
        doubt: Doubt::Uncertain,
    };
    let s = status_with(&params, true, false);
    let f = facts_of(&params);
    let rec = Rec::default();
    let mut tab = BoardTab::new();
    let mut d = Drive::new();
    let names = |taken: Option<Vec<(String, f32)>>| -> Vec<String> {
        taken
            .unwrap_or_default()
            .into_iter()
            .map(|(n, _)| n)
            .collect()
    };
    let (shapes, _) = d.frame(vec![], &mut tab, &s, &f, &rec);
    assert!(all_text(&shapes).contains(CHANNEL_NOTE));
    let label = bring_text(&shapes);
    let first = names(d.click(&label, &mut tab, &s, &f, &rec));
    assert!(first.contains(&"RC1_MIN".to_string()), "{first:?}");
    assert!(first.contains(&"RC1_MAX".to_string()), "{first:?}");
    assert!(!first.contains(&"RC2_MIN".to_string()), "{first:?}");
    // La casella spenta del canale 2 non sceglie niente.
    d.click("RC2_MIN", &mut tab, &s, &f, &rec);
    // Togliere RC1_MIN toglie tutto il canale 1.
    d.click("RC1_MIN", &mut tab, &s, &f, &rec);
    let (shapes, _) = d.frame(vec![], &mut tab, &s, &f, &rec);
    let label = bring_text(&shapes);
    let second = names(d.click(&label, &mut tab, &s, &f, &rec));
    assert!(second.iter().all(|n| channel_of(n).is_none()), "{second:?}");
    // Restano tutte le altre: le scelte di prima senza il canale 1.
    let others: Vec<String> = first
        .iter()
        .filter(|n| channel_of(n) != Some("RC1"))
        .cloned()
        .collect();
    assert_eq!(second, others);
    // Rimetterla rimette il canale intero.
    d.click("RC1_MAX", &mut tab, &s, &f, &rec);
    let (shapes, _) = d.frame(vec![], &mut tab, &s, &f, &rec);
    let label = bring_text(&shapes);
    let third = names(d.click(&label, &mut tab, &s, &f, &rec));
    assert_eq!(third, first);
}

fn sweep(sizes: &[egui::Vec2], scales: &[f32]) {
    use crate::pages::joypad::ui::Tab;
    use crate::widgets::{self, Icon, PANEL_GAP};
    let uncertain = Doubtful {
        map: board_params(),
        name: "FS_GCS_ENABLE",
        doubt: Doubt::Uncertain,
    };
    let writing = Doubtful {
        map: board_params(),
        name: "FS_OPTIONS",
        doubt: Doubt::Writing,
    };
    let empty: HashMap<String, f32> = HashMap::new();
    let mut map = board_params();
    map.insert("RC1_MIN".into(), 1000.0);
    map.insert("RC3_MAX".into(), 2000.0);
    map.insert("MAV_OPTIONS".into(), 1.0);
    let channels = Doubtful {
        map,
        name: "RC3_TRIM",
        doubt: Doubt::Uncertain,
    };
    let states: Vec<(&str, PilotStatus, Facts)> = vec![
        (
            "scheda del 18/11",
            status_with(&board_params(), true, false),
            facts_of(&board_params()),
        ),
        (
            "canali da tarare",
            status_with(&channels, true, true),
            facts_of(&channels),
        ),
        (
            "valore incerto",
            status_with(&uncertain, false, true),
            facts_of(&uncertain),
        ),
        (
            "scrittura aperta, armata",
            status_with(&writing, true, false),
            Facts::of(
                &Profile::embedded(),
                &writing,
                Some("Il drone è armato: disarma prima di scrivere".into()),
            ),
        ),
        (
            "senza parametri",
            status_with(&empty, false, false),
            Facts::of(
                &Profile::embedded(),
                &NotRead,
                Some("Nessun parametro letto dalla scheda".into()),
            ),
        ),
    ];
    for kind in [ThemeKind::Dark, ThemeKind::Light] {
        let t = theme::tokens(kind);
        for &ppp in scales {
            let ctx = testkit::context(kind, ppp);
            for &size in sizes {
                for (name, s, f) in &states {
                    let mut tab = BoardTab::new();
                    let rec = Rec::default();
                    let case = testkit::case(size, kind, ppp, name);
                    let shot = testkit::draw(&ctx, size, egui::style::ScrollStyle::solid(), |ui| {
                        let options: Vec<(Option<Icon>, &str)> =
                            Tab::ALL.iter().map(|x| (None, x.label())).collect();
                        widgets::segmented(ui, &t, &options, 4, true);
                        ui.add_space(PANEL_GAP);
                        let v = view(s, ui.available_width());
                        tab.draw(ui, &t, &v, f, &rec);
                    });
                    testkit::check(&shot, &case);
                }
            }
        }
    }
}

/// Nessun parametro letto.
struct NotRead;

impl ParamLookup for NotRead {
    fn value(&self, _: &str) -> Option<f32> {
        None
    }
    fn kind(&self, _: &str) -> Option<MavParamType> {
        None
    }
    fn all_read(&self) -> bool {
        false
    }
}

#[test]
fn the_board_tab_draws_whole_at_the_minimum_window() {
    sweep(&[testkit::SIZES[0]], &[1.0, 2.0]);
}

#[test]
#[ignore = "lenta: le due finestre a tutte le scale, la fa girare il coordinatore"]
fn the_board_tab_draws_whole_everywhere() {
    sweep(&testkit::SIZES, &testkit::SCALES);
}
