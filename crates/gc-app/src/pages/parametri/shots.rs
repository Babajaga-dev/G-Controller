//! Prove disegnate della pagina Parametri, senza finestra: la pagina si disegna in
//! un `Context` di egui alle misure e alle scale dello schermo vere, e si guardano i
//! testi che escono. Ogni testo aggiunto da questa pagina (avvisi, revisione, segni
//! del dettaglio, bit della maschera, motivi dei pulsanti dei file) deve stare intero
//! nella sua larghezza, non essere accorciato, non toccare un altro testo e non stare
//! a cavallo di un riquadro.

use std::collections::VecDeque;
use std::time::{Duration, Instant, SystemTime};

use eframe::egui::epaint::{ClippedShape, RectShape, TextShape};
use eframe::egui::style::ScrollStyle;
use eframe::egui::{
    self, pos2, vec2, Color32, Event, Modifiers, PointerButton, Pos2, Rect, Shape, UiBuilder, Vec2,
};
use gc_core::link::Gcs;
use gc_core::params::meta::MetaDb;
use gc_core::params::{ParamStore, WriteError, WriteOutcome};
use gc_core::profile::Profile;
use gc_core::text::it_num;
use mavlink::dialects::ardupilotmega::{MavParamType, PARAM_VALUE_DATA};
use mavlink::types::CharArray;

use super::files::{self, Loaded};
use super::model::{params_block, Link};
use super::{baseline_store, Parametri, View};
use crate::app::RAIL_WIDTH;
use crate::pages::PageCx;
use crate::theme::{self, Face, ThemeKind};
use crate::widgets::{PANEL_GAP, PANEL_PAD};

/// Le finestre provate: la minima e quella di partenza.
const SIZES: [(f32, f32); 2] = [(1000.0, 640.0), (1360.0, 860.0)];
/// Le scale dello schermo provate.
/// Barra in alto, piè di pagina (una riga) e margini dell'area di lavoro (app.rs).
const TOP_BAR: f32 = 56.0;
const FOOTER: f32 = 30.0;
const SIDE: f32 = 22.0;
const MARGIN_V: f32 = 20.0;

/// Un testo disegnato: dove sta, dove lo taglia il suo contenitore, che cosa dice,
/// se è accorciato e in che ordine è stato disegnato.
#[derive(Debug, Clone)]
struct Drawn {
    rect: Rect,
    clip: Rect,
    text: String,
    elided: bool,
    /// Va a capo solo tra due parole (`fit::breaks_between_words`).
    words: bool,
    order: usize,
}

impl Drawn {
    /// La parte che si vede: dentro il contenitore.
    fn visible(&self) -> Rect {
        self.rect.intersect(self.clip)
    }

    fn shown(&self) -> bool {
        let v = self.visible();
        v.width() > 0.5 && v.height() > 0.5
    }
}

struct Shot {
    texts: Vec<Drawn>,
    /// I riquadri (fondi, cornici) con la parte che si vede e il loro ordine.
    rects: Vec<(Rect, usize)>,
    /// I tratti delle icone (linee, cerchi, poligoni piccoli), la parte che si vede,
    /// con il loro ordine.
    icons: Vec<(Rect, usize)>,
    screen: Rect,
}

/// Il lato più lungo di un tratto d'icona: le icone sono al più 24 punti.
const ICON_MAX: f32 = 24.0;

/// Il riquadro di un tratto che può essere di un'icona, spessore compreso: piccolo
/// e non vuoto. Le righe di separazione e il tratto che barra il valore della scheda
/// sono segmenti (`Shape::LineSegment`), non tratti d'icona, e non arrivano qui.
fn icon_rect(rect: Rect) -> Option<Rect> {
    let small = rect.width() <= ICON_MAX && rect.height() <= ICON_MAX;
    (small && rect.width() >= 1.0 && rect.height() >= 1.0).then_some(rect)
}

fn collect(shape: &Shape, clip: Rect, shot: &mut Shot, order: &mut usize) {
    *order += 1;
    match shape {
        Shape::Vec(shapes) => {
            for shape in shapes {
                collect(shape, clip, shot, order);
            }
        }
        Shape::Text(TextShape { pos, galley, .. }) if !galley.is_empty() => {
            shot.texts.push(Drawn {
                rect: galley.rect.translate(pos.to_vec2()),
                clip,
                text: galley.rows.iter().map(|r| r.row.text()).collect(),
                elided: galley.elided,
                words: super::fit::breaks_between_words(galley),
                order: *order,
            });
        }
        Shape::Rect(RectShape { rect, .. }) => shot.rects.push((rect.intersect(clip), *order)),
        Shape::Path(path) => {
            // Il tratto ha il suo spessore: una linea dritta (il trattino di un
            // motivo) ha un riquadro alto quanto il tratto, non zero.
            let bounds = Rect::from_points(&path.points).expand(path.stroke.width / 2.0);
            if let Some(r) = icon_rect(bounds) {
                shot.icons.push((r.intersect(clip), *order));
            }
        }
        Shape::Circle(c) => {
            let bounds = Rect::from_center_size(c.center, Vec2::splat(2.0 * c.radius))
                .expand(c.stroke.width / 2.0);
            if let Some(r) = icon_rect(bounds) {
                shot.icons.push((r.intersect(clip), *order));
            }
        }
        _ => {}
    }
}

/// Il banco di prova: il contesto di egui con caratteri e tema, il collegamento
/// (fermo, non si collega a niente) e quello che la pagina riceve.
struct Bench {
    ctx: egui::Context,
    gcs: Gcs,
    window: eframe::Frame,
    profile: Profile,
    kind: ThemeKind,
    /// Il runtime del pilota a passi, mai fatto girare.
    pilot: gc_core::pilot::runtime::PilotHandle,
}

impl Bench {
    fn new(kind: ThemeKind) -> Bench {
        let ctx = egui::Context::default();
        theme::install_fonts(&ctx);
        theme::apply(&ctx, kind);
        Bench {
            ctx,
            gcs: Gcs::start(Box::new(|| {})),
            window: eframe::Frame::_new_kittest(),
            profile: Profile::embedded(),
            kind,
            pilot: crate::banner::tests::stepped_pilot().0,
        }
    }

    /// Un disegno della pagina in una finestra di `size` punti alla scala `ppp`, nel
    /// posto dell'area di lavoro.
    fn draw(
        &self,
        page: &mut Parametri,
        view: &View,
        size: Vec2,
        ppp: f32,
        events: Vec<Event>,
    ) -> Shot {
        let area = Rect::from_min_max(
            pos2(RAIL_WIDTH + SIDE, TOP_BAR + MARGIN_V),
            pos2(size.x - SIDE, size.y - FOOTER - MARGIN_V),
        );
        self.paint(size, ppp, events, area, |ui, cx| page.draw(ui, cx, view))
    }

    /// Un disegno di `add` dentro `area`, in una finestra di `size` punti alla scala
    /// `ppp`.
    fn paint(
        &self,
        size: Vec2,
        ppp: f32,
        events: Vec<Event>,
        area: Rect,
        mut add: impl FnMut(&mut egui::Ui, &PageCx),
    ) -> Shot {
        let screen = Rect::from_min_size(Pos2::ZERO, size);
        let mut input = egui::RawInput {
            screen_rect: Some(screen),
            events,
            ..Default::default()
        };
        input
            .viewports
            .entry(egui::ViewportId::ROOT)
            .or_default()
            .native_pixels_per_point = Some(ppp);
        let t = theme::tokens(self.kind);
        // Nelle prove `MapKey::user` è in memoria.
        let mut map_key = crate::keystore::MapKey::user();
        let status = self.pilot.status();
        let cx = PageCx {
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
        let mut output = self.ctx.run_ui(input, |ui| {
            let mut child = ui.new_child(UiBuilder::new().max_rect(area));
            child.set_clip_rect(area);
            add(&mut child, &cx);
            crate::widgets::show_tips(ui.ctx());
        });
        output.textures_delta.clear();
        assert_eq!(self.ctx.pixels_per_point(), ppp, "scala dello schermo");
        let mut shot = Shot {
            texts: Vec::new(),
            rects: Vec::new(),
            icons: Vec::new(),
            screen,
        };
        let mut order = 0;
        for ClippedShape {
            clip_rect, shape, ..
        } in &output.shapes
        {
            collect(shape, *clip_rect, &mut shot, &mut order);
        }
        shot
    }

    /// Un disegno a regime: tre giri, perché caratteri e misure si assestino.
    fn settle(&self, page: &mut Parametri, view: &View, size: Vec2, ppp: f32) -> Shot {
        for _ in 0..2 {
            self.draw(page, view, size, ppp, Vec::new());
        }
        self.draw(page, view, size, ppp, Vec::new())
    }

    /// Un clic al centro del testo `text` (l'ultimo disegnato, se sono più d'uno),
    /// poi il disegno a regime.
    fn click(&self, page: &mut Parametri, view: &View, size: Vec2, ppp: f32, text: &str) -> Shot {
        let shot = self.settle(page, view, size, ppp);
        let at = shot
            .texts
            .iter()
            .rfind(|d| d.text == text)
            .unwrap_or_else(|| panic!("manca \"{text}\""))
            .rect
            .center();
        let press = |pressed| Event::PointerButton {
            pos: at,
            button: PointerButton::Primary,
            pressed,
            modifiers: Modifiers::NONE,
        };
        self.draw(
            page,
            view,
            size,
            ppp,
            vec![Event::PointerMoved(at), press(true)],
        );
        self.draw(page, view, size, ppp, vec![press(false)]);
        self.settle(page, view, size, ppp)
    }
}

/// Il testo `d` di `shot` sta intero: non accorciato, a capo solo tra parole,
/// dentro il suo contenitore e la finestra in larghezza, senza toccare un altro
/// testo né stare a cavallo di un riquadro (dall'ordine `floor` in su).
fn check_one(shot: &Shot, layer: &[&Drawn], d: &Drawn, floor: usize, case: &str) {
    assert!(!d.elided, "{case}: \"{}\" è accorciato", d.text);
    assert!(
        d.words,
        "{case}: \"{}\" va a capo a metà di una parola",
        d.text
    );
    // Intero in larghezza nel suo contenitore e nella finestra; in altezza un
    // contenitore che scorre può nasconderne una parte.
    let inside = |r: Rect| d.rect.left() >= r.left() - 0.5 && d.rect.right() <= r.right() + 0.5;
    assert!(
        inside(d.clip) && inside(shot.screen),
        "{case}: \"{}\" esce in larghezza ({:?} fuori da {:?})",
        d.text,
        d.rect,
        d.clip
    );
    if !d.shown() {
        return;
    }
    for o in layer {
        if std::ptr::eq(*o, d) || !o.shown() {
            continue;
        }
        assert!(
            !d.visible().shrink(0.5).intersects(o.visible().shrink(0.5)),
            "{case}: \"{}\" si sovrappone a \"{}\"",
            d.text,
            o.text
        );
    }
    // Un testo non copre un'icona (il triangolo di un avviso, il trattino di un
    // motivo, le icone dei conteggi) del suo strato (dall'ordine `floor` in su).
    for (icon, order) in &shot.icons {
        if *order < floor || icon.width() <= 0.5 || icon.height() <= 0.5 {
            continue;
        }
        assert!(
            !d.visible().shrink(0.5).intersects(icon.shrink(0.5)),
            "{case}: \"{}\" copre un'icona in {icon:?}",
            d.text
        );
    }
    for (r, order) in &shot.rects {
        if *order < floor || r.width() <= 0.5 || r.height() <= 0.5 {
            continue;
        }
        let v = d.visible();
        let within = r.expand(0.5).contains_rect(v);
        let apart = !r.shrink(0.5).intersects(v);
        assert!(
            within || apart,
            "{case}: \"{}\" sta a cavallo di {r:?}",
            d.text
        );
    }
}

/// I testi aggiunti da questa pagina in `shot` (dall'ordine `floor` in su), trovati
/// da un pezzo del loro testo, stanno interi e non toccano niente. Ogni pezzo deve
/// comparire almeno una volta, intero in larghezza.
fn check(shot: &Shot, mine: &[&str], floor: usize, case: &str) {
    let layer: Vec<&Drawn> = shot.texts.iter().filter(|d| d.order >= floor).collect();
    for piece in mine {
        let found: Vec<&&Drawn> = layer.iter().filter(|d| d.text.contains(piece)).collect();
        assert!(!found.is_empty(), "{case}: manca \"{piece}\"");
        for d in found {
            check_one(shot, &layer, d, floor, case);
        }
    }
}

/// Tutti i testi di `shot` dall'ordine `floor` in su stanno interi e non toccano
/// niente (`check_one`), e ci sono i pezzi `mine`.
fn check_all(shot: &Shot, mine: &[&str], floor: usize, case: &str) {
    let layer: Vec<&Drawn> = shot.texts.iter().filter(|d| d.order >= floor).collect();
    for piece in mine {
        assert!(
            layer.iter().any(|d| d.text.contains(piece)),
            "{case}: manca \"{piece}\""
        );
    }
    for d in &layer {
        check_one(shot, &layer, d, floor, case);
    }
}

/// Ogni icona entra nel controllo delle sovrapposizioni, anche il trattino, che è una
/// linea dritta; un filetto (una riga di separazione) no.
#[test]
fn every_icon_takes_part_in_the_overlap_check() {
    use crate::widgets::{self, Icon};
    let bench = Bench::new(ThemeKind::Dark);
    let area = Rect::from_min_size(pos2(10.0, 10.0), vec2(200.0, 100.0));
    for icon in [
        Icon::Dash,
        Icon::Alert,
        Icon::Lock,
        Icon::Cross,
        Icon::Check,
    ] {
        let shot = bench.paint(vec2(220.0, 120.0), 1.0, Vec::new(), area, |ui, _| {
            widgets::icon(ui, icon, 14.0, Color32::WHITE);
        });
        assert!(
            shot.icons
                .iter()
                .any(|(r, _)| r.width() > 0.5 && r.height() > 0.5),
            "{icon:?} fuori dal controllo"
        );
    }
    let shot = bench.paint(vec2(220.0, 120.0), 1.0, Vec::new(), area, |ui, _| {
        ui.painter()
            .hline(20.0..=200.0, 50.0, egui::Stroke::new(1.0, Color32::WHITE));
    });
    assert!(shot.icons.is_empty());
}

/// Lo scaricamento finito con `extra` indici mai arrivati, dopo i giri di recupero.
fn incomplete_store(extra: u16) -> ParamStore {
    let params = gc_core::sim::baseline_params();
    let mut store = ParamStore::new();
    store.set_target((1, 1));
    let mut now = Instant::now();
    store.start_download(now);
    let count = u16::try_from(params.len()).expect("al massimo 65535") + extra;
    for (i, (name, value)) in params.iter().enumerate() {
        store.on_param_value(
            &PARAM_VALUE_DATA {
                param_value: *value,
                param_count: count,
                param_index: u16::try_from(i).expect("indice in u16"),
                param_id: CharArray::from(name.as_str()),
                param_type: MavParamType::MAV_PARAM_TYPE_REAL32,
            },
            now,
        );
    }
    for _ in 0..10 {
        now += Duration::from_millis(1600);
        store.poll(now);
    }
    assert_eq!(store.missing(), Some(usize::from(extra)));
    store
}

fn view(store: ParamStore, connected: bool) -> View {
    let params = params_block(store.state());
    let complete = *store.state() == gc_core::params::Download::Complete;
    View {
        store,
        link: Link {
            connected,
            armed: false,
            complete,
            confirmed: true,
            params,
        },
    }
}

/// Ogni finestra, scala e tema per un caso: `setup` prepara pagina e vista, `run`
/// disegna (con i clic che servono) e controlla.
fn every_screen(
    case: &str,
    setup: impl Fn() -> (Parametri, View),
    run: impl Fn(&Bench, &mut Parametri, &View, Vec2, f32, &str),
) {
    for kind in [ThemeKind::Dark, ThemeKind::Light] {
        for (w, h) in SIZES {
            for ppp in crate::testkit::SCALES {
                // Un contesto nuovo: niente elenchi aperti o scorrimenti del caso prima.
                let bench = Bench::new(kind);
                let (mut page, view) = setup();
                let name = format!("{case} {w}×{h} scala {ppp} {kind:?}");
                run(&bench, &mut page, &view, vec2(w, h), ppp, &name);
            }
        }
    }
}

#[test]
fn an_incomplete_download_the_excluded_list_the_halt_and_the_locked_marks_fit() {
    every_screen(
        "incompleta",
        || {
            let mut page = Parametri::new();
            let store = incomplete_store(20);
            let loaded = Loaded {
                edits: vec![("BATT_CAPACITY".to_string(), 5000.0)],
                excluded: [
                    "BARO1_DEVID",
                    "BARO1_GND_PRESS",
                    "STAT_BOOTCNT",
                    "INS_ACC_ID",
                ]
                .map(String::from)
                .to_vec(),
                format: true,
                ..Loaded::default()
            };
            page.notice = Some(files::loaded_notice("ieri.parm", &loaded, true));
            // Una scrittura fermata al primo Timeout.
            for name in ["BATT_CAPACITY", "BATT_CRT_VOLT", "BATT_LOW_VOLT"] {
                page.model.edits.set(name, 1.0);
            }
            page.model.writes.start(&page.model.edits, |_| true);
            page.model.writes.pump(&page.model.edits, None, |_| true);
            let log = VecDeque::from([("BATT_CAPACITY".to_string(), Ok(WriteOutcome::Timeout))]);
            page.model
                .writes
                .absorb(&log, 1, &mut page.model.edits, |_| None);
            (page, view(store, true))
        },
        |bench, page, view, size, ppp, case| {
            let title = "Esclusi, di sola lettura o volatili (4)";
            let shot = bench.click(page, view, size, ppp, title);
            check(
                &shot,
                &[
                    "Lettura incompleta: 1000 di 1020, 20 non ricevuti",
                    "Rileggi i parametri",
                    "parametri diversi sono di sola lettura o volatili",
                    title,
                    "STAT_BOOTCNT",
                    "INS_ACC_ID",
                    "Scrittura fermata a BATT_CAPACITY",
                    super::edits::FORMAT_LOCK,
                ],
                0,
                case,
            );
        },
    );
}

#[test]
fn stale_values_the_tools_reason_and_the_dropped_notice_fit() {
    every_screen(
        "non aggiornati",
        || {
            let mut page = Parametri::new();
            let mut store = baseline_store();
            store.mark_stale();
            page.read_at = Some(SystemTime::now());
            page.notice = files::dropped_notice("Collegamento chiuso", 3, true);
            (page, view(store, false))
        },
        |bench, page, view, size, ppp, case| {
            let shot = bench.settle(page, view, size, ppp);
            check(
                &shot,
                &[
                    "Carica e Confronta sono spenti: parametri non aggiornati",
                    "Salva scrive i valori della scheda (scaricamento finito alle",
                    "Collegamento chiuso: 3 modifiche non scritte",
                ],
                0,
                case,
            );
        },
    );
}

#[test]
fn a_value_outside_the_metadata_range_has_its_warning_under_the_row() {
    every_screen(
        "intervallo",
        || {
            let mut page = Parametri::new();
            let store = baseline_store();
            page.model
                .choose(&store, MetaDb::embedded(), "RC_SPEED", 1600.0);
            page.query = "RC_SPEED".to_string();
            (page, view(store, true))
        },
        |bench, page, view, size, ppp, case| {
            let shot = bench.settle(page, view, size, ppp);
            let warning = "Fuori dall'intervallo dei metadati, da 50 a 490: si può scrivere";
            check(&shot, &[warning], 0, case);
        },
    );
}

/// Le larghezze che il dettaglio prende in una finestra larga `w`: affiancato (380
/// px), sotto la tabella accanto ai gruppi, sotto la tabella a tutta larghezza; la
/// barra di scorrimento della parte che scorre ha il suo posto.
fn detail_widths(w: f32) -> [f32; 3] {
    let work = w - RAIL_WIDTH - 2.0 * SIDE;
    let bar = ScrollStyle::solid().allocated_width();
    [
        super::DETAIL_WIDTH,
        work - super::groups::COLUMN_W - PANEL_GAP - bar,
        work - bar,
    ]
}

/// Il dettaglio di `name` (con la modifica `edit`) a ogni larghezza, scala e tema:
/// i testi `mine` stanno interi e non toccano niente.
fn check_detail(name: &str, edit: Option<f32>, mine: &[&str]) {
    let store = baseline_store();
    let meta = MetaDb::embedded();
    let mut model = super::Model::default();
    if let Some(v) = edit {
        model.edits.set(name, v);
    }
    let p = store.get(name).expect("parametro sulla scheda");
    for kind in [ThemeKind::Dark, ThemeKind::Light] {
        let bench = Bench::new(kind);
        let t = theme::tokens(kind);
        let row = model.row(p, meta, &bench.profile);
        for (w, _) in SIZES {
            for width in detail_widths(w) {
                for ppp in crate::testkit::SCALES {
                    let area = Rect::from_min_size(pos2(20.0, 20.0), vec2(width, 2400.0));
                    let size = vec2(width + 40.0, 2440.0);
                    let mut shot = None;
                    for _ in 0..3 {
                        shot = Some(bench.paint(size, ppp, Vec::new(), area, |ui, _| {
                            super::detail::detail(ui, &t, &row);
                        }));
                    }
                    let case = format!("dettaglio {name} largo {width} scala {ppp} {kind:?}");
                    check(&shot.expect("disegnato"), mine, 0, &case);
                }
            }
        }
    }
}

#[test]
fn the_read_only_and_volatile_marks_fit_in_the_detail() {
    check_detail(
        "BARO1_GND_PRESS",
        None,
        &[
            "Sola lettura: la scheda lo imposta da sé",
            "Volatile: la scheda lo ricalcola",
        ],
    );
}

#[test]
fn the_format_version_lock_fits_in_the_detail() {
    check_detail("FORMAT_VERSION", None, &[super::edits::FORMAT_LOCK]);
}

#[test]
fn an_over_wide_number_is_exponential_in_the_detail_and_its_scale() {
    // BATT_CAPACITY ha un consigliato: la scala c'è, con l'etichetta della modifica, che
    // stanno intere: nella forma solita se ci stanno, se no in quella esponenziale.
    check_detail(
        "BATT_CAPACITY",
        Some(f32::MAX),
        &["Modifica", " mAh", "modifica 3"],
    );
}

#[test]
fn the_bitmask_fits_in_the_detail() {
    // 2^25: la modifica accende un bit senza nome, con l'avviso sui bit bassi.
    check_detail(
        "LOG_BITMASK",
        Some(33_554_432.0),
        &[
            "Bit accesi",
            "Con la modifica",
            "bit 1 · ",
            "bit 25 senza nome nei metadati",
            "Valore da 16 777 216 in su",
        ],
    );
}

#[test]
fn the_range_warning_fits_in_the_detail() {
    check_detail(
        "RC_SPEED",
        Some(1600.0),
        &["Fuori dall'intervallo dei metadati, da 50 a 490: si può scrivere"],
    );
}

#[test]
fn the_review_of_a_loaded_file_fits_with_its_warnings() {
    every_screen(
        "revisione",
        || {
            let store = baseline_store();
            let mut params = gc_core::sim::baseline_params();
            let changes = [
                ("BATT_CAPACITY", 5000.0),
                ("BATT_CRT_VOLT", 10.2),
                ("BATT_LOW_VOLT", 10.8),
                ("BATT_FS_LOW_ACT", 2.0),
                ("RC_SPEED", 1600.0),
                ("MAV_SYSID", 2.0),
                ("SERIAL1_BAUD", 115.0),
                ("SERIAL2_PROTOCOL", 1.0),
                ("ATC_RAT_RLL_P", 0.15),
                ("ATC_RAT_PIT_P", 0.15),
                ("ATC_RAT_YAW_P", 0.3),
                ("STAT_BOOTCNT", 3.0),
            ];
            for (name, value) in &mut params {
                if let Some((_, v)) = changes.iter().find(|(n, _)| n == name) {
                    *value = *v;
                }
            }
            let mut page = Parametri::new();
            page.load_file(&store, MetaDb::embedded(), "ieri.parm", &params);
            page.press_write(&store, MetaDb::embedded(), None);
            assert!(page.review.is_some());
            (page, view(store, true))
        },
        |bench, page, view, size, ppp, case| {
            let shot = bench.settle(page, view, size, ppp);
            // La finestra sta sopra il fondo scuro, a tutto schermo: i suoi testi
            // vengono dopo.
            let floor = shot
                .rects
                .iter()
                .filter(|(r, _)| r.expand(0.5).contains_rect(shot.screen))
                .map(|(_, o)| *o)
                .max()
                .unwrap_or_else(|| panic!("{case}: manca il fondo della revisione"));
            check(
                &shot,
                &[
                    "Rivedi prima di scrivere",
                    "11 modifiche da scrivere sulla scheda, caricate da ieri.parm",
                    "più di 5 (scelta del programma)",
                    "3 parametri possono interrompere",
                    "BATT_CAPACITY",
                    "3300 → 5000",
                    "Fuori dall'intervallo dei metadati, da 50 a 490",
                    "Scrivi 11 modifiche",
                    "Annulla",
                ],
                floor,
                case,
            );
        },
    );
}

/// La revisione di 30 parametri che possono interrompere il collegamento, con la
/// scrittura spenta (drone armato): il motivo sotto l'elenco.
/// Quante modifiche dell'elenco della revisione non stanno intere nella sua vista.
/// `entries` dà per ogni modifica il nome e quanti testi ha (nome, valori, segno del
/// collegamento, avviso dell'intervallo). I testi di una modifica sono quelli
/// disegnati dal suo nome al nome dopo, con il ritaglio dell'elenco; una modifica è
/// intera se sono disegnati tutti (egui non disegna un testo fuori dalla vista) e
/// tutti stanno dentro la vista.
fn entries_cut(shot: &Shot, entries: &[(String, usize)]) -> usize {
    let names: Vec<String> = entries.iter().map(|(n, _)| n.clone()).collect();
    let texts = |name: &str| {
        entries
            .iter()
            .find(|(n, _)| n == name)
            .map_or(0, |(_, count)| *count)
    };
    let list: Vec<&Drawn> = {
        let first = shot
            .texts
            .iter()
            .filter(|d| names.contains(&d.text))
            .min_by_key(|d| d.order)
            .expect("l'elenco ha almeno un nome");
        let mut list: Vec<&Drawn> = shot.texts.iter().filter(|d| d.clip == first.clip).collect();
        list.sort_by_key(|d| d.order);
        list
    };
    let whole = |d: &Drawn| d.clip.expand(0.5).contains_rect(d.rect);
    // La modifica in corso: quanti testi deve avere, quanti ne ha, se sono interi.
    let mut current: Option<(usize, usize, bool)> = None;
    let mut whole_entries = 0;
    let mut close = |c: Option<(usize, usize, bool)>| {
        if let Some((want, got, ok)) = c {
            if ok && got == want {
                whole_entries += 1;
            }
        }
    };
    for d in list {
        if names.contains(&d.text) {
            close(current);
            current = Some((texts(&d.text), 1, whole(d)));
        } else if let Some((_, got, ok)) = current.as_mut() {
            *got += 1;
            *ok &= whole(d);
        }
    }
    close(current);
    names.len() - whole_entries
}

fn link_review_page() -> (Parametri, View) {
    let store = baseline_store();
    let meta = MetaDb::embedded();
    let names: Vec<String> = store
        .iter()
        .map(|p| p.name.clone())
        .filter(|n| super::writes::cuts_link(n) && !super::edits::locked(n, meta.get(n)))
        .take(30)
        .collect();
    assert_eq!(names.len(), 30, "parametri del collegamento sulla scheda");
    let mut page = Parametri::new();
    for name in &names {
        page.model.edits.set(name, 7.0);
    }
    page.press_write(&store, meta, None);
    assert!(page.review.is_some());
    let mut v = view(store, true);
    v.link.armed = true;
    (page, v)
}

/// L'ordine del fondo della revisione: il riquadro a tutto schermo più recente.
fn backdrop_floor(shot: &Shot, case: &str) -> usize {
    shot.rects
        .iter()
        .filter(|(r, _)| r.expand(0.5).contains_rect(shot.screen))
        .map(|(_, o)| *o)
        .max()
        .unwrap_or_else(|| panic!("{case}: manca il fondo della revisione"))
}

/// Il riquadro più piccolo, disegnato dopo `floor` e prima del testo `text` (l'ultimo
/// con quelle parole), che lo contiene: il pulsante del testo.
fn frame_of(shot: &Shot, text: &str, floor: usize, case: &str) -> Rect {
    let d = shot
        .texts
        .iter()
        .filter(|d| d.text == text)
        .max_by_key(|d| d.order)
        .unwrap_or_else(|| panic!("{case}: manca \"{text}\""));
    shot.rects
        .iter()
        .filter(|(r, o)| *o >= floor && *o < d.order && r.expand(0.5).contains_rect(d.rect))
        .map(|(r, _)| *r)
        .min_by(|a, b| a.area().total_cmp(&b.area()))
        .unwrap_or_else(|| panic!("{case}: \"{text}\" senza pulsante"))
}

fn link_review_at(full: bool) {
    for (kind, ppp) in passes(full) {
        let bench = Bench::new(kind);
        for (w, h) in SIZES {
            let size = vec2(w, h);
            let case = format!("revisione del collegamento {w}×{h} scala {ppp} {kind:?}");
            let (mut page, view) = link_review_page();
            let shot = bench.settle(&mut page, &view, size, ppp);
            let floor = backdrop_floor(&shot, &case);
            // Il numero di «Altre N modifiche sotto» è quello delle modifiche tagliate.
            let entries: Vec<(String, usize)> = page
                .review
                .as_ref()
                .map(|r| {
                    r.entries
                        .iter()
                        .map(|e| {
                            let lines =
                                2 + usize::from(e.cuts_link) + usize::from(e.warning.is_some());
                            (e.name.clone(), lines)
                        })
                        .collect()
                })
                .unwrap_or_default();
            let cut = entries_cut(&shot, &entries);
            assert!(cut > 0, "{case}: l'elenco non scorre");
            let expected = super::review::more_below(cut);
            assert!(
                shot.texts.iter().any(|d| d.text == expected),
                "{case}: manca «{expected}»"
            );
            check_all(
                &shot,
                &[
                    "30 parametri possono interrompere il collegamento",
                    super::review::LINK_MARK,
                    "modifiche sotto: scorri l'elenco.",
                    "Il drone è armato",
                    "Scrivi 30 modifiche",
                    "Annulla",
                ],
                floor,
                &case,
            );
            // Tutti e due i pulsanti interi dentro lo schermo, anche in altezza.
            for text in ["Scrivi 30 modifiche", "Annulla"] {
                let button = frame_of(&shot, text, floor, &case);
                assert!(
                    shot.screen.contains_rect(button),
                    "{case}: \"{text}\" esce dallo schermo ({button:?})"
                );
            }
            // Un clic sul fondo non chiude la revisione; Esc sì.
            let corner = pos2(4.0, h - 4.0);
            let press = |pressed| Event::PointerButton {
                pos: corner,
                button: PointerButton::Primary,
                pressed,
                modifiers: Modifiers::NONE,
            };
            bench.draw(
                &mut page,
                &view,
                size,
                ppp,
                vec![Event::PointerMoved(corner), press(true)],
            );
            bench.draw(&mut page, &view, size, ppp, vec![press(false)]);
            bench.settle(&mut page, &view, size, ppp);
            assert!(page.review.is_some(), "{case}: chiusa da un clic fuori");
            let escape = Event::Key {
                key: egui::Key::Escape,
                physical_key: None,
                pressed: true,
                repeat: false,
                modifiers: Modifiers::NONE,
            };
            bench.draw(&mut page, &view, size, ppp, vec![escape]);
            assert!(page.review.is_none(), "{case}: Esc non la chiude");
            // «Annulla» la chiude.
            let (mut page, view) = link_review_page();
            bench.click(&mut page, &view, size, ppp, "Annulla");
            assert!(page.review.is_none(), "{case}: «Annulla» non la chiude");
        }
    }
}

#[test]
fn the_review_of_many_link_parameters_keeps_its_buttons_on_screen() {
    link_review_at(false);
}

#[test]
#[ignore = "passata completa: la fa il coordinatore all'unione"]
fn the_review_of_many_link_parameters_is_whole_in_every_theme_and_scale() {
    link_review_at(true);
}

#[test]
fn a_download_with_nothing_received_offers_the_reread() {
    every_screen(
        "niente ricevuto",
        || {
            let store = incomplete_store_empty();
            (Parametri::new(), view(store, true))
        },
        |bench, page, view, size, ppp, case| {
            let shot = bench.settle(page, view, size, ppp);
            check_all(
                &shot,
                &["Lettura finita senza parametri", "Rileggi i parametri"],
                0,
                case,
            );
        },
    );
}

/// Uno scaricamento chiuso senza aver ricevuto niente.
fn incomplete_store_empty() -> ParamStore {
    let mut store = ParamStore::new();
    store.set_target((1, 1));
    let mut now = Instant::now();
    store.start_download(now);
    for _ in 0..10 {
        now += Duration::from_millis(1600);
        store.poll(now);
    }
    assert_eq!(
        *store.state(),
        gc_core::params::Download::Incomplete {
            received: 0,
            total: 0
        }
    );
    store
}

/// Il testo del controllo della riga `name`: il primo testo a destra del nome, sulla
/// stessa riga.
fn control_text<'a>(shot: &'a Shot, name: &str, case: &str) -> &'a Drawn {
    let row = shot
        .texts
        .iter()
        .filter(|d| d.text == name && d.shown())
        .min_by(|a, b| a.rect.left().total_cmp(&b.rect.left()))
        .unwrap_or_else(|| panic!("{case}: manca la riga {name}"));
    shot.texts
        .iter()
        .filter(|d| {
            d.shown()
                && d.rect.left() > row.rect.right()
                && (d.rect.center().y - row.rect.center().y).abs() < 4.0
        })
        .min_by(|a, b| a.rect.left().total_cmp(&b.rect.left()))
        .unwrap_or_else(|| panic!("{case}: la riga {name} non ha il controllo"))
}

/// Le righe di sola lettura e volatili: la pastiglia con il lucchetto e la parola, e
/// il perché al passaggio del mouse sul campo e sul menu spenti.
#[test]
fn locked_rows_show_their_chip_and_say_why_on_hover() {
    let names = [
        "STAT_BOOTCNT",
        "BARO_FIELD_ELV",
        "MAV1_DEVID",
        "BARO1_GND_PRESS",
    ];
    every_screen(
        "righe bloccate",
        || {
            let list: Vec<(String, Option<f32>)> =
                names.iter().map(|n| (n.to_string(), None)).collect();
            (Parametri::new(), view(board_with(&list), true))
        },
        |bench, page, view, size, ppp, case| {
            bench.ctx.all_styles_mut(|s| {
                s.interaction.tooltip_delay = 0.0;
                s.interaction.show_tooltips_only_when_still = false;
            });
            let shot = bench.settle(page, view, size, ppp);
            check_all(&shot, &["SOLA LETTURA", "VOLATILE"], 0, case);
            for (name, why) in [
                ("STAT_BOOTCNT", "Sola lettura: la scheda lo imposta da sé"),
                ("BARO_FIELD_ELV", "Volatile: la scheda lo ricalcola"),
                ("MAV1_DEVID", "Sola lettura: la scheda lo imposta da sé"),
            ] {
                let at = control_text(&shot, name, case).rect.center();
                bench.draw(page, view, size, ppp, vec![Event::PointerMoved(at)]);
                let mut hovered = bench.settle(page, view, size, ppp);
                for _ in 0..3 {
                    if hovered.texts.iter().any(|d| d.text.contains(why)) {
                        break;
                    }
                    hovered = bench.draw(page, view, size, ppp, vec![Event::PointerMoved(at)]);
                }
                let floor = popup_floor(&hovered, why, case);
                check_all(&hovered, &[why], floor, &format!("{case} {name}"));
            }
        },
    );
}

/// Il menu chiuso di una lista prende tutta la colonna Valore quando la riga non è
/// modificata: le etichette vere stanno intere.
#[test]
fn the_closed_menu_shows_real_labels_whole() {
    every_screen(
        "menu chiuso",
        || {
            let list = [("FS_THR_ENABLE", 1.0), ("BATT_MONITOR", 4.0)]
                .map(|(n, v)| (n.to_string(), Some(v)))
                .to_vec();
            let store = board_with(&list);
            for (name, _) in &list {
                assert_eq!(
                    store.get(name).map(|p| p.kind),
                    Some(MavParamType::MAV_PARAM_TYPE_INT32),
                    "{name}: il tipo della lista"
                );
            }
            (Parametri::new(), view(store, true))
        },
        |bench, page, view, size, ppp, case| {
            let shot = bench.settle(page, view, size, ppp);
            check_all(
                &shot,
                &["1 · Enabled always RTL", "4 · Analog Voltage and Current"],
                0,
                case,
            );
        },
    );
}

/// Nella finestra minima, con l'avviso di un caricamento aperto, una riga scelta e
/// il motivo della scrittura spenta sotto i pulsanti: la tabella tiene comunque
/// intestazione, tre righe intere e la barra; l'essenziale del dettaglio può
/// chiedere di scorrere (DESIGN.md lo dice).
#[test]
fn the_table_keeps_three_rows_and_its_bar_with_a_notice_open() {
    for kind in [ThemeKind::Dark, ThemeKind::Light] {
        for ppp in crate::testkit::SCALES {
            let bench = Bench::new(kind);
            let store = baseline_store();
            let mut page = Parametri::new();
            let loaded = Loaded {
                edits: vec![("BATT_CAPACITY".to_string(), 5000.0)],
                excluded: ["BARO1_DEVID", "STAT_BOOTCNT"].map(String::from).to_vec(),
                format: true,
                ..Loaded::default()
            };
            page.notice = Some(files::loaded_notice("ieri.parm", &loaded, true));
            page.model.selected = Some("BATT_CAPACITY".to_string());
            // I nomi delle righe; il titolo del dettaglio (la riga scelta) no.
            let names: std::collections::HashSet<String> = store
                .iter()
                .map(|p| p.name.clone())
                .filter(|n| n != "BATT_CAPACITY")
                .collect();
            // Senza modifiche: "Nessuna modifica da scrivere" sotto i pulsanti.
            let mut state = (page, view(store, true));
            let shot = page_shot(&bench, &mut state, vec2(1000.0, 640.0), ppp, None);
            let case = format!("avviso aperto 1000×640 scala {ppp} {kind:?}");
            check_all(&shot, &["Nessuna modifica da scrivere"], 0, &case);
            let rows = shot
                .texts
                .iter()
                .filter(|d| names.contains(&d.text) && d.clip.expand(0.5).contains_rect(d.rect))
                .count();
            assert!(rows >= 3, "{case}: solo {rows} righe intere");
            let reason = shot
                .texts
                .iter()
                .find(|d| d.text.contains("Nessuna modifica da scrivere"))
                .expect("motivo");
            assert!(
                reason.clip.expand(0.5).contains_rect(reason.rect),
                "{case}: il motivo della barra è tagliato"
            );
        }
    }
}

/// Tutto affiancato (niente scorre) in una finestra bassa, con l'elenco di un avviso
/// aperto: la barra di scrittura, con i suoi pulsanti, sta intera nella finestra.
#[test]
fn the_write_bar_stays_in_a_wide_short_window_with_a_notice_list_open() {
    let meta = MetaDb::embedded();
    let excluded: Vec<String> = meta
        .names()
        .filter(|n| super::edits::locked(n, meta.get(n)))
        .map(str::to_string)
        .collect();
    for kind in [ThemeKind::Dark, ThemeKind::Light] {
        for ppp in crate::testkit::SCALES {
            let bench = Bench::new(kind);
            let size = vec2(1700.0, 660.0);
            // Lettura incompleta (la sua riga con «Rileggi»), una scrittura fermata
            // (il suo avviso) e l'avviso del caricamento con l'elenco aperto.
            let store = incomplete_store(20);
            let mut page = Parametri::new();
            page.model.edits.set("BATT_CRT_VOLT", 10.2);
            page.model.writes.start(&page.model.edits, |_| true);
            page.model.writes.pump(&page.model.edits, None, |_| true);
            let log = VecDeque::from([("BATT_CRT_VOLT".to_string(), Ok(WriteOutcome::Timeout))]);
            page.model
                .writes
                .absorb(&log, 1, &mut page.model.edits, |_| None);
            let loaded = Loaded {
                edits: vec![("BATT_CAPACITY".to_string(), 5000.0)],
                // Tutti i parametri bloccati dei metadati: l'elenco aperto prende
                // molte righe e lascia al corpo meno del minimo della tabella.
                excluded: excluded.clone(),
                format: true,
                ..Loaded::default()
            };
            page.notice = Some(files::loaded_notice("ieri.parm", &loaded, true));
            page.model.edits.set("BATT_CAPACITY", 5000.0);
            let mut state = (page, view(store, true));
            let title = format!("Esclusi, di sola lettura o volatili ({})", excluded.len());
            let title = title.as_str();
            let shot = page_shot(&bench, &mut state, size, ppp, Some(title));
            let case = format!("affiancata bassa 1700×660 scala {ppp} {kind:?}");
            assert_eq!(
                arrangement_at(&bench, size.x, ppp),
                super::Arrangement::Wide,
                "{case}"
            );
            check_all(&shot, &["Scrivi sulla scheda"], 0, &case);
            for text in ["Scrivi sulla scheda", "Annulla"] {
                let d = shot
                    .texts
                    .iter()
                    .filter(|d| d.text == text)
                    .max_by_key(|d| d.order)
                    .unwrap_or_else(|| panic!("{case}: manca \"{text}\""));
                assert!(
                    d.clip.expand(0.5).contains_rect(d.rect),
                    "{case}: \"{text}\" è tagliato ({:?} fuori da {:?})",
                    d.rect,
                    d.clip
                );
                let button = frame_of(&shot, text, 0, &case);
                assert!(
                    shot.screen.contains_rect(button) && d.clip.expand(0.5).contains_rect(button),
                    "{case}: il pulsante \"{text}\" esce ({button:?})"
                );
            }
        }
    }
}

#[test]
fn the_table_leaves_the_start_of_the_detail_in_view() {
    // La finestra minima (gruppi nel menu, la pagina scorre) e quella di partenza
    // (colonna dei gruppi, tabella e, sotto, il dettaglio in una parte che scorre).
    // Senza scorrere si vedono il titolo del dettaglio e il nome per esteso del
    // parametro.
    for ((w, h), ppp) in SIZES.into_iter().flat_map(|s| [(s, 1.0), (s, 2.0)]) {
        let bench = Bench::new(ThemeKind::Dark);
        let mut page = Parametri::new();
        page.model.selected = Some("BATT_CAPACITY".to_string());
        let view = view(baseline_store(), true);
        let shot = bench.settle(&mut page, &view, vec2(w, h), ppp);
        for text in ["BATT_CAPACITY", "Battery capacity"] {
            // Il titolo del dettaglio è il più alto dei testi con quel nome.
            let d = shot
                .texts
                .iter()
                .filter(|d| d.text == text)
                .max_by(|a, b| a.rect.height().total_cmp(&b.rect.height()))
                .unwrap_or_else(|| panic!("manca \"{text}\""));
            assert!(
                d.clip.expand(0.5).contains_rect(d.rect),
                "{w}×{h} scala {ppp}: \"{text}\" non si vede senza scorrere ({:?} fuori da {:?})",
                d.rect,
                d.clip
            );
        }
    }
}

// ---------------------------------------------------------------------------
// Tutta la pagina, nelle sue tre disposizioni, senza un testo tagliato.
// ---------------------------------------------------------------------------

/// Le finestre delle tre disposizioni: la minima (gruppi nel menu), quella di
/// partenza (colonna dei gruppi, dettaglio sotto) e uno schermo da 1920 × 1080
/// (tutto affiancato, con "Cosa fa").
const TIERS: [(f32, f32); 3] = [(1000.0, 640.0), (1360.0, 860.0), (1920.0, 1080.0)];
/// L'altezza di una finestra alta abbastanza da mostrare tutte le righe di prova:
/// le larghezze dipendono solo dalla larghezza della finestra.
const TALL: f32 = 3600.0;

/// Le scale e i temi di una passata: la veloce (un tema, scale 1 e 2) o la completa.
fn passes(full: bool) -> Vec<(ThemeKind, f32)> {
    let kinds: &[ThemeKind] = if full {
        &[ThemeKind::Dark, ThemeKind::Light]
    } else {
        &[ThemeKind::Dark]
    };
    let scales: &[f32] = if full {
        &crate::testkit::SCALES
    } else {
        &[1.0, 2.0]
    };
    kinds
        .iter()
        .flat_map(|k| scales.iter().map(move |s| (*k, *s)))
        .collect()
}

/// I nomi di tutti i parametri del file dei metadati incorporato.
fn meta_names() -> Vec<String> {
    MetaDb::embedded().names().map(str::to_string).collect()
}

/// Le misure di `items` (testo, carattere e corpo) nel banco: i caratteri si
/// applicano al primo passo.
fn widths_of(bench: &Bench, items: &[(String, (Face, f32))]) -> Vec<f32> {
    let mut out = Vec::new();
    for _ in 0..2 {
        let mut o = bench.ctx.run_ui(Default::default(), |ui| {
            out = items
                .iter()
                .map(|(text, (face, size))| {
                    super::fit::whole(ui.painter(), text, face.font(*size), Color32::WHITE)
                        .size()
                        .x
                })
                .collect();
        });
        o.textures_delta.clear();
    }
    out
}

/// L'elemento di `items` più largo, misurato tra i `CANDIDATES` testi più lunghi
/// (in caratteri, senza doppioni): misurarli tutti, decine di migliaia, è lento, e
/// un testo molto più corto non è il più largo.
fn widest<T: Clone>(bench: &Bench, items: &[(T, String)], font: (Face, f32)) -> (T, String, f32) {
    const CANDIDATES: usize = 300;
    let mut seen = std::collections::HashSet::new();
    let mut items: Vec<(T, String)> = items
        .iter()
        .filter(|(_, t)| seen.insert(t.clone()))
        .cloned()
        .collect();
    items.sort_by_key(|(_, t)| std::cmp::Reverse(t.chars().count()));
    items.truncate(CANDIDATES);
    let texts: Vec<(String, (Face, f32))> = items.iter().map(|(_, t)| (t.clone(), font)).collect();
    let widths = widths_of(bench, &texts);
    let (i, w) = widths
        .iter()
        .enumerate()
        .max_by(|a, b| a.1.total_cmp(b.1))
        .expect("almeno un elemento");
    (items[i].0.clone(), items[i].1.clone(), *w)
}

/// Da un parametro dei metadati, le coppie (chiave, testo) da misurare.
type Pairs = dyn Fn(&str, &gc_core::params::meta::ParamMeta) -> Vec<(String, String)>;

/// I contenuti veri più larghi, calcolati dai metadati, dal profilo e dalla scheda
/// di riferimento: il parametro con l'unità più larga, quello con la scelta della
/// lista più larga (e il suo valore), quello con il nome per esteso più largo, il
/// nome più lungo, il consigliato con l'etichetta più larga, il parametro con il
/// numero più largo letto dalla scheda.
struct Widest {
    unit: String,
    choice: (String, f32),
    what: String,
    name: String,
    rec: String,
    number: String,
}

impl Widest {
    /// Calcolati una volta sola: le misure in punti non dipendono da tema e scala.
    fn get() -> &'static Widest {
        static WIDEST: std::sync::OnceLock<Widest> = std::sync::OnceLock::new();
        WIDEST.get_or_init(|| Widest::find(&Bench::new(ThemeKind::Dark)))
    }

    fn find(bench: &Bench) -> Widest {
        let meta = MetaDb::embedded();
        let names = meta_names();
        let with = |f: &Pairs| {
            names
                .iter()
                .filter_map(|n| meta.get(n).map(|m| f(n, m)))
                .flatten()
                .collect::<Vec<_>>()
        };
        let units = with(&|n, m| m.units.iter().map(|u| (n.to_string(), u.clone())).collect());
        let choices = with(&|n, m| {
            m.values
                .iter()
                .map(|(k, l)| (format!("{n}={k}"), format!("{} · {l}", it_num(*k as f32))))
                .collect()
        });
        let whats = with(&|n, m| vec![(n.to_string(), m.display_name.clone())]);
        let plain: Vec<(String, String)> = names.iter().map(|n| (n.clone(), n.clone())).collect();
        let prof = Profile::embedded();
        let recs: Vec<(String, String)> = prof
            .recommended
            .iter()
            .map(|r| {
                (
                    r.param.clone(),
                    super::table::choice_text(r.value, meta.get(&r.param)),
                )
            })
            .collect();
        let board: Vec<(String, String)> = gc_core::sim::baseline_params()
            .iter()
            .map(|(n, v)| (n.clone(), it_num(*v)))
            .collect();
        let (choice, _, _) = widest(bench, &choices, (Face::Num, 12.0));
        let (param, key) = choice.split_once('=').expect("nome=valore");
        Widest {
            unit: widest(bench, &units, super::table::UNIT_FONT).0,
            choice: (param.to_string(), key.parse().expect("numero")),
            what: widest(bench, &whats, super::table::WHAT_FONT).0,
            name: widest(bench, &plain, super::table::NAME_FONT).0,
            rec: widest(bench, &recs, super::table::REC_FONT).0,
            number: widest(bench, &board, super::table::WAS_FONT).0,
        }
    }
}

/// Il tipo con cui la scheda manda `name`: intero se i metadati hanno una lista
/// (il menu), reale altrimenti.
fn kind_of(name: &str) -> MavParamType {
    let listed = MetaDb::embedded()
        .get(name)
        .is_some_and(|m| !m.values.is_empty());
    if listed {
        MavParamType::MAV_PARAM_TYPE_INT32
    } else {
        MavParamType::MAV_PARAM_TYPE_REAL32
    }
}

/// Una scheda con i parametri `names`, ognuno con il valore della scheda di
/// riferimento (o `fallback` per quelli che non ha) e il tipo di `kind_of`.
fn board_with(names: &[(String, Option<f32>)]) -> ParamStore {
    let base = gc_core::sim::baseline_params();
    let mut seen = std::collections::HashSet::new();
    let typed: Vec<(&str, f32, MavParamType)> = names
        .iter()
        .filter(|(n, _)| seen.insert(n.clone()))
        .map(|(n, v)| {
            let board = base.iter().find(|(b, _)| b == n).map(|(_, v)| *v);
            (n.as_str(), v.or(board).unwrap_or(1.0), kind_of(n))
        })
        .collect();
    super::store_with(&typed)
}

/// La pagina con una riga di ogni tipo: semplice, modificata, non valida, fuori
/// dall'intervallo, di sola lettura, volatile, con la maschera oltre 2^24, fuori
/// dalla lista, con i contenuti veri più larghi (unità, scelta della lista, nome,
/// nome per esteso, consigliato, numero della scheda) e con un numero più largo
/// del campo.
fn kinds_page(w: &Widest) -> (Parametri, View) {
    let meta = MetaDb::embedded();
    let names: Vec<(String, Option<f32>)> = [
        ("ACRO_YAW_P", None),
        ("BATT_CAPACITY", None),
        ("BATT_LOW_VOLT", None),
        ("RC_SPEED", None),
        ("STAT_BOOTCNT", None),
        ("BARO_FIELD_ELV", None),
        ("BARO1_GND_PRESS", None),
        ("FORMAT_VERSION", None),
        ("LOG_BITMASK", None),
        ("FS_THR_ENABLE", Some(99.0)),
        ("ATC_RAT_RLL_P", Some(f32::MAX)),
        ("ATC_RAT_PIT_P", Some(-1.234_567_8e-5)),
    ]
    .into_iter()
    .map(|(n, v)| (n.to_string(), v))
    .chain([
        (w.unit.clone(), None),
        (w.choice.0.clone(), Some(w.choice.1)),
        (w.what.clone(), None),
        (w.name.clone(), None),
        (w.rec.clone(), None),
        (w.number.clone(), None),
    ])
    .collect();
    let store = board_with(&names);
    let mut page = Parametri::new();
    page.model.choose(&store, meta, "BATT_CAPACITY", 5000.0);
    page.model.commit(&store, meta, "BATT_LOW_VOLT", "abc");
    page.model.choose(&store, meta, "RC_SPEED", 1600.0);
    page.model.choose(&store, meta, "LOG_BITMASK", 33_554_432.0);
    // Il numero più largo della scheda, barrato accanto a una modifica.
    page.model.commit(&store, meta, &w.number, "1");
    // Un valore della scheda più largo del suo posto: va intero nella riga sotto.
    page.model.commit(&store, meta, "ATC_RAT_PIT_P", "0,1");
    (page, view(store, true))
}

/// La pagina con un esito di scrittura di ogni tipo sulle sue righe, la scrittura
/// fermata e una modifica in coda.
fn outcomes_page() -> (Parametri, View) {
    let outcomes: Vec<Result<WriteOutcome, WriteError>> = vec![
        Ok(WriteOutcome::Mismatch {
            wanted: 1234.5,
            got: 1000.0,
        }),
        Ok(WriteOutcome::Interrupted),
        Err(WriteError::Armed),
        Err(WriteError::UnknownParam),
        Err(WriteError::AlreadyPending),
        Err(WriteError::InvalidValue),
        Err(WriteError::Busy),
        Err(WriteError::NoFreshHeartbeat),
    ];
    let base = gc_core::sim::baseline_params();
    let meta = MetaDb::embedded();
    let names: Vec<String> = base
        .iter()
        .map(|(n, _)| n.clone())
        .filter(|n| {
            !super::edits::locked(n, meta.get(n))
                && kind_of(n) == MavParamType::MAV_PARAM_TYPE_REAL32
        })
        .take(outcomes.len() + 3)
        .collect();
    let store = board_with(&names.iter().map(|n| (n.clone(), None)).collect::<Vec<_>>());
    let mut page = Parametri::new();
    for name in &names {
        page.model.edits.set(name, 1234.5);
    }
    page.model.writes.start(&page.model.edits, |_| true);
    page.model.writes.pump(&page.model.edits, None, |_| true);
    // Un Timeout con la sua rilettura tardiva, poi gli altri esiti.
    let mut log: VecDeque<_> = VecDeque::new();
    log.push_back((names[0].clone(), Ok(WriteOutcome::Timeout)));
    log.push_back((names[0].clone(), Ok(WriteOutcome::LateReadback(1000.0))));
    for (name, r) in names[1..].iter().zip(outcomes) {
        log.push_back((name.clone(), r));
    }
    let total = log.len() as u64;
    page.model
        .writes
        .absorb(&log, total, &mut page.model.edits, |_| {
            Some(MavParamType::MAV_PARAM_TYPE_REAL32)
        });
    (page, view(store, true))
}

/// La pagina con un parametro del collegamento che non parte: la scrittura prima di
/// lui non è stata confermata.
fn held_page() -> (Parametri, View) {
    let store = baseline_store();
    let mut page = Parametri::new();
    page.model.edits.set("BATT_CAPACITY", 5000.0);
    page.model.edits.set("MAV_SYSID", 2.0);
    let model = &mut page.model;
    model.writes.start(&model.edits, |_| true);
    model.writes.pump(&model.edits, None, |_| true);
    let mismatch = WriteOutcome::Mismatch {
        wanted: 5000.0,
        got: 3300.0,
    };
    let log = VecDeque::from([("BATT_CAPACITY".to_string(), Ok(mismatch))]);
    model.writes.absorb(&log, 1, &mut model.edits, |_| None);
    assert!(model.writes.pump(&model.edits, None, |_| true).is_empty());
    // Solo le righe modificate: la tabella le mostra tutte e due.
    page.filter = super::edits::Filter::Modified;
    (page, view(store, true))
}

/// Una pagina di prova: come prepararla e i pezzi che devono comparire.
type Setup = fn(&Widest) -> (Parametri, View);

/// La pagina intera, in una finestra di `size`, a regime; prima, se c'è, il clic su
/// `click`.
fn page_shot(
    bench: &Bench,
    (page, view): &mut (Parametri, View),
    size: Vec2,
    ppp: f32,
    click: Option<&str>,
) -> Shot {
    match click {
        Some(text) => bench.click(page, view, size, ppp, text),
        None => bench.settle(page, view, size, ppp),
    }
}

/// Le righe di prova a ogni disposizione: la finestra è alta abbastanza da
/// mostrarle tutte; ogni testo della pagina sta intero.
fn rows_at(full: bool, widths: &[f32]) {
    for (kind, ppp) in passes(full) {
        let mut bench = Bench::new(kind);
        // Un consigliato per due parametri bloccati, diverso dalla scheda: STAT_BOOTCNT
        // ha due pastiglie (sola lettura, diverso), BARO1_GND_PRESS tre (sola lettura,
        // volatile, diverso). Il profilo vero non ne consiglia: qui servono le righe.
        for param in ["STAT_BOOTCNT", "BARO1_GND_PRESS"] {
            bench
                .profile
                .recommended
                .push(gc_core::profile::Recommended {
                    param: param.to_string(),
                    value: 1.0,
                    why: "Prova".to_string(),
                    source: "prova".to_string(),
                    verify: false,
                    kind: None,
                });
        }
        let w = Widest::get();
        let setups: [(Setup, Vec<String>); 3] = [
            (
                kinds_page,
                vec![
                    "NON VALIDO".to_string(),
                    "Fuori dall'intervallo dei metadati".to_string(),
                    "99 · non in elenco".to_string(),
                    "3,4028235e38".to_string(),
                    "Sulla scheda −0,000012345678".to_string(),
                    "SOLA LETTURA".to_string(),
                    "VOLATILE".to_string(),
                    "PROTETTO".to_string(),
                    "DIVERSO".to_string(),
                    w.unit.clone(),
                    w.what.clone(),
                    w.name.clone(),
                    w.rec.clone(),
                ],
            ),
            (
                |_| outcomes_page(),
                vec![
                    "La scheda ha tenuto".to_string(),
                    "Scrittura fermata".to_string(),
                    "Il drone è armato".to_string(),
                ],
            ),
            (|_| held_page(), vec![super::writes::LINK_HELD.to_string()]),
        ];
        for (setup, mine) in &setups {
            for width in widths {
                let mut state = setup(w);
                let shot = page_shot(&bench, &mut state, vec2(*width, TALL), ppp, None);
                let case = format!("righe {width} scala {ppp} {kind:?}");
                let mine: Vec<&str> = mine.iter().map(String::as_str).collect();
                check_all(&shot, &mine, 0, &case);
                // La finestra è alta abbastanza da mostrare intere tutte le righe di
                // prova: nessuna cella esce in altezza dalla sua riga (il disegno della
                // riga è tagliato al rettangolo della riga, più basso di 200 px).
                for d in shot
                    .texts
                    .iter()
                    .filter(|d| d.shown() && d.clip.height() < 200.0)
                {
                    assert!(
                        d.rect.top() >= d.clip.top() - 0.5
                            && d.rect.bottom() <= d.clip.bottom() + 0.5,
                        "{case}: \"{}\" è tagliato in altezza ({:?} fuori da {:?})",
                        d.text,
                        d.rect,
                        d.clip
                    );
                }
            }
        }
    }
}

#[test]
fn every_kind_of_row_is_whole_in_the_three_arrangements() {
    rows_at(false, &TIERS.map(|(w, _)| w));
}

/// La passata completa: i due temi, le quattro scale. La fa il coordinatore al
/// momento dell'unione (`cargo test -p gc-app -- --ignored`).
#[test]
#[ignore = "passata completa: la fa il coordinatore all'unione"]
fn every_kind_of_row_is_whole_in_every_theme_and_scale() {
    rows_at(true, &TIERS.map(|(w, _)| w));
}

/// La pagina a misura vera con una riga scelta: ogni testo intero, e l'essenziale
/// del dettaglio (nome, stato, valore della scheda, modifica e avviso) in vista
/// senza scorrere.
fn page_at(full: bool, sizes: &[(f32, f32)]) {
    for (kind, ppp) in passes(full) {
        let bench = Bench::new(kind);
        for (w, h) in sizes {
            let size = vec2(*w, *h);
            let store = baseline_store();
            let mut page = Parametri::new();
            page.model
                .choose(&store, MetaDb::embedded(), "RC_SPEED", 1600.0);
            page.model.selected = Some("RC_SPEED".to_string());
            page.read_at = Some(SystemTime::now());
            let mut state = (page, view(store, true));
            let shot = page_shot(&bench, &mut state, size, ppp, None);
            let case = format!("pagina {w}×{h} scala {ppp} {kind:?}");
            let warning = "Fuori dall'intervallo dei metadati, da 50 a 490: si può scrivere";
            let display = MetaDb::embedded()
                .get("RC_SPEED")
                .map(|m| m.display_name.clone())
                .expect("RC_SPEED nei metadati");
            check_all(&shot, &["1000 letti", &display, warning], 0, &case);
            // La tabella resta più alta del minimo quando l'altezza lo permette: dalla
            // finestra di partenza in su si vedono intere almeno 6 righe (nomi).
            let names: std::collections::HashSet<String> =
                state.1.store.iter().map(|p| p.name.clone()).collect();
            let rows = shot
                .texts
                .iter()
                .filter(|d| names.contains(&d.text) && d.clip.expand(0.5).contains_rect(d.rect))
                .count();
            assert!(*h < 860.0 || rows >= 6, "{case}: solo {rows} righe intere");
            for text in [
                display.as_str(),
                "Sulla scheda",
                "Modifica",
                "DA SCRIVERE",
                warning,
            ] {
                // Il testo del dettaglio è l'ultimo con quelle parole (la tabella
                // viene prima).
                let d = shot
                    .texts
                    .iter()
                    .filter(|d| d.text.contains(text))
                    .max_by_key(|d| d.order)
                    .unwrap_or_else(|| panic!("{case}: manca \"{text}\""));
                assert!(
                    d.clip.expand(0.5).contains_rect(d.rect),
                    "{case}: \"{text}\" non si vede senza scorrere ({:?} fuori da {:?})",
                    d.rect,
                    d.clip
                );
            }
        }
    }
}

#[test]
fn the_page_is_whole_and_shows_the_essential_detail_in_each_arrangement() {
    page_at(false, &TIERS);
}

#[test]
#[ignore = "passata completa: la fa il coordinatore all'unione"]
fn the_page_is_whole_in_every_theme_and_scale() {
    page_at(true, &[SIZES[0], SIZES[1], TIERS[2]]);
}

/// Lo stato della lettura nei suoi testi più lunghi, accanto alla ricerca o sotto.
fn status_at(full: bool, sizes: &[(f32, f32)]) {
    for (kind, ppp) in passes(full) {
        let bench = Bench::new(kind);
        for (w, h) in sizes {
            for stale in [false, true] {
                let mut store = baseline_store();
                if stale {
                    store.mark_stale();
                }
                let mut page = Parametri::new();
                page.read_at = Some(SystemTime::now());
                let connected = !stale;
                let mut state = (page, view(store, connected));
                let shot = page_shot(&bench, &mut state, vec2(*w, *h), ppp, None);
                let case = format!("stato {w}×{h} scala {ppp} {kind:?} {stale}");
                let piece = if stale {
                    "non aggiornati"
                } else {
                    "scaricamento finito alle"
                };
                check_all(&shot, &["1000 letti", piece], 0, &case);
            }
        }
    }
}

/// Una barra degli strumenti stretta: lo stato non ci sta accanto alla ricerca
/// neanche in due righe e va sotto la barra, intero; la ricerca prende lo spazio.
#[test]
fn the_read_status_goes_under_the_toolbar_when_it_does_not_fit_beside() {
    for kind in [ThemeKind::Dark, ThemeKind::Light] {
        let bench = Bench::new(kind);
        let t = theme::tokens(kind);
        let mut store = baseline_store();
        store.mark_stale();
        let mut page = Parametri::new();
        page.read_at = Some(SystemTime::now());
        let view = view(store, false);
        let status = page.status(&view);
        let room = 300.0;
        let mut beside = None;
        for _ in 0..2 {
            let area = Rect::from_min_size(Pos2::ZERO, vec2(400.0, 100.0));
            bench.paint(vec2(400.0, 100.0), 1.0, Vec::new(), area, |ui, _| {
                beside = Some(super::status_beside(ui, &t, &status, room));
            });
        }
        let (search, galley) = beside.expect("misurato");
        assert!(
            galley.is_none(),
            "{kind:?}: «{status}» accanto in {room} px"
        );
        assert_eq!(search, room.min(super::bars::SEARCH_MAX));
        // Disegnata: lo stato sta sotto la barra, intero.
        let width = 520.0;
        let area = Rect::from_min_size(pos2(20.0, 20.0), vec2(width, 300.0));
        let mut shot = None;
        for _ in 0..3 {
            shot = Some(bench.paint(
                vec2(width + 40.0, 340.0),
                1.0,
                Vec::new(),
                area,
                |ui, cx| {
                    page.toolbar(ui, cx, &view);
                },
            ));
        }
        let shot = shot.expect("disegnata");
        let case = format!("stato sotto la barra {kind:?}");
        check_all(&shot, &["non aggiornati"], 0, &case);
        let d = shot
            .texts
            .iter()
            .find(|d| d.text.contains("non aggiornati"))
            .expect("stato");
        assert!(
            d.rect.top() >= area.top() + super::bars::TOOLS_HEIGHT,
            "{case}: lo stato non è sotto la barra ({:?})",
            d.rect
        );
    }
}

#[test]
fn the_read_status_is_whole_beside_the_search_or_under_it() {
    status_at(false, &TIERS);
}

#[test]
#[ignore = "passata completa: la fa il coordinatore all'unione"]
fn the_read_status_is_whole_in_every_theme_and_scale() {
    status_at(true, &TIERS);
}

/// I motivi per cui "Scrivi sulla scheda" è spento, tutti.
fn reasons() -> Vec<String> {
    use super::model::{params_block, write_block, Pending, UNCONFIRMED};
    let mut out = vec![
        super::writes::write_text(&Err(WriteError::NotConnected)),
        super::writes::write_text(&Err(WriteError::Armed)),
        UNCONFIRMED.to_string(),
    ];
    for state in [
        gc_core::params::Download::Running {
            received: 300,
            total: 1000,
        },
        gc_core::params::Download::Idle,
        gc_core::params::Download::Stale,
    ] {
        out.extend(params_block(&state).map(str::to_string));
    }
    let link = Link {
        connected: true,
        armed: false,
        complete: true,
        confirmed: true,
        params: None,
    };
    for p in [
        Pending {
            busy: true,
            ..Pending::default()
        },
        Pending {
            loading: true,
            ..Pending::default()
        },
        Pending {
            invalid: 1,
            ..Pending::default()
        },
        Pending {
            invalid: 12,
            ..Pending::default()
        },
        Pending::default(),
    ] {
        out.extend(write_block(link, p));
    }
    out
}

/// La barra di scrittura in ogni stato, alle larghezze della tabella nelle tre
/// disposizioni, e a una tabella più stretta della minima.
fn write_bar_at(full: bool) {
    use super::bars::{bar_plan, write_bar, BarState};
    use super::model::Cancel;
    for (kind, ppp) in passes(full) {
        let bench = Bench::new(kind);
        let t = theme::tokens(kind);
        for width in [560.0, 700.0, 840.0, 1000.0] {
            let reasons = reasons();
            let mut states: Vec<BarState> = reasons
                .iter()
                .map(|r| BarState {
                    edits: 12,
                    progress: None,
                    reason: Some(r.as_str()),
                    armed: r.contains("armato"),
                    cancel: Cancel::Clear,
                })
                .collect();
            for (edits, progress) in [(0, None), (1, None), (1000, None), (12, Some((3, 12)))] {
                states.push(BarState {
                    edits,
                    progress,
                    reason: None,
                    armed: false,
                    cancel: Cancel::Stop,
                });
            }
            for s in &states {
                let area = Rect::from_min_size(pos2(20.0, 20.0), vec2(width, 600.0));
                let mut shot = None;
                for _ in 0..3 {
                    shot = Some(bench.paint(
                        vec2(width + 40.0, 640.0),
                        ppp,
                        Vec::new(),
                        area,
                        |ui, _| {
                            let plan = bar_plan(ui, &t, s, ui.available_width());
                            write_bar(ui, &t, s, &plan);
                        },
                    ));
                }
                let case = format!("barra {width} scala {ppp} {kind:?} {:?}", s.reason);
                let mut mine = vec!["Ogni valore viene riletto dalla scheda dopo la scrittura."];
                mine.extend(s.reason);
                let shot = shot.expect("disegnata");
                check_all(&shot, &mine, 0, &case);
                // Annulla a sinistra, "Scrivi sulla scheda" contro il bordo destro.
                let x = |text: &str| {
                    shot.texts
                        .iter()
                        .find(|d| d.text == text)
                        .map(|d| d.rect.left())
                        .unwrap_or_else(|| panic!("{case}: manca \"{text}\""))
                };
                assert!(
                    x("Annulla") < x("Scrivi sulla scheda"),
                    "{case}: ordine dei pulsanti"
                );
            }
        }
    }
}

#[test]
fn the_write_bar_is_whole_in_every_state() {
    write_bar_at(false);
}

#[test]
#[ignore = "passata completa: la fa il coordinatore all'unione"]
fn the_write_bar_is_whole_in_every_theme_and_scale() {
    write_bar_at(true);
}

/// I menu aperti (gruppi e lista dei valori) e la colonna dei gruppi: ogni testo
/// del menu intero, sopra la pagina.
fn menus_at(full: bool) {
    for (kind, ppp) in passes(full) {
        let bench = Bench::new(kind);
        let w = Widest::get();
        // Il menu dei gruppi, aperto sul gruppo con il nome italiano e i conteggi.
        let mut page = Parametri::new();
        page.filter = super::edits::Filter::MetaGroup(Some("BATT_".to_string()));
        let mut state = (page, view(baseline_store(), true));
        let closed = page_shot(&bench, &mut state, vec2(1000.0, 640.0), ppp, None);
        let case = format!("menu dei gruppi scala {ppp} {kind:?}");
        check_all(&closed, &["Gruppo BATT_ · Batteria"], 0, &case);
        let label = closed
            .texts
            .iter()
            .find(|d| d.text.starts_with("Gruppo BATT_"))
            .map(|d| d.text.clone())
            .expect("menu chiuso");
        let open = page_shot(&bench, &mut state, vec2(1000.0, 640.0), ppp, Some(&label));
        let floor = popup_floor(&open, "Tutti i gruppi", &case);
        check_all(
            &open,
            &["Tutti i gruppi", "ATC_ · Controllo assetto · "],
            floor,
            &case,
        );
        // La colonna dei gruppi con un gruppo scelto e i conteggi.
        let mut page = Parametri::new();
        page.model.edits.set("BATT_CAPACITY", 5000.0);
        page.filter = super::edits::Filter::MetaGroup(Some("BATT_".to_string()));
        let mut state = (page, view(baseline_store(), true));
        let shot = page_shot(&bench, &mut state, vec2(1360.0, 860.0), ppp, None);
        let case = format!("colonna dei gruppi scala {ppp} {kind:?}");
        check_all(&shot, &["Batteria", "1 modificato", "diversi"], 0, &case);
        // La lista dei valori più larga, aperta.
        let (name, value) = w.choice.clone();
        let store = board_with(&[(name.clone(), Some(value))]);
        let mut state = (Parametri::new(), view(store, true));
        let shot = page_shot(&bench, &mut state, vec2(1000.0, 640.0), ppp, None);
        let case = format!("lista di {name} scala {ppp} {kind:?}");
        check_all(&shot, &[], 0, &case);
        let short = it_num(value);
        let open = page_shot(&bench, &mut state, vec2(1000.0, 640.0), ppp, Some(&short));
        let floor = popup_floor(&open, &format!("{short} · "), &case);
        check_all(&open, &[&format!("{short} · ")], floor, &case);
    }
}

/// L'ordine da cui comincia il menu aperto che contiene `text`: il riquadro più
/// recente, disegnato prima di quel testo, che lo contiene.
fn popup_floor(shot: &Shot, text: &str, case: &str) -> usize {
    let d = shot
        .texts
        .iter()
        .filter(|d| d.text.contains(text))
        .max_by_key(|d| d.order)
        .unwrap_or_else(|| panic!("{case}: il menu aperto non ha \"{text}\""));
    shot.rects
        .iter()
        .filter(|(r, o)| *o < d.order && r.expand(0.5).contains_rect(d.visible()))
        .map(|(_, o)| *o)
        .max()
        .unwrap_or_else(|| panic!("{case}: manca il fondo del menu"))
}

#[test]
fn the_menus_and_the_group_column_are_whole() {
    menus_at(false);
}

#[test]
#[ignore = "passata completa: la fa il coordinatore all'unione"]
fn the_menus_and_the_group_column_are_whole_in_every_theme_and_scale() {
    menus_at(true);
}

/// Il dettaglio di un numero, di una lista, di una maschera, di un parametro di
/// sola lettura e dei parametri con il nome per esteso e la descrizione più
/// larghi: ogni testo intero.
fn details_at(full: bool) {
    for (kind, ppp) in passes(full) {
        let bench = Bench::new(kind);
        let w = Widest::get();
        let meta = MetaDb::embedded();
        let t = theme::tokens(kind);
        let cases: Vec<(String, Option<f32>)> = vec![
            ("BATT_CAPACITY".to_string(), Some(5000.0)),
            (w.choice.0.clone(), None),
            ("LOG_BITMASK".to_string(), Some(33_554_432.0)),
            ("STAT_BOOTCNT".to_string(), None),
            ("BARO1_GND_PRESS".to_string(), None),
            (w.what.clone(), None),
            (w.rec.clone(), None),
        ];
        for (name, edit) in cases {
            let store = board_with(&[(name.clone(), (name == w.choice.0).then_some(w.choice.1))]);
            let mut model = super::Model::default();
            if let Some(v) = edit {
                model.edits.set(&name, v);
            }
            let p = store.get(&name).expect("sulla scheda");
            let row = model.row(p, meta, &bench.profile);
            for (win, _) in SIZES {
                for width in detail_widths(win) {
                    let area = Rect::from_min_size(pos2(20.0, 20.0), vec2(width, 2400.0));
                    let size = vec2(width + 40.0, 2440.0);
                    let mut shot = None;
                    for _ in 0..3 {
                        shot = Some(bench.paint(size, ppp, Vec::new(), area, |ui, _| {
                            super::detail::detail(ui, &t, &row);
                        }));
                    }
                    let case = format!("dettaglio {name} largo {width} scala {ppp} {kind:?}");
                    check_all(&shot.expect("disegnato"), &[&name], 0, &case);
                }
            }
        }
    }
}

#[test]
fn every_kind_of_detail_is_whole() {
    details_at(false);
}

#[test]
#[ignore = "passata completa: la fa il coordinatore all'unione"]
fn every_kind_of_detail_is_whole_in_every_theme_and_scale() {
    details_at(true);
}

/// Il confronto con un file, con ogni sua parte, sopra la pagina.
fn comparison_at(full: bool, sizes: &[(f32, f32)]) {
    for (kind, ppp) in passes(full) {
        let bench = Bench::new(kind);
        for (w, h) in sizes {
            let store = baseline_store();
            let mut params = gc_core::sim::baseline_params();
            params.retain(|(n, _)| n != "BATT_CAPACITY");
            for (name, value) in &mut params {
                match name.as_str() {
                    "BATT_LOW_VOLT" => *value = 10.8,
                    "STAT_BOOTCNT" => *value = 99.0,
                    _ => {}
                }
            }
            params.push(("NOT_ON_BOARD".to_string(), 1.0));
            let mut page = Parametri::new();
            let c = files::Comparison::new(
                &store,
                MetaDb::embedded(),
                "ieri.parm".to_string(),
                &params,
                Some("14:58:03".to_string()),
            );
            page.comparison = Some(c);
            let mut state = (page, view(store, true));
            let shot = page_shot(&bench, &mut state, vec2(*w, *h), ppp, None);
            let case = format!("confronto {w}×{h} scala {ppp} {kind:?}");
            let floor = popup_floor(&shot, "Confronto con un file", &case);
            check_all(
                &shot,
                &[
                    "Confronto con un file",
                    "BATT_LOW_VOLT",
                    "DIVERSI",
                    "Chiudi",
                ],
                floor,
                &case,
            );
        }
    }
}

#[test]
fn the_comparison_window_is_whole() {
    comparison_at(false, &SIZES);
}

#[test]
#[ignore = "passata completa: la fa il coordinatore all'unione"]
fn the_comparison_window_is_whole_in_every_theme_and_scale() {
    comparison_at(true, &SIZES);
}

/// La finestra del confronto ha una misura fissa: passando sui suoi bordi e sui suoi
/// angoli il puntatore non mostra mai la freccia del ridimensionamento.
#[test]
fn the_comparison_window_has_no_resize_border() {
    let kind = ThemeKind::Dark;
    let ctx = egui::Context::default();
    theme::install_fonts(&ctx);
    theme::apply(&ctx, kind);
    let t = theme::tokens(kind);
    let c = files::Comparison::new(
        &baseline_store(),
        MetaDb::embedded(),
        "ieri.parm".to_string(),
        &gc_core::sim::baseline_params(),
        Some("14:58:03".to_string()),
    );
    let screen = Rect::from_min_size(Pos2::ZERO, vec2(1360.0, 860.0));
    let frame = |events: Vec<Event>| {
        let input = egui::RawInput {
            screen_rect: Some(screen),
            events,
            ..Default::default()
        };
        ctx.run_ui(input, |ui| {
            files::comparison_window(ui.ctx(), &t, &c);
        })
    };
    for _ in 0..3 {
        frame(Vec::new()).textures_delta.clear();
    }
    let window = ctx
        .memory(|m| {
            let top = m.areas().top_layer_id(egui::Order::Middle)?;
            m.area_rect(top.id)
        })
        .expect("finestra disegnata");
    let (l, r, top, b) = (window.left(), window.right(), window.top(), window.bottom());
    let (cx, cy) = (window.center().x, window.center().y);
    for d in [-2.0, 0.0, 2.0] {
        for at in [
            pos2(l + d, cy),
            pos2(r + d, cy),
            pos2(cx, top + d),
            pos2(cx, b + d),
            pos2(l + d, top + d),
            pos2(r + d, top + d),
            pos2(l + d, b + d),
            pos2(r + d, b + d),
        ] {
            let mut out = frame(vec![Event::PointerMoved(at)]);
            out.textures_delta.clear();
            let icon = out.platform_output.cursor_icon;
            let name = format!("{icon:?}");
            assert!(
                !name.starts_with("Resize"),
                "{name} a {at:?}, finestra {window:?}"
            );
        }
    }
}

// ---------------------------------------------------------------------------
// Le soglie delle disposizioni, a larghezze frazionarie intorno a ognuna.
// ---------------------------------------------------------------------------

/// La disposizione della pagina in una finestra larga `w`, con le larghezze delle
/// colonne misurate nel banco.
fn arrangement_at(bench: &Bench, w: f32, ppp: f32) -> super::Arrangement {
    let mut out = super::Arrangement::Stacked;
    for _ in 0..2 {
        let area = Rect::from_min_size(Pos2::ZERO, vec2(w, 600.0));
        bench.paint(vec2(w, 600.0), ppp, Vec::new(), area, |ui, cx| {
            let widths = super::table::Widths::measure(ui, cx.tokens, cx.profile);
            let work = w - RAIL_WIDTH - 2.0 * SIDE;
            out = super::arrangement(work, super::table::min_width(&widths));
        });
    }
    out
}

/// La larghezza di finestra (a 1/64 di punto) dove la disposizione passa da
/// `below` a un'altra, cercata tra `low` e `high`.
fn threshold(
    bench: &Bench,
    ppp: f32,
    below: super::Arrangement,
    (mut low, mut high): (f32, f32),
) -> f32 {
    assert_eq!(arrangement_at(bench, low, ppp), below);
    assert_ne!(arrangement_at(bench, high, ppp), below);
    while high - low > 1.0 / 64.0 {
        let mid = (low + high) / 2.0;
        if arrangement_at(bench, mid, ppp) == below {
            low = mid;
        } else {
            high = mid;
        }
    }
    high
}

/// La pagina mostra la colonna "Cosa fa" in una finestra larga `w`.
fn shows_what(bench: &Bench, w: f32, ppp: f32) -> bool {
    let mut state = (Parametri::new(), view(baseline_store(), true));
    let shot = page_shot(bench, &mut state, vec2(w, 860.0), ppp, None);
    shot.texts.iter().any(|d| d.text == "COSA FA")
}

/// "Cosa fa" non va e viene durante uno scaricamento: la regola guarda i nomi per
/// esteso di tutti i metadati, non i parametri arrivati finora.
#[test]
fn the_what_column_does_not_depend_on_the_parameters_read_so_far() {
    let bench = Bench::new(ThemeKind::Dark);
    let partial = || {
        let params = gc_core::sim::baseline_params();
        let few: Vec<(String, f32)> = params.into_iter().take(20).collect();
        super::store_from(&few)
    };
    for w in [1360.0, 1700.0, 1800.0, 1920.0, 2400.0] {
        let shows = |store: ParamStore| {
            let mut state = (Parametri::new(), view(store, true));
            let shot = page_shot(&bench, &mut state, vec2(w, 860.0), 1.0, None);
            shot.texts.iter().any(|d| d.text == "COSA FA")
        };
        let all = shows(baseline_store());
        println!("Cosa fa a {w} px: {all}");
        assert_eq!(shows(partial()), all, "{w} px");
        assert_eq!(shows(ParamStore::new()), all, "{w} px");
    }
}

/// La larghezza di finestra (a 1/16 di punto) da cui compare "Cosa fa", tra `low`
/// (senza) e `high` (con).
fn what_threshold(bench: &Bench, ppp: f32, (mut low, mut high): (f32, f32)) -> f32 {
    assert!(!shows_what(bench, low, ppp));
    assert!(shows_what(bench, high, ppp));
    while high - low > 1.0 / 16.0 {
        let mid = (low + high) / 2.0;
        if shows_what(bench, mid, ppp) {
            high = mid;
        } else {
            low = mid;
        }
    }
    high
}

/// Le finestre intorno alle soglie delle disposizioni (e a quella dei pulsanti
/// compatti, 960 px di area di lavoro): ogni testo della pagina intero.
fn thresholds_at(full: bool) {
    for (kind, ppp) in passes(full) {
        let bench = Bench::new(kind);
        let column = threshold(&bench, ppp, super::Arrangement::Stacked, (1000.0, 1500.0));
        let wide = threshold(&bench, ppp, super::Arrangement::Column, (column, 2400.0));
        let compact = super::COMPACT_TOOLS + RAIL_WIDTH + 2.0 * SIDE;
        // "Cosa fa" si cerca solo nella passata completa: ogni prova disegna la
        // pagina intera, e la ricerca ne fa una ventina.
        let what = full.then(|| what_threshold(&bench, ppp, (wide, 2400.0)));
        println!(
            "soglie a scala {ppp}: colonna {column}, affiancata {wide}, pulsanti {compact}, Cosa fa {what:?}"
        );
        let offsets: &[f32] = if full {
            &[-1.0, -0.5, -0.25, 0.0, 0.25, 0.5, 1.0]
        } else {
            &[-0.25, 0.0, 0.25]
        };
        for edge in [column, wide, compact].into_iter().chain(what) {
            for d in offsets {
                let w = edge + d;
                let store = baseline_store();
                let mut page = Parametri::new();
                page.model
                    .choose(&store, MetaDb::embedded(), "BATT_CAPACITY", 5000.0);
                page.model.selected = Some("BATT_CAPACITY".to_string());
                page.read_at = Some(SystemTime::now());
                let mut state = (page, view(store, true));
                let shot = page_shot(&bench, &mut state, vec2(w, 860.0), ppp, None);
                let case = format!("soglia {w} scala {ppp} {kind:?}");
                check_all(&shot, &["BATT_CAPACITY"], 0, &case);
            }
        }
    }
}

#[test]
fn the_page_is_whole_around_each_layout_threshold() {
    thresholds_at(false);
}

#[test]
#[ignore = "passata completa: la fa il coordinatore all'unione"]
fn the_page_is_whole_around_each_layout_threshold_in_every_theme_and_scale() {
    thresholds_at(true);
}

/// Le colonne tengono i contenuti veri più larghi: ogni unità e ogni nome dei
/// metadati, ogni numero della scheda di riferimento accanto a una modifica, ogni
/// numero consigliato del profilo.
#[test]
fn the_columns_hold_the_widest_real_contents() {
    use super::table::{Widths, PAD};
    let bench = Bench::new(ThemeKind::Dark);
    let w = Widest::get();
    let meta = MetaDb::embedded();
    let mut widths = None;
    for _ in 0..2 {
        let area = Rect::from_min_size(Pos2::ZERO, vec2(800.0, 600.0));
        bench.paint(vec2(800.0, 600.0), 1.0, Vec::new(), area, |ui, cx| {
            widths = Some(Widths::measure(ui, cx.tokens, cx.profile));
        });
    }
    let widths = widths.expect("misurate");
    let names = meta_names();
    let units: Vec<(String, (Face, f32))> = names
        .iter()
        .filter_map(|n| meta.get(n)?.units.clone())
        .map(|u| (u, super::table::UNIT_FONT))
        .collect();
    let all_names: Vec<(String, (Face, f32))> = names
        .iter()
        .map(|n| (n.clone(), super::table::NAME_FONT))
        .collect();
    let board: Vec<(String, (Face, f32))> = gc_core::sim::baseline_params()
        .iter()
        .map(|(_, v)| (it_num(*v), super::table::WAS_FONT))
        .collect();
    let max =
        |items: &[(String, (Face, f32))]| widths_of(&bench, items).into_iter().fold(0.0, f32::max);
    assert!(max(&units) <= widths.unit - 2.0 * PAD + 0.01);
    assert!(max(&all_names) <= widths.name - PANEL_PAD - PAD + 0.01);
    assert!(max(&board) <= widths.was + 0.01);
    println!(
        "più larghi: unità di {} ({:.1}), nome {} ({:.1}), numero della scheda di {} \
         ({:.1}), scelta di {} = {}, nome per esteso di {}, consigliato di {}; colonne {:?}",
        w.unit,
        max(&units),
        w.name,
        max(&all_names),
        w.number,
        max(&board),
        w.choice.0,
        w.choice.1,
        w.what,
        w.rec,
        widths
    );
}
