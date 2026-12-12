//! Le prove di disposizione hanno una sola macchina: qui si raccolgono i testi e le
//! forme di un disegno (`shapes`) e si crea il contesto egui a una scala (`context`,
//! `ppp`), per le pagine e per la barra in alto e il piè di pagina (`shell.rs`).
//!
//! Per le prove di disposizione delle pagine: un disegno della pagina dentro il posto
//! che il guscio le lascia (binario, barra in alto, piè di pagina, margini dell'area
//! di lavoro; `Chrome`), alto quanto serve (`draw`, le pagine che scorrono) o quanto
//! la finestra (`draw_fixed`, la schermata di volo), e le regole che ogni testo
//! disegnato deve rispettare (DESIGN.md, Don't: nessun testo accorciato o
//! sovrapposto): `check` per le pagine fatte di pannelli e righe, `check_overlay` per
//! i disegni con scritte sopra altre forme.

use eframe::egui::epaint::{ClippedShape, RectShape, TextShape};
use eframe::egui::style::ScrollStyle;
use eframe::egui::{
    self, pos2, vec2, CentralPanel, Frame, Margin, Panel, Pos2, Rect, Shape, Ui, Vec2,
};

use crate::app::{RAIL_NARROW, RAIL_WIDTH};
use crate::shell::{BAR_HEIGHT, FOOTER_HEIGHT};
use crate::theme::{self, ThemeKind};

/// Le finestre provate: la minima e quella di partenza.
pub const SIZES: [Vec2; 2] = [vec2(1000.0, 640.0), vec2(1360.0, 860.0)];
/// Il limite delle attese su una condizione nelle prove con i thread veri (il
/// motore delle tessere, la rete finta): solo per non restare fermi se la condizione
/// non arriva mai, mai un tempo da rispettare. Largo, perché sotto carico (le prove
/// dell'applicazione intera girano insieme, ognuna con il suo motore) i thread
/// possono aspettare secondi prima di girare; è lo stesso del timeout di
/// fallimento delle richieste (30 s).
pub const WAIT_LIMIT: std::time::Duration = std::time::Duration::from_secs(30);
/// Le scale di Windows provate (pixel per punto).
pub const SCALES: [f32; 4] = [1.0, 1.25, 1.5, 2.0];

/// Il guscio attorno alla pagina: la larghezza del binario e i margini dell'area di
/// lavoro, ai lati e sopra e sotto.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Chrome {
    pub rail: f32,
    pub side: f32,
    pub top: f32,
}

impl Chrome {
    /// Le pagine comuni: binario largo, margini 22 ai lati e 20 sopra e sotto.
    pub const PAGES: Chrome = Chrome {
        rail: RAIL_WIDTH,
        side: 22.0,
        top: 20.0,
    };
    /// La schermata di volo: binario stretto, margini di 14 su tutti i lati.
    pub const FLIGHT: Chrome = Chrome {
        rail: RAIL_NARROW,
        side: 14.0,
        top: 14.0,
    };

    fn margin(self) -> Margin {
        Margin {
            left: self.side as i8,
            right: self.side as i8,
            top: self.top as i8,
            bottom: self.top as i8,
        }
    }
}

/// Il guscio finto delle prove: binario, barra in alto e piè di pagina vuoti, e
/// l'area di lavoro con i margini di `chrome`, dove `body` disegna la pagina.
/// Restituisce l'area della pagina e l'altezza di quello che ha disegnato.
fn shell(ui: &mut Ui, chrome: Chrome, bar: f32, body: &mut impl FnMut(&mut Ui)) -> (Rect, f32) {
    let mut area = Rect::NOTHING;
    let mut height = 0.0;
    crate::app::rail_panel(chrome.rail)
        .frame(Frame::NONE)
        .show(ui, |_| {});
    Panel::top("topbar")
        .exact_size(BAR_HEIGHT)
        .frame(Frame::NONE)
        .show(ui, |_| {});
    Panel::bottom("footer")
        .exact_size(FOOTER_HEIGHT)
        .frame(Frame::NONE)
        .show(ui, |_| {});
    let frame = Frame::new().inner_margin(chrome.margin());
    CentralPanel::default().frame(frame).show(ui, |ui| {
        let full = ui.max_rect();
        area = Rect::from_min_max(full.min, pos2(full.right() - bar, full.bottom()));
        ui.set_max_width(full.width() - bar);
        let top = ui.cursor().top();
        ui.vertical(|ui| body(ui));
        height = ui.min_rect().bottom() - top;
    });
    (area, height)
}
/// L'altezza dello schermo del disegno: la pagina intera ci sta senza scorrere.
const TALL: f32 = 20_000.0;
/// Le icone sono quadrati da 14-18 px: una forma a linea più piccola di così è
/// un'icona, e non deve toccare un testo.
const ICON_MAX: f32 = 24.0;

/// Un testo disegnato: dove sta, dove è ritagliato, che cosa si vede, se è accorciato.
#[derive(Clone, Debug, PartialEq)]
pub struct Drawn {
    /// L'unione di `rows`.
    pub rect: Rect,
    /// Il posto di ogni riga con lettere, senza il rientro della prima
    /// (`PlacedRow::rect_without_leading_space`): un'etichetta che continua
    /// dopo una pastiglia in un `horizontal_wrapped` ha l'origine del galley
    /// all'inizio della riga, ma lì non ha lettere. I controlli di
    /// sovrapposizione guardano le righe.
    pub rows: Vec<Rect>,
    pub clip: Rect,
    pub text: String,
    pub elided: bool,
}

/// Un disegno della pagina.
pub struct Shot {
    pub texts: Vec<Drawn>,
    /// I rettangoli (pannelli, pastiglie, pulsanti, righe evidenziate).
    pub frames: Vec<Rect>,
    /// I filetti, orizzontali o verticali.
    pub lines: Vec<[Pos2; 2]>,
    /// Le icone e le altre forme a linea piccole.
    pub icons: Vec<Rect>,
    /// I rettangoli delle linee aperte piccole (`Shapes::open`).
    pub open: Vec<Rect>,
    /// Il posto della pagina: da sinistra a destra e, con `draw`, dall'alto in giù
    /// senza fine; con `draw_fixed` fino al fondo vero dell'area di lavoro.
    pub area: Rect,
    /// L'altezza di quello che la pagina ha disegnato.
    pub height: f32,
}

impl Shot {
    /// Il pezzo del disegno dentro `rect`: i testi, i rettangoli, i filetti e le icone
    /// che lo toccano, con l'area uguale a `rect`. Serve a dare a ogni parte di una
    /// pagina le sue regole (`check` per un riquadro, le prove di geometria per un
    /// disegno), con `check_overlay` che resta su tutta la pagina.
    pub fn cut(&self, rect: Rect) -> Shot {
        let texts = self
            .texts
            .iter()
            .filter(|d| d.rect.intersects(rect))
            .cloned()
            .collect();
        let touching = |r: &&Rect| r.intersects(rect);
        let lines = self
            .lines
            .iter()
            .filter(|[p, q]| Rect::from_two_pos(*p, *q).intersects(rect))
            .copied()
            .collect();
        Shot {
            texts,
            frames: self.frames.iter().filter(touching).copied().collect(),
            lines,
            icons: self.icons.iter().filter(touching).copied().collect(),
            open: self.open.iter().filter(touching).copied().collect(),
            area: rect,
            height: rect.height(),
        }
    }
}

/// Le forme di un disegno che contano per le regole.
#[derive(Default)]
pub struct Shapes {
    pub texts: Vec<Drawn>,
    pub frames: Vec<Rect>,
    pub lines: Vec<[Pos2; 2]>,
    pub icons: Vec<Rect>,
    /// Il rettangolo di ogni linea aperta piccola (una spunta, una croce, un
    /// arco): un testo che ci entra deve stare tutto dentro il rettangolo delle
    /// linee aperte che gli stanno vicine (`open_box_ok`).
    pub open: Vec<Rect>,
}

/// Raccoglie testi, rettangoli, filetti e icone dalle forme di un disegno.
pub fn shapes(output: &[ClippedShape]) -> Shapes {
    let mut out = Shapes::default();
    for ClippedShape {
        clip_rect, shape, ..
    } in output
    {
        collect(*clip_rect, shape, &mut out);
    }
    out
}

fn collect(clip: Rect, shape: &Shape, shot: &mut Shapes) {
    match shape {
        Shape::Vec(shapes) => {
            for shape in shapes {
                collect(clip, shape, shot);
            }
        }
        Shape::Text(TextShape { pos, galley, .. }) if !galley.is_empty() => {
            let text: String = galley.rows.iter().map(|r| r.row.text()).collect();
            let rows: Vec<Rect> = galley
                .rows
                .iter()
                .filter(|r| !r.row.text().trim().is_empty())
                .map(|r| r.rect_without_leading_space().translate(pos.to_vec2()))
                .collect();
            if !text.trim().is_empty() {
                shot.texts.push(Drawn {
                    rect: rows.iter().copied().fold(Rect::NOTHING, |a, b| a.union(b)),
                    rows,
                    clip,
                    text,
                    elided: galley.elided,
                });
            }
        }
        // Le forme tutte fuori dal loro ritaglio non si vedono (le righe di un elenco che
        // scorre, oltre il suo bordo) e non contano, e di un rettangolo conta solo la parte
        // dentro il ritaglio; i testi le tengono intere, con il ritaglio (un testo tagliato
        // lo prende la regola del ritaglio).
        // Un rettangolo che tocca soltanto il bordo del ritaglio non lascia una striscia
        // vuota: rimpicciolita sarebbe rovescia, e darebbe falsi «a cavallo».
        Shape::Rect(RectShape { rect, .. }) if rect.is_positive() => {
            let visible = rect.intersect(clip);
            if visible.is_positive() {
                shot.frames.push(visible);
            }
        }
        // Solo i filetti, orizzontali o verticali: le linee oblique sono disegni (il
        // drone, i grafici), con le loro etichette accanto di proposito.
        Shape::LineSegment { points: [p, q], .. }
            if ((p.x - q.x).abs() < 0.5 || (p.y - q.y).abs() < 0.5)
                && Rect::from_two_pos(*p, *q).intersects(clip) =>
        {
            shot.lines.push([*p, *q]);
        }
        // Una linea aperta senza riempimento (un arco, una freccia, un segno di
        // spunta) conta per il suo tratto, ogni segmento largo quanto la linea, e
        // per il suo rettangolo (`Shapes::open`): un testo che ci entra deve stare
        // tutto dentro il rettangolo delle linee aperte che gli stanno vicine
        // (`open_box_ok`). Così la lettera di un'elica fra le due frecce del
        // verso passa, e un testo che sconfina nell'angolo vuoto di un'icona no.
        // Le forme chiuse o piene contano intere.
        Shape::Path(path) => {
            let bounds = Rect::from_points(&path.points);
            if bounds.width() <= ICON_MAX && bounds.height() <= ICON_MAX && bounds.intersects(clip)
            {
                if path.closed || path.fill != egui::Color32::TRANSPARENT {
                    shot.icons.push(bounds);
                } else {
                    shot.open.push(bounds);
                    let half = (path.stroke.width / 2.0).max(0.5);
                    for pair in path.points.windows(2) {
                        if let [p, q] = pair {
                            shot.icons.push(Rect::from_two_pos(*p, *q).expand(half));
                        }
                    }
                }
            }
        }
        Shape::Circle(c)
            if c.radius * 2.0 <= ICON_MAX
                && Rect::from_center_size(c.center, Vec2::splat(c.radius * 2.0))
                    .intersects(clip) =>
        {
            shot.icons.push(Rect::from_center_size(
                c.center,
                Vec2::splat(c.radius * 2.0),
            ));
        }
        _ => {}
    }
}

/// La chiave, nei dati del contesto egui, dei pixel per punto con cui disegnare.
const PPP: &str = "pixel-per-punto-pagine";

/// I pixel per punto con cui disegnare in un contesto fatto da `context`.
pub fn ppp(ctx: &egui::Context) -> f32 {
    ctx.data(|d| d.get_temp::<f32>(egui::Id::NULL.with(PPP)).unwrap_or(1.0))
}

/// Un contesto egui con i caratteri caricati, nel tema scelto, a `ppp` pixel per punto.
pub fn context(kind: ThemeKind, ppp: f32) -> egui::Context {
    let ctx = egui::Context::default();
    ctx.data_mut(|d| d.insert_temp(egui::Id::NULL.with(PPP), ppp));
    theme::install_fonts(&ctx);
    theme::apply(&ctx, kind);
    let mut output = ctx.run_ui(Default::default(), |_| {});
    output.textures_delta.clear();
    ctx
}

/// Un disegno della pagina in una finestra larga `size.x`: la pagina sta nell'area di
/// lavoro, larga come quella vera meno la barra di scorrimento quando la pagina non
/// ci sta in altezza (`scroll` è lo stile della barra della pagina), e alta quanto
/// serve, così si vede tutta. Si disegna finché due disegni di fila sono uguali.
pub fn draw(
    ctx: &egui::Context,
    size: Vec2,
    scroll: ScrollStyle,
    mut body: impl FnMut(&mut Ui),
) -> Shot {
    let chrome = Chrome::PAGES;
    let viewport = size.y - BAR_HEIGHT - FOOTER_HEIGHT - 2.0 * chrome.top;
    let screen = vec2(size.x, TALL);
    let first = draw_once(ctx, screen, chrome, 0.0, &mut body);
    let bar = if first.height > viewport {
        scroll.allocated_width()
    } else {
        0.0
    };
    let mut shot = settle(ctx, screen, chrome, bar, &mut body);
    // L'area è alta senza fine: la pagina non scorre mai, si vede tutta.
    shot.area.max.y = f32::INFINITY;
    shot
}

/// Come `draw`, ma lo schermo è alto `size.y`: per le pagine che riempiono lo spazio
/// invece di scorrere. `Shot::area` è il rettangolo vero della pagina, dentro il
/// guscio `chrome`.
pub fn draw_fixed(
    ctx: &egui::Context,
    size: Vec2,
    chrome: Chrome,
    mut body: impl FnMut(&mut Ui),
) -> Shot {
    settle(ctx, size, chrome, 0.0, &mut body)
}

/// Si disegna finché due disegni di fila sono uguali.
fn settle(
    ctx: &egui::Context,
    screen: Vec2,
    chrome: Chrome,
    bar: f32,
    body: &mut impl FnMut(&mut Ui),
) -> Shot {
    let mut shot = draw_once(ctx, screen, chrome, bar, body);
    for _ in 0..3 {
        let next = draw_once(ctx, screen, chrome, bar, body);
        let same = next.texts.len() == shot.texts.len()
            && next
                .texts
                .iter()
                .zip(&shot.texts)
                .all(|(a, b)| a.rect == b.rect && a.text == b.text);
        shot = next;
        if same {
            return shot;
        }
    }
    panic!("il disegno della pagina non si ferma");
}

fn draw_once(
    ctx: &egui::Context,
    screen: Vec2,
    chrome: Chrome,
    bar: f32,
    body: &mut impl FnMut(&mut Ui),
) -> Shot {
    let ppp = ppp(ctx);
    let mut input = egui::RawInput {
        screen_rect: Some(Rect::from_min_size(pos2(0.0, 0.0), screen)),
        ..Default::default()
    };
    input
        .viewports
        .entry(egui::ViewportId::ROOT)
        .or_default()
        .native_pixels_per_point = Some(ppp);
    let mut area = Rect::NOTHING;
    let mut height = 0.0;
    let mut output = ctx.run_ui(input, |ui| {
        (area, height) = shell(ui, chrome, bar, body);
    });
    output.textures_delta.clear();
    assert_eq!(ctx.pixels_per_point(), ppp, "scala dello schermo");
    let found = shapes(&output.shapes);
    Shot {
        texts: found.texts,
        frames: found.frames,
        lines: found.lines,
        icons: found.icons,
        open: found.open,
        area,
        height,
    }
}

/// Le regole per i disegni con scritte sopra altre forme (HUD, strumenti, mappa):
/// ogni testo intero (mai accorciato), dentro il suo ritaglio e dentro l'area;
/// nessun testo sopra un altro, tranne le copie dello stesso testo spostate di al
/// più 2 px (il contorno); nessun testo sopra un'icona. Le regole dei filetti e dei
/// rettangoli di `check` qui non valgono: le sostituiscono le prove di geometria di
/// ogni parte. Per i pannelli di widget comuni (righe, pulsanti, campi, il riquadro
/// di collegamento) si usa `check`, più severa; su una pagina con parti di tutti e
/// due i tipi, `check_overlay` sulla pagina intera e `check` sul pezzo di ogni
/// pannello (`Shot::cut`).
pub fn check_overlay(shot: &Shot, case: &str) {
    assert!(!shot.texts.is_empty(), "{case}: nessun testo");
    for d in &shot.texts {
        assert!(!d.elided, "{case}: \"{}\" è accorciato", d.text);
        assert!(
            d.clip.expand(0.5).contains_rect(d.rect),
            "{case}: \"{}\" esce dal suo ritaglio ({:?} fuori da {:?})",
            d.text,
            d.rect,
            d.clip
        );
        assert!(
            shot.area.expand(0.5).contains_rect(d.rect),
            "{case}: \"{}\" esce dall'area ({:?} fuori da {:?})",
            d.text,
            d.rect,
            shot.area
        );
    }
    // Due copie dello stesso testo fanno parte di un contorno se c'è una copia (il
    // testo vero) da cui tutte e due sono spostate di al più `HALO_SHIFT`. La regola
    // accetta anche lo stesso testo disegnato due volte quasi nello stesso posto
    // senza essere un contorno (un doppio disegno): si vede come un testo solo, un
    // po' più spesso, e nessuna parola ne copre un'altra.
    let near = |a: &Drawn, b: &Drawn| {
        a.text == b.text
            && (a.rect.size() - b.rect.size()).length() < 0.01
            && (a.rect.min - b.rect.min).length() <= HALO_SHIFT + 0.01
    };
    for (i, a) in shot.texts.iter().enumerate() {
        let inner = a.rect.shrink(0.5);
        for b in &shot.texts[i + 1..] {
            let halo = shot.texts.iter().any(|c| near(a, c) && near(b, c));
            assert!(
                halo || !inner.intersects(b.rect.shrink(0.5)),
                "{case}: \"{}\" si sovrappone a \"{}\"",
                a.text,
                b.text
            );
        }
        for icon in &shot.icons {
            assert!(
                !icon.shrink(0.5).intersects(inner),
                "{case}: \"{}\" tocca un'icona {icon:?}",
                a.text
            );
        }
        open_box_ok(shot, case, a, a.rect);
    }
}

/// Quanto può essere spostata una copia dello stesso testo che fa da contorno.
const HALO_SHIFT: f32 = 2.0;

/// Le regole: ogni testo intero (mai accorciato), dentro il suo ritaglio e dentro la
/// pagina; nessun testo sopra un altro; nessun testo a cavallo del bordo di un
/// rettangolo, attraversato da un filetto o sopra un'icona.
pub fn check(shot: &Shot, case: &str) {
    assert!(!shot.texts.is_empty(), "{case}: nessun testo");
    for d in &shot.texts {
        assert!(!d.elided, "{case}: \"{}\" è accorciato", d.text);
        assert!(
            d.clip.expand(0.5).contains_rect(d.rect),
            "{case}: \"{}\" esce dal suo ritaglio ({:?} fuori da {:?})",
            d.text,
            d.rect,
            d.clip
        );
        assert!(
            d.rect.left() >= shot.area.left() - 0.5 && d.rect.right() <= shot.area.right() + 0.5,
            "{case}: \"{}\" esce dalla pagina ({:?})",
            d.text,
            d.rect
        );
    }
    for (i, a) in shot.texts.iter().enumerate() {
        for row in &a.rows {
            check_row(shot, case, a, *row, &shot.texts[i + 1..]);
        }
    }
}

/// Le regole di una riga `row` del testo `a`: non sopra le righe dei testi
/// `later`, non a cavallo di un rettangolo, non attraversata da un filetto,
/// non sopra un'icona.
fn check_row(shot: &Shot, case: &str, a: &Drawn, row: Rect, later: &[Drawn]) {
    let inner = row.shrink(0.5);
    for b in later {
        assert!(
            !b.rows.iter().any(|r| inner.intersects(r.shrink(0.5))),
            "{case}: \"{}\" si sovrappone a \"{}\"",
            a.text,
            b.text
        );
    }
    for f in &shot.frames {
        let inside = f.expand(0.5).contains_rect(row);
        let apart = !f.shrink(0.5).intersects(row);
        assert!(
            inside || apart,
            "{case}: \"{}\" sta a cavallo di un rettangolo {f:?}",
            a.text
        );
    }
    for [p, q] in &shot.lines {
        let line = Rect::from_two_pos(*p, *q);
        assert!(
            !line.intersects(inner),
            "{case}: \"{}\" è attraversato da un filetto {line:?}",
            a.text
        );
    }
    for icon in &shot.icons {
        assert!(
            !icon.shrink(0.5).intersects(inner),
            "{case}: \"{}\" tocca un'icona {icon:?}",
            a.text
        );
    }
    open_box_ok(shot, case, a, row);
}

/// La regola dei rettangoli delle linee aperte: la riga `row` del testo `a`
/// che entra nel rettangolo di una linea aperta sta tutta dentro il rettangolo
/// che contiene le linee aperte vicine, entro l'altezza della riga. La lettera
/// fra le due frecce del verso di un'elica ha le due frecce vicine, ai due
/// lati, e sta dentro il loro rettangolo; un testo accostato a una spunta che
/// ne sconfina nell'angolo vuoto ha vicina solo lei, e non ci sta dentro.
/// Limite accettato: passa un testo tutto dentro il riquadro di una sola linea
/// aperta, o fra due linee aperte vicine che ne tocca gli angoli vuoti (la
/// stessa forma della lettera fra le frecce); il Quad X non ne ha.
fn open_box_ok(shot: &Shot, case: &str, a: &Drawn, row: Rect) {
    let inner = row.shrink(0.5);
    if !shot.open.iter().any(|b| b.shrink(0.5).intersects(inner)) {
        return;
    }
    let near = row.expand(row.height());
    let all = shot
        .open
        .iter()
        .filter(|b| b.intersects(near))
        .fold(Rect::NOTHING, |u, b| u.union(*b));
    assert!(
        all.expand(0.5).contains_rect(row),
        "{case}: \"{}\" sconfina nel riquadro di un'icona {all:?}",
        a.text
    );
}

/// Il disegno si fa davvero alla larghezza della finestra: le prove scrivono nel caso
/// quale finestra e scala stanno guardando.
pub fn case(size: Vec2, kind: ThemeKind, ppp: f32, what: &str) -> String {
    format!("{}×{}, {kind:?}, scala {ppp}, {what}", size.x, size.y)
}

#[cfg(test)]
mod tests {
    use eframe::egui::{Label, RichText};

    use super::*;

    /// Le regole bocciano davvero: un testo accorciato, due testi uno sopra l'altro, un
    /// testo a cavallo di un rettangolo o attraversato da un filetto.
    #[test]
    fn the_rules_reject_cut_overlapping_and_straddling_text() {
        let ctx = context(ThemeKind::Dark, 1.0);
        let size = SIZES[0];
        let long = "Un testo lungo che non ci sta in cento punti di larghezza";
        let fails = |body: &mut dyn FnMut(&mut Ui)| {
            let shot = draw(&ctx, size, ScrollStyle::solid(), body);
            std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| check(&shot, "prova")))
                .is_err()
        };
        assert!(!fails(&mut |ui: &mut Ui| {
            ui.label(long);
        }));
        assert!(fails(&mut |ui: &mut Ui| {
            ui.set_max_width(100.0);
            ui.add(Label::new(long).truncate());
        }));
        assert!(fails(&mut |ui: &mut Ui| {
            let at = ui.cursor().min;
            ui.painter().text(
                at,
                egui::Align2::LEFT_TOP,
                "Primo",
                Default::default(),
                egui::Color32::WHITE,
            );
            ui.painter().text(
                at + vec2(10.0, 2.0),
                egui::Align2::LEFT_TOP,
                "Secondo",
                Default::default(),
                egui::Color32::WHITE,
            );
        }));
        assert!(fails(&mut |ui: &mut Ui| {
            let r = ui.label(RichText::new(long)).rect;
            ui.painter()
                .rect_filled(r.translate(vec2(40.0, 0.0)), 0.0, egui::Color32::RED);
        }));
        assert!(fails(&mut |ui: &mut Ui| {
            let r = ui.label(long).rect;
            ui.painter()
                .hline(r.x_range(), r.center().y, (1.0, egui::Color32::RED));
        }));
    }

    /// Una linea aperta piccola conta per il suo tratto e per il suo rettangolo:
    /// la lettera fra due archi (le due frecce del verso di un'elica del Quad X)
    /// sta dentro il rettangolo dei due e passa; un testo attraversato dal tratto
    /// no; un testo che sconfina nel rettangolo di una sola linea (l'angolo vuoto
    /// di una spunta) no. Una forma chiusa conta intera.
    #[test]
    fn an_open_line_counts_only_its_stroke() {
        let ctx = context(ThemeKind::Dark, 1.0);
        let size = SIZES[0];
        let fails = |body: &mut dyn FnMut(&mut Ui)| {
            let shot = draw(&ctx, size, ScrollStyle::solid(), body);
            std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| check(&shot, "prova")))
                .is_err()
        };
        let stroke = egui::Stroke::new(1.5, egui::Color32::WHITE);
        // Un quarto di cerchio di raggio 12 attorno al centro della lettera, da
        // `from` radianti: il tratto passa fuori dalla lettera, il rettangolo che
        // lo contiene no.
        let arc = |c: Pos2, from: f32| -> Vec<Pos2> {
            (0..=8)
                .map(|i| {
                    let a = from + std::f32::consts::FRAC_PI_2 * i as f32 / 8.0;
                    c + 12.0 * vec2(a.cos(), a.sin())
                })
                .collect()
        };
        let arc = |c: Pos2| arc(c, 0.0);
        let opposite = |c: Pos2| -> Vec<Pos2> { arc(c).iter().map(|p| c - (*p - c)).collect() };
        assert!(!fails(&mut |ui: &mut Ui| {
            let r = ui.label("A").rect;
            ui.painter().add(Shape::line(arc(r.center()), stroke));
            ui.painter().add(Shape::line(opposite(r.center()), stroke));
        }));
        assert!(fails(&mut |ui: &mut Ui| {
            let r = ui.label("A").rect;
            ui.painter().add(Shape::line(arc(r.center()), stroke));
        }));
        assert!(fails(&mut |ui: &mut Ui| {
            let r = ui.label("A").rect;
            let c = r.center();
            ui.painter().add(Shape::line(
                vec![c - vec2(10.0, 0.0), c + vec2(10.0, 0.0)],
                stroke,
            ));
        }));
        assert!(fails(&mut |ui: &mut Ui| {
            let r = ui.label("A").rect;
            ui.painter()
                .add(Shape::closed_line(arc(r.center()), stroke));
        }));
        // Un testo accostato a un'icona a linea aperta (la spunta) che entra di
        // 3 px nel suo angolo vuoto: non tocca il tratto, ma sconfina nel
        // riquadro dell'icona. Fuori dal riquadro passa.
        let beside_check = |into: f32| {
            move |ui: &mut Ui| {
                // Lontano dal bordo sinistro: il testo sta a sinistra della spunta.
                let icon = ui
                    .horizontal(|ui| {
                        ui.add_space(40.0);
                        crate::widgets::icon(
                            ui,
                            crate::widgets::Icon::Check,
                            24.0,
                            egui::Color32::WHITE,
                        )
                        .rect
                    })
                    .inner;
                // La spunta va da (5, 12.5) a (19, 7) e (9.5, 17): l'angolo in
                // alto a sinistra del suo riquadro, sopra y 11, è vuoto.
                ui.painter().text(
                    icon.min + vec2(5.0 + into, 1.0),
                    egui::Align2::RIGHT_TOP,
                    "Ab",
                    egui::FontId::proportional(7.0),
                    egui::Color32::WHITE,
                );
            }
        };
        assert!(fails(&mut beside_check(3.0)));
        assert!(!fails(&mut beside_check(-1.0)));
    }

    /// Alla finestra minima, con il binario stretto e i margini di 14, la pagina ha
    /// 1000 − 64 − 28 = 908 per 640 − 56 − 30 − 28 = 526 (spec del volo §2.4).
    #[test]
    fn draw_fixed_gives_the_real_area() {
        let ctx = context(ThemeKind::Dark, 1.0);
        let shot = draw_fixed(&ctx, SIZES[0], Chrome::FLIGHT, |ui| {
            ui.label("Pagina");
        });
        assert_eq!(shot.area.size(), vec2(908.0, 526.0));
        assert_eq!(shot.area.min, pos2(64.0 + 14.0, BAR_HEIGHT + 14.0));
        let pages = draw_fixed(&ctx, SIZES[1], Chrome::PAGES, |ui| {
            ui.label("Pagina");
        });
        assert_eq!(
            pages.area.size(),
            vec2(1360.0 - 232.0 - 44.0, 860.0 - 86.0 - 40.0)
        );
    }

    /// Il contorno (lo stesso testo spostato di 1,2 px) passa; due testi diversi uno
    /// sopra l'altro no; un testo accorciato no; un testo sopra un'icona no.
    #[test]
    fn a_cut_keeps_only_what_touches_its_rectangle() {
        let ctx = context(ThemeKind::Dark, 1.0);
        let shot = draw_fixed(&ctx, SIZES[0], Chrome::FLIGHT, |ui| {
            ui.label("Sopra");
            ui.add_space(200.0);
            ui.label("Sotto");
        });
        let top = shot
            .texts
            .iter()
            .find(|d| d.text == "Sopra")
            .map(|d| d.rect)
            .unwrap_or(Rect::NOTHING);
        let cut = shot.cut(top.expand(2.0));
        let names: Vec<&str> = cut.texts.iter().map(|d| d.text.as_str()).collect();
        assert_eq!(names, ["Sopra"]);
        assert_eq!(cut.area, top.expand(2.0));
        check(&cut, "ritaglio");
    }

    /// Revisione 3 del task 19, m3: un rettangolo che tocca soltanto il bordo del suo
    /// ritaglio non lascia una striscia alta zero (rimpicciolita, rovescia) che darebbe
    /// «a cavallo» un testo che passa di lì; quello in parte dentro tiene la sua parte.
    #[test]
    fn a_rectangle_touching_its_clip_leaves_no_strip() {
        let clip = Rect::from_min_max(pos2(0.0, 0.0), pos2(100.0, 100.0));
        let shape =
            |rect: Rect| ClippedShape::new(clip, RectShape::filled(rect, 0.0, egui::Color32::RED));
        let below = Rect::from_min_max(pos2(0.0, 100.0), pos2(100.0, 120.0));
        let right = Rect::from_min_max(pos2(100.0, 0.0), pos2(130.0, 100.0));
        let half = Rect::from_min_max(pos2(0.0, 90.0), pos2(100.0, 120.0));
        let found = shapes(&[shape(below), shape(right), shape(half)]).frames;
        assert_eq!(
            found,
            [Rect::from_min_max(pos2(0.0, 90.0), pos2(100.0, 100.0))]
        );
    }

    #[test]
    fn overlay_rules_accept_a_halo_and_reject_two_texts() {
        let ctx = context(ThemeKind::Dark, 1.0);
        let size = SIZES[0];
        let fails = |body: &mut dyn FnMut(&mut Ui)| {
            let shot = draw_fixed(&ctx, size, Chrome::FLIGHT, body);
            std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                check_overlay(&shot, "prova")
            }))
            .is_err()
        };
        let text = |ui: &Ui, at: Pos2, what: &str| {
            ui.painter().text(
                at,
                egui::Align2::LEFT_TOP,
                what,
                Default::default(),
                egui::Color32::WHITE,
            );
        };
        assert!(!fails(&mut |ui: &mut Ui| {
            let at = ui.cursor().min + vec2(10.0, 10.0);
            for (dx, dy) in [(-1.2, 0.0), (1.2, 0.0), (0.0, -1.2), (0.0, 1.2), (0.0, 0.0)] {
                text(ui, at + vec2(dx, dy), "033°");
            }
        }));
        assert!(fails(&mut |ui: &mut Ui| {
            let at = ui.cursor().min + vec2(10.0, 10.0);
            text(ui, at, "033°");
            text(ui, at + vec2(1.2, 0.0), "034°");
        }));
        assert!(fails(&mut |ui: &mut Ui| {
            let at = ui.cursor().min + vec2(10.0, 10.0);
            text(ui, at, "Quota");
            text(ui, at + vec2(3.0, 0.0), "Quota");
        }));
        assert!(fails(&mut |ui: &mut Ui| {
            ui.set_max_width(100.0);
            ui.add(Label::new("Un testo lungo che non ci sta in cento punti").truncate());
        }));
        assert!(fails(&mut |ui: &mut Ui| {
            let r = ui.label("Quota").rect;
            crate::widgets::paint_icon(
                ui.painter(),
                Rect::from_center_size(r.center(), Vec2::splat(14.0)),
                crate::widgets::Icon::Alert,
                egui::Color32::WHITE,
            );
        }));
    }

    /// Una pastiglia seguita da un'etichetta che va a capo in un
    /// `horizontal_wrapped` (l'intestazione «Serve davvero?» delle
    /// calibrazioni): l'etichetta ha l'origine all'inizio della riga, ma le sue
    /// lettere partono dopo la pastiglia, e non c'è nessun sovrapposto. Un testo
    /// con le lettere davvero sopra la pastiglia invece sì.
    #[test]
    fn a_label_after_a_chip_is_measured_by_its_letters() {
        use crate::theme::tokens;
        use crate::widgets::{self, Icon};
        let ctx = context(ThemeKind::Dark, 1.0);
        let t = tokens(ThemeKind::Dark);
        let long = "dai PreArm della scheda e dallo stato del pezzo, una frase che va a capo \
                    più di una volta in una colonna stretta come quella della finestra minima";
        let header = |ui: &mut Ui| {
            ui.set_max_width(360.0);
            ui.horizontal_wrapped(|ui| {
                ui.spacing_mut().item_spacing.x = 10.0;
                ui.label(RichText::new("Serve davvero?").color(t.tx2));
                widgets::chip(ui, t.warn, Icon::Half, "Consigliata");
                ui.label(RichText::new(long).color(t.tx2));
            });
        };
        let shot = draw(&ctx, SIZES[0], ScrollStyle::solid(), header);
        let label = shot
            .texts
            .iter()
            .find(|d| d.text.starts_with("dai PreArm"))
            .map(|d| d.rows.clone())
            .unwrap_or_default();
        assert!(label.len() >= 2, "l'etichetta va a capo: {label:?}");
        // La prima riga comincia dopo la pastiglia, la seconda a capo.
        let chip_word = shot
            .texts
            .iter()
            .find(|d| d.text == "CONSIGLIATA")
            .map(|d| d.rect);
        assert!(
            chip_word.is_some_and(|c| label[0].left() > c.right()),
            "{label:?} {chip_word:?}"
        );
        assert!(label[1].left() < label[0].left());
        check(&shot, "pastiglia ed etichetta a capo");
        // Lettere sopra la parola della pastiglia: si vede.
        let over = |ui: &mut Ui| {
            let chip = widgets::chip(ui, t.warn, Icon::Half, "Consigliata").rect;
            ui.painter().text(
                chip.center(),
                egui::Align2::CENTER_CENTER,
                "Sopra",
                Default::default(),
                t.tx,
            );
        };
        let shot = draw(&ctx, SIZES[0], ScrollStyle::solid(), over);
        let caught =
            std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| check(&shot, "sopra")))
                .is_err();
        assert!(caught, "lettere sopra la pastiglia non viste");
    }
}
