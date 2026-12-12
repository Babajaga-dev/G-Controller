//! Disposizione della pagina e dell'HUD (task 7 del piano).
//!
//! Solo aritmetica, niente disegno e niente tipi di egui: data l'area della
//! cornice o la misura dell'HUD, i rettangoli delle parti (spec §2.4) e degli
//! elementi dell'HUD (spec §5, §5.5). La pagina (task 11c, i divisori nel 16) e
//! l'HUD (task 12) li convertono nei rettangoli di egui; gli strumenti (task 13)
//! usano `gauge_cells` e `DIAL_MIN`.
//!
//! Una parte che non ci sta non si mette: le funzioni lo dicono con `None`, mai
//! con un rettangolo vuoto, rovesciato o fuori dall'area. Misure non finite,
//! negative, nulle, troppo piccole o oltre `SIDE_MAX` danno `None`, mai un
//! panico. `page` calcola prima i lati, con i minimi esatti (colonna 540, HUD
//! 140, strumenti 216), e poi le posizioni: le parti allineate a destra e in
//! basso partono dal bordo dell'area (`start_before`) e gli ulp persi con le
//! coordinate non diadiche (scale 1,25 e 1,5) finiscono nelle fasce dei
//! divisori. Così nessuna parte esce dall'area o entra nella vicina, e quello
//! che `page` dà lo accettano sempre `hud` e `gauge_cells`, che in più tollerano
//! `SLACK` sotto i minimi (la conversione nei rettangoli di egui).

/// Un rettangolo: angolo in alto a sinistra `(x, y)`, larghezza `w`, altezza `h`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Box2 {
    pub x: f32,
    pub y: f32,
    pub w: f32,
    pub h: f32,
}

impl Box2 {
    /// Il bordo destro, `x + w`.
    pub fn right(&self) -> f32 {
        self.x + self.w
    }

    /// Il bordo basso, `y + h`.
    pub fn bottom(&self) -> f32 {
        self.y + self.h
    }

    /// `true` se i due rettangoli (con i lati positivi) hanno in comune un pezzo
    /// d'area: due rettangoli che si toccano su un lato non si intersecano. Con
    /// un valore non finito (NaN o infinito, in uno dei due) `false`. La usano le
    /// prove qui e quelle dei task 12 e 13 (testi che non si toccano).
    pub fn intersects(&self, o: &Box2) -> bool {
        self.is_finite()
            && o.is_finite()
            && self.x < o.right()
            && o.x < self.right()
            && self.y < o.bottom()
            && o.y < self.bottom()
    }

    /// `true` se `o` sta tutto dentro (i lati possono coincidere). Con un valore
    /// non finito (NaN o infinito, in uno dei due) `false`. La usano le prove qui
    /// e quelle dei task 12 e 13 (ogni testo nel rettangolo del suo elemento o
    /// della sua cella).
    pub fn contains(&self, o: &Box2) -> bool {
        self.is_finite()
            && o.is_finite()
            && o.x >= self.x
            && o.y >= self.y
            && o.right() <= self.right()
            && o.bottom() <= self.bottom()
    }

    /// `true` se i quattro valori e i due bordi sono numeri finiti.
    fn is_finite(&self) -> bool {
        [self.x, self.y, self.w, self.h, self.right(), self.bottom()]
            .iter()
            .all(|v| v.is_finite())
    }
}

/// Le misure scelte con i divisori (task 16), salvate nelle preferenze della
/// pagina: larghezza della colonna sinistra e altezza dell'HUD. `None`, o un
/// valore non finito, vuol dire la misura iniziale della spec §2.4.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct Split {
    pub map_w: Option<f32>,
    pub hud_h: Option<f32>,
}

/// Lo spazio fra le parti della cornice, dove stanno i divisori. Lo usa anche il
/// task 11c (`pages/volo.rs::map_rect`: i 14 px sotto la riga di stato).
pub const GAP: f32 = 14.0;
/// L'HUD non è mai più basso di così.
pub const HUD_MIN: f32 = 140.0;
/// Il passo fra gli strumenti, in orizzontale e in verticale, e fra gli strumenti e il
/// riquadro delle azioni (task 36: lo `spacing.sm` di `DESIGN.md`, più stretto dei divisori,
/// che hanno la maniglia da afferrare).
pub const GAUGE_GAP: f32 = 8.0;
/// La cornice più stretta: colonna sinistra minima, divisore, colonna destra
/// minima (240 + 14 + 540 = 794). La usa il task 11c (il testo «troppo
/// piccola», spec §7).
pub const FRAME_MIN_W: f32 = MAP_MIN + GAP + RIGHT_MIN;
/// Il lato minimo di un quadrante: sotto, gli otto strumenti passano tutti alla
/// forma compatta a numeri (piano, decisione 19). Lo usa il task 13 (`dials_fit`).
pub const DIAL_MIN: f32 = 84.0;
/// Gli strumenti: quattro colonne per due righe (4 + 4, `gauge_cells`).
pub const GAUGE_COLS: usize = 4;
pub const GAUGE_COUNT: usize = 2 * GAUGE_COLS;

/// La colonna destra (HUD e strumenti) non è mai più stretta di così (spec §2.4).
const RIGHT_MIN: f32 = 540.0;
/// La colonna sinistra (riga di stato e mappa) non è mai più stretta di così.
const MAP_MIN: f32 = 240.0;
/// Lo spazio che l'HUD lascia agli strumenti quando può: l'HUD arriva al più ad
/// altezza − `GAUGES_ROOM` − `GAP` (= altezza − 314).
const GAUGES_ROOM: f32 = 300.0;
/// Sotto questa altezza gli strumenti non si mostrano e l'HUD prende la colonna: è
/// l'altezza a cui la forma compatta delle celle (nome, valori e fonte) sta intera,
/// nessuna riga tolta; più in basso non c'è una forma che non sborda.
pub const GAUGES_MIN: f32 = 216.0;
/// Quanto sotto i minimi `hud` e `gauge_cells` accettano ancora un rettangolo:
/// `page` dà i minimi esatti, ma la conversione nei rettangoli di egui dei task
/// 12 e 13 (`max − min`) può perdere qualche ulp, e un HUD di 539,99994 px non
/// deve sparire. 1/16 di px è invisibile e copre gli arrotondamenti fino a
/// `SIDE_MAX`; le prove a griglia comprendono le misure con il margine tolto.
const SLACK: f32 = 1.0 / 16.0;
/// Oltre questo lato, o questa distanza dall'origine, un'area non è una
/// finestra: nessuno schermo ci arriva e f32 lì ha ancora 1/128 di px.
const SIDE_MAX: f32 = 100_000.0;
/// La cornice più bassa: HUD minimo, divisore, strumenti minimi (140 + 14 + 216 = 370).
/// È anche quella in cui la colonna sinistra, stretta fino a 240 px, tiene la riga
/// di stato e la mappa senza che un testo tocchi l'altro (prove della pagina di
/// volo, spazzata dell'altezza). Più in basso non c'è una forma di tutte le parti
/// che non sbordi: la pagina lo dice a parole (spec §7), non disegna parti
/// rimpicciolite. La usa il task 11c (il testo «troppo piccola»).
pub const FRAME_MIN_H: f32 = HUD_MIN + GAP + GAUGES_MIN;

/// Le parti della cornice, in coordinate dell'area. `left` è la colonna
/// sinistra, non la mappa: in cima ha la riga di stato della pagina (task 11a);
/// la mappa vera la calcola `pages/volo.rs::map_rect(left, altezza della riga)`.
/// `v_split` e `h_split` sono le fasce di `GAP` px dei divisori (task 16);
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PageLayout {
    pub left: Box2,
    pub v_split: Box2,
    pub hud: Box2,
    pub h_split: Box2,
    pub gauges: Box2,
}

/// La cornice nell'area `area` (spec §2.4), con W e H dell'area: colonna
/// sinistra `split.map_w` o min(H, W − 554), fra 240 e W − 554; colonna destra
/// W − sinistra − 14; HUD `split.hud_h` o colonna × 9/16, fra 140 e
/// max(140, H − 314); strumenti H − HUD − 14, mai sotto 216.
///
/// `None` se la cornice non ci sta: area non finita o oltre `SIDE_MAX`, più
/// stretta di 794 px (240 + 14 + 540) o più bassa di 370 (`FRAME_MIN_H`). La
/// pagina (task 11c)
/// lo dice a parole invece di disegnare parti più piccole dei loro minimi.
pub fn page(area: Box2, split: Split) -> Option<PageLayout> {
    page_in(area, split, f32::NAN)
}

/// `page` con gli strumenti che vogliono `gauges_want` (non finito: nessuna misura): l'HUD
/// sta nei limiti di `hud_max`.
fn page_in(area: Box2, split: Split, gauges_want: f32) -> Option<PageLayout> {
    if !sane(&area, FRAME_MIN_W, FRAME_MIN_H) {
        return None;
    }
    // Prima i lati, con i loro minimi esatti (la colonna è limitata a 540 anche
    // dopo l'arrotondamento: `hud` e `gauge_cells` la accettano sempre); poi le
    // posizioni, che le parti allineate a destra e in basso prendono dal bordo
    // dell'area (`start_before`). Gli ulp persi finiscono nelle fasce dei divisori.
    let (x0, y0, x1, y1) = (area.x, area.y, area.right(), area.bottom());
    let start_map_w = area.h.min(area.w - RIGHT_MIN - GAP);
    let map_w = map_w_within(area.w, finite(split.map_w).unwrap_or(start_map_w));
    let column = (area.w - map_w - GAP).max(RIGHT_MIN);
    let hud_h = hud_h_within(
        area.h,
        finite(split.hud_h).unwrap_or(column * 9.0 / 16.0),
        gauges_want,
    );
    let gauges_h = area.h - hud_h - GAP;
    let left = Box2 {
        x: x0,
        y: y0,
        w: map_w,
        h: area.h,
    };
    let column_x = start_before(x1, column);
    let part = |y, h| Box2 {
        x: column_x,
        y,
        w: column,
        h,
    };
    let hud = part(y0, hud_h);
    let gauges = part(start_before(y1, gauges_h), gauges_h);
    let h_split = part(hud.bottom(), span(hud.bottom(), gauges.y));
    Some(PageLayout {
        left,
        v_split: from_edges(left.right(), y0, column_x, y1),
        hud,
        h_split,
        gauges,
    })
}

/// La cornice con il riquadro fisso delle azioni di volo sotto gli strumenti (task 32 e 36
/// del piano del volo). `forms` sono le altezze delle forme del riquadro, dalla più alta alla
/// più bassa (la pagina le misura): la prima che lascia sopra di sé la cornice più bassa
/// (`FRAME_MIN_H`) prende il fondo della colonna destra, larga come lei, con `GAUGE_GAP`
/// sopra; la colonna sinistra resta alta quanto l'area. HUD e strumenti si dispongono con
/// `page` nel resto della colonna (`actions_area`). `gauges_want` è l'altezza con cui gli
/// strumenti hanno i quadranti grandi quanto la larghezza delle celle li lascia (la pagina la
/// misura): gli strumenti prendono quella, stretti, e l'HUD tutto il resto, anche oltre la
/// sua misura iniziale (16:9), mai sotto `HUD_MIN`, nei limiti di `hud_h_within` (gli stessi
/// del trascinamento): lo spazio che avanza va all'HUD, mai in un vuoto sopra e sotto i
/// quadranti (richiesta del proprietario del 09/12). Lo spazio del riquadro viene così
/// dall'HUD fino a `HUD_MIN`, e solo per ultimo dai quadranti.
/// Nessuna forma che ci stia (o nessuna data): la cornice di `page`, senza riquadro.
///
/// Restituisce la cornice e, se c'è, la forma scelta (il suo indice in `forms`) con il suo
/// rettangolo; `None` come `page` quando la cornice non ci sta.
pub fn page_with_actions(
    area: Box2,
    split: Split,
    forms: &[f32],
    gauges_want: f32,
) -> Option<(PageLayout, Option<(usize, Box2)>)> {
    let whole = page(area, split)?;
    let Some((form, upper)) = actions_area(area, forms) else {
        return Some((whole, None));
    };
    // La larghezza della mappa è quella della cornice intera: quella iniziale dipende
    // dall'altezza (min(H, W − 554)), e l'area di sopra, più bassa, la sposterebbe.
    let start_hud = match finite(Some(gauges_want)) {
        Some(want) => upper.h - GAP - want.max(GAUGES_MIN),
        None => whole.hud.h,
    };
    let column = page_in(
        upper,
        Split {
            map_w: Some(whole.left.w),
            hud_h: split.hud_h.or(Some(start_hud)),
        },
        gauges_want,
    )?;
    let actions_h = area.h - upper.h - GAUGE_GAP;
    let actions = Box2 {
        x: column.gauges.x,
        y: start_before(area.bottom(), actions_h),
        w: column.gauges.w,
        h: actions_h,
    };
    Some((
        PageLayout {
            left: whole.left,
            v_split: whole.v_split,
            hud: column.hud,
            h_split: column.h_split,
            gauges: column.gauges,
        },
        Some((form, actions)),
    ))
}

/// La forma del riquadro delle azioni che ci sta nell'area `area` (la prima di `forms`,
/// finita e positiva, con cui sopra restano almeno `FRAME_MIN_H` punti) e l'area di HUD e
/// strumenti che lascia: quella di `area` alta l'altezza meno il riquadro e `GAUGE_GAP`. È
/// anche l'area dei divisori (`hud_h_from_pointer`, `FlightPrefs::split`), così l'HUD
/// trascinato si ferma dove si ferma davvero.
pub fn actions_area(area: Box2, forms: &[f32]) -> Option<(usize, Box2)> {
    if !sane(&area, FRAME_MIN_W, FRAME_MIN_H) {
        return None;
    }
    forms.iter().enumerate().find_map(|(i, &h)| {
        let rest = area.h - h - GAUGE_GAP;
        (h.is_finite() && h > 0.0 && rest >= FRAME_MIN_H).then_some((i, Box2 { h: rest, ..area }))
    })
}

/// Che cosa la pagina di volo mostra al posto della cornice (task 11c, spec
/// §2.3 e §2.4).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FrameView {
    /// La cornice ci sta: le parti di `page`.
    Parts,
    /// La cornice non ci sta e il binario si sta ancora stringendo: solo il
    /// fondo, così entrando nella pagina non lampeggia la riga «troppo piccola».
    Blank,
    /// La cornice non ci sta a binario fermo: la riga che dice che la finestra è
    /// troppo piccola (testo nella spec §7).
    TooSmall,
}

/// La scelta fra le parti, il fondo e la riga «troppo piccola»: `fits` è
/// `page(…).is_some()`, `rail_settled` dice che l'animazione del binario è
/// finita. La cornice compare appena ci sta, anche a binario in movimento. La
/// usa il task 11c (`draw` di `pages/volo.rs`).
pub fn frame_view(fits: bool, rail_settled: bool) -> FrameView {
    match (fits, rail_settled) {
        (true, _) => FrameView::Parts,
        (false, false) => FrameView::Blank,
        (false, true) => FrameView::TooSmall,
    }
}

/// La larghezza della colonna sinistra quando il divisore verticale è portato
/// alla `x` del puntatore (il bordo destro della colonna), limitata come in
/// `page`. `None` se la cornice non ci sta o `x` non è un numero finito. La usa
/// il task 16, che salva il risultato in `Split::map_w`.
pub fn map_w_from_pointer(area: Box2, x: f32) -> Option<f32> {
    (sane(&area, FRAME_MIN_W, FRAME_MIN_H) && x.is_finite())
        .then(|| map_w_within(area.w, x - area.x))
}

/// L'altezza dell'HUD quando il divisore orizzontale è portato alla `y` del
/// puntatore (il bordo basso dell'HUD), con gli strumenti che vogliono `gauges_want`,
/// limitata come in `page_with_actions` (`hud_max`): la misura di partenza sta sempre fra
/// i limiti del trascinamento. `None` se la cornice non ci sta o `y` non è un numero
/// finito. La usa il task 16 (`Split::hud_h`).
pub fn hud_h_from_pointer(area: Box2, y: f32, gauges_want: f32) -> Option<f32> {
    (sane(&area, FRAME_MIN_W, FRAME_MIN_H) && y.is_finite())
        .then(|| hud_h_within(area.h, y - area.y, gauges_want))
}

/// L'HUD più alto in un'area di HUD e strumenti alta `h` (task 36, giro 2): lascia agli
/// strumenti `GAUGES_ROOM` o, se vogliono meno (`gauges_want`, non finito: nessuna
/// misura), quanto vogliono, mai meno di `GAUGES_MIN`. Una regola sola per la misura di
/// partenza, quella dell'utente e il trascinamento.
pub fn hud_max(h: f32, gauges_want: f32) -> f32 {
    let room = finite(Some(gauges_want)).map_or(GAUGES_ROOM, |w| w.clamp(GAUGES_MIN, GAUGES_ROOM));
    HUD_MIN.max(h - room - GAP)
}

/// Le otto celle degli strumenti, 4 + 4 con `GAUGE_GAP` fra le celle, per righe:
/// Orizzonte, Comando motori, Velocità al suolo, Quota sopra casa; Rotta,
/// Variometro, Energia, Corrente (spec §6). `None` se `gauges` non è un rettangolo
/// degli strumenti: non finito, oltre `SIDE_MAX`, più stretto di 540 o più basso di
/// 216 (meno `SLACK`). La usa il task 13.
pub fn gauge_cells(gauges: Box2) -> Option<[Box2; GAUGE_COUNT]> {
    if !sane(&gauges, RIGHT_MIN - SLACK, GAUGES_MIN - SLACK) {
        return None;
    }
    let gap = GAUGE_GAP;
    let n = GAUGE_COLS as f32;
    let cell_w = (gauges.w - (n - 1.0) * gap) / n;
    let cell_h = (gauges.h - gap) / 2.0;
    // I bordi delle colonne: l'ultima finisce sul bordo destro degli strumenti, così gli
    // ulp persi stanno negli spazi fra le celle e nessuna cella esce dal rettangolo.
    let cols: [(f32, f32); GAUGE_COLS] = std::array::from_fn(|k| {
        let x0 = gauges.x + k as f32 * (cell_w + gap);
        let x1 = if k + 1 == GAUGE_COLS {
            gauges.right()
        } else {
            x0 + cell_w
        };
        (x0, x1)
    });
    let r0 = gauges.y + cell_h;
    let rows = [(gauges.y, r0), (r0 + gap, gauges.bottom())];
    Some(std::array::from_fn(|i| {
        let ((x0, x1), (y0, y1)) = (cols[i % GAUGE_COLS], rows[i / GAUGE_COLS]);
        from_edges(x0, y0, x1, y1)
    }))
}

/// La disposizione dell'HUD, in coordinate relative al suo angolo in alto a
/// sinistra (tabella del task 7 nel piano, spec §5 e §5.5). Gli elementi con
/// `Option` si tolgono interi quando l'HUD è troppo piccolo. La usa il task 12.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HudLayout {
    /// Pixel per grado di beccheggio: altezza / 50.
    pub px_per_deg: f32,
    /// La finestra della scala di beccheggio (40 × 68 % al centro, spec §5.1).
    pub ladder: Box2,
    /// La finestrella della prua, 62 × 26.
    pub heading_box: Box2,
    /// Il nastro di rotta, da 196 px d'altezza.
    pub heading_tape: Option<Box2>,
    /// Il raggio dell'arco di rollio, da 196 px d'altezza; le tacche vanno 14 px
    /// verso l'esterno.
    pub roll_radius: Option<f32>,
    pub speed_tape: Box2,
    pub speed_box: Box2,
    pub alt_tape: Box2,
    pub alt_box: Box2,
    pub vario_box: Box2,
    pub vario_bar: Box2,
    pub speed_label: Box2,
    /// L'etichetta della quota; il testo si allinea a destra.
    pub alt_label: Box2,
    /// Gli angoli (sinistro, destro), da 760 × 400.
    pub corners: Option<(Box2, Box2)>,
    /// Freccia e distanza di casa, da 300 px d'altezza.
    pub home: Option<Box2>,
    /// L'etichetta «Video non collegato…», da 260 px d'altezza.
    pub video_tag: Option<Box2>,
    /// Il simbolo dell'aereo, fisso al centro: ali e punto centrale stanno qui
    /// dentro, linee di 3,5 px comprese (spec §5.1).
    pub aircraft: Box2,
    /// Dove la scala di beccheggio, che scorre e ruota, si può disegnare.
    pub ladder_clip: LadderClip,
}

/// La regione dove si disegna la scala di beccheggio (linee e numeri), in
/// coordinate dell'HUD: dentro `HudLayout::ladder`, fuori da `keep_out` (il
/// simbolo dell'aereo più `LADDER_CLEAR`) e, con l'arco di rollio, lontana
/// `LADDER_CLEAR` px dall'arco, dalle sue tacche e dall'indice. Senza arco
/// (sotto 196 px) contano solo la finestra e il simbolo.
///
/// La parte permessa vicino all'arco è l'unione di due pezzi: il disco di
/// raggio `inner` attorno a `center` (dentro l'indice) e il semipiano
/// `y ≥ below` (sotto il punto più basso dell'indice a ±60°). Il task 12
/// disegna un segmento della scala solo nei tratti dove `contains_point` è
/// vero, e un numero solo se `contains_box` lo accetta tutto.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LadderClip {
    pub window: Box2,
    pub keep_out: Box2,
    pub center: (f32, f32),
    /// Con l'arco: (raggio del disco permesso, `below`); il disco può mancare
    /// (raggio ≤ 0) e allora resta il semipiano.
    pub arc: Option<(f32, f32)>,
}

impl LadderClip {
    /// `true` se il punto può avere un pezzo di scala. NaN: `false`.
    pub fn contains_point(&self, x: f32, y: f32) -> bool {
        let w = &self.window;
        let k = &self.keep_out;
        let in_window = x >= w.x && x <= w.right() && y >= w.y && y <= w.bottom();
        let in_keep_out = x > k.x && x < k.right() && y > k.y && y < k.bottom();
        in_window
            && !in_keep_out
            && self.arc.is_none_or(|(inner, below)| {
                y >= below || (x - self.center.0).hypot(y - self.center.1) < inner
            })
    }

    /// `true` se tutto il rettangolo `b` (un numero della scala) sta nella
    /// regione. Esatta: la parte permessa, colonna per colonna, va da un bordo
    /// alto in giù, e il bordo alto cresce allontanandosi dal centro, quindi
    /// basta il lato di `b` più lontano dal centro.
    pub fn contains_box(&self, b: &Box2) -> bool {
        if !(self.window.contains(b) && !self.keep_out.intersects(b)) {
            return false;
        }
        let Some((inner, below)) = self.arc else {
            return true;
        };
        if b.y >= below {
            return true;
        }
        let far = (b.x - self.center.0)
            .abs()
            .max((b.right() - self.center.0).abs());
        // Tutta la colonna più lontana deve stare nel disco, dal bordo alto di `b`
        // fin dove comincia il semipiano.
        let dy = (self.center.1 - b.y).max(0.0);
        far.hypot(dy) < inner
    }
}

/// Le tacche dell'arco di rollio, verso l'esterno (spec §5.1). La usa il task 12.
pub const ROLL_TICK: f32 = 14.0;
/// L'indice del rollio: un triangolo dentro l'arco, alto così dall'arco verso il
/// centro, che si ferma ai capi dell'arco (±60°) quando il rollio va oltre. La
/// usa il task 12.
pub const ROLL_INDEX: f32 = 10.0;
/// Lo spazio fra la scala di beccheggio e l'arco (tacche e indice compresi) o il
/// simbolo dell'aereo. Lo usa il task 12 attraverso `LadderClip`.
pub const LADDER_CLEAR: f32 = 8.0;
/// Il simbolo dell'aereo: mezza apertura delle ali, quanto sale sopra il centro,
/// quanto scende sotto (ali piegate in giù).
const AIRCRAFT: (f32, f32, f32) = (48.0, 4.0, 12.0);

/// Il nastro di rotta e l'arco di rollio ci sono da questa altezza.
const HEADING_TAPE_FROM_H: f32 = 196.0;
/// L'etichetta del video c'è da questa altezza.
const VIDEO_TAG_FROM_H: f32 = 260.0;
/// Freccia e distanza di casa ci sono da questa altezza.
const HOME_FROM_H: f32 = 300.0;
/// Gli angoli ci sono da questa misura (larghezza, altezza).
const CORNERS_FROM: (f32, f32) = (760.0, 400.0);
/// Larghezza dei nastri e delle loro finestrelle.
const TAPE_W: f32 = 64.0;
/// Il bordo basso del nastro di rotta (8 + 32).
const HEADING_TAPE_BOTTOM: f32 = 40.0;
/// Lo spazio minimo fra l'arco di rollio (con le tacche) e gli altri elementi.
const ROLL_CLEAR: f32 = 8.0;
/// sin 60°: l'arco di rollio arriva a ±60°.
const SIN_60: f32 = 0.866_025_4;

/// La disposizione dell'HUD largo `w` e alto `h` (vedi `HudLayout`). Il raggio
/// dell'arco di rollio è min(0,36 h, h/2 − 62) come nella spec §5.1, e in più
/// non porta l'arco con le tacche (14 px) a meno di 8 px dai nastri (che conta
/// nell'HUD alto e stretto, per esempio 540 × 700 con il divisore trascinato),
/// dalle loro etichette e dagli angoli (che conta da 400 a 460 px d'altezza
/// circa, a 540 di larghezza). L'indice del rollio (`ROLL_INDEX`) e il simbolo
/// dell'aereo restano a 8 px almeno anche fra loro; la scala di beccheggio si
/// disegna solo in `ladder_clip`.
///
/// `None` se l'HUD è più stretto di 540, più basso di 140 (meno `SLACK`), non
/// finito o oltre `SIDE_MAX`: sotto quelle misure la disposizione non è
/// dimostrata (a 486 di larghezza la scala di beccheggio entra nell'etichetta
/// della velocità). L'HUD di `page` ci sta sempre (prova).
pub fn hud(w: f32, h: f32) -> Option<HudLayout> {
    if !(sane_side(w, RIGHT_MIN - SLACK) && sane_side(h, HUD_MIN - SLACK)) {
        return None;
    }
    let (cx, cy) = (w / 2.0, h / 2.0);
    let tall = h >= HEADING_TAPE_FROM_H;
    let tape_w = (0.36 * w).min(560.0);
    let heading_tape = tall.then(|| Box2 {
        x: cx - tape_w / 2.0 - 8.0,
        y: 8.0,
        w: tape_w + 16.0,
        h: HEADING_TAPE_BOTTOM - 8.0,
    });
    let heading_box = Box2 {
        x: cx - 31.0,
        y: if tall { 11.0 } else { 8.0 },
        w: 62.0,
        h: 26.0,
    };
    let xl = (0.1 * w).max(96.0);
    let xr = (0.9 * w).min(w - 96.0);
    let label = |x| Box2 {
        x,
        y: h / 4.0 - 20.0,
        w: 140.0,
        h: 14.0,
    };
    let (speed_label, alt_label) = (label(12.0), label(w - 152.0));
    let corners = (w >= CORNERS_FROM.0 && h >= CORNERS_FROM.1).then_some((
        Box2 {
            x: 22.0,
            y: 12.0,
            w: 190.0,
            h: 62.0,
        },
        Box2 {
            x: w - 212.0,
            y: 12.0,
            w: 190.0,
            h: 50.0,
        },
    ));
    // Il raggio più grande che tiene l'arco con le tacche a `ROLL_CLEAR` px da `b`
    // (distanza dal centro al punto più vicino di `b`, su tutto il cerchio).
    let clear_of = |b: &Box2| {
        let dx = (b.x - cx).max(0.0).max(cx - b.right());
        let dy = (b.y - cy).max(0.0).max(cy - b.bottom());
        dx.hypot(dy) - ROLL_CLEAR - ROLL_TICK
    };
    let roll_radius = tall
        .then(|| {
            let spec = (0.36 * h).min(cy - HEADING_TAPE_BOTTOM - ROLL_CLEAR - ROLL_TICK);
            let tapes = (cx - xl - ROLL_CLEAR) / SIN_60 - ROLL_TICK;
            let labels = clear_of(&speed_label).min(clear_of(&alt_label));
            let corners = corners.map_or(f32::INFINITY, |(l, r)| clear_of(&l).min(clear_of(&r)));
            spec.min(tapes).min(labels).min(corners)
        })
        .filter(|r| *r > 0.0);
    let tape = |x| Box2 {
        x,
        y: h / 4.0,
        w: TAPE_W,
        h: h / 2.0,
    };
    let window = |x| Box2 {
        x,
        y: cy - 16.0,
        w: TAPE_W,
        h: 32.0,
    };
    let ladder_end = if h >= HOME_FROM_H {
        h - 92.0
    } else if h >= VIDEO_TAG_FROM_H {
        h - 46.0
    } else {
        h
    };
    let ladder_top = (0.16 * h).max(46.0);
    let ladder_bottom = (0.84 * h).min(ladder_end);
    let ladder = Box2 {
        x: 0.3 * w,
        y: ladder_top,
        w: 0.4 * w,
        h: ladder_bottom - ladder_top,
    };
    let (wing, above, under) = AIRCRAFT;
    let aircraft = Box2 {
        x: cx - wing,
        y: cy - above,
        w: 2.0 * wing,
        h: above + under,
    };
    let ladder_clip = LadderClip {
        window: ladder,
        keep_out: Box2 {
            x: aircraft.x - LADDER_CLEAR,
            y: aircraft.y - LADDER_CLEAR,
            w: aircraft.w + 2.0 * LADDER_CLEAR,
            h: aircraft.h + 2.0 * LADDER_CLEAR,
        },
        center: (cx, cy),
        // L'indice a ±60° è il punto più basso dell'arco: a cos 60° = 1/2.
        arc: roll_radius.map(|r| {
            let below = (cy - (r - ROLL_INDEX) / 2.0 + LADDER_CLEAR).min(cy);
            (r - ROLL_INDEX - LADDER_CLEAR, below)
        }),
    };
    Some(HudLayout {
        px_per_deg: h / 50.0,
        ladder,
        aircraft,
        ladder_clip,
        heading_box,
        heading_tape,
        roll_radius,
        speed_tape: tape(xl - TAPE_W),
        speed_box: window(xl - TAPE_W),
        alt_tape: tape(xr),
        alt_box: window(xr),
        vario_box: Box2 {
            x: xr,
            y: cy + 18.0,
            w: TAPE_W,
            h: 20.0,
        },
        vario_bar: Box2 {
            x: xr + TAPE_W + 6.0,
            y: cy - 0.2 * h,
            w: 6.0,
            h: 0.4 * h,
        },
        speed_label,
        alt_label,
        corners,
        home: (h >= HOME_FROM_H).then_some(Box2 {
            x: cx - 60.0,
            y: h - 88.0,
            w: 120.0,
            h: 42.0,
        }),
        video_tag: (h >= VIDEO_TAG_FROM_H).then_some(Box2 {
            x: 12.0,
            y: h - 40.0,
            w: 300.0,
            h: 28.0,
        }),
    })
}

/// `true` se il rettangolo è un'area vera: i quattro bordi entro `SIDE_MAX`
/// dall'origine e lati fra i minimi dati e `SIDE_MAX`. NaN e infiniti danno
/// `false`. Con i bordi, non solo l'angolo: ogni parte che `page` mette in
/// un'area accettata ha i bordi dentro l'area, quindi anche lei entro
/// `SIDE_MAX`, e `gauge_cells` la accetta.
fn sane(b: &Box2, min_w: f32, min_h: f32) -> bool {
    [b.x, b.y, b.right(), b.bottom()]
        .iter()
        .all(|v| v.abs() <= SIDE_MAX)
        && sane_side(b.w, min_w)
        && sane_side(b.h, min_h)
}

/// `true` se `side` sta fra `min` e `SIDE_MAX` (NaN e infiniti no).
fn sane_side(side: f32, min: f32) -> bool {
    (min..=SIDE_MAX).contains(&side)
}

/// Il valore salvato, se è un numero finito.
fn finite(v: Option<f32>) -> Option<f32> {
    v.filter(|v| v.is_finite())
}

/// La larghezza della colonna sinistra entro i suoi limiti: da 240 a W − 554
/// (in un'area che ci sta, W ≥ 794, quindi i limiti non si incrociano).
fn map_w_within(area_w: f32, v: f32) -> f32 {
    v.max(MAP_MIN).min(area_w - RIGHT_MIN - GAP)
}

/// L'altezza dell'HUD entro i suoi limiti: da 140 a `hud_max`. Con una misura degli
/// strumenti (`gauges_want` finita) l'HUD non scende sotto l'altezza che lascia loro più di
/// quanto vogliono: le celle non hanno mai vuoto sopra e sotto i quadranti, e il divisore
/// trascinato in giù si ferma lì.
fn hud_h_within(area_h: f32, v: f32, gauges_want: f32) -> f32 {
    let floor = finite(Some(gauges_want))
        .map_or(HUD_MIN, |w| HUD_MIN.max(area_h - GAP - w.max(GAUGES_MIN)));
    v.max(floor).min(hud_max(area_h, gauges_want))
}

/// Il rettangolo fra i bordi `x0..x1` e `y0..y1`. Se `x0 + (x1 − x0)` si
/// arrotonda oltre `x1`, la larghezza perde l'eccesso (`span`) finché `right()`
/// non supera più `x1` (lo stesso in verticale): così le fasce dei divisori e
/// le celle degli strumenti non entrano nei vicini.
fn from_edges(x0: f32, y0: f32, x1: f32, y1: f32) -> Box2 {
    Box2 {
        x: x0,
        y: y0,
        w: span(x0, x1),
        h: span(y0, y1),
    }
}

/// La lunghezza da `a` a `b` tale che `a + lunghezza ≤ b` anche dopo
/// l'arrotondamento; mai negativa. A ogni giro la lunghezza perde l'eccesso
/// (almeno un ulp): due giri al più in pratica, e a lunghezza 0 la condizione è
/// vera, quindi il giro finisce.
fn span(a: f32, b: f32) -> f32 {
    let mut d = (b - a).max(0.0);
    loop {
        let over = (a + d) - b;
        if d <= 0.0 || over <= 0.0 || over.is_nan() {
            return d.max(0.0);
        }
        d = (d - over).min(d.next_down()).max(0.0);
    }
}

/// L'inizio di un lato lungo `size` che finisce a `end` senza passarlo anche
/// dopo l'arrotondamento (`inizio + size ≤ end`): il lato resta quello esatto e
/// l'inizio scende dell'eccesso (almeno un ulp) a ogni giro, finché la somma
/// non passa più `end`.
fn start_before(end: f32, size: f32) -> f32 {
    let mut start = end - size;
    loop {
        let over = (start + size) - end;
        if over <= 0.0 || over.is_nan() {
            return start;
        }
        start = (start - over).min(start.next_down());
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Task 32 e 36: il riquadro delle azioni prende il fondo della colonna destra, sotto gli
    /// strumenti con `GAUGE_GAP`, largo come loro; la colonna sinistra resta intera; HUD e
    /// strumenti stanno sopra senza toccarlo e con i loro minimi. Le forme cedono
    /// nell'ordine dato: a 908 × 526 la forma di 190 non ci sta (sopra resterebbero 328),
    /// quella di 134 sì; a 908 × 400 nessuna, e la cornice è quella di `page`.
    #[test]
    fn the_actions_take_the_bottom_of_the_right_column() {
        let forms = [190.0, 134.0, 92.0];
        let want = 427.25;
        let a = area(908.0, 526.0);
        let (l, act) = page_with_actions(a, Split::default(), &forms, want).expect("ci sta");
        let (form, box_) = act.expect("un riquadro");
        assert_eq!(form, 1);
        assert_eq!((box_.x, box_.w), (l.gauges.x, l.gauges.w));
        assert!((box_.h - 134.0).abs() < 0.01);
        assert!((box_.bottom() - a.bottom()).abs() < 0.01);
        assert!((box_.y - l.gauges.bottom() - GAUGE_GAP).abs() < 0.01);
        assert_eq!((l.left.y, l.left.h), (a.y, a.h));
        // La colonna destra comincia dopo il divisore verticale della cornice intera: la
        // larghezza iniziale della mappa dipende dall'altezza, e quella dell'area di sopra
        // non deve spostarla.
        for part in [l.hud, l.gauges, box_] {
            assert!(
                (part.x - l.v_split.right()).abs() < 0.01,
                "{part:?} {:?}",
                l.v_split
            );
        }
        // Gli strumenti vorrebbero più di quanto c'è: l'HUD è al minimo e loro hanno il
        // resto, mai meno del loro minimo.
        assert!((l.hud.h - HUD_MIN).abs() < 0.01, "{}", l.hud.h);
        assert!((l.gauges.h - (526.0 - 134.0 - GAUGE_GAP - HUD_MIN - GAP)).abs() < 0.01);
        assert!(l.gauges.h >= GAUGES_MIN - SLACK);
        assert!(!l.gauges.intersects(&box_) && !l.hud.intersects(&box_));
        // A 1268 × 746 gli strumenti prendono quello che vogliono, stretti, e l'HUD il
        // resto: sotto la sua misura iniziale (16:9), sopra il minimo.
        let big = area(1268.0, 746.0);
        let whole = page(big, Split::default()).expect("ci sta");
        let (l, act) = page_with_actions(big, Split::default(), &[134.0], want).expect("ci sta");
        assert_eq!(act.map(|(f, _)| f), Some(0));
        assert_eq!(Some(l.left), Some(whole.left));
        assert!((l.gauges.h - want).abs() < 0.01, "{}", l.gauges.h);
        let hud = 746.0 - 134.0 - GAUGE_GAP - want - GAP;
        assert!((l.hud.h - hud).abs() < 0.01, "{}", l.hud.h);
        assert!(l.hud.h < whole.hud.h && l.hud.h > HUD_MIN);
        // Con strumenti che vogliono poco (meno del loro minimo) gli strumenti hanno il loro
        // minimo e l'HUD tutto il resto, anche oltre la sua misura iniziale (16:9) e oltre il
        // limite di `page` (`GAUGES_ROOM`): nessun vuoto nelle celle (09/12).
        let upper = 746.0 - 134.0 - GAUGE_GAP;
        let roomy = whole.hud.h.min(upper - GAUGES_ROOM - GAP);
        let (l, _) = page_with_actions(big, Split::default(), &[134.0], 200.0).expect("ci sta");
        assert!((l.gauges.h - GAUGES_MIN).abs() < 0.01, "{}", l.gauges.h);
        assert!(
            (l.hud.h - (upper - GAP - GAUGES_MIN)).abs() < 0.01,
            "{}",
            l.hud.h
        );
        assert!(l.hud.h > whole.hud.h && l.hud.h > roomy);
        // Una misura dell'utente più bassa non lascia vuoto negli strumenti: l'HUD sale fin
        // dove gli strumenti hanno quanto vogliono, e il trascinamento si ferma lì.
        let short = Split {
            hud_h: Some(HUD_MIN),
            ..Split::default()
        };
        let (s, _) = page_with_actions(big, short, &[134.0], want).expect("ci sta");
        assert!((s.gauges.h - want).abs() < 0.01, "{}", s.gauges.h);
        let (_, up) = actions_area(big, &[134.0]).expect("ci sta");
        let low = hud_h_from_pointer(up, up.y, want).expect("ci sta");
        assert!((low - (up.h - GAP - want)).abs() < 0.01, "{low}");
        assert!((l.h_split.y - l.hud.bottom()).abs() < 0.01);
        assert!((l.gauges.y - l.h_split.bottom()).abs() < 0.01);
        // Alla finestra minima gli strumenti compatti (216) lasciano all'HUD i 16 px che
        // `page` darebbe loro.
        let small = area(908.0, 526.0);
        let (l, _) = page_with_actions(small, Split::default(), &[132.0], 216.0).expect("ci sta");
        assert!((l.gauges.h - GAUGES_MIN).abs() < 0.01, "{}", l.gauges.h);
        assert!((l.hud.h - (526.0 - 132.0 - GAUGE_GAP - GAP - GAUGES_MIN)).abs() < 0.01);
        // Giro 2 (R2): la misura di partenza sta nei limiti del trascinamento, che con gli
        // strumenti compatti arriva fin lì (una regola sola, `hud_max`), e una misura
        // dell'utente fin lì resta.
        let (_, upper) = actions_area(small, &[132.0]).expect("ci sta");
        let top = hud_h_from_pointer(upper, upper.y + 10_000.0, 216.0).expect("ci sta");
        assert!((top - l.hud.h).abs() < 0.01, "{top} {}", l.hud.h);
        assert!((hud_max(upper.h, 216.0) - l.hud.h).abs() < 0.01);
        let mine = Split {
            hud_h: Some(top),
            ..Split::default()
        };
        let (m, _) = page_with_actions(small, mine, &[132.0], 216.0).expect("ci sta");
        assert!((m.hud.h - l.hud.h).abs() < 0.01 && (m.gauges.h - GAUGES_MIN).abs() < 0.01);
        // Senza misura degli strumenti il limite è quello di prima (`GAUGES_ROOM`).
        assert!(
            (hud_max(upper.h, f32::NAN) - HUD_MIN.max(upper.h - GAUGES_ROOM - GAP)).abs() < 0.01
        );
        // Senza una misura degli strumenti (non finita) l'HUD parte dalla sua iniziale.
        let (l, _) = page_with_actions(big, Split::default(), &[134.0], f32::NAN).expect("ci sta");
        assert!((l.hud.h - roomy).abs() < 0.01, "{}", l.hud.h);
        // Con una misura dell'utente il divisore resta dove l'ha messo lui.
        let mine = Split {
            hud_h: Some(200.0),
            ..Split::default()
        };
        let (l, _) = page_with_actions(big, mine, &[134.0], want).expect("ci sta");
        assert!((l.hud.h - 200.0).abs() < 0.01, "{}", l.hud.h);
        // A 908 × 400 nessuna forma: la cornice intera.
        let low = area(908.0, 400.0);
        let (l, act) = page_with_actions(low, Split::default(), &forms, want).expect("ci sta");
        assert_eq!(act, None);
        assert_eq!(Some(l), page(low, Split::default()));
        // Nessuna forma data, o forme non finite o nulle: nessun riquadro.
        for bad in [&[][..], &[f32::NAN, 0.0, -5.0][..]] {
            assert_eq!(
                page_with_actions(a, Split::default(), bad, want).map(|(_, x)| x),
                Some(None)
            );
        }
        // Senza cornice niente.
        assert_eq!(
            page_with_actions(area(700.0, 526.0), Split::default(), &forms, want),
            None
        );
    }

    /// L'area dei divisori con il riquadro: l'HUD trascinato fin dove si può arriva al più
    /// a lasciare `GAUGES_ROOM` agli strumenti sopra il riquadro.
    #[test]
    fn the_hud_drag_stops_above_the_actions() {
        let a = area(1268.0, 746.0);
        let (_, upper) = actions_area(a, &[134.0]).expect("ci sta");
        assert!((upper.h - (746.0 - 134.0 - GAUGE_GAP)).abs() < 0.01);
        let h = hud_h_from_pointer(upper, upper.y + 10_000.0, f32::NAN).expect("ci sta");
        let l = page(
            upper,
            Split {
                map_w: None,
                hud_h: Some(h),
            },
        )
        .expect("ci sta");
        assert!((l.gauges.h - GAUGES_ROOM).abs() < 0.01);
    }

    /// L'origine dell'area nelle prove: non (0, 0), come nella pagina vera.
    const ORIGIN: (f32, f32) = (14.0, 60.0);

    fn b(x: f32, y: f32, w: f32, h: f32) -> Box2 {
        Box2 { x, y, w, h }
    }

    fn area(w: f32, h: f32) -> Box2 {
        b(ORIGIN.0, ORIGIN.1, w, h)
    }

    fn start(w: f32, h: f32) -> PageLayout {
        page(area(w, h), Split::default()).expect("la cornice ci sta")
    }

    /// Le cinque aree della spec §2.4 e del piano.
    const AREAS: [(f32, f32); 5] = [
        (1268.0, 746.0),
        (908.0, 526.0),
        (908.0, 370.0),
        (794.0, 370.0),
        (1828.0, 966.0),
    ];

    fn parts(l: &PageLayout) -> Vec<Box2> {
        let mut v = vec![l.left, l.v_split, l.hud];
        v.push(l.h_split);
        v.push(l.gauges);
        v
    }

    /// Come i task 12 e 13 passano un rettangolo a egui e lo rileggono:
    /// `Rect::from_min_size` e poi `max − min`, che può perdere qualche ulp.
    fn through_egui(r: &Box2) -> (f32, f32) {
        (r.right() - r.x, r.bottom() - r.y)
    }

    fn close(a: f32, b: f32) -> bool {
        (a - b).abs() < 1e-3
    }

    /// Le regole di ogni cornice: tutto dentro l'area, lati positivi, nessuna
    /// sovrapposizione, i minimi esatti della spec, gli strumenti solo da 370 px
    /// in su, e quello che `page` dà lo accettano `hud` e `gauge_cells`, anche
    /// riletto da egui. Gli spazi di 14 px a meno di un millesimo (con le
    /// coordinate non diadiche); esatti nelle prove con le aree della spec.
    fn check_page(a: Box2, l: &PageLayout) {
        let case = format!("{a:?}");
        let all = parts(l);
        for (i, p) in all.iter().enumerate() {
            assert!(p.w > 0.0 && p.h > 0.0, "{case}: lato non positivo {p:?}");
            assert!(a.contains(p), "{case}: {p:?} fuori dall'area");
            for q in &all[i + 1..] {
                assert!(!p.intersects(q), "{case}: {p:?} e {q:?} si sovrappongono");
            }
        }
        assert!(l.left.w >= MAP_MIN, "{case}: mappa {}", l.left.w);
        assert!(l.hud.w >= RIGHT_MIN, "{case}: colonna {}", l.hud.w);
        assert!(l.hud.h >= HUD_MIN, "{case}: HUD {}", l.hud.h);
        assert_eq!(l.left.h, a.h, "{case}");
        assert!(close(l.hud.x - l.left.right(), GAP), "{case}");
        assert!(close(l.hud.right(), a.right()), "{case}");
        for (w, h) in [(l.hud.w, l.hud.h), through_egui(&l.hud)] {
            assert!(
                hud(w, h).is_some(),
                "{case}: l'HUD {w} × {h} non si dispone"
            );
        }
        let g = l.gauges;
        assert!(g.h >= GAUGES_MIN, "{case}: strumenti {}", g.h);
        assert_eq!(g.w, l.hud.w, "{case}");
        assert!(close(g.y - l.hud.bottom(), GAP), "{case}");
        assert!(close(g.bottom(), a.bottom()), "{case}");
        let (ew, eh) = through_egui(&g);
        let again = b(g.x, g.y, ew, eh);
        assert!(gauge_cells(again).is_some(), "{case}: celle da egui");
        let cells = gauge_cells(g).expect("le celle ci stanno");
        for (i, c) in cells.iter().enumerate() {
            assert!(c.w > 0.0 && c.h > 0.0, "{case}: cella {c:?}");
            assert!(g.contains(c), "{case}: cella {c:?} fuori");
            for d in &cells[i + 1..] {
                assert!(!c.intersects(d), "{case}: celle {c:?} e {d:?}");
            }
        }
    }

    #[test]
    fn default_layout_at_the_start_window() {
        let l = start(1268.0, 746.0);
        assert_eq!(l.left, b(14.0, 60.0, 714.0, 746.0));
        assert_eq!(l.v_split, b(728.0, 60.0, 14.0, 746.0));
        assert_eq!(l.hud, b(742.0, 60.0, 540.0, 303.75));
        assert_eq!(l.h_split, b(742.0, 363.75, 540.0, 14.0));
        assert_eq!(l.gauges, b(742.0, 377.75, 540.0, 428.25));
    }

    #[test]
    fn default_layout_at_the_minimum_window() {
        let l = start(908.0, 526.0);
        assert_eq!(l.left, b(14.0, 60.0, 354.0, 526.0));
        assert_eq!(l.hud, b(382.0, 60.0, 540.0, 212.0));
        assert_eq!(l.gauges, b(382.0, 286.0, 540.0, 300.0));
    }

    #[test]
    fn layout_with_four_alert_rows_and_a_tall_footer() {
        let l = start(908.0, 370.0);
        assert_eq!(l.left.w, 354.0);
        assert_eq!(l.hud, b(382.0, 60.0, 540.0, 140.0));
        assert_eq!(l.gauges, b(382.0, 214.0, 540.0, 216.0));
    }

    #[test]
    fn below_370_the_frame_is_not_placed() {
        // 369: gli strumenti non ci starebbero interi, e nessuna parte si mette
        // rimpicciolita.
        assert_eq!(page(area(908.0, 369.0), Split::default()), None);
        // A 370 ci sono, alti 216: la forma compatta, la più bassa, ci sta intera.
        assert_eq!(start(908.0, 370.0).gauges.h, GAUGES_MIN);
        assert_eq!(GAUGES_MIN, 216.0);
        assert_eq!(FRAME_MIN_H, HUD_MIN + GAP + GAUGES_MIN);
        // A ogni altezza della cornice gli strumenti non scendono sotto il minimo.
        for h in 370..=700 {
            let l = start(908.0, h as f32);
            assert!(l.gauges.h >= GAUGES_MIN, "{h}: {}", l.gauges.h);
            assert!(l.hud.h >= HUD_MIN, "{h}: {}", l.hud.h);
        }
    }

    #[test]
    fn a_wide_screen() {
        let l = start(1828.0, 966.0);
        assert_eq!(l.left.w, 966.0);
        assert_eq!(l.hud, b(994.0, 60.0, 848.0, 477.0));
        assert_eq!(l.gauges, b(994.0, 551.0, 848.0, 475.0));
    }

    #[test]
    fn saved_sizes_are_clamped() {
        let a = area(908.0, 526.0);
        let with = |map_w, hud_h| page(a, Split { map_w, hud_h }).expect("la cornice ci sta");
        assert_eq!(with(Some(50.0), None).left.w, 240.0);
        assert_eq!(with(Some(5000.0), None).left.w, 908.0 - 554.0);
        assert_eq!(with(Some(300.0), None).left.w, 300.0);
        assert_eq!(with(Some(50.0), None).hud.w, 908.0 - 240.0 - 14.0);
        assert_eq!(with(None, Some(10.0)).hud.h, 140.0);
        assert_eq!(with(None, Some(5000.0)).hud.h, 526.0 - 314.0);
        assert_eq!(with(None, Some(180.0)).hud.h, 180.0);
        for (map_w, hud_h) in [(Some(50.0), Some(10.0)), (Some(5000.0), Some(5000.0))] {
            check_page(a, &with(map_w, hud_h));
        }
    }

    #[test]
    fn odd_saved_sizes_fall_back_to_the_start_sizes() {
        let a = area(908.0, 526.0);
        let start = page(a, Split::default());
        for v in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
            let split = Split {
                map_w: Some(v),
                hud_h: Some(v),
            };
            assert_eq!(page(a, split), start, "{v}");
        }
    }

    #[test]
    fn pointer_drags_use_the_same_limits() {
        let a = area(908.0, 526.0);
        let x = |dx: f32| map_w_from_pointer(a, a.x + dx);
        let y = |dy: f32| hud_h_from_pointer(a, a.y + dy, f32::NAN);
        assert_eq!(x(50.0), Some(240.0));
        assert_eq!(x(5000.0), Some(354.0));
        assert_eq!(x(300.0), Some(300.0));
        assert_eq!(y(10.0), Some(140.0));
        assert_eq!(y(5000.0), Some(212.0));
        assert_eq!(y(180.0), Some(180.0));
        // Quello che il puntatore dà, salvato, è la misura della pagina.
        for d in [-1e9, 0.0, 50.0, 180.0, 300.0, 5000.0, 1e9] {
            let split = Split {
                map_w: x(d),
                hud_h: y(d),
            };
            let l = page(a, split).expect("la cornice ci sta");
            assert_eq!(Some(l.left.w), x(d), "{d}");
            assert_eq!(Some(l.hud.h), y(d), "{d}");
        }
        // Senza strumenti non c'è il divisore orizzontale: niente misura.
        let low = area(908.0, 369.0);
        assert_eq!(hud_h_from_pointer(low, low.y + 200.0, f32::NAN), None);
        assert_eq!(map_w_from_pointer(low, low.x + 300.0), None);
        let lowest = area(908.0, 370.0);
        assert_eq!(
            hud_h_from_pointer(lowest, lowest.y + 200.0, f32::NAN),
            Some(140.0)
        );
        assert_eq!(map_w_from_pointer(lowest, lowest.x + 300.0), Some(300.0));
        // Il puntatore che non è un numero non è una misura.
        for v in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
            assert_eq!(map_w_from_pointer(a, v), None);
            assert_eq!(hud_h_from_pointer(a, v, f32::NAN), None);
        }
        // Una cornice che non ci sta non ha divisori.
        let narrow = area(793.0, 526.0);
        assert_eq!(map_w_from_pointer(narrow, narrow.x + 300.0), None);
        assert_eq!(hud_h_from_pointer(narrow, narrow.y + 180.0, f32::NAN), None);
    }

    #[test]
    fn the_parts_tile_the_area() {
        for (w, h) in AREAS {
            let a = area(w, h);
            let l = start(w, h);
            check_page(a, &l);
            // Con le misure della spec i 14 px e i bordi sono esatti.
            assert_eq!(l.hud.x - l.left.right(), GAP, "{w} × {h}");
            assert_eq!(l.hud.right(), a.right(), "{w} × {h}");
            assert_eq!(l.v_split, b(l.left.right(), a.y, GAP, h), "{w} × {h}");
            let (s, g) = (l.h_split, l.gauges);
            assert_eq!(s, b(l.hud.x, l.hud.bottom(), l.hud.w, GAP), "{w} × {h}");
            assert_eq!(l.hud.h + GAP + g.h, h, "{w} × {h}");
            assert_eq!(g.bottom(), a.bottom(), "{w} × {h}");
        }
    }

    #[test]
    fn non_dyadic_coordinates_keep_the_minimums() {
        // Il caso della revisione: la finestra minima a 125 %, con l'origine e la
        // larghezza agganciate ai pixel fisici (97 e 1134 px).
        let a = b(77.6, 60.0, 907.2, 526.0);
        let l = page(a, Split::default()).expect("la cornice ci sta");
        assert_eq!(l.hud.w, RIGHT_MIN);
        assert_eq!(l.gauges.w, RIGHT_MIN);
        check_page(a, &l);
        // Griglie a k/1,25 e k/1,5 px (pixel fisici a 125 % e 150 %), origini
        // comprese, attorno alle soglie: 794, 908, 1268 di larghezza; 140, 370,
        // 526 di altezza. Quello che `page` dà lo accettano `hud` e `gauge_cells`.
        for scale in [1.25f32, 1.5] {
            let at = |k: u32| k as f32 / scale;
            let near = |t: f32| [-1.0, 0.0, 1.0].map(|d| ((t * scale).round() + d) / scale);
            let mut widths: Vec<f32> = (980..=2200).step_by(29).map(at).collect();
            widths.extend([794.0, 908.0, 1268.0].into_iter().flat_map(near));
            let mut heights: Vec<f32> = (160..=1000).step_by(23).map(at).collect();
            heights.extend([140.0, 370.0, 526.0].into_iter().flat_map(near));
            for ox in (0..=200).step_by(47).map(at).chain([77.6]) {
                for oy in (0..=200).step_by(61).map(at).chain([60.0]) {
                    for &w in &widths {
                        for &h in &heights {
                            let a = b(ox, oy, w, h);
                            match page(a, Split::default()) {
                                Some(l) => check_page(a, &l),
                                None => assert!(w < 794.0 || h < 370.0, "{a:?}"),
                            }
                        }
                    }
                }
            }
            // I divisori trascinati (task 16): misure dai puntatori a k/scala, su
            // una griglia più rada.
            for (ox, oy) in [(77.6, 60.0), (at(47), at(61))] {
                for &w in widths.iter().step_by(4) {
                    for &h in heights.iter().step_by(4) {
                        let a = b(ox, oy, w, h);
                        if page(a, Split::default()).is_none() {
                            continue;
                        }
                        for kx in [0, 400, 700, 1400, 4000] {
                            for ky in [0, 190, 400, 900, 4000] {
                                let split = Split {
                                    map_w: map_w_from_pointer(a, ox + at(kx)),
                                    hud_h: hud_h_from_pointer(a, oy + at(ky), f32::NAN),
                                };
                                let l = page(a, split).expect("la cornice ci sta");
                                check_page(a, &l);
                                if let Some(m) = split.map_w {
                                    assert_eq!(l.left.w, m, "{a:?}");
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn a_frame_that_does_not_fit_is_not_placed() {
        assert_eq!(page(area(793.0, 526.0), Split::default()), None);
        assert_eq!(page(area(908.0, 139.0), Split::default()), None);
        assert_eq!(page(area(908.0, 369.9), Split::default()), None);
        assert!(page(area(794.0, 370.0), Split::default()).is_some());
        let odd = [
            b(0.0, 0.0, 0.0, 0.0),
            b(0.0, 0.0, -908.0, 526.0),
            b(0.0, 0.0, 908.0, -526.0),
            b(0.0, 0.0, 0.5, 0.5),
            b(f32::NAN, 0.0, 908.0, 526.0),
            b(0.0, f32::NAN, 908.0, 526.0),
            b(0.0, 0.0, f32::NAN, 526.0),
            b(0.0, 0.0, 908.0, f32::NAN),
            b(f32::INFINITY, 0.0, 908.0, 526.0),
            b(0.0, f32::NEG_INFINITY, 908.0, 526.0),
            b(0.0, 0.0, f32::INFINITY, 526.0),
            b(0.0, 0.0, 908.0, f32::INFINITY),
            b(0.0, 0.0, 1e6, 526.0),
            b(0.0, 0.0, 908.0, 1e6),
            b(f32::MAX, 0.0, 908.0, 526.0),
            b(0.0, 0.0, f32::MAX, f32::MAX),
            // Angolo entro `SIDE_MAX` ma bordi oltre: gli strumenti finirebbero
            // fuori da quello che `gauge_cells` accetta.
            b(99_000.0, 0.0, 2000.0, 1500.0),
            b(0.0, 99_000.0, 2000.0, 1500.0),
            b(1.0, 0.0, 100_000.0, 1500.0),
        ];
        // Al limite esatto la cornice c'è, e le sue parti le accettano `hud` e
        // `gauge_cells` (dentro `check_page`).
        for a in [
            b(0.0, 0.0, 100_000.0, 100_000.0),
            b(-100_000.0, -100_000.0, 100_000.0, 100_000.0),
            b(99_000.0, 98_000.0, 1000.0, 2000.0),
        ] {
            check_page(a, &page(a, Split::default()).expect("al limite ci sta"));
        }
        for a in odd {
            let split = Split {
                map_w: Some(300.0),
                hud_h: Some(200.0),
            };
            assert_eq!(page(a, split), None, "{a:?}");
            assert_eq!(map_w_from_pointer(a, 300.0), None, "{a:?}");
            assert_eq!(hud_h_from_pointer(a, 200.0, f32::NAN), None, "{a:?}");
        }
    }

    #[test]
    fn every_page_size_is_tiled_without_overlaps() {
        let mut widths: Vec<f32> = (0..=2600).step_by(13).map(|v| v as f32).collect();
        // Le posizioni sono lineari a tratti nella misura dell'area: i margini fra
        // le parti hanno il minimo su un vertice dei tratti, e i vertici (le
        // soglie dei limiti) sono qui fra i casi in più.
        widths.extend([793.0, 794.0, 795.0, 908.0, 1268.0, 1828.0]);
        let mut heights: Vec<f32> = (0..=1500).step_by(11).map(|v| v as f32).collect();
        heights.extend([139.0, 140.0, 369.0, 370.0, 453.0, 454.0, 526.0, 746.0]);
        heights.extend([139.9375, 369.9375, 1554.0]);
        let origins = [(0.0, 0.0), ORIGIN, (-300.5, 1000.25)];
        for (ox, oy) in origins {
            for &w in &widths {
                for &h in &heights {
                    let a = b(ox, oy, w, h);
                    match page(a, Split::default()) {
                        Some(l) => {
                            assert!(w >= 794.0 && h >= 370.0, "{a:?}");
                            check_page(a, &l);
                        }
                        None => assert!(w < 794.0 || h < 370.0, "{a:?}"),
                    }
                }
            }
        }
        // Le misure salvate, dalle più strane: le stesse regole.
        let saved = [-1e9, 0.0, 100.0, 239.0, 300.0, 541.0, 5000.0, 1e9];
        for w in (794..=2600).step_by(37).map(|v| v as f32) {
            for h in (370..=1500).step_by(29).map(|v| v as f32) {
                for &m in &saved {
                    for &s in &saved {
                        let a = area(w, h);
                        let split = Split {
                            map_w: Some(m),
                            hud_h: Some(s),
                        };
                        check_page(a, &page(a, split).expect("la cornice ci sta"));
                    }
                }
            }
        }
    }

    #[test]
    fn gauge_cells_are_four_by_two() {
        let g = b(742.0, 377.75, 540.0, 428.25);
        let cells = gauge_cells(g).expect("le celle ci stanno");
        assert_eq!(cells.len(), 8);
        let cw = (540.0 - 3.0 * GAUGE_GAP) / 4.0;
        let ch = (428.25 - GAUGE_GAP) / 2.0;
        let close = |a: f32, b: f32| (a - b).abs() < 1e-3;
        for (i, c) in cells.iter().enumerate() {
            let (col, row) = ((i % 4) as f32, (i / 4) as f32);
            assert!(close(c.x, g.x + col * (cw + GAUGE_GAP)), "{i}: {c:?}");
            assert!(close(c.y, g.y + row * (ch + GAUGE_GAP)), "{i}: {c:?}");
            assert!(close(c.w, cw) && close(c.h, ch), "{i}: {c:?}");
            assert!(g.contains(c), "{i}: {c:?}");
            for d in &cells[i + 1..] {
                assert!(!c.intersects(d), "{i}: {c:?} e {d:?}");
            }
        }
        // Alla finestra minima le celle sono larghe 129 (540 − 3 × 8, diviso 4).
        assert!(close(cw, 129.0));
        assert_eq!(cells[0].x, g.x);
        assert_eq!(cells[0].y, g.y);
        assert_eq!(cells[3].right(), g.right());
        assert_eq!(cells[7].right(), g.right());
        assert_eq!(cells[7].bottom(), g.bottom());
        // Alla finestra minima le celle sono alte 146 (task 36: 8 px fra loro).
        let small = gauge_cells(b(382.0, 286.0, 540.0, 300.0)).expect("ci stanno");
        assert!(small.iter().all(|c| c.h == 146.0), "{small:?}");
        // Il confine di `SLACK`: fino a 1/16 di px sotto i minimi le celle ci
        // sono (la rilettura di egui), un ulp più sotto no.
        let edge = (RIGHT_MIN - SLACK, GAUGES_MIN - SLACK);
        assert!(gauge_cells(b(0.0, 0.0, edge.0, edge.1)).is_some());
        assert!(gauge_cells(b(0.0, 0.0, edge.0.next_down(), edge.1)).is_none());
        assert!(gauge_cells(b(0.0, 0.0, edge.0, edge.1.next_down())).is_none());
        // Un rettangolo che non è quello degli strumenti non ha celle.
        for odd in [
            b(0.0, 0.0, 539.0, 300.0),
            b(0.0, 0.0, 540.0, 177.0),
            b(0.0, 0.0, 0.0, 0.0),
            b(0.0, 0.0, -540.0, 300.0),
            b(f32::NAN, 0.0, 540.0, 300.0),
            b(0.0, 0.0, f32::INFINITY, 300.0),
            b(0.0, 0.0, 540.0, 1e7),
        ] {
            assert_eq!(gauge_cells(odd), None, "{odd:?}");
        }
    }

    fn hud_at(w: f32, h: f32) -> HudLayout {
        hud(w, h).expect("l'HUD ci sta")
    }

    #[test]
    fn hud_elements_by_size() {
        let l = hud_at(540.0, 140.0);
        assert_eq!(l.heading_tape, None);
        assert_eq!(l.roll_radius, None);
        assert_eq!(l.home, None);
        assert_eq!(l.video_tag, None);
        assert_eq!(l.corners, None);
        assert_eq!(l.heading_box, b(239.0, 8.0, 62.0, 26.0));
        assert_eq!(l.speed_tape, b(32.0, 35.0, 64.0, 70.0));
        assert_eq!(l.alt_tape, b(444.0, 35.0, 64.0, 70.0));
        assert_eq!(l.speed_box, b(32.0, 54.0, 64.0, 32.0));
        assert_eq!(l.alt_box, b(444.0, 54.0, 64.0, 32.0));
        assert_eq!(l.vario_box, b(444.0, 88.0, 64.0, 20.0));
        assert_eq!(l.speed_label, b(12.0, 15.0, 140.0, 14.0));
        assert_eq!(l.alt_label, b(388.0, 15.0, 140.0, 14.0));
        assert_eq!(l.px_per_deg, 140.0 / 50.0);

        let l = hud_at(540.0, 196.0);
        let tw = 0.36 * 540.0;
        assert_eq!(
            l.heading_tape,
            Some(b(270.0 - tw / 2.0 - 8.0, 8.0, tw + 16.0, 32.0))
        );
        assert_eq!(l.heading_box, b(239.0, 11.0, 62.0, 26.0));
        assert_eq!(l.roll_radius, Some(36.0));
        assert_eq!(l.video_tag, None);
        assert_eq!(l.home, None);

        let l = hud_at(540.0, 260.0);
        assert_eq!(l.video_tag, Some(b(12.0, 220.0, 300.0, 28.0)));
        assert_eq!(l.home, None);

        let l = hud_at(540.0, 304.0);
        assert_eq!(l.home, Some(b(210.0, 216.0, 120.0, 42.0)));
        assert_eq!(l.corners, None);

        let l = hud_at(760.0, 400.0);
        assert_eq!(
            l.corners,
            Some((b(22.0, 12.0, 190.0, 62.0), b(548.0, 12.0, 190.0, 50.0)))
        );
        assert_eq!(hud_at(759.0, 400.0).corners, None);
        assert_eq!(hud_at(760.0, 399.0).corners, None);

        // Il nastro della rotta non passa i 560 px (più i margini).
        assert_eq!(hud_at(2000.0, 400.0).heading_tape.map(|t| t.w), Some(576.0));
    }

    #[test]
    fn the_ladder_follows_the_spec_window() {
        // 40 × 68 % al centro, finché non tocca il nastro della rotta o il fondo.
        let close = |a: f32, b: f32| (a - b).abs() < 1e-3;
        let l = hud_at(1000.0, 700.0);
        assert_eq!(l.ladder.x, 300.0);
        assert_eq!(l.ladder.w, 400.0);
        assert!(close(l.ladder.y, 112.0), "{:?}", l.ladder);
        assert!(close(l.ladder.bottom(), 588.0), "{:?}", l.ladder);
        // In basso lascia il posto a casa (h ≥ 300), all'etichetta (h ≥ 260).
        assert!(close(hud_at(540.0, 304.0).ladder.bottom(), 304.0 - 92.0));
        assert!(close(hud_at(540.0, 270.0).ladder.bottom(), 270.0 - 46.0));
        assert!(close(hud_at(540.0, 250.0).ladder.bottom(), 0.84 * 250.0));
        // In alto sta sotto il nastro della rotta.
        assert_eq!(hud_at(540.0, 212.0).ladder.y, 46.0);
    }

    /// Gli elementi dell'HUD con il loro nome, la scala di beccheggio esclusa.
    fn elements(l: &HudLayout) -> Vec<(&'static str, Box2)> {
        let mut e = vec![
            ("prua", l.heading_box),
            ("nastro della velocità", l.speed_tape),
            ("finestrella della velocità", l.speed_box),
            ("etichetta della velocità", l.speed_label),
            ("nastro della quota", l.alt_tape),
            ("finestrella della quota", l.alt_box),
            ("finestrella del variometro", l.vario_box),
            ("barra del variometro", l.vario_bar),
            ("etichetta della quota", l.alt_label),
        ];
        e.extend(l.heading_tape.map(|t| ("nastro di rotta", t)));
        if let Some((left, right)) = l.corners {
            e.push(("angolo sinistro", left));
            e.push(("angolo destro", right));
        }
        e.extend(l.home.map(|h| ("casa", h)));
        e.extend(l.video_tag.map(|v| ("etichetta del video", v)));
        e
    }

    /// Le sole sovrapposizioni volute: le finestrelle sopra il loro nastro
    /// (spec §5.2, §5.3). Ogni altra coppia di elementi non si tocca.
    const ON_PURPOSE: [(&str, &str); 4] = [
        ("prua", "nastro di rotta"),
        ("finestrella della velocità", "nastro della velocità"),
        ("finestrella della quota", "nastro della quota"),
        ("finestrella del variometro", "nastro della quota"),
    ];

    /// I punti dell'arco di rollio di raggio `r` (angolo in gradi dalla
    /// verticale, distanza dal centro): l'arco da −60° a +60°, le tacche a 0,
    /// ±10, ±20, ±30, ±45, ±60 (`ROLL_TICK` verso l'esterno) e l'indice, che può
    /// stare a ogni angolo dell'arco (`ROLL_INDEX` verso il centro).
    fn roll_points(r: f32) -> Vec<(i32, f32)> {
        let mut p: Vec<(i32, f32)> = (-60..=60).step_by(2).map(|deg| (deg, r)).collect();
        for t in [0, 10, 20, 30, 45, 60] {
            for deg in [t, -t] {
                p.extend((0..=7).map(|k| (deg, r + ROLL_TICK * k as f32 / 7.0)));
            }
        }
        for deg in (-60..=60).step_by(2) {
            p.extend((0..=5).map(|k| (deg, r - ROLL_INDEX * k as f32 / 5.0)));
        }
        p
    }

    /// Le regole di ogni HUD: tutto dentro, lati positivi, nessuna coppia che si
    /// tocca fuori da `ON_PURPOSE`, la scala di beccheggio fuori da tutti, l'arco
    /// di rollio (con le tacche) 8 px sotto il blocco della rotta e lontano 8 px
    /// da ogni altro elemento.
    fn check_hud(w: f32, h: f32, l: &HudLayout) {
        let case = format!("{w} × {h}");
        let whole = b(0.0, 0.0, w, h);
        let elements = elements(l);
        for (name, r) in &elements {
            assert!(r.w > 0.0 && r.h > 0.0, "{case}: {name} {r:?} vuoto");
            assert!(whole.contains(r), "{case}: {name} {r:?} fuori");
            assert!(!l.ladder.intersects(r), "{case}: scala e {name} {r:?}");
        }
        assert!(l.ladder.w > 0.0 && l.ladder.h > 0.0, "{case}: scala vuota");
        assert!(whole.contains(&l.ladder), "{case}: scala fuori");
        // Il simbolo dell'aereo sta dentro la finestra della scala, di proposito
        // (la scala lo evita con `ladder_clip`), e fuori da ogni altro elemento.
        assert!(
            l.ladder.contains(&l.aircraft),
            "{case}: aereo fuori dalla scala"
        );
        let mut elements = elements;
        elements.push(("simbolo dell'aereo", l.aircraft));
        for (i, (a, p)) in elements.iter().enumerate() {
            for (bn, q) in &elements[i + 1..] {
                let wanted = ON_PURPOSE.contains(&(a, bn)) || ON_PURPOSE.contains(&(bn, a));
                assert!(wanted || !p.intersects(q), "{case}: {a} {p:?} e {bn} {q:?}");
            }
        }
        assert_eq!(l.px_per_deg, h / 50.0, "{case}");
        let Some(r) = l.roll_radius else {
            assert!(h < 196.0, "{case}: niente arco");
            return;
        };
        assert!(h >= 196.0 && r > 0.0, "{case}: raggio {r}");
        let heading_bottom = l.heading_tape.map_or(l.heading_box.bottom(), |t| {
            t.bottom().max(l.heading_box.bottom())
        });
        let (cx, cy) = (w / 2.0, h / 2.0);
        assert!(
            cy - r - 14.0 >= heading_bottom + 8.0,
            "{case}: arco sotto la rotta"
        );
        // L'arco da −60° a +60°, le sue tacche e l'indice (spec §5.1).
        let others: Vec<Box2> = elements.iter().map(|(_, r)| *r).collect();
        for (deg, radius) in roll_points(r) {
            let a = (deg as f32).to_radians();
            let (px, py) = (cx + radius * a.sin(), cy - radius * a.cos());
            assert!(px >= 0.0 && px <= w && py >= 0.0, "{case}: arco fuori");
            for o in &others {
                let dx = (o.x - px).max(0.0).max(px - o.right());
                let dy = (o.y - py).max(0.0).max(py - o.bottom());
                assert!(
                    dx.hypot(dy) >= 8.0 - 1e-3,
                    "{case}: arco a {deg}° ({px}, {py}) vicino a {o:?}"
                );
            }
        }
    }

    #[test]
    fn hud_layout_never_overlaps() {
        for w in [540.0, 654.0, 760.0, 1204.0] {
            for h in [140.0, 196.0, 212.0, 260.0, 304.0, 400.0, 432.0, 700.0] {
                check_hud(w, h, &hud_at(w, h));
            }
        }
        // Le misure vere dell'HUD alle finestre di riferimento (spec §2.4).
        for (w, h) in [(540.0, 303.75), (563.0, 331.0), (848.0, 477.0)] {
            check_hud(w, h, &hud_at(w, h));
        }
    }

    #[test]
    fn every_hud_size_keeps_its_elements_apart() {
        let mut widths: Vec<f32> = (0..=2400).step_by(17).map(|v| v as f32).collect();
        // Le posizioni sono lineari a tratti in (w, h): ogni margine ha il minimo
        // su un vertice dei tratti, e i vertici sono qui fra i casi in più
        // (xl e xr a 960, il nastro di rotta a 1555,6; la scala a 287,5 e 575,
        // casa sopra i nastri a 352), con le soglie e le misure con `SLACK` tolto.
        widths.extend([539.0, 540.0, 759.0, 760.0, 960.0, 1554.0, 1556.0]);
        widths.extend([RIGHT_MIN - SLACK, 1555.5, 1555.625]);
        let mut heights: Vec<f32> = (0..=1600).step_by(13).map(|v| v as f32).collect();
        heights.extend([139.0, 140.0, 195.0, 196.0, 259.0, 260.0, 299.0, 300.0]);
        heights.extend([399.0, 400.0, 1014.0, 1280.0, 287.5, 352.0, 575.0]);
        heights.extend([HUD_MIN - SLACK, 303.75, 331.0, 477.0]);
        for &w in &widths {
            for &h in &heights {
                match hud(w, h) {
                    Some(l) => {
                        assert!(w >= RIGHT_MIN - SLACK && h >= HUD_MIN - SLACK, "{w} × {h}");
                        check_hud(w, h, &l);
                    }
                    None => assert!(w < RIGHT_MIN - SLACK || h < HUD_MIN - SLACK, "{w} × {h}"),
                }
            }
        }
    }

    /// La distanza di (x, y) dalla fascia dell'arco di rollio di raggio `r` con
    /// centro `c`: il settore di corona fra `r − ROLL_INDEX` e `r + ROLL_TICK`,
    /// da −60° a +60° dalla verticale (arco, tacche e indice in ogni posto).
    fn band_distance(r: f32, c: (f32, f32), x: f32, y: f32) -> f32 {
        let (dx, up) = (x - c.0, c.1 - y);
        let (lo, hi) = (r - ROLL_INDEX, r + ROLL_TICK);
        let rho = dx.hypot(up);
        if dx.atan2(up).abs() <= 60f32.to_radians() {
            return (lo - rho).max(rho - hi).max(0.0);
        }
        // Fuori dal settore: la distanza dal segmento radiale più vicino, a ±60°.
        let (s, k) = (
            dx.signum() * 60f32.to_radians().sin(),
            60f32.to_radians().cos(),
        );
        let t = (dx * s + up * k).clamp(lo, hi);
        (dx - t * s).hypot(up - t * k)
    }

    fn box_distance(b: &Box2, x: f32, y: f32) -> f32 {
        let dx = (b.x - x).max(0.0).max(x - b.right());
        let dy = (b.y - y).max(0.0).max(y - b.bottom());
        dx.hypot(dy)
    }

    /// Le misure dell'HUD per le prove della scala: quelle di
    /// `hud_layout_never_overlaps`, quelle vere e una griglia rada con i vertici.
    fn ladder_sizes() -> Vec<(f32, f32)> {
        let mut sizes = Vec::new();
        let mut widths = vec![RIGHT_MIN - SLACK, 540.0, 563.0, 654.0, 760.0, 848.0, 960.0];
        widths.extend([1204.0, 1556.0, 2400.0]);
        let mut heights = vec![HUD_MIN - SLACK, 140.0, 195.9, 196.0, 212.0, 260.0, 287.5];
        heights.extend([
            303.75, 304.0, 331.0, 352.0, 400.0, 432.0, 477.0, 575.0, 700.0,
        ]);
        heights.extend([1014.0, 1600.0]);
        for &w in &widths {
            for &h in &heights {
                sizes.push((w, h));
            }
        }
        sizes
    }

    #[test]
    fn the_pitch_ladder_never_crosses_the_roll_arc_or_the_aircraft() {
        for (w, h) in ladder_sizes() {
            let l = hud_at(w, h);
            let clip = l.ladder_clip;
            let case = format!("{w} × {h}");
            assert_eq!(clip.window, l.ladder, "{case}");
            assert_eq!(clip.arc.is_some(), l.roll_radius.is_some(), "{case}");
            let (cx, cy) = (w / 2.0, h / 2.0);
            // Quanto un punto della scala dista da quello che deve evitare.
            let clearance = |x: f32, y: f32| {
                let arc = l
                    .roll_radius
                    .map_or(f32::INFINITY, |r| band_distance(r, (cx, cy), x, y));
                arc.min(box_distance(&l.aircraft, x, y))
            };
            // Le linee della scala ogni 5° da −30° a +30°, con il beccheggio da
            // −30° a +30° a passi di 1° e il rollio a 0 e ±45°: ogni punto
            // permesso dal ritaglio sta a `LADDER_CLEAR` px da arco, tacche,
            // indice e aereo. Le linee sono lunghe quanto la finestra.
            for pitch in -30..=30 {
                for roll in [-45.0f32, 0.0, 45.0] {
                    let (sin, cos) = roll.to_radians().sin_cos();
                    for line in (-30..=30).step_by(5) {
                        let off = (line - pitch) as f32 * l.px_per_deg;
                        let half = l.ladder.w / 2.0;
                        let mut s = -half;
                        while s <= half {
                            // Lungo la linea (ruotata di −rollio), `off` px sopra il centro.
                            let x = cx + s * cos + off * sin;
                            let y = cy + s * sin - off * cos;
                            if clip.contains_point(x, y) {
                                let c = clearance(x, y);
                                assert!(c >= LADDER_CLEAR - 1e-3, "{case}: ({x}, {y}) a {c} px");
                            }
                            s += 2.0;
                        }
                    }
                }
            }
            // I numeri della scala: ogni rettangolo 28 × 14 che il ritaglio accetta
            // sta a `LADDER_CLEAR` px da tutto quello che la scala evita.
            let mut y = l.ladder.y;
            while y + 14.0 <= l.ladder.bottom() {
                let mut x = l.ladder.x;
                while x + 28.0 <= l.ladder.right() {
                    let label = b(x, y, 28.0, 14.0);
                    if clip.contains_box(&label) {
                        for i in 0..=7 {
                            for j in 0..=3 {
                                let (px, py) = (x + 4.0 * i as f32, y + 14.0 * j as f32 / 3.0);
                                assert!(clip.contains_point(px, py), "{case}: {label:?}");
                                let c = clearance(px, py);
                                assert!(c >= LADDER_CLEAR - 1e-3, "{case}: {label:?} a {c} px");
                            }
                        }
                    }
                    x += 5.0;
                }
                y += 3.0;
            }
            // Il ritaglio non è vuoto: la scala si vede sempre, almeno sotto.
            assert!(
                clip.contains_point(cx, l.ladder.bottom()),
                "{case}: scala invisibile"
            );
        }
    }

    #[test]
    fn a_tall_narrow_hud_keeps_the_roll_arc_off_the_tapes() {
        // 540 × 700 (HUD trascinato in alto): 0,36 h darebbe 252 px e l'arco
        // passerebbe sopra i nastri; il raggio si ferma 8 px prima.
        let l = hud_at(540.0, 700.0);
        let r = l.roll_radius.expect("c'è l'arco");
        let xl = l.speed_tape.right();
        let reach = (r + 14.0) * 60f32.to_radians().sin();
        assert!((270.0 - reach - (xl + 8.0)).abs() < 1e-3, "raggio {r}");
        // 540 × 432: h/2 − 62 darebbe 154 e la tacca a 45° arriverebbe a 7 px
        // dall'etichetta «VEL. SUOLO»; il raggio si ferma 8 px prima del suo
        // angolo più vicino, (152, 102), lontano 118 × 114 dal centro.
        let r = hud_at(540.0, 432.0).roll_radius.expect("c'è l'arco");
        assert!(
            (r - (118f32.hypot(114.0) - 22.0)).abs() < 1e-3,
            "raggio {r}"
        );
    }

    #[test]
    fn odd_hud_sizes_place_nothing() {
        let odd = [
            (0.0, 0.0),
            (-540.0, 300.0),
            (540.0, -300.0),
            (539.0, 300.0),
            (540.0, 139.0),
            (f32::NAN, 300.0),
            (540.0, f32::NAN),
            (f32::INFINITY, 300.0),
            (540.0, f32::INFINITY),
            (f32::NEG_INFINITY, 300.0),
            (1e6, 300.0),
            (540.0, 1e6),
            (f32::MAX, f32::MAX),
        ];
        for (w, h) in odd {
            assert_eq!(hud(w, h), None, "{w} × {h}");
        }
    }

    #[test]
    fn the_frame_shows_parts_blank_or_too_small() {
        assert_eq!(frame_view(true, true), FrameView::Parts);
        // La cornice compare appena ci sta, anche a binario in movimento.
        assert_eq!(frame_view(true, false), FrameView::Parts);
        // Entrando nella pagina, a binario che si stringe: solo il fondo.
        assert_eq!(frame_view(false, false), FrameView::Blank);
        assert_eq!(frame_view(false, true), FrameView::TooSmall);
        // I due casi veri: a 1000 px di finestra il binario a 232 lascia 740 px
        // (fondo), a 64 ne lascia 908 (parti); con molti avvisi 130 px d'altezza.
        let entering = page(area(740.0, 526.0), Split::default()).is_some();
        assert_eq!(frame_view(entering, false), FrameView::Blank);
        let settled = page(area(908.0, 526.0), Split::default()).is_some();
        assert_eq!(frame_view(settled, true), FrameView::Parts);
        let low = page(area(908.0, 130.0), Split::default()).is_some();
        assert_eq!(frame_view(low, true), FrameView::TooSmall);
        assert_eq!((FRAME_MIN_W, FRAME_MIN_H, HUD_MIN), (794.0, 370.0, 140.0));
    }

    #[test]
    fn boxes_touching_on_a_side_do_not_intersect() {
        let a = b(0.0, 0.0, 10.0, 10.0);
        assert!(!a.intersects(&b(10.0, 0.0, 5.0, 10.0)));
        assert!(!a.intersects(&b(0.0, 10.0, 10.0, 5.0)));
        assert!(a.intersects(&b(9.5, 9.5, 5.0, 5.0)));
        assert!(a.contains(&a));
        assert!(a.contains(&b(2.0, 2.0, 8.0, 8.0)));
        assert!(!a.contains(&b(2.0, 2.0, 8.5, 8.0)));
        let nan = b(f32::NAN, 0.0, 1.0, 1.0);
        assert!(!a.intersects(&nan) && !nan.intersects(&a));
        assert!(!a.contains(&nan) && !nan.contains(&a));
        let endless = b(0.0, 0.0, f32::INFINITY, f32::INFINITY);
        let inside = b(1.0, 1.0, 1.0, 1.0);
        assert!(!endless.contains(&inside) && !endless.intersects(&inside));
        assert!(!inside.intersects(&endless) && !inside.contains(&endless));
        assert_eq!((a.right(), a.bottom()), (10.0, 10.0));
    }
}
