//! La colonna principale durante la sessione: la striscia delle sei pose, il
//! disegno della posa con la riga di supporto, i pulsanti e i motivi per cui la
//! posa non si può ancora confermare.

use eframe::egui::{
    self, text::LayoutJob, vec2, CornerRadius, FontId, Label, Pos2, Rect, RichText, Sense, Stroke,
    StrokeKind, TextFormat, Ui, Vec2,
};
use gc_core::calc::pose::{limit_deg, AccelPose, PoseVerdict, HOLD, PROCEDURE};
use gc_core::calib::accel::{AccelPhase, AccelRequest, AccelView};
use gc_core::calib::{CalError, CalRequest};

use super::conditions::IMU_NAMES;
use super::guide::{data as guide_data, guide_block, GuideData};
use super::{refusal_line, AccelSnapshot, Actions};
use crate::calib_ui::{action_button, checkbox, procedure_tag, TagKind};
use crate::drone::pose_scene::{
    draw_pose_scene, draw_thumbnail, HoldRing, PoseScene, SceneVector, Support, EXPECTED_WIDTH,
    VECTOR_WIDTH,
};
use crate::drone::Att;
use crate::fmt::{num, MISSING};
use crate::theme::{Face, Tokens};
use crate::widgets::{self, Icon, PANEL_PAD};

/// Il testo del pulsante principale della posa.
pub const CONFIRM: &str = "Conferma posizione";
/// Il pulsante che apre la finestra dell'annullamento.
pub const CANCEL: &str = "Annulla (riavvia la FC)";
/// Le due caselle sotto i pulsanti.
pub const AUTO_CONFIRM: &str = "Conferma da sola dopo la tenuta";
pub const LEVEL_CHECKED: &str = "Ho controllato il piano con la livella";
/// Quello che la zona di disegno dice dopo l'eco, finché arriva la richiesta
/// successiva (la prova del campione preso).
pub const SAMPLING: &str = "Fermo: la scheda sta campionando";
/// La riga di supporto dopo l'eco, prima del suo ACK.
const ECHOED: &str = "Conferma inviata · aspetto la risposta della scheda, non muovere il drone";
/// La riga di supporto mentre la scheda campiona (l'ACK dell'eco è arrivato).
const SAMPLED: &str = "Non muovere il drone finché la scheda non chiede la posizione successiva";

/// Lo stato di una tessera della striscia delle pose.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TileState {
    Todo,
    Now,
    Done,
}

/// La posa che la scheda chiede adesso; `None` fuori da `Pose`.
pub fn requested(view: &AccelView) -> Option<AccelPose> {
    match view.phase {
        AccelPhase::Pose { pose, .. } => Some(pose),
        _ => None,
    }
}

/// Fatta se la scheda l'ha passata, "In corso" se è quella che chiede adesso,
/// altrimenti da fare.
pub fn tile_state(pose: AccelPose, view: &AccelView) -> TileState {
    if view.done.contains(&pose) {
        TileState::Done
    } else if requested(view) == Some(pose) {
        TileState::Now
    } else {
        TileState::Todo
    }
}

/// Margine interno di una tessera e distanza fra le tessere.
const TILE_PAD: f32 = 10.0;
const TILE_GAP: f32 = 8.0;
/// La miniatura a sinistra di ogni tessera, la più grande quando la riga lascia
/// spazio, e la distanza dal testo.
const THUMB: f32 = 44.0;
const THUMB_MAX: f32 = 64.0;
const THUMB_GAP: f32 = 8.0;
/// L'icona della tessera fatta e la distanza dalla parola.
const TILE_ICON: f32 = 14.0;
const TILE_ICON_GAP: f32 = 5.0;
/// Le parole di stato delle tessere: "In corso" è la parola del passo attuale
/// in tutte le pagine di calibrazione.
const TILE_DONE: &str = "Fatta";
const TILE_NOW: &str = "In corso";
const TILE_TODO: &str = "Da fare";

/// Le parole di stato delle tessere: quelle della sessione ("Fatta", "In
/// corso", "Da fare") o quelle della verifica dopo il riavvio.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TileWords {
    pub done: &'static str,
    pub now: &'static str,
    pub todo: &'static str,
}

/// Le parole delle tessere della sessione delle sei pose.
const SESSION_WORDS: TileWords = TileWords {
    done: TILE_DONE,
    now: TILE_NOW,
    todo: TILE_TODO,
};

/// Le sei tessere stanno in una riga se ognuna ha almeno `widest_tile`.
pub fn strip_fits(available: f32, widest_tile: f32) -> bool {
    let n = AccelPose::ALL.len() as f32;
    n * widest_tile + (n - 1.0) * TILE_GAP <= available
}

fn tile_title_font() -> FontId {
    Face::Semibold.font(12.5)
}

fn tile_state_font() -> FontId {
    Face::Body.font(11.5)
}

fn tile_title(i: usize, pose: AccelPose) -> String {
    format!("{} · {}", i + 1, pose.label())
}

/// La larghezza minima di una tessera: la miniatura e un testo largo quanto
/// basta perché ogni titolo stia in due righe senza spezzare una parola, e
/// ogni parola di stato in una riga.
fn widest_tile(ui: &Ui, words: TileWords) -> f32 {
    let width = |text: &str, font: FontId| {
        ui.painter()
            .layout_no_wrap(text.to_string(), font, egui::Color32::WHITE)
            .size()
            .x
    };
    let titles = AccelPose::ALL
        .iter()
        .enumerate()
        .map(|(i, pose)| {
            let title = tile_title(i, *pose);
            let words: Vec<&str> = title.split(' ').collect();
            // Il punto migliore dove andare a capo: la più larga delle due righe
            // è la più stretta possibile.
            (1..words.len())
                .map(|k| {
                    let a = width(&words[..k].join(" "), tile_title_font());
                    let b = width(&words[k..].join(" "), tile_title_font());
                    a.max(b)
                })
                .fold(f32::INFINITY, f32::min)
        })
        .fold(0.0, f32::max);
    let states = [
        width(words.done, tile_state_font()) + TILE_ICON + TILE_ICON_GAP,
        width(words.now, tile_state_font()),
        width(words.todo, tile_state_font()),
    ]
    .into_iter()
    .fold(0.0, f32::max);
    // Due punti di respiro per gli spazi che il testo a capo lascia in fondo.
    2.0 * TILE_PAD + THUMB + THUMB_GAP + titles.max(states) + 2.0
}

/// Il testo che prende il posto della striscia quando le tessere non stanno.
pub fn strip_text(view: &AccelView) -> (String, String) {
    match requested(view) {
        Some(pose) => {
            let k = AccelPose::ALL.iter().position(|p| *p == pose).unwrap_or(0) + 1;
            (format!("Posizione {k} di 6"), pose.label().to_string())
        }
        None => {
            let done = view.done.len();
            let tail = match done {
                0 => "nessuna fatta".to_string(),
                1 => "una fatta".to_string(),
                n => format!("{n} fatte"),
            };
            ("Sei posizioni".to_string(), tail)
        }
    }
}

/// La striscia delle sei pose della sessione: per ogni posa la miniatura, "k ·
/// etichetta" e la parola del suo stato; se le tessere non stanno, il testo di
/// `strip_text`.
pub fn pose_strip(ui: &mut Ui, t: &Tokens, view: &AccelView) {
    strip(
        ui,
        t,
        |pose| tile_state(pose, view),
        SESSION_WORDS,
        strip_text(view),
    );
}

/// Le sei tessere con lo stato dato da `state` e le parole `words`; se non
/// stanno in una riga, il testo `fallback` (in testo, poi in `*-set`).
pub fn strip(
    ui: &mut Ui,
    t: &Tokens,
    state: impl Fn(AccelPose) -> TileState,
    words: TileWords,
    fallback: (String, String),
) {
    let width = ui.available_width();
    let widest = widest_tile(ui, words);
    if !strip_fits(width, widest) {
        let (head, tail) = fallback;
        let mut job = LayoutJob::default();
        job.wrap.max_width = width;
        job.append(
            &head,
            0.0,
            TextFormat::simple(Face::Semibold.font(14.0), t.tx),
        );
        job.append(
            &format!(" · {tail}"),
            0.0,
            TextFormat::simple(Face::Body.font(14.0), t.acc),
        );
        ui.add(Label::new(job).wrap());
        return;
    }
    let cell = (width - TILE_GAP * 5.0) / 6.0;
    // La miniatura cresce con lo spazio che la tessera ha in più del minimo.
    let thumb = (cell - widest + THUMB).clamp(THUMB, THUMB_MAX);
    let text_w = cell - 2.0 * TILE_PAD - thumb - THUMB_GAP;
    let tiles: Vec<_> = AccelPose::ALL
        .iter()
        .enumerate()
        .map(|(i, pose)| {
            let state = state(*pose);
            let title_color = if state == TileState::Now { t.acc } else { t.tx };
            let title =
                ui.painter()
                    .layout(tile_title(i, *pose), tile_title_font(), title_color, text_w);
            let (icon, color, word) = match state {
                TileState::Done => (Some(Icon::Check), t.ok, words.done),
                TileState::Now => (None, t.acc, words.now),
                TileState::Todo => (None, t.tx3, words.todo),
            };
            let word = ui
                .painter()
                .layout_no_wrap(word.to_string(), tile_state_font(), color);
            (*pose, state, title, icon, color, word)
        })
        .collect();
    let title_h = tiles.iter().map(|tile| tile.2.size().y).fold(0.0, f32::max);
    let word_h = tiles
        .iter()
        .map(|tile| tile.5.size().y)
        .fold(TILE_ICON, f32::max);
    let inner = (title_h + 4.0 + word_h).max(thumb);
    let height = 2.0 * TILE_PAD + inner;
    let (rect, _) = ui.allocate_exact_size(vec2(width, height), Sense::hover());
    let painter = ui.painter();
    for (i, (pose, state, title, icon, color, word)) in tiles.into_iter().enumerate() {
        let left = rect.left() + i as f32 * (cell + TILE_GAP);
        let tile = Rect::from_min_size(Pos2::new(left, rect.top()), vec2(cell, height));
        let (fill, stroke) = if state == TileState::Now {
            (t.acc_soft, t.acc)
        } else {
            (t.panel, t.line)
        };
        painter.rect(
            tile,
            CornerRadius::same(8),
            fill,
            Stroke::new(1.0, stroke),
            StrokeKind::Inside,
        );
        let thumb = Rect::from_min_size(
            Pos2::new(tile.left() + TILE_PAD, tile.center().y - thumb / 2.0),
            Vec2::splat(thumb),
        );
        let thumb_color = match state {
            TileState::Done => t.tx2,
            TileState::Now => t.tgt,
            TileState::Todo => t.tx3,
        };
        if state == TileState::Now {
            // L'anello magenta della posa da raggiungere, fuori dal disegno:
            // le sei miniature hanno la stessa misura e gli stessi segni.
            painter.rect_stroke(
                thumb,
                CornerRadius::same(8),
                Stroke::new(1.5, t.tgt),
                StrokeKind::Outside,
            );
        }
        draw_thumbnail(painter, thumb, target(pose), thumb_color, t);
        let text_left = thumb.right() + THUMB_GAP;
        let top = tile.center().y - (title_h + 4.0 + word_h) / 2.0;
        painter.galley(Pos2::new(text_left, top), title, t.tx);
        let row_top = top + title_h + 4.0;
        let mut x = text_left;
        if let Some(icon) = icon {
            widgets::paint_icon(
                painter,
                Rect::from_min_size(
                    Pos2::new(x, row_top + (word_h - TILE_ICON) / 2.0),
                    Vec2::splat(TILE_ICON),
                ),
                icon,
                color,
            );
            x += TILE_ICON + TILE_ICON_GAP;
        }
        let y = row_top + (word_h - word.size().y) / 2.0;
        painter.galley(Pos2::new(x, y), word, color);
    }
}

/// Il limite dell'angolo dalla posa: 5° in piano, 15° nelle altre (quello del
/// verdetto e della guida della posa).
fn angle_limit(pose: AccelPose) -> f64 {
    limit_deg(pose, &PROCEDURE)
}

/// Il più grande degli angoli dalla posa delle due IMU, se ce n'è almeno uno.
fn worst_angle(v: &PoseVerdict) -> Option<f64> {
    v.imu.iter().filter_map(|c| c.angle_deg).reduce(f64::max)
}

/// Le IMU senza dati nel verdetto (nessuna media della serie).
fn missing(v: &PoseVerdict) -> Vec<usize> {
    (0..2).filter(|i| v.imu[*i].mean_mg.is_none()).collect()
}

/// Una velocità angolare in rad/s scritta in °/s, l'unità di tutta la pagina.
fn deg_s(rad_s: f64) -> String {
    format!("{} °/s", num(Some(rad_s.to_degrees()), 1))
}

/// Un motivo per cui la posa non è pronta: la forma breve per la riga di
/// supporto e quella intera, con il valore e la soglia, accanto al pulsante. Un
/// fatto si scrive una volta per forma: le due non sono mai la stessa frase.
#[derive(Debug, Clone, PartialEq)]
pub struct Reason {
    pub short: String,
    pub full: String,
}

fn reason(short: impl Into<String>, full: impl Into<String>) -> Reason {
    Reason {
        short: short.into(),
        full: full.into(),
    }
}

/// La riga quando mancano i dati di tutte e due le IMU.
const BOTH_MISSING: &str = "Nessun dato dalle due IMU";

/// I dati delle IMU non sono freschi (lo sa il worker, non il verdetto).
fn not_fresh() -> Reason {
    reason(
        "Dati delle IMU non freschi",
        format!(
            "Dati delle IMU non freschi: nessun campione negli ultimi {} ms ({})",
            PROCEDURE.max_gap_ms,
            TagKind::Tolerance.text()
        ),
    )
}

/// Ogni motivo per cui la posa non è pronta, nell'ordine in cui conta: prima i
/// dati che il worker sa non buoni (IMU senza dati, dati non freschi, flussi
/// distaccati, angolo non calcolabile: un angolo da dati così non è un valore
/// vero), poi l'angolo dalla posa (la IMU più lontana per prima: lo stesso
/// movimento cura anche la separazione), poi quello che aspettare non risolve
/// (separazione dalle pose confermate, che conta solo con l'angolo già dentro il
/// limite, livella), poi il movimento e infine "ferma da". Vuoto se è pronta.
pub fn pose_reasons(v: &PoseVerdict, live: [bool; 2]) -> Vec<Reason> {
    let tol = TagKind::Tolerance.text();
    let gap = PROCEDURE.max_gap_ms;
    let hold_ms = HOLD.as_millis() as u64;
    let limit = angle_limit(v.pose);
    let mut data = Vec::new();
    let mut angles: Vec<(f64, Reason)> = Vec::new();
    let mut fixed = Vec::new();
    let mut stale = Vec::new();
    let mut streams = Vec::new();
    let mut uncomputable = Vec::new();
    let mut moving = Vec::new();
    let mut holding: Vec<(u64, Reason)> = Vec::new();
    match missing(v).as_slice() {
        [_, _] => data.push(reason(
            BOTH_MISSING,
            format!("{BOTH_MISSING} (RAW_IMU e SCALED_IMU2): la posa non si può verificare"),
        )),
        [i] => {
            let (name, message) = IMU_NAMES[*i];
            data.push(reason(
                format!("Nessun dato dall'{name} ({message})"),
                format!(
                    "{name}: nessun dato da {message} · la posa si conferma solo con tutte e \
                     due le IMU ({})",
                    TagKind::Choice.text()
                ),
            ));
        }
        _ => {}
    }
    for (i, c) in v.imu.iter().enumerate() {
        let (name, message) = IMU_NAMES[i];
        if c.mean_mg.is_none() {
            continue;
        }
        if !live[i] {
            stale.push(reason(
                "Dati delle IMU non freschi",
                format!("{name}: nessun campione da {message} negli ultimi {gap} ms ({tol})"),
            ));
        }
        match c.angle_deg {
            None => uncomputable.push(reason(
                "Angolo dalla posa non calcolabile",
                format!("{name}: angolo dalla posa non calcolabile (accelerazione nulla)"),
            )),
            Some(a) if !c.angle_ok => angles.push((
                a,
                reason(
                    format!("Ruota ancora di {}°", num(Some(a.round()), 0)),
                    format!(
                        "{name}: {}° dalla posa, limite {}° ({tol})",
                        num(Some(a), 1),
                        num(Some(limit), 0)
                    ),
                ),
            )),
            Some(_) => {}
        }
        // La separazione dice qualcosa solo con l'angolo già dentro il limite.
        if !c.separation_ok && c.angle_ok {
            fixed.push(match c.separation_deg {
                Some(s) => reason(
                    "Troppo vicina a una posa già confermata",
                    format!(
                        "{name}: {}° da una posa già confermata, minimo {}° ({tol})",
                        num(Some(s), 1),
                        num(Some(PROCEDURE.separation_deg), 0)
                    ),
                ),
                None => reason(
                    "Distanza dalle pose confermate non calcolabile",
                    format!("{name}: distanza dalle pose confermate non calcolabile"),
                ),
            });
        }
        if !c.still_ok {
            let shake = "Il drone si muove: tienilo fermo";
            if let Some(s) = c.spread_mg.filter(|s| *s >= PROCEDURE.still_mg) {
                moving.push(reason(
                    shake,
                    format!(
                        "{name}: dispersione {} mG, limite {} mG ({tol})",
                        num(Some(s), 0),
                        num(Some(PROCEDURE.still_mg), 0)
                    ),
                ));
            }
            if let Some(g) = c.gyro_rad_s.filter(|g| *g >= PROCEDURE.gyro_rad_s) {
                moving.push(reason(
                    shake,
                    format!(
                        "{name}: giroscopio {}, limite {} ({tol})",
                        deg_s(g),
                        deg_s(PROCEDURE.gyro_rad_s)
                    ),
                ));
            }
            if let Some(g) = c.gap_ms.filter(|g| *g > gap) {
                moving.push(reason(
                    "Buco nei dati delle IMU",
                    format!("{name}: buco di {g} ms fra due campioni, limite {gap} ms ({tol})"),
                ));
            }
            if c.still_ms < hold_ms {
                let left = (hold_ms - c.still_ms) as f64 / 1000.0;
                holding.push((
                    c.still_ms,
                    reason(
                        format!("Tieni fermo · {} s", num(Some(left), 1)),
                        format!(
                            "{name}: ferma da {} s su {} s ({tol})",
                            num(Some(c.still_ms as f64 / 1000.0), 1),
                            num(Some(hold_ms as f64 / 1000.0), 1)
                        ),
                    ),
                ));
            }
        }
    }
    if v.pose == AccelPose::Level && !v.level_checked {
        fixed.push(reason(
            "Controlla il piano con la livella",
            "Piano non controllato con la livella: controllalo e spunta la casella qui sotto \
             (osservazione dell'operatore)",
        ));
    }
    // Il distacco fra i flussi: con un'IMU senza dati l'ha già detto la sua riga.
    if !v.streams_ok && missing(v).is_empty() {
        streams.push(match v.streams_gap_ms {
            Some(g) => reason(
                "I flussi delle due IMU non vanno di pari passo",
                format!("I flussi delle due IMU distano {g} ms, limite {gap} ms ({tol})"),
            ),
            None => reason(
                "Manca il flusso di una IMU",
                "Manca il flusso di una delle due IMU: nessun campione da confrontare",
            ),
        });
    }
    angles.sort_by(|a, b| b.0.total_cmp(&a.0));
    holding.sort_by_key(|(still, _)| *still);
    let mut why: Vec<Reason> = data
        .into_iter()
        .chain(stale)
        .chain(streams)
        .chain(uncomputable)
        .chain(angles.into_iter().map(|(_, r)| r))
        .chain(fixed)
        .chain(moving)
        .chain(holding.into_iter().map(|(_, r)| r))
        .collect();
    if why.is_empty() && !v.ready {
        why.push(not_fresh());
    }
    why
}

/// La forma intera dei motivi, nell'ordine di `pose_reasons`.
pub fn pose_blockers(v: &PoseVerdict, live: [bool; 2]) -> Vec<String> {
    pose_reasons(v, live).into_iter().map(|r| r.full).collect()
}

/// La riga di supporto sotto il disegno: la posa giusta, o la forma breve del
/// primo motivo ("Ruota ancora di 34°", "Tieni fermo · 0,6 s", …). "—" senza
/// verdetto.
pub fn status_line(v: Option<&PoseVerdict>) -> String {
    let Some(v) = v else {
        return MISSING.to_string();
    };
    first_short(v, [true; 2])
}

/// Come `status_line`, con le IMU vive secondo il worker.
pub fn support_line(v: Option<&PoseVerdict>, live: [bool; 2]) -> String {
    match v {
        Some(v) if !live.iter().all(|l| *l) => first_short(v, live),
        _ => status_line(v),
    }
}

/// La posa giusta, o la forma breve del primo motivo.
fn first_short(v: &PoseVerdict, live: [bool; 2]) -> String {
    let reasons = pose_reasons(v, live);
    if v.ready && reasons.is_empty() {
        return format!(
            "Posizione giusta · scarto {}° · conferma per passare alla posizione successiva",
            num(worst_angle(v), 1)
        );
    }
    reasons
        .into_iter()
        .next()
        .map_or_else(|| not_fresh().short, |r| r.short)
}

/// Perché "Conferma posizione" è spento; `None` se si può premere. Si preme
/// solo a collegamento vivo, con l'identità della scheda dimostrata (il worker
/// rifiuta la conferma con `BoardUnconfirmed`), con la posa pronta e senza un
/// eco in attesa.
pub fn confirm_block(s: &AccelSnapshot, echoed: bool) -> Option<String> {
    if !s.board.connected {
        return Some("Collegamento perso: nessuna conferma possibile".to_string());
    }
    if !s.board.identity_confirmed {
        return Some(super::conditions::IDENTITY_WAIT.to_string());
    }
    if echoed {
        return Some(
            "Aspetto la prossima richiesta della scheda: è la prova del campione preso".to_string(),
        );
    }
    match &s.accel.verdict {
        None => Some("Nessun verdetto sulla posa".to_string()),
        Some(v) if v.ready => None,
        Some(v) => pose_blockers(v, s.accel.imu_live).into_iter().next(),
    }
}

/// Il supporto del disegno: scatola per i fianchi, muro per il muso, piano per
/// le altre.
fn support(pose: AccelPose) -> Support {
    match pose {
        AccelPose::LeftDown | AccelPose::RightDown => Support::Box,
        AccelPose::NoseDown | AccelPose::NoseUp => Support::Wall,
        AccelPose::Level | AccelPose::Back => Support::Floor,
    }
}

/// La gravità di un'accelerazione misurata (o attesa) in mG, nel riferimento
/// del corpo e in g: l'accelerometro fermo misura l'opposto della gravità.
fn gravity(acc_mg: [f64; 3]) -> [f64; 3] {
    acc_mg.map(|a| -a / 1000.0)
}

/// La stessa, in `f32`, per le frecce del disegno.
fn gravity32(acc_mg: [f64; 3]) -> [f32; 3] {
    gravity(acc_mg).map(|g| g as f32)
}

/// L'orientamento dell'obiettivo della posa.
pub fn target(pose: AccelPose) -> Att {
    let (roll, pitch) = pose.attitude_rad();
    Att::from_roll_pitch(roll, pitch)
}

/// L'orientamento del drone dal vivo dalla gravità misurata dall'IMU 1 (in mG):
/// l'obiettivo composto con la rotazione che porta la gravità misurata su quella
/// attesa (`Att::between`: la più breve fino a 170°, poi verso un asse fisso, con
/// il taglio che lì è inevitabile). Si disegna solo quello che la gravità dice: nessuna rotazione
/// intorno all'asse della gravità, che niente misura. Nella posa esatta coincide
/// con l'obiettivo; inclinato di un angolo, se ne scosta di quell'angolo.
pub fn live_orientation(pose: AccelPose, mean_mg: [f64; 3]) -> Option<Att> {
    let q = Att::between(gravity(mean_mg), gravity(pose.expected_mg()))?;
    Some(target(pose).compose(&q))
}

/// La scena della posa: l'obiettivo, il drone dal vivo dalla media dell'IMU 1,
/// le frecce "gravità attesa", "IMU 1" (piena) e "IMU 2" (tratteggiata) e
/// l'anello di tenuta.
fn scene(t: &Tokens, pose: AccelPose, v: Option<&PoseVerdict>) -> PoseScene {
    let means = v.map_or([None, None], |v| [v.imu[0].mean_mg, v.imu[1].mean_mg]);
    let live = means[0].and_then(|m| live_orientation(pose, m));
    let mut vectors = vec![SceneVector {
        body: gravity32(pose.expected_mg()),
        color: t.tgt,
        dashed: false,
        label: "gravità attesa",
        width: EXPECTED_WIDTH,
    }];
    for (i, mean) in means.iter().enumerate() {
        if let Some(m) = mean {
            vectors.push(SceneVector {
                body: gravity32(*m),
                color: t.tx,
                dashed: i == 1,
                label: IMU_NAMES[i].0,
                width: VECTOR_WIDTH,
            });
        }
    }
    PoseScene {
        target: Some(target(pose)),
        live,
        support: support(pose),
        vectors,
        hold: v.map(|v| HoldRing {
            fraction: v.hold,
            ready: v.ready,
        }),
    }
}

/// L'altezza più piccola e più grande della zona di disegno, e la proporzione
/// quando lo spazio non manca. Senza collegamento il disegno ha solo l'obiettivo,
/// senza etichette: se non c'è posto per almeno `STAGE_MIN_OFFLINE` non si
/// disegna, e istruzione e pulsante restano in vista.
const STAGE_MIN: f32 = 200.0;
const STAGE_MIN_OFFLINE: f32 = 100.0;
const STAGE_MAX: f32 = 400.0;
const STAGE_RATIO: f32 = 0.6;

/// L'altezza della zona di disegno larga `width`: proporzioni fisse fino a 400
/// px, ma non oltre `room` (lo spazio che lascia in vista l'istruzione, la riga
/// di supporto e "Conferma posizione"), e mai sotto `min`.
pub fn stage_height(width: f32, room: f32, min: f32) -> f32 {
    (width * STAGE_RATIO).min(STAGE_MAX).min(room).max(min)
}

/// La zona di disegno su `inset`, alta `height`: la scena della posa o, con
/// `guide`, la posa in 3D al suo posto (la finestra stretta, dove la colonna di
/// supporto sta sotto); mentre la scheda campiona, il testo `SAMPLING` al
/// centro.
pub fn drawing(
    ui: &mut Ui,
    t: &Tokens,
    (pose, v): (AccelPose, Option<&PoseVerdict>),
    guide: Option<&GuideData>,
    sampling: bool,
    height: f32,
) {
    if let (Some(d), false) = (guide, sampling) {
        guide_block(ui, t, d, height);
        return;
    }
    let width = ui.available_width();
    let (rect, _) = ui.allocate_exact_size(vec2(width, height), Sense::hover());
    ui.painter().rect(
        rect,
        CornerRadius::same(6),
        t.inset,
        Stroke::new(1.0, t.line),
        StrokeKind::Inside,
    );
    if sampling {
        let galley = ui.painter().layout(
            SAMPLING.to_string(),
            Face::Semibold.font(16.0),
            t.tx,
            rect.width() - 2.0 * PANEL_PAD,
        );
        let at = rect.center() - galley.size() / 2.0;
        ui.painter().galley(at, galley, t.tx);
        return;
    }
    draw_pose_scene(ui.painter(), rect.shrink(1.0), &scene(t, pose, v), t);
}

/// Spaziatura verticale nel corpo del pannello della posa, e margine sotto.
const PANEL_SPACING: f32 = 8.0;
const PANEL_BOTTOM: f32 = 16.0;
/// Altezza del pulsante principale.
const BUTTON_H: f32 = 32.0;

/// Dove la posa sta nella sessione: la posa, se l'eco è partito e se la scheda
/// campiona (l'ACK dell'eco è arrivato).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PoseStep {
    pub pose: AccelPose,
    pub echoed: bool,
    pub sampling: bool,
    /// La posa in 3D sta nella zona di disegno, al posto della scena (la
    /// finestra stretta).
    pub guide_here: bool,
}

/// Il pannello della posa richiesta: titolo "k · etichetta", disegno,
/// istruzione, riga di supporto, pulsanti e caselle. `fold` è il bordo basso
/// della finestra, nelle coordinate della pagina non scorsa: il disegno si
/// accorcia perché istruzione, riga e pulsante restino in vista.
pub fn pose_panel(
    ui: &mut Ui,
    t: &Tokens,
    s: &AccelSnapshot,
    step: PoseStep,
    fold: f32,
    refusal: Option<&CalError>,
    out: &mut Actions,
) {
    let PoseStep {
        pose,
        echoed,
        sampling,
        guide_here,
    } = step;
    let guide = guide_here.then(|| guide_data(s));
    let k = AccelPose::ALL.iter().position(|p| *p == pose).unwrap_or(0) + 1;
    let title = format!("{k} · {}", pose.label());
    let v = s.accel.verdict.as_ref().filter(|v| v.pose == pose);
    widgets::titled_panel(
        ui,
        t,
        &title,
        "",
        |_| {},
        |ui| {
            widgets::panel_body(ui, PANEL_BOTTOM as i8, |ui| {
                ui.spacing_mut().item_spacing.y = PANEL_SPACING;
                let width = ui.available_width();
                let instruction = RichText::new(pose.instruction())
                    .font(Face::Semibold.font(14.5))
                    .color(t.tx);
                let line = match (echoed, sampling) {
                    (true, true) => SAMPLED.to_string(),
                    (true, false) => ECHOED.to_string(),
                    (false, _) => support_line(v, s.accel.imu_live),
                };
                let line = RichText::new(line).font(Face::Body.font(13.0)).color(t.tx2);
                let measure = |text: &RichText| {
                    eframe::egui::WidgetText::from(text.clone())
                        .into_galley(
                            ui,
                            Some(eframe::egui::TextWrapMode::Wrap),
                            width,
                            eframe::egui::TextStyle::Body,
                        )
                        .size()
                        .y
                };
                // Sotto il disegno: istruzione, riga, 4 px, pulsante, margine.
                let below = measure(&instruction)
                    + measure(&line)
                    + 4.0
                    + BUTTON_H
                    + 3.0 * PANEL_SPACING
                    + PANEL_BOTTOM;
                let room = fold - ui.cursor().top() - below;
                if s.board.connected {
                    drawing(
                        ui,
                        t,
                        (pose, v),
                        guide.as_ref(),
                        sampling,
                        stage_height(width, room, STAGE_MIN),
                    );
                } else if room >= STAGE_MIN_OFFLINE {
                    drawing(
                        ui,
                        t,
                        (pose, v),
                        guide.as_ref(),
                        sampling,
                        stage_height(width, room, STAGE_MIN_OFFLINE),
                    );
                }
                ui.add(Label::new(instruction).wrap());
                ui.add(Label::new(line).wrap());
                ui.add_space(4.0);
                let block = confirm_block(s, echoed);
                if action_button(ui, t, CONFIRM, Some(Icon::Check), true, block.as_deref()) {
                    out.requests
                        .push(CalRequest::Accel(AccelRequest::Confirm(pose)));
                }
                ui.horizontal_wrapped(|ui| {
                    let text = RichText::new(AUTO_CONFIRM)
                        .font(Face::Body.font(13.0))
                        .color(t.tx);
                    if let Some(auto) = checkbox(ui, true, s.accel.auto_confirm, text) {
                        out.requests
                            .push(CalRequest::Accel(AccelRequest::SetAutoConfirm(auto)));
                    }
                    ui.label(
                        RichText::new(format!(
                            "tenuta di {} s, {}",
                            num(Some(HOLD.as_secs_f64()), 1),
                            TagKind::Tolerance.text()
                        ))
                        .font(Face::Body.font(12.0))
                        .color(t.tx2),
                    );
                });
                if pose == AccelPose::Level {
                    ui.horizontal_wrapped(|ui| {
                        let text = RichText::new(LEVEL_CHECKED)
                            .font(Face::Body.font(13.0))
                            .color(t.tx);
                        if let Some(checked) = checkbox(ui, true, s.accel.level_checked, text) {
                            out.requests
                                .push(CalRequest::Accel(AccelRequest::SetLevelChecked(checked)));
                        }
                        procedure_tag(ui, t, TagKind::Operator);
                    });
                }
                if action_button(ui, t, CANCEL, None, false, None) {
                    out.open_cancel = true;
                }
                refusal_line(ui, t, refusal);
            });
        },
    );
}

#[cfg(test)]
pub(super) mod tests {
    use gc_core::calc::pose::{ImuCheck, PoseVerdict};
    use gc_core::calib::accel::AccelPhase;

    use super::*;
    use crate::calib_ui::BoardState;

    /// Il controllo di un'IMU ferma nella posa, a `angle` gradi, ferma da
    /// `still_ms`.
    pub fn check(angle: f64, limit: f64, still_ms: u64) -> ImuCheck {
        ImuCheck {
            mean_mg: Some([0.0, 0.0, -1000.0]),
            angle_deg: Some(angle),
            spread_mg: Some(4.0),
            gyro_rad_s: Some(0.01),
            still_ms,
            gap_ms: Some(40),
            separation_deg: None,
            angle_ok: angle <= limit,
            still_ok: still_ms >= 1300,
            separation_ok: true,
        }
    }

    /// Il verdetto di `pose` con le due IMU uguali.
    pub fn verdict(pose: AccelPose, angle: f64, still_ms: u64) -> PoseVerdict {
        let limit = if pose == AccelPose::Level { 5.0 } else { 15.0 };
        let c = check(angle, limit, still_ms);
        let ready = c.angle_ok && c.still_ok;
        PoseVerdict {
            pose,
            imu: [c.clone(), c],
            disagreement_deg: Some(0.3),
            disagree: false,
            streams_gap_ms: Some(20),
            streams_ok: true,
            level_checked: true,
            hold: if c_ok(angle, limit) {
                (still_ms as f32 / 1300.0).min(1.0)
            } else {
                0.0
            },
            ready,
        }
    }

    fn c_ok(angle: f64, limit: f64) -> bool {
        angle <= limit
    }

    #[test]
    fn status_line_words() {
        assert_eq!(status_line(None), "—");
        let far = verdict(AccelPose::RightDown, 34.0, 0);
        assert_eq!(status_line(Some(&far)), "Ruota ancora di 34°");
        let holding = verdict(AccelPose::RightDown, 3.0, 700);
        assert_eq!(status_line(Some(&holding)), "Tieni fermo · 0,6 s");
        let ready = verdict(AccelPose::RightDown, 2.1, 1400);
        assert!(ready.ready);
        assert!(
            status_line(Some(&ready)).starts_with("Posizione giusta · scarto 2,1°"),
            "{}",
            status_line(Some(&ready))
        );
        // Tenuta finita ma non pronta (la livella): la riga dice il motivo, non
        // "Tieni fermo · 0,0 s".
        let mut level = verdict(AccelPose::Level, 1.0, 1400);
        level.level_checked = false;
        level.ready = false;
        let line = status_line(Some(&level));
        assert!(line.contains("livella"), "{line}");
    }

    #[test]
    fn strip_falls_back_to_text() {
        assert!(strip_fits(1084.0, 170.0));
        assert!(!strip_fits(724.0, 170.0));
    }

    #[test]
    fn tile_states() {
        let view = AccelView {
            phase: AccelPhase::Pose {
                pose: AccelPose::RightDown,
                echoed_at: None,
                sampling: false,
            },
            done: vec![AccelPose::Level, AccelPose::LeftDown],
            ..AccelView::default()
        };
        let states: Vec<TileState> = AccelPose::ALL
            .iter()
            .map(|p| tile_state(*p, &view))
            .collect();
        use TileState::*;
        assert_eq!(states, [Done, Done, Now, Todo, Todo, Todo]);
        // Fuori da una posa richiesta nessuna tessera è "In corso".
        let idle = AccelView::default();
        assert!(AccelPose::ALL.iter().all(|p| tile_state(*p, &idle) == Todo));
    }

    #[test]
    fn every_not_ready_has_a_reason() {
        // Pronta: nessun motivo.
        let ready = verdict(AccelPose::RightDown, 2.0, 1400);
        assert!(pose_blockers(&ready, [true; 2]).is_empty());

        // Angolo fuori: il motivo dice l'angolo, il limite e di chi è la soglia.
        let far = verdict(AccelPose::RightDown, 34.0, 0);
        let why = pose_blockers(&far, [true; 2]);
        assert!(
            why.iter().any(|w| w.contains("34,0°")
                && w.contains("limite 15°")
                && w.contains("tolleranza della procedura")),
            "{why:?}"
        );

        // Ferma da troppo poco, dispersione, giroscopio e buco: ognuno col valore.
        let mut moving = verdict(AccelPose::RightDown, 2.0, 1400);
        moving.imu[1].spread_mg = Some(31.0);
        moving.imu[1].gyro_rad_s = Some(0.14);
        moving.imu[1].gap_ms = Some(620);
        moving.imu[1].still_ok = false;
        moving.ready = false;
        let why = pose_blockers(&moving, [true; 2]).join(" | ");
        for part in ["IMU 2", "31 mG", "8,0 °/s", "5,7 °/s", "620 ms"] {
            assert!(why.contains(part), "{part}: {why}");
        }

        // Una IMU senza dati: una scheda con una sola IMU non è mai pronta, e lo
        // si dice chiaro.
        let mut alone = verdict(AccelPose::RightDown, 2.0, 1400);
        alone.imu[1] = ImuCheck {
            mean_mg: None,
            angle_deg: None,
            spread_mg: None,
            gyro_rad_s: None,
            still_ms: 0,
            gap_ms: None,
            separation_deg: None,
            angle_ok: false,
            still_ok: false,
            separation_ok: true,
        };
        alone.streams_gap_ms = None;
        alone.streams_ok = false;
        alone.ready = false;
        let why = pose_blockers(&alone, [true, false]);
        assert!(
            why[0].contains("IMU 2")
                && why[0].contains("SCALED_IMU2")
                && why[0].contains("tutte e due le IMU")
                && why[0].contains("scelta della procedura")
                && !why[0].contains("non può partire"),
            "{why:?}"
        );

        // Flussi distanti, dati vecchi, separazione e livella.
        let mut apart = verdict(AccelPose::Level, 1.0, 1400);
        apart.streams_gap_ms = Some(640);
        apart.streams_ok = false;
        apart.imu[0].separation_deg = Some(41.5);
        apart.imu[0].separation_ok = false;
        apart.level_checked = false;
        apart.ready = false;
        let why = pose_blockers(&apart, [false, true]).join(" | ");
        for part in ["640 ms", "500 ms", "41,5°", "60°", "livella", "IMU 1"] {
            assert!(why.contains(part), "{part}: {why}");
        }
    }

    fn no_data() -> ImuCheck {
        ImuCheck {
            mean_mg: None,
            angle_deg: None,
            spread_mg: None,
            gyro_rad_s: None,
            still_ms: 0,
            gap_ms: None,
            separation_deg: None,
            angle_ok: false,
            still_ok: false,
            separation_ok: true,
        }
    }

    #[test]
    fn missing_imus_are_named_before_anything_else() {
        // Una IMU senza dati e l'altra in posa: non "ruota ancora".
        let mut one = verdict(AccelPose::RightDown, 1.0, 1400);
        one.imu[1] = no_data();
        one.streams_ok = false;
        one.streams_gap_ms = None;
        one.ready = false;
        assert_eq!(
            status_line(Some(&one)),
            "Nessun dato dall'IMU 2 (SCALED_IMU2)"
        );
        // Tutte e due: una riga sola, senza "non può partire".
        let mut both = one.clone();
        both.imu[0] = no_data();
        assert_eq!(status_line(Some(&both)), BOTH_MISSING);
        let why = pose_blockers(&both, [false, false]);
        assert_eq!(why.len(), 1, "{why:?}");
        assert!(
            why[0].starts_with(BOTH_MISSING) && why[0] != BOTH_MISSING,
            "{why:?}"
        );
    }

    /// L'IMU 1 nella posa `pose` misurando la gravità `measured_g` (in g, nel
    /// corpo), l'IMU 2 uguale: angolo, separazione dalle pose confermate `done`.
    fn at_start(pose: AccelPose, measured_g: [f64; 3], done: &[AccelPose]) -> PoseVerdict {
        let mean = measured_g.map(|g| -g * 1000.0);
        let e = pose.expected_mg();
        let cos = |a: [f64; 3], b: [f64; 3]| {
            let d: f64 = a.iter().zip(b).map(|(x, y)| x * y).sum();
            (d / 1e6).clamp(-1.0, 1.0).acos().to_degrees()
        };
        let angle = cos(mean, e);
        let sep = done
            .iter()
            .map(|p| cos(mean, p.expected_mg()))
            .fold(f64::INFINITY, f64::min);
        let limit = if pose == AccelPose::Level { 5.0 } else { 15.0 };
        let mut v = verdict(pose, angle, 1400);
        for c in &mut v.imu {
            c.mean_mg = Some(mean);
            c.separation_deg = (!done.is_empty()).then_some(sep);
            c.separation_ok = done.is_empty() || sep >= 60.0;
            c.angle_ok = angle <= limit;
        }
        v.ready = v
            .imu
            .iter()
            .all(|c| c.angle_ok && c.still_ok && c.separation_ok);
        v
    }

    /// All'inizio delle pose 2-6 il drone è ancora nella posa appena confermata:
    /// la riga e il pulsante dicono di ruotare, non la separazione.
    #[test]
    fn at_the_start_of_each_pose_the_line_says_to_rotate() {
        let g = |p: AccelPose| p.expected_mg().map(|x| -x / 1000.0);
        for k in 1..AccelPose::ALL.len() {
            let pose = AccelPose::ALL[k];
            let before = AccelPose::ALL[k - 1];
            let v = at_start(pose, g(before), &AccelPose::ALL[..k]);
            let line = status_line(Some(&v));
            assert!(line.starts_with("Ruota ancora di "), "{pose:?}: {line}");
            let why = pose_blockers(&v, [true; 2]);
            assert!(why[0].contains("dalla posa, limite"), "{pose:?}: {why:?}");
            assert!(
                !why.iter().any(|w| w.contains("da una posa già confermata")),
                "{pose:?}: separazione con l'angolo fuori: {why:?}"
            );
            // Nella posa giusta la separazione non manca.
            let ready = at_start(pose, g(pose), &AccelPose::ALL[..k]);
            assert!(ready.ready, "{pose:?}");
        }
    }

    #[test]
    fn rotate_first_then_what_waiting_cannot_fix_then_hold() {
        // Angolo fuori, separazione mancata, livella e ferma da poco: prima l'angolo
        // (la IMU più lontana, la stessa della riga), niente separazione.
        let mut v = verdict(AccelPose::Level, 9.0, 300);
        v.imu[0].separation_deg = Some(40.0);
        v.imu[0].separation_ok = false;
        v.imu[1].angle_deg = Some(12.4);
        v.level_checked = false;
        v.ready = false;
        let why = pose_blockers(&v, [true; 2]);
        assert!(why[0].starts_with("IMU 2: 12,4° dalla posa"), "{why:?}");
        assert_eq!(status_line(Some(&v)), "Ruota ancora di 12°");
        assert!(!why.iter().any(|w| w.contains("da una posa già confermata")));
        // Angolo dentro: la separazione e la livella vengono prima di "ferma da".
        let mut v = verdict(AccelPose::Level, 1.0, 300);
        v.imu[0].separation_deg = Some(40.0);
        v.imu[0].separation_ok = false;
        v.level_checked = false;
        v.ready = false;
        let why = pose_blockers(&v, [true; 2]);
        assert!(why[0].contains("da una posa già confermata"), "{why:?}");
        assert!(why[1].contains("livella"), "{why:?}");
        assert!(why.last().unwrap().contains("ferma da"), "{why:?}");
        assert_eq!(
            status_line(Some(&v)),
            "Troppo vicina a una posa già confermata"
        );
    }

    /// Ogni combinazione di esiti falsi: motivi solo se la posa non è pronta, e un
    /// pezzo con il nome per ogni esito falso.
    #[test]
    fn the_reason_sweep() {
        let names = [
            ("vivo", "negli ultimi 500 ms"),
            ("angolo", "dalla posa, limite"),
            ("ferma", "ferma da 0,7 s su 1,3 s"),
            ("dispersione", "dispersione 30 mG"),
            ("giroscopio", "giroscopio 11,5 °/s"),
            ("buco", "buco di 700 ms"),
            ("separazione", "da una posa già confermata"),
            ("flussi", "distano 600 ms"),
            ("livella", "livella"),
            ("non calcolabile", "non calcolabile"),
        ];
        for mask in 0u32..(1 << names.len()) {
            let on = |k: usize| mask & (1 << k) != 0;
            let mut v = verdict(AccelPose::Level, 1.0, 1400);
            let c = &mut v.imu[0];
            if on(1) {
                c.angle_deg = Some(9.0);
                c.angle_ok = false;
            }
            if on(2) {
                c.still_ms = 700;
            }
            if on(3) {
                c.spread_mg = Some(30.0);
            }
            if on(4) {
                c.gyro_rad_s = Some(0.2);
            }
            if on(5) {
                c.gap_ms = Some(700);
            }
            c.still_ok = !(on(2) || on(3) || on(4) || on(5));
            if on(6) {
                c.separation_deg = Some(40.0);
                c.separation_ok = false;
            }
            let angle_in = !on(1) && !on(9);
            if on(9) {
                c.angle_deg = None;
                c.angle_ok = false;
            }
            if on(7) {
                v.streams_gap_ms = Some(600);
                v.streams_ok = false;
            }
            if on(8) {
                v.level_checked = false;
            }
            let live = [!on(0), true];
            let c = &v.imu[0];
            v.ready = live[0]
                && c.angle_ok
                && c.still_ok
                && c.separation_ok
                && v.streams_ok
                && v.level_checked;
            let why = pose_blockers(&v, live).join(" | ");
            assert_eq!(why.is_empty(), v.ready, "{mask:b}: {why}");
            for (k, (name, part)) in names.iter().enumerate() {
                // L'angolo non calcolabile toglie l'angolo fuori dalla tolleranza; la
                // separazione conta solo con l'angolo dentro il limite.
                if (k == 1 && on(9)) || (k == 6 && !angle_in) {
                    continue;
                }
                if on(k) {
                    assert!(why.contains(part), "{mask:b} {name}: {why}");
                }
            }
            // Prima i dati che il worker sa non buoni, poi l'angolo: mai "Ruota
            // ancora di N°" da dati non freschi o da flussi distaccati.
            let first = pose_blockers(&v, live)
                .into_iter()
                .next()
                .unwrap_or_default();
            let expected_first = [(0, "negli ultimi 500 ms"), (7, "distano 600 ms")]
                .into_iter()
                .chain([(9, "non calcolabile"), (1, "dalla posa, limite")])
                .find(|(k, _)| on(*k));
            if let Some((k, part)) = expected_first {
                assert!(first.contains(part), "{mask:b} primo {k}: {first}");
            }
            if on(0) || on(7) {
                let line = support_line(Some(&v), live);
                assert!(!line.starts_with("Ruota ancora"), "{mask:b}: {line}");
            }
            // Riga e pulsante: lo stesso fatto, mai la stessa frase.
            if !v.ready {
                let line = support_line(Some(&v), live);
                let first = pose_blockers(&v, live).into_iter().next();
                assert_ne!(Some(line.clone()), first, "{mask:b}");
                assert!(!line.is_empty(), "{mask:b}");
            }
        }
    }

    #[test]
    fn the_live_drone_is_the_target_tilted_by_the_measured_angle() {
        for pose in AccelPose::ALL {
            let goal = target(pose);
            // Nella posa esatta coincide con l'obiettivo, in tutte e sei.
            let live = live_orientation(pose, pose.expected_mg()).expect("orientamento");
            assert!(
                goal.angle_to(&live) < 1e-3,
                "{pose:?}: {}",
                goal.angle_to(&live)
            );
            // Inclinata di un angolo, se ne scosta di quell'angolo.
            let e = pose.expected_mg();
            let side = if e[2].abs() > 0.5 {
                [1.0, 0.0, 0.0]
            } else {
                [0.0, 0.0, 1.0]
            };
            for deg in [3.0_f64, 20.0, 34.0] {
                let (s, c) = deg.to_radians().sin_cos();
                let tilted = [0, 1, 2].map(|k| e[k] * c + 1000.0 * side[k] * s);
                let live = live_orientation(pose, tilted).expect("orientamento");
                let got = f64::from(goal.angle_to(&live)).to_degrees();
                assert!((got - deg).abs() < 0.05, "{pose:?} {deg}°: {got}°");
            }
        }
        assert_eq!(live_orientation(AccelPose::Level, [0.0; 3]), None);
    }

    #[test]
    fn the_drawing_shrinks_to_keep_the_button_in_view() {
        assert_eq!(stage_height(636.0, 1000.0, STAGE_MIN), 381.6);
        assert_eq!(stage_height(724.0, 1000.0, STAGE_MIN), STAGE_MAX);
        assert_eq!(stage_height(724.0, 260.0, STAGE_MIN), 260.0);
        assert_eq!(stage_height(724.0, 120.0, STAGE_MIN), STAGE_MIN);
        assert_eq!(stage_height(724.0, 120.0, STAGE_MIN_OFFLINE), 120.0);
    }

    #[test]
    fn the_line_and_the_button_say_one_fact_short_and_in_full() {
        // Dati vecchi e nient'altro: riga breve, pulsante con l'IMU e la soglia.
        let mut v = verdict(AccelPose::LeftDown, 2.0, 1400);
        v.ready = false;
        let live = [false, true];
        let s = AccelSnapshot {
            board: BoardState {
                connected: true,
                identity_confirmed: true,
                ..BoardState::default()
            },
            accel: AccelView {
                verdict: Some(v.clone()),
                imu_live: live,
                ..AccelView::default()
            },
            ..AccelSnapshot::default()
        };
        let line = support_line(Some(&v), live);
        assert_eq!(line, "Dati delle IMU non freschi");
        let button = confirm_block(&s, false).expect("spento");
        assert!(
            button.starts_with("IMU 1:") && button.contains("500 ms"),
            "{button}"
        );
        // Livella: la forma breve sulla riga.
        let mut level = verdict(AccelPose::Level, 1.0, 1400);
        level.level_checked = false;
        level.ready = false;
        assert_eq!(
            status_line(Some(&level)),
            "Controlla il piano con la livella"
        );
        // Dati freschi: la riga di sempre.
        assert_eq!(support_line(Some(&v), [true; 2]), status_line(Some(&v)));
    }
}
