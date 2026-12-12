//! Le telecamere della vista di addestramento: dove sta l'occhio e che cosa
//! guarda, per tre punti di vista. La matrice la fa `gc-app` (con `glam`, che
//! il core non usa): qui escono solo l'occhio, il bersaglio e il campo visivo.
//!
//! Gli assi sono quelli del mondo ([`P3`], NED attorno alla piazzola, metri). Il
//! mondo ha l'alto lungo `-d`: chi costruisce la matrice usa quello come
//! «su». Lo sguardo non è mai parallelo a «su» (mai a meno di
//! [`MIN_LOOK_FROM_VERTICAL_DEG`] dalla verticale: l'occhio dall'alto resta
//! inclinato di [`TOP_DOWN_TILT_DEG`], e con il drone sopra l'occhio il
//! bersaglio si sposta in orizzontale) perché «su» resti definito e il nord
//! stia in alto sullo schermo. Il campo visivo non scende sotto
//! [`VFOV_MIN_DEG`]: da circa 26,7 m dall'occhio del pilota il campo sta già
//! al minimo e il drone è più piccolo di [`TARGET_PX`]; sotto 40 px solo oltre
//! 40 m.
//!
//! Regole comuni: senza una posizione del drone l'occhio resta dov'è (mai un
//! valore inventato); ogni ingresso non finito si tratta come mancante; `dt`
//! non valido non muove niente e un `dt` enorme conta al più [`MAX_DT_S`], così
//! la telecamera non salta mai; `aspect` non valido vale 1. Al cambio di
//! telecamera il chiamante passa `prev = None`: è uno stacco voluto.
//!
//! **Fra i solidi del mondo** ([`eye_in`]): l'inseguimento e l'occhio dall'alto non
//! devono entrare in un tronco, in un palazzo o in un'auto. Se il segmento dal drone
//! all'occhio incontra un solido l'occhio si avvicina al drone lungo la stessa linea
//! (mai sotto [`MIN_STANDOFF_M`]), con una costante di tempo breve in avvicinamento
//! ([`TAU_AVOID_IN_S`]) e più lunga quando si riallontana ([`TAU_AVOID_OUT_S`]): niente
//! scatti, e il campo visivo si allarga in proporzione alla distanza che manca (il drone
//! resta grande quasi come prima, fino a [`VFOV_MAX_DEG`]). Le chiome (trasparenti) e la recinzione (a correnti) non sono muri per
//! l'occhio: si vede attraverso (`Solid::is_see_through`); il drone li urta lo stesso.
//! L'occhio del pilota sta fermo e non si sposta.

use super::collide::hits_any;
use super::world::{World, DRONE_RADIUS_M, P3};

/// Il punto di vista.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CameraKind {
    /// «Dal posto del pilota»: l'occhio sta fermo e ruota per tenere il drone
    /// al centro, stringendo il campo visivo quando il drone si allontana.
    PilotSpot,
    /// «Inseguimento»: dietro il drone, segue la prua.
    Chase,
    /// «Dall'alto»: sopra il drone, il nord in alto sullo schermo.
    TopDown,
}

/// L'occhio: dove sta, che cosa guarda e quanto è largo il campo visivo.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Eye {
    /// Posizione dell'occhio.
    pub pos: P3,
    /// Il punto guardato (non coincide mai con `pos`, e la direzione di
    /// sguardo non è mai a meno di [`MIN_LOOK_FROM_VERTICAL_DEG`] dalla
    /// verticale: «su» = `-d` è sempre definito, `gc-app` non ha bisogno di un
    /// «su» alternativo). Vale per gli occhi prodotti da [`eye`] con un drone
    /// noto e un `dt` valido: un `prev` che `eye` restituisce tale e quale
    /// (drone mancante o `dt` non valido) non viene corretto. Con il drone
    /// esattamente sulla verticale dell'occhio la direzione dello
    /// spostamento si inverte: lo sguardo salta di 4° (da 2° su un lato della
    /// verticale a 2° sull'altro) e l'immagine ruota attorno alla verticale,
    /// come per ogni sguardo a zenit.
    pub target: P3,
    /// Campo visivo verticale, in gradi.
    pub vfov_deg: f32,
}

/// Il campo visivo più stretto, come nel piano. Con un drone di 0,7 m fa 60 px
/// su 400 a 26,7 m, 40 px a 40 m e 27 px a 60 m: fino a circa 26,7 m
/// dall'occhio il campo segue il drone, da lì resta a questo minimo e il
/// drone è più piccolo di [`TARGET_PX`]. Scelta del programma.
pub const VFOV_MIN_DEG: f32 = 10.0;
/// Il campo visivo più largo. Scelta del programma.
pub const VFOV_MAX_DEG: f32 = 60.0;
/// Quanto deve apparire grande il drone nel campo stretto, in px su 400 di
/// altezza (metà altezza 200 px): sotto 40 px il figurino non si legge.
/// Scelta del programma: 60 px, con 40 di margine.
pub const TARGET_PX: f32 = 60.0;
/// L'altezza di riferimento dell'immagine per [`TARGET_PX`], in px.
pub const REF_HEIGHT_PX: f32 = 400.0;
/// L'ingombro del drone che il campo visivo tiene in vista: il diametro
/// d'urto ([`DRONE_RADIUS_M`] × 2), il più largo.
pub const DRONE_SPAN_M: f32 = DRONE_RADIUS_M * 2.0;

/// L'occhio del pilota: 5 m dietro la piazzola (a sud) e a 1,7 m. Scelta del
/// programma.
pub const PILOT_EYE: P3 = P3 {
    n: -5.0,
    e: 0.0,
    d: -1.7,
};

/// Distanza orizzontale dell'inseguimento dietro il drone, in metri. Scelta
/// del programma.
pub const CHASE_BACK_M: f32 = 4.0;
/// Altezza dell'inseguimento sopra il drone, in metri. Scelta del programma.
pub const CHASE_UP_M: f32 = 1.5;
/// Campo visivo dell'inseguimento. Scelta del programma.
pub const CHASE_VFOV_DEG: f32 = 50.0;
/// Altezza della telecamera dall'alto sopra il maggiore fra la terra e il
/// drone: il drone sta sempre 20 m sotto l'occhio. Scelta del programma.
pub const TOP_DOWN_HEIGHT_M: f32 = 20.0;
/// Inclinazione dell'occhio dall'alto rispetto alla verticale, in gradi.
/// Scelta del programma.
pub const TOP_DOWN_TILT_DEG: f32 = 10.0;
/// Quanto lo sguardo può avvicinarsi alla verticale, in gradi: oltre
/// (90° - questo valore) il bersaglio si sposta in orizzontale, così lo
/// sguardo non è mai parallelo a «su» e la matrice resta definita. Scelta del
/// programma.
pub const MIN_LOOK_FROM_VERTICAL_DEG: f32 = 2.0;
/// Campo visivo della telecamera dall'alto. Scelta del programma.
pub const TOP_DOWN_VFOV_DEG: f32 = 40.0;
/// Quota minima dell'occhio sopra la terra, in metri: l'occhio non scende
/// sotto terra. Scelta del programma.
pub const MIN_EYE_ALT_M: f32 = 0.3;

/// Costante di tempo con cui il bersaglio raggiunge il drone, in secondi.
/// Scelta del programma.
pub const TAU_AIM_S: f32 = 0.2;
/// Costante di tempo del campo visivo, in secondi. Scelta del programma.
pub const TAU_ZOOM_S: f32 = 0.4;
/// Costante di tempo con cui l'inseguimento gira dietro la prua, in secondi.
/// Scelta del programma.
pub const TAU_CHASE_S: f32 = 0.5;
/// Il `dt` più lungo che conta, in secondi: un quadro perso o un PC lento
/// non fanno saltare la telecamera. Scelta del programma.
pub const MAX_DT_S: f32 = 0.1;
/// Le coordinate si limitano a ±1 km: oltre, i quadrati dei conti uscirebbero
/// dai numeri. Scelta del programma.
pub const COORD_LIMIT_M: f32 = 1000.0;

/// Quanto l'occhio può avvicinarsi al drone, in metri, per non entrare in un solido: più
/// vicino non si va (il drone riempirebbe l'immagine). Se anche lì c'è un solido l'occhio
/// ci sta lo stesso. Scelta del programma.
pub const MIN_STANDOFF_M: f32 = 1.0;
/// Costante di tempo con cui l'occhio si avvicina al drone quando un solido sta in mezzo,
/// in secondi: breve (l'occhio non resta a lungo dentro il solido) ma non un salto: a
/// 60 quadri al secondo l'occhio si muove di un decimo dello scarto per quadro al più.
/// Scelta del programma.
pub const TAU_AVOID_IN_S: f32 = 0.15;
/// Costante di tempo con cui l'occhio si riallontana, in secondi. Scelta del programma.
pub const TAU_AVOID_OUT_S: f32 = 0.6;

/// Un numero di quadro: la quota dell'interpolazione con costante di tempo
/// `tau`. Senza un occhio da cui partire (`has_prev` falso) si parte già
/// arrivati.
fn blend(dt: f32, tau: f32, has_prev: bool) -> f32 {
    if has_prev {
        1.0 - (-dt.min(MAX_DT_S) / tau).exp()
    } else {
        1.0
    }
}

fn lerp(a: f32, b: f32, k: f32) -> f32 {
    a + (b - a) * k
}

fn lerp_p3(a: P3, b: P3, k: f32) -> P3 {
    P3::new(lerp(a.n, b.n, k), lerp(a.e, b.e, k), lerp(a.d, b.d, k))
}

fn clamp_p3(p: P3) -> P3 {
    P3::new(
        p.n.clamp(-COORD_LIMIT_M, COORD_LIMIT_M),
        p.e.clamp(-COORD_LIMIT_M, COORD_LIMIT_M),
        p.d.clamp(-COORD_LIMIT_M, COORD_LIMIT_M),
    )
}

fn dist(a: P3, b: P3) -> f32 {
    let (n, e, d) = (a.n - b.n, a.e - b.e, a.d - b.d);
    (n * n + e * e + d * d).sqrt()
}

/// Un occhio di partenza usabile: finito e con il campo visivo nei limiti.
fn clean_prev(prev: Option<&Eye>) -> Option<Eye> {
    let e = prev?;
    if !(e.pos.is_finite() && e.target.is_finite() && e.vfov_deg.is_finite()) {
        return None;
    }
    Some(Eye {
        pos: clamp_p3(e.pos),
        target: clamp_p3(e.target),
        vfov_deg: e.vfov_deg.clamp(VFOV_MIN_DEG, VFOV_MAX_DEG),
    })
}

/// Il campo visivo che dà al drone, a distanza `d`, almeno [`TARGET_PX`] px
/// sul lato più corto di un'immagine con proporzioni `aspect` (lato corto
/// [`REF_HEIGHT_PX`]: l'altezza se `aspect` ≥ 1, la larghezza altrimenti), nei limiti del campo visivo. Il conto
/// è quello della proiezione prospettica: un ingombro `s` a distanza `d` dà
/// `s / d × f` px, con `f = (metà lato) / tan(metà campo)`.
fn zoom_vfov(d: f32, aspect: f32) -> f32 {
    let half_short = REF_HEIGHT_PX / 2.0;
    let tan_half_short = DRONE_SPAN_M / d.max(0.5) * half_short / TARGET_PX;
    let tan_half_v = tan_half_short / aspect.min(1.0);
    (2.0 * tan_half_v.atan())
        .to_degrees()
        .clamp(VFOV_MIN_DEG, VFOV_MAX_DEG)
}

/// Tiene lo sguardo lontano dalla verticale: se il bersaglio sta troppo in
/// perpendicolo sopra o sotto l'occhio lo sposta in orizzontale, nel verso in
/// cui già sta (a nord se è proprio sulla verticale). Sposta il bersaglio di
/// pochi decimetri o metri, e solo con il drone quasi sopra l'occhio.
///
/// Con il drone esattamente sulla verticale il verso dello spostamento si
/// inverte (da +u a -u): lo sguardo salta di 4° (da 2° su un lato della
/// verticale a 2° sull'altro) e l'immagine ruota attorno alla verticale. È la
/// singolarità vera dello sguardo a zenit, e capita solo con il drone sul
/// posto del pilota. Il limite dei 2° vale per i bersagli che passano di qui,
/// cioè per gli occhi prodotti da [`eye`] con un drone noto: un `prev`
/// restituito tale e quale non viene corretto.
fn off_vertical(pos: P3, target: P3) -> P3 {
    let min_h = (target.d - pos.d).abs() * MIN_LOOK_FROM_VERTICAL_DEG.to_radians().tan();
    let (n, e) = (target.n - pos.n, target.e - pos.e);
    let h = n.hypot(e);
    if h >= min_h {
        return target;
    }
    let (un, ue) = if h > 1.0e-6 {
        (n / h, e / h)
    } else {
        (1.0, 0.0)
    };
    P3::new(pos.n + un * min_h, pos.e + ue * min_h, target.d)
}

/// Porta a `pos` e `target` distinti: un occhio che guarda sé stesso non ha
/// una direzione. Se il bersaglio passa nell'occhio la direzione non esiste e
/// lo sguardo salta di una quantità qualunque (fino a 180°): una
/// discontinuità inevitabile, che capita solo con il drone dentro l'occhio.
fn distinct(pos: P3, target: P3) -> P3 {
    if dist(pos, target) < 0.05 {
        P3::new(pos.n + 1.0, pos.e, pos.d)
    } else {
        target
    }
}

/// L'occhio per la telecamera `kind`.
///
/// `drone` è la posizione nota del drone (None se manca: l'occhio resta
/// com'è, `prev`, o a riposo sulla piazzola se non c'è nemmeno quello);
/// `yaw_deg` la sua prua (serve all'inseguimento: senza, l'inseguimento tiene
/// il lato in cui sta); `prev` l'occhio del quadro prima (None al primo
/// quadro e al cambio di telecamera: lo stacco voluto); `dt` i secondi dal
/// quadro prima; `aspect` larghezza su altezza dell'immagine.
///
/// L'occhio si smorza: il bersaglio, il campo visivo e il giro
/// dell'inseguimento rincorrono i valori voluti con una costante di tempo
/// ([`TAU_AIM_S`], [`TAU_ZOOM_S`], [`TAU_CHASE_S`]), quindi per quadro la
/// variazione è una frazione dello scarto, mai un salto.
pub fn eye(
    kind: CameraKind,
    drone: Option<P3>,
    yaw_deg: Option<f32>,
    prev: Option<&Eye>,
    dt: f32,
    aspect: f32,
) -> Eye {
    let prev = clean_prev(prev);
    let aspect = if aspect.is_finite() && aspect > 0.0 {
        aspect.clamp(0.1, 10.0)
    } else {
        1.0
    };
    let yaw = yaw_deg.filter(|y| y.is_finite());
    let Some(drone) = drone.filter(P3::is_finite).map(clamp_p3) else {
        return match prev {
            Some(e) => e,
            // a riposo sulla piazzola, sempre lo stesso occhio
            None => follow(kind, P3::default(), None, None, 0.0, 1.0),
        };
    };
    match prev {
        Some(p) if !(dt.is_finite() && dt > 0.0) => p,
        _ => follow(kind, drone, yaw, prev, dt, aspect),
    }
}

/// Il passo vero: `drone` finito, `dt` valido o senza `prev`.
fn follow(
    kind: CameraKind,
    drone: P3,
    yaw: Option<f32>,
    prev: Option<Eye>,
    dt: f32,
    aspect: f32,
) -> Eye {
    let has_prev = prev.is_some();
    let dt = if dt.is_finite() { dt.max(0.0) } else { 0.0 };
    let k_aim = blend(dt, TAU_AIM_S, has_prev);
    let k_zoom = blend(dt, TAU_ZOOM_S, has_prev);
    let vfov_from = |want: f32| match prev {
        Some(e) => lerp(e.vfov_deg, want, k_zoom),
        None => want,
    };
    let (pos, target, vfov_deg) = match kind {
        CameraKind::PilotSpot => {
            let target = match prev {
                Some(e) => lerp_p3(e.target, drone, k_aim),
                None => drone,
            };
            (
                PILOT_EYE,
                target,
                vfov_from(zoom_vfov(dist(PILOT_EYE, drone), aspect)),
            )
        }
        CameraKind::Chase => {
            let target = match prev {
                Some(e) => lerp_p3(e.target, drone, k_aim),
                None => drone,
            };
            let prev_az = prev.and_then(|e| {
                let (n, east) = (e.pos.n - e.target.n, e.pos.e - e.target.e);
                (n.hypot(east) > 1.0e-3).then(|| east.atan2(n))
            });
            let want_az = yaw
                .map(|y| y.to_radians() + std::f32::consts::PI)
                .or(prev_az)
                .unwrap_or(std::f32::consts::PI);
            let az = match prev_az {
                Some(from) => {
                    let tau = std::f32::consts::TAU;
                    let short = (want_az - from + std::f32::consts::PI).rem_euclid(tau)
                        - std::f32::consts::PI;
                    from + short * blend(dt, TAU_CHASE_S, true)
                }
                None => want_az,
            };
            let pos = P3::new(
                target.n + CHASE_BACK_M * az.cos(),
                target.e + CHASE_BACK_M * az.sin(),
                target.d - CHASE_UP_M,
            );
            (pos, target, vfov_from(CHASE_VFOV_DEG))
        }
        CameraKind::TopDown => {
            let target = match prev {
                Some(e) => lerp_p3(e.target, drone, k_aim),
                None => drone,
            };
            // l'occhio sta sopra il maggiore fra la terra e il drone, e
            // l'inclinazione resta quella voluta
            let eye_d = target.d.min(0.0) - TOP_DOWN_HEIGHT_M;
            let tilt = TOP_DOWN_TILT_DEG.to_radians();
            let pos = P3::new(target.n - (target.d - eye_d) * tilt.tan(), target.e, eye_d);
            (pos, target, vfov_from(TOP_DOWN_VFOV_DEG))
        }
    };
    let pos = P3::new(pos.n, pos.e, pos.d.min(-MIN_EYE_ALT_M));
    Eye {
        pos,
        target: distinct(pos, off_vertical(pos, target)),
        vfov_deg: vfov_deg.clamp(VFOV_MIN_DEG, VFOV_MAX_DEG),
    }
}

/// Come [`eye`], ma l'inseguimento e l'occhio dall'alto non entrano nei solidi di `world`
/// (vedi il doc del modulo). Con la strada libera, e per l'occhio del pilota, che sta
/// fermo, il risultato è quello di `eye`. Gli ingressi non validi si trattano come in
/// `eye`: senza un drone noto o con un `dt` non valido niente si sposta.
pub fn eye_in(
    world: &World,
    kind: CameraKind,
    drone: Option<P3>,
    yaw_deg: Option<f32>,
    prev: Option<&Eye>,
    dt: f32,
    aspect: f32,
) -> Eye {
    let raw = eye(kind, drone, yaw_deg, prev, dt, aspect);
    let known = drone.is_some_and(|d| d.is_finite());
    if kind == CameraKind::PilotSpot || !known || !(dt.is_finite() && dt > 0.0) {
        return raw;
    }
    // Per l'occhio non sono muri le chiome (trasparenti) e la recinzione (a correnti): si
    // vede attraverso (`clear_fraction` li salta). Il drone li urta lo stesso: `world` non
    // cambia.
    keep_clear(world, kind, raw, clean_prev(prev), dt)
}

/// Il giro più alto o più basso dello sguardo di chi guarda (vedi [`Look`]), in gradi
/// sopra o sotto l'orizzonte visto dal bersaglio. Scelta del programma.
pub const LOOK_ELEV_MAX_DEG: f32 = 85.0;
/// Lo zoom più largo e quello più stretto della rotella. Scelta del programma.
pub const LOOK_ZOOM_MIN: f32 = 0.5;
/// Vedi [`LOOK_ZOOM_MIN`].
pub const LOOK_ZOOM_MAX: f32 = 6.0;
/// I limiti del campo visivo con lo zoom della rotella: più larghi di quelli delle
/// telecamere, perché lo zoom è una scelta di chi guarda. Scelta del programma.
pub const LOOK_VFOV_MIN_DEG: f32 = 2.0;
/// Vedi [`LOOK_VFOV_MIN_DEG`].
pub const LOOK_VFOV_MAX_DEG: f32 = 90.0;

/// Lo sguardo che chi guarda aggiunge col mouse alla telecamera scelta: un giro attorno
/// al bersaglio (`yaw_deg` attorno alla verticale, `pitch_deg` in su o in giù) e uno zoom
/// (`zoom` > 1 stringe il campo visivo). Quello di fabbrica non cambia niente.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Look {
    /// Il giro attorno alla verticale, in gradi, da 0 a 360.
    pub yaw_deg: f32,
    /// Il giro in su (positivo) o in giù, in gradi, entro ±2 × [`LOOK_ELEV_MAX_DEG`].
    pub pitch_deg: f32,
    /// Il fattore di zoom, da [`LOOK_ZOOM_MIN`] a [`LOOK_ZOOM_MAX`].
    pub zoom: f32,
}

impl Default for Look {
    fn default() -> Look {
        Look {
            yaw_deg: 0.0,
            pitch_deg: 0.0,
            zoom: 1.0,
        }
    }
}

impl Look {
    /// Gira lo sguardo di `yaw_deg` e `pitch_deg`; un ingresso non finito non muove niente.
    pub fn turn(&mut self, yaw_deg: f32, pitch_deg: f32) {
        if yaw_deg.is_finite() {
            self.yaw_deg = (self.yaw_deg + yaw_deg).rem_euclid(360.0);
        }
        if pitch_deg.is_finite() {
            let span = 2.0 * LOOK_ELEV_MAX_DEG;
            self.pitch_deg = (self.pitch_deg + pitch_deg).clamp(-span, span);
        }
    }

    /// Moltiplica lo zoom per `factor` (> 1 avvicina), nei limiti; un fattore non finito
    /// o non positivo non cambia niente.
    pub fn zoom_by(&mut self, factor: f32) {
        if factor.is_finite() && factor > 0.0 {
            self.zoom = (self.zoom * factor).clamp(LOOK_ZOOM_MIN, LOOK_ZOOM_MAX);
        }
    }
}

/// L'occhio `eye` della telecamera con lo sguardo `look` di chi guarda: l'occhio gira
/// attorno al bersaglio alla stessa distanza (l'altezza sopra o sotto l'orizzonte resta
/// entro ±[`LOOK_ELEV_MAX_DEG`]), resta sopra la terra e, se fra bersaglio e occhio c'è un
/// solido, si avvicina al bersaglio lungo la linea (mai sotto [`MIN_STANDOFF_M`]); lo zoom
/// stringe o allarga il campo visivo, entro [`LOOK_VFOV_MIN_DEG`] e
/// [`LOOK_VFOV_MAX_DEG`]. Il giro segue il mouse, quindi qui non si smorza. Con lo sguardo
/// di fabbrica l'occhio resta quello di `eye`, e con il solo zoom la posizione non cambia.
pub fn look_around(world: &World, eye: Eye, look: Look) -> Eye {
    let tan_half = (eye.vfov_deg.to_radians() / 2.0).tan() / look.zoom;
    let vfov_deg = (2.0 * tan_half.atan())
        .to_degrees()
        .clamp(LOOK_VFOV_MIN_DEG, LOOK_VFOV_MAX_DEG);
    let vfov_deg = if look.zoom == 1.0 {
        eye.vfov_deg
    } else {
        vfov_deg
    };
    let (n, e, d) = (
        eye.pos.n - eye.target.n,
        eye.pos.e - eye.target.e,
        eye.pos.d - eye.target.d,
    );
    let r = (n * n + e * e + d * d).sqrt();
    if (look.yaw_deg == 0.0 && look.pitch_deg == 0.0) || r < 1.0e-3 {
        return Eye { vfov_deg, ..eye };
    }
    let az = e.atan2(n) + look.yaw_deg.to_radians();
    let elev = ((-d).atan2(n.hypot(e)) + look.pitch_deg.to_radians()).clamp(
        -LOOK_ELEV_MAX_DEG.to_radians(),
        LOOK_ELEV_MAX_DEG.to_radians(),
    );
    let target = eye.target;
    let orbit = P3::new(
        target.n + r * elev.cos() * az.cos(),
        target.e + r * elev.cos() * az.sin(),
        (target.d - r * elev.sin()).min(-MIN_EYE_ALT_M),
    );
    let length = dist(target, orbit);
    let share = if length < 1.0e-3 {
        1.0
    } else {
        clear_fraction(world, target, orbit).max((MIN_STANDOFF_M / length).min(1.0))
    };
    let pos = clamp_p3(lerp_p3(target, orbit, share));
    let pos = P3::new(pos.n, pos.e, pos.d.min(-MIN_EYE_ALT_M));
    Eye {
        pos,
        target: distinct(pos, off_vertical(pos, target)),
        vfov_deg,
    }
}

/// L'occhio `raw` portato lungo la linea verso il suo bersaglio finché il segmento fra i
/// due non incontra solidi, con la costante di tempo che vale per il verso.
fn keep_clear(world: &World, kind: CameraKind, raw: Eye, prev: Option<Eye>, dt: f32) -> Eye {
    let (from, to) = (raw.target, raw.pos);
    let length = dist(from, to);
    if length < 1.0e-3 {
        return raw;
    }
    let floor = (MIN_STANDOFF_M / length).min(1.0);
    let want = clear_fraction(world, from, to).max(floor);
    let share = match prev {
        Some(p) => {
            // Dove stava l'occhio sulla linea. Quasi tutta (oltre il 98 %) è la linea
            // intera: lo scarto è solo il bersaglio che si è mosso.
            let before = (dist(p.pos, from) / length).clamp(floor, 1.0);
            let before = if before >= 0.98 { 1.0 } else { before };
            let tau = if want < before {
                TAU_AVOID_IN_S
            } else {
                TAU_AVOID_OUT_S
            };
            lerp(before, want, blend(dt, tau, true))
        }
        None => want,
    };
    if share >= 1.0 - 1.0e-4 {
        return raw;
    }
    let pos = lerp_p3(from, to, share);
    let pos = P3::new(pos.n, pos.e, pos.d.min(-MIN_EYE_ALT_M));
    // Più vicino al drone lo stesso campo lo ingrandirebbe (il drone appare grande come
    // `1 / (distanza x tangente della metà del campo)`): il campo si allarga in proporzione
    // alla distanza che manca, perché il drone resti grande come prima, fino a
    // `VFOV_MAX_DEG`. Parte dal campo voluto della telecamera, non da quello dell'occhio di
    // prima (già largo: si allargherebbe a ogni quadro), e segue la distanza, quindi non
    // salta.
    let wanted = match kind {
        CameraKind::TopDown => TOP_DOWN_VFOV_DEG,
        CameraKind::PilotSpot | CameraKind::Chase => CHASE_VFOV_DEG,
    };
    let ratio = (dist(pos, from) / length).clamp(0.05, 1.0);
    let vfov = 2.0 * ((wanted.to_radians() / 2.0).tan() / ratio).atan();
    // Il campo visivo rincorre il valore voluto con la costante di tempo dello zoom: il
    // valore dipende solo dalla distanza (non dal campo di prima), quindi non si compone, e
    // l'inquadratura non salta quando l'occhio si accorcia o si riallontana in fretta.
    let vfov = vfov.to_degrees().clamp(VFOV_MIN_DEG, VFOV_MAX_DEG);
    let vfov_deg = match prev {
        Some(p) => lerp(p.vfov_deg, vfov, blend(dt, TAU_ZOOM_S, true)),
        None => vfov,
    };
    Eye {
        pos,
        vfov_deg,
        ..raw
    }
}

/// La parte della linea da `from` a `to` (da 0 a 1) che si percorre senza toccare un
/// solido: 1 se è libera, 0 se `from` è già dentro uno. Il confine e la terra non
/// contano (l'occhio può stare oltre l'area), né le chiome e la recinzione (si vede
/// attraverso). Non copia i solidi: li filtra mentre li scorre.
fn clear_fraction(world: &World, from: P3, to: P3) -> f32 {
    let blocked = |share: f32| {
        hits_any(
            world.solids.iter().filter(|s| !s.is_see_through()),
            from,
            lerp_p3(from, to, share),
        )
    };
    if !blocked(1.0) {
        return 1.0;
    }
    let (mut free, mut hit) = (0.0_f32, 1.0_f32);
    for _ in 0..14 {
        let mid = (free + hit) / 2.0;
        if blocked(mid) {
            hit = mid;
        } else {
            free = mid;
        }
    }
    free
}

#[cfg(test)]
mod tests {
    use super::super::collide::{contact_timed, Contact};
    use super::*;

    const FRAME: f32 = 1.0 / 60.0;

    fn p(n: f32, e: f32, alt: f32) -> P3 {
        P3::new(n, e, -alt)
    }

    fn sub(a: P3, b: P3) -> (f32, f32, f32) {
        (a.n - b.n, a.e - b.e, a.d - b.d)
    }

    fn len(v: (f32, f32, f32)) -> f32 {
        (v.0 * v.0 + v.1 * v.1 + v.2 * v.2).sqrt()
    }

    fn dist(a: P3, b: P3) -> f32 {
        len(sub(a, b))
    }

    fn angle_deg(a: (f32, f32, f32), b: (f32, f32, f32)) -> f32 {
        let dot = a.0 * b.0 + a.1 * b.1 + a.2 * b.2;
        (dot / (len(a) * len(b)))
            .clamp(-1.0, 1.0)
            .acos()
            .to_degrees()
    }

    fn eye_finite(e: &Eye) -> bool {
        e.pos.is_finite() && e.target.is_finite() && e.vfov_deg.is_finite()
    }

    /// Fa girare `n` quadri con gli stessi ingressi e dà l'ultimo occhio.
    fn settle(kind: CameraKind, drone: P3, yaw: Option<f32>, aspect: f32) -> Eye {
        let mut e = eye(kind, Some(drone), yaw, None, FRAME, aspect);
        for _ in 0..600 {
            e = eye(kind, Some(drone), yaw, Some(&e), FRAME, aspect);
        }
        e
    }

    /// Grandezza in px del drone (ingombro perpendicolare alla vista) in
    /// un'immagine il cui lato corto è di 400 px (l'altezza se `aspect` ≥ 1, la
    /// larghezza altrimenti), con una proiezione prospettica: la stessa del
    /// task 27 rifatta con i numeri.
    fn drone_px(e: &Eye, drone: P3, aspect: f32) -> f32 {
        // il lato corto vale sempre REF_HEIGHT_PX: l'altezza se aspect >= 1,
        // la larghezza (aspect × altezza) se la finestra è stretta
        let tan_half_short = (e.vfov_deg.to_radians() / 2.0).tan() * aspect.min(1.0);
        let f_px = (REF_HEIGHT_PX / 2.0) / tan_half_short;
        DRONE_SPAN_M / dist(e.pos, drone) * f_px
    }

    fn ring(n: usize, f: impl Fn(f32) -> P3) -> Vec<P3> {
        (0..n).map(|i| f(i as f32 / n as f32)).collect()
    }

    #[test]
    fn the_pilot_spot_never_moves_only_turns() {
        let mut e = eye(
            CameraKind::PilotSpot,
            Some(p(0.0, 0.0, 2.0)),
            Some(0.0),
            None,
            FRAME,
            1.6,
        );
        let first_target = e.target;
        let mut moved_target = false;
        for q in ring(400, |t| {
            let a = t * std::f32::consts::TAU;
            p(15.0 * a.cos(), 15.0 * a.sin(), 2.0 + 6.0 * t)
        }) {
            e = eye(
                CameraKind::PilotSpot,
                Some(q),
                Some(33.0),
                Some(&e),
                FRAME,
                1.6,
            );
            assert_eq!(e.pos, PILOT_EYE);
            moved_target |= dist(e.target, first_target) > 1.0;
        }
        assert!(moved_target, "l'occhio deve ruotare verso il drone");
    }

    #[test]
    fn the_zoom_keeps_the_drone_at_least_40_px() {
        for aspect in [0.5_f32, 0.7, 1.0, 1.6, 2.4] {
            // da 2 a 38 m: il campo arriva al minimo di 10° a circa 26,7 m e
            // il drone scende sotto 40 px solo oltre 40 m
            for i in 0..=72 {
                let d = 2.0 + i as f32 * 0.5;
                // il drone a distanza `d` dall'occhio, a 3 m di quota
                let dir_h = (d * d - (3.0 - 1.7_f32).powi(2)).sqrt();
                let drone = p(PILOT_EYE.n + dir_h, 0.0, 3.0);
                let snap = eye(
                    CameraKind::PilotSpot,
                    Some(drone),
                    None,
                    None,
                    FRAME,
                    aspect,
                );
                let settled = settle(CameraKind::PilotSpot, drone, None, aspect);
                for e in [snap, settled] {
                    assert!(
                        (VFOV_MIN_DEG..=VFOV_MAX_DEG).contains(&e.vfov_deg),
                        "vfov {} a {d} m",
                        e.vfov_deg
                    );
                    let px = drone_px(&e, drone, aspect);
                    assert!(px >= 40.0, "a {d} m il drone è {px} px");
                }
            }
        }
    }

    /// L'angolo fra lo sguardo e la direzione occhio→drone, in gradi.
    fn off_axis_deg(e: &Eye, drone: P3) -> f32 {
        angle_deg(sub(e.target, e.pos), sub(drone, e.pos))
    }

    #[test]
    fn the_drone_stays_in_view_at_any_altitude() {
        for kind in [
            CameraKind::PilotSpot,
            CameraKind::Chase,
            CameraKind::TopDown,
        ] {
            let min_dist = match kind {
                CameraKind::PilotSpot => 5.0,
                CameraKind::Chase => 4.0,
                CameraKind::TopDown => 10.0,
            };
            // anche sotto terra (quota negativa) e oltre il limite di 1 km
            for alt in [-30.0_f32, 0.0, 3.0, 19.0, 25.0, 60.0, 200.0, 5000.0] {
                let drone = p(12.0, -7.0, alt);
                // oltre ±1 km le coordinate si limitano ([`COORD_LIMIT_M`]): il
                // drone che l'occhio vede è quello limitato
                let seen = clamp_p3(drone);
                let snap = eye(kind, Some(drone), Some(40.0), None, FRAME, 1.6);
                let settled = settle(kind, drone, Some(40.0), 1.6);
                for e in [snap, settled] {
                    let off = off_axis_deg(&e, seen);
                    assert!(off < e.vfov_deg / 2.0, "{kind:?} a {alt} m: {off} gradi");
                    assert!(dist(e.pos, seen) >= min_dist, "{kind:?} a {alt} m");
                }
            }
            // salita in volo: il drone sta in vista a ogni quadro
            let mut e = eye(kind, Some(p(10.0, 0.0, 1.0)), Some(0.0), None, FRAME, 1.6);
            for i in 0..2400 {
                let drone = p(10.0, 0.0, 1.0 + i as f32 * FRAME * 3.0);
                e = eye(kind, Some(drone), Some(0.0), Some(&e), FRAME, 1.6);
                let off = off_axis_deg(&e, drone);
                assert!(off < e.vfov_deg / 2.0, "{kind:?} quadro {i}: {off} gradi");
            }
        }
    }

    #[test]
    fn the_look_is_never_straight_up_or_down() {
        for kind in [
            CameraKind::PilotSpot,
            CameraKind::Chase,
            CameraKind::TopDown,
        ] {
            // il drone esattamente sopra l'occhio del pilota e vicino, anche
            // sotto terra e oltre il limite di 1 km
            for (n, alt) in [
                (-5.0_f32, 5.0),
                (-5.0, 60.0),
                (-4.99, 30.0),
                (-5.01, 30.0),
                (-5.0, 0.0),
                (-5.0, -30.0),
                (-5.0, 5000.0),
                (-4.99, 5000.0),
            ] {
                for drone in [p(n, 0.0, alt), p(n, 1.0e-6, alt)] {
                    let e = settle(kind, drone, Some(0.0), 1.6);
                    let look = sub(e.target, e.pos);
                    // lo spostamento va nel verso in cui il drone già sta
                    // (l'occhio del pilota è a n = -5: ±1 cm di scarto)
                    let to_drone = sub(drone, e.pos);
                    if to_drone.0.hypot(to_drone.1) > 1.0e-3 {
                        assert!(
                            look.0 * to_drone.0 + look.1 * to_drone.1 > 0.0,
                            "{kind:?} {drone:?}: verso opposto al drone"
                        );
                    }
                    let up =
                        angle_deg(look, (0.0, 0.0, 1.0)).min(angle_deg(look, (0.0, 0.0, -1.0)));
                    assert!(up >= 1.9, "{kind:?} {drone:?}: {up} gradi dalla verticale");
                    assert!(eye_finite(&e));
                }
            }
        }
    }

    #[test]
    fn a_narrow_window_widens_the_view_instead_of_clipping_the_drone() {
        let drone = p(15.0, 0.0, 3.0);
        let wide = settle(CameraKind::PilotSpot, drone, None, 1.6);
        let narrow = settle(CameraKind::PilotSpot, drone, None, 0.5);
        assert!(narrow.vfov_deg > wide.vfov_deg);
    }

    #[test]
    fn chase_follows_the_heading() {
        for yaw in [0.0_f32, 90.0, 180.0, 270.0, -45.0, 725.0] {
            let drone = p(7.0, -3.0, 4.0);
            let e = settle(CameraKind::Chase, drone, Some(yaw), 1.6);
            let h = yaw.to_radians();
            let fwd = (h.cos(), h.sin(), 0.0);
            let back = sub(e.pos, drone);
            let horiz = (back.0, back.1, 0.0);
            assert!(
                (len(horiz) - CHASE_BACK_M).abs() < 0.05,
                "yaw {yaw}: dietro di {}",
                len(horiz)
            );
            assert!(angle_deg(horiz, fwd) > 179.0, "yaw {yaw}: non è dietro");
            assert!(e.pos.d < drone.d, "yaw {yaw}: deve stare sopra il drone");
            let look = sub(e.target, e.pos);
            assert!(
                angle_deg((look.0, look.1, 0.0), fwd) < 1.0,
                "yaw {yaw}: guarda di lato"
            );
            assert!(dist(e.target, drone) < 0.05);
        }
    }

    #[test]
    fn chase_turns_through_the_short_way() {
        let drone = p(0.0, 0.0, 3.0);
        let mut e = settle(CameraKind::Chase, drone, Some(350.0), 1.6);
        let before = e.pos;
        e = eye(
            CameraKind::Chase,
            Some(drone),
            Some(10.0),
            Some(&e),
            FRAME,
            1.6,
        );
        // da 350° a 10° sono 20°, non 340°: il passo resta piccolo
        assert!(dist(e.pos, before) < 0.3, "passo {}", dist(e.pos, before));
    }

    #[test]
    fn top_down_has_north_up() {
        for yaw in [None, Some(0.0_f32), Some(137.0), Some(-90.0)] {
            let drone = p(4.0, -6.0, 3.0);
            let e = settle(CameraKind::TopDown, drone, yaw, 1.6);
            let look = sub(e.target, e.pos);
            assert!(look.0 > 0.0, "lo sguardo deve andare a nord");
            assert!(look.1.abs() < 1e-3, "nessuna deriva a est: {}", look.1);
            assert!(look.2 > 0.0, "lo sguardo deve scendere");
            assert!(e.pos.d < -(TOP_DOWN_HEIGHT_M - 0.1));
            assert!((e.target.n - drone.n).abs() < 0.05 && (e.target.e - drone.e).abs() < 0.05);
            let tilt = angle_deg(look, (0.0, 0.0, 1.0));
            assert!(
                (tilt - TOP_DOWN_TILT_DEG).abs() < 0.5,
                "inclinazione {tilt}"
            );
        }
    }

    #[test]
    fn without_a_position_the_eye_stays_put() {
        for kind in [
            CameraKind::PilotSpot,
            CameraKind::Chase,
            CameraKind::TopDown,
        ] {
            let prev = settle(kind, p(9.0, 4.0, 5.0), Some(70.0), 1.6);
            for yaw in [None, Some(10.0), Some(f32::NAN)] {
                let e = eye(kind, None, yaw, Some(&prev), FRAME, 1.6);
                assert_eq!(e, prev, "{kind:?}");
                // una posizione non finita non è una posizione
                let bad = eye(
                    kind,
                    Some(p(f32::NAN, 0.0, 1.0)),
                    yaw,
                    Some(&prev),
                    FRAME,
                    1.6,
                );
                assert_eq!(bad, prev, "{kind:?}");
            }
            // senza prev e senza posizione: un occhio fermo sulla piazzola, sempre lo stesso
            let a = eye(kind, None, Some(30.0), None, FRAME, 1.6);
            let b = eye(kind, None, None, None, 5.0, 0.7);
            assert!(eye_finite(&a));
            assert_eq!(a, b, "{kind:?}");
            assert!(dist(a.pos, a.target) > 0.5);
        }
    }

    #[test]
    fn without_a_heading_the_chase_keeps_its_side() {
        let drone = p(2.0, 2.0, 3.0);
        let prev = settle(CameraKind::Chase, drone, Some(120.0), 1.6);
        let mut e = prev;
        for _ in 0..300 {
            e = eye(CameraKind::Chase, Some(drone), None, Some(&e), FRAME, 1.6);
        }
        assert!(dist(e.pos, prev.pos) < 0.05);
    }

    #[test]
    fn the_camera_never_jumps() {
        for kind in [
            CameraKind::PilotSpot,
            CameraKind::Chase,
            CameraKind::TopDown,
        ] {
            let mut e = eye(kind, Some(p(10.0, 0.0, 2.0)), Some(0.0), None, FRAME, 1.6);
            // il drone gira su un cerchio di 15 m a 8 m/s con la prua che gira
            for i in 0..1200 {
                let t = i as f32 * FRAME;
                let a = t * 8.0 / 15.0;
                let drone = p(15.0 * a.cos(), 15.0 * a.sin(), 2.0 + (t * 0.7).sin());
                // la prua riportata in (-180, 180]: il giro per ±180° sta nella prova
                let heading = (a.to_degrees() + 90.0 + 180.0).rem_euclid(360.0) - 180.0;
                let next = eye(kind, Some(drone), Some(heading), Some(&e), FRAME, 1.6);
                let look = |x: &Eye| sub(x.target, x.pos);
                assert!(
                    angle_deg(look(&e), look(&next)) < 3.0,
                    "{kind:?} quadro {i}"
                );
                assert!(dist(e.pos, next.pos) < 0.5, "{kind:?} quadro {i}");
                assert!(
                    (e.vfov_deg - next.vfov_deg).abs() < 1.0,
                    "{kind:?} quadro {i}"
                );
                e = next;
            }
        }
    }

    #[test]
    fn a_teleporting_drone_or_a_huge_dt_moves_the_eye_only_a_little() {
        for kind in [
            CameraKind::PilotSpot,
            CameraKind::Chase,
            CameraKind::TopDown,
        ] {
            let start = p(0.0, 0.0, 2.0);
            let far = p(30.0, 30.0, 2.0);
            let e = settle(kind, start, Some(0.0), 1.6);
            let gap = dist(start, far);
            let one = eye(kind, Some(far), Some(0.0), Some(&e), FRAME, 1.6);
            assert!(dist(e.target, one.target) < 0.1 * gap, "{kind:?}");
            for dt in [10.0_f32, 1.0e9, f32::INFINITY] {
                let big = eye(kind, Some(far), Some(0.0), Some(&e), dt, 1.6);
                assert!(dist(e.target, big.target) < 0.45 * gap, "{kind:?} dt {dt}");
                // e anche lo sguardo e il campo visivo restano limitati
                let look = |x: &Eye| sub(x.target, x.pos);
                assert!(
                    angle_deg(look(&e), look(&big)) < 45.0,
                    "{kind:?} dt {dt}: sguardo"
                );
                assert!(
                    (e.vfov_deg - big.vfov_deg).abs() < 0.5 * (VFOV_MAX_DEG - VFOV_MIN_DEG),
                    "{kind:?} dt {dt}: campo"
                );
            }
        }
    }

    #[test]
    fn an_invalid_dt_with_a_previous_eye_changes_nothing() {
        for kind in [
            CameraKind::PilotSpot,
            CameraKind::Chase,
            CameraKind::TopDown,
        ] {
            let prev = settle(kind, p(3.0, 3.0, 2.0), Some(0.0), 1.6);
            for dt in [0.0_f32, -1.0, f32::NAN, f32::NEG_INFINITY] {
                let e = eye(
                    kind,
                    Some(p(20.0, 0.0, 9.0)),
                    Some(90.0),
                    Some(&prev),
                    dt,
                    1.6,
                );
                assert_eq!(e, prev, "{kind:?} dt {dt}");
            }
        }
    }

    #[test]
    fn junk_inputs_never_give_nan_or_a_degenerate_eye() {
        let junk = [
            0.0,
            -0.0,
            -1.0,
            1.0e-30,
            1.0e30,
            -1.0e30,
            f32::NAN,
            f32::INFINITY,
            f32::NEG_INFINITY,
            f32::MAX,
        ];
        let sane = Eye {
            pos: p(1.0, 2.0, 3.0),
            target: p(0.0, 0.0, 0.0),
            vfov_deg: 30.0,
        };
        let bad_prev = Eye {
            pos: P3::new(f32::NAN, 0.0, 0.0),
            target: P3::new(0.0, f32::INFINITY, 0.0),
            vfov_deg: f32::NAN,
        };
        for kind in [
            CameraKind::PilotSpot,
            CameraKind::Chase,
            CameraKind::TopDown,
        ] {
            for &x in &junk {
                for prev in [None, Some(&sane), Some(&bad_prev)] {
                    for (drone, yaw, dt, aspect) in [
                        (Some(P3::new(x, 1.0, -2.0)), Some(10.0), FRAME, 1.6),
                        (Some(P3::new(5.0, x, x)), Some(x), FRAME, 1.6),
                        (Some(p(5.0, 5.0, 2.0)), Some(x), FRAME, 1.6),
                        (Some(p(5.0, 5.0, 2.0)), Some(10.0), x, 1.6),
                        (Some(p(5.0, 5.0, 2.0)), Some(10.0), FRAME, x),
                        (Some(PILOT_EYE), Some(10.0), FRAME, 1.6),
                        (Some(P3::new(0.0, 0.0, 0.0)), None, x, x),
                    ] {
                        let e = eye(kind, drone, yaw, prev, dt, aspect);
                        assert!(eye_finite(&e), "{kind:?} {x}: {e:?}");
                        assert!(
                            (VFOV_MIN_DEG..=VFOV_MAX_DEG).contains(&e.vfov_deg),
                            "{kind:?} {x}: vfov {}",
                            e.vfov_deg
                        );
                        assert!(dist(e.pos, e.target) > 0.01, "{kind:?} {x}: {e:?}");
                        assert!(e.pos.d <= -MIN_EYE_ALT_M + 1e-3, "{kind:?} {x}: {e:?}");
                    }
                }
            }
        }
    }

    use super::super::world::{Material, Shape, Solid};

    /// Un mondo con un palo alto 6 m e spesso 0,3 m di raggio in (`n`, `e`).
    fn pole_world(n: f32, e: f32) -> World {
        World {
            solids: vec![Solid::Pole {
                at: P3::new(n, e, 0.0),
                radius: 0.3,
                height: 6.0,
            }],
            bound_half: 0.0,
        }
    }

    /// Un palazzo di 30 m a sud, con la faccia a nord a n = -26.
    fn tall_building() -> World {
        World {
            solids: vec![Solid::Prop {
                shape: Shape::Block {
                    at: P3::new(-30.0, 0.0, 0.0),
                    yaw: 0.0,
                    half: [4.0, 20.0],
                    height: 30.0,
                },
                material: Material::Brick,
            }],
            bound_half: 0.0,
        }
    }

    fn clear_world() -> World {
        World {
            solids: Vec::new(),
            bound_half: 0.0,
        }
    }

    /// Il segmento dal bersaglio all'occhio non incontra solidi.
    fn sees(world: &World, e: &Eye) -> bool {
        !matches!(
            contact_timed(world, e.target, e.pos, 1.0),
            Contact::Solid(_)
        )
    }

    #[test]
    fn in_a_clear_world_the_eye_is_the_plain_eye() {
        let world = pole_world(40.0, 40.0);
        for kind in [
            CameraKind::PilotSpot,
            CameraKind::Chase,
            CameraKind::TopDown,
        ] {
            let (mut a, mut b) = (None, None);
            for k in 0..200 {
                let drone = p(1.0 + 0.05 * k as f32, 0.5, 2.0);
                let plain = eye(kind, Some(drone), Some(20.0), a.as_ref(), FRAME, 1.5);
                let in_world = eye_in(
                    &world,
                    kind,
                    Some(drone),
                    Some(20.0),
                    b.as_ref(),
                    FRAME,
                    1.5,
                );
                assert_eq!(plain, in_world, "{kind:?} quadro {k}");
                a = Some(plain);
                b = Some(in_world);
            }
        }
    }

    /// Mette l'occhio a regime con il drone fermo.
    fn settle_in(world: &World, kind: CameraKind, drone: P3, yaw: f32) -> Eye {
        let mut e = eye_in(world, kind, Some(drone), Some(yaw), None, FRAME, 1.5);
        for _ in 0..600 {
            e = eye_in(world, kind, Some(drone), Some(yaw), Some(&e), FRAME, 1.5);
        }
        e
    }

    /// Un drone fermo (dopo un riposo, le levette al centro) non muove nessuna telecamera: dopo
    /// l'assestamento l'occhio, il bersaglio e il campo restano dove sono, per ogni tipo.
    #[test]
    fn a_still_drone_never_moves_any_camera() {
        for kind in [CameraKind::Chase, CameraKind::PilotSpot] {
            let drone = P3::new(3.0, -2.0, -1.5);
            let settled = settle(kind, drone, Some(212.0), 1.6);
            let mut e = settled;
            for _ in 0..3600 {
                e = eye(kind, Some(drone), Some(212.0), Some(&e), FRAME, 1.6);
            }
            assert!(
                dist(e.pos, settled.pos) < 1e-3,
                "{kind:?}: l'occhio si muove"
            );
            assert!(
                dist(e.target, settled.target) < 1e-3,
                "{kind:?}: il bersaglio"
            );
            assert!(
                (e.vfov_deg - settled.vfov_deg).abs() < 1e-3,
                "{kind:?}: il campo"
            );
        }
    }

    #[test]
    fn the_chase_eye_comes_closer_when_a_pole_is_behind_the_drone() {
        // Il drone guarda a nord: l'inseguimento sta 4 m a sud. Un palo a 3 m a sud.
        let world = pole_world(-3.0, 0.0);
        let drone = p(0.0, 0.0, 2.0);
        let free = settle(CameraKind::Chase, drone, Some(0.0), 1.5);
        assert!(!sees(&world, &free), "senza evitare, l'occhio sta nel palo");
        let near = settle_in(&world, CameraKind::Chase, drone, 0.0);
        assert!(sees(&world, &near), "{near:?}");
        // Più vicino del palo: in orizzontale 3 m meno 0,3 di palo e 0,35 di margine,
        // cioè 2,35 m su 4, e in distanza 2,51 m su 4,27 (l'occhio sta anche 1,5 m su).
        let d = dist(near.pos, drone);
        assert!((MIN_STANDOFF_M..2.6).contains(&d), "{d}");
        assert!(eye_finite(&near));
        // Con il palo vicinissimo l'occhio sta al minimo.
        let tight = settle_in(&pole_world(-1.2, 0.0), CameraKind::Chase, drone, 0.0);
        assert!((dist(tight.pos, drone) - MIN_STANDOFF_M).abs() < 0.05);
        // Tolto il palo l'occhio torna dov'era (senza scatti, ma a regime uguale).
        let mut back = near;
        for _ in 0..900 {
            back = eye_in(
                &clear_world(),
                CameraKind::Chase,
                Some(drone),
                Some(0.0),
                Some(&back),
                FRAME,
                1.5,
            );
        }
        assert!(dist(back.pos, free.pos) < 0.05, "{back:?} {free:?}");
    }

    #[test]
    fn the_top_down_eye_stays_out_of_a_tall_building() {
        // Un palazzo a sud di 30 m di altezza, con la faccia a nord a n = -26: l'occhio
        // dall'alto sta 3,5 m a sud del drone, dentro il palazzo.
        let building = tall_building();
        let drone = p(-24.0, 0.0, 2.0);
        let plain = settle(CameraKind::TopDown, drone, None, 1.5);
        assert!(!sees(&building, &plain));
        let near = settle_in(&building, CameraKind::TopDown, drone, 0.0);
        assert!(sees(&building, &near), "{near:?}");
        assert!(dist(near.pos, drone) >= MIN_STANDOFF_M - 0.01);
        assert!(near.pos.d <= -MIN_EYE_ALT_M);
    }

    #[test]
    fn passing_a_pole_moves_the_eye_continuously() {
        // Il drone passa a lato di un palo a 3 m/s: la linea dell'inseguimento attraversa
        // il palo per un tratto. Lo spostamento dell'occhio a ogni quadro resta piccolo
        // (senza il palo è il passo del drone, 5 cm) e non si vede nessun salto.
        let world = pole_world(-2.0, 0.0);
        let mut e = None;
        let mut last: Option<Eye> = None;
        let mut worst = 0.0_f32;
        let mut shortest = f32::MAX;
        for k in 0..600 {
            let drone = p(0.0, -5.0 + 0.05 * k as f32, 2.0);
            let now = eye_in(
                &world,
                CameraKind::Chase,
                Some(drone),
                Some(0.0),
                e.as_ref(),
                FRAME,
                1.5,
            );
            if let Some(l) = last {
                worst = worst.max(dist(now.pos, l.pos));
            }
            shortest = shortest.min(dist(now.pos, drone));
            assert!(eye_finite(&now));
            last = Some(now);
            e = Some(now);
        }
        assert!(worst < 0.4, "salto di {worst} m in un quadro");
        assert!(shortest < 3.5, "l'occhio si è avvicinato ({shortest})");
    }

    #[test]
    fn bad_inputs_move_nothing_and_never_panic() {
        let world = pole_world(-3.0, 0.0);
        let good = eye_in(
            &world,
            CameraKind::Chase,
            Some(p(0.0, 0.0, 2.0)),
            Some(0.0),
            None,
            FRAME,
            1.5,
        );
        for (drone, dt) in [
            (None, FRAME),
            (Some(P3::new(f32::NAN, 0.0, 0.0)), FRAME),
            (Some(p(0.0, 0.0, 2.0)), f32::NAN),
            (Some(p(0.0, 0.0, 2.0)), 0.0),
        ] {
            let e = eye_in(
                &world,
                CameraKind::Chase,
                drone,
                Some(0.0),
                Some(&good),
                dt,
                1.5,
            );
            assert_eq!(e, good, "{drone:?} {dt}");
        }
        // Senza occhio di partenza e senza drone: a riposo sulla piazzola, finito.
        let rest = eye_in(
            &world,
            CameraKind::TopDown,
            None,
            None,
            None,
            FRAME,
            f32::NAN,
        );
        assert!(eye_finite(&rest));
    }

    /// L'inquadratura segue la distanza: l'occhio accorciato ha il campo visivo più largo
    /// (fino al massimo) e il drone non appare più grande di una volta e mezza di prima;
    /// senza il campo allargato sarebbe quasi il doppio.
    #[test]
    fn a_shortened_eye_keeps_the_apparent_size_of_the_drone() {
        let drone = p(0.0, 0.0, 2.0);
        let free = settle(CameraKind::Chase, drone, Some(0.0), 1.5);
        let near = settle_in(&pole_world(-3.0, 0.0), CameraKind::Chase, drone, 0.0);
        assert!(dist(near.pos, drone) < 0.7 * dist(free.pos, drone));
        assert!(near.vfov_deg > free.vfov_deg && near.vfov_deg <= VFOV_MAX_DEG);
        let (a, b) = (drone_px(&free, drone, 1.5), drone_px(&near, drone, 1.5));
        assert!(b > a && b < 1.5 * a, "{a} px contro {b} px");
        let unwidened = Eye {
            vfov_deg: free.vfov_deg,
            ..near
        };
        assert!(drone_px(&unwidened, drone, 1.5) > 1.6 * a);
        // Senza accorciare il campo visivo è quello di sempre.
        let clear = settle_in(&clear_world(), CameraKind::Chase, drone, 0.0);
        assert_eq!(clear.vfov_deg, free.vfov_deg);
    }

    /// Quanto entra nel solido l'occhio dall'alto con il drone che va a 5 m/s verso la
    /// faccia di un palazzo alto 30 m (la faccia a n = -26, ingrossata del margine 0,35 m
    /// a n = -25,65): l'occhio sta 3,5 m più a sud del drone. Misurato: 0,62 m al massimo; il
    /// tetto dichiarato è 1 m (la velocità per `TAU_AVOID_IN_S` è 0,75 m); a regime, col
    /// drone fermo, l'occhio è fuori.
    #[test]
    fn at_5_m_s_toward_a_building_the_eye_goes_in_by_less_than_one_meter() {
        const LIMIT_M: f32 = 1.0;
        const FACE_N: f32 = -26.0 + DRONE_RADIUS_M;
        let building = tall_building();
        let mut e: Option<Eye> = None;
        let mut deepest = 0.0_f32;
        // Da n = -8 a n = -24 (il drone resta fuori dal margine) a 5 m/s, poi fermo.
        for k in 0..(60 * 8) {
            let n = (-8.0 - 5.0 * k as f32 * FRAME).max(-24.0);
            let now = eye_in(
                &building,
                CameraKind::TopDown,
                Some(p(n, 0.0, 2.0)),
                None,
                e.as_ref(),
                FRAME,
                1.5,
            );
            deepest = deepest.max(FACE_N - now.pos.n);
            e = Some(now);
        }
        assert!(deepest > 0.1, "la prova non misura niente: {deepest} m");
        assert!(deepest < LIMIT_M, "l'occhio è entrato di {deepest} m");
        let last = e.unwrap_or_else(|| panic!("nessun occhio"));
        assert!(last.pos.n >= FACE_N - 0.01, "a regime è dentro: {last:?}");
    }

    /// Le chiome (trasparenti) e la recinzione (a correnti) non sono muri per l'occhio,
    /// ma il drone le urta lo stesso; un blocco di mattoni nello stesso posto sì.
    #[test]
    fn the_eye_sees_through_crowns_and_fences_but_the_drone_still_hits_them() {
        let drone = p(0.0, 0.0, 2.0);
        let crown = |material, at_alt: f32| World {
            solids: vec![Solid::Prop {
                shape: Shape::Ellipsoid {
                    at: P3::new(-1.7, 0.0, -at_alt),
                    radii: [3.0, 3.0, 2.5],
                },
                material,
            }],
            bound_half: 0.0,
        };
        // L'occhio dall'alto (a 20 m sopra, 3,5 m a sud) guarda attraverso una chioma a 12 m.
        let plain = settle(CameraKind::TopDown, drone, None, 1.5);
        let leaf = crown(Material::Leaf, 12.0);
        assert!(leaf.solids[0].is_crown() && leaf.solids[0].is_see_through());
        // Anche le chiome spoglie, gialle e rosse.
        for m in [Material::Bare, Material::Gold, Material::Purple] {
            assert!(crown(m, 12.0).solids[0].is_crown(), "{m:?}");
        }
        assert!(
            matches!(
                contact_timed(&leaf, drone, plain.pos, 1.0),
                Contact::Solid(_)
            ),
            "il drone la urta"
        );
        assert_eq!(settle_in(&leaf, CameraKind::TopDown, drone, 0.0), plain);
        // Un cespuglio (il centro a terra) e un ellissoide di altro materiale sì.
        assert!(!crown(Material::Leaf, 1.0).solids[0].is_crown());
        let wood = crown(Material::Wood, 12.0);
        assert!(!wood.solids[0].is_see_through());
        let seen = settle_in(&wood, CameraKind::TopDown, drone, 0.0);
        assert!(dist(seen.pos, drone) < dist(plain.pos, drone) - 1.0);
        // La recinzione fra l'inseguimento (4 m a sud) e il drone.
        let wall = |material| World {
            solids: vec![Solid::Prop {
                shape: Shape::Block {
                    at: P3::new(-2.5, 0.0, 0.0),
                    yaw: 0.0,
                    half: [0.05, 5.0],
                    height: 3.0,
                },
                material,
            }],
            bound_half: 0.0,
        };
        let chase = settle(CameraKind::Chase, drone, Some(0.0), 1.5);
        let fence = wall(Material::Fence);
        assert!(fence.solids[0].is_see_through() && !fence.solids[0].is_crown());
        let rail = wall(Material::Rail);
        assert!(rail.solids[0].is_see_through() && !rail.solids[0].is_crown());
        assert!(
            matches!(
                contact_timed(&fence, drone, chase.pos, 1.0),
                Contact::Solid(_)
            ),
            "il drone la urta"
        );
        assert_eq!(settle_in(&fence, CameraKind::Chase, drone, 0.0), chase);
        let brick = settle_in(&wall(Material::Brick), CameraKind::Chase, drone, 0.0);
        assert!(dist(brick.pos, drone) < dist(chase.pos, drone) - 1.0);
    }

    /// Passando vicino a un palazzo (l'occhio dall'alto si accorcia e poi torna libero) il
    /// campo visivo non salta: a 60 quadri al secondo cambia al più di 1,5° fra un quadro
    /// e il successivo, si allarga davvero mentre l'occhio è accorciato e a regime torna
    /// quello voluto.
    #[test]
    fn the_field_of_view_never_jumps_passing_a_building() {
        const LIMIT_DEG: f32 = 1.5;
        let building = tall_building();
        let mut e: Option<Eye> = None;
        let (mut worst, mut widest) = (0.0_f32, 0.0_f32);
        // Si avvicina a 5 m/s alla faccia (da n = -8 a -24), poi si allontana.
        for k in 0..(60 * 10) {
            let t = k as f32 * FRAME;
            let n = if t < 4.0 {
                (-8.0 - 5.0 * t).max(-24.0)
            } else {
                (-24.0 + 5.0 * (t - 4.0)).min(-8.0)
            };
            let now = eye_in(
                &building,
                CameraKind::TopDown,
                Some(p(n, 0.0, 2.0)),
                None,
                e.as_ref(),
                FRAME,
                1.5,
            );
            if let Some(before) = e {
                worst = worst.max((now.vfov_deg - before.vfov_deg).abs());
            }
            widest = widest.max(now.vfov_deg);
            e = Some(now);
        }
        assert!(
            worst <= LIMIT_DEG,
            "il campo è saltato di {worst}° in un quadro"
        );
        assert!(
            widest > TOP_DOWN_VFOV_DEG + 5.0,
            "non si è allargato: {widest}°"
        );
        let last = e.unwrap_or_else(|| panic!("nessun occhio"));
        assert!(
            (last.vfov_deg - TOP_DOWN_VFOV_DEG).abs() < 1.0,
            "a regime: {}°",
            last.vfov_deg
        );
    }

    /// Lo sguardo di fabbrica lascia l'occhio com'è; il solo zoom non sposta l'occhio e
    /// stringe o allarga il campo visivo nei limiti.
    #[test]
    fn the_plain_look_changes_nothing_and_the_zoom_only_the_field() {
        let world = clear_world();
        let drone = p(5.0, 2.0, 3.0);
        for kind in [
            CameraKind::PilotSpot,
            CameraKind::Chase,
            CameraKind::TopDown,
        ] {
            let e = settle_in(&world, kind, drone, 30.0);
            assert_eq!(look_around(&world, e, Look::default()), e, "{kind:?}");
            let mut near = Look::default();
            near.zoom_by(2.0);
            let z = look_around(&world, e, near);
            assert_eq!((z.pos, z.target), (e.pos, e.target), "{kind:?}");
            assert!(z.vfov_deg < e.vfov_deg, "{kind:?}: {z:?}");
            let mut far = Look::default();
            far.zoom_by(0.1);
            assert!((far.zoom - LOOK_ZOOM_MIN).abs() < 1.0e-6);
            assert!(
                look_around(&world, e, far).vfov_deg > e.vfov_deg,
                "{kind:?}"
            );
            let mut max = Look::default();
            max.zoom_by(1.0e6);
            assert!((max.zoom - LOOK_ZOOM_MAX).abs() < 1.0e-6);
            let v = look_around(&world, e, max).vfov_deg;
            assert!(
                (LOOK_VFOV_MIN_DEG..=LOOK_VFOV_MAX_DEG).contains(&v),
                "{kind:?}: {v}"
            );
        }
    }

    /// Il giro tiene la distanza dal bersaglio e il bersaglio; mezzo giro porta l'occhio
    /// dall'altra parte; in su e in giù l'occhio resta sopra la terra e lo sguardo lontano
    /// dalla verticale.
    #[test]
    fn the_look_turns_around_the_target_and_stays_above_the_ground() {
        let world = clear_world();
        let drone = p(0.0, 0.0, 2.0);
        let e = settle_in(&world, CameraKind::Chase, drone, 0.0);
        let mut half = Look::default();
        half.turn(180.0, 0.0);
        let h = look_around(&world, e, half);
        assert!((dist(h.pos, e.target) - dist(e.pos, e.target)).abs() < 1.0e-3);
        assert_eq!(h.target, e.target);
        assert!(
            (h.pos.n - e.target.n + (e.pos.n - e.target.n)).abs() < 1.0e-3,
            "{h:?}"
        );
        for pitch in [-400.0, -60.0, 60.0, 400.0] {
            let mut look = Look::default();
            look.turn(37.0, pitch);
            let l = look_around(&world, e, look);
            assert!(eye_finite(&l), "{pitch}: {l:?}");
            assert!(l.pos.d <= -MIN_EYE_ALT_M + 1.0e-4, "{pitch}: {l:?}");
            let up = angle_deg(sub(l.target, l.pos), (0.0, 0.0, -1.0));
            let down = angle_deg(sub(l.target, l.pos), (0.0, 0.0, 1.0));
            assert!(
                up.min(down) >= MIN_LOOK_FROM_VERTICAL_DEG - 0.01,
                "{pitch}: {l:?}"
            );
        }
        let mut junk = Look::default();
        junk.turn(f32::NAN, f32::INFINITY);
        junk.zoom_by(f32::NAN);
        junk.zoom_by(-2.0);
        assert_eq!(junk, Look::default());
    }

    /// Girando verso un palazzo l'occhio non ci entra: si avvicina al drone.
    #[test]
    fn the_look_never_goes_into_a_building() {
        let world = tall_building();
        for yaw in (0..36).map(|i| i as f32 * 10.0) {
            let e = settle_in(&world, CameraKind::Chase, p(-24.0, 0.0, 3.0), 0.0);
            let mut look = Look::default();
            look.turn(yaw, 0.0);
            let l = look_around(&world, e, look);
            assert!(sees(&world, &l), "{yaw}: {l:?}");
            assert!(
                dist(l.pos, l.target) >= MIN_STANDOFF_M - 1.0e-3,
                "{yaw}: {l:?}"
            );
        }
    }
}
