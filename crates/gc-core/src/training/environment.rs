//! Gli ambienti di addestramento: dove il drone finto vola. Il «Campo» è l'area
//! artificiale di sempre (la piazzola e i solidi dell'esercizio, 40 × 40 m); il
//! «Giardino» è il cortile condominiale vero fotografato dal proprietario (una foto
//! dall'alto e le foto da terra), con il cedro, la magnolia, gli alberi, i cespugli, le
//! panchine, i lampioni, l'area giochi, il campo da tennis, la recinzione, la
//! ringhiera, una strada con le auto e i palazzi attorno: tutto con gli urti (solo i
//! vialetti, le foglie secche, la strada e il campo sono terra, solo disegno).
//!
//! **Le misure del Giardino sono una stima dalla foto, non misurate.** La foto è
//! scattata dall'alto, da un balcone a sud del cortile, e non porta nessuna misura:
//! la scala viene dalle cose di misura nota (la panchina, le auto, il vialetto),
//! forme e posizioni sono semplici (cilindri, coni, ellissoidi e blocchi: [`Shape`]),
//! non un rilievo. Ogni costante qui sotto è una «stima dalla foto» o una «scelta del
//! programma» e si cambia senza toccare il resto. Niente di questo è un dato di un
//! collegamento vero.
//!
//! Gli assi sono quelli del mondo (NED attorno alla piazzola, metri): il nord è il
//! fondo della foto, l'est a destra. La piazzola sta a metà del vialetto, dove il
//! drone vero decolla, e il pilota 5 m a sud, sul vialetto anche lui. L'area è di 60 ×
//! 60 m ([`GARDEN_HALF_M`]) perché la strada e le auto stiano dentro; i palazzi
//! restano fuori o ai bordi. L'elenco degli oggetti, con posizione e misure, è in
//! [`garden_solids`].

use serde::{Deserialize, Serialize};

use super::exercise::ExerciseId;
use super::syllabus::world_for;
use super::world::{Dressing, Material, Model, Shape, Solid, World, AREA_HALF_M, P3};

/// Dove vola il drone finto. Si salva nelle preferenze della schermata di volo con il
/// nome della variante; un nome che questa versione non conosce (un file di una versione
/// più nuova) vale il «Campo», la scelta di partenza. `Field` è l'ultima variante perché
/// `serde(other)` lo vuole.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default, Serialize, Deserialize)]
pub enum Environment {
    /// Il giardino condominiale a somiglianza della foto del proprietario.
    Garden,
    /// L'area artificiale di sempre: la piazzola e i solidi dell'esercizio, su
    /// terra piana con la griglia. È la scelta di partenza.
    #[default]
    #[serde(other)]
    Field,
}

impl Environment {
    /// Tutti gli ambienti, nell'ordine in cui il pilota li sceglie.
    pub const ALL: [Environment; 2] = [Environment::Field, Environment::Garden];

    /// Il nome come lo vede il pilota.
    pub fn title(self) -> &'static str {
        match self {
            Environment::Field => "Campo",
            Environment::Garden => "Giardino",
        }
    }

    /// Mezzo lato del confine quadrato dell'ambiente, in metri.
    pub fn bound_half(self) -> f32 {
        match self {
            Environment::Field => AREA_HALF_M,
            Environment::Garden => GARDEN_HALF_M,
        }
    }
}

/// Il mondo di un esercizio in un ambiente. Nel «Campo» è [`world_for`], uguale a
/// prima. Nel «Giardino» i solidi dell'esercizio vengono per primi, con gli stessi
/// indici di [`world_for`] (i passi dell'esercizio li citano per indice: la
/// piazzola, poi i paletti, le porte, i coni), seguiti da quelli del giardino;
/// il confine è quello del giardino. Il volo libero è il primo esercizio, che è la sola
/// piazzola: `world_in(env, ExerciseId::TakeoffHover)`.
pub fn world_in(env: Environment, id: ExerciseId) -> World {
    let mut world = world_for(id);
    if env == Environment::Garden {
        world.solids.extend(garden_solids());
        world.bound_half = GARDEN_HALF_M;
    }
    world
}

/// Mezzo lato dell'area del Giardino, in metri: 60 × 60 m, perché la strada, il
/// marciapiede e le auto stiano dentro. Scelta del programma.
pub const GARDEN_HALF_M: f32 = 30.0;

// Le misure del Giardino: tutte «stima dalla foto» (nessuna misurata). La scala viene
// dalle cose di misura nota: la panchina (1,8 m), le auto (4,3 × 1,8 m) e il vialetto.

/// Larghezza del vialetto di pietra, in metri. Stima dalla foto.
const PATH_WIDTH_M: f32 = 2.2;
/// Il vialetto: entra da sud-ovest (sotto il balcone della foto), curva verso est e
/// poi corre dritto verso nord lungo la recinzione; la piazzola sta a metà, sul tratto
/// dritto. Nord ed est in metri. Stima dalla foto.
const PATH: [[f32; 2]; 7] = [
    [-19.0, -11.5],
    [-15.5, -8.4],
    [-13.2, -5.9],
    [-11.1, -3.1],
    [-9.0, -1.1],
    [-6.5, 0.0],
    [18.0, 0.0],
];
/// La linea del sentierino a passi: parte dal vialetto dove curva e attraversa il
/// prato verso nord-ovest, fino alle panchine. Nord ed est in metri. Stima dalla foto.
const STEPS_LINE: [[f32; 2]; 8] = [
    [-11.0, -4.8],
    [-9.4, -5.9],
    [-8.2, -7.7],
    [-6.6, -9.3],
    [-3.7, -10.3],
    [-0.6, -10.9],
    [2.5, -11.8],
    [4.5, -12.2],
];
/// Il passo fra una lastra e la successiva lungo [`STEPS_LINE`], in metri. Stima dalla
/// foto.
const STEP_PITCH_M: f32 = 0.9;
/// Mezza lunghezza e mezza larghezza di una lastra, in metri. Stima dalla foto.
const STEP_HALF: [f32; 2] = [0.33, 0.25];
/// L'est della recinzione metallica rossa, in metri: 6,6 m a est del vialetto. Stima
/// dalla foto (da lei in poi: marciapiede, auto, strada, marciapiede, ringhiera).
const FENCE_E_M: f32 = 6.6;
/// L'est della ringhiera rossa oltre la strada, in metri. Stima dalla foto.
const FAR_FENCE_E_M: f32 = 17.1;
/// L'altezza delle due recinzioni, in metri. Stima dalla foto.
const FENCE_HEIGHT_M: f32 = 1.5;
/// L'est del centro delle auto parcheggiate, in metri: a filo del marciapiede.
const CARS_E_M: f32 = 9.2;
/// Quota delle solette dei balconi dei palazzi a est (le prime cinque) e a ovest (tutte
/// e otto), in metri: una per piano.
const BALCONY_ALTS_M: [f32; 8] = [3.0, 6.0, 9.0, 12.0, 15.0, 18.0, 21.0, 24.0];
/// L'est del muretto con la ringhiera bianca, a ovest, in metri. Stima dalle foto.
const WALL_E_M: f32 = -27.0;
/// L'altezza del muretto e della ringhiera sopra, in metri. Stima dalle foto.
const WALL_HEIGHT_M: f32 = 0.5;
const RAIL_HEIGHT_M: f32 = 1.2;

/// Un pezzo.
fn prop(shape: Shape, material: Material) -> Solid {
    Solid::Prop { shape, material }
}

/// Una superficie piatta a terra fra due punti del vialetto: il rettangolo lungo
/// quanto il tratto e largo `PATH_WIDTH_M`, allungato di mezza larghezza ai giunti
/// perché non lascino buchi.
fn strip(a: [f32; 2], b: [f32; 2], extend_a: bool, extend_b: bool) -> Solid {
    let (dn, de) = (b[0] - a[0], b[1] - a[1]);
    let len = dn.hypot(de);
    let yaw = de.atan2(dn);
    let ext = PATH_WIDTH_M / 2.0;
    let (lo, hi) = (
        if extend_a { -ext } else { 0.0 },
        len + if extend_b { ext } else { 0.0 },
    );
    let mid = (lo + hi) / 2.0;
    prop(
        Shape::Flat {
            at: P3::new(a[0] + mid * yaw.cos(), a[1] + mid * yaw.sin(), 0.0),
            yaw,
            half: [(hi - lo) / 2.0, PATH_WIDTH_M / 2.0],
        },
        Material::Stone,
    )
}

/// Le lastre del sentierino, una ogni [`STEP_PITCH_M`] lungo [`STEPS_LINE`], ognuna
/// un po' girata e un po' fuori linea, in un ordine fisso (niente caso: la scena deve
/// essere la stessa a ogni avvio).
fn steps() -> Vec<Solid> {
    let mut out = Vec::new();
    let mut walked = 0.0;
    for w in STEPS_LINE.windows(2) {
        let (dn, de) = (w[1][0] - w[0][0], w[1][1] - w[0][1]);
        let len = dn.hypot(de);
        let yaw = de.atan2(dn);
        while walked <= len {
            let k = out.len();
            let side = [0.2, -0.15, 0.1, -0.2, 0.15, -0.1][k % 6];
            let at = [
                w[0][0] + walked * yaw.cos() - side * yaw.sin(),
                w[0][1] + walked * yaw.sin() + side * yaw.cos(),
            ];
            out.push(prop(
                Shape::Flat {
                    at: P3::new(at[0], at[1], 0.0),
                    yaw: yaw + [0.5, -0.3, 0.9, 0.1, -0.7, 0.4][k % 6],
                    half: STEP_HALF,
                },
                Material::Stone,
            ));
            walked += STEP_PITCH_M;
        }
        walked -= len;
    }
    out
}

/// Un blocco con la base a `base` metri sopra la terra.
fn block(at: [f32; 2], base: f32, yaw: f32, half: [f32; 2], height: f32, m: Material) -> Solid {
    prop(
        Shape::Block {
            at: P3::new(at[0], at[1], -base),
            yaw,
            half,
            height,
        },
        m,
    )
}

fn cylinder(at: [f32; 2], base: f32, radius: f32, height: f32, m: Material) -> Solid {
    prop(
        Shape::Cylinder {
            at: P3::new(at[0], at[1], -base),
            radius,
            height,
        },
        m,
    )
}

fn cone(at: [f32; 2], base: f32, radius: f32, height: f32, m: Material) -> Solid {
    prop(
        Shape::Cone {
            at: P3::new(at[0], at[1], -base),
            radius,
            height,
        },
        m,
    )
}

fn ellipsoid(at: [f32; 2], centre_alt: f32, radii: [f32; 3], m: Material) -> Solid {
    prop(
        Shape::Ellipsoid {
            at: P3::new(at[0], at[1], -centre_alt),
            radii,
        },
        m,
    )
}

/// Un albero: dove sta, il raggio e l'altezza del tronco, la quota del centro della
/// chioma, i suoi semiassi (nord, est, verticale) e il colore delle foglie. Il tronco
/// finisce dove comincia la chioma, non dentro.
struct Tree {
    at: [f32; 2],
    trunk_radius: f32,
    trunk: f32,
    crown_alt: f32,
    crown: [f32; 3],
    leaves: Material,
}

/// Gli alberi a foglia del cortile. Stima dalle foto, che sono di fine autunno: quasi
/// tutti spogli (i platani con le palline: rami grigi), uno giallo, uno rosso porpora e,
/// a ovest lungo la ringhiera, tre alberelli potati a capitozza.
const TREES: [Tree; 10] = [
    // Il grande albero spoglio fra il vialetto e il sentierino, a sud-ovest della
    // piazzola: la chioma si ferma a quasi un metro dalla colonna sopra di lei.
    Tree {
        at: [-3.5, -4.1],
        trunk_radius: 0.4,
        trunk: 7.5,
        crown_alt: 13.0,
        crown: [4.5, 4.5, 5.0],
        leaves: Material::Bare,
    },
    // L'albero rosso porpora, a nord-ovest della piazzola.
    Tree {
        at: [4.6, -6.2],
        trunk_radius: 0.22,
        trunk: 4.5,
        crown_alt: 7.5,
        crown: [3.0, 3.0, 3.0],
        leaves: Material::Purple,
    },
    // L'albero spoglio piccolo fra il vialetto e la recinzione.
    Tree {
        at: [6.7, 3.7],
        trunk_radius: 0.25,
        trunk: 5.0,
        crown_alt: 8.5,
        crown: [3.0, 3.0, 3.0],
        leaves: Material::Bare,
    },
    // L'albero giallo, in fondo al vialetto verso la recinzione.
    Tree {
        at: [18.0, 3.0],
        trunk_radius: 0.3,
        trunk: 5.0,
        crown_alt: 9.5,
        crown: [4.0, 4.0, 4.5],
        leaves: Material::Gold,
    },
    // Gli alberi spogli alti del prato a ovest, verso le panchine e i giochi.
    Tree {
        at: [12.0, -10.4],
        trunk_radius: 0.35,
        trunk: 8.0,
        crown_alt: 13.0,
        crown: [4.5, 4.5, 5.0],
        leaves: Material::Bare,
    },
    Tree {
        at: [5.5, -15.4],
        trunk_radius: 0.35,
        trunk: 7.5,
        crown_alt: 12.0,
        crown: [4.0, 4.0, 4.5],
        leaves: Material::Bare,
    },
    Tree {
        at: [26.0, -14.0],
        trunk_radius: 0.3,
        trunk: 7.0,
        crown_alt: 11.0,
        crown: [4.0, 4.0, 4.0],
        leaves: Material::Bare,
    },
    // Gli alberelli potati a capitozza lungo la ringhiera bianca, a ovest.
    Tree {
        at: [4.0, -25.0],
        trunk_radius: 0.15,
        trunk: 3.0,
        crown_alt: 4.0,
        crown: [1.0, 1.0, 1.0],
        leaves: Material::Bare,
    },
    Tree {
        at: [12.0, -25.0],
        trunk_radius: 0.15,
        trunk: 3.0,
        crown_alt: 4.0,
        crown: [1.0, 1.0, 1.0],
        leaves: Material::Bare,
    },
    Tree {
        at: [20.0, -25.0],
        trunk_radius: 0.15,
        trunk: 3.0,
        crown_alt: 4.0,
        crown: [1.0, 1.0, 1.0],
        leaves: Material::Bare,
    },
];

/// Il raggio delle macchie tonde di foglie secche sotto ogni albero di [`TREES`], nello
/// stesso ordine, in metri (0 = niente foglie): si fermano prima del vialetto, delle
/// lastre e del campo da tennis (le superfici a terra non si sovrappongono). Stima dalle
/// foto.
const LITTER_RADIUS_M: [f32; 10] = [2.6, 3.5, 2.2, 1.6, 2.8, 2.5, 2.3, 0.0, 0.0, 0.0];

/// Dove sta la magnolia sempreverde a più tronchi, fra il vialetto e il cedro: i tre
/// tronchi, la chioma scura e la macchia di foglie secche le stanno attorno
/// ([`garden`]). Stima dalle foto.
const MAGNOLIA: [f32; 2] = [-13.0, -11.0];

/// I lampioni da giardino, bassi: lungo il vialetto e nel prato. Stima dalle foto.
const LAMPS: [[f32; 2]; 6] = [
    [-16.0, -6.0],
    [-14.0, -3.3],
    [-1.7, -2.0],
    [6.0, -1.8],
    [14.0, -1.8],
    [16.0, -6.5],
];

/// Il centro dell'area panchine (l'albero spoglio in mezzo, [`TREES`]) e il raggio del
/// cerchio delle cinque panchine attorno. Stima dalle foto.
const BENCH_RING: ([f32; 2], f32) = ([12.0, -10.4], 3.2);

/// Il campo da tennis in terra rossa oltre l'area giochi, a nord: il centro, le mezze
/// misure (nord, est) e la rete a metà. Stima dalle foto.
const COURT: ([f32; 2], [f32; 2]) = ([39.0, -12.0], [10.5, 5.5]);

/// Un lampione da giardino basso: il palo grigio scuro di 1 m e il globo bianco-crema.
fn lamp(at: [f32; 2]) -> [Solid; 2] {
    [
        cylinder(at, 0.0, 0.05, 1.0, Material::Paint),
        ellipsoid(at, 1.2, [0.2; 3], Material::Glow),
    ]
}

/// Una macchia tonda di foglie secche a terra attorno a `at`, di raggio `radius`.
fn litter(at: [f32; 2], radius: f32) -> Solid {
    prop(
        Shape::Patch {
            at: P3::new(at[0], at[1], 0.0),
            radius,
        },
        Material::Litter,
    )
}

/// Una panchina lunga 1,8 m nella direzione `yaw`, con lo schienale alla sua destra:
/// sedile e schienale di legno, due fianchi di ghisa.
fn bench(at: [f32; 2], yaw: f32) -> [Solid; 4] {
    let (s, c) = yaw.sin_cos();
    // `along` metri lungo la panchina e `right` alla sua destra.
    let off =
        |along: f32, right: f32| [at[0] + along * c - right * s, at[1] + along * s + right * c];
    [
        block(at, 0.42, yaw, [0.9, 0.25], 0.06, Material::Wood),
        block(off(0.0, 0.22), 0.45, yaw, [0.9, 0.03], 0.45, Material::Wood),
        block(
            off(-0.75, 0.0),
            0.0,
            yaw,
            [0.04, 0.22],
            0.42,
            Material::Paint,
        ),
        block(
            off(0.75, 0.0),
            0.0,
            yaw,
            [0.04, 0.22],
            0.42,
            Material::Paint,
        ),
    ]
}

/// Un'auto parcheggiata lungo il marciapiede (la lunghezza lungo il nord): la
/// scocca e, sopra, l'abitacolo. 4,3 × 1,8 m, alta 1,4 m (stima).
fn car(n: f32, e: f32) -> [Solid; 2] {
    [
        block([n, e], 0.15, 0.0, [2.15, 0.9], 0.65, Material::Paint),
        block([n, e], 0.8, 0.0, [1.15, 0.8], 0.6, Material::Paint),
    ]
}

/// Una recinzione lungo tutto il lato, a est = `e`: sei tratti da 10 m, con la base a
/// `base` metri (la ringhiera sta sopra il muretto) e alta `height`.
fn fence(e: f32, base: f32, height: f32, m: Material) -> impl Iterator<Item = Solid> {
    (0..6).map(move |k| {
        block(
            [-25.0 + 10.0 * k as f32, e],
            base,
            0.0,
            [5.0, 0.05],
            height,
            m,
        )
    })
}

/// I solidi del Giardino, tutti stime dalla foto del cortile vero presa dall'alto da un
/// balcone a sud (il nord è il fondo della foto) e dalle foto da terra. La piazzola NON
/// c'è: la mette chi costruisce il mondo (il primo solido), a metà del vialetto, dove si
/// decolla davvero. Elenco, in metri (nord, est):
///
/// - **Terra** (solo disegno): vialetto di pietra a opus incertum largo 2,2 m lungo
///   [`PATH`] (6 tratti: la curva da sud-ovest, poi dritto a est = 0 da -6,5 a 18); le
///   lastre di 0,66 × 0,5 m del sentierino a passi lungo [`STEPS_LINE`]; le macchie di
///   foglie secche sotto gli alberi ([`LITTER_RADIUS_M`]) e la magnolia; marciapiede (est da
///   6,7 a 8,2), strada (da 8,2 a 15) e marciapiede di là (da 15 a 17); il campo da
///   tennis in terra rossa oltre l'area giochi ([`COURT`], 21 × 11 m).
/// - **Alberi** (tronco di legno + chioma ellissoidale piena): i dieci di [`TREES`],
///   sette spogli (i rami grigi), uno porpora in (4,6; -6,2), uno giallo in (18; 3) e i
///   tre a capitozza lungo la ringhiera; la **magnolia** sempreverde in (-13; -11), tre
///   tronchi e la chioma scura.
/// - **Cedro azzurro** in (-7; -22,5): tre coni sovrapposti (raggi 9, 7 e 4,5 m, altezze
///   9, 8 e 7 m, le basi a 0, 6 e 12 m): 19 m in tutto, i rami bassi fino al sentierino.
///   Una conifera oltre la strada in (20; 19,5): cono di 2,5 m di raggio e 9 m.
/// - **Cespugli** (cupole): il ginepro basso e largo fra il vialetto e la recinzione in
///   (-7,5; 4) di 3,5 × 2,3 × 1,6 m di semiassi, uno piccolo accanto alle lastre in
///   (-10,4; -7,3), tre di lauroceraso davanti al palazzo a sud e due rosai accanto al
///   vialetto in (-3,5; 2) e (-2,3; 2).
/// - **Panchine** di legno con i fianchi di ghisa: una lungo la curva del vialetto in
///   (-13,3; -2,2) e cinque in cerchio attorno all'albero dell'area panchine
///   ([`BENCH_RING`]), con un cestino su un palo. **Sei lampioni** da giardino bassi
///   ([`LAMPS`]): palo di 1 m e globo di 0,2 m di raggio. Un lampione stradale alto 7,5 m
///   sul marciapiede di là dalla strada.
/// - **Area giochi** a nord-ovest: la torretta dello scivolo in (22; -14) con la
///   scaletta, lo scivolo che scende verso sud-est e una casetta in (25; -11,5); la rete
///   del campo da tennis oltre.
/// - **Recinzione** metallica rossa a est = 6,6 m e ringhiera rossa oltre la strada a
///   est = 17,1 m, 1,5 m alte; a ovest, a est = -27 m, il **muretto** di 0,5 m con la
///   **ringhiera bianca** di 1,2 m sopra e, davanti, la **siepe secca** alta 1,5 m; tutte
///   per tutto il lato (sei tratti di 10 m).
/// - **Cinque auto** lungo il marciapiede, a est = 9,2 m, in n = -6, 4, 9, 14 e 19.
/// - **Palazzi** tutto intorno: a est, oltre la strada, il condominio di sei piani in
///   intonaco grigio-verde (facciata a 25 m, 19 m di altezza, cinque balconi); a ovest
///   (facciata a 36 m, 27 m, otto balconi), a nord oltre il campo da tennis (facciata a
///   50 m, 30 m) e a sud quello del balcone (facciata a 26 m, 24 m) le torri di mattone
///   bruno. I balconi sono solette sporgenti 1 m.
///
/// Il vialetto dritto è libero fino a 4,5 m di quota per tutta la sua lunghezza: il
/// decollo, l'atterraggio di precisione, le quattro direzioni, il quadrato e l'otto ci
/// stanno; lo slalom (24 m da ovest a est) e il giro delle porte (16 m) passano la
/// recinzione e finiscono fra le auto, come succederebbe dal vero.
pub fn garden_solids() -> Vec<Solid> {
    garden().0
}

/// I modelli 3D che vestono il Giardino ([`Dressing`]): le auto, il cedro e la conifera
/// oltre la strada. I pezzi vestiti sono quelli di [`garden_solids`], quindi quelli del
/// mondo di ogni esercizio nel Giardino ([`world_in`]); il Campo non ne ha.
pub fn garden_dressing() -> Vec<Dressing> {
    garden().1
}

/// Le auto parcheggiate, da sud a nord, e i loro modelli. Le posizioni sono stime
/// dalla foto, i modelli una scelta del programma.
const CARS: [(f32, Model); 5] = [
    (-6.0, Model::Hatchback),
    (4.0, Model::Sedan),
    (9.0, Model::Suv),
    (14.0, Model::Sedan),
    (19.0, Model::Hatchback),
];

/// I solidi del Giardino ([`garden_solids`]) e i modelli che ne vestono alcuni.
fn garden() -> (Vec<Solid>, Vec<Dressing>) {
    let mut s = Vec::new();
    let mut dressing = Vec::new();
    let mut dress = |s: &mut Vec<Solid>, model: Model, covers: Vec<Solid>| {
        s.extend_from_slice(&covers);
        dressing.push(Dressing { model, covers });
    };
    // La terra: il vialetto, il sentierino, le foglie secche, i marciapiedi, la strada e
    // il campo da tennis.
    let last = PATH.len() - 2;
    for (k, w) in PATH.windows(2).enumerate() {
        s.push(strip(w[0], w[1], k > 0, k < last));
    }
    s.extend(steps());
    for (t, radius) in TREES.iter().zip(LITTER_RADIUS_M) {
        if radius > 0.0 {
            s.push(litter(t.at, radius));
        }
    }
    s.push(litter(MAGNOLIA, 2.0));
    let flat = |at: [f32; 2], half: [f32; 2], m: Material| {
        prop(
            Shape::Flat {
                at: P3::new(at[0], at[1], 0.0),
                yaw: 0.0,
                half,
            },
            m,
        )
    };
    s.push(flat([0.0, 7.45], [GARDEN_HALF_M, 0.75], Material::Stone));
    s.push(flat([0.0, 11.6], [GARDEN_HALF_M, 3.4], Material::Asphalt));
    s.push(flat([0.0, 16.0], [GARDEN_HALF_M, 1.0], Material::Stone));
    let (court, court_half) = COURT;
    s.push(flat(court, court_half, Material::Clay));
    // Gli alberi a foglia e la magnolia a tre tronchi.
    for t in &TREES {
        s.push(cylinder(t.at, 0.0, t.trunk_radius, t.trunk, Material::Wood));
        s.push(ellipsoid(t.at, t.crown_alt, t.crown, t.leaves));
    }
    for (dn, de) in [(0.4, 0.0), (-0.3, 0.35), (-0.3, -0.35)] {
        let at = [MAGNOLIA[0] + dn, MAGNOLIA[1] + de];
        s.push(cylinder(at, 0.0, 0.15, 3.0, Material::Wood));
    }
    s.push(ellipsoid(MAGNOLIA, 5.5, [3.0, 3.0, 2.5], Material::Leaf));
    // Il cedro, a tre piani, e la conifera oltre la strada.
    let cedar = [(0.0, 9.0, 9.0), (6.0, 7.0, 8.0), (12.0, 4.5, 7.0)]
        .map(|(base, radius, height)| cone([-7.0, -22.5], base, radius, height, Material::Conifer));
    dress(&mut s, Model::Cedar, cedar.to_vec());
    let pine = cone([20.0, 19.5], 0.0, 2.5, 9.0, Material::Conifer);
    dress(&mut s, Model::Pine, vec![pine]);
    // I cespugli: il ginepro, quello piccolo accanto alle lastre, il lauroceraso davanti
    // al palazzo a sud e i rosai accanto al vialetto.
    s.push(ellipsoid([-7.5, 4.0], 0.0, [3.5, 2.3, 1.6], Material::Leaf));
    s.push(ellipsoid(
        [-10.4, -7.3],
        0.0,
        [0.8, 0.8, 0.7],
        Material::Leaf,
    ));
    for at in [[-22.0, -16.0], [-22.5, -7.0], [-21.5, -3.0]] {
        s.push(ellipsoid(at, 0.0, [1.2, 1.8, 1.6], Material::Leaf));
    }
    for at in [[-3.5, 2.0], [-2.3, 2.0]] {
        s.push(ellipsoid(at, 0.0, [0.45, 0.45, 0.6], Material::Leaf));
    }
    // Le panchine (lo schienale dal lato lontano dal vialetto, e verso fuori quelle in
    // cerchio, che guardano l'albero), il cestino e i lampioni.
    s.extend(bench([-13.3, -2.2], 0.93));
    let (ring, radius) = BENCH_RING;
    for k in 0..5 {
        let a = k as f32 * std::f32::consts::TAU / 5.0;
        let at = [ring[0] + radius * a.cos(), ring[1] + radius * a.sin()];
        s.extend(bench(at, a - std::f32::consts::FRAC_PI_2));
    }
    s.push(cylinder([9.5, -7.0], 0.0, 0.04, 1.0, Material::Paint));
    s.push(cylinder([9.5, -7.0], 0.45, 0.22, 0.55, Material::Paint));
    for at in LAMPS {
        s.extend(lamp(at));
    }
    s.push(cylinder([2.0, 16.2], 0.0, 0.1, 7.5, Material::Paint));
    s.push(ellipsoid([2.0, 16.2], 7.7, [0.3; 3], Material::Glow));
    // L'area giochi: la torretta con la scaletta, lo scivolo di metallo che scende verso
    // sud-est e la casetta; la rete del campo da tennis.
    s.push(block(
        [22.0, -14.0],
        0.0,
        0.0,
        [0.6, 0.6],
        2.2,
        Material::Wood,
    ));
    for e in [-14.35, -13.65] {
        s.push(cylinder([22.75, e], 0.0, 0.03, 2.2, Material::Paint));
    }
    s.push(block(
        [20.6, -12.6],
        0.0,
        2.36,
        [1.4, 0.25],
        0.8,
        Material::Stone,
    ));
    s.push(block(
        [25.0, -11.5],
        0.0,
        0.0,
        [1.0, 0.8],
        2.4,
        Material::Wood,
    ));
    s.push(block(
        court,
        0.0,
        std::f32::consts::FRAC_PI_2,
        [court_half[1], 0.02],
        1.0,
        Material::Paint,
    ));
    // Le recinzioni rosse (quella del giardino e la ringhiera oltre la strada) e, a
    // ovest, il muretto con la ringhiera bianca.
    s.extend(fence(FENCE_E_M, 0.0, FENCE_HEIGHT_M, Material::Fence));
    s.extend(fence(FAR_FENCE_E_M, 0.0, FENCE_HEIGHT_M, Material::Fence));
    s.extend(fence(WALL_E_M, 0.0, WALL_HEIGHT_M, Material::Stone));
    s.extend(fence(
        WALL_E_M,
        WALL_HEIGHT_M,
        RAIL_HEIGHT_M,
        Material::Rail,
    ));
    // La siepe secca davanti alla ringhiera bianca.
    for k in 0..6 {
        s.push(block(
            [-25.0 + 10.0 * k as f32, WALL_E_M + 0.6],
            0.0,
            0.0,
            [5.0, 0.4],
            1.5,
            Material::Bare,
        ));
    }
    // Le auto parcheggiate.
    for (n, model) in CARS {
        dress(&mut s, model, car(n, CARS_E_M).to_vec());
    }
    // I palazzi tutto intorno: a est, oltre la strada, il condominio d'intonaco di sei
    // piani; a ovest, a nord e a sud le torri di mattone; balconi a est e a ovest.
    s.push(block(
        [0.0, 34.0],
        0.0,
        0.0,
        [30.0, 9.0],
        19.0,
        Material::Plaster,
    ));
    s.push(block(
        [0.0, -46.0],
        0.0,
        0.0,
        [30.0, 10.0],
        27.0,
        Material::Brick,
    ));
    for (k, alt) in BALCONY_ALTS_M.into_iter().enumerate() {
        // Il condominio a est ha sei piani: i balconi dei primi cinque.
        if k < 5 {
            s.push(block(
                [0.0, 24.5],
                alt,
                0.0,
                [24.0, 0.5],
                0.15,
                Material::Stone,
            ));
        }
        s.push(block(
            [0.0, -35.5],
            alt,
            0.0,
            [24.0, 0.5],
            0.15,
            Material::Stone,
        ));
    }
    s.push(block(
        [60.0, -6.0],
        0.0,
        0.0,
        [10.0, 30.0],
        30.0,
        Material::Brick,
    ));
    s.push(block(
        [-36.0, -5.0],
        0.0,
        0.0,
        [10.0, 30.0],
        24.0,
        Material::Brick,
    ));
    (s, dressing)
}

#[cfg(test)]
mod tests {
    use super::super::collide::{contact, Contact};
    use super::super::exercise::Exercise;
    use super::super::syllabus::{syllabus, FLIGHT_ALT_M};
    use super::*;

    fn p(n: f32, e: f32, alt: f32) -> P3 {
        P3::new(n, e, -alt)
    }

    /// Il volo libero in un ambiente: la piazzola e, nel Giardino, i suoi solidi.
    fn free_world(env: Environment) -> World {
        world_in(env, ExerciseId::TakeoffHover)
    }

    /// Il solido urtato da un passo nel mondo del giardino, se c'è.
    fn hit(w: &World, from: P3, to: P3) -> Option<&Solid> {
        match contact(w, from, to) {
            Contact::Solid(i) => w.solids.get(i),
            _ => None,
        }
    }

    fn material_of(s: &Solid) -> Option<Material> {
        match s {
            Solid::Prop { material, .. } => Some(*material),
            _ => None,
        }
    }

    #[test]
    fn the_field_is_the_world_of_always_and_the_garden_keeps_the_exercise_indices() {
        for id in syllabus() {
            assert_eq!(world_in(Environment::Field, *id), world_for(*id), "{id:?}");
            let own = world_for(*id);
            let garden = world_in(Environment::Garden, *id);
            // I solidi dell'esercizio, nello stesso ordine, poi quelli del giardino.
            assert_eq!(garden.solids[..own.solids.len()], own.solids[..], "{id:?}");
            assert_eq!(garden.solids[own.solids.len()..], garden_solids()[..]);
            assert_eq!(garden.bound_half, GARDEN_HALF_M);
        }
        assert_eq!(Environment::default(), Environment::Field);
        assert_eq!(Environment::Field.bound_half(), AREA_HALF_M);
        assert_eq!(Environment::Garden.bound_half(), GARDEN_HALF_M);
        assert_eq!(Environment::Field.title(), "Campo");
        assert_eq!(Environment::Garden.title(), "Giardino");
        assert_eq!(Environment::ALL.len(), 2);
    }

    #[test]
    fn free_flight_is_the_first_exercise_with_the_pad_first_and_the_garden_after() {
        let field = free_world(Environment::Field);
        assert!(matches!(field.solids[..], [Solid::Pad { .. }]));
        assert_eq!(field.bound_half, AREA_HALF_M);
        // È il mondo del primo esercizio, che è la sola piazzola.
        assert_eq!(field, world_for(ExerciseId::TakeoffHover));
        let garden = free_world(Environment::Garden);
        assert!(matches!(garden.solids[0], Solid::Pad { .. }));
        assert_eq!(garden.solids[1..], garden_solids()[..]);
        assert_eq!(garden.bound_half, GARDEN_HALF_M);
    }

    #[test]
    fn the_environment_is_saved_by_name_and_an_unknown_name_is_the_field() {
        for env in Environment::ALL {
            let text = serde_json::to_string(&env).unwrap_or_default();
            assert_eq!(serde_json::from_str::<Environment>(&text).ok(), Some(env));
        }
        assert_eq!(
            serde_json::to_string(&Environment::Garden).ok().as_deref(),
            Some("\"Garden\"")
        );
        // Il nome di una versione più nuova non è un errore: vale la scelta di partenza.
        assert_eq!(
            serde_json::from_str::<Environment>("\"Villa\"").ok(),
            Some(Environment::Field)
        );
    }

    /// Il giudizio e i consigli del figurino leggono il mondo che gli si dà: l'esercizio
    /// nel Giardino ha gli stessi passi, la stessa prossima meta e lo stesso percorso che
    /// nel Campo (i solidi dell'esercizio hanno gli stessi indici), e il confine è quello
    /// del mondo scelto, non una costante del Campo.
    #[test]
    fn the_judge_and_the_advice_read_the_chosen_world() {
        for id in syllabus() {
            let field = Exercise::new(*id, &world_in(Environment::Field, *id));
            let garden = Exercise::new(*id, &world_in(Environment::Garden, *id));
            assert_eq!(field.route(), garden.route(), "{id:?}: percorso");
            assert_eq!(field.goal(), garden.goal(), "{id:?}: meta");
        }
        // A 25 m a est, a 2 m di quota, in un mondo con la sola piazzola: fuori dall'area
        // nel Campo (20 m), dentro nel Giardino (30 m).
        for (env, want) in [
            (Environment::Field, Contact::OutOfBounds),
            (Environment::Garden, Contact::None),
        ] {
            let world = world_in(env, ExerciseId::TakeoffHover);
            let bare = World {
                solids: vec![world.solids[0]],
                bound_half: world.bound_half,
            };
            assert_eq!(
                contact(&bare, p(0.0, 10.0, 2.0), p(0.0, 25.0, 2.0)),
                want,
                "{env:?}"
            );
        }
    }

    #[test]
    fn every_garden_solid_is_valid_and_there_is_no_second_pad() {
        let solids = garden_solids();
        assert!(solids.len() > 150, "{} pezzi", solids.len());
        for s in &solids {
            assert!(s.is_valid(), "{s:?}");
            assert!(matches!(s, Solid::Prop { .. }), "{s:?}");
        }
    }

    /// Il drone cammina su ogni cosa che è terra: nessun vialetto, lastra, foglie secche,
    /// strada o marciapiede è un ostacolo a nessuna quota.
    #[test]
    fn paths_and_the_road_are_ground_and_not_obstacles() {
        let solids = garden_solids();
        let flats: Vec<Solid> = solids
            .iter()
            .copied()
            .filter(|s| {
                matches!(
                    s,
                    Solid::Prop {
                        shape: Shape::Flat { .. } | Shape::Patch { .. },
                        ..
                    }
                )
            })
            .collect();
        assert!(flats.len() >= 25, "{} superfici", flats.len());
        let world = World {
            solids: flats,
            bound_half: GARDEN_HALF_M,
        };
        // Lungo il vialetto, i due marciapiedi e la strada, a quota bassa.
        for alt in [0.05, 0.5, 1.5] {
            for n in (-28..=28).step_by(2) {
                let n = n as f32;
                for e in [0.0, 7.45, 11.6, 16.0] {
                    assert_eq!(
                        contact(&world, p(n, e, alt), p(n + 1.0, e, alt)),
                        Contact::None,
                        "({n}, {e}) a {alt} m"
                    );
                }
            }
        }
    }

    /// Che cosa urta un drone che parte dalla piazzola e va dritto in una
    /// direzione a una data quota.
    fn first_hit(w: &World, dir: [f32; 2], alt: f32) -> Option<Material> {
        let far = [dir[0] * 60.0, dir[1] * 60.0];
        hit(w, p(0.0, 0.0, alt), p(far[0], far[1], alt)).and_then(material_of)
    }

    #[test]
    fn the_garden_objects_are_obstacles_with_the_right_material() {
        let w = free_world(Environment::Garden);
        // Verso est a 1 m di quota la prima cosa è la recinzione rossa (e = 6,6 m).
        assert_eq!(first_hit(&w, [0.0, 1.0], 1.0), Some(Material::Fence));
        // A 5 m le recinzioni (alte 1,5 m) e le auto si scavalcano e la prima cosa è il
        // condominio d'intonaco a est, passando fra le solette dei balconi (3 e 6 m).
        assert_eq!(first_hit(&w, [0.0, 1.0], 5.0), Some(Material::Plaster));
        // Un'auto: partendo dal marciapiede (e = 7,6) verso la strada a 1 m di quota,
        // dentro la scocca, a n = -6.
        let car = hit(&w, p(-6.0, 7.6, 1.0), p(-6.0, 11.0, 1.0)).and_then(material_of);
        assert_eq!(car, Some(Material::Paint));
        // Un tronco e una chioma spoglia: il grande albero in (-3,5; -4,1).
        let tree = |alt: f32| hit(&w, p(-3.5, -12.0, alt), p(-3.5, 0.0, alt)).and_then(material_of);
        assert_eq!(tree(3.0), Some(Material::Wood));
        assert_eq!(tree(13.0), Some(Material::Bare));
        // La magnolia: un tronco a 2 m, la chioma sempreverde a 5,5 m.
        let magnolia =
            |alt: f32| hit(&w, p(-12.6, -16.0, alt), p(-12.6, -11.0, alt)).and_then(material_of);
        assert_eq!(magnolia(2.0), Some(Material::Wood));
        assert_eq!(magnolia(5.5), Some(Material::Leaf));
        // L'albero rosso e quello giallo.
        let crown = |n: f32, e: f32, alt: f32| {
            hit(&w, p(n, e - 5.0, alt), p(n, e + 5.0, alt)).and_then(material_of)
        };
        assert_eq!(crown(4.6, -6.2, 7.5), Some(Material::Purple));
        assert_eq!(crown(18.0, 3.0, 9.5), Some(Material::Gold));
        // Il cedro: il piano basso a 1 m, il piano di mezzo a 8 m.
        let cedar =
            |alt: f32| hit(&w, p(-7.0, -29.0, alt), p(-7.0, -12.0, alt)).and_then(material_of);
        assert_eq!(cedar(1.0), Some(Material::Conifer));
        assert_eq!(cedar(8.0), Some(Material::Conifer));
        // Sopra la cima del cedro (19 m più il margine) si passa.
        assert_eq!(cedar(19.8), None);
        // Il ginepro fra il vialetto e la recinzione.
        let juniper = hit(&w, p(-7.5, 0.5, 1.0), p(-7.5, 6.0, 1.0)).and_then(material_of);
        assert_eq!(juniper, Some(Material::Leaf));
        // La panchina lungo la curva e il lampione basso accanto alla piazzola: il globo è
        // il solo pezzo del lampione a 1,2 m (il palo finisce a 1 m).
        let bench = hit(&w, p(-13.3, -6.0, 0.3), p(-13.3, 0.0, 0.3)).and_then(material_of);
        assert_eq!(bench, Some(Material::Wood));
        let globe = hit(&w, p(-1.7, 1.0, 1.2), p(-1.7, -3.5, 1.2)).and_then(material_of);
        assert_eq!(globe, Some(Material::Glow));
        // Le panchine in cerchio attorno all'albero dell'area panchine: da nord, a 0,45 m
        // di quota, prima lo schienale della panchina a nord, poi il tronco.
        let ring = hit(&w, p(18.0, -10.4, 0.6), p(12.0, -10.4, 0.6)).and_then(material_of);
        assert_eq!(ring, Some(Material::Wood));
        // A ovest, prima la siepe secca (fino a 1,5 m); sopra, a 2 m, la ringhiera
        // bianca sul muretto.
        let west = |alt: f32| hit(&w, p(8.0, -20.0, alt), p(8.0, -29.0, alt)).and_then(material_of);
        assert_eq!(west(1.0), Some(Material::Bare));
        assert_eq!(west(2.0), Some(Material::Rail));
        // La rete del campo da tennis, a 0,5 m: oltre il confine, quindi in un mondo
        // senza confine.
        let open = World {
            solids: garden_solids(),
            bound_half: 0.0,
        };
        let net = hit(&open, p(36.0, -12.0, 0.5), p(42.0, -12.0, 0.5)).and_then(material_of);
        assert_eq!(net, Some(Material::Paint));
    }

    /// Ogni tronco finisce dove comincia la sua chioma (la scena disegna la chioma
    /// trasparente sopra la cima del tronco) e non sotto terra.
    #[test]
    fn every_trunk_ends_at_its_crown() {
        for t in &TREES {
            let bottom = t.crown_alt - t.crown[2];
            assert!(t.trunk <= bottom && t.trunk >= bottom - 0.5, "{:?}", t.at);
        }
    }

    /// Le superfici a terra di colore diverso non si sovrappongono (stanno alla stessa
    /// quota e si mescolerebbero a strisce): le foglie secche stanno lontane dal vialetto,
    /// dalle lastre, dai marciapiedi e dal campo da tennis. Si prova a campione, ogni
    /// 0,25 m su tutta l'area e oltre il fondo fino al campo.
    #[test]
    fn ground_surfaces_of_different_colours_do_not_overlap() {
        let flats: Vec<(Shape, Material)> = garden_solids()
            .into_iter()
            .filter_map(|s| match s {
                Solid::Prop {
                    shape: shape @ (Shape::Flat { .. } | Shape::Patch { .. }),
                    material,
                } => Some((shape, material)),
                _ => None,
            })
            .collect();
        // Il bordo non conta: due superfici che si toccano non si sovrappongono.
        let inside = |shape: &Shape, n: f32, e: f32| match *shape {
            Shape::Flat { at, yaw, half } => {
                let (s, c) = yaw.sin_cos();
                let (dn, de) = (n - at.n, e - at.e);
                let along = dn * c + de * s;
                let across = -dn * s + de * c;
                along.abs() < half[0] && across.abs() < half[1]
            }
            Shape::Patch { at, radius } => (n - at.n).hypot(e - at.e) < radius,
            _ => false,
        };
        for i in -120..=240 {
            for j in -120..=120 {
                let (n, e) = (i as f32 * 0.25, j as f32 * 0.25);
                let mut seen: Option<Material> = None;
                for (shape, m) in &flats {
                    if inside(shape, n, e) {
                        assert!(
                            seen.is_none_or(|first| first == *m),
                            "({n}, {e}): {seen:?} e {m:?}"
                        );
                        seen = Some(*m);
                    }
                }
            }
        }
    }

    #[test]
    fn a_drone_standing_on_the_pad_touches_nothing() {
        let w = free_world(Environment::Garden);
        // Fermo sulla piazzola, e in salita dritta fino a 20 m: nessun ostacolo.
        assert_eq!(
            contact(&w, p(0.0, 0.0, 0.0), p(0.0, 0.0, 0.0)),
            Contact::Ground { vz: 0.0 }
        );
        assert_eq!(
            contact(&w, p(0.0, 0.0, 0.5), p(0.0, 0.0, 20.0)),
            Contact::None
        );
        // E il pilota, 5 m a sud: sul vialetto.
        assert_eq!(
            contact(&w, p(-5.0, 0.0, 0.0), p(-5.0, 0.0, 0.0)),
            Contact::Ground { vz: 0.0 }
        );
    }

    /// Il vialetto dritto è libero: nord da -6 a 17, un metro di qua e di là dal
    /// mezzo, da 0,5 a 4,5 m di quota (le chiome stanno più in alto, il lampione e il
    /// ginepro di lato).
    #[test]
    fn the_straight_path_is_free_to_fly() {
        let w = free_world(Environment::Garden);
        for n in (-6..=17).map(|n| n as f32) {
            for e in [-1.0, -0.5, 0.0, 0.5, 1.0] {
                for alt in [0.5, 1.5, 2.5, 3.5, 4.5] {
                    let at = p(n, e, alt);
                    assert_eq!(hit(&w, at, at), None, "ostacolo in ({n}, {e}) a {alt} m");
                }
            }
        }
    }

    /// Il percorso ideale di un esercizio (i punti e un punto ogni 0,5 m lungo i
    /// tratti) e i suoi solidi (coni, paletti, porte: il centro e i due montanti)
    /// stanno liberi dai solidi `scenery`, a tutte le quote di volo degli esercizi
    /// (da 1,5 a 4 m)?
    fn route_is_clear(id: ExerciseId, scenery: &[Solid]) -> bool {
        let own = world_for(id);
        let scenery = World {
            solids: scenery.to_vec(),
            bound_half: GARDEN_HALF_M,
        };
        let free = |n: f32, e: f32, alt: f32| hit(&scenery, p(n, e, alt), p(n, e, alt)).is_none();
        let route = Exercise::new(id, &own).route();
        let mut points = route.path.clone();
        for w in route.path.windows(2) {
            let len = (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]);
            let steps = (len / 0.5).ceil().max(1.0) as usize;
            for k in 0..=steps {
                let t = k as f32 / steps as f32;
                points.push([
                    w[0][0] + t * (w[1][0] - w[0][0]),
                    w[0][1] + t * (w[1][1] - w[0][1]),
                ]);
            }
        }
        for s in &own.solids {
            match *s {
                Solid::Cone { at, .. } | Solid::Pole { at, .. } => points.push([at.n, at.e]),
                // Una porta: il centro e i due montanti, a metà apertura più metà trave
                // di lato (di traverso rispetto al verso di attraversamento `yaw`).
                Solid::Gate {
                    at,
                    yaw,
                    width,
                    bar,
                    ..
                } => {
                    let side = width / 2.0 + bar / 2.0;
                    let (s, c) = yaw.sin_cos();
                    points.push([at.n, at.e]);
                    for sign in [-1.0, 1.0] {
                        points.push([at.n - sign * side * s, at.e + sign * side * c]);
                    }
                }
                _ => {}
            }
        }
        let alts = [FLIGHT_ALT_M - 0.5, FLIGHT_ALT_M, 2.5, 3.0, 3.5, 4.0];
        points
            .iter()
            .all(|pt| alts.iter().all(|alt| free(pt[0], pt[1], *alt)))
    }

    #[test]
    fn the_fit_check_sees_an_obstacle_on_the_route() {
        // Prova di controllo: un tronco in mezzo al percorso del quadrato deve far
        // fallire la verifica, altrimenti la verifica non prova niente.
        let mut scenery = garden_solids();
        assert!(route_is_clear(ExerciseId::Square10, &scenery));
        scenery.push(Solid::Prop {
            shape: Shape::Cylinder {
                at: P3::new(13.0, 0.0, 0.0),
                radius: 0.3,
                height: 5.0,
            },
            material: Material::Wood,
        });
        assert!(!route_is_clear(ExerciseId::Square10, &scenery));
        // E un palo sul montante est della porta in (8, 8), che il centro non vede.
        assert!(route_is_clear(ExerciseId::Gates, &[]));
        let near_post = [Solid::Prop {
            shape: Shape::Cylinder {
                at: P3::new(8.0, 9.3, 0.0),
                radius: 0.1,
                height: 5.0,
            },
            material: Material::Wood,
        }];
        assert!(!route_is_clear(ExerciseId::Gates, &near_post));
    }

    /// Nel cortile vero ci stanno gli esercizi lungo il vialetto e fra il vialetto e la
    /// recinzione; lo slalom e il giro delle porte, larghi 24 e 16 m, passano la
    /// recinzione e le auto: nel Giardino quegli ostacoli ci sono, come dal vero.
    #[test]
    fn the_exercises_along_the_path_fit_in_the_garden() {
        let wide = [ExerciseId::Slalom, ExerciseId::Gates];
        for id in syllabus() {
            assert_eq!(
                route_is_clear(*id, &garden_solids()),
                !wide.contains(id),
                "{id:?}"
            );
        }
    }

    /// Ogni modello veste pezzi del Giardino, che sono ostacoli (mai terra), e nessun
    /// pezzo è vestito due volte.
    #[test]
    fn the_dressing_covers_garden_obstacles_once() {
        let solids = garden_solids();
        let dressing = garden_dressing();
        let models: Vec<Model> = dressing.iter().map(|d| d.model).collect();
        assert_eq!(
            models,
            [
                Model::Cedar,
                Model::Pine,
                Model::Hatchback,
                Model::Sedan,
                Model::Suv,
                Model::Sedan,
                Model::Hatchback,
            ]
        );
        let covered: Vec<Solid> = dressing.iter().flat_map(|d| d.covers.clone()).collect();
        assert_eq!(covered.len(), 3 + 1 + 5 * 2);
        for (k, c) in covered.iter().enumerate() {
            assert_eq!(solids.iter().filter(|s| *s == c).count(), 1, "{c:?}");
            assert!(!covered[..k].contains(c), "vestito due volte: {c:?}");
            assert!(
                !matches!(
                    c,
                    Solid::Prop {
                        shape: Shape::Flat { .. } | Shape::Patch { .. },
                        ..
                    }
                ),
                "{c:?}"
            );
        }
        // Le auto vestono la scocca e l'abitacolo, entrambi di vernice.
        for d in &dressing[2..] {
            assert!(d
                .covers
                .iter()
                .all(|c| material_of(c) == Some(Material::Paint)));
        }
    }
}
