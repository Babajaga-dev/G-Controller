//! Il mondo dell'addestramento: i punti, i solidi e il confine dell'area.
//! Tutto in metri, assi NED attorno alla piazzola: `n` verso nord, `e` verso
//! est, `d` verso il basso, con la terra a `d = 0` (la quota sopra la terra è
//! `-d`). Il riferimento del drone è il suo centro: la terra lo tocca a `d = 0`
//! (semplificazione del programma: le gambe non hanno un'altezza loro). Il disegno
//! della scena (`scene3d`) legge lo stesso punto come l'appoggio dei piedini: il
//! corpo poggia sulla terra a `d = 0`, in volo sta pochi centimetri sopra il punto.
//!
//! I solidi dell'esercizio (piazzola, coni, paletti, porte) hanno una forma e un
//! colore loro. Il «Giardino» ([`super::environment`]) è fatto di pezzi di
//! [`Solid::Prop`]: una forma di base ([`Shape`]: cilindro, cono, ellissoide,
//! blocco, superficie piatta a terra) e un materiale ([`Material`]), cioè il ruolo
//! del colore che la scena sceglie dal tema.

/// Mezzo lato dell'area d'addestramento, quadrata, attorno alla piazzola:
/// 20 m, cioè 40 × 40 m. Scelta del programma.
pub const AREA_HALF_M: f32 = 20.0;

/// Raggio d'urto del drone, eliche comprese: i solidi si ingrossano di tanto e
/// il drone diventa un punto. **Non verificato** finché non si misura il drone:
/// 0,225 m dal centro all'asse di un motore (metà dei 450 mm della diagonale
/// del telaio F450) più 0,125 m per l'elica (l'ipotesi di un'elica da 10
/// pollici, la più comune su quel telaio). La misura vera, con le eliche
/// montate, la dà il proprietario; va nella lista del banco.
pub const DRONE_RADIUS_M: f32 = 0.35;

/// Un punto in metri NED attorno alla piazzola.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct P3 {
    /// Nord, in metri.
    pub n: f32,
    /// Est, in metri.
    pub e: f32,
    /// Giù, in metri: la quota sopra la terra è `-d`.
    pub d: f32,
}

impl P3 {
    /// Il punto con le tre coordinate date.
    pub fn new(n: f32, e: f32, d: f32) -> Self {
        Self { n, e, d }
    }

    /// Vero se tutte e tre le coordinate sono numeri finiti.
    pub fn is_finite(&self) -> bool {
        self.n.is_finite() && self.e.is_finite() && self.d.is_finite()
    }
}

/// Un solido del mondo. Le misure sono in metri; una misura non finita o non
/// positiva rende il solido non valido (`is_valid`), e un solido non valido
/// non si urta mai e non fa panico.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Solid {
    /// La piazzola: un disco a terra centrato in `at`. È terra, non un
    /// ostacolo: non dà mai `Contact::Solid`, il drone vi si posa.
    Pad { at: P3, radius: f32 },
    /// Un cono con la base a terra centrata in `at`: raggio `radius` alla base,
    /// punta a `height` metri sopra la base.
    Cone { at: P3, radius: f32, height: f32 },
    /// Un paletto: un cilindro con la base centrata in `at`, `height` metri alto.
    Pole { at: P3, radius: f32, height: f32 },
    /// Una porta: quattro travi attorno a un'apertura di `width` per `height`
    /// metri, il cui centro è `at` (la porta può stare a una quota qualunque).
    /// Le travi hanno sezione quadrata di lato `bar` e stanno fuori
    /// dall'apertura. `yaw` è la direzione di attraversamento in radianti,
    /// dal nord verso l'est: la porta si attraversa lungo quella direzione.
    Gate {
        at: P3,
        yaw: f32,
        width: f32,
        height: f32,
        bar: f32,
    },
    /// Un pezzo dell'ambiente (alberi, panchine, auto, palazzi, vialetti): una
    /// forma di base e il materiale. Salvo le superfici piatte ([`Shape::Flat`],
    /// [`Shape::Patch`],
    /// che è terra) è un ostacolo, con gli stessi urti degli altri solidi.
    Prop { shape: Shape, material: Material },
}

/// La forma di base di un pezzo dell'ambiente ([`Solid::Prop`]). Misure in metri.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Shape {
    /// Un cilindro verticale con la base centrata in `at`, `height` metri alto
    /// (come [`Solid::Pole`]).
    Cylinder { at: P3, radius: f32, height: f32 },
    /// Un cono con la base centrata in `at`, a terra o in quota (un piano del cedro
    /// sta in quota: l'urto ha il tappo anche sotto la base); raggio `radius` alla
    /// base, punta a `height` metri sopra (come [`Solid::Cone`]).
    Cone { at: P3, radius: f32, height: f32 },
    /// Un ellissoide con il centro in `at` e i tre semiassi `radii` in metri:
    /// nord, est e verticale. Una chioma, un cespuglio, il globo di un lampione;
    /// con il centro a terra è una cupola (la metà sotto terra non si vede e non
    /// si raggiunge).
    Ellipsoid { at: P3, radii: [f32; 3] },
    /// Un blocco: un parallelepipedo verticale con il centro della base in `at`
    /// (la base può stare a una quota qualunque), alto `height`. `half` sono le
    /// mezze misure `[lungo, di traverso]`: il lato «lungo» corre nella direzione
    /// `yaw` (radianti dal nord verso l'est), quello «di traverso» le sta a
    /// destra. Una panchina, un'auto, un palazzo, un tratto di recinzione.
    Block {
        at: P3,
        yaw: f32,
        half: [f32; 2],
        height: f32,
    },
    /// Una superficie piatta a terra, un rettangolo con il centro in `at` e le
    /// mezze misure `half` come in [`Shape::Block`]: un vialetto, una lastra, la
    /// strada. **È terra, non un ostacolo**: non dà mai `Contact::Solid`, il
    /// drone vi si posa. Si disegna e basta.
    Flat { at: P3, yaw: f32, half: [f32; 2] },
    /// Una macchia tonda a terra, con il centro in `at` e il raggio `radius`: le foglie
    /// secche sotto un albero. **È terra, non un ostacolo**, come [`Shape::Flat`].
    Patch { at: P3, radius: f32 },
}

impl Shape {
    /// Vero se le misure sono tutte finite e positive e il centro è finito.
    pub fn is_valid(&self) -> bool {
        let pos = |v: &[f32]| v.iter().all(|x| x.is_finite() && *x > 0.0);
        match *self {
            Shape::Cylinder { at, radius, height } | Shape::Cone { at, radius, height } => {
                at.is_finite() && pos(&[radius, height])
            }
            Shape::Ellipsoid { at, radii } => at.is_finite() && pos(&radii),
            Shape::Block {
                at,
                yaw,
                half,
                height,
            } => at.is_finite() && yaw.is_finite() && pos(&[half[0], half[1], height]),
            Shape::Flat { at, yaw, half } => at.is_finite() && yaw.is_finite() && pos(&half),
            Shape::Patch { at, radius } => at.is_finite() && pos(&[radius]),
        }
    }
}

/// Il materiale di un pezzo dell'ambiente: il ruolo del colore. La scena
/// sceglie il colore dal tema (`train-stone`, `train-asphalt`, ...); qui non c'è
/// nessun colore.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Material {
    /// Pietra e cemento: vialetti, lastre, marciapiedi, balconi.
    Stone,
    /// Asfalto della strada.
    Asphalt,
    /// Legno: tronchi, la panchina.
    Wood,
    /// Fogliame sempreverde: cespugli, siepi, la magnolia.
    Leaf,
    /// Rami spogli d'inverno: le chiome dei platani e degli alberi senza foglie.
    Bare,
    /// Foglie gialle d'autunno: la chioma di un albero.
    Gold,
    /// Foglie rosso scuro: la chioma di un albero.
    Purple,
    /// Conifera: il cedro azzurro.
    Conifer,
    /// Mattoni dei palazzi.
    Brick,
    /// Intonaco grigio-verde dei condomini.
    Plaster,
    /// La recinzione metallica rossa.
    Fence,
    /// La ringhiera bianca sopra il muretto.
    Rail,
    /// Le foglie secche a terra sotto gli alberi (superficie piatta).
    Litter,
    /// La terra rossa del campo da tennis (superficie piatta).
    Clay,
    /// Il globo luminoso di un lampione.
    Glow,
    /// Vernice scura: carrozzerie e pali.
    Paint,
}

/// Un modello 3D che la scena disegna al posto di alcuni pezzi dell'ambiente
/// ([`Dressing`]). Qui c'è solo il nome: i file e i colori sono della scena.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Model {
    /// Un'auto berlina.
    Sedan,
    /// Un'auto alta (SUV).
    Suv,
    /// Un'auto a due volumi.
    Hatchback,
    /// Il cedro: una conifera larga.
    Cedar,
    /// Una conifera stretta.
    Pine,
}

/// Il vestito di uno o più pezzi dell'ambiente: la scena disegna `model` nel
/// parallelepipedo che contiene i pezzi di `covers` e non disegna quei pezzi. Solo
/// aspetto: gli urti restano quelli dei pezzi ([`World::solids`]), che il modello
/// riempie, quindi quello che si vede e quello che si urta coincidono a meno della
/// forma.
#[derive(Debug, Clone, PartialEq)]
pub struct Dressing {
    pub model: Model,
    /// I pezzi che il modello sostituisce, uguali a quelli del mondo.
    pub covers: Vec<Solid>,
}

impl Solid {
    /// Vero se il solido è la chioma di un albero: un ellissoide di foglie (di
    /// qualunque colore) che non tocca terra (un cespuglio ha il centro a terra). Nella
    /// scena è trasparente.
    pub fn is_crown(&self) -> bool {
        matches!(
            *self,
            Solid::Prop {
                shape: Shape::Ellipsoid { at, radii },
                material: Material::Leaf | Material::Bare | Material::Gold | Material::Purple,
            } if -at.d > radii[2]
        )
    }

    /// Vero se il solido si vede attraverso: una chioma (trasparente), la recinzione o la
    /// ringhiera (a correnti e montanti). Solo per chi guarda (la telecamera non lo conta come un
    /// muro): l'urto del drone non cambia, e il solido resta pieno per `collide`.
    pub fn is_see_through(&self) -> bool {
        self.is_crown()
            || matches!(
                *self,
                Solid::Prop {
                    material: Material::Fence | Material::Rail,
                    ..
                }
            )
    }

    /// Vero se le misure sono tutte finite e positive e il centro è finito.
    pub fn is_valid(&self) -> bool {
        let pos = |v: &[f32]| v.iter().all(|x| x.is_finite() && *x > 0.0);
        match *self {
            Solid::Pad { at, radius } => at.is_finite() && pos(&[radius]),
            Solid::Cone { at, radius, height } | Solid::Pole { at, radius, height } => {
                at.is_finite() && pos(&[radius, height])
            }
            Solid::Gate {
                at,
                yaw,
                width,
                height,
                bar,
            } => at.is_finite() && yaw.is_finite() && pos(&[width, height, bar]),
            Solid::Prop { shape, .. } => shape.is_valid(),
        }
    }
}

/// Il mondo: i solidi e il confine quadrato attorno alla piazzola.
#[derive(Debug, Clone, PartialEq)]
pub struct World {
    /// I solidi; `Contact::Solid(i)` dà l'indice in questa lista.
    pub solids: Vec<Solid>,
    /// Mezzo lato del confine quadrato centrato sulla piazzola, in metri. Un
    /// valore non finito, nullo o negativo spegne il confine.
    pub bound_half: f32,
}
