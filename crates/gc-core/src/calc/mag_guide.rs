//! La guida dei movimenti della rotazione della bussola (task 21b): dalla
//! maschera dei settori della scheda, dal campo misurato e dall'assetto vero,
//! il prossimo movimento che una persona con il drone in mano può fare.
//!
//! **Le zone.** Gli 80 settori della griglia geodetica (`geodesic`) si
//! raggruppano per il semiasse del corpo più vicino al loro centro: sei zone
//! da 12 settori, una per semiasse (pancia, muso, fianco destro, coda, fianco
//! sinistro, dorso). Gli 8 settori rimasti hanno il centro sulle diagonali
//! (|x| = |y| = |z|) e non stanno in nessuna zona: contano solo per
//! l'avanzamento della scheda. Il settore k si copre quando il campo misurato
//! negli assi del corpo lo attraversa (ArduPilot master,
//! `CompassCalibrator::update_completion_mask`); la zona del semiasse `a` si
//! copre quindi quando `a` punta lungo il campo. Una zona è coperta con almeno
//! metà dei suoi settori (`ZONE_DONE`, scelta della procedura): la scheda
//! chiude il passo a 300 campioni (circa 55 settori su 80), non a sfera piena,
//! e l'avanzamento resta il suo (`completion_pct`).
//!
//! **Il campo è quello misurato.** La guida non suppone il verso del campo:
//! lo legge da RAW_IMU negli assi del corpo, e vale così in ogni punto della
//! Terra (nord, sud, equatore). Il modello WMM non entra qui: è solo un
//! riscontro della verifica. Senza campo (scaduto, nullo o non finito)
//! nessuna guida, e lo dice.
//!
//! **La posa.** La zona in cui cade adesso il campo negli assi del corpo: il
//! semiasse più vicino alla sua direzione. Una posa nuova subentra solo quando
//! la sua componente supera quella della posa tenuta di `POSE_MARGIN`: a
//! cavallo di due pose la parola non salta.
//!
//! **Il movimento.** Se la zona della posa è scoperta: un giro su te stesso
//! così come sei (con l'inclinazione italiana, circa 58°, il giro fa passare
//! il campo per tutti i 12 settori della sua zona; a 65° per i 6 più interni).
//! Altrimenti la zona tenuta finché è scoperta (isteresi: il suggerimento non
//! salta fra due candidate a ogni campione), e solo quando si copre (o la posa
//! entra in un'altra zona scoperta) la prossima: la più vicina alla posa (una
//! faccia accanto prima di quella opposta), a parità la più scoperta, poi
//! quella verso cui il campo già pende, poi l'ordine di `Zone::ALL`. Con
//! tutte le zone coperte nessuna posa: si gira piano finché la scheda chiude.
//!
//! **La via d'uscita.** Con un'inclinazione forte (oltre circa 67°) o con i
//! campioni scartati dalla scheda una zona può non arrivare mai a 6 settori:
//! se la zona tenuta non guadagna settori mentre l'avanzamento della scheda
//! cresce di `STUCK_PCT` punti, conta come fatta per ora e si passa alla
//! prossima; finite le zone utili, si continua a girare con calma. L'orologio
//! è l'avanzamento della scheda, non il tempo. La memoria si azzera quando
//! cambiano la bussola, il passo o il tentativo.
//!
//! **Le parole.** Il verso del campo nel mondo (senza rotta) sceglie la
//! frase: campo verso il basso (emisfero nord) «Abbassa il muso verso
//! terra»; verso l'alto (emisfero sud) la frase della zona opposta; quasi
//! orizzontale (equatore) «Segui la freccia», con la freccia.
//!
//! **La freccia.** La rotazione nel mondo senza rotta (come il figurino di
//! `drone::Att::from_roll_pitch`) che porta il semiasse della zona scelta
//! sulla direzione del campo, o il giro intorno alla verticale.

use super::geodesic::{covered, section_center, SECTIONS};
use super::{angle_deg, cross, dot, unit, V3};

/// I settori di una zona.
pub const ZONE_SECTIONS: usize = 12;
/// Una zona è coperta con almeno metà dei suoi settori (scelta della
/// procedura).
pub const ZONE_DONE: usize = 6;
/// Una zona tenuta che non guadagna settori mentre l'avanzamento della scheda
/// cresce di tanti punti conta come fatta per ora (scelta della procedura).
pub const STUCK_PCT: u8 = 10;
/// Isteresi della posa: un'altra posa subentra quando la componente del
/// campo lungo il suo semiasse supera quella della posa tenuta di almeno
/// questo (circa sin 10°).
const POSE_MARGIN: f64 = 0.17;
/// Il campo nel mondo scende (o sale) quando la sua componente verticale
/// supera sin 30° (scelta della procedura); in mezzo è quasi orizzontale.
const VERTICAL_SIN: f64 = 0.5;
/// Sopra quest'angolo (gradi) l'asse della rotazione più breve lo deciderebbe
/// il rumore: si gira intorno a un asse fisso del corpo.
const OVER_DEG: f64 = 170.0;
/// Sotto quest'angolo (gradi) il semiasse è già lungo il campo: nessuna
/// freccia.
const STILL_DEG: f64 = 1.0;
/// L'arco della freccia del giro su te stesso, in gradi.
pub const SPIN_DEG: f64 = 300.0;
/// Due componenti dei centri dei settori uguali entro questo sono pari.
const TIE: f64 = 1e-9;

/// Le sei zone, chiamate con la posa che le copre quando il campo scende
/// verso terra.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Zone {
    Level,
    NoseDown,
    RightDown,
    NoseUp,
    LeftDown,
    Upside,
}

impl Zone {
    /// L'ordine delle zone sulla pagina e a parità di tutto il resto.
    pub const ALL: [Zone; 6] = [
        Zone::Level,
        Zone::NoseDown,
        Zone::RightDown,
        Zone::NoseUp,
        Zone::LeftDown,
        Zone::Upside,
    ];

    /// Il semiasse del corpo della zona: la zona si copre quando punta lungo
    /// il campo (con il campo verso terra, quando punta in basso).
    pub fn axis(self) -> V3 {
        match self {
            Zone::Level => [0.0, 0.0, 1.0],
            Zone::NoseDown => [1.0, 0.0, 0.0],
            Zone::RightDown => [0.0, 1.0, 0.0],
            Zone::NoseUp => [-1.0, 0.0, 0.0],
            Zone::LeftDown => [0.0, -1.0, 0.0],
            Zone::Upside => [0.0, 0.0, -1.0],
        }
    }

    /// La zona del semiasse opposto.
    pub fn opposite(self) -> Zone {
        match self {
            Zone::Level => Zone::Upside,
            Zone::NoseDown => Zone::NoseUp,
            Zone::RightDown => Zone::LeftDown,
            Zone::NoseUp => Zone::NoseDown,
            Zone::LeftDown => Zone::RightDown,
            Zone::Upside => Zone::Level,
        }
    }

    fn index(self) -> usize {
        match self {
            Zone::Level => 0,
            Zone::NoseDown => 1,
            Zone::RightDown => 2,
            Zone::NoseUp => 3,
            Zone::LeftDown => 4,
            Zone::Upside => 5,
        }
    }

    /// La zona in parole, corta, per il verso del campo `vertical`: la posa
    /// che la copre quando il campo scende o sale; con il campo quasi
    /// orizzontale, o con il verso non noto, la parte del drone che deve
    /// puntare lungo il campo.
    pub fn word(self, vertical: Option<Vertical>) -> &'static str {
        match vertical {
            Some(Vertical::Down) => self.pose_word(),
            Some(Vertical::Up) => self.opposite().pose_word(),
            Some(Vertical::Across) | None => match self {
                Zone::Level => "Pancia",
                Zone::NoseDown => "Muso",
                Zone::RightDown => "Fianco destro",
                Zone::NoseUp => "Coda",
                Zone::LeftDown => "Fianco sinistro",
                Zone::Upside => "Dorso",
            },
        }
    }

    /// La posa che copre la zona con il campo verso terra.
    fn pose_word(self) -> &'static str {
        match self {
            Zone::Level => "In piano",
            Zone::NoseDown => "Muso giù",
            Zone::RightDown => "Fianco destro",
            Zone::NoseUp => "Muso su",
            Zone::LeftDown => "Fianco sinistro",
            Zone::Upside => "Sottosopra",
        }
    }

    /// La frase che porta nella posa della zona con il campo verso terra.
    fn pose_sentence(self) -> &'static str {
        match self {
            Zone::Level => "Rimettilo in piano, pancia in giù",
            Zone::NoseDown => "Abbassa il muso verso terra",
            Zone::RightDown => "Gira il drone sul suo fianco destro",
            Zone::NoseUp => "Alza il muso verso il cielo",
            Zone::LeftDown => "Gira il drone sul suo fianco sinistro",
            Zone::Upside => "Capovolgilo, pancia in su",
        }
    }

    /// Il semiasse del corpo che, con il semiasse della zona opposto al
    /// campo, fa da perno per rovesciare il drone: il muso (rollio) per le
    /// zone di Y e di Z, il fianco destro (beccheggio) per quelle di X.
    fn over_axis(self) -> V3 {
        match self {
            Zone::NoseDown | Zone::NoseUp => [0.0, 1.0, 0.0],
            _ => [1.0, 0.0, 0.0],
        }
    }

    /// Quanti passi di posa dalla zona `other`: 0 la stessa, 1 una faccia
    /// accanto, 2 quella opposta.
    fn steps_from(self, other: Zone) -> u8 {
        let d = dot(self.axis(), other.axis());
        if d > 0.5 {
            0
        } else if d < -0.5 {
            2
        } else {
            1
        }
    }

    /// La zona del semiasse più vicino a `v`, se è uno solo (entro `TIE`).
    fn of_direction(v: V3) -> Option<Zone> {
        let best = Zone::ALL
            .iter()
            .map(|z| dot(v, z.axis()))
            .fold(f64::MIN, f64::max);
        let mut near = Zone::ALL
            .into_iter()
            .filter(|z| dot(v, z.axis()) > best - TIE);
        match (near.next(), near.next()) {
            (Some(z), None) => Some(z),
            _ => None,
        }
    }
}

/// La zona del settore `s`; `None` per gli 8 settori sulle diagonali e per
/// `s` fuori da 0..80.
pub fn zone_of_section(s: usize) -> Option<Zone> {
    section_center(s).and_then(Zone::of_direction)
}

/// I settori coperti della zona `z`.
pub fn zone_count(mask: &[u8; 10], z: Zone) -> usize {
    (0..SECTIONS)
        .filter(|&s| covered(mask, s) && zone_of_section(s) == Some(z))
        .count()
}

/// La zona `z` è coperta: almeno `ZONE_DONE` settori.
pub fn zone_covered(mask: &[u8; 10], z: Zone) -> bool {
    zone_count(mask, z) >= ZONE_DONE
}

/// Le zone coperte.
pub fn zones_covered(mask: &[u8; 10]) -> usize {
    Zone::ALL.iter().filter(|z| zone_covered(mask, **z)).count()
}

/// Il verso del campo nel mondo senza rotta.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Vertical {
    /// Scende verso terra (emisfero nord).
    Down,
    /// Sale verso il cielo (emisfero sud).
    Up,
    /// Quasi orizzontale (vicino all'equatore magnetico).
    Across,
}

/// Il verso del campo `field` (negli assi del corpo, qualunque unità) con
/// l'assetto `roll_pitch` (radianti); `None` se manca uno dei due, non è
/// finito o il campo è nullo.
pub fn vertical(roll_pitch: Option<(f64, f64)>, field: Option<V3>) -> Option<Vertical> {
    let (rot, f) = inputs(roll_pitch, field)?;
    Some(vertical_of(apply(&rot, f)))
}

fn vertical_of(world: V3) -> Vertical {
    if world[2] > VERTICAL_SIN {
        Vertical::Down
    } else if world[2] < -VERTICAL_SIN {
        Vertical::Up
    } else {
        Vertical::Across
    }
}

/// La rotazione e la direzione del campo, se assetto e campo sono veri.
fn inputs(roll_pitch: Option<(f64, f64)>, field: Option<V3>) -> Option<([V3; 3], V3)> {
    let (roll, pitch) = roll_pitch.filter(|(r, p)| r.is_finite() && p.is_finite())?;
    let f = field
        .filter(|f| f.iter().all(|x| x.is_finite()))
        .and_then(unit)?;
    Some((body_to_world(roll, pitch), f))
}

/// Il prossimo movimento.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Movement {
    /// Porta il drone nella posa della zona.
    Pose(Zone),
    /// La zona della posa è scoperta: un giro su te stesso così come sei.
    Spin,
    /// Le zone scoperte non guadagnano settori: si gira con calma mentre la
    /// scheda raccoglie.
    Steady,
    /// Tutte le zone coperte: giralo piano finché la scheda chiude.
    Wander,
}

impl Movement {
    /// La frase per la persona con il drone in mano, con il campo che ha il
    /// verso `vertical`: una sola fonte.
    pub fn sentence(self, vertical: Vertical) -> &'static str {
        match (self, vertical) {
            (Movement::Pose(z), Vertical::Down) => z.pose_sentence(),
            (Movement::Pose(z), Vertical::Up) => z.opposite().pose_sentence(),
            (Movement::Pose(_), Vertical::Across) => "Segui la freccia",
            (Movement::Spin, _) => "Tienilo così e fai un giro su te stesso",
            (Movement::Steady, _) => "Continua a girare con calma: la scheda sta raccogliendo",
            (Movement::Wander, _) => "Giralo piano finché la scheda chiude",
        }
    }
}

/// Perché la guida non c'è.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NoGuide {
    /// ATTITUDE non arriva (o non è finito).
    Attitude,
    /// Il campo di RAW_IMU non arriva (o è nullo o non finito).
    Field,
}

impl NoGuide {
    /// Il motivo in parole, con il trattino del dato che manca.
    pub fn sentence(self) -> &'static str {
        match self {
            NoGuide::Attitude => "— Assetto non disponibile: ATTITUDE non arriva",
            NoGuide::Field => "— Campo magnetico non disponibile: RAW_IMU non arriva",
        }
    }
}

/// La freccia: una rotazione nel mondo senza rotta (NED, come il figurino
/// del drone), intorno a `axis` (versore, regola della mano destra) per
/// `angle_deg`, che comincia dalla direzione `from` (versore perpendicolare
/// ad `axis`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Turn {
    pub axis: V3,
    pub from: V3,
    pub angle_deg: f64,
}

/// Quello che la guida dice in un istante.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Guide {
    pub movement: Movement,
    /// La posa di adesso (la zona del campo), con l'isteresi.
    pub pose: Zone,
    /// La zona scelta; `None` con le zone tutte coperte o fatte per ora.
    pub target: Option<Zone>,
    /// La freccia; `None` senza movimento da mostrare.
    pub turn: Option<Turn>,
    /// Il verso del campo, che sceglie le parole.
    pub vertical: Vertical,
}

impl Guide {
    /// La direzione obiettivo negli assi del corpo: il semiasse della zona
    /// scelta, che va portato lungo il campo.
    pub fn target_axis(&self) -> Option<V3> {
        self.target.map(Zone::axis)
    }

    /// La frase del movimento, con le parole del verso del campo.
    pub fn sentence(&self) -> &'static str {
        self.movement.sentence(self.vertical)
    }
}

/// Quello che la scheda dice della bussola seguita (MAG_CAL_PROGRESS).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Board {
    pub compass: u8,
    /// Il passo della scheda: 1 o 2.
    pub step: u8,
    pub attempt: u8,
    pub completion_pct: u8,
    pub mask: [u8; 10],
}

/// La zona tenuta sotto osservazione: i suoi settori e l'avanzamento della
/// scheda all'ultimo settore guadagnato.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Watch {
    zone: Zone,
    count: usize,
    pct: u8,
}

/// La guida con la sua memoria: la posa e la zona tenute, la zona
/// osservata e quelle fatte per ora in questo passo della scheda.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct MagGuide {
    pose: Option<Zone>,
    target: Option<Zone>,
    watch: Option<Watch>,
    /// Le zone fatte per ora, un bit per `Zone::index`.
    parked: u8,
    /// Bussola, passo e tentativo della memoria.
    key: Option<(u8, u8, u8)>,
}

impl MagGuide {
    /// La guida per la scheda `board`, l'assetto `roll_pitch` (radianti) di
    /// ATTITUDE e il campo `field` negli assi del corpo di RAW_IMU
    /// (qualunque unità). Senza assetto o senza campo (o non finiti, o il
    /// campo nullo) nessuna guida e la posa tenuta si dimentica. Lo stesso
    /// ingresso due volte dà la stessa guida.
    pub fn update(
        &mut self,
        board: &Board,
        roll_pitch: Option<(f64, f64)>,
        field: Option<V3>,
    ) -> Result<Guide, NoGuide> {
        if roll_pitch.is_none_or(|(r, p)| !r.is_finite() || !p.is_finite()) {
            self.pose = None;
            return Err(NoGuide::Attitude);
        }
        let Some((rot, f)) = inputs(roll_pitch, field) else {
            self.pose = None;
            return Err(NoGuide::Field);
        };
        let key = (board.compass, board.step, board.attempt);
        if self.key != Some(key) {
            *self = MagGuide {
                pose: self.pose,
                key: Some(key),
                ..MagGuide::default()
            };
        }
        let mask = &board.mask;
        let pose = self.hold_pose(f);
        self.watch_progress(board);
        let parked = self.parked;
        let open = |z: Zone| !zone_covered(mask, z) && parked & (1 << z.index()) == 0;
        let target = if !Zone::ALL.into_iter().any(open) {
            None
        } else if open(pose) {
            Some(pose)
        } else if let Some(held) = self.target.filter(|t| open(*t)) {
            Some(held)
        } else {
            Zone::ALL.into_iter().filter(|z| open(*z)).min_by(|a, b| {
                let key = |z: &Zone| (z.steps_from(pose), zone_count(mask, *z));
                key(a)
                    .cmp(&key(b))
                    .then(dot(f, b.axis()).total_cmp(&dot(f, a.axis())))
            })
        };
        self.target = target;
        if self.watch.map(|w| w.zone) != target {
            self.watch = target.map(|zone| Watch {
                zone,
                count: zone_count(mask, zone),
                pct: board.completion_pct,
            });
        }
        let movement = match target {
            Some(t) if t == pose => Movement::Spin,
            Some(t) => Movement::Pose(t),
            None if zones_covered(mask) < Zone::ALL.len() => Movement::Steady,
            None => Movement::Wander,
        };
        let world = apply(&rot, f);
        Ok(Guide {
            movement,
            pose,
            target,
            turn: turn(movement, &rot, world),
            vertical: vertical_of(world),
        })
    }

    /// La zona osservata: se ha guadagnato settori riparte da qui; se no e
    /// l'avanzamento della scheda è cresciuto di `STUCK_PCT`, è fatta per ora.
    fn watch_progress(&mut self, board: &Board) {
        let Some(w) = self.watch else {
            return;
        };
        let count = zone_count(&board.mask, w.zone);
        if count > w.count || board.completion_pct < w.pct {
            self.watch = Some(Watch {
                count,
                pct: board.completion_pct,
                ..w
            });
        } else if board.completion_pct - w.pct >= STUCK_PCT {
            self.parked |= 1 << w.zone.index();
            self.watch = None;
        }
    }

    /// La posa per la direzione `f` del campo negli assi del corpo, con
    /// l'isteresi: la posa tenuta resta finché un'altra non la supera di
    /// `POSE_MARGIN`.
    fn hold_pose(&mut self, f: V3) -> Zone {
        let score = |z: Zone| dot(f, z.axis());
        let best = Zone::ALL
            .into_iter()
            .fold(Zone::Level, |b, z| if score(z) > score(b) { z } else { b });
        let pose = match self.pose {
            Some(held) if score(best) - score(held) < POSE_MARGIN => held,
            _ => best,
        };
        self.pose = Some(pose);
        pose
    }
}

/// La rotazione dal corpo al mondo di rollio e beccheggio (radianti), senza
/// rotta: come `drone::Att::from_roll_pitch`, per righe.
fn body_to_world(roll: f64, pitch: f64) -> [V3; 3] {
    let (sr, cr) = roll.sin_cos();
    let (sp, cp) = pitch.sin_cos();
    [
        [cp, sp * sr, sp * cr],
        [0.0, cr, -sr],
        [-sp, cp * sr, cp * cr],
    ]
}

/// `rot · v`.
fn apply(rot: &[V3; 3], v: V3) -> V3 {
    rot.map(|row| dot(row, v))
}

/// La freccia del movimento per l'assetto `rot`, con il campo nel mondo
/// senza rotta `field` (versore).
fn turn(movement: Movement, rot: &[V3; 3], field: V3) -> Option<Turn> {
    const DOWN: V3 = [0.0, 0.0, 1.0];
    match movement {
        Movement::Wander | Movement::Steady => None,
        Movement::Spin => Some(Turn {
            axis: DOWN,
            from: [1.0, 0.0, 0.0],
            angle_deg: SPIN_DEG,
        }),
        Movement::Pose(z) => {
            let a = apply(rot, z.axis());
            let angle = angle_deg(a, field)?;
            if angle < STILL_DEG {
                return None;
            }
            let axis = if angle <= OVER_DEG {
                unit(cross(a, field))?
            } else {
                unit(apply(rot, z.over_axis()))?
            };
            let along = dot(a, axis);
            let from = unit([
                a[0] - along * axis[0],
                a[1] - along * axis[1],
                a[2] - along * axis[2],
            ])?;
            Some(Turn {
                axis,
                from,
                angle_deg: angle,
            })
        }
    }
}

/// Il settore che la sfera indica: lo scoperto della zona `target` (di tutta
/// la sfera senza zona) più vicino alla direzione `field` del campo negli
/// assi del corpo, o al semiasse della zona senza campo. `None` se non ce
/// n'è o non c'è nessuna direzione.
pub fn next_section(mask: &[u8; 10], target: Option<Zone>, field: Option<V3>) -> Option<usize> {
    let dir = field
        .and_then(unit)
        .filter(|d| d.iter().all(|x| x.is_finite()))
        .or(target.map(Zone::axis))?;
    (0..SECTIONS)
        .filter(|&s| !covered(mask, s))
        .filter(|&s| target.is_none_or(|z| zone_of_section(s) == Some(z)))
        .filter_map(|s| Some((s, dot(section_center(s)?, dir))))
        .fold(None, |best: Option<(usize, f64)>, (s, c)| match best {
            Some((_, b)) if c <= b => best,
            _ => Some((s, c)),
        })
        .map(|(s, _)| s)
}

#[cfg(test)]
mod tests {
    use super::super::geodesic::section;
    use super::*;

    const LEVEL: (f64, f64) = (0.0, 0.0);

    fn deg(roll: f64, pitch: f64) -> Option<(f64, f64)> {
        Some((roll.to_radians(), pitch.to_radians()))
    }

    /// La maschera con i settori `s` coperti.
    fn mask_of(s: impl IntoIterator<Item = usize>) -> [u8; 10] {
        let mut m = [0u8; 10];
        for i in s {
            m[i / 8] |= 1 << (i % 8);
        }
        m
    }

    /// La maschera con le zone `zones` tutte coperte.
    fn zones(zones: &[Zone]) -> [u8; 10] {
        mask_of((0..SECTIONS).filter(|s| zone_of_section(*s).is_some_and(|z| zones.contains(&z))))
    }

    /// La scheda al passo 1 con la maschera `mask` e l'avanzamento `pct`.
    fn board(mask: [u8; 10], pct: u8) -> Board {
        Board {
            compass: 0,
            step: 1,
            attempt: 1,
            completion_pct: pct,
            mask,
        }
    }

    /// Il campo del mondo `world` (NED senza rotta) negli assi del corpo con
    /// l'assetto `att`: Rᵀ · world.
    fn body(att: (f64, f64), world: V3) -> V3 {
        let rot = body_to_world(att.0, att.1);
        std::array::from_fn(|j| (0..3).map(|i| rot[i][j] * world[i]).sum())
    }

    /// Il campo con l'inclinazione `dip` (gradi, positiva verso il basso)
    /// verso il nord del mondo senza rotta.
    fn dipping(dip: f64) -> V3 {
        let d = dip.to_radians();
        [d.cos(), 0.0, d.sin()]
    }

    /// La guida con il campo dritto verso terra (inclinazione 90°).
    fn down(g: &mut MagGuide, mask: &[u8; 10], att: Option<(f64, f64)>) -> Option<Guide> {
        let field = att.map(|a| body(a, [0.0, 0.0, 1.0]));
        g.update(&board(*mask, 0), att, field).ok()
    }

    /// I settori che il campo con inclinazione `dip` attraversa in un giro su
    /// se stessi nella posa con il semiasse `a` verso terra.
    fn spin_sections(a: V3, dip: f64) -> Vec<usize> {
        let u = unit(cross(
            a,
            if a[1].abs() < 0.9 {
                [0.0, 1.0, 0.0]
            } else {
                [1.0, 0.0, 0.0]
            },
        ))
        .unwrap();
        let w = cross(a, u);
        let r = (90.0 - dip).to_radians();
        (0..360)
            .filter_map(|k| {
                let t = f64::from(k).to_radians();
                let v: V3 = std::array::from_fn(|i| {
                    r.cos() * a[i] + r.sin() * (t.cos() * u[i] + t.sin() * w[i])
                });
                section(v)
            })
            .collect()
    }

    fn close(a: V3, b: V3) -> bool {
        (0..3).all(|i| (a[i] - b[i]).abs() < 1e-9)
    }

    #[test]
    fn six_zones_of_twelve_and_eight_diagonals() {
        for z in Zone::ALL {
            let n = (0..SECTIONS)
                .filter(|s| zone_of_section(*s) == Some(z))
                .count();
            assert_eq!(n, ZONE_SECTIONS, "{z:?}");
            assert_eq!(z.opposite().opposite(), z);
            assert!(close(z.opposite().axis(), z.axis().map(|x| -x)), "{z:?}");
        }
        let none = (0..SECTIONS)
            .filter(|s| zone_of_section(*s).is_none())
            .count();
        assert_eq!(none, 8);
        assert_eq!(zone_of_section(SECTIONS), None);
        for s in 0..SECTIONS {
            if let (Some(z), Some(c)) = (zone_of_section(s), section_center(s)) {
                assert!(dot(c, z.axis()) > 0.7, "settore {s} in {z:?}");
            }
        }
    }

    /// Le parole delle zone e le frasi dei movimenti: corte, diverse, senza
    /// spazi doppi; il fianco è detto del drone.
    #[test]
    fn words_and_sentences_are_short_and_distinct() {
        let verticals = [Vertical::Down, Vertical::Up, Vertical::Across];
        for v in verticals.map(Some).into_iter().chain([None]) {
            let words: Vec<&str> = Zone::ALL.iter().map(|z| z.word(v)).collect();
            for (i, a) in words.iter().enumerate() {
                assert!(!a.is_empty() && a.chars().count() <= 16, "«{a}»");
                assert!(!words[i + 1..].contains(a), "«{a}» due volte");
            }
        }
        let mut sentences: Vec<&str> = Zone::ALL
            .iter()
            .map(|z| Movement::Pose(*z).sentence(Vertical::Down))
            .collect();
        sentences.extend(
            [Movement::Spin, Movement::Steady, Movement::Wander]
                .map(|m| m.sentence(Vertical::Down)),
        );
        sentences.push(Movement::Pose(Zone::Level).sentence(Vertical::Across));
        sentences.extend([NoGuide::Attitude.sentence(), NoGuide::Field.sentence()]);
        for (i, a) in sentences.iter().enumerate() {
            assert!(!a.is_empty() && a.chars().count() <= 56, "«{a}»");
            assert!(!a.contains("  "), "«{a}»");
            assert!(!sentences[i + 1..].contains(a), "«{a}» due volte");
        }
        assert_eq!(
            Movement::Pose(Zone::NoseDown).sentence(Vertical::Down),
            "Abbassa il muso verso terra"
        );
        assert_eq!(
            Movement::Pose(Zone::RightDown).sentence(Vertical::Down),
            "Gira il drone sul suo fianco destro"
        );
        assert_eq!(
            Movement::Pose(Zone::LeftDown).sentence(Vertical::Down),
            "Gira il drone sul suo fianco sinistro"
        );
    }

    /// Un giro su se stessi in ogni posa, con l'inclinazione del finto (60°),
    /// copre la sua zona e nessun'altra.
    #[test]
    fn a_spin_in_each_pose_covers_its_zone() {
        for z in Zone::ALL {
            let mask = mask_of(spin_sections(z.axis(), 60.0));
            assert!(zone_covered(&mask, z), "{z:?}: {}", zone_count(&mask, z));
            assert_eq!(zones_covered(&mask), 1, "{z:?}");
        }
    }

    #[test]
    fn a_zone_is_covered_from_half_its_sections() {
        let of = |n: usize| {
            mask_of(
                (0..SECTIONS)
                    .filter(|s| zone_of_section(*s) == Some(Zone::Upside))
                    .take(n),
            )
        };
        assert_eq!(zone_count(&of(5), Zone::Upside), 5);
        assert!(!zone_covered(&of(5), Zone::Upside));
        assert!(zone_covered(&of(6), Zone::Upside));
        assert_eq!(zones_covered(&of(6)), 1);
    }

    /// Con il campo verso terra la posa è il semiasse del corpo verso il
    /// basso.
    #[test]
    fn with_the_field_down_the_pose_is_the_body_axis_pointing_down() {
        let cases = [
            (deg(0.0, 0.0), Zone::Level),
            (deg(0.0, -80.0), Zone::NoseDown),
            (deg(0.0, 80.0), Zone::NoseUp),
            (deg(80.0, 0.0), Zone::RightDown),
            (deg(-80.0, 0.0), Zone::LeftDown),
            (deg(180.0, 0.0), Zone::Upside),
        ];
        for (att, want) in cases {
            let got = down(&mut MagGuide::default(), &[0; 10], att).map(|g| g.pose);
            assert_eq!(got, Some(want), "{att:?}");
        }
    }

    /// La posa è la zona in cui cade il campo misurato, non quella del
    /// semiasse verso terra: nell'emisfero sud (inclinazione −60°) il drone in
    /// piano ha il campo verso il dorso; vicino all'equatore verso il muso.
    #[test]
    fn the_pose_is_the_zone_of_the_measured_field() {
        let south = dipping(-60.0);
        let g = MagGuide::default()
            .update(&board([0; 10], 0), Some(LEVEL), Some(body(LEVEL, south)))
            .unwrap();
        assert_eq!(g.pose, Zone::Upside);
        assert_eq!(g.movement, Movement::Spin);
        assert_eq!(g.vertical, Vertical::Up);
        let flat = dipping(0.0);
        let g = MagGuide::default()
            .update(&board([0; 10], 0), Some(LEVEL), Some(body(LEVEL, flat)))
            .unwrap();
        assert_eq!(g.pose, Zone::NoseDown);
        assert_eq!(g.vertical, Vertical::Across);
        // Il campo in mG, come lo manda RAW_IMU: conta solo la direzione.
        let g = MagGuide::default()
            .update(
                &board([0; 10], 0),
                Some(LEVEL),
                Some(body(LEVEL, south).map(|x| x * 480.0)),
            )
            .unwrap();
        assert_eq!(g.pose, Zone::Upside);
    }

    /// Nell'emisfero sud il giro in piano copre il dorso; poi la frase è
    /// quella della zona opposta («alza il muso», non «abbassa») e la freccia
    /// porta il muso verso il cielo, lungo il campo.
    #[test]
    fn in_the_south_the_words_are_turned_over() {
        let south = dipping(-60.0);
        for z in Zone::ALL {
            let mask = mask_of(spin_sections(z.axis(), 60.0));
            assert!(zone_covered(&mask, z), "{z:?}");
        }
        let mask = zones(&[Zone::Upside]);
        let g = MagGuide::default()
            .update(&board(mask, 20), Some(LEVEL), Some(body(LEVEL, south)))
            .unwrap();
        assert_eq!(g.movement, Movement::Pose(Zone::NoseDown));
        assert_eq!(g.sentence(), "Alza il muso verso il cielo");
        let t = g.turn.unwrap();
        // Intorno a +Y: il muso sale (z negativo in NED).
        assert!(t.axis[1] > 0.99, "{t:?}");
        assert!(close(t.from, [1.0, 0.0, 0.0]), "{t:?}");
        assert!((t.angle_deg - 60.0).abs() < 1e-9, "{t:?}");
        // Le parole delle zone seguono il verso.
        assert_eq!(Zone::NoseDown.word(Some(Vertical::Up)), "Muso su");
        assert_eq!(Zone::Upside.word(Some(Vertical::Up)), "In piano");
        assert_eq!(
            vertical(Some(LEVEL), Some(body(LEVEL, south))),
            Some(Vertical::Up)
        );
    }

    /// Con il campo quasi orizzontale la frase è neutra e la freccia porta
    /// il semiasse lungo il campo.
    #[test]
    fn near_the_equator_the_sentence_is_neutral() {
        let flat = dipping(0.0);
        let mask = zones(&[Zone::NoseDown]);
        let g = MagGuide::default()
            .update(&board(mask, 20), Some(LEVEL), Some(body(LEVEL, flat)))
            .unwrap();
        assert_eq!(g.movement, Movement::Pose(Zone::Level));
        assert_eq!(g.sentence(), "Segui la freccia");
        let t = g.turn.unwrap();
        assert!(close(t.axis, [0.0, 1.0, 0.0]), "{t:?}");
        assert!(close(t.from, [0.0, 0.0, 1.0]), "{t:?}");
        assert!((t.angle_deg - 90.0).abs() < 1e-9, "{t:?}");
        assert_eq!(Zone::Level.word(Some(Vertical::Across)), "Pancia");
        assert_eq!(Zone::Level.word(None), "Pancia");
    }

    /// Nella posa di una zona scoperta: un giro su te stesso, intorno alla
    /// verticale.
    #[test]
    fn an_open_pose_asks_for_a_spin() {
        let g = down(&mut MagGuide::default(), &[0; 10], Some(LEVEL)).unwrap();
        assert_eq!(g.movement, Movement::Spin);
        assert_eq!(g.target, Some(Zone::Level));
        assert_eq!(g.target_axis(), Some([0.0, 0.0, 1.0]));
        let turn = g.turn.unwrap();
        assert!(close(turn.axis, [0.0, 0.0, 1.0]), "{turn:?}");
        assert!((turn.angle_deg - SPIN_DEG).abs() < 1e-9);
        assert!(dot(turn.axis, turn.from).abs() < 1e-9);
    }

    /// Dalla posa coperta: una faccia accanto, non quella opposta; a parità
    /// quella verso cui il campo pende, poi l'ordine delle zone.
    #[test]
    fn a_covered_pose_points_to_the_next_face() {
        let mask = zones(&[Zone::Level]);
        let next = |att| down(&mut MagGuide::default(), &mask, att).unwrap().movement;
        assert_eq!(next(Some(LEVEL)), Movement::Pose(Zone::NoseDown));
        assert_eq!(next(deg(10.0, 0.0)), Movement::Pose(Zone::RightDown));
        assert_eq!(next(deg(0.0, 10.0)), Movement::Pose(Zone::NoseUp));
        let all_but_up = zones(&[
            Zone::Level,
            Zone::NoseDown,
            Zone::RightDown,
            Zone::NoseUp,
            Zone::LeftDown,
        ]);
        let g = down(&mut MagGuide::default(), &all_but_up, Some(LEVEL)).unwrap();
        assert_eq!(g.movement, Movement::Pose(Zone::Upside));
    }

    /// A parità di distanza vince la zona più scoperta.
    #[test]
    fn the_larger_open_region_wins() {
        let nose: Vec<usize> = (0..SECTIONS)
            .filter(|s| zone_of_section(*s) == Some(Zone::NoseDown))
            .take(5)
            .collect();
        let mut mask = zones(&[Zone::Level]);
        for s in nose {
            mask[s / 8] |= 1 << (s % 8);
        }
        let g = down(&mut MagGuide::default(), &mask, Some(LEVEL)).unwrap();
        assert_eq!(g.movement, Movement::Pose(Zone::RightDown));
    }

    /// La zona scelta resta finché è scoperta, anche se il drone pende verso
    /// un'altra; coperta, si passa alla prossima.
    #[test]
    fn the_chosen_zone_holds_until_covered() {
        let mut guide = MagGuide::default();
        let mask = zones(&[Zone::Level]);
        let first = down(&mut guide, &mask, Some(LEVEL)).unwrap();
        assert_eq!(first.movement, Movement::Pose(Zone::NoseDown));
        for roll in [10.0, -10.0, 15.0, 0.0, 20.0] {
            let g = down(&mut guide, &mask, deg(roll, 0.0)).unwrap();
            assert_eq!(g.movement, Movement::Pose(Zone::NoseDown), "rollio {roll}");
        }
        let mask = zones(&[Zone::Level, Zone::NoseDown]);
        let g = down(&mut guide, &mask, deg(20.0, 0.0)).unwrap();
        assert_eq!(g.movement, Movement::Pose(Zone::RightDown));
    }

    /// A cavallo di due pose la posa (e la frase) non salta: cambia solo
    /// oltre il margine.
    #[test]
    fn the_pose_does_not_flicker_on_a_border() {
        let mut guide = MagGuide::default();
        let mask = [0u8; 10];
        let pose = |g: &mut MagGuide, att| down(g, &mask, att).unwrap().pose;
        assert_eq!(pose(&mut guide, Some(LEVEL)), Zone::Level);
        for pitch in [-44.0, -46.0, -44.0, -50.0, -46.0] {
            let g = down(&mut guide, &mask, deg(0.0, pitch)).unwrap();
            assert_eq!(g.pose, Zone::Level, "beccheggio {pitch}");
            assert_eq!(g.movement, Movement::Spin);
        }
        assert_eq!(pose(&mut guide, deg(0.0, -56.0)), Zone::NoseDown);
        for pitch in [-46.0, -44.0, -40.0] {
            assert_eq!(pose(&mut guide, deg(0.0, pitch)), Zone::NoseDown, "{pitch}");
        }
        assert_eq!(pose(&mut guide, deg(0.0, -34.0)), Zone::Level);
    }

    #[test]
    fn the_same_input_gives_the_same_guide() {
        let mask = zones(&[Zone::Level, Zone::RightDown]);
        for att in [LEVEL, (0.3, -0.7), (2.9, 0.1), (-1.2, 1.4)] {
            for world in [dipping(60.0), dipping(-60.0), dipping(5.0)] {
                let mut guide = MagGuide::default();
                let field = Some(body(att, world));
                let first = guide.update(&board(mask, 30), Some(att), field);
                let kept = guide;
                for _ in 0..3 {
                    let again = guide.update(&board(mask, 30), Some(att), field);
                    assert_eq!(again, first, "{att:?}");
                }
                assert_eq!(guide, kept);
            }
        }
    }

    /// Senza assetto o senza campo (o non finiti, o il campo nullo) niente
    /// guida, con il motivo, e la posa si dimentica: al ritorno è quella
    /// vera, senza l'isteresi di prima.
    #[test]
    fn no_attitude_or_no_field_no_guide() {
        let mut guide = MagGuide::default();
        let mask = [0u8; 10];
        let b = board(mask, 0);
        let field = Some(body(LEVEL, dipping(60.0)));
        assert_eq!(
            down(&mut guide, &mask, deg(0.0, -56.0)).unwrap().pose,
            Zone::NoseDown
        );
        assert_eq!(guide.update(&b, None, field), Err(NoGuide::Attitude));
        assert_eq!(
            guide.update(&b, Some((f64::NAN, 0.0)), field),
            Err(NoGuide::Attitude)
        );
        assert_eq!(guide.update(&b, None, None), Err(NoGuide::Attitude));
        assert_eq!(
            down(&mut guide, &mask, deg(0.0, -40.0)).unwrap().pose,
            Zone::Level
        );
        assert_eq!(
            down(&mut guide, &mask, deg(0.0, -56.0)).unwrap().pose,
            Zone::NoseDown
        );
        for missing in [None, Some([0.0; 3]), Some([f64::NAN, 0.0, 1.0])] {
            assert_eq!(
                guide.update(&b, Some(LEVEL), missing),
                Err(NoGuide::Field),
                "{missing:?}"
            );
        }
        assert_eq!(
            down(&mut guide, &mask, deg(0.0, -40.0)).unwrap().pose,
            Zone::Level
        );
        assert_eq!(vertical(Some(LEVEL), None), None);
        assert_eq!(vertical(None, field), None);
        assert_eq!(
            NoGuide::Field.sentence(),
            "— Campo magnetico non disponibile: RAW_IMU non arriva"
        );
    }

    #[test]
    fn all_zones_covered_no_pose_and_no_arrow() {
        let g = down(&mut MagGuide::default(), &zones(&Zone::ALL), Some(LEVEL)).unwrap();
        assert_eq!(g.movement, Movement::Wander);
        assert_eq!(g.target, None);
        assert_eq!(g.turn, None);
    }

    /// Con l'inclinazione di 70° il giro in piano tocca solo i settori più
    /// interni della zona, e con i campioni scartati dalla scheda (distanza
    /// minima) la zona resta sotto 6: quando l'avanzamento della scheda
    /// cresce di `STUCK_PCT` senza che la zona guadagni settori, la guida
    /// passa a un'altra zona invece di ripetere il giro per sempre.
    #[test]
    fn a_zone_that_cannot_fill_lets_the_guide_move_on() {
        let mut ring: Vec<usize> = spin_sections(Zone::Level.axis(), 70.0)
            .into_iter()
            .filter(|s| zone_of_section(*s) == Some(Zone::Level))
            .collect();
        ring.sort_unstable();
        ring.dedup();
        assert!(ring.len() <= 8, "{ring:?}");
        let mask = mask_of(ring.into_iter().take(ZONE_DONE - 1));
        assert!(!zone_covered(&mask, Zone::Level));
        let field = Some(body(LEVEL, dipping(70.0)));
        let mut guide = MagGuide::default();
        let mut seen = Vec::new();
        for pct in 0..=30 {
            let g = guide.update(&board(mask, pct), Some(LEVEL), field).unwrap();
            seen.push((pct, g.movement));
        }
        assert_eq!(seen[STUCK_PCT as usize - 1].1, Movement::Spin, "{seen:?}");
        let (_, last) = seen[seen.len() - 1];
        assert!(
            matches!(last, Movement::Pose(z) if z != Zone::Level),
            "{seen:?}"
        );
        // Un settore guadagnato fa ripartire l'orologio della zona.
        let mut guide = MagGuide::default();
        let gained = |n: usize| {
            mask_of(
                (0..SECTIONS)
                    .filter(|s| zone_of_section(*s) == Some(Zone::Level))
                    .take(n),
            )
        };
        for (pct, n) in [(0, 1), (8, 2), (16, 3), (24, 3)] {
            let g = guide
                .update(&board(gained(n), pct), Some(LEVEL), field)
                .unwrap();
            assert_eq!(g.movement, Movement::Spin, "{pct}");
        }
        let g = guide
            .update(&board(gained(3), 26), Some(LEVEL), field)
            .unwrap();
        assert_ne!(g.movement, Movement::Spin);
    }

    /// Finite le zone utili, la guida dice di continuare con calma; al passo
    /// 2 la memoria si azzera e la zona torna buona.
    #[test]
    fn with_every_open_zone_stuck_the_guide_says_keep_turning() {
        let mask = [0u8; 10];
        let field = Some(body(LEVEL, dipping(60.0)));
        let mut guide = MagGuide::default();
        let mut last = None;
        for pct in 0..=100 {
            last = Some(guide.update(&board(mask, pct), Some(LEVEL), field).unwrap());
        }
        let g = last.unwrap();
        assert_eq!(g.movement, Movement::Steady);
        assert_eq!(g.turn, None);
        assert_eq!(
            g.sentence(),
            "Continua a girare con calma: la scheda sta raccogliendo"
        );
        let two = Board {
            step: 2,
            ..board(mask, 100)
        };
        let g = guide.update(&two, Some(LEVEL), field).unwrap();
        assert_eq!(g.movement, Movement::Spin);
    }

    /// La freccia porta il semiasse della zona scelta lungo il campo: dal
    /// piano al muso giù gira di 90° intorno a −Y, partendo dal muso.
    #[test]
    fn the_arrow_takes_the_axis_along_the_field() {
        let g = down(
            &mut MagGuide::default(),
            &zones(&[Zone::Level]),
            Some(LEVEL),
        )
        .unwrap();
        let t = g.turn.unwrap();
        assert!(close(t.axis, [0.0, -1.0, 0.0]), "{t:?}");
        assert!(close(t.from, [1.0, 0.0, 0.0]), "{t:?}");
        assert!((t.angle_deg - 90.0).abs() < 1e-9);
        // Con l'inclinazione di 60° verso nord: il muso scende di 60°.
        let field = Some(body(LEVEL, dipping(60.0)));
        let t = MagGuide::default()
            .update(&board(zones(&[Zone::Level]), 20), Some(LEVEL), field)
            .unwrap()
            .turn
            .unwrap();
        assert!((t.angle_deg - 60.0).abs() < 1e-9, "{t:?}");
        // Dal muso giù coperto e con tutto il resto coperto tranne il muso su:
        // quasi 180°, intorno al fianco (asse fisso Y del corpo).
        let mask = zones(&[
            Zone::Level,
            Zone::NoseDown,
            Zone::RightDown,
            Zone::LeftDown,
            Zone::Upside,
        ]);
        let g = down(&mut MagGuide::default(), &mask, deg(0.0, -90.0)).unwrap();
        assert_eq!(g.movement, Movement::Pose(Zone::NoseUp));
        let t = g.turn.unwrap();
        assert!(t.angle_deg > OVER_DEG, "{t:?}");
        assert!(t.axis[1].abs() > 0.99, "{t:?}");
        assert!(dot(t.axis, t.from).abs() < 1e-9, "{t:?}");
        // Sottosopra dal piano: si rovescia sul fianco, intorno al muso.
        let all_but_upside = zones(&[
            Zone::Level,
            Zone::NoseDown,
            Zone::RightDown,
            Zone::NoseUp,
            Zone::LeftDown,
        ]);
        let t = down(&mut MagGuide::default(), &all_but_upside, Some(LEVEL))
            .and_then(|g| g.turn)
            .unwrap();
        assert!(close(t.axis, [1.0, 0.0, 0.0]), "{t:?}");
        assert!(close(t.from, [0.0, 0.0, -1.0]), "{t:?}");
    }

    /// Il settore della sfera: lo scoperto della zona scelta più vicino al
    /// campo; senza campo il più vicino al semiasse della zona.
    #[test]
    fn the_sphere_points_inside_the_chosen_zone() {
        let mask = zones(&[Zone::Level]);
        let field = [0.5, 0.0, 0.866];
        let s = next_section(&mask, Some(Zone::NoseDown), Some(field)).unwrap();
        assert_eq!(zone_of_section(s), Some(Zone::NoseDown));
        let s = next_section(&mask, Some(Zone::NoseDown), None).unwrap();
        assert_eq!(zone_of_section(s), Some(Zone::NoseDown));
        let best = (0..SECTIONS)
            .filter(|i| zone_of_section(*i) == Some(Zone::NoseDown))
            .map(|i| dot(section_center(i).unwrap(), [1.0, 0.0, 0.0]))
            .fold(f64::MIN, f64::max);
        assert!((dot(section_center(s).unwrap(), [1.0, 0.0, 0.0]) - best).abs() < 1e-12);
        // Senza zona: lo scoperto più vicino al campo, ovunque sia.
        let s = next_section(&zones(&Zone::ALL), None, Some([1.0, 1.0, 1.0])).unwrap();
        assert_eq!(zone_of_section(s), None);
        assert_eq!(next_section(&[0xFF; 10], None, Some(field)), None);
        assert_eq!(next_section(&mask, None, None), None);
    }
}
