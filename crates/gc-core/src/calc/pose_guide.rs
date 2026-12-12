//! La guida verso la posa: dalla gravità misurata adesso e dalla posa da
//! raggiungere, quanto manca (angolo), intorno a quale asse del corpo si gira
//! e la frase che lo dice. Solo gravità: la rotta non c'entra con una posa
//! degli accelerometri, e la guida non ne parla mai.

use super::pose::{limit_deg, AccelPose, Tolerances};
use super::{angle_deg, cross, unit, V3};

/// Oltre questo angolo dalla posa (gradi) la frase dice la posa intera da
/// raggiungere («Gira il drone sul fianco sinistro»); fino a qui dice la
/// parte del drone da abbassare (scelta della procedura: entro 45° la posa
/// si riconosce già, e la correzione è una sola).
pub const COARSE_DEG: f64 = 45.0;

/// Una parte del drone, da abbassare per avvicinarsi alla posa.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BodyPart {
    /// Il muso (+X del corpo).
    Nose,
    /// La coda (−X).
    Tail,
    /// Il fianco destro (+Y).
    Right,
    /// Il fianco sinistro (−Y).
    Left,
    /// La pancia (+Z, verso le zampe).
    Belly,
    /// Il dorso (−Z, il lato delle eliche).
    Top,
}

impl BodyPart {
    /// La parte del corpo verso cui punta il verso `axis` (0, 1, 2 = X, Y, Z)
    /// con il segno `positive`.
    fn along(axis: usize, positive: bool) -> BodyPart {
        match (axis, positive) {
            (0, true) => BodyPart::Nose,
            (0, false) => BodyPart::Tail,
            (1, true) => BodyPart::Right,
            (1, false) => BodyPart::Left,
            (_, true) => BodyPart::Belly,
            (_, false) => BodyPart::Top,
        }
    }
}

/// Che cosa dice la frase della guida.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GuideKey {
    /// Nessuna gravità misurata (dati degli accelerometri che non arrivano o scaduti,
    /// vettore nullo): niente fantasma, la frase lo dice.
    NoAttitude,
    /// Dentro la soglia della posa (`pose::limit_deg`, la stessa della
    /// conferma).
    InPosition,
    /// Lontano (oltre `COARSE_DEG`): la posa intera da raggiungere.
    TurnTo(AccelPose),
    /// Vicino ma fuori soglia: la parte del drone da abbassare ancora.
    Lower(BodyPart),
}

impl GuideKey {
    /// La frase, in italiano, del tu, corta.
    pub fn sentence(self) -> &'static str {
        match self {
            GuideKey::NoAttitude => "Mancano i dati degli accelerometri",
            GuideKey::InPosition => "In posizione: tienilo fermo",
            GuideKey::TurnTo(pose) => match pose {
                AccelPose::Level => "Rimetti il drone in piano, sulle zampe",
                AccelPose::LeftDown => "Gira il drone sul fianco sinistro",
                AccelPose::RightDown => "Gira il drone sul fianco destro",
                AccelPose::NoseDown => "Gira il drone a muso giù",
                AccelPose::NoseUp => "Gira il drone a muso su",
                AccelPose::Back => "Capovolgi il drone a pancia in su",
            },
            GuideKey::Lower(part) => match part {
                BodyPart::Nose => "Abbassa ancora il muso",
                BodyPart::Tail => "Abbassa ancora la coda",
                BodyPart::Right => "Abbassa ancora il fianco destro",
                BodyPart::Left => "Abbassa ancora il fianco sinistro",
                BodyPart::Belly => "Abbassa ancora la pancia",
                BodyPart::Top => "Abbassa ancora il dorso",
            },
        }
    }

    /// Ogni frase che la guida può dire, per misurare il posto che serve.
    pub fn all() -> Vec<GuideKey> {
        let parts = [
            BodyPart::Nose,
            BodyPart::Tail,
            BodyPart::Right,
            BodyPart::Left,
            BodyPart::Belly,
            BodyPart::Top,
        ];
        [GuideKey::NoAttitude, GuideKey::InPosition]
            .into_iter()
            .chain(AccelPose::ALL.into_iter().map(GuideKey::TurnTo))
            .chain(parts.into_iter().map(GuideKey::Lower))
            .collect()
    }
}

/// La guida verso la posa.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PoseGuide {
    /// L'angolo che manca, in gradi da 0 a 180: lo stesso `angle_deg` del
    /// verdetto (`ImuCheck::angle_deg`); `None` senza gravità misurata.
    pub angle_deg: Option<f64>,
    /// L'asse della rotazione più breve che porta la gravità misurata su
    /// quella attesa, versore nel riferimento del corpo (X avanti, Y destra,
    /// Z giù). Sempre perpendicolare alla gravità attesa: nessuna rotazione
    /// intorno alla verticale. `None` senza gravità, in posa esatta o agli
    /// opposti (asse non definito).
    pub axis: Option<V3>,
    pub key: GuideKey,
}

/// La guida dalla accelerazione misurata `acc_mg` (accelerometro fermo, mG,
/// riferimento del corpo: in piano (0, 0, −1000)) verso `pose`, con la soglia
/// della conferma (`limit_deg(pose, tol)`). «In posizione» vuol dire
/// esattamente `angle_deg ≤ limit`, come `ImuCheck::angle_ok`.
pub fn pose_guide(acc_mg: Option<V3>, pose: AccelPose, tol: &Tolerances) -> PoseGuide {
    let expected = pose.expected_mg();
    let Some(angle) = acc_mg.and_then(|a| angle_deg(a, expected)) else {
        return PoseGuide {
            angle_deg: None,
            axis: None,
            key: GuideKey::NoAttitude,
        };
    };
    // La gravità è l'opposto di quello che misura l'accelerometro fermo: giù
    // adesso e giù nella posa, nel riferimento del corpo.
    let down_now = acc_mg.and_then(unit).map(|u| u.map(|c| -c));
    let down_goal = unit(expected).map(|u| u.map(|c| -c));
    let axis = down_now
        .zip(down_goal)
        .and_then(|(now, goal)| unit(cross(now, goal)));
    let key = if angle <= limit_deg(pose, tol) {
        GuideKey::InPosition
    } else if angle > COARSE_DEG {
        GuideKey::TurnTo(pose)
    } else {
        // La direzione in cui il «giù» deve spostarsi, nel corpo: la parte del
        // drone che sta da quel lato è quella da abbassare. L'asse della posa
        // (dove il giù deve arrivare) non conta: lì il giù c'è già quasi.
        match down_now.zip(down_goal) {
            Some((now, goal)) => {
                let delta = [goal[0] - now[0], goal[1] - now[1], goal[2] - now[2]];
                let along = (0..3)
                    .max_by(|a, b| goal[*a].abs().total_cmp(&goal[*b].abs()))
                    .unwrap_or(2);
                let main = (0..3)
                    .filter(|i| *i != along)
                    .max_by(|a, b| delta[*a].abs().total_cmp(&delta[*b].abs()))
                    .unwrap_or(0);
                GuideKey::Lower(BodyPart::along(main, delta[main] > 0.0))
            }
            None => GuideKey::TurnTo(pose),
        }
    };
    PoseGuide {
        angle_deg: Some(angle),
        axis,
        key,
    }
}

#[cfg(test)]
mod tests {
    use super::super::dot;
    use super::super::pose::{ImuSample, PoseMonitor, PROCEDURE};
    use super::*;

    /// 1000 mG lungo `base` inclinato di `deg` gradi verso `toward`
    /// (perpendicolare a `base`).
    fn tilted(base: V3, toward: V3, deg: f64) -> V3 {
        let (s, c) = deg.to_radians().sin_cos();
        std::array::from_fn(|i| 1000.0 * (base[i] * c + toward[i] * s))
    }

    /// La misura dell'accelerometro con il drone nella posa `pose` e poi
    /// inclinato di `deg` gradi in modo che la parte `part` scenda.
    fn lowered(pose: AccelPose, part: [f64; 3], deg: f64) -> V3 {
        // L'accelerometro misura l'opposto della gravità: se il giù va verso
        // `part`, la misura va verso −`part`.
        let e = pose.expected_mg().map(|c| c / 1000.0);
        tilted(e, part.map(|c| -c), deg)
    }

    #[test]
    fn no_gravity_no_guide() {
        for pose in AccelPose::ALL {
            for acc in [None, Some([0.0; 3])] {
                let g = pose_guide(acc, pose, &PROCEDURE);
                assert_eq!(g.key, GuideKey::NoAttitude, "{pose:?} {acc:?}");
                assert_eq!(g.angle_deg, None);
                assert_eq!(g.axis, None);
            }
        }
    }

    #[test]
    fn in_the_pose_it_says_hold_it() {
        for pose in AccelPose::ALL {
            let g = pose_guide(Some(pose.expected_mg()), pose, &PROCEDURE);
            assert_eq!(g.key, GuideKey::InPosition, "{pose:?}");
            assert_eq!(g.angle_deg, Some(0.0));
            assert_eq!(g.key.sentence(), "In posizione: tienilo fermo");
        }
    }

    /// Lontano dalla posa la frase dice la posa intera; ogni posa partendo
    /// da ognuna delle altre (90° o 180°).
    #[test]
    fn far_away_it_names_the_whole_pose() {
        for goal in AccelPose::ALL {
            for from in AccelPose::ALL.into_iter().filter(|p| *p != goal) {
                let g = pose_guide(Some(from.expected_mg()), goal, &PROCEDURE);
                assert_eq!(g.key, GuideKey::TurnTo(goal), "{from:?} → {goal:?}");
            }
        }
        let say = |pose| GuideKey::TurnTo(pose).sentence();
        assert_eq!(
            say(AccelPose::LeftDown),
            "Gira il drone sul fianco sinistro"
        );
        assert_eq!(say(AccelPose::NoseDown), "Gira il drone a muso giù");
        assert_eq!(say(AccelPose::Back), "Capovolgi il drone a pancia in su");
    }

    /// Vicino alla posa la frase dice la parte da abbassare: in piano con il
    /// muso alzato di 20° («Ancora 20° di muso in giù») dice il muso, con il
    /// fianco destro alzato dice il destro, e così in ogni posa per ogni
    /// parte perpendicolare al suo giù.
    #[test]
    fn near_the_pose_it_names_the_part_to_lower() {
        let parts: [(V3, BodyPart); 6] = [
            ([1.0, 0.0, 0.0], BodyPart::Nose),
            ([-1.0, 0.0, 0.0], BodyPart::Tail),
            ([0.0, 1.0, 0.0], BodyPart::Right),
            ([0.0, -1.0, 0.0], BodyPart::Left),
            ([0.0, 0.0, 1.0], BodyPart::Belly),
            ([0.0, 0.0, -1.0], BodyPart::Top),
        ];
        for pose in AccelPose::ALL {
            let down = pose.expected_mg().map(|c| -c / 1000.0);
            for (dir, part) in parts {
                if dot(dir, down).abs() > 0.5 {
                    continue;
                }
                // Il drone è inclinato di 20° dalla parte opposta: per tornare
                // si abbassa `part`.
                let acc = lowered(pose, dir.map(|c| -c), 20.0);
                let g = pose_guide(Some(acc), pose, &PROCEDURE);
                assert_eq!(g.key, GuideKey::Lower(part), "{pose:?} {part:?}");
                let angle = g.angle_deg.unwrap_or(f64::NAN);
                assert!((angle - 20.0).abs() < 1e-9, "{pose:?} {part:?}: {angle}");
            }
        }
        let level_nose_up = lowered(AccelPose::Level, [-1.0, 0.0, 0.0], 20.0);
        let g = pose_guide(Some(level_nose_up), AccelPose::Level, &PROCEDURE);
        assert_eq!(g.key.sentence(), "Abbassa ancora il muso");
    }

    /// L'asse è sempre perpendicolare alla gravità attesa e a quella misurata:
    /// la guida non chiede mai di girare intorno alla verticale (la rotta).
    #[test]
    fn the_axis_never_turns_the_heading() {
        for pose in AccelPose::ALL {
            let e = pose.expected_mg();
            for deg in [3.0, 20.0, 44.0, 70.0, 120.0] {
                for toward in [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]] {
                    let eu = e.map(|c| c / 1000.0);
                    if dot(toward, eu).abs() > 0.5 {
                        continue;
                    }
                    let acc = tilted(eu, toward, deg);
                    let g = pose_guide(Some(acc), pose, &PROCEDURE);
                    let axis = g.axis.unwrap_or([f64::NAN; 3]);
                    assert!(dot(axis, eu).abs() < 1e-9, "{pose:?} {deg}: {axis:?}");
                    assert!(dot(axis, acc).abs() < 1e-6, "{pose:?} {deg}: {axis:?}");
                }
            }
        }
    }

    /// «In posizione» esattamente quando il verdetto dice l'angolo dentro la
    /// soglia (`ImuCheck::angle_ok`): una sola soglia, provata intorno al
    /// limite di ogni posa con la stessa misura data al monitor.
    #[test]
    fn in_position_is_exactly_the_verdict_angle_check() {
        for pose in AccelPose::ALL {
            let limit = limit_deg(pose, &PROCEDURE);
            let e = pose.expected_mg().map(|c| c / 1000.0);
            let toward = if e[0].abs() > 0.5 {
                [0.0, 0.0, 1.0]
            } else {
                [1.0, 0.0, 0.0]
            };
            for deg in [
                0.0,
                limit - 0.2,
                limit - 1e-6,
                limit + 1e-6,
                limit + 0.2,
                30.0,
            ] {
                let acc = tilted(e, toward, deg);
                let mut m = PoseMonitor::new();
                let mut at_ms = 0;
                while at_ms <= 1400 {
                    for imu in 0..2 {
                        let _ = m.push(
                            imu,
                            ImuSample {
                                at_ms,
                                acc_mg: acc,
                                gyro_rad_s: [0.0; 3],
                            },
                        );
                    }
                    at_ms += 40;
                }
                let v = m.verdict(pose, &[], true, &PROCEDURE);
                let g = pose_guide(v.imu[0].mean_mg, pose, &PROCEDURE);
                assert_eq!(
                    g.key == GuideKey::InPosition,
                    v.imu[0].angle_ok,
                    "{pose:?} {deg}°"
                );
                assert_eq!(g.angle_deg, v.imu[0].angle_deg, "{pose:?} {deg}°");
            }
        }
    }

    /// Le frasi sono tutte diverse, e nessuna parla di rotta.
    #[test]
    fn every_sentence_is_its_own() {
        let all = GuideKey::all();
        assert_eq!(all.len(), 14);
        for (i, a) in all.iter().enumerate() {
            let s = a.sentence();
            assert!(!s.to_lowercase().contains("rotta") && !s.contains("imbard"));
            for b in &all[i + 1..] {
                assert_ne!(s, b.sentence(), "{a:?} {b:?}");
            }
        }
    }
}
