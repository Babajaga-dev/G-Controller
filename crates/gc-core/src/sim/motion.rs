//! Il movimento del drone finto: assetto e velocità angolari in funzione del
//! tempo, da cui la telemetria ricava accelerometri, giroscopi, campo
//! magnetico e ATTITUDE.

use std::f64::consts::{PI, TAU};

use super::telemetry::Pose;
use crate::calc::pose::AccelPose;

/// Come si muove il drone finto.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SimMotion {
    /// Fermo nell'assetto dato, in gradi, senza velocità angolari.
    Still {
        roll_deg: f64,
        pitch_deg: f64,
        yaw_deg: f64,
    },
    /// Rotazione continua che porta ogni semiasse del corpo verso il basso;
    /// `speed` moltiplica il tempo (1 = la velocità di riferimento).
    Tumble { speed: f64 },
}

impl Default for SimMotion {
    /// Il moto di fabbrica del simulatore: il drone sta fermo a terra, in piano e
    /// con la prua a 212° (-148°), senza velocità angolari. Disarmato, armato al
    /// minimo o atterrato l'orizzonte artificiale non si muove; il rumore dei
    /// sensori lo aggiunge la telemetria solo da armato, in volo o con un moto
    /// comandato (`sim::telemetry`, `Shake`). In volo l'assetto lo decide la dinamica
    /// di volo e questo moto non conta.
    fn default() -> SimMotion {
        SimMotion::Still {
            roll_deg: 0.0,
            pitch_deg: 0.0,
            yaw_deg: -148.0,
        }
    }
}

impl SimMotion {
    /// Fermo nell'assetto della posa `p` degli accelerometri, con la prua a
    /// 0°: la gravità simulata è quella attesa per la posa
    /// (`AccelPose::expected_mg`).
    pub fn pose(p: AccelPose) -> SimMotion {
        let (roll, pitch) = p.attitude_rad();
        SimMotion::Still {
            roll_deg: f64::from(roll).to_degrees(),
            pitch_deg: f64::from(pitch).to_degrees(),
            yaw_deg: 0.0,
        }
    }
}

/// Una delle tre sinusoidi del `Tumble`: ampiezza (rad), periodo (s) e fase.
struct Wave {
    amplitude: f64,
    period: f64,
    phase: f64,
}

impl Wave {
    fn angle(&self, t: f64) -> f64 {
        self.amplitude * (TAU / self.period * t + self.phase).sin()
    }

    fn rate(&self, t: f64) -> f64 {
        let w = TAU / self.period;
        self.amplitude * w * (w * t + self.phase).cos()
    }
}

/// Rollio, beccheggio e imbardata del `Tumble`: tre periodi diversi, scelti
/// perché in 120 s la direzione "giù" passi vicino a tutti i sei semiassi e
/// |ω| resti fra 20 e 120 °/s. Il beccheggio resta sotto i 90°.
fn tumble_waves() -> [Wave; 3] {
    [
        Wave {
            amplitude: 167f64.to_radians(),
            period: 14.3,
            phase: 1.8,
        },
        Wave {
            amplitude: 77.5f64.to_radians(),
            period: 10.67,
            phase: 5.23,
        },
        Wave {
            amplitude: 73.3f64.to_radians(),
            period: 14.36,
            phase: 0.15,
        },
    ]
}

/// Assetto e velocità angolari del corpo (rad/s) all'istante `t` (s).
pub(crate) fn pose_at(m: &SimMotion, t: f64) -> Pose {
    match *m {
        SimMotion::Still {
            roll_deg,
            pitch_deg,
            yaw_deg,
        } => Pose {
            roll: roll_deg.to_radians(),
            pitch: pitch_deg.to_radians(),
            yaw: yaw_deg.to_radians(),
            rates: [0.0; 3],
        },
        SimMotion::Tumble { speed } => {
            let t = t * speed;
            let [roll, pitch, yaw] = tumble_waves();
            let (phi, theta) = (roll.angle(t), pitch.angle(t));
            let (dphi, dtheta, dpsi) = (roll.rate(t), pitch.rate(t), yaw.rate(t));
            let (sf, cf) = phi.sin_cos();
            let (st, ct) = theta.sin_cos();
            // Dalle derivate degli angoli di Eulero alle velocità del corpo.
            let rates = [
                dphi - dpsi * st,
                dtheta * cf + dpsi * sf * ct,
                -dtheta * sf + dpsi * cf * ct,
            ];
            Pose {
                roll: wrap(phi),
                pitch: theta,
                yaw: wrap(yaw.angle(t)),
                rates: rates.map(|r| r * speed),
            }
        }
    }
}

/// L'angolo in (−π, π].
fn wrap(a: f64) -> f64 {
    PI - (PI - a).rem_euclid(TAU)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// L'angolo (gradi) fra la direzione "giù" del corpo e un semiasse.
    fn down_angle_deg(pose: &Pose, axis: [f64; 3]) -> f64 {
        let down = pose.accel_mg().map(|a| -a / 1000.0);
        let dot: f64 = down.iter().zip(axis).map(|(d, a)| d * a).sum();
        dot.clamp(-1.0, 1.0).acos().to_degrees()
    }

    #[test]
    fn still_motion_gives_exact_gravity() {
        let m = SimMotion::Still {
            roll_deg: -90.0,
            pitch_deg: 0.0,
            yaw_deg: 0.0,
        };
        for t in [0.0, 1.7, 42.0] {
            let pose = pose_at(&m, t);
            let a = pose.accel_mg();
            for (got, want) in a.iter().zip([0.0, 1000.0, 0.0]) {
                assert!((got - want).abs() < 1e-6, "accelerazione {a:?}");
            }
            assert_eq!(pose.rates, [0.0; 3]);
        }
    }

    #[test]
    fn each_accel_pose_gives_its_expected_gravity() {
        for pose in AccelPose::ALL {
            let m = SimMotion::pose(pose);
            let a = pose_at(&m, 3.0).accel_mg();
            // Gli angoli della posa sono in f32: un millesimo di mG.
            for (got, want) in a.iter().zip(pose.expected_mg()) {
                assert!((got - want).abs() < 1e-3, "{pose:?}: {a:?}");
            }
            assert_eq!(pose_at(&m, 3.0).rates, [0.0; 3]);
        }
    }

    #[test]
    fn tumble_reaches_every_axis() {
        let m = SimMotion::Tumble { speed: 1.0 };
        let axes = [
            [1.0, 0.0, 0.0],
            [-1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, -1.0, 0.0],
            [0.0, 0.0, 1.0],
            [0.0, 0.0, -1.0],
        ];
        let mut closest = [f64::MAX; 6];
        for step in 0..=1200 {
            let pose = pose_at(&m, f64::from(step) / 10.0);
            for (best, axis) in closest.iter_mut().zip(axes) {
                *best = best.min(down_angle_deg(&pose, axis));
            }
            let w = pose.rates.iter().map(|r| r * r).sum::<f64>().sqrt();
            let deg = w.to_degrees();
            assert!((20.0..=120.0).contains(&deg), "|ω| = {deg:.1} °/s");
        }
        for (axis, angle) in axes.iter().zip(closest) {
            assert!(angle <= 20.0, "asse {axis:?}: al più vicino {angle:.1}°");
        }
    }

    #[test]
    fn tumble_speed_scales_time() {
        let slow = pose_at(&SimMotion::Tumble { speed: 1.0 }, 6.0);
        let fast = pose_at(&SimMotion::Tumble { speed: 2.0 }, 3.0);
        assert!((slow.roll - fast.roll).abs() < 1e-9);
        assert!((slow.pitch - fast.pitch).abs() < 1e-9);
        assert!((slow.yaw - fast.yaw).abs() < 1e-9);
        for (s, f) in slow.rates.iter().zip(fast.rates) {
            assert!((2.0 * s - f).abs() < 1e-9);
        }
    }

    #[test]
    fn the_default_motion_is_level_and_motionless() {
        let m = SimMotion::default();
        let first = pose_at(&m, 0.0);
        for t in [0.0, 3.3, 7.0, 10.0, 60.0, 3600.0] {
            let pose = pose_at(&m, t);
            assert_eq!(pose.rates, [0.0; 3], "t = {t}");
            assert_eq!((pose.roll, pose.pitch), (0.0, 0.0), "t = {t}");
            assert_eq!(pose.yaw, first.yaw, "t = {t}");
            let a = pose.accel_mg();
            assert!(a[0].abs() < 1e-9 && a[1].abs() < 1e-9, "{a:?}");
        }
        // La prua di sempre del banco, 212° cioè -148°.
        assert!((first.yaw.to_degrees() + 148.0).abs() < 1e-9);
    }

    #[test]
    fn bench_params_carry_the_december_state() {
        let bench = super::super::bench_params();
        let params: std::collections::BTreeMap<_, _> = bench.iter().cloned().collect();
        assert_eq!(params["AHRS_ORIENTATION"], 4.0);
        assert_eq!(params["MOT_PWM_TYPE"], 2.0);
        assert_eq!(params["RC_SPEED"], 1600.0);
        // Due IMU: tutti e due gli slot hanno l'ID del sensore.
        assert_ne!(params["INS_ACC_ID"], 0.0);
        assert_eq!(params["INS_ACC2_ID"], 5_898_506.0);
        assert_eq!(bench.len(), super::super::baseline_params().len());
    }
}
