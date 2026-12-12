//! Scorrimento dell'assetto fra due campioni veri (task 3 del piano).
//!
//! ATTITUDE arriva a 20 Hz e lo schermo si ridisegna fino a 60 volte al
//! secondo: fra un campione e l'altro la grafica va dal penultimo campione
//! all'ultimo nel tempo che sulla scheda è passato fra i due, e lì si ferma
//! (spec §4). Il disegno è quindi in ritardo di un campione e non va mai
//! oltre l'ultimo: nessuna estrapolazione.

use std::time::{Duration, Instant};

use super::telemetry::AttSample;
use crate::vehicle::Attitude;

/// Il tempo massimo sulla scheda fra due campioni che si fanno scorrere;
/// oltre si mostra l'ultimo così com'è (spec §4).
pub const MAX_GAP_MS: u32 = 250;

/// Il salto massimo di rollio o di prua fra due campioni che si fa scorrere
/// (90° compresi). Oltre, il verso della rotazione non è più certo: a 20 Hz
/// vorrebbe dire più di 1800 °/s, quindi è il salto di rappresentazione degli
/// angoli di Eulero (passaggio per beccheggio ±90°, o mezzo giro esatto);
/// con campioni più radi (200-250 ms, 360-450 °/s) può essere una rotazione
/// vera. In tutti e due i casi non si interpola: si mostra l'ultimo campione
/// così com'è (spec §4).
const MAX_GLIDE_TURN: f32 = std::f32::consts::FRAC_PI_2;

/// L'assetto da disegnare a `now` e l'età dell'ultimo campione. `None` senza
/// campioni o con un ultimo campione non finito.
///
/// `samples` sono gli ultimi due campioni della telemetria del volo
/// (`[0]` il penultimo, `[1]` l'ultimo). Un ultimo campione con un angolo
/// non finito non è un assetto: `None`. Un penultimo non finito, una
/// coppia con `time_boot_ms` uguali, rovesciati o più distanti di
/// [`MAX_GAP_MS`], o con rollio o prua che saltano di più di 90°, non si fa
/// scorrere: si mostra l'ultimo. Rollio e prua
/// scorrono per la via più corta (attraverso ±180° e 0°/360°); il beccheggio
/// in linea retta. L'età si misura dall'arrivo dell'ultimo campione ed è zero
/// se `now` è prima di quell'arrivo.
pub fn attitude_at(samples: &[Option<AttSample>; 2], now: Instant) -> Option<(Attitude, Duration)> {
    let [older, newest] = samples;
    let newest = (*newest).filter(is_finite)?;
    let age = now.saturating_duration_since(newest.at);
    let shown = match (*older).filter(is_finite) {
        Some(older) => glide(&older, &newest, age),
        None => as_attitude(&newest),
    };
    Some((shown, age))
}

/// Il punto fra `a` e `b` dopo `age` dall'arrivo di `b`, limitato ai due
/// campioni; `b` così com'è se la coppia non si fa scorrere.
fn glide(a: &AttSample, b: &AttSample, age: Duration) -> Attitude {
    let gap_ms = match b.boot_ms.checked_sub(a.boot_ms) {
        Some(gap) if gap > 0 && gap <= MAX_GAP_MS => gap,
        _ => return as_attitude(b),
    };
    let roll_turn = wrap_pi(b.roll - a.roll);
    let yaw_turn = wrap_pi(b.yaw - a.yaw);
    if roll_turn.abs() > MAX_GLIDE_TURN || yaw_turn.abs() > MAX_GLIDE_TURN {
        return as_attitude(b);
    }
    let u = age.as_secs_f64() * 1000.0 / f64::from(gap_ms);
    if u >= 1.0 {
        return as_attitude(b);
    }
    if u <= 0.0 {
        return as_attitude(a);
    }
    // `u` è fra 0 e 1: in f32 non perde niente che si veda a schermo.
    let u = u as f32;
    Attitude {
        roll: wrap_pi(a.roll + roll_turn * u),
        pitch: a.pitch + (b.pitch - a.pitch) * u,
        yaw: wrap_pi(a.yaw + yaw_turn * u),
    }
}

/// L'angolo riportato in [−π, π]; un angolo già dentro resta identico.
fn wrap_pi(angle: f32) -> f32 {
    use std::f32::consts::{PI, TAU};
    if (-PI..=PI).contains(&angle) {
        angle
    } else {
        angle - TAU * ((angle + PI) / TAU).floor()
    }
}

fn is_finite(s: &AttSample) -> bool {
    s.roll.is_finite() && s.pitch.is_finite() && s.yaw.is_finite()
}

fn as_attitude(s: &AttSample) -> Attitude {
    Attitude {
        roll: s.roll,
        pitch: s.pitch,
        yaw: s.yaw,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample(roll_deg: f32, pitch_deg: f32, yaw_deg: f32, boot_ms: u32, at: Instant) -> AttSample {
        AttSample {
            roll: roll_deg.to_radians(),
            pitch: pitch_deg.to_radians(),
            yaw: yaw_deg.to_radians(),
            boot_ms,
            at,
        }
    }

    /// A (0°, 0 ms) arrivato a `t − 50 ms`, B (10°, 50 ms) arrivato a `t`,
    /// sui tre angoli.
    fn pair(t: Instant) -> [Option<AttSample>; 2] {
        let before = t.checked_sub(Duration::from_millis(50)).unwrap_or(t);
        [
            Some(sample(0.0, 0.0, 0.0, 0, before)),
            Some(sample(10.0, 10.0, 10.0, 50, t)),
        ]
    }

    fn all(deg: f32) -> Attitude {
        Attitude {
            roll: deg.to_radians(),
            pitch: deg.to_radians(),
            yaw: deg.to_radians(),
        }
    }

    fn drawn(samples: &[Option<AttSample>; 2], now: Instant) -> Attitude {
        attitude_at(samples, now).map(|(a, _)| a).unwrap()
    }

    #[test]
    fn at_arrival_the_drawing_is_on_the_previous_sample() {
        let t = Instant::now();
        assert_eq!(drawn(&pair(t), t), all(0.0));
    }

    #[test]
    fn half_a_period_later_it_is_halfway() {
        let t = Instant::now();
        assert_eq!(drawn(&pair(t), t + Duration::from_millis(25)), all(5.0));
    }

    #[test]
    fn attitude_never_goes_past_the_newest_sample() {
        let t = Instant::now();
        for ms in [50, 200, 5000] {
            assert_eq!(
                drawn(&pair(t), t + Duration::from_millis(ms)),
                all(10.0),
                "a {ms} ms"
            );
        }
    }

    #[test]
    fn yaw_takes_the_short_way() {
        let t = Instant::now();
        let samples = [
            Some(sample(0.0, 0.0, 350.0, 0, t)),
            Some(sample(0.0, 0.0, 10.0, 50, t)),
        ];
        let yaw = drawn(&samples, t + Duration::from_millis(25)).yaw;
        assert!(yaw.abs() < 1e-6, "prua {yaw} rad invece di 0");
    }

    #[test]
    fn yaw_takes_the_short_way_across_plus_minus_180() {
        let t = Instant::now();
        let samples = [
            Some(sample(0.0, 0.0, 170.0, 0, t)),
            Some(sample(0.0, 0.0, -170.0, 50, t)),
        ];
        let yaw = drawn(&samples, t + Duration::from_millis(25)).yaw;
        assert!(
            (yaw.abs() - std::f32::consts::PI).abs() < 1e-6,
            "prua {yaw} rad invece di ±π"
        );
    }

    #[test]
    fn roll_takes_the_short_way_upside_down() {
        // Capovolto: da 170° a −170° il rollio passa per 180°, mai per 0°
        // (un mezzo capovolto non si disegna mai dritto).
        let t = Instant::now();
        let samples = [
            Some(sample(170.0, 0.0, 0.0, 0, t)),
            Some(sample(-170.0, 0.0, 0.0, 50, t)),
        ];
        let quarter = drawn(&samples, t + Duration::from_millis(25) / 2).roll;
        assert!(
            (quarter - 175f32.to_radians()).abs() < 1e-6,
            "rollio {quarter} rad"
        );
        let half = drawn(&samples, t + Duration::from_millis(25)).roll;
        assert!(
            (half.abs() - std::f32::consts::PI).abs() < 1e-6,
            "rollio {half} rad"
        );
    }

    #[test]
    fn a_long_gap_is_not_glided() {
        let t = Instant::now();
        let samples = [
            Some(sample(0.0, 0.0, 0.0, 0, t)),
            Some(sample(10.0, 10.0, 10.0, 300, t)),
        ];
        assert_eq!(drawn(&samples, t), all(10.0));
    }

    #[test]
    fn a_gap_of_exactly_max_gap_is_glided() {
        let t = Instant::now();
        let samples = [
            Some(sample(0.0, 0.0, 0.0, 0, t)),
            Some(sample(10.0, 10.0, 10.0, MAX_GAP_MS, t)),
        ];
        assert_eq!(drawn(&samples, t), all(0.0));
        assert_eq!(drawn(&samples, t + Duration::from_millis(125)), all(5.0));
    }

    #[test]
    fn same_or_reversed_boot_time_is_not_glided() {
        let t = Instant::now();
        for older_ms in [1000, 1001, 4_000_000_000] {
            let samples = [
                Some(sample(0.0, 0.0, 0.0, older_ms, t)),
                Some(sample(10.0, 10.0, 10.0, 1000, t)),
            ];
            assert_eq!(drawn(&samples, t), all(10.0), "penultimo a {older_ms} ms");
        }
    }

    #[test]
    fn a_single_sample_is_shown_as_is() {
        let t = Instant::now();
        let samples = [None, Some(sample(10.0, -5.0, 120.0, 50, t))];
        let expected = Attitude {
            roll: 10f32.to_radians(),
            pitch: (-5f32).to_radians(),
            yaw: 120f32.to_radians(),
        };
        assert_eq!(attitude_at(&samples, t), Some((expected, Duration::ZERO)));
        assert_eq!(
            attitude_at(&samples, t + Duration::from_millis(30)),
            Some((expected, Duration::from_millis(30)))
        );
    }

    #[test]
    fn no_newest_sample_is_nothing() {
        let t = Instant::now();
        assert_eq!(attitude_at(&[None, None], t), None);
        let only_older = [Some(sample(10.0, 10.0, 10.0, 0, t)), None];
        assert_eq!(attitude_at(&only_older, t), None);
    }

    #[test]
    fn age_is_measured_from_the_newest_arrival() {
        let t = Instant::now();
        let age = |now: Instant| attitude_at(&pair(t), now).map(|(_, age)| age);
        assert_eq!(age(t), Some(Duration::ZERO));
        assert_eq!(
            age(t + Duration::from_millis(80)),
            Some(Duration::from_millis(80))
        );
        assert_eq!(
            age(t + Duration::from_secs(5)),
            Some(Duration::from_secs(5))
        );
    }

    #[test]
    fn now_before_the_newest_arrival_is_the_previous_sample_with_zero_age() {
        let t = Instant::now() + Duration::from_secs(1);
        let now = t.checked_sub(Duration::from_millis(10)).unwrap();
        assert_eq!(attitude_at(&pair(t), now), Some((all(0.0), Duration::ZERO)));
    }

    /// Ogni angolo del campione, con il suo nome, per le prove dei non finiti.
    type Field = (&'static str, fn(&mut AttSample) -> &mut f32);
    const FIELDS: [Field; 3] = [
        ("rollio", |s| &mut s.roll),
        ("beccheggio", |s| &mut s.pitch),
        ("prua", |s| &mut s.yaw),
    ];
    const NON_FINITE: [f32; 3] = [f32::NAN, f32::INFINITY, f32::NEG_INFINITY];

    #[test]
    fn a_non_finite_newest_sample_is_nothing() {
        let t = Instant::now();
        for (name, field) in FIELDS {
            for bad in NON_FINITE {
                let mut samples = pair(t);
                if let Some(b) = samples[1].as_mut() {
                    *field(b) = bad;
                }
                assert_eq!(attitude_at(&samples, t), None, "{name} {bad}");
            }
        }
    }

    #[test]
    fn a_non_finite_previous_sample_shows_the_newest_as_is() {
        let t = Instant::now();
        for (name, field) in FIELDS {
            for bad in NON_FINITE {
                let mut samples = pair(t);
                if let Some(a) = samples[0].as_mut() {
                    *field(a) = bad;
                }
                assert_eq!(
                    attitude_at(&samples, t),
                    Some((all(10.0), Duration::ZERO)),
                    "{name} {bad}"
                );
            }
        }
    }

    #[test]
    fn the_glide_lasts_the_board_gap_not_the_arrival_gap() {
        // Arrivati a 5 ms l'uno dall'altro, ma a 100 ms sulla scheda: il
        // tragitto dura 100 ms.
        let t = Instant::now();
        let before = t.checked_sub(Duration::from_millis(5)).unwrap();
        let samples = [
            Some(sample(0.0, 0.0, 0.0, 0, before)),
            Some(sample(10.0, 10.0, 10.0, 100, t)),
        ];
        assert_eq!(drawn(&samples, t), all(0.0));
        assert_eq!(drawn(&samples, t + Duration::from_millis(50)), all(5.0));
        assert_eq!(drawn(&samples, t + Duration::from_millis(100)), all(10.0));
    }

    #[test]
    fn a_flip_through_vertical_is_not_glided() {
        // Passando per beccheggio 90° rollio e prua saltano di 180°: è un
        // cambio di rappresentazione, non un movimento da far vedere.
        let t = Instant::now();
        let b = sample(180.0, 85.0, 180.0, 50, t);
        let samples = [Some(sample(0.0, 85.0, 0.0, 0, t)), Some(b)];
        assert_eq!(
            attitude_at(&samples, t),
            Some((as_attitude(&b), Duration::ZERO))
        );
    }

    #[test]
    fn a_half_turn_tie_is_not_glided() {
        // Da +90° a −90° di rollio il verso è incerto: per 0° vorrebbe dire
        // disegnare dritto un mezzo che non lo è stato. Si mostra B.
        let t = Instant::now();
        let b = sample(-90.0, 0.0, 0.0, 50, t);
        let samples = [Some(sample(90.0, 0.0, 0.0, 0, t)), Some(b)];
        assert_eq!(
            attitude_at(&samples, t),
            Some((as_attitude(&b), Duration::ZERO))
        );
    }

    #[test]
    fn the_glide_limit_is_ninety_degrees() {
        let t = Instant::now();
        let half = t + Duration::from_millis(25);
        // Appena sotto e esattamente 90°: si scorre.
        for (turn, mid) in [(89.0, 44.5), (90.0, 45.0)] {
            let samples = [
                Some(sample(0.0, 0.0, 0.0, 0, t)),
                Some(sample(turn, 0.0, -turn, 50, t)),
            ];
            let expected = Attitude {
                roll: f32::to_radians(mid),
                pitch: 0.0,
                yaw: f32::to_radians(-mid),
            };
            assert_eq!(drawn(&samples, half), expected, "salto di {turn}°");
        }
        // Appena oltre, sul rollio o sulla prua: B subito.
        for b in [
            sample(91.0, 0.0, 0.0, 50, t),
            sample(0.0, 0.0, -91.0, 50, t),
        ] {
            let samples = [Some(sample(0.0, 0.0, 0.0, 0, t)), Some(b)];
            assert_eq!(drawn(&samples, t), as_attitude(&b));
        }
    }

    #[test]
    fn a_large_but_real_turn_is_glided() {
        let t = Instant::now();
        let samples = [
            Some(sample(0.0, 0.0, 0.0, 0, t)),
            Some(sample(80.0, 0.0, -80.0, 50, t)),
        ];
        let expected = Attitude {
            roll: 40f32.to_radians(),
            pitch: 0.0,
            yaw: (-40f32).to_radians(),
        };
        assert_eq!(drawn(&samples, t + Duration::from_millis(25)), expected);
    }
}
