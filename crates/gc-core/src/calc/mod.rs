//! Calcoli delle calibrazioni, senza stato e senza I/O: qui i vettori, nei
//! sottomoduli pose, bussola, WMM, verifiche, motori, parametri iniziali e
//! filtro notch.

pub mod accel_check;
pub mod battery;
pub mod compass;
pub mod geodesic;
pub mod initial;
pub mod mag_check;
pub mod mag_guide;
pub mod motors;
pub mod notch;
pub mod pose;
pub mod pose_guide;
pub mod wmm;

/// Un vettore a tre componenti (x, y, z).
pub type V3 = [f64; 3];

/// Sotto questa norma un vettore è nullo e non ha direzione.
const NULL_NORM: f64 = 1e-9;

pub fn dot(a: V3, b: V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

pub fn cross(a: V3, b: V3) -> V3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

pub fn norm(a: V3) -> f64 {
    dot(a, a).sqrt()
}

/// `a - b`.
pub fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

/// `a` moltiplicato per `k`.
pub fn scale(a: V3, k: f64) -> V3 {
    [a[0] * k, a[1] * k, a[2] * k]
}

/// La direzione di `a`; `None` per un vettore nullo (norma sotto 1e-9). Si
/// divide per la norma invece di moltiplicare per l'inverso: (3, 0, 4) dà
/// esattamente (0,6, 0, 0,8).
pub fn unit(a: V3) -> Option<V3> {
    let n = norm(a);
    (n >= NULL_NORM).then(|| [a[0] / n, a[1] / n, a[2] / n])
}

/// L'angolo fra `a` e `b` in gradi, da 0 a 180; `None` se uno dei due è
/// nullo. Il coseno si limita a [−1, 1]: con vettori paralleli
/// l'arrotondamento può superarlo.
pub fn angle_deg(a: V3, b: V3) -> Option<f64> {
    let (a, b) = (unit(a)?, unit(b)?);
    Some(dot(a, b).clamp(-1.0, 1.0).acos().to_degrees())
}

/// `a` in gradi riportato in (−180, 180].
pub fn wrap_deg(a: f64) -> f64 {
    // In [0, 360], 360 compreso per l'arrotondamento di un `a` negativo
    // piccolissimo.
    let r = a.rem_euclid(360.0);
    if r > 180.0 {
        r - 360.0
    } else {
        r
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn angle_between_vectors() {
        let a = angle_deg([0.0, 0.0, -1000.0], [0.0, 1000.0, 0.0]).unwrap();
        assert!((a - 90.0).abs() < 1e-9, "{a}");
        assert_eq!(angle_deg([0.0; 3], [1.0, 0.0, 0.0]), None);
    }

    #[test]
    fn wrap_stays_in_the_half_open_turn() {
        assert_eq!(wrap_deg(190.0), -170.0);
        assert_eq!(wrap_deg(-180.0), 180.0);
    }

    #[test]
    fn unit_vector() {
        assert_eq!(unit([3.0, 0.0, 4.0]), Some([0.6, 0.0, 0.8]));
    }
}
