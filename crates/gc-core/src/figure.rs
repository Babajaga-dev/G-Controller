//! La geometria del figurino del drone, in un posto solo: la leggono il disegno
//! in linea vettoriale (`gc-app/src/drone.rs`) e la vista 3D dell'addestramento.
//! Numeri puri in unità del figurino (il braccio, dal centro al motore, vale 1),
//! assi NED del corpo: X avanti, Y a destra, Z in basso.

/// Posizione dei quattro motori sul telaio a X (bracci a ±45°), nel piano X-Y.
pub const MOTORS: [[f32; 2]; 4] = [
    [0.707, 0.707],
    [-0.707, -0.707],
    [0.707, -0.707],
    [-0.707, 0.707],
];
/// Raggio del disco di ogni elica.
pub const PROP_RADIUS: f32 = 0.36;
/// Quota delle eliche (sopra il telaio: Z negativo).
pub const PROP_Z: f32 = -0.14;
/// Metà del lato della piastra centrale, quadrata.
pub const PLATE_HALF: f32 = 0.22;
/// Quota della piastra.
pub const PLATE_Z: f32 = -0.03;
/// Metà dei lati della batteria: lungo X e lungo Y.
pub const BATTERY_HALF: [f32; 2] = [0.3, 0.11];
/// Quota della batteria (sotto il telaio).
pub const BATTERY_Z: f32 = 0.16;
/// Le punte delle frecce degli assi del corpo, nell'ordine X (il muso), Y, Z.
pub const AXIS_TIPS: [[f32; 3]; 3] = [[1.3, 0.0, 0.0], [0.0, 1.15, 0.0], [0.0, 0.0, 0.95]];
/// Metri per unità del figurino nella vista 3D: 0,225 m, metà dei 450 mm da asse
/// motore ad asse motore sulla diagonale del F450, cioè un braccio dal centro. Non
/// verificato: è il nome del telaio, finché non si misura il drone vero.
pub const UNIT_M: f32 = 0.225;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_figurine_numbers_have_one_home() {
        // I valori che il disegno del figurino aveva: il disegno non cambia.
        assert_eq!(
            MOTORS,
            [
                [0.707, 0.707],
                [-0.707, -0.707],
                [0.707, -0.707],
                [-0.707, 0.707],
            ]
        );
        assert_eq!(PROP_RADIUS, 0.36);
        assert_eq!(PROP_Z, -0.14);
        assert_eq!(PLATE_HALF, 0.22);
        assert_eq!(PLATE_Z, -0.03);
        assert_eq!(BATTERY_HALF, [0.3, 0.11]);
        assert_eq!(BATTERY_Z, 0.16);
        assert_eq!(
            AXIS_TIPS,
            [[1.3, 0.0, 0.0], [0.0, 1.15, 0.0], [0.0, 0.0, 0.95]]
        );
        assert_eq!(UNIT_M, 0.225);
        // Il braccio vale 1: ogni motore sta a distanza 1 dal centro (a meno
        // dell'arrotondamento di 0,707).
        for m in MOTORS {
            assert!((m[0].hypot(m[1]) - 1.0).abs() < 1e-3);
        }
    }
}
