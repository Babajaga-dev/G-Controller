//! Griglia geodetica degli 80 settori della bussola, maschera di copertura e
//! suggerimento "verso dove".
//!
//! Durante la calibrazione a bordo ArduPilot divide le direzioni del campo
//! misurato in 80 settori e manda in `MAG_CAL_PROGRESS.completion_mask` quali
//! ha già visto. Qui la stessa griglia, riscritta in Rust da
//! `libraries/AP_Math/AP_GeodesicGrid.h/.cpp` di ArduPilot (tag
//! Copter-4.7.3): l'icosaedro dei 12 vertici (±g, ±1, 0), (±1, 0, ±g),
//! (0, ±g, ±1) con g il rapporto aureo; i 20 triangoli T_0…T_19 nell'ordine
//! del firmware, con T_{i+10} = −T_i; ogni triangolo T = (a, b, c) diviso dai
//! punti medi m_a = (a+b)/2, m_b = (b+c)/2, m_c = (c+a)/2 nei sotto-triangoli
//! W_0 = (m_a, m_b, m_c), W_1 = (a, m_a, m_c), W_2 = (m_a, b, m_b),
//! W_3 = (m_c, m_b, c); il settore è 4 · i + j. Il bit del settore k nella
//! maschera è il bit `k % 8` del byte `k / 8`
//! (`CompassCalibrator::update_completion_mask`).
//!
//! Un vettore appartiene a un settore quando ne attraversa il cono, cioè
//! quando si scrive come combinazione dei tre vertici con coefficienti tutti
//! positivi. Il firmware trova il triangolo camminando sugli "ombrelli" dei
//! vicini; qui si cerca direttamente fra gli 80 coni il settore in cui il
//! vettore è più interno. Fuori dai bordi il settore è unico e i due metodi
//! danno lo stesso indice, a meno dell'arrotondamento del firmware vicino ai
//! bordi: lavora in `float`, con tabelle a 6 cifre e `is_zero` a FLT_EPSILON,
//! e in una fascia di circa 1e-6 dal bordo può scegliere il settore accanto.
//! Sui bordi il firmware (`inclusive` = vero, come lo chiama
//! `update_completion_mask`) restituisce uno qualsiasi dei settori che si
//! toccano, e lo stesso fa questa funzione.
//!
//! Gli assi sono quelli del corpo (X avanti, Y destra, Z giù), gli stessi dei
//! campioni della calibrazione di bordo, che il firmware ruota nel corpo
//! prima di passarli al calibratore (`AP_Compass_Backend::accumulate_sample`).

use super::{angle_deg, cross, dot, unit, V3};

/// Numero dei settori della griglia.
pub const SECTIONS: usize = 80;

/// Il rapporto aureo (1 + √5) / 2.
const G: f64 = std::f64::consts::GOLDEN_RATIO;

/// T_0…T_9 di `AP_GeodesicGrid.h`, vertice per vertice; T_10…T_19 sono i
/// loro opposti.
const FIRST_HALF: [[V3; 3]; 10] = [
    [[-G, 1.0, 0.0], [-1.0, 0.0, -G], [-G, -1.0, 0.0]],
    [[-1.0, 0.0, -G], [-G, -1.0, 0.0], [0.0, -G, -1.0]],
    [[-G, -1.0, 0.0], [0.0, -G, -1.0], [0.0, -G, 1.0]],
    [[-1.0, 0.0, -G], [0.0, -G, -1.0], [1.0, 0.0, -G]],
    [[0.0, -G, -1.0], [0.0, -G, 1.0], [G, -1.0, 0.0]],
    [[0.0, -G, -1.0], [1.0, 0.0, -G], [G, -1.0, 0.0]],
    [[G, -1.0, 0.0], [1.0, 0.0, -G], [G, 1.0, 0.0]],
    [[1.0, 0.0, -G], [G, 1.0, 0.0], [0.0, G, -1.0]],
    [[1.0, 0.0, -G], [0.0, G, -1.0], [-1.0, 0.0, -G]],
    [[0.0, G, -1.0], [-G, 1.0, 0.0], [-1.0, 0.0, -G]],
];

/// Il secondo semiasse si nomina quando la componente lungo di esso è almeno
/// questa: circa sin 22,5° (0,3827), arrotondato come nel piano.
const SECOND_AXIS_MIN: f64 = 0.38;

/// La direzione di `v`: `None` se è nullo o ha componenti non finite.
fn direction(v: V3) -> Option<V3> {
    unit(v).filter(|u| u.iter().all(|x| x.is_finite()))
}

/// Il triangolo T_i dell'icosaedro, per `i` in 0..20: lo chiamano solo
/// `section_vertices` con `s / 4` per `s` in 0..80 e i test.
fn triangle(i: usize) -> [V3; 3] {
    debug_assert!(i < 20, "triangolo {i} fuori da 0..20");
    let t = FIRST_HALF[i % 10];
    if i < 10 {
        t
    } else {
        t.map(|v| v.map(|x| -x))
    }
}

/// I tre vertici del settore `s` (in 0..80), punti medi non proiettati come
/// nel firmware (per l'appartenenza a un cono la lunghezza non conta).
fn section_vertices(s: usize) -> [V3; 3] {
    let [a, b, c] = triangle(s / 4);
    let mid = |p: V3, q: V3| {
        [
            (p[0] + q[0]) / 2.0,
            (p[1] + q[1]) / 2.0,
            (p[2] + q[2]) / 2.0,
        ]
    };
    let (ma, mb, mc) = (mid(a, b), mid(b, c), mid(c, a));
    match s % 4 {
        0 => [ma, mb, mc],
        1 => [a, ma, mc],
        2 => [ma, b, mb],
        _ => [mc, mb, c],
    }
}

/// I coefficienti (α, β, γ) con v = α a + β b + γ c, per la regola di
/// Cramer. I tre vertici di una faccia non sono mai complanari con
/// l'origine, quindi il determinante non è nullo.
fn cone_coefficients([a, b, c]: [V3; 3], v: V3) -> V3 {
    let d = dot(a, cross(b, c));
    [
        dot(v, cross(b, c)) / d,
        dot(a, cross(v, c)) / d,
        dot(a, cross(b, v)) / d,
    ]
}

/// I coefficienti di `v` nella base dei vertici del settore `s`.
fn coefficients(s: usize, v: V3) -> V3 {
    cone_coefficients(section_vertices(s), v)
}

/// Quanto `u` è dentro il settore `s`: il minimo dei tre coefficienti,
/// positivo solo nel settore che lo contiene e nullo sui suoi bordi.
fn depth(s: usize, u: V3) -> f64 {
    coefficients(s, u).into_iter().fold(f64::INFINITY, f64::min)
}

/// Il settore attraversato dalla direzione `v`; `None` per un vettore nullo
/// o con componenti non finite. Sul bordo fra più settori ne dà uno di
/// quelli che si toccano, come il firmware con `inclusive`.
pub fn section(v: V3) -> Option<usize> {
    let u = direction(v)?;
    let mut best = (0, depth(0, u));
    for s in 1..SECTIONS {
        let d = depth(s, u);
        if d > best.1 {
            best = (s, d);
        }
    }
    Some(best.0)
}

/// Il versore del baricentro del settore `i`; `None` per `i` fuori da 0..80.
pub fn section_center(i: usize) -> Option<V3> {
    if i >= SECTIONS {
        return None;
    }
    let [a, b, c] = section_vertices(i);
    unit([a[0] + b[0] + c[0], a[1] + b[1] + c[1], a[2] + b[2] + c[2]])
}

/// Vero se il settore `i` è coperto nella maschera di `MAG_CAL_PROGRESS`;
/// falso per `i` fuori da 0..80.
pub fn covered(mask: &[u8; 10], i: usize) -> bool {
    i < SECTIONS && mask[i / 8] & (1 << (i % 8)) != 0
}

/// Quanti settori sono coperti.
pub fn covered_count(mask: &[u8; 10]) -> usize {
    (0..SECTIONS).filter(|&i| covered(mask, i)).count()
}

/// Il settore scoperto il cui centro è più vicino alla direzione `dir`; a
/// parità d'angolo il primo. `None` se sono tutti coperti o `dir` è nullo o
/// non finito.
pub fn nearest_missing(mask: &[u8; 10], dir: V3) -> Option<usize> {
    let d = direction(dir)?;
    (0..SECTIONS)
        .filter(|&i| !covered(mask, i))
        .filter_map(|i| Some((i, dot(section_center(i)?, d))))
        .fold(None, |best: Option<(usize, f64)>, (i, c)| match best {
            Some((_, b)) if c <= b => best,
            _ => Some((i, c)),
        })
        .map(|(i, _)| i)
}

/// Il nome del semiasse del corpo (indice dell'asse, verso positivo).
fn half_axis_name(axis: usize, positive: bool) -> &'static str {
    match (axis, positive) {
        (0, true) => "il muso",
        (0, false) => "la coda",
        (1, true) => "il fianco destro",
        (1, false) => "il fianco sinistro",
        (_, true) => "la pancia",
        (_, false) => "il dorso",
    }
}

/// Le parole della parte del drone che guarda nella direzione `v` (assi del
/// corpo): il semiasse più vicino e, se la componente lungo il secondo è
/// almeno 0,38 (circa sin 22,5°), anche quello, unito da " e ". A parità
/// vince l'asse prima nell'ordine X, Y, Z. `None` per un vettore nullo o non
/// finito.
pub fn body_direction_words(v: V3) -> Option<String> {
    let u = direction(v)?;
    let mut order = [0usize, 1, 2];
    // Ordinamento stabile: a parità resta l'ordine X, Y, Z.
    order.sort_by(|&a, &b| u[b].abs().total_cmp(&u[a].abs()));
    let [first, second, _] = order;
    let name = |axis: usize| half_axis_name(axis, u[axis] > 0.0);
    Some(if u[second].abs() >= SECOND_AXIS_MIN {
        format!("{} e {}", name(first), name(second))
    } else {
        name(first).to_string()
    })
}

/// Il suggerimento "verso dove" girare il drone.
///
/// È approssimato: vedi [`hint`] per da dove vengono maschera e campo e
/// perché il settore indicato può non essere quello che il firmware riempie.
#[derive(Debug, Clone, PartialEq)]
pub struct Hint {
    /// Il settore mancante più vicino alla direzione del campo.
    pub section: usize,
    /// Il centro di quel settore, versore negli assi del corpo: il settore si
    /// copre quando questa direzione del corpo punta nel verso del campo
    /// magnetico (non nel verso opposto, che copre il settore `section + 40`).
    pub target: V3,
    /// L'angolo fra il campo misurato e `target`, in gradi, da 0 a 180: di
    /// quanto deve girare il drone intorno a `drone_axis`.
    pub angle_deg: f64,
    /// L'asse, negli assi del corpo, intorno a cui il DRONE gira di
    /// `angle_deg` (verso dato dalla regola della mano destra) per portare
    /// `target` sul campo. È unit(target × campo): il vettore campo, visto
    /// dal corpo, gira in verso opposto. `None` quando campo e `target` sono
    /// paralleli (non serve girare) o opposti (va bene qualsiasi asse
    /// perpendicolare: la pagina si affida al testo). I due casi si
    /// distinguono con `angle_deg`: circa 0 nel primo, circa 180 nel secondo.
    pub drone_axis: Option<V3>,
    /// Il testo per il pilota: quale parte del drone puntare e in che verso.
    pub text: String,
}

/// Il suggerimento per coprire il settore mancante più vicino al campo
/// misurato. `None` se la maschera è piena o il campo è nullo o non finito.
///
/// `mask` e `field_body` devono essere della stessa bussola: `RAW_IMU` porta
/// solo la bussola 0, quindi la maschera è quella di `MAG_CAL_PROGRESS` con
/// `compass_id` 0. Con la maschera di un'altra bussola il suggerimento non ha
/// senso.
///
/// Il suggerimento è approssimato. Il firmware mette nei settori il campo
/// grezzo, ruotato negli assi del corpo e corretto con la stima in corso
/// della calibrazione (`softiron · (campione + offset)`, che parte da offset
/// nullo); `RAW_IMU` porta invece il campo corretto con gli offset SALVATI.
/// Con un hard-iron grande, o con offset salvati vecchi, le due direzioni
/// differiscono e il settore indicato può non essere quello che il firmware
/// riempie. `angle_deg` resta comunque un riscontro per il pilota.
///
/// La rotazione da far fare al drone è `drone_axis` per `angle_deg`; il
/// vettore campo negli assi del corpo gira in verso opposto.
pub fn hint(mask: &[u8; 10], field_body: V3) -> Option<Hint> {
    hint_to(field_body, nearest_missing(mask, field_body)?)
}

/// Il suggerimento per coprire il settore `section` scelto da fuori (la
/// guida dei movimenti, `mag_guide::next_section`), con le stesse
/// approssimazioni di [`hint`]. `None` per `section` fuori da 0..80 o un
/// campo nullo o non finito.
pub fn hint_to(field_body: V3, section: usize) -> Option<Hint> {
    let field = direction(field_body)?;
    let target = section_center(section)?;
    let angle_deg = angle_deg(field, target)?;
    let drone_axis = unit(cross(target, field));
    let text = format!(
        "Punta {} del drone dove punta il campo magnetico: \
         a nord e, nell'emisfero nord, in basso",
        body_direction_words(target)?
    );
    Some(Hint {
        section,
        target,
        angle_deg,
        drone_axis,
        text,
    })
}

#[cfg(test)]
mod tests {
    use super::super::{norm, scale, sub};
    use super::*;

    fn add(a: V3, b: V3) -> V3 {
        [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
    }

    /// Il centro del settore `i`, che nei test è sempre in 0..80.
    fn center(i: usize) -> V3 {
        section_center(i).unwrap()
    }

    /// `v` ruotato di `deg` gradi intorno all'asse unitario `k` (Rodrigues).
    fn rotate(v: V3, k: V3, deg: f64) -> V3 {
        let (s, c) = deg.to_radians().sin_cos();
        add(
            add(scale(v, c), scale(cross(k, v), s)),
            scale(k, dot(k, v) * (1.0 - c)),
        )
    }

    /// Una maschera con tutti i settori coperti tranne `missing`.
    fn full_except(missing: &[usize]) -> [u8; 10] {
        let mut m = [0xFF; 10];
        for &i in missing {
            m[i / 8] &= !(1 << (i % 8));
        }
        m
    }

    /// I vertici del settore `s` come li definisce il test di ArduPilot
    /// (`section_triangle`): i triangoli dell'icosaedro con i punti medi
    /// non proiettati.
    ///
    /// È un oracolo indipendente voluto: la tabella dei 20 triangoli è
    /// digitata qui per intero dal test del firmware (anche la metà
    /// specchiata, che la produzione calcola da `FIRST_HALF`), e la regola
    /// dei sotto-triangoli è riscritta da `section_triangle`. Un errore di
    /// trascrizione in produzione non si ripete qui per costruzione; i
    /// sotto-indici sono fissati anche dai vettori fissi e dai vertici del
    /// firmware in `matches_ardupilot_cases`.
    fn ardupilot_section_triangle(s: usize) -> [V3; 3] {
        // I 20 triangoli, nell'ordine di `triangles[20][3]` di
        // libraries/AP_Math/tests/test_geodesic_grid.cpp (Copter-4.7.3).
        let t: [[V3; 3]; 20] = [
            [[-G, 1.0, 0.0], [-1.0, 0.0, -G], [-G, -1.0, 0.0]],
            [[-1.0, 0.0, -G], [-G, -1.0, 0.0], [0.0, -G, -1.0]],
            [[-G, -1.0, 0.0], [0.0, -G, -1.0], [0.0, -G, 1.0]],
            [[-1.0, 0.0, -G], [0.0, -G, -1.0], [1.0, 0.0, -G]],
            [[0.0, -G, -1.0], [0.0, -G, 1.0], [G, -1.0, 0.0]],
            [[0.0, -G, -1.0], [1.0, 0.0, -G], [G, -1.0, 0.0]],
            [[G, -1.0, 0.0], [1.0, 0.0, -G], [G, 1.0, 0.0]],
            [[1.0, 0.0, -G], [G, 1.0, 0.0], [0.0, G, -1.0]],
            [[1.0, 0.0, -G], [0.0, G, -1.0], [-1.0, 0.0, -G]],
            [[0.0, G, -1.0], [-G, 1.0, 0.0], [-1.0, 0.0, -G]],
            [[G, -1.0, 0.0], [1.0, 0.0, G], [G, 1.0, 0.0]],
            [[1.0, 0.0, G], [G, 1.0, 0.0], [0.0, G, 1.0]],
            [[G, 1.0, 0.0], [0.0, G, 1.0], [0.0, G, -1.0]],
            [[1.0, 0.0, G], [0.0, G, 1.0], [-1.0, 0.0, G]],
            [[0.0, G, 1.0], [0.0, G, -1.0], [-G, 1.0, 0.0]],
            [[0.0, G, 1.0], [-1.0, 0.0, G], [-G, 1.0, 0.0]],
            [[-G, 1.0, 0.0], [-1.0, 0.0, G], [-G, -1.0, 0.0]],
            [[-1.0, 0.0, G], [-G, -1.0, 0.0], [0.0, -G, 1.0]],
            [[-1.0, 0.0, G], [0.0, -G, 1.0], [1.0, 0.0, G]],
            [[0.0, -G, 1.0], [G, -1.0, 0.0], [1.0, 0.0, G]],
        ];
        let [a, b, c] = t[s / 4];
        let (ma, mb, mc) = (
            scale(add(a, b), 0.5),
            scale(add(b, c), 0.5),
            scale(add(c, a), 0.5),
        );
        match s % 4 {
            0 => [ma, mb, mc],
            1 => [a, ma, mc],
            2 => [ma, b, mb],
            _ => [mc, mb, c],
        }
    }

    #[test]
    fn every_center_maps_to_its_section() {
        for i in 0..SECTIONS {
            let c = center(i);
            assert!((norm(c) - 1.0).abs() < 1e-12, "settore {i}: {c:?}");
            assert_eq!(section(c), Some(i), "centro del settore {i}");
        }
        assert_eq!(section([0.0; 3]), None);
        assert_eq!(section([f64::NAN, 0.0, 0.0]), None);
        assert_eq!(section([f64::INFINITY, 0.0, 0.0]), None);
        assert_eq!(section_center(SECTIONS), None);
    }

    #[test]
    fn matches_ardupilot_cases() {
        // Casi di libraries/AP_Math/tests/test_geodesic_grid.cpp
        // (ArduPilot, tag Copter-4.7.3).

        // `icosahedron_vertices`: ogni vertice è sul bordo di cinque
        // settori; con `inclusive` il firmware ne dà uno qualsiasi.
        let vertices: [(V3, [usize; 5]); 12] = [
            ([G, 1.0, 0.0], [27, 30, 43, 46, 49]),
            ([G, -1.0, 0.0], [19, 23, 25, 41, 78]),
            ([-G, 1.0, 0.0], [1, 38, 59, 63, 65]),
            ([-G, -1.0, 0.0], [3, 6, 9, 67, 70]),
            ([1.0, 0.0, G], [42, 45, 53, 75, 79]),
            ([-1.0, 0.0, G], [55, 62, 66, 69, 73]),
            ([1.0, 0.0, -G], [15, 22, 26, 29, 33]),
            ([-1.0, 0.0, -G], [2, 5, 13, 35, 39]),
            ([0.0, G, 1.0], [47, 50, 54, 57, 61]),
            ([0.0, G, -1.0], [31, 34, 37, 51, 58]),
            ([0.0, -G, 1.0], [11, 18, 71, 74, 77]),
            ([0.0, -G, -1.0], [7, 10, 14, 17, 21]),
        ];
        for (v, set) in vertices {
            let s = section(v);
            assert!(s.is_some_and(|s| set.contains(&s)), "{v:?} → {s:?}");
        }

        // `hardcoded_vectors`.
        let hardcoded: [(V3, usize); 3] = [
            ([0.25 * G, -0.25 * (13.0 * G + 1.0), -1.25], 17),
            ([-0.2667, 0.1667 * G, 2.2667 * G + 0.1667], 55),
            ([-0.875, 6.125 * G, -1.125 * G - 6.125], 34),
        ];
        for (v, expected) in hardcoded {
            assert_eq!(section(v), Some(expected), "{v:?}");
        }
        // 3 m_a + 2 m_b di T_4: sul bordo fra i settori 16 e 18.
        let s = section([G, -4.0 * G - 1.0, 1.0]);
        assert!(matches!(s, Some(16 | 18)), "{s:?}");

        // `general_vectors`: per ogni settore il baricentro e sei vettori
        // vicini ai lati e ai vertici, tutti dentro il settore.
        for i in 0..SECTIONS {
            let [a, b, c] = ardupilot_section_triangle(i);
            let k = 0.001;
            let cases = [
                add(add(a, b), c),
                add(add(a, b), scale(c, k)),
                add(add(a, scale(b, k)), c),
                add(add(scale(a, k), b), c),
                add(add(a, scale(b, k)), scale(c, k)),
                add(add(scale(a, k), b), scale(c, k)),
                add(add(scale(a, k), scale(b, k)), c),
            ];
            for v in cases {
                assert_eq!(section(v), Some(i), "settore {i}, {v:?}");
            }
        }
    }

    #[test]
    fn triangles_are_the_ardupilot_ones() {
        // I vertici dei 20 triangoli sono quelli di ArduPilot, nello stesso
        // ordine: i settori d'angolo (1, 2, 3) ne hanno i vertici propri.
        for i in 0..20 {
            let [a, _, _] = ardupilot_section_triangle(4 * i + 1);
            let [_, b, _] = ardupilot_section_triangle(4 * i + 2);
            let [_, _, c] = ardupilot_section_triangle(4 * i + 3);
            assert_eq!(triangle(i), [a, b, c], "T_{i}");
        }
    }

    #[test]
    fn inverse_of_first_triangle_matches_the_firmware_table() {
        // `_inverses[0]` di AP_GeodesicGrid.cpp (Copter-4.7.3, righe
        // 119-121): l'inversa della matrice che ha per colonne i vertici di
        // T_0 = (a, b, c) = ((−g, 1, 0), (−1, 0, −g), (−g, −1, 0)). La sua
        // colonna j sono i coefficienti dell'asse j nella base (a, b, c).
        // A mano, con x̂ = α a + β b + γ c, componente per componente:
        //   x̂: y: α − γ = 0; z: −g β = 0; x: −g α − β − g γ = 1
        //       → (α, β, γ) = (−1/(2g), 0, −1/(2g)) = (−0,309017, 0, −0,309017)
        //   ŷ: y: α − γ = 1; z: β = 0;    x: α + γ = 0
        //       → (½, 0, −½)
        //   ẑ: y: α = γ;     z: −g β = 1; x: −2g α − β = 0
        //       → (1/(2g²), −1/g, 1/(2g²)) = (0,190983, −0,618034, 0,190983)
        let firmware = [
            [-0.309017, 0.500000, 0.190983],
            [0.000000, 0.000000, -0.618034],
            [-0.309017, -0.500000, 0.190983],
        ];
        let axes = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        for (j, e) in axes.into_iter().enumerate() {
            let w = cone_coefficients(triangle(0), e);
            for (r, row) in firmware.iter().enumerate() {
                assert!(
                    (w[r] - row[j]).abs() < 1e-6,
                    "[{r}][{j}] {} {}",
                    w[r],
                    row[j]
                );
            }
        }
    }

    #[test]
    fn hand_derived_sections() {
        // T_13 = ((1, 0, g), (0, g, 1), (−1, 0, g)); i punti medi sono
        // m_a = (½, g/2, (g+1)/2), m_b = (−½, g/2, (g+1)/2), m_c = (0, 0, g).
        // Il baricentro del triangolo medio (settore 4·13 + 0 = 52) è
        // m_a + m_b + m_c = (0, g, 2g + 1).
        assert_eq!(section([0.0, G, 2.0 * G + 1.0]), Some(52));
        // T_3 = −T_13: lo stesso punto ribaltato cade nel settore 4·3 = 12.
        assert_eq!(section([0.0, -G, -2.0 * G - 1.0]), Some(12));
        // +X = (g, 0, 0) è m_c sia di T_6 = ((g,−1,0), (1,0,−g), (g,1,0))
        // sia di T_10 = −T_0 = ((g,−1,0), (1,0,g), (g,1,0)): è il vertice
        // comune dei sotto-triangoli 0, 1 e 3 di entrambi, cioè dei settori
        // 24, 25, 27, 40, 41, 43.
        let s = section([1.0, 0.0, 0.0]);
        assert!(matches!(s, Some(24 | 25 | 27 | 40 | 41 | 43)), "{s:?}");
        // +Z = (0, 0, g) è m_c di T_13 e di T_18 = ((−1,0,g), (0,−g,1),
        // (1,0,g)): settori 52, 53, 55, 72, 73, 75.
        let s = section([0.0, 0.0, 1.0]);
        assert!(matches!(s, Some(52 | 53 | 55 | 72 | 73 | 75)), "{s:?}");
    }

    #[test]
    fn opposite_directions_are_forty_sections_apart() {
        // T_{i+10} = −T_i con lo stesso ordine dei vertici: il settore
        // opposto di 4i + j è 4(i + 10) + j.
        for i in 0..SECTIONS {
            let c = center(i);
            assert_eq!(section(scale(c, -1.0)), Some((i + 40) % SECTIONS));
            assert!(
                (dot(c, center((i + 40) % SECTIONS)) + 1.0).abs() < 1e-12,
                "settore {i}"
            );
        }
    }

    #[test]
    fn every_direction_falls_in_exactly_one_section() {
        // Direzioni deterministiche sulla sfera (spirale di Fibonacci).
        let n = 4000;
        let golden_angle = std::f64::consts::PI * (3.0 - 5.0_f64.sqrt());
        let mut hits = [0usize; SECTIONS];
        for k in 0..n {
            let z = 1.0 - 2.0 * (k as f64 + 0.5) / n as f64;
            let r = (1.0 - z * z).sqrt();
            let phi = golden_angle * k as f64;
            let v = [r * phi.cos(), r * phi.sin(), z];
            let inside: Vec<usize> = (0..SECTIONS)
                .filter(|&s| coefficients(s, v).iter().all(|&w| w > 1e-9))
                .collect();
            let touching = (0..SECTIONS)
                .filter(|&s| coefficients(s, v).iter().all(|&w| w > -1e-9))
                .count();
            if touching == 1 {
                assert_eq!(inside.len(), 1, "{v:?}");
                assert_eq!(section(v), Some(inside[0]), "{v:?}");
            } else {
                // Sul bordo: nessun settore lo contiene strettamente e
                // `section` ne sceglie uno di quelli che lo toccano.
                assert!(inside.is_empty(), "{v:?}");
                let s = section(v).map(|s| coefficients(s, v));
                assert!(s.is_some_and(|w| w.iter().all(|&w| w > -1e-9)), "{v:?}");
            }
            if let Some(s) = section(v) {
                hits[s] += 1;
            }
        }
        // Gli 80 settori hanno aree simili: tutti ricevono direzioni.
        assert!(hits.iter().all(|&h| h > 0), "{hits:?}");
    }

    #[test]
    fn mask_bits_follow_ardupilot() {
        let mut mask = [0u8; 10];
        mask[0] = 0b0000_0101;
        mask[9] = 0b1000_0000;
        let on: Vec<usize> = (0..SECTIONS).filter(|&i| covered(&mask, i)).collect();
        assert_eq!(on, vec![0, 2, 79]);
        assert_eq!(covered_count(&mask), 3);
        assert_eq!(covered_count(&[0xFF; 10]), 80);
        assert_eq!(covered_count(&[0; 10]), 0);
        assert!(!covered(&[0xFF; 10], SECTIONS));
    }

    #[test]
    fn nearest_missing_is_the_closest_uncovered_center() {
        let mask = full_except(&[12, 47]);
        let c = center(47);
        let k = unit(cross(c, [1.0, 0.0, 0.0])).unwrap();
        let dir = rotate(c, k, 3.0);
        assert!((angle_deg(c, dir).unwrap() - 3.0).abs() < 1e-9);
        assert_eq!(nearest_missing(&mask, dir), Some(47));
        assert_eq!(nearest_missing(&mask, center(12)), Some(12));
        assert_eq!(nearest_missing(&[0xFF; 10], dir), None);
        assert_eq!(nearest_missing(&mask, [0.0; 3]), None);
        assert_eq!(nearest_missing(&mask, [f64::INFINITY, 0.0, 0.0]), None);
        assert_eq!(nearest_missing(&mask, [f64::NAN, 0.0, 1.0]), None);
    }

    #[test]
    fn nearest_missing_tells_apart_adjacent_sections() {
        // 52 (triangolo medio di T_13) e 53 (il suo angolo in a) sono
        // adiacenti. Sull'arco fra i due centri, al 60 % verso il 53, il
        // più vicino è il 53; al 40 % il 52.
        let mask = full_except(&[52, 53]);
        let (c52, c53) = (center(52), center(53));
        let axis = unit(cross(c52, c53)).unwrap();
        let gap = angle_deg(c52, c53).unwrap();
        assert_eq!(
            nearest_missing(&mask, rotate(c52, axis, 0.6 * gap)),
            Some(53)
        );
        assert_eq!(
            nearest_missing(&mask, rotate(c52, axis, 0.4 * gap)),
            Some(52)
        );
    }

    #[test]
    fn nearest_missing_takes_the_first_on_a_tie() {
        // I centri dei settori 53 (W_1 di T_13) e 73 (W_1 di T_18) sono
        // unit(1,5, g/2, z) e unit(−1,5, −g/2, z), con lo stesso z: rispetto
        // a +Z sono esattamente alla stessa distanza, anche in virgola
        // mobile (stessi moduli, stessa norma). Vince il primo, il 53.
        let mask = full_except(&[53, 73]);
        let z = [0.0, 0.0, 1.0];
        assert_eq!(dot(center(53), z), dot(center(73), z));
        assert_eq!(nearest_missing(&mask, z), Some(53));
    }

    #[test]
    fn direction_words() {
        let w = |v: V3| body_direction_words(v).unwrap();
        assert_eq!(w([0.0, 0.0, 1.0]), "la pancia");
        assert_eq!(w([1.0, 0.0, 0.0]), "il muso");
        assert_eq!(w([-1.0, 0.0, 0.0]), "la coda");
        assert_eq!(w([0.0, 1.0, 0.0]), "il fianco destro");
        assert_eq!(w([0.0, -1.0, 0.0]), "il fianco sinistro");
        assert_eq!(w([0.0, 0.0, -1.0]), "il dorso");
        assert_eq!(w(unit([1.0, 0.0, 1.0]).unwrap()), "il muso e la pancia");
        // La norma non conta.
        assert_eq!(w([0.0, 0.0, 250.0]), "la pancia");
        // Il secondo semiasse entra da 0,38 in su.
        assert_eq!(w([0.92, -0.38, 0.0]), "il muso e il fianco sinistro");
        assert_eq!(w([0.93, 0.0, -0.37]), "il muso");
        assert_eq!(body_direction_words([0.0; 3]), None);
        assert_eq!(body_direction_words([f64::INFINITY, 0.0, 0.0]), None);
    }

    #[test]
    fn hint_text() {
        // Il settore 53 = (a, m_a, m_c) di T_13 ha un vertice in +Z; il suo
        // centro è unit(a + m_a + m_c) = unit(1,5, g/2, 2g + (g+1)/2)
        // ≈ (0,309, 0,167, 0,936): la pancia, e le altre componenti sono
        // sotto 0,38.
        let mask = full_except(&[53]);
        let field = [0.0, 0.0, 480.0];
        let h = hint(&mask, field).unwrap();
        assert_eq!(h.section, 53);
        assert_eq!(
            h.text,
            "Punta la pancia del drone dove punta il campo magnetico: \
             a nord e, nell'emisfero nord, in basso"
        );
        assert_eq!(h.target, center(53));

        assert_eq!(hint(&[0xFF; 10], field), None);
        assert_eq!(hint(&mask, [0.0; 3]), None);
        assert_eq!(hint(&mask, [f64::NAN, 0.0, 1.0]), None);
    }

    /// Il suggerimento per un settore scelto da fuori (la guida dei
    /// movimenti): quel settore, anche se non è il mancante più vicino; con
    /// il più vicino è `hint`.
    #[test]
    fn hint_to_a_chosen_section() {
        let field = [0.0, 0.0, 480.0];
        let h = hint_to(field, 13).unwrap();
        assert_eq!(h.section, 13);
        assert_eq!(h.target, center(13));
        let mask = full_except(&[53, 13]);
        assert_eq!(hint(&mask, field), hint_to(field, 53));
        assert_eq!(hint_to(field, SECTIONS), None);
        assert_eq!(hint_to([0.0; 3], 13), None);
    }

    #[test]
    fn opposite_sections_give_different_sentences() {
        // Il verso conta: il settore opposto (i + 40) si copre puntando la
        // parte opposta del drone. Che le parole cambino agli antipodi lo
        // prova `assert_ne!` (passerebbe anche con una frase senza verso,
        // perché le parole dei semiassi cambiano segno); che la frase dica il
        // verso lungo il campo lo provano le due `contains` qui e la stringa
        // esatta di `hint_text`.
        for i in 0..SECTIONS / 2 {
            let j = i + 40;
            let text = |s: usize| hint(&full_except(&[s]), center(s)).unwrap().text;
            let (ti, tj) = (text(i), text(j));
            assert_ne!(ti, tj, "settori {i} e {j}");
            for t in [&ti, &tj] {
                assert!(t.contains("dove punta il campo magnetico"), "{t}");
            }
        }
    }

    #[test]
    fn rotations_bring_the_field_onto_the_target() {
        // Controllo indipendente dalla formula di produzione: con Rodrigues.
        // Il campo è fisso nel mondo; se il drone gira di θ intorno a un
        // asse k del corpo, il campo visto dal corpo gira di −θ intorno a k.
        for (missing, field) in [
            (53, [0.0, 0.0, 480.0]),
            (12, [120.0, -40.0, 430.0]),
            (31, [-200.0, 150.0, 60.0]),
        ] {
            let h = hint(&full_except(&[missing]), field).unwrap();
            let k = h.drone_axis.unwrap();
            assert!((norm(k) - 1.0).abs() < 1e-12);
            let f = unit(field).unwrap();
            // Il drone gira di `angle_deg` intorno a `drone_axis`.
            let seen = rotate(f, k, -h.angle_deg);
            assert!(norm(sub(seen, h.target)) < 1e-9, "{missing}: {seen:?}");
            // Lo stesso, dal lato del campo: il vettore gira in verso opposto.
            let field_turned = rotate(f, scale(k, -1.0), h.angle_deg);
            assert!(norm(sub(field_turned, h.target)) < 1e-9, "{missing}");
            // Il verso sbagliato non ci arriva.
            assert!(norm(sub(rotate(f, k, h.angle_deg), h.target)) > 1e-3);
        }
    }

    #[test]
    fn no_axis_when_field_and_target_are_parallel_or_opposite() {
        // Campo sul centro del settore mancante: niente da girare.
        let h = hint(&full_except(&[5]), scale(center(5), 300.0)).unwrap();
        assert!(h.angle_deg < 1e-6, "{}", h.angle_deg);
        assert_eq!(h.drone_axis, None);
        // Campo opposto all'unico settore mancante: 180°, asse qualsiasi.
        let h = hint(&full_except(&[5]), scale(center(5), -300.0)).unwrap();
        assert!((h.angle_deg - 180.0).abs() < 1e-6, "{}", h.angle_deg);
        assert_eq!(h.drone_axis, None);
    }
}
