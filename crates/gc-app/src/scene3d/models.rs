//! I modelli 3D che vestono il Giardino (`gc_core::training::Dressing`): file GLB di
//! Kenney (CC0), incorporati nell'eseguibile; provenienza e licenza in
//! `assets/models/PROVENIENZA.md`.
//!
//! Un modello si legge una volta sola (`baked`), alla prima scena che lo usa, e diventa
//! una maglia nel riferimento NED con i colori già decisi per vertice: le auto prendono
//! il colore dalla tavolozza del Car Kit (`colormap.png`) alle coordinate della texture,
//! le piante dal tema (`Ink::Theme`: il legno dei materiali che si chiamano `wood…`, il
//! materiale della pianta tutto il resto), così seguono i due temi come i pezzi che
//! sostituiscono. La scheda video non riceve texture: solo vertici colorati, come il
//! resto della scena.
//!
//! Gli assi: glTF ha y in alto e z in avanti, x a sinistra; il NED ha x a nord, y a est
//! e z in basso. Il davanti del modello va a nord: `(n, e, d) = (z, -x, -y)`, una
//! rotazione (determinante 1), quindi le normali girano con la stessa matrice.
//!
//! `fit` mette un modello nel parallelepipedo dei pezzi che veste, con una scala per
//! asse: quello che si vede riempie quello che si urta.
//!
//! Un file che non si legge (non succede: le prove li leggono tutti) lascia il modello
//! assente: la scena disegna i pezzi di sempre.

use std::collections::HashMap;
use std::sync::OnceLock;

use gc_core::training::{garden_dressing, Dressing, Material, Model};
use glam::{Mat3, Mat4, Vec3};

use super::mesh::{rgba, Finish, Mesh, Vertex};
use super::SceneStyle;

/// La tavolozza delle auto del Car Kit.
const COLORMAP: &[u8] = include_bytes!("../../../../assets/models/colormap.png");

/// Il file di un modello e da dove prende i colori.
fn source(model: Model) -> (&'static [u8], Paint) {
    match model {
        Model::Sedan => (
            include_bytes!("../../../../assets/models/sedan.glb"),
            Paint::Palette,
        ),
        Model::Suv => (
            include_bytes!("../../../../assets/models/suv.glb"),
            Paint::Palette,
        ),
        Model::Hatchback => (
            include_bytes!("../../../../assets/models/hatchback-sports.glb"),
            Paint::Palette,
        ),
        Model::Cedar => (
            include_bytes!("../../../../assets/models/tree_pineGroundA.glb"),
            Paint::Plant(Material::Conifer),
        ),
        Model::Pine => (
            include_bytes!("../../../../assets/models/tree_pineTallA_detailed.glb"),
            Paint::Plant(Material::Conifer),
        ),
    }
}

/// Tutti i modelli.
pub(super) const ALL: [Model; 5] = [
    Model::Sedan,
    Model::Suv,
    Model::Hatchback,
    Model::Cedar,
    Model::Pine,
];

/// Da dove un modello prende i colori.
#[derive(Debug, Clone, Copy)]
enum Paint {
    /// Dalla tavolozza, alle coordinate della texture.
    Palette,
    /// Dal tema: legno per i materiali `wood…`, il materiale dato per il resto.
    Plant(Material),
}

/// Il colore di un vertice: fisso (dalla tavolozza) o il colore di un materiale del tema.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) enum Ink {
    Fixed([f32; 4]),
    Theme(Material),
}

/// Un modello letto: i triangoli nel riferimento NED, nelle unità del file.
#[derive(Debug, Clone, PartialEq)]
pub(super) struct Baked {
    positions: Vec<Vec3>,
    normals: Vec<Vec3>,
    inks: Vec<Ink>,
    indices: Vec<u32>,
    lo: Vec3,
    hi: Vec3,
}

impl Baked {
    /// La maglia del modello stirata nel parallelepipedo `lo`..`hi` (metri NED), una
    /// scala per asse; le normali seguono la scala (inversa trasposta) e restano unitarie.
    pub(super) fn fit(&self, lo: Vec3, hi: Vec3, style: &SceneStyle) -> Mesh {
        let size = self.hi - self.lo;
        let scale = Vec3::select(size.cmpgt(Vec3::splat(1.0e-6)), (hi - lo) / size, Vec3::ONE);
        let vertices = self
            .positions
            .iter()
            .zip(&self.normals)
            .zip(&self.inks)
            .map(|((p, n), ink)| {
                let (color, finish) = match *ink {
                    Ink::Fixed(c) => (c, Finish::Plain),
                    Ink::Theme(m) => (rgba(style.material(m)), Finish::of(m)),
                };
                Vertex {
                    pos: lo + (*p - self.lo) * scale,
                    normal: (*n / scale).normalize_or_zero(),
                    color,
                    finish,
                }
            })
            .collect();
        Mesh {
            vertices,
            indices: self.indices.clone(),
        }
    }

    /// I triangoli.
    #[cfg(test)]
    pub(super) fn triangles(&self) -> usize {
        self.indices.len() / 3
    }
}

/// Il modello letto, `None` se il file non si legge. Letto una volta sola.
pub(super) fn baked(model: Model) -> Option<&'static Baked> {
    static ALL_BAKED: OnceLock<HashMap<Model, Baked>> = OnceLock::new();
    ALL_BAKED
        .get_or_init(|| {
            let palette = image::load_from_memory_with_format(COLORMAP, image::ImageFormat::Png)
                .ok()
                .map(|i| i.to_rgba8());
            ALL.into_iter()
                .filter_map(|m| {
                    let (bytes, paint) = source(m);
                    read(bytes, paint, palette.as_ref()).map(|b| (m, b))
                })
                .collect()
        })
        .get(&model)
}

/// I vestiti del Giardino (`garden_dressing`), calcolati una volta sola.
pub(super) fn garden() -> &'static [Dressing] {
    static GARDEN: OnceLock<Vec<Dressing>> = OnceLock::new();
    GARDEN.get_or_init(garden_dressing)
}

/// Dal riferimento di glTF a quello NED: `(n, e, d) = (z, -x, -y)`.
fn ned(v: Vec3) -> Vec3 {
    Vec3::new(v.z, -v.x, -v.y)
}

/// Il colore della tavolozza a `uv` (il pixel più vicino, coordinate ripetute).
fn sample(palette: &image::RgbaImage, uv: [f32; 2]) -> [f32; 4] {
    let (w, h) = palette.dimensions();
    let texel = |t: f32, n: u32| ((t.rem_euclid(1.0) * n as f32) as u32).min(n - 1);
    let p = palette.get_pixel(texel(uv[0], w), texel(uv[1], h)).0;
    p.map(|b| f32::from(b) / 255.0)
}

/// Legge un GLB: tutti i nodi della prima scena con le loro trasformazioni, solo i
/// triangoli. `None` se il file non si legge, se una primitiva non ha le posizioni o
/// se le auto non hanno la tavolozza o le coordinate della texture.
fn read(bytes: &[u8], paint: Paint, palette: Option<&image::RgbaImage>) -> Option<Baked> {
    let gltf = gltf::Gltf::from_slice(bytes).ok()?;
    let blob = gltf.blob.as_deref();
    let mut out = Baked {
        positions: Vec::new(),
        normals: Vec::new(),
        inks: Vec::new(),
        indices: Vec::new(),
        lo: Vec3::splat(f32::INFINITY),
        hi: Vec3::splat(f32::NEG_INFINITY),
    };
    let scene = gltf.default_scene().or_else(|| gltf.scenes().next())?;
    let mut todo: Vec<(gltf::Node, Mat4)> = scene.nodes().map(|n| (n, Mat4::IDENTITY)).collect();
    while let Some((node, parent)) = todo.pop() {
        let m = parent * Mat4::from_cols_array_2d(&node.transform().matrix());
        let normal_m = Mat3::from_mat4(m).inverse().transpose();
        if let Some(mesh) = node.mesh() {
            for prim in mesh.primitives() {
                if prim.mode() != gltf::mesh::Mode::Triangles {
                    continue;
                }
                let reader = prim.reader(|b| match b.source() {
                    gltf::buffer::Source::Bin => blob,
                    gltf::buffer::Source::Uri(_) => None,
                });
                let positions: Vec<Vec3> = reader.read_positions()?.map(Vec3::from).collect();
                let normals: Vec<Vec3> = reader.read_normals()?.map(Vec3::from).collect();
                let inks: Vec<Ink> = match paint {
                    Paint::Palette => {
                        let palette = palette?;
                        reader
                            .read_tex_coords(0)?
                            .into_f32()
                            .map(|uv| Ink::Fixed(sample(palette, uv)))
                            .collect()
                    }
                    Paint::Plant(m) => {
                        let wood = prim
                            .material()
                            .name()
                            .is_some_and(|n| n.to_ascii_lowercase().starts_with("wood"));
                        vec![Ink::Theme(if wood { Material::Wood } else { m }); positions.len()]
                    }
                };
                if normals.len() != positions.len() || inks.len() != positions.len() {
                    return None;
                }
                let base = out.positions.len() as u32;
                let count = positions.len() as u32;
                let indices: Vec<u32> = match reader.read_indices() {
                    Some(i) => i.into_u32().collect(),
                    None => (0..count).collect(),
                };
                if !indices.len().is_multiple_of(3) || indices.iter().any(|i| *i >= count) {
                    return None;
                }
                for (p, n) in positions.iter().zip(&normals) {
                    let p = ned(m.transform_point3(*p));
                    out.lo = out.lo.min(p);
                    out.hi = out.hi.max(p);
                    out.positions.push(p);
                    out.normals.push(ned(normal_m * *n).normalize_or_zero());
                }
                out.inks.extend(inks);
                out.indices.extend(indices.into_iter().map(|i| base + i));
            }
        }
        todo.extend(node.children().map(|c| (c, m)));
    }
    (!out.indices.is_empty() && out.lo.is_finite() && out.hi.is_finite()).then_some(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::theme::{tokens, ThemeKind};

    fn style() -> SceneStyle {
        SceneStyle::new(&tokens(ThemeKind::Dark))
    }

    /// Tutti i modelli si leggono, hanno triangoli e un ingombro con le tre misure, e i
    /// loro colori sono numeri fra 0 e 1.
    #[test]
    fn every_model_reads() {
        for m in ALL {
            let b = baked(m).unwrap_or_else(|| panic!("{m:?} non si legge"));
            assert!(b.triangles() > 20, "{m:?}: {}", b.triangles());
            let size = b.hi - b.lo;
            assert!(size.min_element() > 0.01, "{m:?}: {size}");
            assert!(
                b.normals.iter().all(|n| (n.length() - 1.0).abs() < 1.0e-3),
                "{m:?}"
            );
            for ink in &b.inks {
                if let Ink::Fixed(c) = ink {
                    assert!(c.iter().all(|x| (0.0..=1.0).contains(x)), "{m:?}");
                }
            }
        }
    }

    /// Le auto sono più lunghe (verso nord) che larghe e più larghe che alte, e
    /// stanno sopra la terra; gli alberi sono più alti che larghi: gli assi di glTF
    /// arrivano giusti nel NED.
    #[test]
    fn models_stand_upright_and_cars_point_north() {
        for m in [Model::Sedan, Model::Suv, Model::Hatchback] {
            let s = baked(m).unwrap().hi - baked(m).unwrap().lo;
            assert!(s.x > s.y && s.y > 0.0, "{m:?}: {s}");
            assert!(s.x > s.z, "{m:?}: {s}");
        }
        for m in [Model::Cedar, Model::Pine] {
            let b = baked(m).unwrap();
            let s = b.hi - b.lo;
            assert!(s.z > s.x && s.z > s.y, "{m:?}: {s}");
            // In alto è -d: la punta (il minimo di d) è stretta, la base larga.
            let spread = |near: f32| {
                let xs = b
                    .positions
                    .iter()
                    .filter(|p| (p.z - near).abs() < 0.1 * s.z);
                let (lo, hi) = xs.fold((f32::MAX, f32::MIN), |(l, h), p| (l.min(p.x), h.max(p.x)));
                hi - lo
            };
            assert!(
                spread(b.lo.z) < 0.3 * s.x,
                "{m:?}: punta {}",
                spread(b.lo.z)
            );
            assert!(spread(b.lo.z) < spread(b.hi.z), "{m:?}: capovolto");
        }
    }

    /// Le piante prendono i colori del tema (legno per il tronco), le auto dalla
    /// tavolozza: più di un colore per auto.
    #[test]
    fn plants_follow_the_theme_and_cars_the_palette() {
        let st = style();
        let pine = baked(Model::Pine).unwrap();
        assert!(pine.inks.contains(&Ink::Theme(Material::Wood)));
        assert!(pine.inks.contains(&Ink::Theme(Material::Conifer)));
        // Il cedro non ha tronco: i rami arrivano a terra, come il cono che urta.
        let cedar = baked(Model::Cedar).unwrap();
        assert!(cedar
            .inks
            .iter()
            .all(|i| *i == Ink::Theme(Material::Conifer)));
        let fitted = cedar.fit(Vec3::ZERO, Vec3::ONE, &st);
        assert!(fitted.vertices.iter().all(|v| v.color == rgba(st.conifer)));
        assert!(fitted.vertices.iter().all(|v| v.finish == Finish::Grain));
        let car = baked(Model::Sedan).unwrap();
        let mut colors: Vec<[u32; 4]> = car
            .inks
            .iter()
            .map(|i| match i {
                Ink::Fixed(c) => c.map(|x| (x * 255.0).round() as u32),
                Ink::Theme(_) => panic!("auto con un colore del tema"),
            })
            .collect();
        colors.sort_unstable();
        colors.dedup();
        assert!(colors.len() >= 4, "{colors:?}");
    }

    /// `fit` riempie esattamente il parallelepipedo dato, e le normali restano unitarie.
    #[test]
    fn fit_fills_the_box() {
        let (lo, hi) = (Vec3::new(-2.0, 19.4, -1.4), Vec3::new(2.3, 21.2, 0.0));
        for m in ALL {
            let mesh = baked(m).unwrap().fit(lo, hi, &style());
            let (blo, bhi) = mesh.bounds().unwrap();
            assert!((blo - lo).abs().max_element() < 1.0e-4, "{m:?}: {blo} {lo}");
            assert!((bhi - hi).abs().max_element() < 1.0e-4, "{m:?}: {bhi} {hi}");
            for v in &mesh.vertices {
                assert!((v.normal.length() - 1.0).abs() < 1.0e-3, "{m:?}");
            }
        }
    }

    /// Un file rotto non è un modello: niente panico, il pezzo resta quello di sempre.
    #[test]
    fn a_broken_file_is_no_model() {
        assert!(read(b"glTF rotto", Paint::Plant(Material::Leaf), None).is_none());
        let (bytes, _) = source(Model::Sedan);
        assert!(
            read(bytes, Paint::Palette, None).is_none(),
            "auto senza tavolozza"
        );
        assert!(read(&bytes[..bytes.len() / 2], Paint::Palette, None).is_none());
    }

    /// I vestiti sono quelli del Giardino del core.
    #[test]
    fn the_garden_dressing_is_the_core_one() {
        assert_eq!(garden(), &garden_dressing()[..]);
    }
}
