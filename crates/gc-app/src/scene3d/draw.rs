//! Il disegno della scena di addestramento: la matrice di vista, le uniformi, le
//! pipeline, la mappa d'ombra del sole e gli strati (`mesh::Layer`) nel bersaglio della
//! vista.
//!
//! `Frame` è tutto quello che serve a disegnare una scena in un quadro, già in byte:
//! le uniformi, i vertici, gli indici e gli intervalli degli strati. Due scene uguali
//! danno due `Frame` uguali, e `SceneGpu` non riscrive i buffer né rende di nuovo la
//! scena (`generation`). Le pipeline della vista hanno la profondità del bersaglio
//! (`Depth32Float`, **invertita**: il vicino vale 1, l'infinito 0, pulita a 0 e
//! provata con `Greater`) e l'antialiasing 4× e non scartano le facce:
//!
//! - il cielo (`fs_sky`) per primo, dietro a tutto: un triangolo che copre lo schermo,
//!   senza profondità, con il colore dall'orizzonte allo zenit e il sole;
//! - la terra scrive la profondità e fa l'erba e la griglia nel fragment shader;
//! - i solidi opachi (mondo, modelli, drone, linea a piombo) scrivono la profondità;
//! - l'ombra del drone e i dischi delle eliche si mescolano al colore sotto con la
//!   trasparenza, provano la profondità e non la scrivono.
//!
//! **Il sole.** La luce viene da `LIGHT`, sempre la stessa. Prima della vista, quando
//! la scena cambia, un passo a parte (`shadow_pass`) rende la profondità dei solidi
//! opachi vista dal sole in una mappa d'ombra (`SHADOW_SIZE` pixel di lato, un quadrato
//! di `2 * SHADOW_HALF_M` metri attorno alla piazzola: tutto il Giardino coi palazzi),
//! con la profondità normale (pulita a 1, `Less`). La terra, i solidi e i segni a terra
//! la leggono (3 × 3 letture con il confronto) e al buio restano con la sola luce
//! d'ambiente; i pezzi trasparenti non fanno ombra e non la ricevono. Fuori dalla mappa
//! è tutto al sole. **La foschia** porta i colori verso l'orizzonte con la distanza
//! (`FOG_M`, a campana: niente da vicino), e la terra sparisce nell'orizzonte prima del
//! suo bordo.
//!
//! La matrice è `camera::rh::proj::directx::perspective_infinite_reverse` (profondità
//! da 1 a 0, come wgpu) per `camera::rh::view::look_to_mat4` con «su» = `-d`; vicino a
//! 0,1 m, lontano all'infinito. Perché invertita: la profondità normale darebbe a un
//! segno a terra di 3 mm, a 45 m, soli 3 ulp di `f32` (1,9e-7 in profondità) e farebbe
//! sfarfallare il confine e la piazzola; con la profondità invertita lo stesso
//! millimetro vale centinaia di ulp, perché i numeri vicini a 0 hanno la precisione
//! fitta. La prova WARP a 45 m (`ground_marks_hold_at_45_m`) la fissa.

use std::ops::Range;

use eframe::egui::{Color32, Pos2, Vec2};
use eframe::egui_wgpu::wgpu;
use gc_core::training::camera::Eye;
use gc_core::training::P3;
use glam::{Mat4, Vec3, Vec4};

use super::mesh::{self, rgba, Layer, VERTEX_BYTES};
use super::{guarded, target, Scene, Unavailable};

/// Lo shader della scena.
const SHADER: &str = include_str!("shader.wgsl");

/// La direzione verso la luce, in NED: un po' da sud-est e dall'alto. Unitaria.
pub(super) const LIGHT: Vec3 = Vec3::new(-0.3302, 0.4403, -0.8348);
/// La luce d'ambiente: la parte di colore che resta alle facce senza luce e in ombra.
pub(crate) const AMBIENT: f32 = 0.55;
/// Quanto l'orizzonte va verso il bianco della foschia rispetto al cielo del tema
/// (`train-sky`, lo zenit). Scelta del programma, solo aspetto.
const HAZE: f32 = 0.45;
/// La distanza della foschia, in metri: a questa distanza un colore è per il 63 %
/// quello dell'orizzonte (a 100 m il 3 %, a 1200 m tutto). Scelta del programma.
pub(super) const FOG_M: f32 = 600.0;

/// Il lato della mappa d'ombra in pixel e mezzo lato del quadrato che copre, in metri:
/// 6 cm per pixel. Scelta del programma: il Giardino coi palazzi sta dentro.
pub(super) const SHADOW_SIZE: u32 = 2048;
pub(super) const SHADOW_HALF_M: f32 = 64.0;
/// Dove sta l'occhio del sole, in metri dalla piazzola verso la luce, e fin dove vede:
/// oltre la cima dei palazzi e oltre la terra dall'altra parte del quadrato.
const SUN_DISTANCE_M: f32 = 150.0;
const SUN_FAR_M: f32 = 300.0;
/// La profondità della mappa d'ombra.
const SHADOW_FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Depth32Float;

/// Il piano vicino, in metri (il lontano è all'infinito).
const NEAR_M: f32 = 0.1;
/// I limiti del campo visivo verticale che la matrice accetta, in gradi: un `Eye`
/// costruito a mano può avere qualunque numero; da `eye` esce fra 10° e 60°.
const VFOV_RANGE_DEG: (f32, f32) = (1.0, 120.0);
/// Il campo visivo di un `Eye` che non ne ha uno finito.
const VFOV_FALLBACK_DEG: f32 = 60.0;
/// Uno sguardo più vicino di così alla verticale (gradi) non può avere la terra
/// sotto, «su» = `-d`: la matrice prende il nord. Il core non lo produce mai (`Eye`
/// sta a 2° dalla verticale almeno).
const NEARLY_VERTICAL_DEG: f32 = 1.0;
/// Un'uscita di coordinate oltre questo (metri) vale quanto questo: le matrici
/// restano finite anche con un `Eye` enorme.
const COORD_LIMIT_M: f32 = 1.0e5;

/// I byte delle uniformi (`Globals` dello shader): tre matrici (vista, la sua inversa,
/// sole), sei vettori dei colori e della luce, l'occhio con la foschia.
pub(super) const GLOBALS_BYTES: usize = 3 * MATRIX_BYTES + LIGHTS_BYTES + 4 * 4;
/// Una matrice: 16 `f32`.
const MATRIX_BYTES: usize = 4 * 16;
/// I sei vettori che non dipendono dall'occhio: luce, terra, griglia, griglia da 5 m,
/// zenit e orizzonte.
const LIGHTS_BYTES: usize = 6 * 4 * 4;

/// Una coordinata finita e limitata; non finita vale 0.
fn tame(v: f32) -> f32 {
    if v.is_finite() {
        v.clamp(-COORD_LIMIT_M, COORD_LIMIT_M)
    } else {
        0.0
    }
}

fn tame3(p: P3) -> Vec3 {
    Vec3::new(tame(p.n), tame(p.e), tame(p.d))
}

/// La matrice dalla scena allo spazio dell'occhio (destro, y in alto, guarda lungo
/// -z). Sempre finita: un `Eye` con numeri non finiti o con l'occhio sul bersaglio
/// guarda a nord; uno sguardo quasi verticale tiene il nord in alto sullo schermo (il
/// core non produce mai occhi così, `Eye::target`).
fn view_matrix(eye: &Eye) -> Mat4 {
    let pos = tame3(eye.pos);
    let mut dir = tame3(eye.target) - pos;
    if dir.length() < 1.0e-4 {
        dir = Vec3::X;
    }
    let dir = dir.normalize();
    let up = if dir.z.abs() > NEARLY_VERTICAL_DEG.to_radians().cos() {
        // Quasi verticale: il nord è «su» sullo schermo.
        Vec3::X
    } else {
        Vec3::NEG_Z
    };
    glam::camera::rh::view::look_to_mat4(pos, dir, up)
}

/// La matrice dalla scena al ritaglio per `eye` e `aspect` (larghezza su altezza del
/// rettangolo; non valido vale 1): la vista e la prospettiva con la profondità
/// invertita.
pub(super) fn view_proj(eye: &Eye, aspect: f32) -> Mat4 {
    let aspect = if aspect.is_finite() && aspect > 0.0 {
        aspect.clamp(0.1, 10.0)
    } else {
        1.0
    };
    let vfov = if eye.vfov_deg.is_finite() {
        eye.vfov_deg.clamp(VFOV_RANGE_DEG.0, VFOV_RANGE_DEG.1)
    } else {
        VFOV_FALLBACK_DEG
    };
    glam::camera::rh::proj::directx::perspective_infinite_reverse(vfov.to_radians(), aspect, NEAR_M)
        * view_matrix(eye)
}

/// La matrice dalla scena al ritaglio della luce del sole: guarda lungo `-LIGHT` da
/// `SUN_DISTANCE_M` metri, un quadrato di `2 * SHADOW_HALF_M` metri con la profondità
/// normale (0 vicino al sole, 1 a `SUN_FAR_M`).
pub(super) fn sun_proj() -> Mat4 {
    let h = SHADOW_HALF_M;
    glam::camera::rh::proj::directx::orthographic(-h, h, -h, h, 0.0, SUN_FAR_M)
        * glam::camera::rh::view::look_to_mat4(LIGHT * SUN_DISTANCE_M, -LIGHT, Vec3::X)
}

/// L'orizzonte del cielo `sky` (lo zenit): verso il bianco della foschia di `HAZE`.
pub(super) fn horizon(sky: Color32) -> Color32 {
    let [r, g, b, _] = sky.to_array();
    let haze = |c: u8| (f32::from(c) + (255.0 - f32::from(c)) * HAZE).round() as u8;
    Color32::from_rgb(haze(r), haze(g), haze(b))
}

/// Verso dove sta `p` sullo schermo, visto dal centro del rettangolo: un versore con
/// x a destra e y in basso, come le coordinate di `project_point`; vale anche per un
/// punto fuori dal campo o dietro l'occhio (è il verso in cui girare lo sguardo per
/// portarlo in vista). Non dipende dall'aspetto: le scale di x e di y sono uguali in
/// pixel. `None` se `p` non è finito o sta sull'asse dello sguardo (davanti o dietro,
/// nessun verso).
pub(super) fn direction_point(eye: &Eye, p: P3) -> Option<Vec2> {
    if !p.is_finite() {
        return None;
    }
    let cam = view_matrix(eye) * Vec4::new(p.n, p.e, p.d, 1.0);
    let (x, y) = (cam.x, -cam.y);
    let len = x.hypot(y);
    (len.is_finite() && len > 1.0e-6).then(|| Vec2::new(x / len, y / len))
}

/// Dove cade `p` nel rettangolo della vista, in coordinate unitarie (0,0 l'angolo in
/// alto a sinistra, 1,1 quello in basso a destra; fuori da 0..1 se cade fuori dal
/// campo); `None` se è dietro l'occhio, davanti al piano vicino o non finito.
pub(super) fn project_point(eye: &Eye, aspect: f32, p: P3) -> Option<Pos2> {
    if !p.is_finite() {
        return None;
    }
    let clip = view_proj(eye, aspect) * Vec4::new(p.n, p.e, p.d, 1.0);
    if !(clip.w.is_finite() && clip.w > NEAR_M) {
        return None;
    }
    let (x, y) = (clip.x / clip.w, clip.y / clip.w);
    (x.is_finite() && y.is_finite()).then(|| Pos2::new((x + 1.0) / 2.0, (1.0 - y) / 2.0))
}

/// Tutto quello che serve a disegnare una scena in un quadro.
#[derive(Debug, Clone, PartialEq)]
pub(super) struct Frame {
    /// Il fondo: il cielo.
    pub clear: Color32,
    /// L'occhio: la matrice dipende dall'aspetto del bersaglio, che si sa solo al
    /// momento di disegnare (`globals`).
    eye: Eye,
    /// Luce e colori della terra, della griglia e del cielo (sei vettori), in byte.
    lights: [u8; LIGHTS_BYTES],
    vertices: Vec<u8>,
    indices: Vec<u8>,
    ranges: Vec<(Layer, Range<u32>)>,
}

impl Frame {
    /// Il quadro di `scene`.
    pub(super) fn new(scene: &Scene) -> Frame {
        let meshes = mesh::build(scene);
        let (all, ranges) = meshes.packed();
        let mut vertices = Vec::with_capacity(all.vertices.len() * VERTEX_BYTES);
        for v in &all.vertices {
            v.write(&mut vertices);
        }
        let indices = all.indices.iter().flat_map(|i| i.to_le_bytes()).collect();
        let style = &scene.style;
        // Senza griglia i filetti sono trasparenti: lo shader li stende con l'opacità del
        // loro colore.
        let (grid, grid_major) = if scene.grid {
            (style.grid, style.grid_major)
        } else {
            (Color32::TRANSPARENT, Color32::TRANSPARENT)
        };
        let light = Vec4::new(LIGHT.x, LIGHT.y, LIGHT.z, AMBIENT);
        let mut lights = [0; LIGHTS_BYTES];
        let floats = light
            .to_array()
            .into_iter()
            .chain(rgba(style.ground))
            .chain(rgba(grid))
            .chain(rgba(grid_major))
            .chain(rgba(style.sky))
            .chain(rgba(horizon(style.sky)));
        for (chunk, f) in lights.chunks_mut(4).zip(floats) {
            chunk.copy_from_slice(&f.to_le_bytes());
        }
        Frame {
            clear: style.sky,
            eye: scene.eye,
            lights,
            vertices,
            indices,
            ranges,
        }
    }
}

impl Frame {
    /// Le uniformi per un bersaglio con `aspect` (larghezza su altezza dei pixel usati).
    fn globals(&self, aspect: f32) -> [u8; GLOBALS_BYTES] {
        let view = view_proj(&self.eye, aspect);
        let eye = tame3(self.eye.pos);
        let mut globals = [0; GLOBALS_BYTES];
        let mut put = |at: usize, floats: &[f32]| {
            for (k, f) in floats.iter().enumerate() {
                globals[at + 4 * k..at + 4 * k + 4].copy_from_slice(&f.to_le_bytes());
            }
        };
        put(0, &view.to_cols_array());
        put(MATRIX_BYTES, &view.inverse().to_cols_array());
        put(2 * MATRIX_BYTES, &sun_proj().to_cols_array());
        put(
            3 * MATRIX_BYTES + LIGHTS_BYTES,
            &[eye.x, eye.y, eye.z, FOG_M],
        );
        globals[3 * MATRIX_BYTES..3 * MATRIX_BYTES + LIGHTS_BYTES].copy_from_slice(&self.lights);
        globals
    }
}

/// I buffer dei vertici e degli indici, con la capienza allocata.
struct Buffers {
    vertex: wgpu::Buffer,
    index: wgpu::Buffer,
}

/// La capienza dei buffer cresce a gradini di questi byte: una scena che cambia di un
/// drone non rifà i buffer.
const BUFFER_STEP: u64 = 64 * 1024;

/// Le pipeline, le uniformi, la mappa d'ombra e i buffer della scena.
pub(super) struct SceneGpu {
    sky: wgpu::RenderPipeline,
    ground: wgpu::RenderPipeline,
    opaque: wgpu::RenderPipeline,
    blended: wgpu::RenderPipeline,
    shadow: wgpu::RenderPipeline,
    globals: wgpu::Buffer,
    bind: wgpu::BindGroup,
    /// Le sole uniformi, per il passo della mappa d'ombra (che non può leggerla mentre
    /// la scrive).
    shadow_bind: wgpu::BindGroup,
    shadow_view: wgpu::TextureView,
    /// La mappa d'ombra va rifatta: la scena è cambiata dall'ultimo passo del sole.
    shadow_stale: bool,
    buffers: Option<Buffers>,
    /// Il quadro che i buffer contengono adesso, e le uniformi che portano.
    current: Option<(Frame, [u8; GLOBALS_BYTES])>,
    generation: u64,
}

impl SceneGpu {
    /// Lo shader, le pipeline, le uniformi e la mappa d'ombra, negli ambiti d'errore di
    /// wgpu.
    pub(super) fn new(device: &wgpu::Device) -> Result<SceneGpu, Unavailable> {
        guarded(device, || {
            let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
                label: Some("vista 3D: scena"),
                source: wgpu::ShaderSource::Wgsl(SHADER.into()),
            });
            let uniform = wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::VERTEX_FRAGMENT,
                ty: wgpu::BindingType::Buffer {
                    ty: wgpu::BufferBindingType::Uniform,
                    has_dynamic_offset: false,
                    min_binding_size: None,
                },
                count: None,
            };
            let layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
                label: Some("vista 3D: uniformi e ombra della scena"),
                entries: &[
                    uniform,
                    wgpu::BindGroupLayoutEntry {
                        binding: 1,
                        visibility: wgpu::ShaderStages::FRAGMENT,
                        ty: wgpu::BindingType::Texture {
                            sample_type: wgpu::TextureSampleType::Depth,
                            view_dimension: wgpu::TextureViewDimension::D2,
                            multisampled: false,
                        },
                        count: None,
                    },
                    wgpu::BindGroupLayoutEntry {
                        binding: 2,
                        visibility: wgpu::ShaderStages::FRAGMENT,
                        ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Comparison),
                        count: None,
                    },
                ],
            });
            let shadow_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
                label: Some("vista 3D: uniformi del sole"),
                entries: &[uniform],
            });
            let layout_of = |label: &str, group: &wgpu::BindGroupLayout| {
                device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
                    label: Some(label),
                    bind_group_layouts: &[Some(group)],
                    immediate_size: 0,
                })
            };
            let pipeline_layout = layout_of("vista 3D: scena", &layout);
            let shadow_pipeline_layout = layout_of("vista 3D: sole", &shadow_layout);
            let attributes = wgpu::vertex_attr_array![
                0 => Float32x3,
                1 => Float32x3,
                2 => Float32x4,
                3 => Uint32,
            ];
            let vertex_layouts = [Some(wgpu::VertexBufferLayout {
                array_stride: VERTEX_BYTES as u64,
                step_mode: wgpu::VertexStepMode::Vertex,
                attributes: &attributes,
            })];
            let pipeline = |label: &str,
                            (vertex, buffers): (&str, &[Option<wgpu::VertexBufferLayout>]),
                            fragment: &str,
                            blend: Option<wgpu::BlendState>,
                            depth: (bool, wgpu::CompareFunction)| {
                device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                    label: Some(label),
                    layout: Some(&pipeline_layout),
                    vertex: wgpu::VertexState {
                        module: &shader,
                        entry_point: Some(vertex),
                        compilation_options: wgpu::PipelineCompilationOptions::default(),
                        buffers,
                    },
                    primitive: wgpu::PrimitiveState::default(),
                    depth_stencil: Some(wgpu::DepthStencilState {
                        format: target::DEPTH,
                        depth_write_enabled: Some(depth.0),
                        depth_compare: Some(depth.1),
                        stencil: wgpu::StencilState::default(),
                        bias: wgpu::DepthBiasState::default(),
                    }),
                    multisample: wgpu::MultisampleState {
                        count: target::SAMPLES,
                        mask: !0,
                        alpha_to_coverage_enabled: false,
                    },
                    fragment: Some(wgpu::FragmentState {
                        module: &shader,
                        entry_point: Some(fragment),
                        compilation_options: wgpu::PipelineCompilationOptions::default(),
                        targets: &[Some(wgpu::ColorTargetState {
                            format: target::COLOR,
                            blend,
                            write_mask: wgpu::ColorWrites::ALL,
                        })],
                    }),
                    multiview_mask: None,
                    cache: None,
                })
            };
            let depth = |write| (write, wgpu::CompareFunction::Greater);
            let mesh = ("vs_main", vertex_layouts.as_slice());
            let sky = pipeline(
                "vista 3D: cielo",
                ("vs_sky", &[]),
                "fs_sky",
                None,
                (false, wgpu::CompareFunction::Always),
            );
            let ground = pipeline("vista 3D: terra", mesh, "fs_ground", None, depth(true));
            let opaque = pipeline("vista 3D: solidi", mesh, "fs_mesh", None, depth(true));
            let blended = pipeline(
                "vista 3D: ombra e dischi",
                mesh,
                "fs_glass",
                Some(wgpu::BlendState::ALPHA_BLENDING),
                depth(false),
            );
            let shadow = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some("vista 3D: mappa d'ombra"),
                layout: Some(&shadow_pipeline_layout),
                vertex: wgpu::VertexState {
                    module: &shader,
                    entry_point: Some("vs_shadow"),
                    compilation_options: wgpu::PipelineCompilationOptions::default(),
                    buffers: &vertex_layouts,
                },
                primitive: wgpu::PrimitiveState::default(),
                depth_stencil: Some(wgpu::DepthStencilState {
                    format: SHADOW_FORMAT,
                    depth_write_enabled: Some(true),
                    depth_compare: Some(wgpu::CompareFunction::Less),
                    stencil: wgpu::StencilState::default(),
                    bias: wgpu::DepthBiasState {
                        constant: 2,
                        slope_scale: 2.0,
                        clamp: 0.0,
                    },
                }),
                multisample: wgpu::MultisampleState::default(),
                fragment: None,
                multiview_mask: None,
                cache: None,
            });
            let globals = device.create_buffer(&wgpu::BufferDescriptor {
                label: Some("vista 3D: uniformi della scena"),
                size: GLOBALS_BYTES as u64,
                usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            });
            let shadow_map = device.create_texture(&wgpu::TextureDescriptor {
                label: Some("vista 3D: mappa d'ombra"),
                size: wgpu::Extent3d {
                    width: SHADOW_SIZE,
                    height: SHADOW_SIZE,
                    depth_or_array_layers: 1,
                },
                mip_level_count: 1,
                sample_count: 1,
                dimension: wgpu::TextureDimension::D2,
                format: SHADOW_FORMAT,
                usage: wgpu::TextureUsages::RENDER_ATTACHMENT
                    | wgpu::TextureUsages::TEXTURE_BINDING,
                view_formats: &[],
            });
            let shadow_view = shadow_map.create_view(&wgpu::TextureViewDescriptor::default());
            let compare = device.create_sampler(&wgpu::SamplerDescriptor {
                label: Some("vista 3D: confronto dell'ombra"),
                mag_filter: wgpu::FilterMode::Linear,
                min_filter: wgpu::FilterMode::Linear,
                compare: Some(wgpu::CompareFunction::LessEqual),
                ..Default::default()
            });
            let bind = device.create_bind_group(&wgpu::BindGroupDescriptor {
                label: Some("vista 3D: uniformi e ombra della scena"),
                layout: &layout,
                entries: &[
                    wgpu::BindGroupEntry {
                        binding: 0,
                        resource: globals.as_entire_binding(),
                    },
                    wgpu::BindGroupEntry {
                        binding: 1,
                        resource: wgpu::BindingResource::TextureView(&shadow_view),
                    },
                    wgpu::BindGroupEntry {
                        binding: 2,
                        resource: wgpu::BindingResource::Sampler(&compare),
                    },
                ],
            });
            let shadow_bind = device.create_bind_group(&wgpu::BindGroupDescriptor {
                label: Some("vista 3D: uniformi del sole"),
                layout: &shadow_layout,
                entries: &[wgpu::BindGroupEntry {
                    binding: 0,
                    resource: globals.as_entire_binding(),
                }],
            });
            SceneGpu {
                sky,
                ground,
                opaque,
                blended,
                shadow,
                globals,
                bind,
                shadow_bind,
                shadow_view,
                shadow_stale: true,
                buffers: None,
                current: None,
                generation: 0,
            }
        })
    }

    /// Quante volte la scena è cambiata dal primo quadro: la stessa scena non conta.
    pub(super) fn generation(&self) -> u64 {
        self.generation
    }

    /// Mette `frame` nei buffer se non è quello di adesso, con l'aspetto `aspect`
    /// (larghezza su altezza dei pixel che la scena usa). Un errore della scheda
    /// video (memoria, misura rifiutata) è `Unavailable::Device`, mai un panico.
    pub(super) fn upload(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        frame: &Frame,
        aspect: f32,
    ) -> Result<(), Unavailable> {
        let globals = frame.globals(aspect);
        if self
            .current
            .as_ref()
            .is_some_and(|(f, g)| f == frame && *g == globals)
        {
            return Ok(());
        }
        let grown = |have: Option<u64>, need: usize| -> Option<u64> {
            let need = (need as u64).next_multiple_of(BUFFER_STEP);
            have.is_none_or(|h| h < need).then_some(need)
        };
        let (have_v, have_i) = self.buffers.as_ref().map_or((None, None), |b| {
            (Some(b.vertex.size()), Some(b.index.size()))
        });
        let (grow_v, grow_i) = (
            grown(have_v, frame.vertices.len()),
            grown(have_i, frame.indices.len()),
        );
        if grow_v.is_some() || grow_i.is_some() {
            let buffer = |label, size, usage| {
                device.create_buffer(&wgpu::BufferDescriptor {
                    label: Some(label),
                    size,
                    usage: usage | wgpu::BufferUsages::COPY_DST,
                    mapped_at_creation: false,
                })
            };
            let old = self.buffers.take();
            let (old_v, old_i) = old.map_or((None, None), |b| (Some(b.vertex), Some(b.index)));
            let made = guarded(device, || {
                let vertex = match (grow_v, old_v) {
                    (Some(size), _) => {
                        buffer("vista 3D: vertici", size, wgpu::BufferUsages::VERTEX)
                    }
                    (None, Some(v)) => v,
                    (None, None) => {
                        buffer("vista 3D: vertici", BUFFER_STEP, wgpu::BufferUsages::VERTEX)
                    }
                };
                let index = match (grow_i, old_i) {
                    (Some(size), _) => buffer("vista 3D: indici", size, wgpu::BufferUsages::INDEX),
                    (None, Some(i)) => i,
                    (None, None) => {
                        buffer("vista 3D: indici", BUFFER_STEP, wgpu::BufferUsages::INDEX)
                    }
                };
                Buffers { vertex, index }
            });
            self.current = None;
            self.buffers = Some(made?);
        }
        if let Some(b) = &self.buffers {
            queue.write_buffer(&b.vertex, 0, &frame.vertices);
            queue.write_buffer(&b.index, 0, &frame.indices);
        }
        queue.write_buffer(&self.globals, 0, &globals);
        // L'ombra dipende solo dalla geometria (il sole è fisso): non dalla camera.
        self.shadow_stale |= self.current.as_ref().is_none_or(|(f, _)| {
            f.vertices != frame.vertices || f.indices != frame.indices || f.ranges != frame.ranges
        });
        self.current = Some((frame.clone(), globals));
        self.generation += 1;
        Ok(())
    }

    /// Rende la mappa d'ombra in `encoder` se la scena è cambiata dall'ultima volta: la
    /// profondità dei solidi opachi vista dal sole (`sun_proj`). Prima del passo della
    /// vista, che la legge.
    pub(super) fn shadow_pass(&mut self, encoder: &mut wgpu::CommandEncoder) {
        let (Some(buffers), Some((frame, _))) = (&self.buffers, &self.current) else {
            return;
        };
        if !self.shadow_stale {
            return;
        }
        let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("vista 3D: mappa d'ombra"),
            color_attachments: &[],
            depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                view: &self.shadow_view,
                depth_ops: Some(wgpu::Operations {
                    load: wgpu::LoadOp::Clear(1.0),
                    store: wgpu::StoreOp::Store,
                }),
                stencil_ops: None,
            }),
            timestamp_writes: None,
            occlusion_query_set: None,
            multiview_mask: None,
        });
        pass.set_pipeline(&self.shadow);
        pass.set_bind_group(0, &self.shadow_bind, &[]);
        pass.set_vertex_buffer(0, buffers.vertex.slice(..));
        pass.set_index_buffer(buffers.index.slice(..), wgpu::IndexFormat::Uint32);
        for (layer, range) in &frame.ranges {
            if *layer == Layer::Opaque {
                pass.draw_indexed(range.clone(), 0, 0..1);
            }
        }
        drop(pass);
        self.shadow_stale = false;
    }

    /// Disegna il quadro di adesso nell'angolo di `used` pixel del bersaglio: il cielo,
    /// poi gli strati.
    pub(super) fn draw(&self, pass: &mut wgpu::RenderPass<'_>, used: [u32; 2]) {
        let (Some(buffers), Some((frame, _))) = (&self.buffers, &self.current) else {
            return;
        };
        pass.set_viewport(0.0, 0.0, used[0] as f32, used[1] as f32, 0.0, 1.0);
        pass.set_scissor_rect(0, 0, used[0], used[1]);
        pass.set_bind_group(0, &self.bind, &[]);
        pass.set_pipeline(&self.sky);
        pass.draw(0..3, 0..1);
        pass.set_vertex_buffer(0, buffers.vertex.slice(..));
        pass.set_index_buffer(buffers.index.slice(..), wgpu::IndexFormat::Uint32);
        for (layer, range) in &frame.ranges {
            pass.set_pipeline(match layer {
                Layer::Ground => &self.ground,
                Layer::Opaque => &self.opaque,
                Layer::Shadow | Layer::Glass => &self.blended,
            });
            pass.draw_indexed(range.clone(), 0, 0..1);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::super::tests::{frame_of, resources, window};
    use super::super::{project, DronePose, Scene, SceneStyle, SceneView};
    use super::*;
    use crate::drone::Att;
    use crate::scene3d::target::tests::{warp, Warp};
    use crate::theme::{tokens, ThemeKind};
    use eframe::egui::{pos2, vec2, Rect};
    use eframe::egui_wgpu::{wgpu, CallbackResources};
    use gc_core::training::camera::Eye;
    use gc_core::training::{Mark, Route, Solid, World, P3};

    const SIZE: [u32; 2] = [160, 120];

    /// Il disegnatore software, con le risorse della vista che durano per tutta la
    /// prova (le pipeline si fanno una volta sola).
    struct Rig {
        // L'ordine è quello della chiusura: le risorse prima della coda, del
        // dispositivo e del blocco di WARP.
        res: CallbackResources,
        warp: Warp,
    }

    impl Rig {
        fn new() -> Rig {
            let warp = warp();
            let res = resources(&warp.device, &warp.adapter, wgpu::TextureFormat::Rgba8Unorm);
            Rig { res, warp }
        }

        /// I pixel (RGBA, riga per riga) di `scene` in una finestra di `SIZE`.
        fn render(&mut self, scene: &Scene) -> Vec<u8> {
            let rect = Rect::from_min_size(pos2(0.0, 0.0), vec2(SIZE[0] as f32, SIZE[1] as f32));
            let view = SceneView::new(rect, scene);
            let out = window(&self.warp.device, SIZE, wgpu::TextureFormat::Rgba8Unorm);
            frame_of(
                &self.warp.device,
                &self.warp.queue,
                &mut self.res,
                &view,
                rect,
                1.0,
                &out,
            )
        }
    }

    fn aspect() -> f32 {
        SIZE[0] as f32 / SIZE[1] as f32
    }

    fn at(px: &[u8], x: i32, y: i32) -> [u8; 4] {
        let (x, y) = (
            x.clamp(0, SIZE[0] as i32 - 1),
            y.clamp(0, SIZE[1] as i32 - 1),
        );
        let i = 4 * (y as usize * SIZE[0] as usize + x as usize);
        [px[i], px[i + 1], px[i + 2], px[i + 3]]
    }

    /// Il pixel sotto il punto `p` del mondo, come lo dice `project`.
    fn pixel_of(eye: &Eye, p: P3) -> (i32, i32) {
        let u = project(eye, aspect(), p).unwrap_or_else(|| panic!("{p:?} dietro l'occhio"));
        (
            (u.x * SIZE[0] as f32).floor() as i32,
            (u.y * SIZE[1] as f32).floor() as i32,
        )
    }

    fn apart(a: [u8; 4], b: [u8; 4]) -> i32 {
        (0..3)
            .map(|i| (i32::from(a[i]) - i32::from(b[i])).abs())
            .sum()
    }

    /// La mediana di ogni canale nel quadrato di lato `2 * r + 1` attorno a `(x, y)`: il
    /// colore di una superficie senza i disegni fini della sua finitura.
    fn median(px: &[u8], x: i32, y: i32, r: i32) -> [u8; 4] {
        let mut channels: [Vec<u8>; 4] = Default::default();
        for yy in y - r..=y + r {
            for xx in x - r..=x + r {
                let p = at(px, xx, yy);
                for (c, v) in channels.iter_mut().zip(p) {
                    c.push(v);
                }
            }
        }
        channels.map(|mut c| {
            c.sort_unstable();
            c[c.len() / 2]
        })
    }

    /// Vero se `px` è `token` a meno di `frac` di ogni canale (più 2 di arrotondamento):
    /// una superficie con la finitura, la cui media è il token.
    fn near_token(px: [u8; 4], token: [u8; 4], frac: f32) -> bool {
        (0..3).all(|i| {
            (f32::from(px[i]) - f32::from(token[i])).abs() <= f32::from(token[i]) * frac + 2.0
        })
    }

    /// Il colore `c` a `k` di luce, arrotondato.
    fn scaled(c: [u8; 4], k: f32) -> [u8; 4] {
        c.map(|b| (f32::from(b) * k).round().min(255.0) as u8)
    }

    /// Quanto resta a una superficie a terra in ombra rispetto al sole: la sola luce
    /// d'ambiente sulla luce di una faccia orizzontale (`ground_shade` dello shader).
    fn ground_in_shadow() -> f32 {
        AMBIENT / (AMBIENT + (1.0 - AMBIENT) * LIGHT.dot(glam::Vec3::NEG_Z).max(0.0))
    }

    fn empty() -> World {
        World {
            solids: vec![],
            bound_half: 0.0,
        }
    }

    fn style(kind: ThemeKind) -> SceneStyle {
        SceneStyle::new(&tokens(kind))
    }

    fn pose(pos: P3) -> DronePose {
        DronePose {
            pos,
            att: Att::from_roll_pitch(0.0, 0.0),
            props_spinning: false,
        }
    }

    /// Un occhio che guarda `target` da `pos`, con 25° di campo.
    fn eye_at(pos: P3, target: P3) -> Eye {
        Eye {
            pos,
            target,
            vfov_deg: 25.0,
        }
    }

    fn scene<'a>(
        world: &'a World,
        drone: Option<DronePose>,
        eye: Eye,
        kind: ThemeKind,
    ) -> Scene<'a> {
        Scene {
            world,
            drone,
            eye,
            route: None,
            style: style(kind),
            grid: true,
        }
    }

    /// Il drone sta dove `project` dice: il pixel sotto il suo centro cambia quando il
    /// drone c'è, e solo allora; spostato, cambia il pixel sotto il nuovo centro.
    #[test]
    #[cfg_attr(not(windows), ignore = "WARP è il disegnatore software di Windows")]
    fn the_drone_is_drawn_where_project_says() {
        let mut rig = Rig::new();
        let world = empty();
        let eye = eye_at(P3::new(-2.0, 0.0, -5.0), P3::new(2.0, 0.0, -2.0));
        let bare = rig.render(&scene(&world, None, eye, ThemeKind::Dark));
        let a = P3::new(2.0, 0.0, -2.0);
        let b = P3::new(3.0, 1.2, -2.5);
        let with_a = rig.render(&scene(&world, Some(pose(a)), eye, ThemeKind::Dark));
        let with_b = rig.render(&scene(&world, Some(pose(b)), eye, ThemeKind::Dark));
        let (ax, ay) = pixel_of(&eye, a);
        let (bx, by) = pixel_of(&eye, b);
        assert!(
            (ax - bx).abs() + (ay - by).abs() > 12,
            "i due centri sono lontani"
        );
        assert!(
            apart(at(&with_a, ax, ay), at(&bare, ax, ay)) > 40,
            "A sotto A"
        );
        assert!(
            apart(at(&with_b, bx, by), at(&bare, bx, by)) > 40,
            "B sotto B"
        );
        assert_eq!(at(&with_a, bx, by), at(&bare, bx, by), "con A, B è vuoto");
        assert_eq!(at(&with_b, ax, ay), at(&bare, ax, ay), "con B, A è vuoto");
    }

    /// La profondità: un paletto davanti al drone lo nasconde, uno dietro no.
    #[test]
    #[cfg_attr(not(windows), ignore = "WARP è il disegnatore software di Windows")]
    fn a_pole_in_front_hides_the_drone_and_behind_does_not() {
        let mut rig = Rig::new();
        let eye = eye_at(P3::new(-4.0, 0.0, -2.0), P3::new(4.0, 0.0, -2.0));
        let drone = P3::new(4.0, 0.0, -2.0);
        let pole = |n: f32| World {
            solids: vec![Solid::Pole {
                at: P3::new(n, 0.0, 0.0),
                radius: 0.8,
                height: 6.0,
            }],
            bound_half: 0.0,
        };
        let none = empty();
        let drone_only = rig.render(&scene(&none, Some(pose(drone)), eye, ThemeKind::Dark));
        let (dx, dy) = pixel_of(&eye, drone);
        // Una finestra attorno al centro del drone.
        let window_of = |px: &[u8]| -> Vec<[u8; 4]> {
            let mut v = Vec::new();
            for y in dy - 6..=dy + 6 {
                for x in dx - 6..=dx + 6 {
                    v.push(at(px, x, y));
                }
            }
            v
        };
        let differing = |a: &[[u8; 4]], b: &[[u8; 4]]| {
            a.iter()
                .zip(b)
                .filter(|(p, q)| apart(**p, **q) > 20)
                .count()
        };
        // Il paletto davanti (a 1 m dall'occhio verso il drone, largo 1,6 m).
        let front = pole(0.0);
        let pole_front = rig.render(&scene(&front, None, eye, ThemeKind::Dark));
        let both_front = rig.render(&scene(&front, Some(pose(drone)), eye, ThemeKind::Dark));
        assert_eq!(
            window_of(&both_front),
            window_of(&pole_front),
            "il paletto davanti nasconde il drone"
        );
        assert!(
            differing(&window_of(&both_front), &window_of(&drone_only)) > 100,
            "e il paletto è davvero lì"
        );
        // Il paletto dietro: il drone si vede sopra.
        let back = pole(8.0);
        let pole_back = rig.render(&scene(&back, None, eye, ThemeKind::Dark));
        let both_back = rig.render(&scene(&back, Some(pose(drone)), eye, ThemeKind::Dark));
        let seen = differing(&window_of(&both_back), &window_of(&pole_back));
        assert!(
            seen >= 8,
            "il drone davanti al paletto si vede ({seen} pixel)"
        );
    }

    /// L'ombra sta sulla terra sotto il drone lungo la verticale: il pixel sotto il
    /// punto di terra è più scuro, esattamente del fattore dell'ombra, e senza drone è
    /// la terra.
    #[test]
    #[cfg_attr(not(windows), ignore = "WARP è il disegnatore software di Windows")]
    fn the_shadow_is_under_the_drone_on_the_ground() {
        let mut rig = Rig::new();
        let world = empty();
        // Il drone a 2 m sopra (0,5; 0,5), nel mezzo di una cella; l'occhio lo guarda
        // di lato quanto basta perché il drone non copra la sua ombra.
        let eye = eye_at(P3::new(-4.0, 0.5, -8.0), P3::new(0.5, 0.5, -1.0));
        let drone = P3::new(0.5, 0.5, -2.0);
        let ground = P3::new(0.5, 0.5, 0.0);
        let (gx, gy) = pixel_of(&eye, ground);
        for kind in [ThemeKind::Dark, ThemeKind::Light] {
            let t = tokens(kind);
            let bare = rig.render(&scene(&world, None, eye, kind));
            let shaded = rig.render(&scene(&world, Some(pose(drone)), eye, kind));
            assert!(
                near_token(median(&bare, gx, gy, 3), t.train_ground.to_array(), 0.12),
                "{kind:?}: la terra {:?}",
                median(&bare, gx, gy, 3)
            );
            // Il colore dell'ombra sopra la terra di quel pixel (l'erba la fa variare).
            let want = |x: i32, y: i32| {
                let [r, g, b, _] = at(&bare, x, y);
                crate::theme::over(t.train_shadow, eframe::egui::Color32::from_rgb(r, g, b))
                    .to_array()
            };
            // L'ombra è piccola come il drone, ma il suo punto più pieno (la piastra e
            // la batteria) ha il colore esatto dell'ombra sulla terra: si cerca nella
            // finestra attorno al punto di terra (il centro lo copre la linea a
            // piombo, che lì finisce).
            let full = |px: &[u8]| -> Vec<(i32, i32)> {
                let mut v = Vec::new();
                for y in gy - 14..=gy + 14 {
                    for x in gx - 14..=gx + 14 {
                        if apart(at(px, x, y), want(x, y)) <= 4 {
                            v.push((x, y));
                        }
                    }
                }
                v
            };
            assert!(full(&bare).is_empty(), "{kind:?}: senza drone niente ombra");
            let shadow = full(&shaded);
            assert!(!shadow.is_empty(), "{kind:?}: nessun pixel d'ombra");
            let nearest = shadow
                .iter()
                .map(|(x, y)| (x - gx).abs().max((y - gy).abs()))
                .min()
                .unwrap_or(i32::MAX);
            assert!(
                nearest <= 4,
                "{kind:?}: l'ombra è a {nearest} pixel dal punto di terra"
            );
        }
    }

    /// Quanto `px` somiglia a `mark` e non a `ground`: 1 è `mark`, 0 è `ground`.
    fn markness(px: [u8; 4], mark: [u8; 4], ground: [u8; 4]) -> f32 {
        1.0 - apart(px, mark) as f32 / apart(ground, mark).max(1) as f32
    }

    /// I segni a terra tengono a distanza: il nastro del confine (3 mm sopra la terra)
    /// visto da 40-50 m, lungo il suo verso, è del colore del token senza buchi: con la
    /// profondità normale a 45 m un segno di 3 mm ha pochi ulp di margine e sfarfalla.
    /// Il nastro largo 30 cm a 45 m sta su meno di due pixel: si guardano le due
    /// colonne del suo centro, riga per riga fra i 40 e i 50 m di distanza.
    #[test]
    #[cfg_attr(not(windows), ignore = "WARP è il disegnatore software di Windows")]
    fn ground_marks_hold_at_45_m() {
        let mut rig = Rig::new();
        // Il confine a 20 m: il nastro est corre da sud a nord a e = 20. L'occhio a
        // e = 20, 1,7 m d'altezza, a 65 m a sud del centro, guarda a nord lungo il nastro.
        let world = World {
            solids: vec![],
            bound_half: 20.0,
        };
        let eye = eye_at(P3::new(-60.0, 20.0, -1.7), P3::new(0.0, 20.0, 0.0));
        let bare = World {
            solids: vec![],
            bound_half: 0.0,
        };
        for kind in [ThemeKind::Dark, ThemeKind::Light] {
            let t = tokens(kind);
            let (mark, ground) = (t.train_bound.to_array(), t.train_ground.to_array());
            let with = rig.render(&scene(&world, None, eye, kind));
            let without = rig.render(&scene(&bare, None, eye, kind));
            // Le righe dei 40-50 m di distanza dall'occhio, dalla proiezione.
            let row = |dist: f32| pixel_of(&eye, P3::new(-60.0 + dist, 20.0, 0.0)).1;
            let (near_row, far_row) = (row(40.0), row(50.0));
            assert!(near_row > far_row, "{near_row} {far_row}");
            for y in far_row..=near_row {
                let seen = (SIZE[0] as i32 / 2 - 1..=SIZE[0] as i32 / 2)
                    .map(|x| markness(at(&with, x, y), mark, ground))
                    .fold(f32::MIN, f32::max);
                assert!(
                    seen >= 0.5,
                    "{kind:?} riga {y}: il nastro ha un buco ({seen:.2})"
                );
                // Senza confine le stesse righe sono terra (con la griglia): niente nastro.
                let bare_seen = markness(at(&without, SIZE[0] as i32 / 2, y), mark, ground);
                assert!(bare_seen < 0.5, "{kind:?} riga {y}: {bare_seen:.2}");
            }
        }
    }

    /// Il percorso e la prossima meta si vedono sulla terra, ognuno del suo colore:
    /// dall'alto, il pixel sotto un punto della linea e quello sull'anello hanno i
    /// colori dei token, nei due temi; senza percorso la terra è terra.
    #[test]
    #[cfg_attr(not(windows), ignore = "WARP è il disegnatore software di Windows")]
    fn the_route_and_the_next_mark_are_drawn_on_the_ground() {
        let mut rig = Rig::new();
        let world = empty();
        let eye = eye_at(P3::new(0.0, 0.0, -8.0), P3::new(0.0, 0.0, 0.0));
        let route = Route {
            path: vec![[-1.5, 0.0], [1.5, 0.0]],
            next: Some(Mark {
                at: [0.0, 1.2],
                radius: 0.7,
            }),
        };
        for kind in [ThemeKind::Dark, ThemeKind::Light] {
            let t = tokens(kind);
            let mut s = scene(&world, None, eye, kind);
            let bare = rig.render(&s);
            s.route = Some(&route);
            let with = rig.render(&s);
            let on_path = pixel_of(&eye, P3::new(-0.8, 0.0, 0.0));
            let on_ring = pixel_of(&eye, P3::new(0.46, 1.66, 0.0));
            assert_eq!(
                at(&with, on_path.0, on_path.1)[..3],
                t.train_path.to_array()[..3],
                "{kind:?} percorso"
            );
            assert_eq!(
                at(&with, on_ring.0, on_ring.1)[..3],
                t.train_next.to_array()[..3],
                "{kind:?} meta"
            );
            assert_ne!(
                at(&bare, on_path.0, on_path.1),
                at(&with, on_path.0, on_path.1)
            );
            assert!(near_token(
                median(&bare, on_ring.0, on_ring.1, 2),
                t.train_ground.to_array(),
                0.12
            ));
        }
    }

    /// I due temi usano i loro token: il cielo va dall'orizzonte allo zenit del tema, la
    /// terra è il colore del tema a meno dell'erba (la griglia sta sopra e si vede), un
    /// paletto ha il suo colore con la luce del tema, e i due temi non si somigliano.
    #[test]
    #[cfg_attr(not(windows), ignore = "WARP è il disegnatore software di Windows")]
    fn the_two_themes_use_their_tokens() {
        let mut rig = Rig::new();
        let eye = eye_at(P3::new(-3.0, 0.0, -1.5), P3::new(5.0, 0.0, -1.5));
        let world = World {
            solids: vec![Solid::Pole {
                at: P3::new(0.0, 0.0, 0.0),
                radius: 0.5,
                height: 3.0,
            }],
            bound_half: 0.0,
        };
        let mut seen = Vec::new();
        for kind in [ThemeKind::Dark, ThemeKind::Light] {
            let t = tokens(kind);
            let px = rig.render(&scene(&world, None, eye, kind));
            // Il cielo in alto a sinistra, lontano dal paletto e dal sole (che sta a sud):
            // fra l'orizzonte e lo zenit (il token), canale per canale, e non l'orizzonte.
            let (zenith, haze) = (
                t.train_sky.to_array(),
                super::horizon(t.train_sky).to_array(),
            );
            let sky = at(&px, 3, 3);
            assert!(
                (0..3).all(|i| {
                    let (lo, hi) = (zenith[i].min(haze[i]), zenith[i].max(haze[i]));
                    sky[i] >= lo.saturating_sub(2) && sky[i] <= hi.saturating_add(2)
                }) && apart(sky, haze) > 10,
                "{kind:?} cielo {sky:?} fra {haze:?} e {zenith:?}"
            );
            // La terra: vista dall'alto, nel mezzo di una cella della griglia, è il token
            // a meno dell'erba; di lato la griglia si vede sopra.
            let top = eye_at(P3::new(0.5, 3.5, -8.0), P3::new(0.5, 3.5, 0.0));
            let below = rig.render(&scene(&world, None, top, kind));
            let ground = median(&below, SIZE[0] as i32 / 2, SIZE[1] as i32 / 2, 4);
            assert!(
                near_token(ground, t.train_ground.to_array(), 0.12),
                "{kind:?} terra {ground:?}"
            );
            let grid = t.train_grid.to_array();
            let lines = (70..SIZE[1] as i32)
                .flat_map(|y| (0..40).map(move |x| (x, y)))
                .filter(|(x, y)| {
                    let p = at(&px, *x, *y);
                    apart(p, grid) < apart(p, ground)
                })
                .count();
            assert!(lines > 0 && lines < 40 * 50, "{kind:?}: la griglia si vede");
            // Il paletto al centro: il suo colore per la luce di fronte.
            let c = at(&px, SIZE[0] as i32 / 2, SIZE[1] as i32 / 2);
            let k = super::AMBIENT
                + (1.0 - super::AMBIENT) * super::LIGHT.dot(glam::Vec3::NEG_X).max(0.0);
            let want = t
                .train_pole
                .to_array()
                .map(|b| (f32::from(b) * k).round() as u8);
            assert!(
                apart(c, want) <= 9,
                "{kind:?}: paletto {c:?} invece di {want:?}"
            );
            seen.push(c);
        }
        assert!(apart(seen[0], seen[1]) > 30, "i temi sono diversi");
    }

    /// Il Giardino si vede con i colori dei suoi token, nei due temi: dall'alto, il
    /// vialetto al sole è la pietra (superficie a terra: il token, a meno della finitura) e
    /// il marciapiede di là dalla strada è la pietra scurita dall'ombra del condominio a
    /// est (la sola luce d'ambiente), e il pixel sulla chioma di un albero spoglio è il colore dei rami al
    /// 40 % sopra la cima del tronco; senza il Giardino quelle stesse posizioni sono terra e cielo.
    #[test]
    #[cfg_attr(not(windows), ignore = "WARP è il disegnatore software di Windows")]
    fn the_garden_is_drawn_with_its_tokens() {
        let mut rig = Rig::new();
        let free =
            |env| gc_core::training::world_in(env, gc_core::training::ExerciseId::TakeoffHover);
        let garden = free(gc_core::training::Environment::Garden);
        let field = free(gc_core::training::Environment::Field);
        // Occhi sopra il punto, che guardano in giù.
        let above = |n: f32, e: f32, h: f32| eye_at(P3::new(n, e, -h), P3::new(n, e, 0.0));
        let up = glam::Vec3::NEG_Z;
        let k = AMBIENT + (1.0 - AMBIENT) * LIGHT.dot(up).max(0.0);
        for kind in [ThemeKind::Dark, ThemeKind::Light] {
            let t = tokens(kind);
            let (cx, cy) = (SIZE[0] as i32 / 2, SIZE[1] as i32 / 2);
            // (occhio, il colore atteso al centro della vista, il nome, la tolleranza)
            let flat = |c: eframe::egui::Color32| c.to_array();
            // Il vialetto in (-7; -0,2) è al sole; il marciapiede di là dalla strada in
            // (0; 16,4) è nell'ombra del condominio a est (19 m, il sole sta a sud-est).
            for (eye, want, name) in [
                (above(-7.0, -0.2, 12.0), flat(t.train_stone), "vialetto"),
                (
                    above(0.0, 16.4, 12.0),
                    scaled(flat(t.train_stone), ground_in_shadow()),
                    "marciapiede in ombra",
                ),
            ] {
                let with = rig.render(&scene(&garden, None, eye, kind));
                let without = rig.render(&scene(&field, None, eye, kind));
                let c = median(&with, cx, cy, 3);
                assert!(
                    near_token(c, want, 0.15),
                    "{kind:?} {name}: {c:?} invece di {want:?}"
                );
                assert!(
                    apart(c, at(&without, cx, cy)) > 30,
                    "{kind:?} {name}: nel Campo il punto è terra"
                );
            }
            // La chioma del grande albero spoglio, dall'alto: lo strato trasparente (40 %), senza luce e
            // di un solo colore: le due facce (il fondo e la cima) si mescolano nello stesso
            // modo in qualunque ordine, sopra la cima del tronco, che è opaca e sta più in
            // basso.
            let eye = above(-3.5, -4.1, 30.0);
            let with = rig.render(&scene(&garden, None, eye, kind));
            let without = rig.render(&scene(&field, None, eye, kind));
            let c = at(&with, cx, cy);
            let lit =
                |token: eframe::egui::Color32, k: f32| token.to_array().map(|b| f32::from(b) * k);
            let over = |under: [f32; 4], top: [f32; 4]| -> [f32; 4] {
                std::array::from_fn(|i| under[i] * 0.6 + top[i] * 0.4)
            };
            // La cima del tronco ha la grana del legno (fra 0,9 e 1,1 del colore).
            let leaf = lit(t.train_bare, 1.0);
            let want = |grain: f32| {
                over(over(lit(t.train_wood, k * grain), leaf), leaf).map(|x| x.round() as u8)
            };
            let (lo, hi) = (want(0.9), want(1.1));
            assert!(
                (0..3).all(|i| c[i] + 3 >= lo[i] && c[i] <= hi[i] + 3),
                "{kind:?} chioma: {c:?} invece di {lo:?}..{hi:?}"
            );
            assert!(
                apart(c, at(&without, cx, cy)) > 30,
                "{kind:?} chioma: nel Campo il punto è terra"
            );
            // E trasparente: non è il colore pieno della chioma.
            let solid = leaf.map(|x| x.round() as u8);
            assert!(apart(c, solid) > 30, "{kind:?} chioma opaca: {c:?}");
        }
    }

    /// La stessa scena non si rende due volte: il buffer si riscrive solo se la scena
    /// cambia.
    #[test]
    #[cfg_attr(not(windows), ignore = "WARP è il disegnatore software di Windows")]
    fn the_same_scene_is_uploaded_once() {
        let mut rig = Rig::new();
        let world = empty();
        let eye = eye_at(P3::new(-4.0, 0.0, -2.0), P3::new(4.0, 0.0, -2.0));
        let generation = |rig: &Rig| {
            rig.res
                .get::<super::super::Resources>()
                .map(|r| r.scene.generation())
        };
        let s = scene(
            &world,
            Some(pose(P3::new(4.0, 0.0, -2.0))),
            eye,
            ThemeKind::Dark,
        );
        rig.render(&s);
        let first = generation(&rig);
        rig.render(&s);
        assert_eq!(generation(&rig), first, "stessa scena");
        let moved = scene(
            &world,
            Some(pose(P3::new(4.0, 1.0, -2.0))),
            eye,
            ThemeKind::Dark,
        );
        rig.render(&moved);
        assert_ne!(generation(&rig), first, "scena cambiata");
    }

    /// `project` e la matrice dello shader sono la stessa: il punto guardato sta al
    /// centro del rettangolo, la destra del mondo a destra; un punto dietro l'occhio
    /// non ha posizione; un occhio degenere (sul bersaglio, sulla verticale, con
    /// numeri non finiti) dà numeri finiti e mai un panico.
    #[test]
    fn project_matches_the_view_and_survives_degenerate_eyes() {
        let eye = eye_at(P3::new(-5.0, 0.0, -1.7), P3::new(5.0, 0.0, -1.7));
        let c = project(&eye, 1.5, P3::new(5.0, 0.0, -1.7)).unwrap_or_else(|| panic!("centro"));
        assert!(
            (c.x - 0.5).abs() < 1e-4 && (c.y - 0.5).abs() < 1e-4,
            "{c:?}"
        );
        // Guardando a nord, l'est è a destra e l'alto in alto.
        let east = project(&eye, 1.5, P3::new(5.0, 1.0, -1.7)).unwrap_or_else(|| panic!("est"));
        let up = project(&eye, 1.5, P3::new(5.0, 0.0, -2.7)).unwrap_or_else(|| panic!("su"));
        assert!(east.x > 0.5 && (east.y - 0.5).abs() < 1e-4, "{east:?}");
        assert!(up.y < 0.5 && (up.x - 0.5).abs() < 1e-4, "{up:?}");
        assert_eq!(project(&eye, 1.5, P3::new(-9.0, 0.0, -1.7)), None, "dietro");
        assert_eq!(project(&eye, 1.5, P3::new(f32::NAN, 0.0, 0.0)), None);
        // Fuori dal campo ma davanti: una posizione fuori dal rettangolo.
        let out = project(&eye, 1.5, P3::new(5.0, 40.0, -1.7)).unwrap_or_else(|| panic!("fuori"));
        assert!(out.x > 1.0, "{out:?}");
        // Gli occhi degeneri.
        let p = P3::new(1.0, 2.0, -3.0);
        let nan = f32::NAN;
        for e in [
            eye_at(P3::new(1.0, 1.0, -1.0), P3::new(1.0, 1.0, -1.0)),
            eye_at(P3::new(0.0, 0.0, -10.0), P3::new(0.0, 0.0, 0.0)),
            eye_at(P3::new(0.0, 0.0, 0.0), P3::new(0.0, 0.0, -10.0)),
            eye_at(P3::new(nan, 0.0, 0.0), P3::new(0.0, nan, 0.0)),
            Eye {
                pos: P3::new(0.0, 0.0, -5.0),
                target: P3::new(5.0, 0.0, -5.0),
                vfov_deg: nan,
            },
            Eye {
                pos: P3::new(0.0, 0.0, -5.0),
                target: P3::new(5.0, 0.0, -5.0),
                vfov_deg: 0.0,
            },
        ] {
            for aspect in [1.5, 0.0, nan, f32::INFINITY, -2.0] {
                let m = view_proj(&e, aspect);
                assert!(
                    m.to_cols_array().iter().all(|x| x.is_finite()),
                    "{e:?} {aspect}"
                );
                if let Some(u) = project(&e, aspect, p) {
                    assert!(u.x.is_finite() && u.y.is_finite(), "{e:?}");
                }
            }
        }
    }
}
