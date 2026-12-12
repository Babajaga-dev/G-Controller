//! La vista 3D dell'addestramento nel simulatore (`Docs/Piano_Volo.md`, appendice
//! «Addestramento nel simulatore»; ricerca in `Docs/Ricerche/Addestramento_simulato.md`
//! §7): un disegnatore nostro sul wgpu che eframe usa già per la finestra, dentro un
//! rettangolo di egui con un richiamo di egui-wgpu (`CallbackTrait`).
//!
//! Come si disegna: la scena si rende in un bersaglio suo (`target::Target`: colore
//! MSAA 4×, profondità `Depth32Float`), nell'angolo grande quanto il rettangolo in
//! pixel (`Placement`), con le texture allocate a gradini; il passo `paint` copre il
//! rettangolo con il colore risolto (`blit.wgsl`), un pixel della scena per pixel
//! della finestra a partire dall'angolo del rettangolo, anche quando il rettangolo
//! esce in parte dalla finestra (egui-wgpu taglia il viewport allo schermo). La scena di
//! addestramento è `Scene` (il solo disegno dell'applicazione, `SceneView`); la vista
//! vuota (`Viewport3d`, il solo fondo) esiste solo nelle prove: è la forma più piccola
//! con cui si provano, senza mondo, il bersaglio, il posto e la copertura, che la scena
//! intera usa uguali, e la descrizione (rettangolo e fondo) che le prove della pagina
//! leggono (`ViewState::last`). Una scena si rende di nuovo solo quando cambia (misura,
//! fondo, o numero di scena, cioè il quadro o l'aspetto): la vista non chiede mai un
//! ridisegno da sola; lo chiede la pagina che la usa (la vista di addestramento,
//! `pages::volo::training`, ogni 16 ms).
//!
//! La scena di addestramento (Task 27) è `Scene`: il mondo (`gc_core::training::World`),
//! il drone con la sua posa (`DronePose`, `None` se la posa è ignota: allora non si
//! disegna), l'occhio (`gc_core::training::camera::Eye`), il percorso e la prossima
//! meta (`gc_core::training::Route`, se c'è) e i colori dei token `train-*`
//! (`SceneStyle`). `scene_callback` la dà al disegnatore; le maglie sono in `mesh`
//! (drone dal figurino di `gc_core::figure`, solidi, terra, percorso; i modelli 3D che
//! vestono il Giardino in `models`), le pipeline, le uniformi, la mappa d'ombra del sole,
//! il cielo e gli strati (terra con l'erba e la griglia, solidi, ombra del drone, dischi
//! delle eliche) in `draw` con lo shader `shader.wgsl`; `project` è la stessa matrice
//! dello shader, per mettere i testi di egui accanto al drone, e `direction` dà il
//! verso dello schermo di un punto fuori vista, per la freccia di egui. Gli assi sono
//! NED, in metri: la matrice di vista usa `-d` come «su».
//!
//! Gli errori della scheda video: ogni creazione (shader, pipeline, texture, gruppi
//! di risorse, buffer) sta nei tre ambiti d'errore di wgpu (`guarded`: memoria,
//! validazione, interni). In wgpu 30 un errore fuori da un ambito va al gestore di
//! fabbrica, che va in panico (`wgpu-30.0.2/src/backend/wgpu_core.rs`,
//! `default_error_handler`), ed eframe 0.37 non ne installa un altro: con gli ambiti
//! nessun errore di una creazione arriva lì. Una risposta non pronta di un ambito vale
//! come errore (mai come «tutto bene»). Restano fuori dagli ambiti i comandi del
//! passo della scena e del passo `paint`, che egui-wgpu chiude e manda lui: usano solo
//! oggetti nati senza errori, con le misure controllate. Un gestore
//! `on_uncaptured_error` dell'app non c'è, di proposito: varrebbe per tutto il
//! disegnatore di egui, e un suo errore deve restare un panico (la finestra con un
//! disegno fermo mostrerebbe dati vecchi come attuali, `main.rs`).
//!
//! Le prove senza finestra: le decisioni stanno in dati che si provano sulla CPU
//! (`Viewport3d`, solo prove: rettangolo e fondo; `Placement`; `ViewState`, chi ha la
//! vista e quando si libera il bersaglio); il disegno si prova con wgpu sul disegnatore
//! software di Windows (WARP), richiamo compreso (`prepare` e `paint` in una texture
//! che fa da finestra). Il contesto egui delle prove dell'interfaccia non ha la
//! scheda video: lì il richiamo è una forma `Shape::Callback` grande quanto il
//! rettangolo, e nessuno la esegue.
//!
//! Senza wgpu (eframe partito con un altro disegnatore) o con un errore della scheda
//! video la vista non c'è: `Unavailable` dà il testo che la pagina scrive al suo posto.

mod draw;
mod mesh;
mod models;
mod target;

use eframe::egui::{self, Color32, Pos2, Rect};
use eframe::egui_wgpu::{self, wgpu, CallbackResources, CallbackTrait, ScreenDescriptor};
use gc_core::calc::motors::{MapError, QuadMap};
use gc_core::training::camera::Eye;
use gc_core::training::{Material, Route, World, P3};
use glam::{IVec2, UVec2, Vec4};

use crate::drone::Att;
use crate::quad::{active_letters, usable_outputs, LetterOutput, LiveOutputs};
use crate::theme::Tokens;
#[cfg(test)]
pub(crate) use draw::AMBIENT;
use draw::{Frame, SceneGpu};
use target::Target;

/// I colori della scena di addestramento: i token `train-*` del tema, e quelli del
/// figurino (`DroneStyle::live`: corpo e asse X nel testo, piastra nel pannello, assi
/// minori nel testo 2). Il disegnatore non ha colori suoi.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SceneStyle {
    /// Il cielo: il fondo della vista.
    pub sky: Color32,
    pub ground: Color32,
    pub grid: Color32,
    pub grid_major: Color32,
    pub pad: Color32,
    pub pad_mark: Color32,
    pub cone: Color32,
    pub pole: Color32,
    pub gate: Color32,
    pub bound: Color32,
    /// L'ombra del drone, semitrasparente.
    pub shadow: Color32,
    pub plumb: Color32,
    /// La linea del percorso dell'esercizio a terra.
    pub path: Color32,
    /// L'anello della prossima meta.
    pub next: Color32,
    /// Pietra e cemento: vialetti, lastre, marciapiedi, balconi.
    pub stone: Color32,
    /// Asfalto della strada.
    pub asphalt: Color32,
    /// Legno: tronchi e panchina.
    pub wood: Color32,
    /// Fogliame sempreverde: cespugli, siepi, la magnolia.
    pub leaf: Color32,
    /// Rami spogli: le chiome degli alberi senza foglie.
    pub bare: Color32,
    /// Il cedro e le conifere.
    pub conifer: Color32,
    /// Le foglie gialle d'autunno.
    pub gold: Color32,
    /// Le foglie rosso scuro.
    pub purple: Color32,
    /// Mattoni dei palazzi.
    pub brick: Color32,
    /// Intonaco grigio-verde dei condomini.
    pub plaster: Color32,
    /// La recinzione metallica rossa.
    pub fence: Color32,
    /// La ringhiera bianca.
    pub rail: Color32,
    /// Le foglie secche a terra.
    pub litter: Color32,
    /// La terra rossa del campo da tennis.
    pub clay: Color32,
    /// Il globo dei lampioni.
    pub glow: Color32,
    /// Vernice scura: carrozzerie e pali.
    pub paint: Color32,
    /// Il corpo del drone e l'asse X (`tx`).
    pub body: Color32,
    /// La piastra (`panel`).
    pub plate: Color32,
    /// Gli assi Y e Z (`tx2`).
    pub minor: Color32,
}

impl SceneStyle {
    /// Il colore di un materiale dell'ambiente.
    pub fn material(&self, m: Material) -> Color32 {
        match m {
            Material::Stone => self.stone,
            Material::Asphalt => self.asphalt,
            Material::Wood => self.wood,
            Material::Leaf => self.leaf,
            Material::Bare => self.bare,
            Material::Conifer => self.conifer,
            Material::Gold => self.gold,
            Material::Purple => self.purple,
            Material::Brick => self.brick,
            Material::Plaster => self.plaster,
            Material::Fence => self.fence,
            Material::Rail => self.rail,
            Material::Litter => self.litter,
            Material::Clay => self.clay,
            Material::Glow => self.glow,
            Material::Paint => self.paint,
        }
    }

    /// I colori del tema di `t`.
    pub fn new(t: &Tokens) -> SceneStyle {
        SceneStyle {
            sky: t.train_sky,
            ground: t.train_ground,
            grid: t.train_grid,
            grid_major: t.train_grid_major,
            pad: t.train_pad,
            pad_mark: t.train_pad_mark,
            cone: t.train_cone,
            pole: t.train_pole,
            gate: t.train_gate,
            bound: t.train_bound,
            shadow: t.train_shadow,
            plumb: t.train_plumb,
            path: t.train_path,
            next: t.train_next,
            stone: t.train_stone,
            asphalt: t.train_asphalt,
            wood: t.train_wood,
            leaf: t.train_leaf,
            bare: t.train_bare,
            conifer: t.train_conifer,
            gold: t.train_gold,
            purple: t.train_purple,
            brick: t.train_brick,
            plaster: t.train_plaster,
            fence: t.train_fence,
            rail: t.train_rail,
            litter: t.train_litter,
            clay: t.train_clay,
            glow: t.train_glow,
            paint: t.train_paint,
            body: t.tx,
            plate: t.panel,
            minor: t.tx2,
        }
    }
}

/// Dove sta il drone e come è messo, dalla telemetria che la stazione ha ricevuto (mai
/// dallo stato interno del finto): la posizione in metri NED attorno alla piazzola, il
/// suo centro, e l'assetto come matrice dal corpo al mondo. Con una posa ignota la
/// scena non ha un `DronePose` (`Scene::drone` è `None`): il drone non si disegna.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DronePose {
    pub pos: P3,
    pub att: Att,
    /// Le eliche girano: solo da armato con l'uscita sopra `MOT_PWM_MIN`
    /// (`props_spinning`); da ferme il disco è appena riempito.
    pub props_spinning: bool,
}

/// Le eliche girano se il drone è armato e almeno un motore della mappa (`QuadMap`,
/// dai `SERVOn_FUNCTION` letti) ha un'uscita di SERVO_OUTPUT_RAW sopra la soglia
/// `MOT_PWM_MIN`: la stessa lettura dell'anello della vista dei motori, con la stessa
/// funzione (`quad::usable_outputs` e `active_letters`: uscite più vecchie di
/// `OUTPUTS_MAX_AGE` non comandate). Armamento, mappa (rifiutata), uscite (mancanti o scadute) o soglia
/// (non letta o non valida) ignoti, e uscite di un motore non visibili: ferme, il lato
/// che non dice una rotazione che non si sa.
pub fn props_spinning(
    armed: Option<bool>,
    map: &Result<QuadMap, MapError>,
    outputs: LiveOutputs,
    pwm_min: Option<f32>,
    pwm_max: Option<f32>,
) -> bool {
    let (Some(true), Ok(map), Ok((values, threshold))) =
        (armed, map, usable_outputs(outputs, pwm_min, pwm_max))
    else {
        return false;
    };
    active_letters(map, values, threshold)
        .iter()
        .any(|(_, out)| matches!(out, LetterOutput::Commanded(_)))
}

/// Quello che la vista disegna: il mondo, il drone (se la sua posa è nota), l'occhio, il
/// percorso con la prossima meta e i colori.
#[derive(Debug, Clone)]
pub struct Scene<'a> {
    pub world: &'a World,
    pub drone: Option<DronePose>,
    pub eye: Eye,
    /// Il percorso dell'esercizio a terra e la sua prossima meta
    /// (`Exercise::route`); `None` senza esercizio.
    pub route: Option<&'a Route>,
    pub style: SceneStyle,
    /// La griglia a terra: sì nel Campo, no nel Giardino (il prato vero non ce l'ha).
    pub grid: bool,
}

/// Dove cade `p` nel rettangolo della vista, con la stessa matrice dello shader (per
/// mettere i testi di egui accanto al drone): coordinate unitarie, 0,0 l'angolo in alto
/// a sinistra e 1,1 quello in basso a destra (il chiamante moltiplica per la misura del
/// rettangolo e somma il suo angolo); fuori da 0..1 se cade fuori dal campo visivo.
/// `aspect` è larghezza su altezza del rettangolo (lo shader usa quella dei pixel che
/// la scena occupa, uguale a meno di un pixel finché il rettangolo sta nel limite
/// della scheda video). `None` se `p` è dietro l'occhio.
pub fn project(eye: &Eye, aspect: f32, p: P3) -> Option<Pos2> {
    draw::project_point(eye, aspect, p)
}

/// Il verso dello schermo in cui sta `p` visto dal centro del rettangolo, per la
/// freccia «fuori vista» di egui: un versore con x a destra e y in basso, valido anche
/// per un punto fuori dal campo o dietro l'occhio (dove `project` dà `None` o numeri
/// fuori da 0..1): è il verso in cui girare lo sguardo per portarlo in vista. Non
/// dipende dall'aspetto. `None` se `p` non è finito o sta sull'asse dello sguardo.
pub fn direction(eye: &Eye, p: P3) -> Option<egui::Vec2> {
    draw::direction_point(eye, p)
}

/// La forma che disegna `scene` nel rettangolo `rect` (richiamo di egui-wgpu). La
/// scena si copia: la forma non tiene il mondo.
pub fn scene_callback(rect: Rect, scene: &Scene) -> egui::PaintCallback {
    egui_wgpu::Callback::new_paint_callback(rect, SceneView::new(rect, scene))
}

/// Il richiamo di egui-wgpu di una scena: il quadro già in byte.
struct SceneView {
    rect: Rect,
    frame: Frame,
}

impl SceneView {
    /// La scena per `rect`. L'aspetto della matrice si sa solo in `prepare`, dai
    /// pixel che la scena occupa davvero (`Placement::used`).
    fn new(rect: Rect, scene: &Scene) -> SceneView {
        SceneView {
            rect,
            frame: Frame::new(scene),
        }
    }
}

/// Perché la vista 3D non c'è: il testo che la pagina scrive al suo posto.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Unavailable {
    /// eframe non disegna con wgpu.
    NoWgpu,
    /// La scheda video ha rifiutato qualcosa della vista (la prima riga dell'errore).
    Device(String),
}

/// Il motivo di un ambito d'errore che non ha risposto subito.
const NOT_READY: &str = "risposta non pronta";

impl Unavailable {
    /// Un errore di wgpu: la sua prima riga.
    pub(crate) fn device(error: &impl std::fmt::Display) -> Unavailable {
        let text = error.to_string();
        let line = text.lines().next().unwrap_or_default().trim();
        Unavailable::Device(line.to_string())
    }

    /// Il testo della vista: che cosa manca e perché, in parole.
    pub fn text(&self) -> String {
        const HEAD: &str = "La vista 3D non è disponibile su questo PC:";
        match self {
            Unavailable::NoWgpu => format!("{HEAD} la scheda video non la permette."),
            Unavailable::Device(why) if why.is_empty() => {
                format!("{HEAD} la scheda video l'ha rifiutata.")
            }
            Unavailable::Device(why) => {
                format!("{HEAD} la scheda video l'ha rifiutata ({why}).")
            }
        }
    }

    /// I testi della vista, dal più completo: `text` e, quando il motivo della scheda
    /// video c'è, la stessa frase senza di lui (la prima riga di un errore di wgpu può
    /// essere lunga quanto vuole). La pagina prende il primo che ci sta.
    pub fn texts(&self) -> Vec<String> {
        match self {
            Unavailable::Device(why) if !why.is_empty() => {
                vec![self.text(), Unavailable::Device(String::new()).text()]
            }
            _ => vec![self.text()],
        }
    }
}

/// Solo prove: il richiamo di egui-wgpu della vista vuota (il rettangolo in punti e il
/// fondo) e la descrizione della scena chiesta che le prove confrontano.
#[cfg(test)]
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Viewport3d {
    pub rect: Rect,
    pub clear: Color32,
}

/// Solo prove: la forma che disegna la vista vuota nel rettangolo `rect`, con il fondo `clear`.
#[cfg(test)]
pub fn viewport_callback(rect: Rect, clear: Color32) -> egui::PaintCallback {
    egui_wgpu::Callback::new_paint_callback(rect, Viewport3d { rect, clear })
}

/// Dove sta la scena nella finestra, in pixel: l'angolo in alto a sinistra del
/// rettangolo (anche fuori dalla finestra) e la misura della scena. Gli spigoli si
/// arrotondano come fa egui-wgpu per il viewport (`ViewportInPixels::from_points`),
/// così un rettangolo tutto dentro la finestra ha la scena grande esattamente quanto
/// il viewport.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct Placement {
    pub(crate) origin: [i32; 2],
    pub(crate) used: [u32; 2],
}

impl Placement {
    /// La scena per `rect` a `ppp` pixel per punto: almeno 1 × 1 (una texture vuota
    /// non esiste) e al più `max_side` per lato (il limite della scheda video). Un
    /// numero non finito vale 0.
    pub(crate) fn of(rect: Rect, ppp: f32, max_side: u32) -> Placement {
        let px = |points: f32| {
            let v = (points * ppp).round();
            if v.is_finite() {
                v.clamp(i32::MIN as f32, i32::MAX as f32) as i32
            } else {
                0
            }
        };
        let min = IVec2::new(px(rect.min.x), px(rect.min.y));
        let max = IVec2::new(px(rect.max.x), px(rect.max.y));
        let size = max.saturating_sub(min).max(IVec2::ZERO).as_uvec2();
        Placement {
            origin: min.to_array(),
            used: size
                .clamp(UVec2::ONE, UVec2::splat(max_side.max(1)))
                .to_array(),
        }
    }

    /// I quattro numeri dell'uniforme dello shader (`Place` di `blit.wgsl`), in byte.
    fn uniform(&self) -> [u8; 16] {
        let [x, y] = self.origin;
        let [w, h] = self.used;
        let v = Vec4::new(x as f32, y as f32, w as f32, h as f32);
        let mut out = [0; 16];
        for (chunk, f) in out.chunks_mut(4).zip(v.to_array()) {
            chunk.copy_from_slice(&f.to_le_bytes());
        }
        out
    }
}

/// Una risposta di wgpu che sul disegnatore nativo arriva subito (adattatore,
/// dispositivo, ambito degli errori): `None` se non è pronta al primo sguardo.
pub(crate) fn settled<F: std::future::Future>(future: F) -> Option<F::Output> {
    let mut future = std::pin::pin!(future);
    let mut cx = std::task::Context::from_waker(std::task::Waker::noop());
    match future.as_mut().poll(&mut cx) {
        std::task::Poll::Ready(v) => Some(v),
        std::task::Poll::Pending => None,
    }
}

/// Il verdetto degli ambiti d'errore chiusi, nell'ordine di chiusura: il primo errore
/// vero (il suo testo dice più di «non pronta»), altrimenti, se un ambito non ha
/// risposto (`None`), «risposta non pronta». Solo tutti pronti e senza errori è `Ok`.
fn judge<E: std::fmt::Display>(
    outcomes: impl IntoIterator<Item = Option<Option<E>>>,
) -> Result<(), Unavailable> {
    let mut unready = false;
    for outcome in outcomes {
        match outcome {
            Some(None) => {}
            Some(Some(e)) => return Err(Unavailable::device(&e)),
            None => unready = true,
        }
    }
    if unready {
        Err(Unavailable::Device(NOT_READY.to_string()))
    } else {
        Ok(())
    }
}

/// `make` dentro i tre ambiti d'errore di wgpu (memoria, validazione, interni),
/// chiusi tutti in ordine inverso: il valore solo se nessun ambito ha un errore e
/// tutti hanno risposto.
pub(crate) fn guarded<T>(
    device: &wgpu::Device,
    make: impl FnOnce() -> T,
) -> Result<T, Unavailable> {
    let memory = device.push_error_scope(wgpu::ErrorFilter::OutOfMemory);
    let checks = device.push_error_scope(wgpu::ErrorFilter::Validation);
    let internal = device.push_error_scope(wgpu::ErrorFilter::Internal);
    let value = make();
    // La chiusura vale subito; le risposte si guardano dopo, tutte.
    let answers = [internal.pop(), checks.pop(), memory.pop()];
    judge(answers.map(settled))?;
    Ok(value)
}

/// Lo shader della copertura.
const BLIT: &str = include_str!("scene3d/blit.wgsl");

/// Le risorse della vista nel disegnatore di egui: la pipeline che copre il
/// rettangolo, il posto della scena per lo shader, il bersaglio e l'errore, se la
/// scheda video ne ha dato uno.
struct Resources {
    pipeline: wgpu::RenderPipeline,
    layout: wgpu::BindGroupLayout,
    /// L'uniforme `Place` dello shader e il posto che porta adesso.
    place: wgpu::Buffer,
    placed: Option<Placement>,
    max_side: u32,
    target: Option<Target>,
    /// La scena di addestramento: pipeline, uniformi e buffer.
    scene: SceneGpu,
    /// Il colore risolto del bersaglio di adesso e il posto, per il passo `paint`.
    bind: Option<wgpu::BindGroup>,
    failed: Option<Unavailable>,
    /// Per chiedere il quadro che mostra il testo quando la scheda video rifiuta.
    ctx: egui::Context,
}

impl Resources {
    /// La pipeline per una finestra nel formato `surface`, senza antialiasing né
    /// profondità: quelle che eframe dà alla finestra con le opzioni di `main.rs`
    /// (`native_options`, controllate da una prova).
    fn new(
        device: &wgpu::Device,
        adapter: &wgpu::Adapter,
        surface: wgpu::TextureFormat,
        ctx: egui::Context,
    ) -> Result<Resources, Unavailable> {
        Resources::with_shader(device, adapter, surface, ctx, BLIT)
    }

    /// Come `new`, con lo shader `source` (le prove gli danno uno shader rotto).
    fn with_shader(
        device: &wgpu::Device,
        adapter: &wgpu::Adapter,
        surface: wgpu::TextureFormat,
        ctx: egui::Context,
        source: &str,
    ) -> Result<Resources, Unavailable> {
        for format in [target::COLOR, target::DEPTH] {
            let flags = adapter.get_texture_format_features(format).flags;
            if !flags.sample_count_supported(target::SAMPLES) {
                return Err(Unavailable::Device(format!(
                    "antialiasing {}× non supportato",
                    target::SAMPLES
                )));
            }
        }
        let (pipeline, layout, place) = guarded(device, || {
            let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
                label: Some("vista 3D: copertura"),
                source: wgpu::ShaderSource::Wgsl(source.into()),
            });
            let layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
                label: Some("vista 3D: scena"),
                entries: &[
                    wgpu::BindGroupLayoutEntry {
                        binding: 0,
                        visibility: wgpu::ShaderStages::FRAGMENT,
                        ty: wgpu::BindingType::Texture {
                            sample_type: wgpu::TextureSampleType::Float { filterable: false },
                            view_dimension: wgpu::TextureViewDimension::D2,
                            multisampled: false,
                        },
                        count: None,
                    },
                    wgpu::BindGroupLayoutEntry {
                        binding: 1,
                        visibility: wgpu::ShaderStages::FRAGMENT,
                        ty: wgpu::BindingType::Buffer {
                            ty: wgpu::BufferBindingType::Uniform,
                            has_dynamic_offset: false,
                            min_binding_size: None,
                        },
                        count: None,
                    },
                ],
            });
            let pipeline_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
                label: Some("vista 3D: copertura"),
                bind_group_layouts: &[Some(&layout)],
                immediate_size: 0,
            });
            let fragment = if surface.is_srgb() {
                "fs_decode"
            } else {
                "fs_copy"
            };
            let pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some("vista 3D: copertura"),
                layout: Some(&pipeline_layout),
                vertex: wgpu::VertexState {
                    module: &shader,
                    entry_point: Some("vs_main"),
                    compilation_options: wgpu::PipelineCompilationOptions::default(),
                    buffers: &[],
                },
                primitive: wgpu::PrimitiveState::default(),
                depth_stencil: None,
                multisample: wgpu::MultisampleState::default(),
                fragment: Some(wgpu::FragmentState {
                    module: &shader,
                    entry_point: Some(fragment),
                    compilation_options: wgpu::PipelineCompilationOptions::default(),
                    targets: &[Some(wgpu::ColorTargetState {
                        format: surface,
                        blend: None,
                        write_mask: wgpu::ColorWrites::ALL,
                    })],
                }),
                multiview_mask: None,
                cache: None,
            });
            let place = device.create_buffer(&wgpu::BufferDescriptor {
                label: Some("vista 3D: posto della scena"),
                size: 16,
                usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            });
            (pipeline, layout, place)
        })?;
        let scene = SceneGpu::new(device)?;
        Ok(Resources {
            pipeline,
            layout,
            place,
            placed: None,
            max_side: device.limits().max_texture_dimension_2d,
            target: None,
            scene,
            bind: None,
            failed: None,
            ctx,
        })
    }

    /// Il bersaglio per la scena `at` e la scena con il fondo `clear`, in `encoder`
    /// (con il disegno di `scene` sopra il fondo, se c'è); il posto della scena allo
    /// shader se è cambiato. Un errore della scheda video toglie il bersaglio, si
    /// ricorda e chiede il quadro che lo dice.
    fn prepare(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        encoder: &mut wgpu::CommandEncoder,
        at: Placement,
        clear: Color32,
        scene: Option<&Frame>,
    ) {
        if self.failed.is_some() {
            return;
        }
        let ready = self.fit(device, at.used).and_then(|()| match scene {
            Some(frame) => {
                let [w, h] = at.used;
                self.scene.upload(device, queue, frame, w as f32 / h as f32)
            }
            None => Ok(()),
        });
        if let Err(e) = ready {
            self.target = None;
            self.bind = None;
            self.failed = Some(e);
            self.ctx.request_repaint();
            return;
        }
        if self.placed != Some(at) {
            queue.write_buffer(&self.place, 0, &at.uniform());
            self.placed = Some(at);
        }
        if scene.is_some() {
            self.scene.shadow_pass(encoder);
        }
        let gpu = &self.scene;
        let number = if scene.is_some() { gpu.generation() } else { 0 };
        if let Some(t) = &mut self.target {
            t.render_scene(encoder, at.used, clear, number, |pass| {
                if scene.is_some() {
                    gpu.draw(pass, at.used);
                }
            });
        }
    }

    /// Il bersaglio per `used` pixel e, se è nuovo, il suo gruppo di risorse, tutti e
    /// due negli ambiti d'errore.
    fn fit(&mut self, device: &wgpu::Device, used: [u32; 2]) -> Result<(), Unavailable> {
        if target::fit(&mut self.target, device, used, self.max_side)? {
            self.bind = None;
            if let Some(t) = &self.target {
                let bind = guarded(device, || {
                    device.create_bind_group(&wgpu::BindGroupDescriptor {
                        label: Some("vista 3D: scena"),
                        layout: &self.layout,
                        entries: &[
                            wgpu::BindGroupEntry {
                                binding: 0,
                                resource: wgpu::BindingResource::TextureView(t.resolved_view()),
                            },
                            wgpu::BindGroupEntry {
                                binding: 1,
                                resource: self.place.as_entire_binding(),
                            },
                        ],
                    })
                })?;
                self.bind = Some(bind);
            }
        }
        Ok(())
    }

    /// Copre il viewport del passo (il rettangolo della vista) con la scena.
    fn paint(&self, pass: &mut wgpu::RenderPass<'static>) {
        if let Some(bind) = &self.bind {
            pass.set_pipeline(&self.pipeline);
            pass.set_bind_group(0, bind, &[]);
            pass.draw(0..3, 0..1);
        }
    }

    /// Libera il bersaglio: la memoria della scheda video torna libera.
    fn release(&mut self) {
        self.bind = None;
        self.target = None;
    }
}

#[cfg(test)]
impl CallbackTrait for Viewport3d {
    fn prepare(
        &self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        screen: &ScreenDescriptor,
        encoder: &mut wgpu::CommandEncoder,
        resources: &mut CallbackResources,
    ) -> Vec<wgpu::CommandBuffer> {
        if let Some(r) = resources.get_mut::<Resources>() {
            let at = Placement::of(self.rect, screen.pixels_per_point, r.max_side);
            r.prepare(device, queue, encoder, at, self.clear, None);
        }
        Vec::new()
    }

    fn paint(
        &self,
        _info: egui::PaintCallbackInfo,
        pass: &mut wgpu::RenderPass<'static>,
        resources: &CallbackResources,
    ) {
        if let Some(r) = resources.get::<Resources>() {
            r.paint(pass);
        }
    }
}

impl CallbackTrait for SceneView {
    fn prepare(
        &self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        screen: &ScreenDescriptor,
        encoder: &mut wgpu::CommandEncoder,
        resources: &mut CallbackResources,
    ) -> Vec<wgpu::CommandBuffer> {
        if let Some(r) = resources.get_mut::<Resources>() {
            let at = Placement::of(self.rect, screen.pixels_per_point, r.max_side);
            r.prepare(
                device,
                queue,
                encoder,
                at,
                self.frame.clear,
                Some(&self.frame),
            );
        }
        Vec::new()
    }

    fn paint(
        &self,
        _info: egui::PaintCallbackInfo,
        pass: &mut wgpu::RenderPass<'static>,
        resources: &CallbackResources,
    ) {
        if let Some(r) = resources.get::<Resources>() {
            r.paint(pass);
        }
    }
}

/// Mette le risorse della vista nel disegnatore di egui di `rs`.
fn install(rs: &egui_wgpu::RenderState, ctx: &egui::Context) -> Result<(), Unavailable> {
    let resources = Resources::new(&rs.device, &rs.adapter, rs.target_format, ctx.clone())?;
    rs.renderer.write().callback_resources.insert(resources);
    Ok(())
}

/// L'errore che la scheda video ha dato a un quadro della vista, se c'è.
fn failure(rs: &egui_wgpu::RenderState) -> Option<Unavailable> {
    let renderer = rs.renderer.read();
    renderer
        .callback_resources
        .get::<Resources>()
        .and_then(|r| r.failed.clone())
}

/// Libera il bersaglio della vista nel disegnatore di egui di `rs`.
fn release(rs: &egui_wgpu::RenderState) {
    if let Some(r) = rs
        .renderer
        .write()
        .callback_resources
        .get_mut::<Resources>()
    {
        r.release();
    }
}

/// Che cosa la pagina sa della scheda video per la vista.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Gpu<'a> {
    /// Le risorse sono nel disegnatore: la vista si disegna.
    Ready,
    /// La vista non c'è, con il perché.
    Unavailable(&'a Unavailable),
}

/// Il perché di una pagina che nessuno ha ancora guardato: senza un disegnatore
/// wgpu dato (le prove dell'interfaccia) la vista non c'è.
static NOT_PROBED: Unavailable = Unavailable::NoWgpu;

/// Quello che la pagina tiene della vista fra un quadro e l'altro: se la scheda video
/// la permette (guardato una volta, alla prima vista con il simulatore) e se il
/// bersaglio va liberato perché la vista non si disegna più.
#[derive(Debug, Default)]
pub(crate) struct ViewState {
    /// `None` finché nessuno ha guardato.
    gpu: Option<Result<(), Unavailable>>,
    /// La vista si è disegnata dall'ultimo giro.
    shown: bool,
    /// Il disegnatore può avere un bersaglio della vista.
    held: bool,
    /// L'ultima scena chiesta (le prove).
    #[cfg(test)]
    last: Option<Viewport3d>,
}

impl ViewState {
    /// Solo prove: la pagina con la scheda video già guardata, `gpu` com'è.
    #[cfg(test)]
    pub(crate) fn probed(gpu: Result<(), Unavailable>) -> ViewState {
        ViewState {
            gpu: Some(gpu),
            ..ViewState::default()
        }
    }

    /// Guarda la scheda video la prima volta (mette le risorse nel disegnatore di
    /// `rs`, o ricorda perché non si può); poi solo se un quadro ha dato un errore.
    pub(crate) fn probe(&mut self, rs: Option<&egui_wgpu::RenderState>, ctx: &egui::Context) {
        match (&self.gpu, rs) {
            (None, Some(rs)) => self.gpu = Some(install(rs, ctx)),
            (None, None) => self.gpu = Some(Err(Unavailable::NoWgpu)),
            (Some(Ok(())), Some(rs)) => {
                if let Some(e) = failure(rs) {
                    self.gpu = Some(Err(e));
                }
            }
            (Some(_), _) => {}
        }
    }

    /// La vista si è disegnata in questo giro (dopo l'ultimo `round`).
    pub(crate) fn shown(&self) -> bool {
        self.shown
    }

    /// Che cosa la pagina sa adesso.
    pub(crate) fn gpu(&self) -> Gpu<'_> {
        match &self.gpu {
            Some(Ok(())) => Gpu::Ready,
            Some(Err(why)) => Gpu::Unavailable(why),
            None => Gpu::Unavailable(&NOT_PROBED),
        }
    }

    /// La forma della scena `scene` nel rettangolo `rect`, e il segno che in questo giro
    /// la vista c'è.
    pub(crate) fn show(&mut self, rect: Rect, scene: &Scene) -> egui::PaintCallback {
        self.shown = true;
        self.held = true;
        #[cfg(test)]
        {
            self.last = Some(Viewport3d {
                rect,
                clear: scene.style.sky,
            });
        }
        scene_callback(rect, scene)
    }

    /// Solo prove: la forma della vista vuota (il solo fondo) nel rettangolo `rect`.
    #[cfg(test)]
    pub(crate) fn callback(&mut self, rect: Rect, clear: Color32) -> egui::PaintCallback {
        self.shown = true;
        self.held = true;
        self.last = Some(Viewport3d { rect, clear });
        viewport_callback(rect, clear)
    }

    /// L'ultima scena chiesta (le prove).
    #[cfg(test)]
    pub(crate) fn last(&self) -> Option<Viewport3d> {
        self.last
    }

    /// Il giro della pagina, prima del disegno (`Page::poll`, anche quando la pagina
    /// non è a schermo): dice se liberare il bersaglio, perché dall'ultimo giro la
    /// vista non si è disegnata (pagina lasciata, una scheda vera al posto del
    /// simulatore, o la finestra ridotta a icona, quando il guscio fa girare solo
    /// `App::logic`). Nelle prove dimentica l'ultima scena: quella del giro la mette il
    /// disegno.
    pub(crate) fn round(&mut self) -> bool {
        #[cfg(test)]
        {
            self.last = None;
        }
        let release = self.held && !self.shown;
        if release {
            self.held = false;
        }
        self.shown = false;
        release
    }

    /// Il giro della pagina nel programma: libera il bersaglio quando `round` lo dice, e
    /// dice se la vista è stata lasciata (chi l'ha usata rimette a posto quello che ha
    /// acceso).
    pub(crate) fn poll(&mut self, rs: Option<&egui_wgpu::RenderState>) -> bool {
        let left = self.round();
        if left {
            if let Some(rs) = rs {
                release(rs);
            }
        }
        left
    }
}

/// Solo prove: l'errore vero di uno shader che non compila, sul disegnatore software
/// di Windows (WARP), come la pagina lo riceve.
#[cfg(test)]
pub(crate) fn broken_shader_error() -> Unavailable {
    let w = target::tests::warp();
    let surface = wgpu::TextureFormat::Rgba8Unorm;
    match Resources::with_shader(
        &w.device,
        &w.adapter,
        surface,
        egui::Context::default(),
        "fn (",
    ) {
        Ok(_) => panic!("lo shader rotto è stato accettato"),
        Err(e) => e,
    }
}

#[cfg(test)]
mod tests {
    use super::target::tests::warp;
    use super::*;
    use crate::theme::{tokens, ThemeKind};
    use eframe::egui::{pos2, vec2};

    /// Il passo della finestra è quello che la pipeline di copertura si aspetta: le
    /// opzioni con cui `main.rs` apre la finestra hanno il disegnatore wgpu, un solo
    /// campione e nessuna profondità.
    #[test]
    fn the_window_pass_is_what_the_blit_pipeline_expects() {
        let options = crate::native_options();
        assert_eq!(options.renderer, eframe::Renderer::Wgpu);
        assert_eq!(options.multisampling, 0);
        assert_eq!(options.depth_buffer, 0);
        assert_eq!(options.stencil_buffer, 0);
    }

    /// `glam`, il solo crate nuovo della vista, è nelle note di terze parti che la MSI
    /// porta (`installer/terze_parti.py`): la riga con versione e licenza, e i due
    /// testi delle licenze dal suo pacchetto.
    #[test]
    fn glam_is_in_the_licence_list() {
        let notices = include_str!("../../../installer/Licenze-terze-parti.txt");
        assert!(
            notices
                .lines()
                .any(|l| l.starts_with("glam 0.34.3  MIT OR Apache-2.0  ")),
            "manca la riga di glam"
        );
        for file in ["LICENSE-MIT", "LICENSE-APACHE"] {
            assert!(
                notices.lines().any(|l| l.starts_with("Da: ")
                    && l.contains("glam 0.34.3")
                    && l.contains(file)),
                "manca il testo {file} di glam"
            );
        }
    }

    /// Il posto della scena: angolo e misura come il viewport che egui-wgpu imposta
    /// per un rettangolo tutto nella finestra (`viewport_in_pixels`), alle scale delle
    /// prove e con spigoli a mezzo punto; fuori dalla finestra l'angolo resta vero
    /// (egui lo taglia, la scena no); mai 0, mai oltre il limite, NaN vale 0.
    #[test]
    fn the_scene_is_placed_like_egui_s_viewport() {
        let screen = [4000, 3000];
        for ppp in crate::testkit::SCALES {
            for (x, y, w, h) in [
                (10.0, 20.0, 400.5, 300.0),
                (78.3, 131.7, 714.0, 615.25),
                (0.5, 0.5, 1.5, 2.5),
            ] {
                let rect = Rect::from_min_size(pos2(x, y), vec2(w, h));
                let at = Placement::of(rect, ppp, 8192);
                let info = egui::PaintCallbackInfo {
                    viewport: rect,
                    clip_rect: rect,
                    pixels_per_point: ppp,
                    screen_size_px: screen,
                };
                let v = info.viewport_in_pixels();
                assert_eq!(at.origin, [v.left_px, v.top_px], "{ppp} {rect:?}");
                assert_eq!(
                    at.used,
                    [v.width_px as u32, v.height_px as u32],
                    "{ppp} {rect:?}"
                );
            }
        }
        let out = Rect::from_min_size(pos2(-3.0, -1.0), vec2(10.0, 10.0));
        assert_eq!(
            Placement::of(out, 2.0, 8192),
            Placement {
                origin: [-6, -2],
                used: [20, 20]
            }
        );
        let r = Rect::from_min_size(pos2(0.0, 0.0), vec2(1000.0, 10.0));
        assert_eq!(Placement::of(r, 2.0, 512).used, [512, 20]);
        let none = Rect::from_min_size(pos2(0.0, 0.0), vec2(0.0, -3.0));
        assert_eq!(Placement::of(none, 1.0, 8192).used, [1, 1]);
        let nan = Rect::from_min_size(pos2(0.0, 0.0), vec2(f32::NAN, 10.0));
        assert_eq!(Placement::of(nan, 1.0, 8192).used, [1, 10]);
    }

    /// Il verdetto degli ambiti d'errore: un ambito che non risponde è un errore, mai
    /// «tutto bene»; il primo errore vince; solo tutti pronti e puliti è `Ok`.
    #[test]
    fn an_unready_error_scope_is_an_error() {
        let clean: [Option<Option<&str>>; 3] = [Some(None); 3];
        assert_eq!(judge(clean), Ok(()));
        assert_eq!(
            judge([Some(None::<&str>), None, Some(None)]),
            Err(Unavailable::Device(NOT_READY.into()))
        );
        assert_eq!(
            judge([Some(Some("interno")), None, Some(Some("memoria"))]),
            Err(Unavailable::Device("interno".into()))
        );
        // Un errore vero dopo un ambito senza risposta dice di più: vince lui.
        assert_eq!(
            judge([None, Some(None), Some(Some("memoria"))]),
            Err(Unavailable::Device("memoria".into()))
        );
        assert_eq!(settled(std::future::pending::<()>()), None);
    }

    /// Il testo della vista che non c'è: che cosa e perché, in parole.
    #[test]
    fn the_unavailable_text_says_what_and_why() {
        assert_eq!(
            Unavailable::NoWgpu.text(),
            "La vista 3D non è disponibile su questo PC: la scheda video non la permette."
        );
        let e = Unavailable::device(&"Out of memory\nsecond line");
        assert_eq!(e, Unavailable::Device("Out of memory".into()));
        assert_eq!(
            e.text(),
            "La vista 3D non è disponibile su questo PC: la scheda video l'ha rifiutata \
             (Out of memory)."
        );
        assert_eq!(
            Unavailable::device(&"").text(),
            "La vista 3D non è disponibile su questo PC: la scheda video l'ha rifiutata."
        );
        // I testi dal più completo: il motivo della scheda video si può togliere.
        assert_eq!(e.texts(), [e.text(), Unavailable::device(&"").text()]);
        assert_eq!(Unavailable::NoWgpu.texts(), [Unavailable::NoWgpu.text()]);
        assert_eq!(
            Unavailable::device(&"").texts(),
            [Unavailable::device(&"").text()]
        );
    }

    /// Senza un disegnatore wgpu la vista non c'è e lo dice; una pagina mai guardata
    /// dice lo stesso; una volta guardata la risposta resta.
    #[test]
    fn without_wgpu_the_view_is_unavailable() {
        let mut v = ViewState::default();
        assert_eq!(v.gpu(), Gpu::Unavailable(&Unavailable::NoWgpu));
        v.probe(None, &egui::Context::default());
        assert_eq!(v.gpu(), Gpu::Unavailable(&Unavailable::NoWgpu));
        let mut ready = ViewState::probed(Ok(()));
        ready.probe(None, &egui::Context::default());
        assert_eq!(ready.gpu(), Gpu::Ready);
    }

    /// Il bersaglio si libera il giro dopo quello in cui la vista non si è più
    /// disegnata, una volta sola; finché si disegna resta.
    #[test]
    fn the_target_is_released_once_the_view_is_gone() {
        let mut v = ViewState::probed(Ok(()));
        assert!(!v.round(), "mai disegnata: niente da liberare");
        let r = Rect::from_min_size(pos2(0.0, 0.0), vec2(10.0, 10.0));
        v.callback(r, Color32::BLACK);
        assert!(!v.round(), "disegnata nell'ultimo giro");
        v.callback(r, Color32::BLACK);
        assert!(!v.round());
        assert!(v.round(), "pagina lasciata");
        assert!(!v.round(), "già liberato");
    }

    /// I colori della scena sono i token del tema: ogni ruolo al suo posto, nei due temi.
    #[test]
    fn the_scene_style_takes_the_theme_tokens() {
        for kind in [ThemeKind::Dark, ThemeKind::Light] {
            let t = tokens(kind);
            let s = SceneStyle::new(&t);
            assert_eq!(s.sky, t.train_sky);
            assert_eq!(s.ground, t.train_ground);
            assert_eq!(s.grid, t.train_grid);
            assert_eq!(s.grid_major, t.train_grid_major);
            assert_eq!(s.pad, t.train_pad);
            assert_eq!(s.pad_mark, t.train_pad_mark);
            assert_eq!(s.cone, t.train_cone);
            assert_eq!(s.pole, t.train_pole);
            assert_eq!(s.gate, t.train_gate);
            assert_eq!(s.bound, t.train_bound);
            assert_eq!(s.shadow, t.train_shadow);
            assert_eq!(s.plumb, t.train_plumb);
            assert_eq!((s.path, s.next), (t.train_path, t.train_next));
            // Il drone ha i ruoli di colore del figurino (`DroneStyle::live`).
            assert_eq!((s.body, s.plate, s.minor), (t.tx, t.panel, t.tx2));
        }
        assert_ne!(
            SceneStyle::new(&tokens(ThemeKind::Dark)),
            SceneStyle::new(&tokens(ThemeKind::Light))
        );
    }

    /// La mappa dei motori del banco (Motor1-4 su OUT1-4) con `changes` (`None` toglie il
    /// parametro).
    fn map_with(changes: &[(&str, Option<f32>)]) -> Result<QuadMap, MapError> {
        let mut p: std::collections::HashMap<String, f32> =
            gc_core::sim::bench_params().into_iter().collect();
        for (name, value) in changes {
            match value {
                Some(v) => p.insert((*name).to_string(), *v),
                None => p.remove(*name),
            };
        }
        gc_core::calc::motors::quad_map(&p)
    }

    fn received(values: [u16; crate::quad::RAW_OUTPUTS], age_ms: u64) -> LiveOutputs {
        LiveOutputs::Received {
            values,
            age: std::time::Duration::from_millis(age_ms),
        }
    }

    /// Le eliche girano solo da armato con almeno un motore della mappa sopra la soglia
    /// `MOT_PWM_MIN` (la stessa lettura di `quad.rs`); un dato che manca o che non vale
    /// (armamento, mappa, uscite, età, soglia) le lascia ferme, e una mappa non
    /// standard (motori sulle uscite 5-8) si legge dalle uscite giuste.
    #[test]
    fn props_spinning_needs_armed_and_a_mapped_output_above_the_threshold() {
        let map = map_with(&[]);
        let (min, max) = (Some(1000.0), Some(2000.0));
        let high = received([1000, 1000, 1250, 1000, 0, 0, 0, 0], 100);
        let spin = |armed, map: &Result<QuadMap, MapError>, out, min, max| {
            props_spinning(armed, map, out, min, max)
        };
        assert!(spin(Some(true), &map, high, min, max));
        let idle = received([1000, 1000, 1000, 1000, 0, 0, 0, 0], 100);
        assert!(!spin(Some(true), &map, idle, min, max), "alla soglia no");
        assert!(!spin(Some(false), &map, high, min, max), "disarmato");
        assert!(!spin(None, &map, high, min, max), "armamento ignoto");
        assert!(
            !spin(Some(true), &map, LiveOutputs::Missing, min, max),
            "uscite ignote"
        );
        assert!(
            !spin(
                Some(true),
                &map,
                received([1000, 1000, 1250, 1000, 0, 0, 0, 0], 1500),
                min,
                max
            ),
            "uscite scadute"
        );
        assert!(!spin(Some(true), &map, high, None, max), "soglia non letta");
        assert!(
            !spin(Some(true), &map, high, min, None),
            "massimo non letto"
        );
        assert!(
            !spin(Some(true), &map, high, Some(0.0), max),
            "soglia che il firmware rifiuta (MOT_PWM_MIN 0)"
        );
        let refused = map_with(&[("FRAME_CLASS", Some(2.0))]);
        assert!(refused.is_err());
        assert!(
            !spin(Some(true), &refused, high, min, max),
            "mappa rifiutata"
        );
        // Motori sulle uscite 5-8: la mappa le indica, la prima quaterna è un'altra cosa
        // (non motori). Una uscita sopra la soglia sulle prime quattro non fa girare
        // niente, una sulle ultime quattro sì: con la firma vecchia sarebbe il contrario.
        let mut moved: Vec<(&str, Option<f32>)> = Vec::new();
        let names: Vec<String> = (1..=8).map(|n| format!("SERVO{n}_FUNCTION")).collect();
        for (n, name) in names.iter().enumerate() {
            let function = if n < 4 { 0.0 } else { 33.0 + (n - 4) as f32 };
            moved.push((name.as_str(), Some(function)));
        }
        let map5 = map_with(&moved);
        assert!(map5.is_ok(), "{map5:?}");
        let on_first = received([1500, 1500, 1500, 1500, 1000, 1000, 1000, 1000], 100);
        let on_last = received([1000, 1000, 1000, 1000, 1000, 1000, 1500, 1000], 100);
        assert!(
            !spin(Some(true), &map5, on_first, min, max),
            "uscite 1-4 non sono motori"
        );
        assert!(
            spin(Some(true), &map5, on_last, min, max),
            "uscita 7 è un motore"
        );
    }

    /// Il verso dello schermo di un punto fuori vista: a destra, a sinistra, in alto e
    /// in basso guardando a nord; dietro l'occhio il verso in cui girare (a destra se il
    /// punto sta a destra); sullo sguardo nessun verso.
    #[test]
    fn the_direction_points_where_to_turn_even_behind_the_eye() {
        let eye = Eye {
            pos: P3::new(0.0, 0.0, -2.0),
            target: P3::new(10.0, 0.0, -2.0),
            vfov_deg: 40.0,
        };
        let dir = |p: P3| direction(&eye, p).unwrap_or_else(|| panic!("{p:?}"));
        let unit = |v: egui::Vec2| (v.length() - 1.0).abs() < 1.0e-5;
        let right = dir(P3::new(10.0, 30.0, -2.0));
        assert!(
            unit(right) && right.x > 0.99 && right.y.abs() < 1.0e-4,
            "{right:?}"
        );
        let left = dir(P3::new(10.0, -30.0, -2.0));
        assert!(unit(left) && left.x < -0.99, "{left:?}");
        let up = dir(P3::new(10.0, 0.0, -30.0));
        assert!(unit(up) && up.y < -0.99 && up.x.abs() < 1.0e-4, "{up:?}");
        let down = dir(P3::new(10.0, 0.0, 30.0));
        assert!(unit(down) && down.y > 0.99, "{down:?}");
        // Dietro l'occhio: il punto è a est e alle spalle, `project` non lo ha.
        let behind = P3::new(-10.0, 5.0, -2.0);
        assert_eq!(project(&eye, 1.5, behind), None);
        let turn = dir(behind);
        assert!(unit(turn) && turn.x > 0.99, "dietro a destra: {turn:?}");
        let behind_left = dir(P3::new(-10.0, -5.0, -2.0));
        assert!(behind_left.x < -0.99, "{behind_left:?}");
        // Fuori dal campo ma davanti: `project` esce da 0..1 dal lato che dice il verso.
        let out = project(&eye, 1.5, P3::new(10.0, 30.0, -2.0)).unwrap_or_else(|| panic!("fuori"));
        assert!(out.x > 1.0);
        // Sullo sguardo e non finito: nessun verso.
        assert_eq!(direction(&eye, P3::new(20.0, 0.0, -2.0)), None);
        assert_eq!(direction(&eye, P3::new(-20.0, 0.0, -2.0)), None);
        assert_eq!(direction(&eye, P3::new(f32::NAN, 0.0, -2.0)), None);
        // Con lo sguardo a nord dall'alto (il «su» è il nord) l'est sta a destra.
        let top = Eye {
            pos: P3::new(0.0, 0.0, -30.0),
            target: P3::new(0.0, 0.0, 0.0),
            vfov_deg: 40.0,
        };
        let east = direction(&top, P3::new(0.0, 20.0, 0.0)).unwrap_or_else(|| panic!("est"));
        let north = direction(&top, P3::new(20.0, 0.0, 0.0)).unwrap_or_else(|| panic!("nord"));
        assert!(east.x > 0.99, "{east:?}");
        assert!(north.y < -0.99, "il nord è in alto: {north:?}");
    }

    /// La forma della scena copre il rettangolo, come quella del fondo; una scena senza
    /// drone (posa ignota) ha comunque il suo quadro.
    #[test]
    fn the_scene_callback_covers_the_rect() {
        let world = World {
            solids: vec![],
            bound_half: 0.0,
        };
        let eye = gc_core::training::camera::eye(
            gc_core::training::camera::CameraKind::PilotSpot,
            None,
            None,
            None,
            0.0,
            1.5,
        );
        let scene = Scene {
            world: &world,
            drone: None,
            eye,
            route: None,
            style: SceneStyle::new(&tokens(ThemeKind::Dark)),
            grid: true,
        };
        let rect = Rect::from_min_size(pos2(10.0, 20.0), vec2(300.0, 200.0));
        let shape = scene_callback(rect, &scene);
        assert_eq!(shape.rect, rect);
    }

    /// Una finestra finta di `size` pixel nel formato `format`.
    pub(super) fn window(
        device: &wgpu::Device,
        size: [u32; 2],
        format: wgpu::TextureFormat,
    ) -> wgpu::Texture {
        device.create_texture(&wgpu::TextureDescriptor {
            label: Some("finestra finta"),
            size: wgpu::Extent3d {
                width: size[0],
                height: size[1],
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC,
            view_formats: &[],
        })
    }

    /// Un quadro come lo fa egui-wgpu: `prepare` del richiamo, poi il passo della
    /// finestra `out` (pulita di nero) con il viewport del rettangolo tagliato allo
    /// schermo e `paint`. I pixel della finestra.
    fn frame(
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        resources: &mut CallbackResources,
        callback: &Viewport3d,
        ppp: f32,
        out: &wgpu::Texture,
    ) -> Vec<u8> {
        frame_of(device, queue, resources, callback, callback.rect, ppp, out)
    }

    /// `frame` per un richiamo qualunque nel rettangolo `rect`.
    pub(super) fn frame_of(
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        resources: &mut CallbackResources,
        callback: &impl CallbackTrait,
        rect: Rect,
        ppp: f32,
        out: &wgpu::Texture,
    ) -> Vec<u8> {
        let screen = [out.width(), out.height()];
        let view = out.create_view(&wgpu::TextureViewDescriptor::default());
        let descriptor = ScreenDescriptor {
            size_in_pixels: screen,
            pixels_per_point: ppp,
        };
        let mut encoder = device.create_command_encoder(&wgpu::CommandEncoderDescriptor::default());
        callback.prepare(device, queue, &descriptor, &mut encoder, resources);
        {
            let mut pass = encoder
                .begin_render_pass(&wgpu::RenderPassDescriptor {
                    label: Some("finestra finta"),
                    color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                        view: &view,
                        depth_slice: None,
                        resolve_target: None,
                        ops: wgpu::Operations {
                            load: wgpu::LoadOp::Clear(wgpu::Color::BLACK),
                            store: wgpu::StoreOp::Store,
                        },
                    })],
                    depth_stencil_attachment: None,
                    timestamp_writes: None,
                    occlusion_query_set: None,
                    multiview_mask: None,
                })
                .forget_lifetime();
            let info = egui::PaintCallbackInfo {
                viewport: rect,
                clip_rect: rect,
                pixels_per_point: ppp,
                screen_size_px: screen,
            };
            let v = info.viewport_in_pixels();
            pass.set_viewport(
                v.left_px as f32,
                v.top_px as f32,
                v.width_px as f32,
                v.height_px as f32,
                0.0,
                1.0,
            );
            callback.paint(info, &mut pass, resources);
        }
        queue.submit([encoder.finish()]);
        target::read_back(device, queue, out)
    }

    /// Le risorse della vista per una finestra nel formato `surface`.
    pub(super) fn resources(
        device: &wgpu::Device,
        adapter: &wgpu::Adapter,
        surface: wgpu::TextureFormat,
    ) -> CallbackResources {
        let mut resources = CallbackResources::default();
        let r = Resources::new(device, adapter, surface, egui::Context::default())
            .unwrap_or_else(|e| panic!("{surface:?}: {e:?}"));
        resources.insert(r);
        resources
    }

    /// La misura allocata del bersaglio, se c'è.
    fn allocated(resources: &CallbackResources) -> Option<[u32; 2]> {
        resources
            .get::<Resources>()
            .and_then(|r| r.target.as_ref())
            .map(Target::size)
    }

    /// Il richiamo intero sul disegnatore software di Windows: `prepare` rende la scena
    /// e `paint` copre il rettangolo di una texture che fa da finestra, nei due formati
    /// della finestra (con e senza sRGB) e nei due temi; fuori dal rettangolo la
    /// finestra resta com'era. La stessa scena non si rende due volte, e liberata si
    /// rifà.
    #[test]
    #[cfg_attr(not(windows), ignore = "WARP è il disegnatore software di Windows")]
    fn the_callback_paints_the_scene_into_the_window() {
        let w = warp();
        let (adapter, device, queue) = (&w.adapter, &w.device, &w.queue);
        // Il rettangolo della vista: i pixel da 10 a 30 in x, da 5 a 25 in y, a 2
        // pixel per punto, in una finestra di 40 × 30.
        let ppp = 2.0;
        let rect = Rect::from_min_size(pos2(5.0, 2.5), vec2(10.0, 10.0));
        for surface in [
            wgpu::TextureFormat::Rgba8Unorm,
            wgpu::TextureFormat::Rgba8UnormSrgb,
        ] {
            for kind in [ThemeKind::Dark, ThemeKind::Light] {
                let case = format!("{surface:?} {kind:?}");
                let clear = tokens(kind).sky;
                let mut res = resources(device, adapter, surface);
                let out = window(device, [40, 30], surface);
                let callback = Viewport3d { rect, clear };
                let pixels = frame(device, queue, &mut res, &callback, ppp, &out);
                assert_eq!(allocated(&res), Some([64, 64]), "{case}");
                let inside = |x: u32, y: u32| (10..30).contains(&x) && (5..25).contains(&y);
                for (i, px) in pixels.chunks(4).enumerate() {
                    let (x, y) = (i as u32 % 40, i as u32 / 40);
                    let want = if inside(x, y) {
                        clear.to_array()
                    } else {
                        [0, 0, 0, 255]
                    };
                    let near = px.iter().zip(want).all(|(a, b)| a.abs_diff(b) <= 1);
                    assert!(near, "{case}: pixel {x},{y} {px:?} invece di {want:?}");
                }
                // La stessa scena non si rende di nuovo; liberata, si rifà.
                let mut encoder =
                    device.create_command_encoder(&wgpu::CommandEncoderDescriptor::default());
                let r = res
                    .get_mut::<Resources>()
                    .unwrap_or_else(|| panic!("risorse"));
                let again = r
                    .target
                    .as_mut()
                    .map(|t| t.render(&mut encoder, [20, 20], clear));
                assert_eq!(again, Some(false), "{case}");
                r.release();
                assert_eq!(allocated(&res), None, "{case}: liberato");
                frame(device, queue, &mut res, &callback, ppp, &out);
                assert_eq!(allocated(&res), Some([64, 64]), "{case}: rifatto");
            }
        }
    }

    /// Un pixel della scena per pixel della finestra, a partire dall'angolo del
    /// rettangolo, anche con il rettangolo in parte fuori dalla finestra (egui-wgpu
    /// taglia il viewport allo schermo, la scena non si stira). La scena ha un
    /// disegno: ogni pixel porta in rosso e verde la sua colonna e la sua riga.
    #[test]
    #[cfg_attr(not(windows), ignore = "WARP è il disegnatore software di Windows")]
    fn the_scene_maps_one_to_one_even_partly_off_screen() {
        let w = warp();
        let (adapter, device, queue) = (&w.adapter, &w.device, &w.queue);
        let surface = wgpu::TextureFormat::Rgba8Unorm;
        let ppp = 2.0;
        for corner in [pos2(5.0, 2.5), pos2(-3.0, -1.0), pos2(14.0, 9.0)] {
            let case = format!("{corner:?}");
            let rect = Rect::from_min_size(corner, vec2(10.0, 10.0));
            let at = Placement::of(rect, ppp, 8192);
            let mut res = resources(device, adapter, surface);
            let out = window(device, [40, 30], surface);
            let callback = Viewport3d {
                rect,
                clear: Color32::BLACK,
            };
            frame(device, queue, &mut res, &callback, ppp, &out);
            let size = allocated(&res).unwrap_or_else(|| panic!("{case}: bersaglio"));
            let pattern: Vec<u8> = (0..size[1])
                .flat_map(|y| (0..size[0]).flat_map(move |x| [x as u8, y as u8, 0, 255]))
                .collect();
            let r = res.get::<Resources>().unwrap_or_else(|| panic!("risorse"));
            let t = r.target.as_ref().unwrap_or_else(|| panic!("bersaglio"));
            queue.write_texture(
                wgpu::TexelCopyTextureInfo {
                    texture: t.resolved_view().texture(),
                    mip_level: 0,
                    origin: wgpu::Origin3d::ZERO,
                    aspect: wgpu::TextureAspect::All,
                },
                &pattern,
                wgpu::TexelCopyBufferLayout {
                    offset: 0,
                    bytes_per_row: Some(4 * size[0]),
                    rows_per_image: Some(size[1]),
                },
                t.resolved_view().texture().size(),
            );
            // La stessa scena: `prepare` non la rende di nuovo, il disegno resta.
            let pixels = frame(device, queue, &mut res, &callback, ppp, &out);
            let [ox, oy] = at.origin;
            let (w, h) = (at.used[0] as i32, at.used[1] as i32);
            for (i, px) in pixels.chunks(4).enumerate() {
                let (x, y) = (i as i32 % 40, i as i32 / 40);
                let (sx, sy) = (x - ox, y - oy);
                let want = if (0..w).contains(&sx) && (0..h).contains(&sy) {
                    [sx as u8, sy as u8, 0, 255]
                } else {
                    [0, 0, 0, 255]
                };
                assert_eq!(px, want, "{case}: pixel {x},{y}");
            }
        }
    }

    /// Nessun errore di una creazione della vista arriva al gestore di fabbrica di
    /// wgpu (che va in panico): uno shader che non compila e una finestra in un formato
    /// in cui non si disegna diventano il testo della vista.
    #[test]
    #[cfg_attr(not(windows), ignore = "WARP è il disegnatore software di Windows")]
    fn a_broken_shader_or_surface_is_unavailable_not_a_panic() {
        let w = warp();
        let (adapter, device) = (&w.adapter, &w.device);
        let ctx = egui::Context::default();
        let surface = wgpu::TextureFormat::Rgba8Unorm;
        let broken = Resources::with_shader(device, adapter, surface, ctx.clone(), "fn (");
        assert!(matches!(broken, Err(Unavailable::Device(_))), "shader");
        let depth = wgpu::TextureFormat::Depth32Float;
        let refused = Resources::new(device, adapter, depth, ctx);
        assert!(matches!(refused, Err(Unavailable::Device(_))), "superficie");
    }

    /// Una misura che la scheda video rifiuta durante un quadro: niente panico, il
    /// bersaglio tolto, l'errore ricordato per la pagina, e la vista non ci riprova a
    /// ogni quadro.
    #[test]
    #[cfg_attr(not(windows), ignore = "WARP è il disegnatore software di Windows")]
    fn a_device_error_in_a_frame_is_remembered_for_the_page() {
        let w = warp();
        let (adapter, device, queue) = (&w.adapter, &w.device, &w.queue);
        let mut res = resources(device, adapter, wgpu::TextureFormat::Rgba8Unorm);
        // Un limite più alto di quello vero: la texture si chiede e la scheda la rifiuta.
        if let Some(r) = res.get_mut::<Resources>() {
            r.max_side = u32::MAX;
        }
        let side = device.limits().max_texture_dimension_2d as f32 + 1.0;
        let callback = Viewport3d {
            rect: Rect::from_min_size(pos2(0.0, 0.0), vec2(side, 1.0)),
            clear: Color32::BLACK,
        };
        let out = window(device, [10, 10], wgpu::TextureFormat::Rgba8Unorm);
        let pixels = frame(device, queue, &mut res, &callback, 1.0, &out);
        assert!(
            pixels.chunks(4).all(|p| p == [0, 0, 0, 255]),
            "niente disegnato"
        );
        let r = res.get::<Resources>().unwrap_or_else(|| panic!("risorse"));
        assert!(
            matches!(r.failed, Some(Unavailable::Device(_))),
            "{:?}",
            r.failed
        );
        assert!(r.target.is_none() && r.bind.is_none());
        let failed = r.failed.clone();
        frame(device, queue, &mut res, &callback, 1.0, &out);
        let r = res.get::<Resources>().unwrap_or_else(|| panic!("risorse"));
        assert_eq!(r.failed, failed);
    }
}
