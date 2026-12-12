//! Il bersaglio della vista 3D: le texture dove si rende la scena. Il colore ha
//! l'antialiasing MSAA 4× e si risolve in una texture semplice, che il passo `paint`
//! copre sul rettangolo; la profondità è `Depth32Float`, invertita (si pulisce a 0, il
//! vicino vale 1: `draw`).
//!
//! Le texture si allocano a passi di `STEP` pixel per lato (`allocation`) e la scena
//! usa l'angolo in alto a sinistra grande quanto il rettangolo (`used`): trascinando
//! un divisore le texture si rifanno solo quando la misura passa un gradino, non a
//! ogni quadro (`fit`). La scena si rende di nuovo solo quando cambia, fondo o misura
//! usata (`Target::render`): una pagina ferma non chiede lavoro alla scheda video.
//!
//! Il colore sta in `Rgba8Unorm` con i byte del tema così come sono (sRGB): il fondo
//! di oggi si legge uguale al token. La conversione verso la superficie della
//! finestra la fa il passo `paint` (`scene3d`).

use eframe::egui::Color32;
use eframe::egui_wgpu::wgpu;

use super::{guarded, Unavailable};

/// Il formato del colore della scena e di quello risolto.
pub(crate) const COLOR: wgpu::TextureFormat = wgpu::TextureFormat::Rgba8Unorm;
/// Il formato della profondità.
pub(crate) const DEPTH: wgpu::TextureFormat = wgpu::TextureFormat::Depth32Float;
/// I campioni dell'antialiasing.
pub(crate) const SAMPLES: u32 = 4;
/// Gli usi del colore risolto: bersaglio della scena e lettura del passo `paint`; nelle
/// prove anche copia in uscita e in entrata (si legge, e ci si scrive una scena con un
/// disegno).
#[cfg(not(test))]
const RESOLVED_USAGE: wgpu::TextureUsages =
    wgpu::TextureUsages::RENDER_ATTACHMENT.union(wgpu::TextureUsages::TEXTURE_BINDING);
#[cfg(test)]
const RESOLVED_USAGE: wgpu::TextureUsages = wgpu::TextureUsages::RENDER_ATTACHMENT
    .union(wgpu::TextureUsages::TEXTURE_BINDING)
    .union(wgpu::TextureUsages::COPY_SRC)
    .union(wgpu::TextureUsages::COPY_DST);

/// Il gradino delle misure allocate, in pixel per lato.
pub(crate) const STEP: u32 = 64;

/// La misura da allocare per una scena di `used` pixel: ogni lato al gradino di
/// `STEP` sopra, mai oltre `max_side` (il limite della scheda video, che `used`
/// rispetta già).
pub(crate) fn allocation(used: [u32; 2], max_side: u32) -> [u32; 2] {
    used.map(|n| {
        let step = n.max(1).div_ceil(STEP).saturating_mul(STEP);
        step.min(max_side.max(n)).max(1)
    })
}

/// Le texture della scena e la loro misura allocata in pixel.
pub(crate) struct Target {
    /// Il colore con i campioni dell'antialiasing.
    color: wgpu::TextureView,
    /// Il colore risolto, quello che il passo `paint` legge (la vista tiene viva la
    /// sua texture).
    resolved_view: wgpu::TextureView,
    /// La profondità, con gli stessi campioni del colore.
    depth: wgpu::TextureView,
    size: [u32; 2],
    /// Il fondo, la misura usata e il numero della scena dell'ultima scena resa: la
    /// stessa scena non si rende due volte.
    drawn: Option<(Color32, [u32; 2], u64)>,
}

impl Target {
    /// Le texture per `size` pixel, nei tre ambiti d'errore di wgpu (`guarded`): un
    /// errore della scheda video (memoria, misura rifiutata, errore interno) diventa
    /// `Unavailable::Device`, mai un panico.
    pub(crate) fn new(device: &wgpu::Device, size: [u32; 2]) -> Result<Target, Unavailable> {
        guarded(device, || {
            let extent = wgpu::Extent3d {
                width: size[0],
                height: size[1],
                depth_or_array_layers: 1,
            };
            let texture = |label, format, samples, usage| {
                device.create_texture(&wgpu::TextureDescriptor {
                    label: Some(label),
                    size: extent,
                    mip_level_count: 1,
                    sample_count: samples,
                    dimension: wgpu::TextureDimension::D2,
                    format,
                    usage,
                    view_formats: &[],
                })
            };
            let color = texture(
                "vista 3D: colore",
                COLOR,
                SAMPLES,
                wgpu::TextureUsages::RENDER_ATTACHMENT,
            );
            let resolved = texture("vista 3D: colore risolto", COLOR, 1, RESOLVED_USAGE);
            let depth = texture(
                "vista 3D: profondità",
                DEPTH,
                SAMPLES,
                wgpu::TextureUsages::RENDER_ATTACHMENT,
            );
            let view = |t: &wgpu::Texture| t.create_view(&wgpu::TextureViewDescriptor::default());
            Target {
                color: view(&color),
                resolved_view: view(&resolved),
                depth: view(&depth),
                size,
                drawn: None,
            }
        })
    }

    /// La misura allocata in pixel.
    pub(crate) fn size(&self) -> [u32; 2] {
        self.size
    }

    /// Il colore risolto, per il passo `paint`.
    pub(crate) fn resolved_view(&self) -> &wgpu::TextureView {
        &self.resolved_view
    }

    /// Rende il solo fondo `clear` (colore e profondità puliti) di `used` pixel, se
    /// non è già reso: `render_scene` senza scena. Dice se l'ha reso. Solo prove: la
    /// vista vera rende sempre con `render_scene`.
    #[cfg(test)]
    pub(crate) fn render(
        &mut self,
        encoder: &mut wgpu::CommandEncoder,
        used: [u32; 2],
        clear: Color32,
    ) -> bool {
        self.render_scene(encoder, used, clear, 0, |_| {})
    }

    /// Rende la scena di `used` pixel (l'angolo in alto a sinistra delle texture) in
    /// `encoder` se è cambiata dall'ultima volta, cioè se il fondo, la misura usata o
    /// il numero `scene` (il suo contenuto: 0 è la scena vuota) sono diversi: pulisce
    /// colore e profondità e lascia a `draw` il disegno nel passo. Dice se l'ha resa.
    pub(crate) fn render_scene(
        &mut self,
        encoder: &mut wgpu::CommandEncoder,
        used: [u32; 2],
        clear: Color32,
        scene: u64,
        draw: impl FnOnce(&mut wgpu::RenderPass<'_>),
    ) -> bool {
        if self.drawn == Some((clear, used, scene)) {
            return false;
        }
        let [r, g, b, a] = clear.to_array();
        let channel = |v: u8| f64::from(v) / 255.0;
        let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("vista 3D: scena"),
            color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                view: &self.color,
                depth_slice: None,
                resolve_target: Some(&self.resolved_view),
                ops: wgpu::Operations {
                    load: wgpu::LoadOp::Clear(wgpu::Color {
                        r: channel(r),
                        g: channel(g),
                        b: channel(b),
                        a: channel(a),
                    }),
                    store: wgpu::StoreOp::Discard,
                },
            })],
            depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                view: &self.depth,
                depth_ops: Some(wgpu::Operations {
                    load: wgpu::LoadOp::Clear(0.0),
                    store: wgpu::StoreOp::Discard,
                }),
                stencil_ops: None,
            }),
            timestamp_writes: None,
            occlusion_query_set: None,
            multiview_mask: None,
        });
        draw(&mut pass);
        drop(pass);
        self.drawn = Some((clear, used, scene));
        true
    }
}

/// Il bersaglio di `slot` per una scena di `used` pixel: rifatto solo quando la
/// misura allocata (`allocation`) cambia, o non c'è ancora. Dice se l'ha rifatto; con
/// un errore il posto resta vuoto.
pub(crate) fn fit(
    slot: &mut Option<Target>,
    device: &wgpu::Device,
    used: [u32; 2],
    max_side: u32,
) -> Result<bool, Unavailable> {
    let size = allocation(used, max_side);
    if slot.as_ref().is_some_and(|t| t.size() == size) {
        return Ok(false);
    }
    *slot = None;
    *slot = Some(Target::new(device, size)?);
    Ok(true)
}

/// Solo prove: rende la scena vuota di `used` pixel con il fondo `clear` e ne
/// rilegge il colore risolto della parte usata, RGBA riga per riga senza spazi.
#[cfg(test)]
pub(crate) fn render_offscreen(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    used: [u32; 2],
    clear: Color32,
) -> Vec<u8> {
    let size = allocation(used, u32::MAX);
    let mut target = Target::new(device, size).unwrap_or_else(|e| panic!("bersaglio: {e:?}"));
    let mut encoder = device.create_command_encoder(&wgpu::CommandEncoderDescriptor::default());
    assert!(
        target.render(&mut encoder, used, clear),
        "la prima scena si rende"
    );
    queue.submit([encoder.finish()]);
    let all = read_back(device, queue, target.resolved_view.texture());
    let row = 4 * size[0] as usize;
    all.chunks(row)
        .take(used[1] as usize)
        .flat_map(|r| r[..4 * used[0] as usize].iter().copied())
        .collect()
}

/// Solo prove: i pixel di `texture` (4 byte per pixel), riga per riga senza spazi.
#[cfg(test)]
pub(crate) fn read_back(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    texture: &wgpu::Texture,
) -> Vec<u8> {
    let (w, h) = (texture.width(), texture.height());
    let row = 4 * w;
    // Le righe di una copia verso un buffer sono multiple di 256 byte.
    let align = wgpu::COPY_BYTES_PER_ROW_ALIGNMENT;
    let padded = row.div_ceil(align) * align;
    let buffer = device.create_buffer(&wgpu::BufferDescriptor {
        label: Some("vista 3D: lettura"),
        size: u64::from(padded * h),
        usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
        mapped_at_creation: false,
    });
    let mut encoder = device.create_command_encoder(&wgpu::CommandEncoderDescriptor::default());
    encoder.copy_texture_to_buffer(
        wgpu::TexelCopyTextureInfo {
            texture,
            mip_level: 0,
            origin: wgpu::Origin3d::ZERO,
            aspect: wgpu::TextureAspect::All,
        },
        wgpu::TexelCopyBufferInfo {
            buffer: &buffer,
            layout: wgpu::TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(padded),
                rows_per_image: Some(h),
            },
        },
        texture.size(),
    );
    queue.submit([encoder.finish()]);
    buffer.map_async(wgpu::MapMode::Read, .., |r| {
        r.unwrap_or_else(|e| panic!("lettura: {e}"));
    });
    device
        .poll(wgpu::PollType::wait_indefinitely())
        .unwrap_or_else(|e| panic!("attesa della scheda video: {e}"));
    let view = buffer
        .get_mapped_range(..)
        .unwrap_or_else(|e| panic!("lettura: {e}"));
    view.chunks(padded as usize)
        .flat_map(|r| r[..row as usize].iter().copied())
        .collect()
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::scene3d::settled;
    use crate::theme::{tokens, ThemeKind};

    /// Il blocco che tiene un solo dispositivo WARP alla volta nel programma di prova:
    /// più dispositivi WARP che disegnano insieme da thread diversi hanno fatto uscire il
    /// processo con STATUS_ACCESS_VIOLATION (visto sulle prove della scena, 5 volte su 8
    /// con sei prove insieme, mai in serie). **La causa prima non è diagnosticata**: la
    /// serializzazione è una mitigazione provata sul campo (0 uscite su 10 giri dopo, e
    /// su 6 giri dopo la correzione del blocco), non una spiegazione. Il blocco vive quanto il
    /// dispositivo (`Warp`), non quanto il thread: nessun dispositivo esiste senza di
    /// lui. È rientrante sullo stesso thread e passa a un altro quando l'ultimo `Warp` del
    /// thread muore (la prova, `the_hold_is_reentrant_on_a_thread_and_passes_to_another`, non
    /// crea dispositivi: nessuna prova tiene due dispositivi WARP vivi insieme).
    struct Hold {
        /// Il blocco è del thread, non si passa ad altri.
        _not_send: std::marker::PhantomData<*const ()>,
    }

    impl Hold {
        fn take() -> Hold {
            use std::sync::PoisonError;
            HELD.with(|held| {
                let mut held = held.borrow_mut();
                if held.depth == 0 {
                    held.guard = Some(LOCK.lock().unwrap_or_else(PoisonError::into_inner));
                }
                held.depth += 1;
            });
            Hold {
                _not_send: std::marker::PhantomData,
            }
        }
    }

    impl Drop for Hold {
        fn drop(&mut self) {
            HELD.with(|held| {
                let mut held = held.borrow_mut();
                held.depth = held.depth.saturating_sub(1);
                if held.depth == 0 {
                    held.guard = None;
                }
            });
        }
    }

    /// Il blocco globale e quello che ne sa il thread.
    static LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());

    #[derive(Default)]
    struct Held {
        depth: usize,
        guard: Option<std::sync::MutexGuard<'static, ()>>,
    }

    thread_local! {
        static HELD: std::cell::RefCell<Held> = std::cell::RefCell::new(Held::default());
    }

    /// Il disegnatore software di Windows (WARP, DirectX 12) con il suo blocco: non
    /// tocca la scheda video e dà gli stessi pixel su ogni PC. I campi muoiono nell'ordine
    /// in cui sono scritti, il blocco per ultimo: la coda e il dispositivo sono liberi
    /// prima che un'altra prova ne crei uno. Le prove tengono il `Warp` vivo per tutta
    /// la prova e ne leggono i campi per riferimento.
    pub(crate) struct Warp {
        pub(crate) adapter: wgpu::Adapter,
        pub(crate) device: wgpu::Device,
        pub(crate) queue: wgpu::Queue,
        _hold: Hold,
    }

    /// Un dispositivo WARP, con il blocco (`Hold`). Una prova alla volta.
    pub(crate) fn warp() -> Warp {
        let hold = Hold::take();
        let mut desc = wgpu::InstanceDescriptor::new_without_display_handle();
        desc.backends = wgpu::Backends::DX12;
        let instance = wgpu::Instance::new(desc);
        let adapter = settled(instance.request_adapter(&wgpu::RequestAdapterOptions {
            force_fallback_adapter: true,
            ..Default::default()
        }))
        .unwrap_or_else(|| panic!("WARP: risposta non pronta"))
        .unwrap_or_else(|e| panic!("WARP non disponibile: {e}"));
        let (device, queue) = settled(adapter.request_device(&wgpu::DeviceDescriptor::default()))
            .unwrap_or_else(|| panic!("WARP: risposta non pronta"))
            .unwrap_or_else(|e| panic!("WARP: {e}"));
        Warp {
            adapter,
            device,
            queue,
            _hold: hold,
        }
    }

    /// Nessun'altra parte di `gc-app` crea un'istanza di wgpu: il blocco di `warp` copre
    /// tutti i dispositivi WARP delle prove solo finché è lui l'unico a farli (l'app vera
    /// ne ha uno, quello di eframe, fuori da questi sorgenti).
    #[test]
    fn warp_is_the_only_place_that_creates_a_wgpu_instance() {
        fn count(dir: &std::path::Path, needle: &str) -> usize {
            let Ok(entries) = std::fs::read_dir(dir) else {
                return 0;
            };
            entries
                .filter_map(Result::ok)
                .map(|e| e.path())
                .map(|path| {
                    if path.is_dir() {
                        count(&path, needle)
                    } else if path.extension().is_some_and(|x| x == "rs") {
                        std::fs::read_to_string(&path)
                            .map_or(0, |text| text.matches(needle).count())
                    } else {
                        0
                    }
                })
                .sum()
        }
        // La stringa si compone qui: il suo testo intero non compare in questo file.
        let needle = format!("{}::{}(", "Instance", "new");
        let src = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("src");
        assert_eq!(count(&src, &needle), 1, "{needle} in gc-app/src");
    }

    /// Il blocco è rientrante sullo stesso thread (due `Hold` insieme non si bloccano a
    /// vicenda), resta preso finché ne vive uno solo, e quando l'ultimo muore un altro
    /// thread lo prende. Nessun dispositivo: la prova non tiene mai due WARP vivi insieme.
    #[test]
    fn the_hold_is_reentrant_on_a_thread_and_passes_to_another() {
        use std::sync::mpsc;
        use std::sync::TryLockError;
        let first = Hold::take();
        let second = Hold::take();
        let (took, took_rx) = mpsc::channel();
        let other = std::thread::spawn(move || {
            let _hold = Hold::take();
            took.send(()).ok();
        });
        assert!(
            matches!(LOCK.try_lock(), Err(TryLockError::WouldBlock)),
            "due blocchi: preso"
        );
        drop(second);
        assert!(
            matches!(LOCK.try_lock(), Err(TryLockError::WouldBlock)),
            "ne resta uno: ancora preso"
        );
        drop(first);
        took_rx
            .recv_timeout(crate::testkit::WAIT_LIMIT)
            .unwrap_or_else(|e| panic!("l'altro thread non ha preso il blocco: {e}"));
        other.join().unwrap_or_else(|_| panic!("l'altro thread"));
    }

    /// Ogni pixel della vista vuota è il fondo chiesto, nei due temi (il cielo del
    /// tema), con l'antialiasing e la profondità veri.
    #[test]
    #[cfg_attr(not(windows), ignore = "WARP è il disegnatore software di Windows")]
    fn the_viewport_clears_to_the_theme_colour() {
        let w = warp();
        let (device, queue) = (&w.device, &w.queue);
        for kind in [ThemeKind::Dark, ThemeKind::Light] {
            let clear = tokens(kind).sky;
            let pixels = render_offscreen(device, queue, [64, 48], clear);
            assert_eq!(pixels.len(), 64 * 48 * 4, "{kind:?}");
            for (i, px) in pixels.chunks(4).enumerate() {
                assert_eq!(px, clear.to_array(), "{kind:?}: pixel {i}");
            }
        }
    }

    /// La misura allocata: al gradino sopra, mai 0, mai oltre il limite (salvo una
    /// misura usata che lo passa già, che la scheda video rifiuterà).
    #[test]
    fn the_allocation_goes_up_in_steps() {
        assert_eq!(allocation([64, 48], 8192), [64, 64]);
        assert_eq!(allocation([65, 1], 8192), [128, 64]);
        assert_eq!(allocation([0, 0], 8192), [64, 64]);
        assert_eq!(allocation([8190, 10], 8192), [8192, 64]);
        assert_eq!(allocation([8193, 10], 8192), [8193, 64]);
    }

    /// Una misura nuova oltre il gradino rifà le texture, la stessa o una nello stesso
    /// gradino no; la scena si rende di nuovo solo con un fondo o una misura usata
    /// diversi, o con le texture nuove.
    #[test]
    #[cfg_attr(not(windows), ignore = "WARP è il disegnatore software di Windows")]
    fn the_viewport_follows_the_rect_size() {
        // La coda resta viva: senza, il dispositivo non dà più codificatori.
        let w = warp();
        let device = &w.device;
        let max = device.limits().max_texture_dimension_2d;
        let mut slot = None;
        assert_eq!(fit(&mut slot, device, [64, 48], max), Ok(true));
        assert_eq!(fit(&mut slot, device, [64, 48], max), Ok(false));
        assert_eq!(fit(&mut slot, device, [80, 48], max), Ok(true));
        assert_eq!(slot.as_ref().map(Target::size), Some([128, 64]));
        assert_eq!(fit(&mut slot, device, [100, 60], max), Ok(false));
        let sky = tokens(ThemeKind::Dark).sky;
        let mut encoder = device.create_command_encoder(&wgpu::CommandEncoderDescriptor::default());
        let target = slot.as_mut().unwrap_or_else(|| panic!("bersaglio"));
        assert!(target.render(&mut encoder, [100, 60], sky));
        assert!(!target.render(&mut encoder, [100, 60], sky), "stessa scena");
        assert!(
            target.render(&mut encoder, [101, 60], sky),
            "misura usata nuova"
        );
        assert!(target.render(&mut encoder, [101, 60], tokens(ThemeKind::Light).sky));
        assert_eq!(fit(&mut slot, device, [80, 65], max), Ok(true));
        let target = slot.as_mut().unwrap_or_else(|| panic!("bersaglio"));
        assert!(target.render(&mut encoder, [80, 65], sky), "texture nuove");
    }

    /// Trascinando il divisore un pixel per quadro, da 400 a 700 px, le texture si
    /// rifanno solo ai gradini (5 volte, la prima compresa: 448, 512, 576, 640, 704),
    /// non a ogni quadro (301).
    #[test]
    #[cfg_attr(not(windows), ignore = "WARP è il disegnatore software di Windows")]
    fn dragging_a_divider_rebuilds_only_at_the_steps() {
        let w = warp();
        let device = &w.device;
        let max = device.limits().max_texture_dimension_2d;
        let mut slot = None;
        let mut rebuilt = 0;
        for w in 400..=700 {
            if fit(&mut slot, device, [w, 300], max) == Ok(true) {
                rebuilt += 1;
            }
        }
        assert_eq!(rebuilt, 5);
    }

    /// Una misura che la scheda video rifiuta diventa il testo della vista, senza
    /// panico, e il posto resta vuoto.
    #[test]
    #[cfg_attr(not(windows), ignore = "WARP è il disegnatore software di Windows")]
    fn a_refused_size_is_an_error_not_a_panic() {
        let w = warp();
        let device = &w.device;
        let side = device.limits().max_texture_dimension_2d + 1;
        let mut slot = None;
        let error = fit(&mut slot, device, [side, 1], u32::MAX);
        assert!(matches!(error, Err(Unavailable::Device(_))), "{error:?}");
        assert!(slot.is_none());
    }
}
