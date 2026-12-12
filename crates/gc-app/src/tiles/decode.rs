//! La decodifica delle tessere (spec §9.7): PNG per Strade, JPEG per Satellite,
//! sempre 256 × 256. Gira nei thread delle tessere, mai in quello dell'interfaccia;
//! la texture la crea poi `TileEngine::frame`.

use std::io::Cursor;

use eframe::egui::ColorImage;
use gc_core::flight::tiles::Layer;
use image::{ImageFormat, ImageReader, Limits};

/// Il lato di una tessera, in pixel.
pub(super) const SIDE: u32 = 256;

/// La memoria che un decodificatore può chiedere al più: un'immagine 256 × 256 in
/// RGBA a 16 bit per canale, con margine. Un file che dichiara di più non si apre.
const ALLOC_MAX: u64 = 4 * 1024 * 1024;

/// L'immagine di una tessera; `None` se non è del formato del servizio, non si
/// legge o non è 256 × 256 (`Outcome::Invalid`).
pub(super) fn decode(layer: Layer, bytes: &[u8]) -> Option<ColorImage> {
    let format = match layer {
        Layer::Streets => ImageFormat::Png,
        Layer::Satellite => ImageFormat::Jpeg,
    };
    let mut reader = ImageReader::with_format(Cursor::new(bytes), format);
    let mut limits = Limits::default();
    limits.max_image_width = Some(SIDE);
    limits.max_image_height = Some(SIDE);
    limits.max_alloc = Some(ALLOC_MAX);
    reader.limits(limits);
    let image = reader.decode().ok()?;
    if image.width() != SIDE || image.height() != SIDE {
        return None;
    }
    let rgba = image.to_rgba8();
    let side = SIDE as usize;
    (rgba.as_raw().len() == side * side * 4)
        .then(|| ColorImage::from_rgba_unmultiplied([side, side], rgba.as_raw()))
}

#[cfg(test)]
pub(super) mod tests {
    use super::*;
    use image::{ImageEncoder, Rgba, RgbaImage};

    /// Un PNG di `w` × `h` di un colore solo, per le prove.
    pub(in crate::tiles) fn png(w: u32, h: u32, rgb: [u8; 3]) -> Vec<u8> {
        let img = RgbaImage::from_pixel(w, h, Rgba([rgb[0], rgb[1], rgb[2], 255]));
        let mut out = Vec::new();
        let encoded = image::codecs::png::PngEncoder::new(&mut out).write_image(
            img.as_raw(),
            w,
            h,
            image::ExtendedColorType::Rgba8,
        );
        assert!(encoded.is_ok(), "codifica PNG");
        out
    }

    /// Un JPEG di `w` × `h` di un colore solo, per le prove.
    pub(in crate::tiles) fn jpeg(w: u32, h: u32, rgb: [u8; 3]) -> Vec<u8> {
        let img = image::RgbImage::from_pixel(w, h, image::Rgb(rgb));
        let mut out = Vec::new();
        let encoded = image::codecs::jpeg::JpegEncoder::new(&mut out).write_image(
            img.as_raw(),
            w,
            h,
            image::ExtendedColorType::Rgb8,
        );
        assert!(encoded.is_ok(), "codifica JPEG");
        out
    }

    #[test]
    fn tiles_decode_only_in_their_format_and_size() {
        let ok = decode(Layer::Streets, &png(256, 256, [10, 20, 30]));
        assert_eq!(ok.map(|i| i.size), Some([256, 256]));
        assert_eq!(
            decode(Layer::Satellite, &jpeg(256, 256, [200, 100, 50])).map(|i| i.size),
            Some([256, 256])
        );
        assert!(decode(Layer::Streets, &png(255, 256, [0, 0, 0])).is_none());
        assert!(decode(Layer::Streets, &png(512, 512, [0, 0, 0])).is_none());
        assert!(decode(Layer::Satellite, &png(256, 256, [0, 0, 0])).is_none());
        assert!(decode(Layer::Streets, b"{\"error\":{\"code\":498}}").is_none());
    }
}
