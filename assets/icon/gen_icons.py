"""Disegna da codice l'icona di G-Controller e le immagini dell'installatore.

Uscite, accanto a questo file:
  g-controller.ico         16, 20, 24, 32, 40, 48, 64, 128, 256 px (eseguibile e installatore)
  g-controller-64.png      icona della finestra, incorporata da gc-app
  g-controller-256.png     la stessa a 256 px, per documenti
  g-controller-1024.png    la stessa in grande, per documenti e anteprime
  banner.bmp               493x58, fascia in alto delle finestre di WixUI
  dialog.bmp               493x312, fondo delle finestre di benvenuto e di fine
  preview-sizes.png        le icone a 16/24/32/48/256 su fondo chiaro e scuro

L'icona e' uno strumento di assetto su un quadrato arrotondato blu notte:
cielo e terra inclinati di 12 gradi (virata a destra) con la linea
dell'orizzonte bianca, il simbolo fisso del velivolo in ciano (due ali e il
punto, come nell'HUD delle bozze), l'indice di rollio magenta in cima e un
anello chiaro intorno. Ogni dimensione ha le sue misure, scelte perche' i
tratti cadano sui pixel:
  16 px      cerchio diviso e barra ciano
  20 px      cerchio diviso e barra ciano col punto centrale
  24 px      come 20, con l'anello
  32-40 px   anello, ali dritte staccate e punto
  48-64 px   tutto: ali a L, punto, anello, indice magenta
  128-256 px tutto, piu' la scala di rollio sull'anello
Fino a 64 px il simbolo sta un poco sopra il centro e l'orizzonte appena sotto,
perche' cielo e terra restino due meta' leggibili. Si disegna a 8 volte la
misura e si riduce con LANCZOS. Solo tinte piene, senza sfumature ne' ombre
(DESIGN.md, regola "Piano Unico").

Uso: python -B gen_icons.py   (Python 3 con Pillow)
"""

import io
import math
import struct
from dataclasses import dataclass, fields, replace
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

HERE = Path(__file__).resolve().parent
FONTS = HERE.parent.parent / "crates" / "gc-app" / "assets" / "fonts"

# Colori di DESIGN.md (tema scuro).
NIGHT = (0x0B, 0x11, 0x18)  # dark-bg: il quadrato e i contorni
SKY = (0x2C, 0x5F, 0x8E)  # dark-sky
GROUND = (0x6A, 0x4A, 0x2C)  # dark-ground
INK = (0xF2, 0xF7, 0xFB)  # hud-ink: linea dell'orizzonte
RING = (0xD8, 0xE4, 0xEE)  # dark-text: anello e scala di rollio
SET = (0x2F, 0xD3, 0xC6)  # dark-set: simbolo del velivolo
TARGET = (0xE4, 0x6A, 0xD6)  # dark-target: indice di rollio
LIGHT_BG = (0xF3, 0xF4, 0xF6)  # light-bg: dove WixUI scrive in nero

SS = 8  # sovracampionamento
BANK = 12.0  # inclinazione dell'orizzonte in gradi, lato destro in alto
ICO_SIZES = (16, 20, 24, 32, 40, 48, 64, 128, 256)


@dataclass(frozen=True)
class Spec:
    """Misure di una dimensione, in pixel della dimensione finale."""

    size: int
    margin: float  # distanza del quadrato dal bordo dell'immagine
    disc: float  # raggio del cerchio di cielo e terra
    horizon: float  # spessore della linea dell'orizzonte
    pitch: float  # di quanto l'orizzonte sta sotto il centro (muso in su)
    wing_out: float  # distanza dal centro dell'estremo esterno delle ali
    wing_in: float  # distanza dal centro dell'estremo interno (0: barra unica)
    drop: float  # discesa delle ali all'estremo interno (0: ali dritte, sui pixel)
    bar: float  # spessore delle ali
    dot: float  # raggio del punto centrale (0: niente punto)
    ring: float = 0.0  # spessore dell'anello (0: niente anello)
    gap: float = 0.0  # spazio tra il cerchio e l'anello
    index: float = 0.0  # altezza dell'indice di rollio (0: niente indice)
    notch: float = 0.0  # contorno blu notte dell'indice, che stacca l'anello
    tick: float = 0.0  # lunghezza delle tacche corte della scala di rollio (0: niente scala)
    halo: float = 0.0  # contorno blu notte del simbolo del velivolo
    lower: float = 0.0  # di quanto lo strumento scende, per bilanciare la scala in alto
    lift: float = 0.0  # di quanto il simbolo sta sopra il centro del cerchio


SPECS = {
    16: Spec(16, 0, 6.5, 1.25, 1.0, 4.0, 0, 0, 2.0, 0, lift=2.0),
    20: Spec(20, 0, 8.0, 1.5, 1.5, 5.0, 0, 0, 2.0, 2.0, lift=2.0),
    24: Spec(24, 1, 8.0, 1.25, 1.5, 5.0, 0, 0, 2.0, 2.0, ring=1.0, gap=1.0, lift=2.0),
    32: Spec(32, 1, 11.0, 1.5, 2.0, 8.0, 3.0, 0, 2.0, 2.0, ring=1.25, gap=1.25, lift=2.0),
    40: Spec(40, 1, 13.5, 1.75, 2.5, 10.0, 4.0, 0, 2.0, 2.5, ring=1.5, gap=1.5, lift=2.0),
    48: Spec(
        48, 1, 15.0, 2.0, 4.5, 10.5, 4.5, 2.5, 2.5, 2.75,
        ring=1.5, gap=1.5, index=6.0, notch=1.0, lift=2.0,
    ),
    64: Spec(
        64, 2, 20.0, 2.5, 5.5, 14.0, 5.5, 3.5, 3.0, 3.5,
        ring=2.0, gap=2.0, index=8.0, notch=1.25, lift=3.0,
    ),
    128: Spec(
        128, 4, 40.5, 3.0, 14.0, 28.5, 12.0, 5.0, 5.0, 5.0,
        ring=2.5, gap=4.0, index=12.0, notch=1.5, tick=3.5, halo=1.25, lower=2.0,
    ),
    256: Spec(
        256, 8, 81.0, 5.5, 28.0, 57.0, 24.0, 10.0, 10.0, 10.0,
        ring=5.0, gap=8.0, index=24.0, notch=2.5, tick=7.0, halo=2.5, lower=4.0,
    ),
}


def scaled(spec: Spec, size: int) -> Spec:
    """Le misure di una dimensione portate a un'altra (per i 1024 px)."""
    k = size / spec.size
    lengths = {f.name: getattr(spec, f.name) * k for f in fields(spec) if f.name != "size"}
    return replace(spec, size=size, **lengths)


class Canvas:
    """Un'immagine sovracampionata che si disegna in pixel finali."""

    def __init__(self, size: int):
        self.size = size
        self.img = Image.new("RGBA", (size * SS, size * SS), (0, 0, 0, 0))
        self.draw = ImageDraw.Draw(self.img)

    @staticmethod
    def box(cx: float, cy: float, r: float) -> list[float]:
        return [(cx - r) * SS, (cy - r) * SS, (cx + r) * SS - 1, (cy + r) * SS - 1]

    @staticmethod
    def pts(points) -> list[tuple[float, float]]:
        return [(x * SS, y * SS) for x, y in points]

    def rect(self, x0: float, y0: float, x1: float, y1: float, fill) -> None:
        self.draw.rectangle([x0 * SS, y0 * SS, x1 * SS - 1, y1 * SS - 1], fill=fill)

    def polyline(self, points, width: float, fill) -> None:
        """Linea spessa con estremi e giunzioni arrotondati, come il lineCap 'round' delle bozze."""
        for (x0, y0), (x1, y1) in zip(points, points[1:]):
            n = math.hypot(x1 - x0, y1 - y0)
            ox, oy = -(y1 - y0) / n * width / 2, (x1 - x0) / n * width / 2
            quad = [(x0 + ox, y0 + oy), (x1 + ox, y1 + oy), (x1 - ox, y1 - oy), (x0 - ox, y0 - oy)]
            self.draw.polygon(self.pts(quad), fill=fill)
        for x, y in points:
            self.draw.ellipse(self.box(x, y, width / 2), fill=fill)

    def reduce(self) -> Image.Image:
        return self.img.resize((self.size, self.size), Image.Resampling.LANCZOS)


def draw_icon(s: Spec) -> Image.Image:
    n = s.size
    cv = Canvas(n)
    d = cv.draw
    cx, cy = n / 2, n / 2 + s.lower

    # Il quadrato arrotondato, raggio 22% del lato.
    side = n - 2 * s.margin
    d.rounded_rectangle(
        [s.margin * SS, s.margin * SS, (n - s.margin) * SS - 1, (n - s.margin) * SS - 1],
        radius=0.22 * side * SS,
        fill=NIGHT,
    )

    # Cielo e terra con la linea dell'orizzonte, ritagliati dal cerchio.
    a = math.radians(BANK)

    def level(x: float, y: float) -> tuple[float, float]:
        """Dal riferimento dell'orizzonte (y = 0 sulla linea, in giu' positivo) allo schermo."""
        y += s.pitch
        return cx + x * math.cos(a) + y * math.sin(a), cy - x * math.sin(a) + y * math.cos(a)

    far = 2 * n
    half = s.horizon / 2
    ball = Image.new("RGBA", cv.img.size, GROUND + (255,))
    bd = ImageDraw.Draw(ball)
    bd.polygon(cv.pts([level(-far, -far), level(far, -far), level(far, 0), level(-far, 0)]), fill=SKY)
    bd.polygon(cv.pts([level(-far, -half), level(far, -half), level(far, half), level(-far, half)]), fill=INK)
    mask = Image.new("L", cv.img.size, 0)
    ImageDraw.Draw(mask).ellipse(cv.box(cx, cy, s.disc), fill=255)
    cv.img.paste(ball, (0, 0), mask)

    # L'anello e la scala di rollio: 20 e 45 gradi corte, 30 e 60 lunghe.
    ro = s.disc + s.gap + s.ring
    if s.ring:
        d.ellipse(cv.box(cx, cy, ro), outline=RING, width=round(s.ring * SS))
    if s.tick:
        for deg, long in ((20, False), (30, True), (45, False), (60, True)):
            r0, r1 = ro - s.ring / 2, ro + s.tick * (1.8 if long else 1.0)
            for t in (math.radians(deg), math.radians(-deg)):
                ends = [(cx + r * math.sin(t), cy - r * math.cos(t)) for r in (r0, r1)]
                cv.polyline(ends, s.ring * 0.8, RING)

    # L'indice di rollio: triangolo magenta fisso in cima, con la punta verso il centro.
    if s.index:
        top = cy - ro - s.tick
        hw = s.index * 0.55
        k = s.notch
        edge = [(cx - hw - 2 * k, top - k), (cx + hw + 2 * k, top - k), (cx, top + s.index + 2.2 * k)]
        d.polygon(cv.pts(edge), fill=NIGHT)
        d.polygon(cv.pts([(cx - hw, top), (cx + hw, top), (cx, top + s.index)]), fill=TARGET)

    # Il simbolo del velivolo: ali a L con estremi tondi come nell'HUD; sotto
    # i 48 px ali dritte coi lati sui pixel.
    sx, sy = cx, cy - s.lift
    if s.drop:
        left = [(sx - s.wing_out, sy), (sx - s.wing_in, sy), (sx - s.wing_in, sy + s.drop)]
        wings = [left, [(2 * sx - x, y) for x, y in left]]
        if s.halo:
            for w in wings:
                cv.polyline(w, s.bar + 2 * s.halo, NIGHT)
            d.ellipse(cv.box(sx, sy, s.dot + s.halo), fill=NIGHT)
        for w in wings:
            cv.polyline(w, s.bar, SET)
    else:
        y0, y1 = sy - s.bar / 2, sy + s.bar / 2
        if s.wing_in:
            cv.rect(sx - s.wing_out, y0, sx - s.wing_in, y1, SET)
            cv.rect(sx + s.wing_in, y0, sx + s.wing_out, y1, SET)
        else:
            cv.rect(sx - s.wing_out, y0, sx + s.wing_out, y1, SET)
    if s.dot:
        d.ellipse(cv.box(sx, sy, s.dot), fill=SET)

    return cv.reduce()


def write_ico(path: Path, images: list[Image.Image]) -> None:
    """ICO con le immagini fino a 128 px come DIB a 32 bit e quella da 256 px come PNG.

    E' la forma che leggono tutti: Esplora risorse, il compilatore di risorse
    e la tabella Icon di Windows Installer.
    """
    blobs = []
    for im in images:
        w, h = im.size
        if w == 256:
            buf = io.BytesIO()
            im.save(buf, "PNG", optimize=True)
            blobs.append((w, h, buf.getvalue()))
            continue
        # BITMAPINFOHEADER: altezza doppia perche' segue la maschera AND.
        header = struct.pack("<IiiHHIIiiII", 40, w, 2 * h, 1, 32, 0, 0, 0, 0, 0, 0)
        px = im.load()
        color = bytearray()
        mask = bytearray()
        stride = (w + 31) // 32 * 4
        for y in range(h - 1, -1, -1):  # dal basso in alto
            row = bytearray(stride)
            for x in range(w):
                r, g, b, alpha = px[x, y]
                color += bytes((b, g, r, alpha))
                if alpha == 0:
                    row[x // 8] |= 0x80 >> (x % 8)
            mask += row
        blobs.append((w, h, header + bytes(color) + bytes(mask)))
    out = bytearray(struct.pack("<HHH", 0, 1, len(blobs)))
    offset = 6 + 16 * len(blobs)
    for w, h, data in blobs:
        out += struct.pack("<BBBBHHII", w % 256, h % 256, 0, 0, 1, 32, len(data), offset)
        offset += len(data)
    for _, _, data in blobs:
        out += data
    path.write_bytes(bytes(out))


def font(name: str, size: int) -> ImageFont.FreeTypeFont:
    return ImageFont.truetype(str(FONTS / name), size)


def draw_banner(icon48: Image.Image) -> Image.Image:
    """Fascia in alto: chiara a sinistra per i testi neri di WixUI, blu notte a destra con l'icona."""
    w, h = 493, 58
    band = w - 70  # i testi di WixUI finiscono a 406 px
    img = Image.new("RGB", (w, h), LIGHT_BG)
    d = ImageDraw.Draw(img)
    d.rectangle([band, 0, w - 1, h - 1], fill=NIGHT)
    img.paste(icon48, (band + (w - band - 48) // 2, (h - 48) // 2), icon48)
    d.rectangle([0, h - 2, band - 1, h - 1], fill=SET)
    return img


def draw_dialog(icon: Image.Image) -> Image.Image:
    """Benvenuto e fine: colonna blu notte di 164 px con icona e nome, il resto chiaro (WixUI scrive da 180 px)."""
    w, h, col = 493, 312, 164
    img = Image.new("RGB", (w, h), LIGHT_BG)
    d = ImageDraw.Draw(img)
    d.rectangle([0, 0, col - 1, h - 1], fill=NIGHT)
    top = 70
    img.paste(icon, ((col - icon.width) // 2, top), icon)
    name = "G-Controller"
    f = font("Barlow-SemiBold.ttf", 22)
    d.text((col / 2, top + icon.height + 22), name, font=f, fill=RING, anchor="ms")
    return img


def preview(icons: dict[int, Image.Image]) -> Image.Image:
    """Le icone a 16/24/32/48/256 affiancate, su fondo chiaro sopra e scuro sotto."""
    sizes = (16, 24, 32, 48, 256)
    pad = 24
    width = pad + sum(n + pad for n in sizes)
    row = 256 + 2 * pad
    img = Image.new("RGB", (width, 2 * row), (0xF3, 0xF3, 0xF3))
    ImageDraw.Draw(img).rectangle([0, row, width - 1, 2 * row - 1], fill=(0x20, 0x20, 0x20))
    for band in range(2):
        x = pad
        for n in sizes:
            img.paste(icons[n], (x, band * row + pad + (256 - n) // 2), icons[n])
            x += n + pad
    return img


def main() -> None:
    icons = {n: draw_icon(SPECS[n]) for n in ICO_SIZES}
    write_ico(HERE / "g-controller.ico", [icons[n] for n in ICO_SIZES])
    icons[64].save(HERE / "g-controller-64.png", optimize=True)
    icons[256].save(HERE / "g-controller-256.png", optimize=True)
    draw_icon(scaled(SPECS[256], 1024)).save(HERE / "g-controller-1024.png", optimize=True)
    draw_banner(icons[48]).save(HERE / "banner.bmp")
    draw_dialog(icons[128]).save(HERE / "dialog.bmp")
    preview(icons).save(HERE / "preview-sizes.png", optimize=True)


if __name__ == "__main__":
    main()
