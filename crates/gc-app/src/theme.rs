//! Temi (valori di DESIGN.md), caratteri incorporati e stile di egui.

use std::sync::Arc;

use eframe::egui::{
    self, style::ScrollStyle, Color32, CornerRadius, FontData, FontDefinitions, FontFamily, FontId,
    Margin, Shadow, Stroke, TextStyle, Theme, Vec2,
};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ThemeKind {
    Dark,
    Light,
}

impl ThemeKind {
    pub fn as_str(self) -> &'static str {
        match self {
            ThemeKind::Dark => "dark",
            ThemeKind::Light => "light",
        }
    }

    pub fn from_name(name: &str) -> Option<ThemeKind> {
        match name {
            "dark" => Some(ThemeKind::Dark),
            "light" => Some(ThemeKind::Light),
            _ => None,
        }
    }
}

/// I colori di un tema, con il nome del ruolo che hanno in DESIGN.md.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Tokens {
    pub bg: Color32,
    pub rail: Color32,
    pub panel: Color32,
    pub inset: Color32,
    pub line: Color32,
    pub line2: Color32,
    pub tx: Color32,
    pub tx2: Color32,
    pub tx3: Color32,
    /// Impostato o selezionato (`*-set`).
    pub acc: Color32,
    pub acc_ink: Color32,
    /// Fondo di voci e righe selezionate (`*-set-soft`).
    pub acc_soft: Color32,
    /// Obiettivo o consigliato (`*-target`).
    pub tgt: Color32,
    pub ok: Color32,
    pub warn: Color32,
    pub bad: Color32,
    /// Testo sopra il pieno `bad` (pill Armato).
    pub bad_ink: Color32,
    pub off: Color32,
    /// Il cielo dell'orizzonte artificiale (`*-sky`).
    pub sky: Color32,
    /// La terra dell'orizzonte artificiale (`*-ground`).
    pub ground: Color32,
    /// Il fondo dell'HUD senza video e senza un assetto fresco (`*-video`).
    pub video: Color32,
    /// Il fondo della mappa dove manca una tessera (`*-map-land`).
    pub map_land: Color32,
    /// Il filetto della mappa dove manca una tessera (`*-map-road`).
    pub map_road: Color32,
    /// Il fondo delle etichette sopra la mappa (`overlay-tag`): scuro semitrasparente
    /// nel tema scuro, il pannello al 90 % nel tema chiaro.
    pub overlay: Color32,
    /// Il testo delle etichette sopra la mappa.
    pub overlay_ink: Color32,
    /// Il cielo della scena di addestramento (`*-train-sky`): il fondo della vista 3D.
    pub train_sky: Color32,
    /// La terra della scena di addestramento (`*-train-ground`).
    pub train_ground: Color32,
    /// I filetti da 1 m della griglia di terra (`*-train-grid`).
    pub train_grid: Color32,
    /// I filetti da 5 m, più marcati (`*-train-grid-major`).
    pub train_grid_major: Color32,
    /// Il disco della piazzola e del segno d'atterraggio (`*-train-pad`).
    pub train_pad: Color32,
    /// La «H» sulla piazzola (`*-train-pad-mark`).
    pub train_pad_mark: Color32,
    /// I coni (`*-train-cone`).
    pub train_cone: Color32,
    /// I paletti (`*-train-pole`).
    pub train_pole: Color32,
    /// Le travi delle porte (`*-train-gate`).
    pub train_gate: Color32,
    /// La linea del confine dell'area (`*-train-bound`).
    pub train_bound: Color32,
    /// L'ombra del drone sulla terra, semitrasparente (`*-train-shadow`).
    pub train_shadow: Color32,
    /// La linea a piombo dal drone alla terra, con le tacche (`*-train-plumb`).
    pub train_plumb: Color32,
    /// La linea del percorso dell'esercizio a terra (`*-train-path`).
    pub train_path: Color32,
    /// L'anello della prossima meta (`*-train-next`): il colore di `*-set` (`acc` in
    /// questo file), nel tema chiaro più scuro perché si legga sulla terra.
    pub train_next: Color32,
    /// Pietra e cemento: vialetti, lastre, marciapiedi, balconi (`*-train-stone`).
    pub train_stone: Color32,
    /// Asfalto della strada (`*-train-asphalt`).
    pub train_asphalt: Color32,
    /// Legno: tronchi e panchina (`*-train-wood`).
    pub train_wood: Color32,
    /// Fogliame sempreverde: cespugli, siepi, la magnolia (`*-train-leaf`).
    pub train_leaf: Color32,
    /// Rami spogli: le chiome degli alberi senza foglie (`*-train-bare`).
    pub train_bare: Color32,
    /// Il cedro azzurro e le conifere (`*-train-conifer`).
    pub train_conifer: Color32,
    /// Le foglie gialle d'autunno (`*-train-gold`).
    pub train_gold: Color32,
    /// Le foglie rosso scuro (`*-train-purple`).
    pub train_purple: Color32,
    /// Mattoni dei palazzi (`*-train-brick`).
    pub train_brick: Color32,
    /// Intonaco grigio-verde dei condomini (`*-train-plaster`).
    pub train_plaster: Color32,
    /// La recinzione metallica rossa (`*-train-fence`).
    pub train_fence: Color32,
    /// La ringhiera bianca sopra il muretto (`*-train-rail`).
    pub train_rail: Color32,
    /// Le foglie secche a terra (`*-train-litter`).
    pub train_litter: Color32,
    /// La terra rossa del campo da tennis (`*-train-clay`).
    pub train_clay: Color32,
    /// Il globo dei lampioni (`*-train-glow`).
    pub train_glow: Color32,
    /// Vernice scura: carrozzerie e pali (`*-train-paint`).
    pub train_paint: Color32,
}

/// L'inchiostro dell'HUD (`hud-*` di DESIGN.md): l'HUD sta sempre sopra il video o
/// sopra cielo e terra, quindi ha una tavolozza sua, uguale nei due temi.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HudTokens {
    /// Linee e testi.
    pub ink: Color32,
    /// Il contorno dei testi e delle linee.
    pub halo: Color32,
    /// Le bande dei nastri.
    pub band: Color32,
    /// Il fondo delle finestrelle dei valori.
    pub readout: Color32,
    /// Obiettivo: casa e quota obiettivo.
    pub target: Color32,
    pub warn: Color32,
    pub bad: Color32,
    /// Il testo sopra il pieno `bad` (pastiglia «ARMATO»).
    pub bad_ink: Color32,
}

/// I colori dell'HUD: non dipendono dal tema.
pub fn hud_tokens() -> HudTokens {
    HudTokens {
        ink: hex(0xF2F7FB),
        halo: Color32::from_rgba_unmultiplied(5, 8, 12, 184),
        band: Color32::from_rgba_unmultiplied(5, 8, 12, 107),
        readout: Color32::from_rgba_unmultiplied(5, 8, 12, 230),
        target: hex(0xE46AD6),
        warn: hex(0xFFB547),
        bad: hex(0xFF5A5F),
        bad_ink: hex(0x2A0507),
    }
}

const fn hex(rgb: u32) -> Color32 {
    Color32::from_rgb((rgb >> 16) as u8, (rgb >> 8) as u8, rgb as u8)
}

pub fn tokens(k: ThemeKind) -> Tokens {
    match k {
        ThemeKind::Dark => Tokens {
            bg: hex(0x0B1118),
            rail: hex(0x070C12),
            panel: hex(0x101A25),
            inset: hex(0x0C141D),
            line: hex(0x1D2B3A),
            line2: hex(0x2A3B4E),
            tx: hex(0xD8E4EE),
            tx2: hex(0x93A5B7),
            tx3: hex(0x8798AA),
            acc: hex(0x2FD3C6),
            acc_ink: hex(0x04201D),
            acc_soft: Color32::from_rgba_unmultiplied(47, 211, 198, 31),
            tgt: hex(0xE46AD6),
            ok: hex(0x3BE08A),
            warn: hex(0xFFB547),
            bad: hex(0xFF5A5F),
            bad_ink: hex(0x2A0507),
            off: hex(0x93A5B7),
            sky: hex(0x2C5F8E),
            ground: hex(0x6A4A2C),
            video: hex(0x05080C),
            map_land: hex(0x13202B),
            map_road: hex(0x2A3B4E),
            overlay: Color32::from_rgba_unmultiplied(5, 8, 12, 158),
            overlay_ink: hex(0xE6EEF5),
            train_sky: hex(0x1F4468),
            train_ground: hex(0x243326),
            train_grid: hex(0x2F4030),
            train_grid_major: hex(0x435A44),
            train_pad: hex(0x56626E),
            train_pad_mark: hex(0xF2F7FB),
            train_cone: hex(0xFF8A3D),
            train_pole: hex(0xF2F7FB),
            train_gate: hex(0xFFD23F),
            train_bound: hex(0xFFB547),
            train_shadow: Color32::from_rgba_unmultiplied(0, 0, 0, 153),
            train_plumb: hex(0xF2F7FB),
            train_path: hex(0x7FD6FF),
            train_next: hex(0x2FD3C6),
            train_stone: hex(0x9A9DA4),
            train_asphalt: hex(0x565E69),
            train_wood: hex(0xD2A070),
            train_leaf: hex(0x9CC85A),
            train_bare: hex(0x8A8F99),
            train_conifer: hex(0x6A9AA6),
            train_gold: hex(0xF0B53A),
            train_purple: hex(0xD98AA8),
            train_brick: hex(0xC08560),
            train_plaster: hex(0x9EB2A8),
            train_fence: hex(0xF57F48),
            train_rail: hex(0xE6EAEC),
            train_litter: hex(0x6E5636),
            train_clay: hex(0xC8643C),
            train_glow: hex(0xFFF6D6),
            train_paint: hex(0x9DBBE8),
        },
        ThemeKind::Light => Tokens {
            bg: hex(0xF3F4F6),
            rail: hex(0xFFFFFF),
            panel: hex(0xFFFFFF),
            inset: hex(0xF6F7F9),
            line: hex(0xD6DAE0),
            line2: hex(0xC3CAD3),
            tx: hex(0x14181D),
            tx2: hex(0x566272),
            tx3: hex(0x6B7684),
            acc: hex(0x1F6FEB),
            acc_ink: hex(0xFFFFFF),
            acc_soft: Color32::from_rgba_unmultiplied(31, 111, 235, 26),
            tgt: hex(0xA82596),
            ok: hex(0x17803F),
            warn: hex(0xA35A00),
            bad: hex(0xC42B2F),
            bad_ink: hex(0xFFFFFF),
            off: hex(0x6B7684),
            sky: hex(0x4F8FCB),
            ground: hex(0x9A6B3F),
            video: hex(0x0B1118),
            map_land: hex(0xEEF0EA),
            map_road: hex(0xFFFFFF),
            overlay: hex(0xFFFFFF).gamma_multiply(0.9),
            overlay_ink: hex(0x14181D),
            train_sky: hex(0x8FC0EE),
            train_ground: hex(0x7FAA70),
            train_grid: hex(0x6B9660),
            train_grid_major: hex(0x4E7344),
            train_pad: hex(0xC9CFD6),
            train_pad_mark: hex(0x14181D),
            train_cone: hex(0x8A2B00),
            train_pole: hex(0x1B2A4A),
            train_gate: hex(0x5B1688),
            train_bound: hex(0x14181D),
            train_shadow: Color32::from_rgba_unmultiplied(0, 0, 0, 89),
            train_plumb: hex(0x14181D),
            train_path: hex(0x0A4F66),
            train_next: hex(0x0B3C9E),
            train_stone: hex(0x76747C),
            train_asphalt: hex(0x4B525B),
            train_wood: hex(0x5E3F26),
            train_leaf: hex(0x1F5A1A),
            train_bare: hex(0x404858),
            train_conifer: hex(0x1E3640),
            train_gold: hex(0x6B4800),
            train_purple: hex(0x520A3A),
            train_brick: hex(0x5E3424),
            train_plaster: hex(0x34423C),
            train_fence: hex(0x9A1218),
            train_rail: hex(0xFFFFFF),
            train_litter: hex(0x8E6E46),
            train_clay: hex(0x8E3E20),
            train_glow: hex(0xFFFFFF),
            train_paint: hex(0x223A66),
        },
    }
}

#[cfg(test)]
fn linear(channel: u8) -> f32 {
    let c = f32::from(channel) / 255.0;
    if c <= 0.039_28 {
        c / 12.92
    } else {
        ((c + 0.055) / 1.055).powf(2.4)
    }
}

#[cfg(test)]
fn luminance(c: Color32) -> f32 {
    0.2126 * linear(c.r()) + 0.7152 * linear(c.g()) + 0.0722 * linear(c.b())
}

/// Rapporto di contrasto WCAG tra due colori opachi (da 1 a 21): lo verificano i test sui token.
#[cfg(test)]
pub fn contrast(a: Color32, b: Color32) -> f32 {
    let (la, lb) = (luminance(a), luminance(b));
    (la.max(lb) + 0.05) / (la.min(lb) + 0.05)
}

/// Il colore opaco che si vede con `top`, semitrasparente, sopra `bottom`, opaco:
/// serve a misurare il contrasto dei testi dell'HUD sopra il loro contorno.
#[cfg(test)]
pub fn over(top: Color32, bottom: Color32) -> Color32 {
    let [r, g, b, a] = top.to_srgba_unmultiplied();
    let alpha = f32::from(a) / 255.0;
    let mix = |t: u8, u: u8| (f32::from(t) * alpha + f32::from(u) * (1.0 - alpha)).round() as u8;
    Color32::from_rgb(mix(r, bottom.r()), mix(g, bottom.g()), mix(b, bottom.b()))
}

/// I caratteri di DESIGN.md. Ognuno è una famiglia a sé perché egui non ha i pesi.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Face {
    Body,
    Medium,
    Semibold,
    Bold,
    /// Barlow Semi Condensed 600: etichette in maiuscolo.
    Label,
    /// Barlow Semi Condensed 700: pastiglie e pill di armamento.
    Chip,
    /// JetBrains Mono 500: ogni numero.
    Num,
    /// JetBrains Mono 600: letture in evidenza.
    NumStrong,
}

impl Face {
    pub fn font(self, size: f32) -> FontId {
        let family = match self {
            Face::Body => FontFamily::Proportional,
            Face::Medium => FontFamily::Name("barlow-medium".into()),
            Face::Semibold => FontFamily::Name("barlow-semibold".into()),
            Face::Bold => FontFamily::Name("barlow-bold".into()),
            Face::Label => FontFamily::Name("condensed-semibold".into()),
            Face::Chip => FontFamily::Name("condensed-bold".into()),
            Face::Num => FontFamily::Name("mono-medium".into()),
            Face::NumStrong => FontFamily::Name("mono-semibold".into()),
        };
        FontId::new(size, family)
    }
}

/// Le famiglie con nome, ciascuna col suo file.
const NAMED_FONTS: [(&str, &[u8]); 7] = [
    (
        "barlow-medium",
        include_bytes!("../assets/fonts/Barlow-Medium.ttf"),
    ),
    (
        "barlow-semibold",
        include_bytes!("../assets/fonts/Barlow-SemiBold.ttf"),
    ),
    (
        "barlow-bold",
        include_bytes!("../assets/fonts/Barlow-Bold.ttf"),
    ),
    (
        "condensed-semibold",
        include_bytes!("../assets/fonts/BarlowSemiCondensed-SemiBold.ttf"),
    ),
    (
        "condensed-bold",
        include_bytes!("../assets/fonts/BarlowSemiCondensed-Bold.ttf"),
    ),
    (
        "mono-medium",
        include_bytes!("../assets/fonts/JetBrainsMono-Medium.ttf"),
    ),
    (
        "mono-semibold",
        include_bytes!("../assets/fonts/JetBrainsMono-SemiBold.ttf"),
    ),
];

const BARLOW_REGULAR: &[u8] = include_bytes!("../assets/fonts/Barlow-Regular.ttf");
const MONO_REGULAR: &[u8] = include_bytes!("../assets/fonts/JetBrainsMono-Regular.ttf");

/// Il carattere delle icone di egui: in ogni famiglia viene subito dopo JetBrains Mono.
const ICON_FONT: &str = "egui-icons";

/// I caratteri incorporati e le famiglie. In ogni famiglia egui cerca un glifo nei
/// caratteri in ordine e prende il primo che l'ha: il carattere della famiglia, poi
/// JetBrains Mono (le famiglie di Barlow: ha i simboli che Barlow non ha, ✕ ○ □ △ →),
/// poi il carattere delle icone di egui, poi gli altri caratteri di egui. Così un glifo
/// che manca a Barlow viene sempre dallo stesso carattere; la prova
/// `every_ui_glyph_is_in_the_fonts` vuole ogni carattere dei testi dell'interfaccia in
/// Barlow, JetBrains Mono o le icone.
fn font_definitions() -> FontDefinitions {
    let mut fonts = FontDefinitions::default();
    let egui_tail = |family: &FontFamily| -> Vec<String> {
        let mut tail = vec![ICON_FONT.to_string()];
        tail.extend(
            fonts.families[family]
                .iter()
                .filter(|n| *n != ICON_FONT)
                .cloned(),
        );
        tail
    };
    let mut proportional_tail = vec!["mono".to_string()];
    proportional_tail.extend(egui_tail(&FontFamily::Proportional));
    let monospace_tail = egui_tail(&FontFamily::Monospace);
    let mut add = |name: &str, bytes: &'static [u8], family: FontFamily, tail: &[String]| {
        fonts
            .font_data
            .insert(name.to_string(), Arc::new(FontData::from_static(bytes)));
        let mut chain = vec![name.to_string()];
        chain.extend(tail.iter().cloned());
        fonts.families.insert(family, chain);
    };
    add(
        "barlow",
        BARLOW_REGULAR,
        FontFamily::Proportional,
        &proportional_tail,
    );
    add("mono", MONO_REGULAR, FontFamily::Monospace, &monospace_tail);
    for (name, bytes) in NAMED_FONTS {
        let tail = if name.starts_with("mono") {
            &monospace_tail
        } else {
            &proportional_tail
        };
        add(name, bytes, FontFamily::Name(name.into()), tail);
    }
    fonts
}

/// Carica i caratteri incorporati; una volta sola, all'avvio.
pub fn install_fonts(ctx: &egui::Context) {
    ctx.set_fonts(font_definitions());
}

/// Imposta tema, `Visuals` e `Style` secondo DESIGN.md.
pub fn apply(ctx: &egui::Context, k: ThemeKind) {
    let t = tokens(k);
    let (theme, mut visuals) = match k {
        ThemeKind::Dark => (Theme::Dark, egui::Visuals::dark()),
        ThemeKind::Light => (Theme::Light, egui::Visuals::light()),
    };
    visuals.panel_fill = t.panel;
    visuals.window_fill = t.panel;
    visuals.window_stroke = Stroke::new(1.0, t.line);
    visuals.window_corner_radius = CornerRadius::same(8);
    visuals.menu_corner_radius = CornerRadius::same(4);
    visuals.window_shadow = Shadow::NONE;
    visuals.popup_shadow = Shadow::NONE;
    visuals.extreme_bg_color = t.inset;
    visuals.faint_bg_color = t.bg;
    visuals.code_bg_color = t.inset;
    visuals.override_text_color = Some(t.tx);
    visuals.hyperlink_color = t.acc;
    visuals.warn_fg_color = t.warn;
    visuals.error_fg_color = t.bad;
    visuals.selection.bg_fill = t.acc_soft;
    visuals.selection.stroke = Stroke::new(1.0, t.acc);
    let w = &mut visuals.widgets;
    for state in [
        &mut w.noninteractive,
        &mut w.inactive,
        &mut w.hovered,
        &mut w.active,
        &mut w.open,
    ] {
        state.corner_radius = CornerRadius::same(6);
        state.expansion = 0.0;
        state.bg_fill = t.panel;
        state.weak_bg_fill = t.panel;
        state.fg_stroke = Stroke::new(1.0, t.tx);
    }
    w.noninteractive.bg_stroke = Stroke::new(1.0, t.line);
    w.inactive.bg_stroke = Stroke::new(1.0, t.line2);
    for state in [&mut w.hovered, &mut w.open, &mut w.active] {
        state.bg_stroke = Stroke::new(1.0, t.acc);
    }
    w.active.bg_fill = t.acc_soft;
    w.active.weak_bg_fill = t.acc_soft;

    let mut style = (*ctx.global_style()).clone();
    style.visuals = visuals;
    style.spacing.item_spacing = Vec2::new(8.0, 8.0);
    style.spacing.button_padding = Vec2::new(14.0, 0.0);
    style.spacing.interact_size.y = 32.0;
    style.spacing.window_margin = Margin::same(14);
    // Le barre di scorrimento hanno il loro posto e si vedono sempre quando servono:
    // non coprono il bordo dei pannelli e non dipendono dal puntatore. Quelle
    // "galleggianti" di egui comparivano e sparivano a ogni ingresso del puntatore
    // nell'area che scorre, e si allargavano sopra il bordo dei pannelli avvicinandolo
    // (lo sfarfallio della Panoramica e degli Accelerometri al passaggio del mouse).
    style.spacing.scroll = ScrollStyle::solid();
    style.text_styles = [
        (TextStyle::Small, Face::Body.font(12.5)),
        (TextStyle::Body, Face::Body.font(14.0)),
        (TextStyle::Button, Face::Semibold.font(13.0)),
        (TextStyle::Heading, Face::Semibold.font(21.0)),
        (
            TextStyle::Monospace,
            FontId::new(12.0, FontFamily::Monospace),
        ),
    ]
    .into();
    ctx.set_theme(theme);
    ctx.set_style_of(theme, style);
}

#[cfg(test)]
mod tests {
    use super::*;

    use std::collections::{BTreeMap, BTreeSet};
    use std::path::{Path, PathBuf};

    /// I caratteri non ASCII dei letterali stringa e carattere di un sorgente Rust, con la
    /// prima riga dove compaiono; commenti esclusi. Un lessico minimo: `"…"` con gli
    /// escape (anche `\u{…}`), `r"…"` e `r#"…"#`, `b"…"`, `'…'` (non le durate di vita).
    fn literal_chars(src: &str) -> Vec<(char, usize)> {
        let c: Vec<char> = src.chars().collect();
        let mut out = Vec::new();
        let (mut i, mut line) = (0, 1);
        let at = |i: usize| c.get(i).copied().unwrap_or('\0');
        while i < c.len() {
            match (c[i], at(i + 1)) {
                ('\n', _) => {
                    line += 1;
                    i += 1;
                }
                ('/', '/') => {
                    while i < c.len() && c[i] != '\n' {
                        i += 1;
                    }
                }
                ('/', '*') => {
                    let mut depth = 0;
                    loop {
                        match (at(i), at(i + 1)) {
                            ('\0', _) => break,
                            ('/', '*') => {
                                depth += 1;
                                i += 2;
                            }
                            ('*', '/') => {
                                depth -= 1;
                                i += 2;
                                if depth == 0 {
                                    break;
                                }
                            }
                            ('\n', _) => {
                                line += 1;
                                i += 1;
                            }
                            _ => i += 1,
                        }
                    }
                }
                ('r', '"') | ('r', '#') if !at(i.wrapping_sub(1)).is_alphanumeric() => {
                    let mut j = i + 1;
                    let mut hashes = 0;
                    while at(j) == '#' {
                        hashes += 1;
                        j += 1;
                    }
                    if at(j) != '"' {
                        i += 1;
                        continue;
                    }
                    j += 1;
                    loop {
                        let ch = at(j);
                        if ch == '\0' {
                            break;
                        }
                        if ch == '"' && (1..=hashes).all(|k| at(j + k) == '#') {
                            j += 1 + hashes;
                            break;
                        }
                        if ch == '\n' {
                            line += 1;
                        } else if !ch.is_ascii() {
                            out.push((ch, line));
                        }
                        j += 1;
                    }
                    i = j;
                }
                ('"', _) => {
                    i = quoted(&c, i + 1, '"', &mut line, &mut out);
                }
                ('\'', _) => {
                    // Un carattere: 'x', '\n', '\u{…}'; altrimenti una durata di vita.
                    if at(i + 1) == '\\' || at(i + 2) == '\'' {
                        i = quoted(&c, i + 1, '\'', &mut line, &mut out);
                    } else {
                        i += 1;
                    }
                }
                _ => i += 1,
            }
        }
        out
    }

    /// Legge un letterale da `i` fino a `end`, con gli escape; restituisce la posizione dopo.
    fn quoted(
        c: &[char],
        mut i: usize,
        end: char,
        line: &mut usize,
        out: &mut Vec<(char, usize)>,
    ) -> usize {
        while let Some(&ch) = c.get(i) {
            match ch {
                '\\' => {
                    if c.get(i + 1) == Some(&'u') && c.get(i + 2) == Some(&'{') {
                        let close = (i + 3..c.len()).find(|k| c[*k] == '}').unwrap_or(c.len());
                        let hex: String = c[i + 3..close].iter().collect();
                        if let Some(u) = u32::from_str_radix(&hex, 16).ok().and_then(char::from_u32)
                        {
                            if !u.is_ascii() {
                                out.push((u, *line));
                            }
                        }
                        i = close + 1;
                    } else {
                        if c.get(i + 1) == Some(&'\n') {
                            *line += 1;
                        }
                        i += 2;
                    }
                }
                '\n' => {
                    *line += 1;
                    i += 1;
                }
                _ if ch == end => return i + 1,
                _ => {
                    if !ch.is_ascii() {
                        out.push((ch, *line));
                    }
                    i += 1;
                }
            }
        }
        i
    }

    /// Il codice di produzione di un sorgente: fino al primo `#[cfg(test)]` seguito da un
    /// modulo con il corpo (i moduli di prova stanno in fondo); e i nomi dei moduli di
    /// prova in file a parte (`#[cfg(test)] mod nome;`).
    fn production(src: &str) -> (&str, Vec<String>) {
        let mut cut = src.len();
        let mut test_files = Vec::new();
        let mut rest = src;
        let mut offset = 0;
        while let Some(k) = rest.find("#[cfg(test)]") {
            let after = rest[k + 12..].trim_start();
            // La visibilità: `pub`, `pub(crate)`, `pub(super)`.
            let decl = after.strip_prefix("pub").map_or(after, |r| {
                r.strip_prefix('(')
                    .and_then(|r| r.split_once(')'))
                    .map_or(r, |(_, x)| x)
                    .trim_start()
            });
            if let Some(m) = decl.strip_prefix("mod ") {
                let name: String = m
                    .chars()
                    .take_while(|ch| ch.is_alphanumeric() || *ch == '_')
                    .collect();
                if m[name.len()..].trim_start().starts_with(';') {
                    test_files.push(name);
                } else {
                    cut = cut.min(offset + k);
                }
            }
            offset += k + 12;
            rest = &rest[k + 12..];
        }
        (&src[..cut], test_files)
    }

    /// I sorgenti `.rs` di produzione sotto `dir`, senza i moduli di prova in file a parte
    /// (`skip` raccoglie quelli dichiarati dai file già visti, anche nelle cartelle sopra).
    fn sources(dir: &Path, skip: &mut BTreeSet<PathBuf>, out: &mut Vec<PathBuf>) {
        let mut entries: Vec<PathBuf> = std::fs::read_dir(dir)
            .unwrap_or_else(|e| panic!("{}: {e}", dir.display()))
            .filter_map(|e| e.ok().map(|e| e.path()))
            .collect();
        entries.sort();
        for p in &entries {
            if p.extension().is_some_and(|x| x == "rs") {
                let src = std::fs::read_to_string(p).unwrap_or_default();
                let (_, tests) = production(&src);
                let stem = p.file_stem().and_then(|x| x.to_str()).unwrap_or("");
                // I figli di `x.rs` stanno in `x/`; quelli di `mod.rs`, `main.rs` e `lib.rs`
                // accanto.
                let base = if ["mod", "main", "lib"].contains(&stem) {
                    dir.to_path_buf()
                } else {
                    dir.join(stem)
                };
                for t in tests {
                    skip.insert(base.join(format!("{t}.rs")));
                    skip.insert(base.join(t));
                }
            }
        }
        for p in entries {
            if skip.contains(&p) {
                continue;
            }
            if p.is_dir() {
                sources(&p, skip, out);
            } else if p.extension().is_some_and(|x| x == "rs") {
                out.push(p);
            }
        }
    }

    /// Caratteri dei letterali che non sono testo dell'interfaccia: nessuno, per ora; un
    /// carattere entra qui solo con il perché accanto.
    const NOT_UI: &[char] = &[];

    /// Ogni carattere non ASCII dei testi dell'interfaccia (i letterali del codice di
    /// produzione di gc-app e dei moduli del nucleo che arrivano a schermo) ha un glifo in
    /// ogni `Face`, cercato solo in Barlow, JetBrains Mono e il carattere delle icone: una
    /// casella vuota non arriva all'utente, e non dipende dai caratteri di riserva di egui.
    #[test]
    fn every_ui_glyph_is_in_the_fonts() {
        let app = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
        let core = app.join("../gc-core/src");
        let mut files = Vec::new();
        let mut skip = BTreeSet::new();
        sources(&app.join("src"), &mut skip, &mut files);
        sources(&core.join("pilot"), &mut skip, &mut files);
        for test in [
            "pages/joypad/buttons/tests.rs",
            "testkit.rs",
            "app/joypad_flows.rs",
        ] {
            let path = app.join("src").join(test);
            assert!(!files.contains(&path), "{test} è un modulo di prova");
        }
        files.push(core.join("profile.rs"));
        files.push(core.join("vehicle.rs"));
        let mut seen: BTreeMap<char, String> = BTreeMap::new();
        for f in &files {
            let src = std::fs::read_to_string(f).unwrap_or_else(|e| panic!("{}: {e}", f.display()));
            let (code, _) = production(&src);
            for (ch, line) in literal_chars(code) {
                seen.entry(ch)
                    .or_insert_with(|| format!("{}:{line}", f.display()));
            }
        }
        assert!(
            seen.contains_key(&'«') && seen.contains_key(&'à'),
            "il lessico non legge i testi"
        );
        // Solo i nostri caratteri e le icone: i caratteri di riserva di egui escono.
        let mut defs = font_definitions();
        let ours: BTreeSet<String> = NAMED_FONTS
            .iter()
            .map(|(n, _)| n.to_string())
            .chain(["barlow".into(), "mono".into(), ICON_FONT.into()])
            .collect();
        for chain in defs.families.values_mut() {
            chain.retain(|n| ours.contains(n));
        }
        let ctx = egui::Context::default();
        ctx.set_fonts(defs);
        let mut out = ctx.run_ui(Default::default(), |_| {});
        out.textures_delta.clear();
        let faces = [
            Face::Body,
            Face::Medium,
            Face::Semibold,
            Face::Bold,
            Face::Label,
            Face::Chip,
            Face::Num,
            Face::NumStrong,
        ];
        let mut missing = Vec::new();
        for (ch, place) in &seen {
            if NOT_UI.contains(ch) {
                continue;
            }
            for face in faces {
                if !ctx.fonts_mut(|f| f.has_glyph(&face.font(13.0), *ch)) {
                    missing.push(format!("«{ch}» U+{:04X} in {face:?} ({place})", *ch as u32));
                }
            }
        }
        assert!(
            missing.is_empty(),
            "glifi mancanti:\n{}",
            missing.join("\n")
        );
    }

    /// In ogni famiglia JetBrains Mono viene subito dopo Barlow (o è il carattere della
    /// famiglia), poi le icone, prima degli altri caratteri di egui.
    #[test]
    fn jetbrains_mono_follows_barlow_in_every_family() {
        let defs = font_definitions();
        for (family, chain) in &defs.families {
            let (first, rest) = chain.split_first().expect("famiglia vuota");
            if first.starts_with("mono") {
                assert_eq!(
                    rest.first().map(String::as_str),
                    Some(ICON_FONT),
                    "{family:?}"
                );
            } else {
                assert!(
                    first.contains("barlow") || first.starts_with("condensed"),
                    "{family:?}"
                );
                assert_eq!(
                    rest.get(..2),
                    Some(&["mono".to_string(), ICON_FONT.to_string()][..]),
                    "{family:?}"
                );
            }
        }
    }

    #[test]
    fn contrast_of_black_on_white_is_21() {
        let c = contrast(Color32::BLACK, Color32::WHITE);
        assert!((c - 21.0).abs() < 0.01, "{c}");
    }

    #[test]
    fn tokens_text_contrast() {
        for k in [ThemeKind::Dark, ThemeKind::Light] {
            let t = tokens(k);
            assert!(contrast(t.tx2, t.panel) >= 4.5, "{k:?} tx2 su panel");
            assert!(contrast(t.tx, t.panel) >= 4.5, "{k:?} tx su panel");
            assert!(contrast(t.tx3, t.panel) >= 4.5, "{k:?} tx3 su panel");
            assert!(contrast(t.acc_ink, t.acc) >= 4.5, "{k:?} acc_ink su acc");
            assert!(contrast(t.bad_ink, t.bad) >= 4.5, "{k:?} bad_ink su bad");
        }
    }

    const KINDS: [ThemeKind; 2] = [ThemeKind::Dark, ThemeKind::Light];

    #[test]
    fn over_mixes_by_alpha() {
        let half = Color32::from_rgba_unmultiplied(255, 255, 255, 128);
        let mixed = over(half, Color32::BLACK);
        assert_eq!(mixed, Color32::from_rgb(128, 128, 128));
        assert_eq!(over(Color32::RED, Color32::BLUE), Color32::RED);
    }

    #[test]
    fn the_horizon_line_reads_on_sky_and_ground() {
        let hud = hud_tokens();
        for k in KINDS {
            let t = tokens(k);
            assert!(contrast(hud.ink, t.sky) >= 3.0, "{k:?} linea sul cielo");
            assert!(
                contrast(hud.ink, t.ground) >= 3.0,
                "{k:?} linea sulla terra"
            );
        }
    }

    #[test]
    fn hud_text_reads_over_its_halo() {
        let hud = hud_tokens();
        for k in KINDS {
            let t = tokens(k);
            for (name, back) in [("cielo", t.sky), ("terra", t.ground)] {
                let under = over(hud.halo, back);
                assert!(contrast(hud.ink, under) >= 4.5, "{k:?} testo su {name}");
                for (what, color) in [
                    ("ambra", hud.warn),
                    ("rosso", hud.bad),
                    ("obiettivo", hud.target),
                ] {
                    assert!(contrast(color, under) >= 3.0, "{k:?} {what} su {name}");
                }
            }
        }
    }

    #[test]
    fn readout_windows_read() {
        let hud = hud_tokens();
        for k in KINDS {
            let sky = tokens(k).sky;
            assert!(contrast(hud.ink, over(hud.readout, sky)) >= 7.0, "{k:?}");
        }
    }

    #[test]
    fn the_armed_chip_reads() {
        let hud = hud_tokens();
        assert!(contrast(hud.bad_ink, hud.bad) >= 4.5);
    }

    /// Cielo e terra hanno quasi la stessa luminosità: li distingue la linea bianca
    /// e la scala piena sopra e tratteggiata sotto (spec §11), non la luce.
    #[test]
    fn sky_and_ground_are_told_apart_by_the_line_not_by_brightness() {
        for k in KINDS {
            let t = tokens(k);
            assert!(contrast(t.sky, t.ground) < 1.5, "{k:?}");
        }
    }

    #[test]
    fn map_placeholder_reads() {
        for k in KINDS {
            let t = tokens(k);
            assert!(contrast(t.tx, t.map_land) >= 4.5, "{k:?} testo sul fondo");
            assert!(
                contrast(t.tx2, t.map_land) >= 4.5,
                "{k:?} testo 2 sul fondo"
            );
        }
    }

    /// Il riquadro dell'HUD finché l'HUD non c'è: inchiostro dell'HUD sul fondo del
    /// video, nei due temi.
    #[test]
    fn hud_ink_reads_on_the_video_background() {
        let hud = hud_tokens();
        for k in KINDS {
            assert!(contrast(hud.ink, tokens(k).video) >= 7.0, "{k:?}");
        }
    }

    /// La scena di addestramento (`train-*`): ogni cosa solida si legge sulla terra e sul
    /// cielo (3:1, la soglia per le forme), la terra si distingue dal cielo e dalla
    /// griglia, la piazzola dalla terra e la «H» dalla piazzola; l'ombra scurisce (1,35:1
    /// sulla terra: nel tema scuro la terra è quasi nera, il tetto è lì).
    #[test]
    fn the_training_scene_reads_in_both_themes() {
        for k in KINDS {
            let t = tokens(k);
            for (name, c) in [
                ("cono", t.train_cone),
                ("paletto", t.train_pole),
                ("porta", t.train_gate),
                ("confine", t.train_bound),
                ("linea a piombo", t.train_plumb),
                ("percorso", t.train_path),
                ("prossima meta", t.train_next),
                ("drone", t.tx),
            ] {
                assert!(
                    contrast(c, t.train_ground) >= 3.0,
                    "{k:?} {name} sulla terra"
                );
                assert!(contrast(c, t.train_sky) >= 3.0, "{k:?} {name} sul cielo");
            }
            // Il Giardino: le superfici a terra (pietra, asfalto, foglie secche, terra
            // rossa) si staccano dalla terra come la piazzola (1,5:1); i volumi stanno a
            // 3:1 sulla terra e a 2,5:1 sul cielo (chiome e palazzi si vedono contro il
            // cielo); il globo dei lampioni e la ringhiera bianca, sottili e chiari,
            // reggono 1,8:1.
            for (name, c) in [
                ("pietra", t.train_stone),
                ("asfalto", t.train_asphalt),
                ("foglie secche", t.train_litter),
                ("terra rossa", t.train_clay),
            ] {
                assert!(
                    contrast(c, t.train_ground) >= 1.5,
                    "{k:?} {name} sulla terra"
                );
            }
            for (name, c) in [
                ("legno", t.train_wood),
                ("fogliame", t.train_leaf),
                ("rami spogli", t.train_bare),
                ("conifera", t.train_conifer),
                ("foglie gialle", t.train_gold),
                ("foglie rosse", t.train_purple),
                ("mattoni", t.train_brick),
                ("intonaco", t.train_plaster),
                ("recinzione", t.train_fence),
                ("vernice", t.train_paint),
            ] {
                assert!(
                    contrast(c, t.train_ground) >= 3.0,
                    "{k:?} {name} sulla terra"
                );
                assert!(contrast(c, t.train_sky) >= 2.5, "{k:?} {name} sul cielo");
            }
            for (name, c) in [("globo", t.train_glow), ("ringhiera", t.train_rail)] {
                assert!(contrast(c, t.train_ground) >= 1.8, "{k:?} {name}");
                assert!(contrast(c, t.train_sky) >= 1.8, "{k:?} {name} sul cielo");
            }
            assert!(
                contrast(t.train_stone, t.train_asphalt) >= 1.5,
                "{k:?} pietra e asfalto si distinguono"
            );
            assert!(
                contrast(t.train_leaf, t.train_conifer) >= 1.3,
                "{k:?} fogliame e conifera si distinguono"
            );
            // Le chiome gialle e rosse si distinguono dal fogliame e fra loro per la
            // tinta: a 80 almeno di distanza nello spazio RGB.
            let rgb_apart = |a: Color32, b: Color32| {
                let (a, b) = (a.to_array(), b.to_array());
                (0..3)
                    .map(|i| (f32::from(a[i]) - f32::from(b[i])).powi(2))
                    .sum::<f32>()
                    .sqrt()
            };
            for (name, a, b) in [
                ("gialle e fogliame", t.train_gold, t.train_leaf),
                ("rosse e fogliame", t.train_purple, t.train_leaf),
                ("gialle e rosse", t.train_gold, t.train_purple),
            ] {
                let d = rgb_apart(a, b);
                assert!(d >= 80.0, "{k:?} foglie {name}: {d:.0}");
            }
            // Il lato in ombra dei volumi riceve solo la luce d'ambiente (55 %): si
            // legge ancora sulla terra (1,5:1) e sul cielo (1,2:1), il globo a 1,2:1.
            let shaded = |c: Color32| {
                let [r, g, b, _] = c.to_array();
                let dim = |x: u8| (f32::from(x) * crate::scene3d::AMBIENT).round() as u8;
                Color32::from_rgb(dim(r), dim(g), dim(b))
            };
            for (name, c) in [
                ("pietra", t.train_stone),
                ("legno", t.train_wood),
                ("fogliame", t.train_leaf),
                ("rami spogli", t.train_bare),
                ("conifera", t.train_conifer),
                ("foglie gialle", t.train_gold),
                ("foglie rosse", t.train_purple),
                ("mattoni", t.train_brick),
                ("intonaco", t.train_plaster),
                ("recinzione", t.train_fence),
                ("vernice", t.train_paint),
            ] {
                assert!(
                    contrast(shaded(c), t.train_ground) >= 1.5,
                    "{k:?} {name} in ombra sulla terra"
                );
                assert!(
                    contrast(shaded(c), t.train_sky) >= 1.2,
                    "{k:?} {name} in ombra sul cielo"
                );
            }
            for (name, c) in [("globo", t.train_glow), ("ringhiera", t.train_rail)] {
                assert!(
                    contrast(shaded(c), t.train_ground) >= 1.2
                        && contrast(shaded(c), t.train_sky) >= 1.2,
                    "{k:?} {name} in ombra"
                );
            }
            // La recinzione rossa non deve somigliare al rosso di stato «male»: a
            // 40 almeno di distanza nello spazio RGB.
            let [fr, fg, fb, _] = t.train_fence.to_array();
            let [br, bg, bb, _] = t.bad.to_array();
            let apart = ((f32::from(fr) - f32::from(br)).powi(2)
                + (f32::from(fg) - f32::from(bg)).powi(2)
                + (f32::from(fb) - f32::from(bb)).powi(2))
            .sqrt();
            assert!(apart >= 40.0, "{k:?} recinzione e «male»: {apart:.0}");
            // Gli altri due ruoli del figurino tengono i colori della pagina Stato dei
            // sensori e valgono quello che davvero reggono (non 3:1): la piastra
            // (`panel`) e gli assi minori (`tx2`).
            for (name, c, on_ground, on_sky) in [
                ("piastra", t.panel, 1.3, 1.7),
                ("assi minori", t.tx2, 2.3, 3.2),
            ] {
                assert!(contrast(c, t.train_ground) >= on_ground, "{k:?} {name}");
                assert!(contrast(c, t.train_sky) >= on_sky, "{k:?} {name} sul cielo");
            }
            assert!(
                contrast(t.train_sky, t.train_ground) >= 1.2,
                "{k:?} cielo/terra"
            );
            assert!(
                contrast(t.train_grid, t.train_ground) >= 1.15,
                "{k:?} griglia"
            );
            assert!(
                contrast(t.train_grid_major, t.train_ground) >= 1.5,
                "{k:?} griglia dei 5 m"
            );
            assert!(
                contrast(t.train_grid_major, t.train_ground)
                    > contrast(t.train_grid, t.train_ground),
                "{k:?} la griglia dei 5 m è più marcata"
            );
            assert!(
                contrast(t.train_pad, t.train_ground) >= 1.5,
                "{k:?} piazzola"
            );
            assert!(contrast(t.train_pad_mark, t.train_pad) >= 3.0, "{k:?} la H");
            let shaded = over(t.train_shadow, t.train_ground);
            assert!(luminance(shaded) < luminance(t.train_ground), "{k:?} ombra");
            assert!(
                contrast(shaded, t.train_ground) >= 1.35,
                "{k:?} l'ombra si vede sulla terra"
            );
        }
    }

    #[test]
    fn theme_names_round_trip() {
        for k in [ThemeKind::Dark, ThemeKind::Light] {
            assert_eq!(ThemeKind::from_name(k.as_str()), Some(k));
        }
        assert_eq!(ThemeKind::from_name("sepia"), None);
    }
}
