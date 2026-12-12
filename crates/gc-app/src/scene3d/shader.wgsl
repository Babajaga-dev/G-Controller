// La scena di addestramento (scene3d/draw.rs): il cielo con il sole, la terra d'erba
// con la griglia, i solidi illuminati con le ombre del sole e le finiture (grana,
// pietra a opus incertum, asfalto, facciate di mattoni e d'intonaco con le finestre), l'ombra del drone e i dischi delle eliche,
// tutto nella foschia della distanza. Mondo NED in metri: x nord, y est, z giù.
// Tutto nello spazio dei byte del tema (sRGB, senza conversioni): i colori dei token
// escono uguali dove la scena non aggiunge niente (una superficie orizzontale al sole,
// vicina, senza finitura), la copertura di blit.wgsl converte per la finestra.
//
// Le derivate (`fwidth`) si calcolano solo nel flusso uniforme, in cima ai fragment
// shader: le finiture le ricevono già fatte (`fw`).

struct Globals {
    view_proj: mat4x4<f32>,
    // Dal ritaglio al mondo: l'inversa di view_proj, per i raggi del cielo.
    inv_view_proj: mat4x4<f32>,
    // Dal mondo al ritaglio della luce del sole: la mappa d'ombra.
    sun_proj: mat4x4<f32>,
    // La direzione verso la luce (xyz, unitaria) e la luce d'ambiente (w).
    light: vec4<f32>,
    ground: vec4<f32>,
    grid: vec4<f32>,
    grid_major: vec4<f32>,
    // Il cielo allo zenit e all'orizzonte (anche il colore della foschia).
    zenith: vec4<f32>,
    horizon: vec4<f32>,
    // L'occhio (xyz) e la distanza della foschia in metri (w).
    eye: vec4<f32>,
};

@group(0) @binding(0) var<uniform> g: Globals;
@group(0) @binding(1) var shadow_map: texture_depth_2d;
@group(0) @binding(2) var shadow_cmp: sampler_comparison;

// I numeri delle finiture (`mesh::Finish::code`).
const FINISH_GRAIN: u32 = 1u;
const FINISH_STONE: u32 = 2u;
const FINISH_ASPHALT: u32 = 3u;
const FINISH_BRICK: u32 = 4u;
const FINISH_PLASTER: u32 = 5u;

// La mappa d'ombra: lo spostamento lungo la normale prima di leggerla (metri) e il
// margine di profondità, contro le strisce dell'ombra di una faccia su sé stessa.
const SHADOW_NORMAL_M: f32 = 0.08;
const SHADOW_BIAS: f32 = 0.0004;

struct VertexIn {
    @location(0) pos: vec3<f32>,
    @location(1) normal: vec3<f32>,
    @location(2) color: vec4<f32>,
    @location(3) finish: u32,
};

struct VertexOut {
    @builtin(position) clip: vec4<f32>,
    @location(0) world: vec3<f32>,
    @location(1) normal: vec3<f32>,
    @location(2) color: vec4<f32>,
    @location(3) @interpolate(flat) finish: u32,
};

@vertex
fn vs_main(v: VertexIn) -> VertexOut {
    var out: VertexOut;
    out.clip = g.view_proj * vec4<f32>(v.pos, 1.0);
    out.world = v.pos;
    out.normal = v.normal;
    out.color = v.color;
    out.finish = v.finish;
    return out;
}

// La mappa d'ombra: solo la profondità vista dal sole.
@vertex
fn vs_shadow(v: VertexIn) -> @builtin(position) vec4<f32> {
    return g.sun_proj * vec4<f32>(v.pos, 1.0);
}

// Il cielo: un triangolo che copre lo schermo, dietro a tutto.
struct SkyOut {
    @builtin(position) clip: vec4<f32>,
    @location(0) ndc: vec2<f32>,
};

@vertex
fn vs_sky(@builtin(vertex_index) i: u32) -> SkyOut {
    let xy = vec2<f32>(f32((i << 1u) & 2u), f32(i & 2u)) * 2.0 - 1.0;
    var out: SkyOut;
    out.clip = vec4<f32>(xy, 0.0, 1.0);
    out.ndc = xy;
    return out;
}

// Il colore del cielo nella direzione `ray` (unitaria): dall'orizzonte allo zenit, il
// bagliore attorno al sole e il suo disco. Sotto l'orizzonte è l'orizzonte.
fn sky(ray: vec3<f32>) -> vec3<f32> {
    let up = max(-ray.z, 0.0);
    var c = mix(g.horizon.rgb, g.zenith.rgb, smoothstep(0.0, 0.45, up));
    let sun = max(dot(ray, g.light.xyz), 0.0);
    c = c + vec3<f32>(1.0, 0.95, 0.8) * (0.35 * pow(sun, 48.0));
    c = mix(c, vec3<f32>(1.0, 0.98, 0.92), smoothstep(0.9993, 0.9996, sun));
    return min(c, vec3<f32>(1.0));
}

@fragment
fn fs_sky(in: SkyOut) -> @location(0) vec4<f32> {
    // Il punto del piano vicino (profondità invertita: il vicino vale 1) sotto il pixel.
    let near = g.inv_view_proj * vec4<f32>(in.ndc, 1.0, 1.0);
    let ray = normalize(near.xyz / near.w - g.eye.xyz);
    return vec4<f32>(sky(ray), 1.0);
}

// La foschia: niente da vicino, il colore dell'orizzonte da lontano (la terra sparisce
// nell'orizzonte prima del suo bordo).
fn fogged(c: vec3<f32>, world: vec3<f32>) -> vec3<f32> {
    let d = length(world - g.eye.xyz) / g.eye.w;
    return mix(c, g.horizon.rgb, 1.0 - exp(-d * d));
}

// Quanto `world` vede il sole (0 in ombra, 1 al sole), con la normale `n` per lo
// spostamento: 3 × 3 letture della mappa. Fuori dalla mappa è al sole.
fn sunlit(world: vec3<f32>, n: vec3<f32>) -> f32 {
    let p = g.sun_proj * vec4<f32>(world + n * SHADOW_NORMAL_M, 1.0);
    let uv = vec2<f32>(p.x * 0.5 + 0.5, 0.5 - p.y * 0.5);
    if (any(uv < vec2<f32>(0.0)) || any(uv > vec2<f32>(1.0)) || p.z > 1.0) {
        return 1.0;
    }
    let texel = 1.0 / vec2<f32>(textureDimensions(shadow_map));
    var lit = 0.0;
    for (var i = -1; i <= 1; i = i + 1) {
        for (var j = -1; j <= 1; j = j + 1) {
            let tap = uv + vec2<f32>(f32(i), f32(j)) * texel;
            lit = lit + textureSampleCompareLevel(shadow_map, shadow_cmp, tap, p.z - SHADOW_BIAS);
        }
    }
    return lit / 9.0;
}

// La luce di una faccia con la normale `n` (unitaria) e `lit` di sole.
fn shade(n: vec3<f32>, lit: f32) -> f32 {
    return g.light.w + (1.0 - g.light.w) * max(dot(n, g.light.xyz), 0.0) * lit;
}

// La luce di una superficie orizzontale senza luce sua (la terra, i segni, i vialetti):
// 1 al sole, come il colore del token; più scura in ombra, quanto una faccia
// orizzontale illuminata.
fn ground_shade(lit: f32) -> f32 {
    let up = vec3<f32>(0.0, 0.0, -1.0);
    return shade(up, lit) / shade(up, 1.0);
}

// Un numero a caso fra 0 e 1 per una cella intera della griglia.
fn hash(p: vec2<f32>) -> f32 {
    let q = vec2<u32>(vec2<i32>(floor(p)) + vec2<i32>(65536));
    var h = q.x * 1664525u + q.y * 1013904223u;
    h = h ^ (h >> 16u);
    h = h * 0x7feb352du;
    h = h ^ (h >> 15u);
    h = h * 0x846ca68bu;
    h = h ^ (h >> 16u);
    return f32(h) / 4294967295.0;
}

// Rumore liscio fra 0 e 1, con la cella di una unità.
fn noise(p: vec2<f32>) -> f32 {
    let i = floor(p);
    let f = fract(p);
    let u = f * f * (3.0 - 2.0 * f);
    let a = mix(hash(i), hash(i + vec2<f32>(1.0, 0.0)), u.x);
    let b = mix(hash(i + vec2<f32>(0.0, 1.0)), hash(i + vec2<f32>(1.0, 1.0)), u.x);
    return mix(a, b, u.y);
}

// Il rumore a scala `scale` (celle al metro), che sfuma a 0,5 quando le celle si
// stringono sotto qualche pixel (`fw`: metri per pixel): niente sfarfallio da lontano.
fn detail(p: vec2<f32>, scale: f32, fw: f32) -> f32 {
    let fade = smoothstep(0.2, 0.6, fw * scale);
    return mix(noise(p * scale), 0.5, fade);
}

// Quanto un filetto di una griglia con il passo di una unità copre il pixel: `half_px`
// è mezza larghezza in pixel, `w` le celle per pixel. Da lontano le celle si stringono:
// sotto circa 3 pixel per cella il filetto sparisce.
fn line_w(c: vec2<f32>, w: vec2<f32>, half_px: f32) -> f32 {
    let ww = max(w, vec2<f32>(1.0e-6));
    let d = abs(fract(c - 0.5) - 0.5) / ww;
    let cover = 1.0 - clamp(min(d.x, d.y) - half_px, 0.0, 1.0);
    let fade = 1.0 - smoothstep(0.15, 0.5, max(ww.x, ww.y));
    return cover * fade;
}

// Le finestre di una facciata sopra il colore `c` della parete, in `uv` (lungo la
// parete e in quota, metri): una ogni 3,2 m lungo la parete, una per piano di 3 m, larga
// 1,4 m e alta 1,5 m a 0,9 m dal pavimento, il vetro scuro dentro una cornice bianca di
// 12 cm.
fn windows(c: vec3<f32>, uv: vec2<f32>, fw: f32) -> vec3<f32> {
    let bay = fract(vec2<f32>(uv.x / 3.2, uv.y / 3.0));
    let soft = max(fw / 3.0, 0.004);
    // Dentro il rettangolo da `lo` a `hi` (frazioni della campata), con il bordo morbido.
    let inside = in_box(bay, vec2<f32>(0.28, 0.3), vec2<f32>(0.72, 0.8), soft);
    let frame = in_box(bay, vec2<f32>(0.24, 0.26), vec2<f32>(0.76, 0.84), soft);
    let glass = mix(vec3<f32>(0.16, 0.2, 0.25), g.horizon.rgb, 0.3);
    let white = vec3<f32>(0.9, 0.9, 0.87);
    return mix(mix(c, white, frame), glass, inside);
}

// Quanto `p` sta nel rettangolo da `lo` a `hi`, con il bordo morbido `soft`.
fn in_box(p: vec2<f32>, lo: vec2<f32>, hi: vec2<f32>, soft: f32) -> f32 {
    let a = smoothstep(lo - soft, lo + soft, p);
    let b = vec2<f32>(1.0) - smoothstep(hi - soft, hi + soft, p);
    return a.x * a.y * b.x * b.y;
}

// Il colore `c` con la finitura `finish`, nel punto `w` con la normale `n` (unitaria) e
// `fw` metri per pixel.
fn finished(c: vec3<f32>, finish: u32, w: vec3<f32>, n: vec3<f32>, fw: f32) -> vec3<f32> {
    // Coordinate sulla faccia: in pianta per le facce orizzontali, lungo la parete e in
    // quota per quelle verticali.
    let wall = abs(n.z) < 0.5;
    let along = dot(w.xy, normalize(vec2<f32>(-n.y, n.x) + vec2<f32>(1.0e-6, 0.0)));
    let uv = select(w.xy, vec2<f32>(along, -w.z), wall);
    switch finish {
        case FINISH_GRAIN: {
            return c * (0.9 + 0.2 * detail(uv, 3.0, fw));
        }
        case FINISH_STONE: {
            // L'opus incertum: lastre irregolari di circa 40 cm (le celle di Voronoi di
            // un punto a caso per cella), ognuna con la sua tinta, e le fughe chiare dove
            // due lastre si toccano. Da lontano resta la tinta media.
            let p = uv / 0.4;
            let cell = floor(p);
            var d1 = 9.0;
            var d2 = 9.0;
            var near = cell;
            for (var i = -1; i <= 1; i = i + 1) {
                for (var j = -1; j <= 1; j = j + 1) {
                    let k = cell + vec2<f32>(f32(i), f32(j));
                    let seed = k + vec2<f32>(hash(k), hash(k + vec2<f32>(37.0, 11.0)));
                    let d = length(p - seed);
                    if (d < d1) {
                        d2 = d1;
                        d1 = d;
                        near = k;
                    } else if (d < d2) {
                        d2 = d;
                    }
                }
            }
            let far = smoothstep(0.1, 0.4, fw / 0.4);
            let soft = max(fw / 0.4, 0.02);
            let joint = (1.0 - smoothstep(0.06, 0.06 + soft, d2 - d1)) * (1.0 - far);
            let tint = mix(0.9 + 0.2 * hash(near), 1.0, far)
                + 0.06 * (detail(uv, 6.0, fw) - 0.5);
            return mix(c * tint, c * 1.45 + vec3<f32>(0.06), 0.55 * joint);
        }
        case FINISH_ASPHALT: {
            return c * (0.91 + 0.18 * detail(uv, 8.0, fw) + 0.08 * (detail(uv, 0.4, fw) - 0.5));
        }
        case FINISH_BRICK: {
            if (!wall) {
                return c * (0.9 + 0.2 * detail(uv, 3.0, fw));
            }
            // Le piastrelle di mattone: 25 × 7,5 cm, a corsi sfalsati, ognuna con la sua
            // tinta.
            let course = floor(uv.y / 0.075);
            let brick = vec2<f32>(floor(uv.x / 0.25 + 0.5 * (course % 2.0)), course);
            let tint = mix(0.93 + 0.14 * hash(brick), 1.0, smoothstep(0.02, 0.06, fw));
            return windows(c * tint, uv, fw);
        }
        case FINISH_PLASTER: {
            if (!wall) {
                return c * (0.9 + 0.2 * detail(uv, 3.0, fw));
            }
            return windows(c * (0.95 + 0.1 * detail(uv, 1.5, fw)), uv, fw);
        }
        default: {
            return c;
        }
    }
}

// I solidi opachi. Una normale nulla è una superficie a terra senza luce sua (la
// piazzola, i segni, i vialetti, la strada): prende l'ombra del sole come la terra.
// Le facce non si scartano, quindi la luce usa la normale com'è.
@fragment
fn fs_mesh(in: VertexOut) -> @location(0) vec4<f32> {
    let fw = length(fwidth(in.world));
    let len = length(in.normal);
    let flat_piece = len < 0.5;
    let n = select(in.normal / max(len, 1.0e-6), vec3<f32>(0.0, 0.0, -1.0), flat_piece);
    let lit = sunlit(in.world, n);
    let light = select(shade(n, lit), ground_shade(lit), flat_piece);
    let c = finished(in.color.rgb, in.finish, in.world, n, fw) * light;
    return vec4<f32>(fogged(c, in.world), in.color.a);
}

// Lo strato trasparente (l'ombra del drone, i dischi delle eliche, le chiome): un
// colore solo per pezzo, senza luce (vedi `mesh.rs`), nella foschia.
@fragment
fn fs_glass(in: VertexOut) -> @location(0) vec4<f32> {
    return vec4<f32>(fogged(in.color.rgb, in.world), in.color.a);
}

// La terra: l'erba (macchie larghe e grana fine) con la griglia da 1 m sottile e quella
// da 5 m più marcata (senza nel Giardino), l'ombra del sole e la foschia.
@fragment
fn fs_ground(in: VertexOut) -> @location(0) vec4<f32> {
    let fwv = fwidth(in.world.xy);
    let fw = max(fwv.x, fwv.y);
    let minor = line_w(in.world.xy, fwv, 0.5);
    let major = line_w(in.world.xy / 5.0, fwv / 5.0, 0.9);
    let grass = 1.0 + 0.12 * (detail(in.world.xy, 0.08, fw) - 0.5)
        + 0.1 * (detail(in.world.xy, 2.0, fw) - 0.5);
    var c = g.ground.rgb * grass;
    // L'opacità dei filetti è quella del loro colore: 0 dove la scena non ha la griglia.
    c = mix(c, g.grid.rgb, minor * g.grid.a);
    c = mix(c, g.grid_major.rgb, major * g.grid_major.a);
    c = c * ground_shade(sunlit(in.world, vec3<f32>(0.0, 0.0, -1.0)));
    return vec4<f32>(fogged(c, in.world), 1.0);
}
