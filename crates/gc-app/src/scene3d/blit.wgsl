// Copre il rettangolo della vista 3D con il colore risolto della scena (scene3d.rs).
// Il viewport del passo è il rettangolo tagliato allo schermo (egui-wgpu lo imposta
// prima di `paint`): un triangolo solo lo copre tutto. Ogni pixel della finestra
// legge il pixel della scena alla stessa distanza dall'angolo del rettangolo, così
// la scena non si stira mai, nemmeno con il rettangolo in parte fuori dalla finestra.

struct Out {
    @builtin(position) pos: vec4<f32>,
};

@vertex
fn vs_main(@builtin(vertex_index) i: u32) -> Out {
    let uv = vec2<f32>(f32((i << 1u) & 2u), f32(i & 2u));
    var out: Out;
    out.pos = vec4<f32>(uv.x * 2.0 - 1.0, 1.0 - uv.y * 2.0, 0.0, 1.0);
    return out;
}

// L'angolo del rettangolo nella finestra e la misura della scena, in pixel
// (`Placement` di scene3d.rs).
struct Place {
    origin: vec2<f32>,
    used: vec2<f32>,
};

@group(0) @binding(0) var scene: texture_2d<f32>;
@group(0) @binding(1) var<uniform> place: Place;

// Il pixel della scena sotto il pixel della finestra `pos` (il suo centro).
fn texel(pos: vec2<f32>) -> vec4<f32> {
    let at = clamp(floor(pos - place.origin), vec2<f32>(0.0), place.used - vec2<f32>(1.0));
    return textureLoad(scene, vec2<i32>(at), 0);
}

// Superficie senza sRGB (quella che egui-wgpu preferisce): i byte del tema passano
// così come sono.
@fragment
fn fs_copy(in: Out) -> @location(0) vec4<f32> {
    return texel(in.pos.xy);
}

// Superficie sRGB: la scheda video codifica in uscita, quindi qui si decodifica.
@fragment
fn fs_decode(in: Out) -> @location(0) vec4<f32> {
    let c = texel(in.pos.xy);
    let low = c.rgb / 12.92;
    let high = pow((c.rgb + vec3<f32>(0.055)) / 1.055, vec3<f32>(2.4));
    return vec4<f32>(select(high, low, c.rgb <= vec3<f32>(0.04045)), c.a);
}
