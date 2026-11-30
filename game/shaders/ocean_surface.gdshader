shader_type spatial;
// Both faces, so a camera dipped under a crest sees the surface from below rather than through it.
render_mode cull_disabled, diffuse_burley, specular_schlick_ggx;

// Camera x, z in world metres: the clipmap's centre. Mesh vertices are offsets from it.
uniform vec2 view_centre = vec2(0.0);
// Fraction of each level's half extent, at its outer edge, over which it morphs to the next lattice.
uniform float morph_band = 0.25;

// One layer per cascade, written by Ocean; texel (u, v) is the undisplaced point at world
// (x, z) = (u, v) * patch / 256.
uniform sampler2DArray displacement_tex : hint_default_black, filter_linear, repeat_enable;
uniform sampler2DArray slope_tex : hint_default_black, filter_linear, repeat_enable;
uniform sampler2DArray jacobian_tex : hint_default_white, filter_linear, repeat_enable;
uniform vec3 patch_m = vec3(512.0, 128.0, 32.0);
// 0 for calm water (no sea, or no GPU cascades), 1 with the cascades live.
uniform float wave_mix = 0.0;
// m, crest height at which the subsurface tint is full; about half the significant height.
uniform float crest_height_m = 1.0;
// Per cascade, distance from the camera where its displacement starts and ends fading out.
uniform vec3 cascade_fade_start_m = vec3(1500.0, 300.0, 48.0);
uniform vec3 cascade_fade_end_m = vec3(4000.0, 900.0, 160.0);
// m, water depth over which waves grow from nothing at the shoreline.
uniform float shore_fade_depth_m = 1.5;

uniform sampler2D normal_a : hint_normal, filter_linear_mipmap, repeat_enable;
uniform sampler2D normal_b : hint_normal, filter_linear_mipmap, repeat_enable;
uniform float scale_a = 0.07;
uniform float scale_b = 0.31;
uniform vec2 scroll_a = vec2(0.012, 0.007);
uniform vec2 scroll_b = vec2(-0.02, 0.015);
uniform float normal_strength = 0.35;
uniform float ripple_fade_m = 900.0;

uniform sampler2D depth_tex : filter_linear, repeat_disable;
// xy = world x, z of the texture's min corner; zw = its extent in metres.
uniform vec4 depth_rect = vec4(-2048.0, -2048.0, 4096.0, 4096.0);
uniform float deep_depth_m = 25.0;
uniform float open_sea_depth_m = 60.0;

uniform vec3 shallow_color : source_color = vec3(0.10, 0.62, 0.60);
uniform vec3 deep_color : source_color = vec3(0.01, 0.07, 0.15);
uniform vec3 crest_color : source_color = vec3(0.08, 0.42, 0.40);
uniform float crest_strength = 0.5;
uniform vec3 foam_color : source_color = vec3(0.9, 0.93, 0.95);
// Jacobian below which foam starts, and below which it is solid.
uniform float foam_start_j = 0.7;
uniform float foam_full_j = 0.3;
uniform vec3 sky_horizon : source_color = vec3(0.64, 0.75, 0.86);
uniform vec3 sky_zenith : source_color = vec3(0.22, 0.43, 0.75);
// m, distance over which the surface blends into the horizon colour.
uniform float far_start_m = 2500.0;
uniform float far_end_m = 5800.0;

// Ratio of gusty to mean wind speed (red), baked by PuffTexture. xy = world x, z of its min
// corner; zw = its extent in metres. Neutral (1) when unset and outside the rect.
uniform sampler2D puff_tex : hint_default_white, filter_linear, repeat_disable;
uniform vec4 puff_rect = vec4(0.0, 0.0, 1.0, 1.0);
uniform float puff_edge_fade = 0.1;
uniform float puff_ripple_gain = 1.5;
uniform float puff_darken = 0.6;
uniform float puff_roughness_gain = 0.5;

const float TEXELS = 256.0;

// Undisplaced world x, z: where the cascades are sampled, so the shading matches the geometry.
varying vec2 grid_xz;
varying float wave_weight;
varying float height_m;
varying float view_distance_m;

vec2 cascade_uv(vec2 xz, float patch_side) {
	// Texel centres sit half a texel in, so the undisplaced point (u, v) * patch / N reads texel (u, v).
	return xz / patch_side + 0.5 / TEXELS;
}

float water_depth(vec2 xz) {
	vec2 uv = (xz - depth_rect.xy) / depth_rect.zw;
	bool inside = all(greaterThanEqual(uv, vec2(0.0))) && all(lessThanEqual(uv, vec2(1.0)));
	return inside ? textureLod(depth_tex, uv, 0.0).r : open_sea_depth_m;
}

vec3 distance_weights(float d, float weight) {
	return (1.0 - smoothstep(cascade_fade_start_m, cascade_fade_end_m, vec3(d))) * weight;
}

void vertex() {
	float cell = UV.x;
	float extent = UV.y;
	vec2 at = view_centre + VERTEX.xz;
	vec2 fine = round(at / cell) * cell;
	vec2 coarse = round(at / (2.0 * cell)) * (2.0 * cell);
	float edge = max(abs(VERTEX.x), abs(VERTEX.z)) / extent;
	float morph = clamp((edge - (1.0 - morph_band)) / morph_band, 0.0, 1.0);
	grid_xz = mix(fine, coarse, morph);

	wave_weight = wave_mix * smoothstep(0.0, shore_fade_depth_m, water_depth(grid_xz));
	view_distance_m = distance(grid_xz, view_centre);
	vec3 w = distance_weights(view_distance_m, wave_weight);
	vec3 offset = vec3(0.0);
	for (int c = 0; c < 3; c++) {
		if (w[c] > 0.0) {
			offset += w[c] * textureLod(displacement_tex, vec3(cascade_uv(grid_xz, patch_m[c]), float(c)), 0.0).xyz;
		}
	}
	height_m = offset.y;
	vec3 world = vec3(grid_xz.x, 0.0, grid_xz.y) + offset;
	VERTEX = world - MODEL_MATRIX[3].xyz;
}

void fragment() {
	vec2 puff_uv = (grid_xz - puff_rect.xy) / puff_rect.zw;
	vec2 puff_edge = min(puff_uv, 1.0 - puff_uv);
	float inside_puff = smoothstep(0.0, puff_edge_fade, min(puff_edge.x, puff_edge.y));
	float puff = clamp(texture(puff_tex, puff_uv).r - 1.0, -0.5, 0.5) * inside_puff;

	// Unmipped cascades alias once a pixel spans a few texels, so each fades by the pixel's footprint.
	float footprint = max(length(dFdx(grid_xz)), length(dFdy(grid_xz)));
	vec3 texel = patch_m / TEXELS;
	vec3 w = distance_weights(view_distance_m, wave_weight) * (1.0 - smoothstep(texel, 4.0 * texel, vec3(footprint)));
	vec2 slope = vec2(0.0);
	float jacobian = 1.0;
	for (int c = 0; c < 3; c++) {
		if (w[c] > 0.0) {
			vec3 uvw = vec3(cascade_uv(grid_xz, patch_m[c]), float(c));
			slope += w[c] * texture(slope_tex, uvw).xy;
			jacobian += w[c] * (texture(jacobian_tex, uvw).r - 1.0);
		}
	}
	float lost_detail = wave_weight * (1.0 - (w.x + w.y + w.z) / 3.0);

	vec2 uv_a = grid_xz * scale_a + TIME * scroll_a;
	vec2 uv_b = grid_xz * scale_b + TIME * scroll_b;
	vec2 ripple = (texture(normal_a, uv_a).xy * 2.0 - 1.0) + (texture(normal_b, uv_b).xy * 2.0 - 1.0);
	float ripple_fade = 1.0 - clamp(view_distance_m / ripple_fade_m, 0.0, 1.0);
	ripple *= normal_strength * ripple_fade * (1.0 + puff_ripple_gain * puff);

	vec3 world_normal = normalize(vec3(-slope.x + ripple.x, 1.0, -slope.y + ripple.y));
	vec3 view_world = normalize((INV_VIEW_MATRIX * vec4(VIEW, 0.0)).xyz);
	if (!FRONT_FACING) {
		world_normal = -world_normal;
	}
	NORMAL = normalize((VIEW_MATRIX * vec4(world_normal, 0.0)).xyz);
	float n_dot_v = clamp(dot(world_normal, view_world), 0.0, 1.0);
	float fresnel = 0.02 + 0.98 * pow(1.0 - n_dot_v, 5.0);

	float deepness = smoothstep(0.0, deep_depth_m, water_depth(grid_xz));
	vec3 body = mix(shallow_color, deep_color, sqrt(deepness));
	float crest = clamp(height_m / max(crest_height_m, 0.01), 0.0, 1.0) * wave_weight;
	body = mix(body, crest_color, crest * crest_strength);

	float foam = clamp((foam_start_j - jacobian) / max(foam_start_j - foam_full_j, 1e-3), 0.0, 1.0);
	float breakup = texture(normal_b, grid_xz * 0.9).x;
	foam *= smoothstep(0.25, 0.6, breakup + foam * 0.5);

	vec3 refl = reflect(-view_world, world_normal);
	vec3 sky = mix(sky_horizon, sky_zenith, pow(clamp(refl.y, 0.0, 1.0), 0.5));
	float far_blend = smoothstep(far_start_m, far_end_m, view_distance_m);

	if (FRONT_FACING) {
		// Stronger wind darkens and roughens the surface, a lull lightens and smooths it.
		vec3 albedo = body * (1.0 - fresnel) * (1.0 - puff_darken * puff);
		ALBEDO = mix(mix(albedo, foam_color, foam), vec3(0.0), far_blend);
		EMISSION = mix(sky * fresnel * (1.0 - foam), sky_horizon, far_blend);
		ROUGHNESS = clamp(0.06 * (1.0 + puff_roughness_gain * 10.0 * puff) + 0.25 * lost_detail + 0.6 * foam, 0.02, 0.8);
		SPECULAR = mix(0.6, 0.0, far_blend);
	} else {
		// Seen from below: the water body lit through the surface, foam showing as pale patches.
		ALBEDO = mix(deep_color, foam_color * 0.4, foam);
		EMISSION = mix(shallow_color, sky_horizon, fresnel) * 0.35;
		ROUGHNESS = 0.4;
		SPECULAR = 0.1;
	}
	METALLIC = 0.0;
}
