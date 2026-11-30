shader_type spatial;
render_mode cull_disabled;

uniform vec3 cloth_color : source_color = vec3(0.93, 0.91, 0.86);
uniform vec3 stripe_color : source_color = vec3(0.08, 0.08, 0.1);
uniform vec3 transmission_color : source_color = vec3(0.55, 0.52, 0.46);
uniform float roughness_value : hint_range(0.0, 1.0) = 0.75;
uniform float stripe_height : hint_range(0.0, 0.1) = 0.008;
uniform vec3 stripe_v = vec3(0.25, 0.5, 0.75);

void fragment() {
	// With cull disabled the interpolated normal points the same way on both faces,
	// so the back face must be flipped for lighting to be right from the lee side.
	if (!FRONT_FACING) {
		NORMAL = -NORMAL;
	}
	float aa = fwidth(UV.y);
	float half_width = stripe_height * 0.5;
	vec3 d = abs(vec3(UV.y) - stripe_v);
	vec3 line = 1.0 - smoothstep(vec3(half_width), vec3(half_width + aa), d);
	float stripe = max(line.x, max(line.y, line.z));
	ALBEDO = mix(cloth_color, stripe_color, stripe);
	ROUGHNESS = roughness_value;
	BACKLIGHT = transmission_color * (1.0 - stripe);
}
