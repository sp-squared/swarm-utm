// Terrain tile shader: imagery when available, otherwise height + slope coloring.
shader_type spatial;
// Culling is off so tile skirts render whichever way they face.
render_mode cull_disabled;

uniform sampler2D albedo_tex : source_color, filter_linear_mipmap_anisotropic, repeat_disable;
uniform bool has_texture = false;
// Part of the imagery tile this mesh covers (offset xy, size zw), for tiles
// deeper than the imagery's own zoom.
uniform vec4 uv_rect = vec4(0.0, 0.0, 1.0, 1.0);
uniform float exaggeration = 1.0;
uniform vec4 tint : source_color = vec4(1.0);

varying float v_height;

void vertex() {
	v_height = VERTEX.y / max(exaggeration, 0.0001);
}

vec3 height_ramp(float h) {
	vec3 low = vec3(0.36, 0.42, 0.24);
	vec3 mid = vec3(0.58, 0.50, 0.36);
	vec3 high = vec3(0.52, 0.50, 0.48);
	vec3 snow = vec3(0.93, 0.94, 0.96);
	if (h < 700.0) {
		return mix(low, mid, smoothstep(0.0, 700.0, h));
	}
	if (h < 2200.0) {
		return mix(mid, high, smoothstep(700.0, 2200.0, h));
	}
	return mix(high, snow, smoothstep(2600.0, 3200.0, h));
}

void fragment() {
	// Skirts are seen from behind through small steps between tiles; light
	// them like the terrain surface instead of as dark back faces.
	if (!FRONT_FACING) {
		NORMAL = -NORMAL;
	}
	vec3 col;
	if (has_texture) {
		col = texture(albedo_tex, uv_rect.xy + UV * uv_rect.zw).rgb;
	} else {
		vec3 up_view = normalize((VIEW_MATRIX * vec4(0.0, 1.0, 0.0, 0.0)).xyz);
		float slope = 1.0 - clamp(abs(dot(NORMAL, up_view)), 0.0, 1.0);
		col = height_ramp(v_height) * (1.0 - 0.45 * slope);
	}
	ALBEDO = col * tint.rgb;
	ROUGHNESS = 0.95;
	SPECULAR = 0.1;
}
