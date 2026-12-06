shader_type spatial;
render_mode cull_disabled;

uniform bool ride_course = false;
varying vec3 world_point;

float granule(vec2 coord) {
	vec3 q = fract(vec3(coord.xyx) * 0.1031);
	q += dot(q, q.yzx + 33.33);
	return fract((q.x + q.y) * q.z);
}

float paint_edge(float value, float half_width) {
	return 1.0 - smoothstep(max(0.0, half_width - fwidth(value)), half_width + fwidth(value), abs(value));
}

void vertex() {
	world_point = (MODEL_MATRIX * vec4(VERTEX, 1.0)).xyz;
}

void fragment() {
	vec2 p = world_point.xz;
	float aggregate = granule(floor(p * 25.0)) - 0.5;
	float patches = granule(floor(p * 0.79)) - 0.5;
	float seam = paint_edge(p.y + 2.3, 0.034) * step(0.34, fract(p.x / 5.0));
	float edge = paint_edge(abs(p.y) - 5.5, 0.049);
	float skid = 0.0;
	if (!ride_course) {
		vec2 wheel_path = p - vec2(29.0, 13.0);
		skid = paint_edge(length(wheel_path) - 8.0, 0.043)
			+ paint_edge(length(wheel_path) - 11.3, 0.035);
	}
	float marking = clamp(max(seam * 0.85 + edge * 0.59, skid * 0.80), 0.0, 1.0);
	vec3 asphalt = COLOR.rgb * (0.88 + aggregate * 0.15 + patches * 0.12);
	ALBEDO = mix(asphalt, vec3(0.68, 0.66, 0.53), marking * 0.79);
	ROUGHNESS = clamp(0.86 + aggregate * 0.12, 0.0, 1.0);
}
