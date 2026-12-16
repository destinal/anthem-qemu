#version 450
// SPDX-License-Identifier: MIT
// No vertex buffers: instance 0 is one big fixed triangle, the others are pseudo-random overlapping triangles.
layout(location = 0) out vec3 col;
layout(push_constant) uniform P { uint frame; } p;
uint hash(uint x) { x ^= x >> 16; x *= 0x7feb352du; x ^= x >> 15; x *= 0x846ca68bu; x ^= x >> 16; return x; }
float rnd(uint s) { return float(hash(s) & 0xffffu) / 65535.0; }
void main() {
	uint v = uint(gl_VertexIndex), inst = uint(gl_InstanceIndex);
	vec2 base[3] = vec2[](vec2(-0.8, 0.8), vec2(0.8, 0.8), vec2(0.0, -0.8));
	vec3 cols[3] = vec3[](vec3(1, 0, 0), vec3(0, 1, 0), vec3(0, 0, 1));
	if (inst == 0u) { gl_Position = vec4(base[v], 0.5, 1); col = cols[v]; return; }
	uint s = inst * 7919u + p.frame * 104729u;
	vec2 c = vec2(rnd(s), rnd(s + 1u)) * 2.0 - 1.0;
	float r = 0.05 + 0.25 * rnd(s + 2u);
	float ang = rnd(s + 3u) * 6.2831853 + float(v) * 2.0943951;
	gl_Position = vec4(c + r * vec2(cos(ang), sin(ang)), 0.5, 1);
	col = vec3(rnd(s + 4u), rnd(s + 5u), rnd(s + 6u)) * 0.5 + cols[v] * 0.5;
}
