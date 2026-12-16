extends RefCounted
## Converts a viewport's RGBA texture to tightly packed RGB8 on the GPU and reads it back
## asynchronously. Packing on the GPU means the bytes that arrive on the CPU are already
## the wire payload, so GDScript never touches individual pixels.
##
## Everything here runs on the render thread (via RenderingServer.call_on_render_thread).

const SHADER := """
#version 450
layout(local_size_x = 64, local_size_y = 1, local_size_z = 1) in;

layout(set = 0, binding = 0) uniform sampler2D src;
layout(set = 0, binding = 1, std430) restrict writeonly buffer Out { uint w[]; } dst;

layout(push_constant, std430) uniform Params {
	int width;
	int height;
	int word_count;
	int linear_to_srgb;  // set when the viewport renders to a float (HDR 2D) texture
} p;

vec3 fetch(int pixel) {
	pixel = min(pixel, p.width * p.height - 1);
	vec3 c = clamp(texelFetch(src, ivec2(pixel % p.width, pixel / p.width), 0).rgb, 0.0, 1.0);
	if (p.linear_to_srgb != 0) {
		c = mix(c * 12.92, 1.055 * pow(c, vec3(1.0 / 2.4)) - 0.055, step(vec3(0.0031308), c));
	}
	return c;
}

// One invocation per output word. A word holds bytes 4i..4i+3 of the RGB stream, which
// always come from two adjacent pixels, so no width alignment is needed.
void main() {
	int i = int(gl_GlobalInvocationID.x) + int(gl_GlobalInvocationID.y) * 65535 * 64;
	if (i >= p.word_count) {
		return;
	}
	int first_byte = i * 4;
	int pixel0 = first_byte / 3;
	vec3 c0 = fetch(pixel0);
	vec3 c1 = fetch(pixel0 + 1);
	uint word = 0u;
	for (int k = 0; k < 4; k++) {
		int byte_index = first_byte + k;
		int px = byte_index / 3 - pixel0;
		int ch = byte_index % 3;
		float v = px == 0 ? c0[ch] : c1[ch];
		word |= uint(v * 255.0 + 0.5) << (8 * k);
	}
	dst.w[i] = word;
}
"""

var _rd: RenderingDevice
var _shader: RID
var _pipeline: RID
var _sampler: RID
## stream_id -> {buffer: RID, bytes: int}
var _buffers := {}


func setup() -> bool:
	_rd = RenderingServer.get_rendering_device()
	if _rd == null:
		return false
	var src := RDShaderSource.new()
	src.language = RenderingDevice.SHADER_LANGUAGE_GLSL
	src.source_compute = SHADER
	var spirv := _rd.shader_compile_spirv_from_source(src)
	if spirv.compile_error_compute != "":
		push_error("[sensor_stream] rgb pack shader: " + spirv.compile_error_compute)
		return false
	_shader = _rd.shader_create_from_spirv(spirv, "sensor_stream_rgb_pack")
	_pipeline = _rd.compute_pipeline_create(_shader)
	var ss := RDSamplerState.new()
	ss.min_filter = RenderingDevice.SAMPLER_FILTER_NEAREST
	ss.mag_filter = RenderingDevice.SAMPLER_FILTER_NEAREST
	_sampler = _rd.sampler_create(ss)
	return true


## Packs `texture` (a RenderingServer texture RID, e.g. a ViewportTexture's) and calls
## `callback(data: PackedByteArray)` once the bytes reach the CPU, a few frames later.
func pack_and_read(stream_id: int, texture: RID, size: Vector2i, callback: Callable) -> bool:
	var rd_tex := RenderingServer.texture_get_rd_texture(texture, false)
	if not rd_tex.is_valid() or size.x <= 0 or size.y <= 0:
		return false
	var fmt := _rd.texture_get_format(rd_tex)
	if fmt.width != size.x or fmt.height != size.y:
		# Viewport resized this frame; its texture and our idea of its size disagree.
		return false
	var linear := fmt.format in [
		RenderingDevice.DATA_FORMAT_R16G16B16A16_SFLOAT,
		RenderingDevice.DATA_FORMAT_R32G32B32A32_SFLOAT,
		RenderingDevice.DATA_FORMAT_B10G11R11_UFLOAT_PACK32,
	]

	var payload_bytes := size.x * size.y * 3
	var words := ceili(payload_bytes / 4.0)
	var entry: Dictionary = _buffers.get(stream_id, {})
	if entry.get("bytes", 0) != words * 4:
		if entry.has("buffer"):
			_rd.free_rid(entry.buffer)
		entry = {buffer = _rd.storage_buffer_create(words * 4), bytes = words * 4}
		_buffers[stream_id] = entry

	var src_u := RDUniform.new()
	src_u.uniform_type = RenderingDevice.UNIFORM_TYPE_SAMPLER_WITH_TEXTURE
	src_u.binding = 0
	src_u.add_id(_sampler)
	src_u.add_id(rd_tex)
	var dst_u := RDUniform.new()
	dst_u.uniform_type = RenderingDevice.UNIFORM_TYPE_STORAGE_BUFFER
	dst_u.binding = 1
	dst_u.add_id(entry.buffer)
	var uset := UniformSetCacheRD.get_cache(_shader, 0, [src_u, dst_u])

	var pc := PackedInt32Array([size.x, size.y, words, 1 if linear else 0]).to_byte_array()
	var groups := ceili(words / 64.0)
	var cl := _rd.compute_list_begin()
	_rd.compute_list_bind_compute_pipeline(cl, _pipeline)
	_rd.compute_list_bind_uniform_set(cl, uset, 0)
	_rd.compute_list_set_push_constant(cl, pc, pc.size())
	_rd.compute_list_dispatch(cl, mini(groups, 65535), ceili(groups / 65535.0), 1)
	_rd.compute_list_end()
	return _rd.buffer_get_data_async(entry.buffer, callback, 0, payload_bytes) == OK


func free_resources() -> void:
	if _rd == null:
		return
	for entry: Dictionary in _buffers.values():
		_rd.free_rid(entry.buffer)
	_buffers.clear()
	for rid in [_pipeline, _shader, _sampler]:
		if rid.is_valid():
			_rd.free_rid(rid)
