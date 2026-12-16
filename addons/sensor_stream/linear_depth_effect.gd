@tool
extends CompositorEffect
## Writes linear eye depth (metres along the camera's optical axis) of the camera it is
## attached to into a float32 storage buffer, one value per output pixel, rows top to
## bottom. Pixels where nothing was drawn get +inf.
##
## Reading the depth buffer of the camera's own render is what keeps depth exactly
## registered to its colour image, and costs one cheap compute pass instead of a second
## render. SensorStreamServer reads `buffer` back after the frame is drawn.

const SHADER := """
#version 450
layout(local_size_x = 8, local_size_y = 8, local_size_z = 1) in;

layout(set = 0, binding = 0) uniform sampler2D depth_tex;
layout(set = 0, binding = 1, std430) restrict writeonly buffer Out { float d[]; } dst;

layout(push_constant, std430) uniform Params {
	ivec2 out_size;
	vec2 src_scale;   // internal (3D render) size / output size, for 3D resolution scaling
	float a;          // projection[2][2]
	float b;          // projection[3][2]
	float opengl_depth;     // 1 if the projection maps depth to OpenGL's [-1, 1], 0 if reverse-Z [0, 1]
	float pad;
} p;

void main() {
	ivec2 o = ivec2(gl_GlobalInvocationID.xy);
	if (o.x >= p.out_size.x || o.y >= p.out_size.y) {
		return;
	}
	ivec2 s = ivec2((vec2(o) + 0.5) * p.src_scale);
	float raw = texelFetch(depth_tex, s, 0).r;
	float z;
	if (raw <= 0.0) {
		// Reverse Z: 0 is the far plane, so nothing was drawn here.
		z = uintBitsToFloat(0x7f800000u);
	} else {
		// clip.z = a * z_view + b and clip.w = -z_view, so raw = (b - a * depth) / depth.
		float x = p.opengl_depth != 0.0 ? 1.0 - 2.0 * raw : raw;
		z = p.b / (x + p.a);
	}
	dst.d[o.y * p.out_size.x + o.x] = z;
}
"""

## The float32 buffer of the last render. Read on the render thread only.
var buffer: RID
## Size of the image in `buffer`, which is the camera's output (target) size.
var size := Vector2i.ZERO
## Incremented on the render thread each time `buffer` is written.
var frames_written := 0

var _rd: RenderingDevice
var _shader: RID
var _pipeline: RID
var _sampler: RID
var _buffer_bytes := 0


func _init() -> void:
	effect_callback_type = EFFECT_CALLBACK_TYPE_POST_TRANSPARENT
	# With MSAA the regular depth texture is only filled if someone asks for a resolve.
	access_resolved_depth = true
	RenderingServer.call_on_render_thread(_create_pipeline)


func _notification(what: int) -> void:
	if what == NOTIFICATION_PREDELETE and _rd != null:
		# RIDs are freed on the render thread they were made on; the effect itself is gone
		# by then, so capture what to free by value.
		var rd := _rd
		var rids := [buffer, _pipeline, _shader, _sampler]
		RenderingServer.call_on_render_thread(func():
			for rid: RID in rids:
				if rid.is_valid():
					rd.free_rid(rid))


func _create_pipeline() -> void:
	_rd = RenderingServer.get_rendering_device()
	if _rd == null:
		push_error("[sensor_stream] linear depth needs the Forward+ or Mobile renderer")
		return
	var src := RDShaderSource.new()
	src.language = RenderingDevice.SHADER_LANGUAGE_GLSL
	src.source_compute = SHADER
	var spirv := _rd.shader_compile_spirv_from_source(src)
	if spirv.compile_error_compute != "":
		push_error("[sensor_stream] depth shader: " + spirv.compile_error_compute)
		return
	_shader = _rd.shader_create_from_spirv(spirv, "sensor_stream_linear_depth")
	_pipeline = _rd.compute_pipeline_create(_shader)
	var ss := RDSamplerState.new()
	ss.min_filter = RenderingDevice.SAMPLER_FILTER_NEAREST
	ss.mag_filter = RenderingDevice.SAMPLER_FILTER_NEAREST
	_sampler = _rd.sampler_create(ss)


func _render_callback(_type: int, render_data: RenderData) -> void:
	if not _pipeline.is_valid():
		return
	var buffers := render_data.get_render_scene_buffers() as RenderSceneBuffersRD
	var scene_data := render_data.get_render_scene_data()
	if buffers == null or scene_data == null:
		return
	var target := buffers.get_target_size()
	var internal := buffers.get_internal_size()
	if target.x <= 0 or target.y <= 0:
		return
	var bytes := target.x * target.y * 4
	if bytes != _buffer_bytes:
		if buffer.is_valid():
			_rd.free_rid(buffer)
		buffer = _rd.storage_buffer_create(bytes)
		_buffer_bytes = bytes
		size = target

	# Godot 4.8 hands out the projection with its depth correction (reverse Z, [0, 1])
	# already applied, where a = near / (far - near) > 0. An uncorrected OpenGL-style
	# matrix has a < 0; handle both rather than depend on an engine detail.
	var proj := scene_data.get_cam_projection()
	var a: float = proj[2][2]
	var pc := PackedFloat32Array([0, 0,
		float(internal.x) / target.x, float(internal.y) / target.y,
		a, proj[3][2], 1.0 if a < 0.0 else 0.0, 0]).to_byte_array()
	pc.encode_s32(0, target.x)
	pc.encode_s32(4, target.y)

	var depth_u := RDUniform.new()
	depth_u.uniform_type = RenderingDevice.UNIFORM_TYPE_SAMPLER_WITH_TEXTURE
	depth_u.binding = 0
	depth_u.add_id(_sampler)
	depth_u.add_id(buffers.get_depth_layer(0, false))
	var out_u := RDUniform.new()
	out_u.uniform_type = RenderingDevice.UNIFORM_TYPE_STORAGE_BUFFER
	out_u.binding = 1
	out_u.add_id(buffer)
	# The depth texture is recreated whenever the viewport resizes; the cache keys on it.
	var uset := UniformSetCacheRD.get_cache(_shader, 0, [depth_u, out_u])

	var cl := _rd.compute_list_begin()
	_rd.compute_list_bind_compute_pipeline(cl, _pipeline)
	_rd.compute_list_bind_uniform_set(cl, uset, 0)
	_rd.compute_list_set_push_constant(cl, pc, pc.size())
	_rd.compute_list_dispatch(cl, ceili(target.x / 8.0), ceili(target.y / 8.0), 1)
	_rd.compute_list_end()
	frames_written += 1
