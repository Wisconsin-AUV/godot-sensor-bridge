@tool
extends CompositorEffect
## Calls `hook(render_data)` on the render thread while its camera renders. Draws nothing.
##
## SensorStreamServer uses it twice: on every streamed camera, to learn that the camera
## rendered this frame, and on a tiny viewport that renders after them, to issue the GPU
## readbacks while the frame is still being recorded rather than after it was submitted
## (which costs a whole extra frame of latency).

var hook: Callable


func _init(p_hook: Callable = Callable(), p_type := EFFECT_CALLBACK_TYPE_PRE_OPAQUE) -> void:
	hook = p_hook
	effect_callback_type = p_type


func _render_callback(_type: int, render_data: RenderData) -> void:
	if hook.is_valid():
		hook.call(render_data)
