# sensor_stream

Godot 4 addon that streams camera images (RGB + linear depth) over TCP. Needs Forward+ or Mobile.

```gdscript
var server = preload("res://addons/sensor_stream/sensor_stream_server.gd").new()
add_child(server)
server.add_color_stream(0, left_viewport)
server.add_color_stream(1, right_viewport)
server.add_depth_stream(2, left_viewport)

func _process(_delta):
	server.capture(seq, sim_time)  # after moving the cameras
```

Turn vsync off and cap fps for lower latency. Protocol is in `docs/PROTOCOL.md` in the main repo.
