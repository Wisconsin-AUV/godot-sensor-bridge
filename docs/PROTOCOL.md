# Frame stream v0

The wire format between the Godot addon (server) and its clients (the Python client, the
ROS 2 node, or anything else that can read a TCP socket). It is deliberately dumb: fixed
header, raw pixels, no compression, no handshake.

## Transport

- Godot listens on TCP, port **9200** by default. Any number of clients may connect.
- The server only writes. Clients may send nothing; anything they do send is read and
  discarded (it is reserved for the control channel below).
- The renderer never waits for a client. Each client has one frame set being sent and at
  most one waiting. When a newer set is captured before the waiting one went out, the
  waiting one is replaced. A slow client therefore sees gaps in `seq`, never a growing
  backlog, and never a set with streams missing in the middle of the stream: a set that
  started sending is always finished.

## Message

Each message is a 48-byte header followed by `payload_len` bytes of payload.

```python
HEADER = struct.Struct("<4sHHIdHHB3xI4f")   # 48 bytes, little-endian
```

| Field | Type | Meaning |
|---|---|---|
| `magic` | 4s | `b"WFRM"` |
| `version` | u16 | `0` |
| `stream_id` | u16 | which stream this is (see below) |
| `seq` | u32 | stamp of the frame: the pose/step counter the frame was rendered from |
| `sim_time` | f64 | stamp of the frame: seconds of simulation time |
| `width` | u16 | pixels |
| `height` | u16 | pixels |
| `format` | u8 | `0` = RGB8, `1` = DEPTH_F32 |
| pad | 3x | zero |
| `payload_len` | u32 | bytes that follow |
| `fx, fy, cx, cy` | 4 × f32 | pinhole intrinsics of this stream, in pixels |

### Stream ids

Stream ids are chosen by whoever registers the streams in Godot. The convention for a
stereo camera, which the Python client and the ROS node use as their defaults, is:

| id | stream |
|---|---|
| 0 | left RGB |
| 1 | right RGB |
| 2 | depth, registered to the left image |

### Payload

- Rows run top to bottom, pixels left to right, with no row padding.
- **RGB8:** `width * height * 3` bytes, sRGB-encoded, R then G then B.
- **DEPTH_F32:** `width * height * 4` bytes of little-endian `float32`: metres along the
  camera's optical z axis (not the distance along the ray). Registered to the colour
  image it was rendered with, at the same resolution. A value that is non-finite or
  `<= 0` means there is no valid depth at that pixel; the Godot addon writes `+inf` where
  nothing was drawn.

### Intrinsics

`fx, fy, cx, cy` follow the OpenCV / ROS convention: the centre of the top-left pixel is
`(0, 0)`, so a centred principal point is `((width - 1) / 2, (height - 1) / 2)`. The images
are ideal pinhole images: rectified, undistorted, no distortion coefficients.

The camera optical frame is x right, y down, z forward.

### Grouping

Every stream captured from the same rendered frame carries the same `seq` and
`sim_time`, and the messages of one set are sent back to back in ascending `stream_id`
order. Clients pair streams by `seq`. `seq` is a `u32` and wraps around; compare it with
wrap-aware arithmetic.

## Planned (not in v0)

- A client-to-server control message: subscribe to some streams, change resolution.
  Until then every client gets every stream.
- More formats (e.g. `MONO8` for imaging sonar, `RGBA8`).
