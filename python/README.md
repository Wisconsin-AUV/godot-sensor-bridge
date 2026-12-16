# godot-bridge-client

Python client for the Godot sensor bridge's frame stream (see `../docs/PROTOCOL.md`).
Pure Python plus numpy, no ROS.

```sh
pip install -e python/          # from the repo root
python -m godot_bridge_client   # print rates from a server on 127.0.0.1:9200
```

```python
from godot_bridge_client import BridgeClient

with BridgeClient("127.0.0.1", 9200) as client:   # background thread, reconnects
    fs = client.get(timeout=1.0)                 # newest complete set, or None
    rgb = fs.left            # HxWx3 uint8, RGB
    bgr = fs.left_bgr()      # OpenCV order
    depth = fs.depth         # HxW float32, metres along optical z; inf/<=0 = invalid
    fx, fy, cx, cy = fs.k    # left intrinsics
    fs.seq, fs.sim_time      # the stamp it was rendered from
```

`get()` never hands out a stale set: sets that arrive while you aren't calling it are
replaced by newer ones (`client.sets_dropped` counts them). Ask only for the streams you
need, e.g. `BridgeClient(streams=(StreamId.LEFT_RGB, StreamId.LEFT_DEPTH))`, and a set is
complete as soon as those arrive.

### As a frame source

A source with the `read() -> (bgr, depth) | None` and `k = (fx, fy, cx, cy)` interface
(the shape of a ZED or recorded-EXR source in a perception node):

```python
from godot_bridge_client import BridgeClient, StreamId


class SimSource:
    def __init__(self, addr: str = "127.0.0.1:9200", timeout: float = 1.0):
        host, port = addr.rsplit(":", 1)
        self.client = BridgeClient(host, int(port), streams=(StreamId.LEFT_RGB, StreamId.LEFT_DEPTH)).start()
        self.timeout = timeout
        self.k = None
        self.stamp = None                  # (seq, sim_time) of the last frame read

    def read(self):
        fs = self.client.get(timeout=self.timeout)
        if fs is None:
            return None
        self.k = fs.k
        self.stamp = (fs.seq, fs.sim_time)
        return fs.left_bgr(), fs.depth

    def close(self):
        self.client.close()
```

`FrameReader` reads raw messages from a socket you manage yourself, and
`python -m godot_bridge_client.fake_server` serves synthetic frames for testing clients
without Godot.

Tests: `pip install -e 'python/[test]' && pytest python/tests`.
