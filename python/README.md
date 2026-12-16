# godot-bridge-client

Python client for the frame stream. numpy only.

```sh
pip install -e python/
python -m godot_bridge_client   # print rates from 127.0.0.1:9200
```

```python
from godot_bridge_client import BridgeClient

with BridgeClient("127.0.0.1", 9200) as client:
    fs = client.get(timeout=1.0)
    fs.left, fs.right, fs.depth, fs.k, fs.seq, fs.sim_time
```

`python -m godot_bridge_client.fake_server` serves fake frames for testing without Godot.
