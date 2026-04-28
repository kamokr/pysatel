# Satel Integra Python Client

Python client for Satel Integra alarm panels over ETHM TCP protocol.

## What is included

- `satel.py`: Core client implementation (`SatelIntegraClient`) with:
  - protocol framing and CRC handling
  - polling worker thread
  - partition arm/disarm
  - output switching
  - callback-based event delivery via `SatelEventHandler`
- `example_program.py`: Runnable example that implements a simple event handler and prints all events.

## Requirements

- Python 3.10+
- Network access to your Satel ETHM module

## Quick start

Run the example:

```powershell
c:/Users/kamok/Desktop/pysatel/.venv/Scripts/python.exe example_program.py --host 192.168.1.50 --port 7094 --code 1234 --poll-ms 1000
```

Or with generic Python:

```bash
python example_program.py --host 192.168.1.50 --port 7094 --code 1234 --poll-ms 1000
```

Arguments:

- `--host`: ETHM IP/hostname (required)
- `--port`: ETHM port (default: `7094`)
- `--code`: User code for arm/disarm/output commands
- `--poll-ms`: Poll interval in ms (minimum internally clamped to `500`)

## Enable raw protocol debug logs

Raw bytes sent and received are logged at `DEBUG` level in `send_command`:

- `TX cmd`
- `TX frame`
- `RX frame`
- `RX payload`

To enable:

```python
import logging

logging.basicConfig(
    level=logging.DEBUG,
    format="%(asctime)s %(levelname)s %(name)s: %(message)s",
)
```

## Minimal integration example

```python
import logging
from satel import SatelEventHandler, SatelIntegraClient


class MyHandler(SatelEventHandler):
    def on_connected(self) -> None:
        print("connected")

    def on_zone_violation(self, idx: int, violated: bool) -> None:
        print("zone", idx, violated)

    def on_output_state(self, idx: int, state: bool) -> None:
        pass

    def on_arm_state(self, partition: int, armed: bool) -> None:
        pass

    def on_alarm(self, active: bool) -> None:
        pass

    def on_temperature(self, idx: int, celsius: float) -> None:
        pass

    def on_zone_name(self, idx: int, name: str, partition: int) -> None:
        pass

    def on_temperature_name(self, idx: int, name: str) -> None:
        pass

    def on_output_name(self, idx: int, name: str, is_switch: bool, is_blind: bool) -> None:
        pass


logging.basicConfig(level=logging.INFO)

client = SatelIntegraClient(
    host="192.168.1.50",
    port=7094,
    user_code="1234",
    poll_interval_ms=1000,
    event_handler=MyHandler(),
)

client.start()
# ... run your app ...
client.stop()
```

## Notes

- If `user_code` is empty, read-only polling works, but arm/disarm/switch actions will fail.
- For production use, implement reconnection/health monitoring around `last_heartbeat` and your logger output.
