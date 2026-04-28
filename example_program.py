import argparse
import logging
import signal
import threading

from satel import SatelEventHandler, SatelIntegraClient


class PrintEventHandler(SatelEventHandler):
    def on_connected(self) -> None:
        print("[event] connected")

    def on_zone_violation(self, idx: int, violated: bool) -> None:
        print(f"[event] zone {idx} violated={violated}")

    def on_output_state(self, idx: int, state: bool) -> None:
        print(f"[event] output {idx} state={state}")

    def on_arm_state(self, partition: int, armed: bool) -> None:
        print(f"[event] partition {partition} armed={armed}")

    def on_alarm(self, active: bool) -> None:
        print(f"[event] alarm active={active}")

    def on_temperature(self, idx: int, celsius: float) -> None:
        print(f"[event] temperature zone={idx} value={celsius:.1f} C")

    def on_zone_name(self, idx: int, name: str, partition: int) -> None:
        print(f"[event] zone-name {idx} partition={partition} name='{name}'")

    def on_temperature_name(self, idx: int, name: str) -> None:
        print(f"[event] temp-name {idx} name='{name}'")

    def on_output_name(self, idx: int, name: str, is_switch: bool, is_blind: bool) -> None:
        print(
            f"[event] output-name {idx} name='{name}' is_switch={is_switch} is_blind={is_blind}"
        )


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Satel Integra Python client example")
    parser.add_argument("--host", required=True, help="Satel ETHM host/IP")
    parser.add_argument("--port", type=int, default=7094, help="Satel ETHM port (default: 7094)")
    parser.add_argument("--code", default="", help="User code used for arm/disarm/output actions")
    parser.add_argument(
        "--poll-ms",
        type=int,
        default=1000,
        help="Poll interval in milliseconds (minimum 500)",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()

    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s %(levelname)s %(name)s: %(message)s",
    )

    stop_event = threading.Event()

    def _handle_signal(signum: int, _frame: object) -> None:
        print(f"[signal] received {signum}, stopping...")
        stop_event.set()

    signal.signal(signal.SIGINT, _handle_signal)
    signal.signal(signal.SIGTERM, _handle_signal)

    client = SatelIntegraClient(
        host=args.host,
        port=args.port,
        user_code=args.code,
        poll_interval_ms=args.poll_ms,
        event_handler=PrintEventHandler(),
    )

    try:
        client.start()
        print("Client started. Press Ctrl+C to exit.")
        while not stop_event.wait(1.0):
            pass
    finally:
        client.stop()
        print("Client stopped.")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
