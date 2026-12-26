"""Optional bridge to Cyberwave, kept separate from the local controller.

Uses only calls read in the official SDK source (commit 14f6d5e): Cyberwave(), affect(),
twin(twin_id=...), move_forward/move_backward/turn_left/turn_right, locomotion.stop().
NOT TESTED against a real Cyberwave account. Only the free "playground" mode is allowed.

  python -m integration.cyberwave_adapter            # dry run, sends nothing
  python -m integration.cyberwave_adapter --send     # needs CYBERWAVE_API_KEY
"""
import argparse
import os

TWIN_ID = "7349844d-b6cc-4d26-943f-dddd8ed54842"         # your existing rover (from the manifest)
ENVIRONMENT_ID = "53d92fa7-e155-48e3-a1d6-37702a5f1dfd"  # your environment (from the manifest)


class CyberwaveAdapter:
    MAX_SPEED, MAX_TURN = 0.3, 0.5  # m/s, rad/s

    def __init__(self, client=None, dry_run=True, mode="playground"):
        if mode != "playground":
            raise ValueError("Only 'playground' is allowed: 'simulation' is billed and 'live' moves hardware.")
        self.dry_run, self.log, self.rover = dry_run, [], None
        if dry_run:
            return
        if client is None:
            if not os.environ.get("CYBERWAVE_API_KEY"):
                raise RuntimeError("Set the CYBERWAVE_API_KEY environment variable first.")
            from cyberwave import Cyberwave  # optional dependency
            client = Cyberwave(environment_id=ENVIRONMENT_ID)
        client.affect(mode)
        # twin_id fetches the existing rover instead of creating another one.
        self.rover = client.twin(twin_id=TWIN_ID)

    def _call(self, name, value, duration):
        self.log.append((name, value, duration))
        if self.dry_run:
            print(f"[dry run] {name}({value}, duration={duration})")
        else:
            getattr(self.rover, name)(value, duration=duration)

    # The first argument is a SPEED (m/s or rad/s), not a distance or angle.
    def forward(self, speed=0.3, duration=1.0):
        self._call("move_forward", min(abs(speed), self.MAX_SPEED), duration)

    def backward(self, speed=0.3, duration=1.0):
        self._call("move_backward", min(abs(speed), self.MAX_SPEED), duration)

    def turn_left(self, rate=0.5, duration=1.0):
        self._call("turn_left", min(abs(rate), self.MAX_TURN), duration)

    def turn_right(self, rate=0.5, duration=1.0):
        self._call("turn_right", min(abs(rate), self.MAX_TURN), duration)

    def stop(self):
        self.log.append(("stop", 0, 0))
        if self.dry_run:
            print("[dry run] stop()")
        else:
            self.rover.locomotion.stop()


def main():
    parser = argparse.ArgumentParser(description="Short movement check in Cyberwave playground")
    parser.add_argument("--send", action="store_true", help="really send commands")
    adapter = CyberwaveAdapter(dry_run=not parser.parse_args().send)
    try:
        adapter.forward()
        adapter.turn_left()
        adapter.backward()
    finally:
        adapter.stop()


if __name__ == "__main__":
    main()
