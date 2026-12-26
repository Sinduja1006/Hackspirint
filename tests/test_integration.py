import hashlib

import pytest

from config import ROOT
from integration.cyberwave_adapter import TWIN_ID, CyberwaveAdapter


class FakeRover:
    def __init__(self):
        self.calls = []
        self.locomotion = self

    def __getattr__(self, name):
        return lambda *a, **k: self.calls.append(name)


class FakeClient:
    def __init__(self):
        self.rover, self.seen = FakeRover(), {}

    def affect(self, mode):
        self.seen["mode"] = mode

    def twin(self, **kwargs):
        self.seen.update(kwargs)
        return self.rover


def test_cyberwave_adapter_with_fake_client(record):
    client = FakeClient()
    a = CyberwaveAdapter(client=client, dry_run=False)
    a.forward(9)
    a.stop()
    for mode in ("simulation", "live"):
        with pytest.raises(ValueError):
            CyberwaveAdapter(mode=mode)
    record("FAKE client only, not the real service", "playground, existing twin, speed capped; paid/live refused",
           f"{client.seen['mode']}, calls {client.rover.calls}, speed sent {a.log[0][1]}")
    assert client.seen == {"mode": "playground", "twin_id": TWIN_ID} and a.log[0][1] == 0.3


def test_original_export_unchanged(record):
    bad, total = [], 0
    for line in (ROOT / "simulation" / "ORIGINAL_SHA256SUMS").read_text().splitlines():
        digest, name = line.split()
        total += 1
        data = (ROOT / "simulation" / "cyberwave_export" / name).read_bytes()
        if hashlib.sha256(data).hexdigest() != digest:
            bad.append(name)
    record("Checksums taken from the uploaded ZIP", "all files identical", f"{total} files, {len(bad)} changed")
    assert total == 11 and not bad
