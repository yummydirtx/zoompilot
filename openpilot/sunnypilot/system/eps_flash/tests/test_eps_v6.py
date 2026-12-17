"""Exercise the bundled V6 test patch without a CAN device or vehicle."""
import os
from pathlib import Path
from types import SimpleNamespace

import pytest

from opendbc.car.mazda import angle
from openpilot.sunnypilot.system.eps_flash import patch, session, view


V6_SHA = "072c7b80788cf77c7c05e6187b4bbee99a916c31de3d55bbe179c4b7f94ab9a0"


def context(tmp_path, **transport):
  return session.Ctx(SimpleNamespace(sleep=None, **transport), session.Store(str(tmp_path), "SIM"), session.Status(),
                     session.load_patches(session.PATCH_DIRS[:1]), None, None, None, None)


def target(ctx):
  selected, why = session.usable_patch(ctx.patches, session.STOCK_SHA256, ctx.hardware)
  assert selected is not None, why
  return selected[1]


def test_bundled_patch_and_identity(tmp_path):
  v6 = target(context(tmp_path, hardware=False))
  assert v6["test_only"] and v6["result_sha256"] == V6_SHA
  assert (v6["build"], v6["cal_id"]) == angle.V6 == (0x14, 0x205E)
  assert v6["result_f188"] == "KSD5+3210X+C+00"
  assert all(r["result_sha256"] != V6_SHA and r["build"] != v6["build"] for r in session.load_releases())
  # First IDENT captured from the compiled hook in STANDBY at 60 km/h.
  fb = angle.AngleFeedback()
  fb.add_frame(angle.FB_SLOW_ADDR, bytes.fromhex("5000000014205e64"))
  if os.getenv("SIMULATION") == "1":
    assert fb.firmware == angle.V6 and not fb.permanent_fault
  else:
    assert fb.firmware is None and fb.permanent_fault and fb.cause == angle.Cause.BUILD_NEW


@pytest.mark.parametrize("transport", [{}, {"hardware": True}, {"hardware": None}, {"hardware": False}])
def test_v6_only_on_simulated_transport(tmp_path, monkeypatch, transport):
  ctx = context(tmp_path, **transport)
  simulated = transport.get("hardware") is False
  p = target(ctx)
  assert (p["build"], p["cal_id"]) == (angle.V6 if simulated else angle.V5_1)
  assert p["test_only"] is simulated
  assert (V6_SHA in session.result_shas(ctx.patches)) is simulated
  ident = {"where": "app", "modified": True, "f188": "KSD5+3210X+C+00", "build": 0x14, "cal_id": 0x205E}
  monkeypatch.setattr(session, "identify", lambda *args: dict(ident))
  got = session.identify_known(ctx)
  assert got["recognized"] is simulated
  if simulated:
    assert view.angle_line({"identity": got}) == "V6 (test only)"
  ident["cal_id"] ^= 1
  assert not session.identify_known(ctx)["recognized"]
  ctx.store.set_journal({"phase": "done", "direction": "flash", "target_sha256": V6_SHA, "target_f188": ident["f188"]})
  assert not session.identify_known(ctx)["recognized"]  # a journal cannot overrule a mismatched IDENT
  ident.pop("build")
  ident.pop("cal_id")
  assert session.identify_known(ctx)["recognized"] is simulated


@pytest.fixture
def patched_image(tmp_path):
  if not os.getenv("EPS_STOCK_IMAGE"):
    pytest.skip("set EPS_STOCK_IMAGE to a local stock backup")
  stock = Path(os.environ["EPS_STOCK_IMAGE"]).read_bytes()
  ctx = context(tmp_path, hardware=False)
  Path(ctx.store.dumps, "stock.bin").write_bytes(stock)
  ctx.store.add_backup({"ts": "test", "code": "stock.bin", "code_sha256": patch.sha256(stock), "code_ok": True})
  src, img, _ = session.plan_images(ctx, "flash")
  assert src == stock and patch.sha256(img) == V6_SHA
  previous = target(context(tmp_path, hardware=True))
  old, updated, _ = session.plan_images(ctx, "update", previous["result_sha256"])
  assert old == patch.apply(previous, stock) and updated == img
  assert session.plan_images(ctx, "restore", V6_SHA)[:2] == (img, stock)
  return img


def test_rebuild_v6_from_stock(patched_image):
  assert patch.sha256(patched_image) == V6_SHA


def test_compiled_v6_telemetry(patched_image, monkeypatch):
  if not (os.getenv("EPS_SPEC_DIR") and os.getenv("SH2A_EMU")):
    pytest.skip("set EPS_SPEC_DIR and SH2A_EMU to run the compiled hook")
  monkeypatch.syspath_prepend(str(Path(os.environ["EPS_SPEC_DIR"]).resolve().parent / "firmware" / "emu"))
  from v6_transition import C, Hook, STANDBY
  hook = Hook(patched_image, speed=120, slot=0)
  fb = angle.AngleFeedback()
  addrs = {C.TX_HANDLE_FAST: angle.FB_FAST_ADDR, C.TX_HANDLE_SLOW: angle.FB_SLOW_ADDR}
  for tick in range(1, 43):
    hook.tick(STANDBY)
    now = tick * 4_000_000
    for handle, data, ok, _ in hook.em.tx_calls:
      assert ok
      fb.add_frame(addrs[handle], data, now)
    hook.em.tx_calls.clear()
    fb.update(now, speed_kph=60.)
  assert fb.bad_frames == 0 and fb.speed["speed_used_kph"] == 60.
  if os.getenv("SIMULATION") == "1":
    assert fb.ready and fb.firmware == angle.V6 and fb.cause == angle.Cause.NONE
  else:
    assert not fb.ready and fb.permanent_fault and fb.cause == angle.Cause.BUILD_NEW
