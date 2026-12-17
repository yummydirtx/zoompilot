"""Exercise the bundled V6 test patch without a CAN device or vehicle."""
import os
from pathlib import Path
from types import SimpleNamespace

import pytest

from opendbc.car.mazda import angle
from openpilot.sunnypilot.system.eps_flash import canio, patch, session, uds_flash, vbf, view


V6_SHA = "072c7b80788cf77c7c05e6187b4bbee99a916c31de3d55bbe179c4b7f94ab9a0"


def context(tmp_path, *, hardware=canio.CerealTransport.hardware, patches=None):
  if patches is None:
    patches = session.load_patches(session.PATCH_DIRS[:1])
  return session.Ctx(SimpleNamespace(sleep=None, hardware=hardware), session.Store(str(tmp_path), "SIM"), session.Status(),
                     patches, lambda mv: [], None, None, None)


def target(ctx):
  selected, why = session.usable_patch(ctx.patches, session.STOCK_SHA256, ctx.hardware)
  assert selected is not None, why
  return selected[1]


def test_bundled_patch_and_identity(tmp_path):
  v6 = target(context(tmp_path))
  assert v6["test_only"] and v6["result_sha256"] == V6_SHA
  assert (v6["build"], v6["cal_id"]) == angle.V6 == (0x14, 0x205E)
  assert v6["result_f188"] == "KSD5+3210X+C+00"
  assert all(r["result_sha256"] != V6_SHA and r["build"] != v6["build"] for r in session.load_releases())
  # First IDENT captured from the compiled hook in STANDBY at 60 km/h.
  fb = angle.AngleFeedback()
  fb.add_frame(angle.FB_SLOW_ADDR, bytes.fromhex("5000000014205e64"))
  assert fb.firmware == angle.V6 and not fb.permanent_fault


@pytest.mark.parametrize("hardware", [True, False])
def test_v6_recognized_on_device_and_in_emulator(tmp_path, monkeypatch, hardware):
  ctx = context(tmp_path, hardware=hardware)
  assert canio.CerealTransport.hardware is True
  assert target(ctx)["result_sha256"] == V6_SHA
  assert V6_SHA in session.result_shas(ctx.patches)
  ident = {"where": "app", "modified": True, "f188": "KSD5+3210X+C+00", "build": 0x14, "cal_id": 0x205E}
  monkeypatch.setattr(session, "identify", lambda *args: dict(ident))
  got = session.identify_known(ctx)
  assert got["recognized"] and got["test_only"]
  assert view.angle_line({"identity": got}) == "V6 (test only)"
  ident["cal_id"] ^= 1
  assert not session.identify_known(ctx)["recognized"]
  ctx.store.set_journal({"phase": "done", "direction": "flash", "target_sha256": V6_SHA, "target_f188": ident["f188"]})
  assert not session.identify_known(ctx)["recognized"]  # a journal cannot overrule a mismatched IDENT
  ident.pop("build")
  ident.pop("cal_id")
  assert session.identify_known(ctx)["recognized"]


def test_no_device_fallback_or_external_override(tmp_path):
  bundled = session.load_patches(session.PATCH_DIRS[:1])
  path, v6 = session.patch_by_result(bundled, V6_SHA)
  others = [(name, p) for name, p in bundled if name != path]
  others += [("external.json", v6), ("newer.json", {**v6, "build": 0x15, "test_only": False})]
  assert target(context(tmp_path, patches=bundled + others))["result_sha256"] == V6_SHA
  for change in (None, {"test_only": False}, {"build": 0x13}, {"cal_id": 0}, {"result_sha256": "00" * 32},
                 {"runs": v6["runs"][:-1]}):
    candidates = others if change is None else others + [(path, {**v6, **change})]
    ctx = context(tmp_path, patches=candidates)
    assert session.usable_patch(ctx.patches, session.STOCK_SHA256, ctx.hardware)[0] is None
    assert not any(p["test_only"] for _, p in ctx.patches)


def test_device_resume_only_for_the_original_image(tmp_path):
  ctx = context(tmp_path)
  ctx.store.add_backup({"ts": "test", "code_sha256": session.STOCK_SHA256, "code_ok": True})
  for sha, allowed in [(V6_SHA, True), ("00" * 32, False), (None, False)]:
    ctx.store.set_journal({"direction": "update", "phase": "erased", "target_sha256": sha})
    offers = session.offers({"where": "boot"}, ctx.store, ctx.patches, ctx.hardware)
    assert offers["resume"] is allowed and offers["restore"]


@pytest.fixture
def device(tmp_path):
  if not os.getenv("EPS_STOCK_IMAGE"):
    pytest.skip("set EPS_STOCK_IMAGE to a local stock backup")
  stock = Path(os.environ["EPS_STOCK_IMAGE"]).read_bytes()
  ctx = context(tmp_path)
  Path(ctx.store.dumps, "stock.bin").write_bytes(stock)
  ctx.store.add_backup({"ts": "test", "code": "stock.bin", "code_sha256": patch.sha256(stock), "code_ok": True})
  return ctx, stock


@pytest.fixture
def patched_image(device):
  ctx, stock = device
  src, img, _ = session.plan_images(ctx, "flash")
  assert src == stock and patch.sha256(img) == V6_SHA
  return img


def test_device_install_update_and_restore_plans(device, patched_image):
  ctx, stock = device
  img = patched_image
  previous = next(p for _, p in ctx.patches if (p["build"], p["cal_id"]) == angle.V5_1)
  old, updated, _ = session.plan_images(ctx, "update", previous["result_sha256"])
  assert old == patch.apply(previous, stock) and updated == img
  assert session.plan_images(ctx, "restore", V6_SHA)[:2] == (img, stock)
  driver, guard = session.drivers()
  for src, tgt in ((stock, img), (old, updated), (img, stock)):
    plan = uds_flash.Plan(vbf.build_app_vbf(src, tgt), driver, src, guard_vbf_bytes=guard)
    assert plan.tgt == tgt and len(plan.tgt_crc) == 9
    assert (plan.drv_role, plan.guard_role) == ("production", "guard")


def test_device_refuses_to_retarget_finish(device, monkeypatch):
  ctx, _ = device
  ctx.store.set_journal({"direction": "flash", "phase": "erased", "target_sha256": "00" * 32})
  monkeypatch.setattr(session, "identify", lambda ctx: {"where": "boot"})
  with pytest.raises(session.Abort, match="did not target"):
    session.run_flash(ctx, "flash", resume=True)
  assert ctx.store.journal()["phase"] == "erased"


def test_device_full_readback(device, patched_image, monkeypatch):
  ctx, _ = device
  monkeypatch.setattr(session, "identify", lambda *args: {"where": "app", "modified": True, "f188": "KSD5+3210X+C+00"})
  monkeypatch.setattr(session, "verify_image", lambda ctx, img, name: [] if img == patched_image else ["different"])
  ident = session.identify_full(ctx)
  assert ident["verified"] and ident["test_only"] and ident["result_sha256"] == V6_SHA
  assert view.angle_line({"identity": ident}) == "V6 (test only)"
  offers = session.offers(ident, ctx.store, ctx.patches, ctx.hardware)
  assert offers["restore"] and not offers["update"]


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
  assert fb.ready and fb.firmware == angle.V6 and fb.cause == angle.Cause.NONE
