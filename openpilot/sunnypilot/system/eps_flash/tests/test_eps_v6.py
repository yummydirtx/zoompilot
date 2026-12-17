"""Exercise the bundled V6.4 test patch without a CAN device or vehicle."""
import os
from pathlib import Path
from types import SimpleNamespace

import pytest

from opendbc.car.mazda import angle
from openpilot.sunnypilot.system.eps_flash import canio, patch, session, uds_flash, vbf, view


V64_SHA = "788e731dc56a1b59122d8b88b6a55da27113c662f63e7a8b8d7910e3d19965e3"
V62_SHA = "0db6be0b4e76d994f7839d4ff1407492631f81501948286e22d9d4185be39b3e"
V61_SHA = "accdc14316a9092144026828c7dc4a6f453abd6a82129e3f046c078075fa58a7"
V61_OLD_SHA = "08b0206f9ce1022138ea7f0b5b20c75c78d44eb1cf8bdceb9c3ad9ecdd7f72b7"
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
  v64 = target(context(tmp_path))
  assert v64["test_only"] and v64["result_sha256"] == V64_SHA
  assert (v64["build"], v64["cal_id"]) == angle.V6_4 == (0x19, 0x0DB3)
  assert all(p.get("build") != 0x18 for _, p in context(tmp_path).patches)
  assert v64["result_f188"] == "KSD5+3210X+C+00"
  assert all(r["result_sha256"] != V64_SHA and r["build"] != v64["build"] for r in session.load_releases())
  # First IDENT captured from the compiled hook in STANDBY at 60 km/h.
  fb = angle.AngleFeedback()
  fb.add_frame(angle.FB_SLOW_ADDR, bytes.fromhex("50000000190db31d"))
  assert fb.firmware == angle.V6_4 and not fb.permanent_fault


@pytest.mark.parametrize("hardware", [True, False])
def test_v64_recognized_on_device_and_in_emulator(tmp_path, monkeypatch, hardware):
  ctx = context(tmp_path, hardware=hardware)
  assert canio.CerealTransport.hardware is True
  assert target(ctx)["result_sha256"] == V64_SHA
  assert V64_SHA in session.result_shas(ctx.patches)
  ident = {"where": "app", "modified": True, "f188": "KSD5+3210X+C+00", "build": 0x19, "cal_id": 0x0DB3}
  monkeypatch.setattr(session, "identify", lambda *args: dict(ident))
  got = session.identify_known(ctx)
  assert got["recognized"] and got["test_only"]
  assert view.angle_line({"identity": got}) == "V6.4 (test only)"
  ident["cal_id"] ^= 1
  assert not session.identify_known(ctx)["recognized"]
  ctx.store.set_journal({"phase": "done", "direction": "flash", "target_sha256": V64_SHA, "target_f188": ident["f188"]})
  assert not session.identify_known(ctx)["recognized"]  # a journal cannot overrule a mismatched IDENT
  ident.pop("build")
  ident.pop("cal_id")
  assert session.identify_known(ctx)["recognized"]


@pytest.mark.parametrize("source,sha,label", [(angle.V6, V6_SHA, "V6"), (angle.V6_1_OLD, V61_OLD_SHA, "V6.1"),
                                              (angle.V6_1, V61_SHA, "V6.1 fix"), (angle.V6_2, V62_SHA, "V6.2")])
def test_old_v6_is_an_update_source(tmp_path, monkeypatch, source, sha, label):
  ctx = context(tmp_path)
  ctx.store.add_backup({"ts": "test", "code_sha256": session.STOCK_SHA256, "code_ok": True})
  ident = {"where": "app", "modified": True, "f188": "KSD5+3210X+C+00"}
  ctx.store.set_journal({"phase": "done", "direction": "flash", "target_sha256": sha, "target_f188": ident["f188"]})
  monkeypatch.setattr(session, "identify", lambda *args: dict(ident))
  for by in ("journal", "ident"):
    if by == "ident":
      ident.update(build=source[0], cal_id=source[1])
    got = session.identify_known(ctx)
    assert got["recognized_by"] == by and got["result_sha256"] == sha
    offers = session.offers(got, ctx.store, ctx.patches, ctx.hardware)
    assert offers["update"] and offers["restore"] and offers["patch"]["result_sha256"] == V64_SHA
    assert view.angle_line({"identity": got, "offers": offers}) == f"{label} to V6.4 (test)"


def test_no_device_fallback_or_external_override(tmp_path):
  bundled = session.load_patches(session.PATCH_DIRS[:1])
  path, v64 = session.patch_by_result(bundled, V64_SHA)
  others = [(name, p) for name, p in bundled if name != path]
  others += [("external.json", v64), ("newer.json", {**v64, "build": 0x1A, "test_only": False})]
  assert target(context(tmp_path, patches=bundled + others))["result_sha256"] == V64_SHA
  for change in (None, {"test_only": False}, {"build": 0x13}, {"cal_id": 0}, {"result_sha256": "00" * 32},
                 {"runs": v64["runs"][:-1]}):
    candidates = others if change is None else others + [(path, {**v64, **change})]
    ctx = context(tmp_path, patches=candidates)
    assert session.usable_patch(ctx.patches, session.STOCK_SHA256, ctx.hardware)[0] is None
    assert {p["result_sha256"] for _, p in ctx.patches if p["test_only"]} == {V6_SHA, V61_OLD_SHA, V61_SHA, V62_SHA}


def test_device_resume_only_for_the_original_image(tmp_path):
  ctx = context(tmp_path)
  ctx.store.add_backup({"ts": "test", "code_sha256": session.STOCK_SHA256, "code_ok": True})
  for sha, allowed in [(V64_SHA, True), (V62_SHA, False), (V61_SHA, False), (V61_OLD_SHA, False), (V6_SHA, False), ("00" * 32, False), (None, False)]:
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
  assert src == stock and patch.sha256(img) == V64_SHA
  return img


@pytest.mark.parametrize("source", [angle.V5_1, angle.V6, angle.V6_1_OLD, angle.V6_1, angle.V6_2])
def test_device_install_update_and_restore_plans(device, patched_image, source):
  ctx, stock = device
  img = patched_image
  previous = next(p for _, p in ctx.patches if (p["build"], p["cal_id"]) == source)
  old, updated, _ = session.plan_images(ctx, "update", previous["result_sha256"])
  assert old == patch.apply(previous, stock) and updated == img
  assert session.plan_images(ctx, "restore", V64_SHA)[:2] == (img, stock)
  driver, guard = session.drivers()
  assert session.plan_images(ctx, "restore", previous["result_sha256"])[:2] == (old, stock)
  with pytest.raises(session.Abort, match="restore source"):
    session.plan_images(ctx, "restore", "ff" * 32)
  install_blocks = [0x10000, 0x30000, 0x40000, 0x50000]
  old_blocks = install_blocks if source in (angle.V6_1_OLD, angle.V6_1, angle.V6_2) else [0x30000, 0x40000, 0x50000]
  for src, tgt, blocks in ((stock, img, install_blocks), (old, updated, [0x10000, 0x40000, 0x50000]),
                           (img, stock, install_blocks), (old, stock, old_blocks)):
    erase, write = vbf.plan(src, tgt)
    assert erase[0] == write[-1] == vbf.GUARD and [a for a, _ in write] == blocks
    plan = uds_flash.Plan(vbf.build_app_vbf(src, tgt), driver, src, guard_vbf_bytes=guard)
    assert plan.tgt == tgt and len(plan.tgt_crc) == 9
    assert (plan.drv_role, plan.guard_role) == ("production", "guard")


@pytest.mark.parametrize("direction,src,tgt,expected", [
  ("restore", V61_SHA, session.STOCK_SHA256, V61_SHA), ("update", V61_SHA, V64_SHA, V64_SHA),
  ("restore", V62_SHA, session.STOCK_SHA256, V62_SHA), ("update", V62_SHA, V64_SHA, V64_SHA),
  ("restore", V64_SHA, session.STOCK_SHA256, V64_SHA), ("restore", V6_SHA, session.STOCK_SHA256, V6_SHA),
  ("restore", V61_OLD_SHA, session.STOCK_SHA256, V61_OLD_SHA), ("update", V61_OLD_SHA, V64_SHA, V64_SHA),
  ("update", V6_SHA, V64_SHA, V64_SHA), ("flash", session.STOCK_SHA256, V64_SHA, V64_SHA),
])
def test_recover_original_blocks(device, monkeypatch, direction, src, tgt, expected):
  ctx, _ = device
  ctx.store.set_journal({"phase": "erased", "direction": direction, "source_sha256": src, "target_sha256": tgt})
  monkeypatch.setattr(session, "identify", lambda ctx: {"where": "boot"})
  # Stop at the plan, before opening a transport or writing a new journal.
  def check_plan(before, after):
    assert patch.sha256(before) == expected and patch.sha256(after) == session.STOCK_SHA256
    raise session.Abort("plan checked")
  monkeypatch.setattr(vbf, "build_app_vbf", check_plan)
  with pytest.raises(session.Abort, match="plan checked"):
    session.run_flash(ctx, "restore", resume=True)


@pytest.mark.parametrize("target,erased,changed,allowed", [
  (V61_OLD_SHA, 0x10000, 0x10000, True), (V61_OLD_SHA, 0x40000, 0x10000, False),
  (V61_SHA, 0x10000, 0x10000, True), (V61_SHA, 0x40000, 0x10000, False),
  (V62_SHA, 0x10000, 0x10000, True), (V62_SHA, 0x40000, 0x10000, False),
  (V64_SHA, 0x10000, 0x10000, True), (V64_SHA, 0x40000, 0x10000, False),
  (V6_SHA, 0x10000, 0x10000, False), (V64_SHA, 0x20000, 0x20000, False),
])
def test_repair_monitor_requires_monitor_patch_and_recorded_erase(device, monkeypatch, target, erased, changed, allowed):
  ctx, _ = device
  ctx.store.set_journal({"direction": "flash", "target_sha256": target, "erased_blocks": [hex(erased)]})
  monkeypatch.setattr(session, "identify", lambda ctx: {"where": "boot"})
  monkeypatch.setattr(session, "crc_entries", lambda *_: {e: (int(e[0] == changed), 0) for e in vbf.MEM_TABLE})

  def check_plan(before, after, blocks):
    assert before == after and blocks == [changed]
    raise session.Abort("plan checked")
  monkeypatch.setattr(vbf, "build_app_vbf", check_plan)
  with pytest.raises(session.Abort, match="plan checked" if allowed else "no image can be completed"):
    session.repair_changed(ctx)


def test_install_progress_tracks_four_blocks(device, patched_image):
  ctx, stock = device
  driver, guard = session.drivers()
  plan = uds_flash.Plan(vbf.build_app_vbf(stock, patched_image), driver, stock, guard_vbf_bytes=guard)
  progress = session._on_event(ctx, {}, "flash")
  progress.planned(plan)
  for block, _ in plan.erase:
    progress("erase", block=block)
    progress("erased", block=block)
  assert ctx.status.snapshot()["plain"][-1] == "Erasing part 4 of 4."
  for block, _ in vbf.plan(stock, patched_image)[1]:
    progress("download", block=block, done=1, total=1)
    progress("crc", block=block, got=1, want=1)
  assert ctx.status.snapshot()["plain"][-1] == "Part 4 of 4 written and checked."


def test_device_refuses_to_retarget_finish(device, monkeypatch):
  ctx, _ = device
  ctx.store.set_journal({"direction": "flash", "phase": "erased", "target_sha256": "00" * 32})
  monkeypatch.setattr(session, "identify", lambda ctx: {"where": "boot"})
  with pytest.raises(session.Abort, match="did not target"):
    session.run_flash(ctx, "flash", resume=True)
  assert ctx.store.journal()["phase"] == "erased"


@pytest.mark.parametrize("installed,stale", [
  (V61_OLD_SHA, V61_SHA), (V61_SHA, V61_OLD_SHA), (V61_OLD_SHA, V64_SHA), (V64_SHA, V61_OLD_SHA),
  (V61_SHA, V64_SHA), (V64_SHA, V61_SHA), (V62_SHA, V64_SHA), (V64_SHA, V62_SHA),
])
def test_device_full_readback(device, monkeypatch, installed, stale):
  ctx, stock = device
  # These builds share F188 and the V6.1 builds also share a calibration. Prefer the nine actual CRCs to a stale journal.
  ctx.store.set_journal({"phase": "done", "direction": "update", "target_sha256": stale})
  monkeypatch.setattr(session, "identify", lambda *args: {"where": "app", "modified": True, "f188": "KSD5+3210X+C+00"})

  def crcs(img):
    vbf.use_image(img)
    return {e: vbf.crc16(vbf.to_file_form(e[0], img[e[0]:e[1]])) for e in vbf.MEM_TABLE}

  actual = crcs(patch.apply(session.patch_by_result(ctx.patches, installed)[1], stock))
  assert len(actual) == 9
  monkeypatch.setattr(session, "crc_entries", lambda ctx, img: {e: (actual[e], crc) for e, crc in crcs(img).items()})
  ident = session.identify_full(ctx)
  assert ident["verified"] and ident["test_only"] and ident["result_sha256"] == installed
  offers = session.offers(ident, ctx.store, ctx.patches, ctx.hardware)
  assert offers["restore"] and offers["update"] == (installed != V64_SHA)


@pytest.mark.parametrize("raw,limit", [(20, 2832), (22, 2832), (40, 2832), (50, 2743), (60, 2654), (80, 1517), (100, 948), (120, 948)])
def test_compiled_v64_telemetry(patched_image, monkeypatch, raw, limit):
  if not (os.getenv("EPS_SPEC_DIR") and os.getenv("SH2A_EMU")):
    pytest.skip("set EPS_SPEC_DIR and SH2A_EMU to run the compiled hook")
  monkeypatch.syspath_prepend(str(Path(os.environ["EPS_SPEC_DIR"]).resolve().parent / "firmware" / "emu"))
  from v6_transition import C, DRIVE, Hook, STANDBY
  hook = Hook(patched_image, speed=raw, slot=0)
  fb = angle.AngleFeedback()
  addrs = {C.TX_HANDLE_FAST: angle.FB_FAST_ADDR, C.TX_HANDLE_SLOW: angle.FB_SLOW_ADDR}
  for tick in range(1, 63):
    _, ceiling, _ = hook.tick(STANDBY if tick <= 42 else DRIVE)
    now = tick * 4_000_000
    for handle, data, ok, _ in hook.em.tx_calls:
      assert ok
      fb.add_frame(addrs[handle], data, now)
    hook.em.tx_calls.clear()
    fb.update(now, speed_kph=raw / 2)
    if tick == 42:
      assert fb.ready and fb.active_torque_limits is None
  assert fb.bad_frames == 0 and fb.speed["speed_used_kph"] == raw / 2
  assert fb.ready and fb.firmware == angle.V6_4 and fb.cause == angle.Cause.NONE
  assert ceiling == limit and hook.ref.st("rl_slot") == 19
  assert fb.active_torque_limits == pytest.approx((limit * (0x1718 * 4 / 32768) / 1200, 6620))
