"""V6.4 steering target shaping on the isolated simulator."""
import math
from types import SimpleNamespace

import pytest
from opendbc.car import structs
from opendbc.car.mazda import angle
from opendbc.car.mazda.eps_model import UNITS_TO_COUNTS
from opendbc.car.mazda.values import CarControllerParams, MazdaFlags
from opendbc.car.vehicle_model import VehicleModel
from openpilot.cereal import custom, log
from openpilot.selfdrive.controls.lib.drive_helpers import clip_curvature
from openpilot.sunnypilot.selfdrive.controls.controls_lateral_zp import ControlsLateralZP
from openpilot.sunnypilot.selfdrive.controls.lib.angle_plan import lead_degrees


class Messages(dict):
  frame = 10

  def all_checks(self, services):
    return all(s in self for s in services)


class Planner(ControlsLateralZP):
  def __init__(self, raw=53, sign=1):
    self.CP = SimpleNamespace(brand="mazda", flags=MazdaFlags.ANGLE_EPS, steerControlType=structs.CarParams.SteerControlType.angle)
    super().__init__(self.CP)
    self.VM = VehicleModel(angle.get_safety_CP())
    self.cs = structs.CarState(canValid=True, steeringAngleDeg=76. * sign, vEgo=raw / 7.2, vEgoRaw=raw / 7.2)
    self.lp = log.VehicleParameters.new_message(valid=True, angleOffsetDeg=0.7, roll=0.02)
    sp = custom.CarStateSP.new_message()
    self.eps = sp.zoompilot.angleEps
    self.eps.firmwareBuild, self.eps.firmwareCalId = angle.V6_4
    self.eps.atLimit = True
    self.eps.speedRaw = raw
    self.eps.torqueLimit = angle.v64_angle_limit(raw) * UNITS_TO_COUNTS / CarControllerParams.STEER_MAX
    self.eps.torqueSlewQ10 = angle.V64_RL_Q10
    counts = 4 * int(sign * angle.v64_angle_limit(raw) * UNITS_TO_COUNTS / 4)
    assert -2048 <= counts <= 2044
    self.output = SimpleNamespace(torque=counts / CarControllerParams.STEER_MAX)
    self.sm = Messages(carState=self.cs, carStateSP=sp, vehicleParameters=self.lp, carOutput=SimpleNamespace(actuatorsOutput=self.output))
    self.sm.recv_frame = dict.fromkeys(self.sm, self.sm.frame)
    self.desired_curvature = self.curvature(76. * sign)

  def curvature(self, wheel):
    return -self.VM.calc_curvature(math.radians(wheel - self.lp.angleOffsetDeg), self.cs.vEgo, self.lp.roll)

  def step(self, wheel, active=True, scripted=False):
    requested = self.curvature(wheel)
    planned = self.plan_angle_request(active, scripted, requested)
    assert self.angle_plan_limited == (planned != requested)
    assert abs(planned) <= abs(requested) and planned * requested >= 0
    return math.degrees(self.VM.get_steer_from_curvature(-planned, self.cs.vEgo, self.lp.roll)) + self.lp.angleOffsetDeg


@pytest.mark.parametrize("sign", [-1, 1])
@pytest.mark.parametrize("raw", [2, 20, 23, 30, 40, 53, 60, 80, 100, 120, 160, 200, 240, 260])
def test_outward_lead_uses_eps_table_and_live_vehicle_model(raw, sign):
  p = Planner(raw, sign)
  assert p.step(142. * sign) == pytest.approx((76. + lead_degrees(raw)) * sign)
  assert p.angle_plan_limited


def test_firmware_knots_and_interpolation():
  assert lead_degrees(20) == pytest.approx(41.285, abs=0.001)
  assert lead_degrees(40) == pytest.approx(40.520, abs=0.001)
  assert lead_degrees(53) == pytest.approx(19.571, abs=0.001)
  assert lead_degrees(56) == pytest.approx(17.870, abs=0.001)
  assert lead_degrees(64) == pytest.approx(18.675, abs=0.001)
  assert lead_degrees(100) == pytest.approx(16.738, abs=0.001)
  assert lead_degrees(240) == lead_degrees(260)


@pytest.mark.parametrize("field,value", [
  ("firmwareBuild", 0x17), ("firmwareBuild", 0x18), ("firmwareCalId", 0xA730),
  ("firmwareBuild", 0x15), ("firmwareBuild", 0x16), ("firmwareCalId", 0xAB6A),
  ("firmwareBuild", 0x11), ("firmwareCalId", 0), ("speedRaw", 65535), ("speedRaw", 80),
  ("torqueLimit", 0.), ("torqueLimit", float("nan")), ("torqueSlewQ10", 5296), ("epsReason", 7),
  ("feedbackCause", "speedMismatch"), ("cause", "noTelemetry"), ("atLimit", False),
])
def test_invalid_or_unconfirmed_eps_is_transparent(field, value):
  p = Planner()
  setattr(p.eps, field, value)
  assert p.step(142.) == pytest.approx(142.)


@pytest.mark.parametrize("obj,field,value", [
  ("CP", "brand", "nissan"), ("CP", "flags", 0), ("CP", "steerControlType", structs.CarParams.SteerControlType.torque),
  ("cs", "steeringPressed", True), ("cs", "canValid", False), ("cs", "standstill", True), ("cs", "steerFaultTemporary", True),
  ("cs", "steerFaultPermanent", True), ("cs", "vEgoRaw", 12.), ("lp", "valid", False),
  ("output", "torque", 0.5), ("output", "torque", float("nan")), ("output", "torque", -0.97),
])
def test_only_matching_active_steering_near_the_limit(obj, field, value):
  p = Planner()
  setattr(getattr(p, obj), field, value)
  assert p.step(142.) == pytest.approx(142.)


@pytest.mark.parametrize("service", ["carState", "carOutput", "carStateSP"])
def test_stale_data_cancels_release(service):
  p = Planner()
  p.step(142.)
  p.sm.recv_frame[service] -= 3
  assert p.step(142.) == pytest.approx(142.)
  assert not p.angle_plan_limited


@pytest.mark.parametrize("active,scripted", [(True, True), (False, False)])
def test_scripted_or_inactive_resets(active, scripted):
  p = Planner()
  p.step(142.)
  assert p.step(142., active, scripted) == pytest.approx(142.)
  assert not p.angle_plan_limited


@pytest.mark.parametrize("sign", [-1, 1])
def test_do_not_pull_back_a_held_target_or_slow_an_unwind(sign):
  p = Planner(sign=sign)
  p.desired_curvature = p.curvature(110. * sign)
  assert p.step(142. * sign) == pytest.approx(110. * sign)
  assert p.step(99. * sign) == pytest.approx(99. * sign)
  assert p.step(80. * sign) == pytest.approx(80. * sign)
  assert p.step(-120. * sign) == pytest.approx(-120. * sign)


def test_release_catches_up_under_sender_and_curvature_limits():
  p = Planner()
  p.desired_curvature = p.curvature(100.)
  assert p.step(142.) == pytest.approx(100.)
  p.eps.atLimit = False
  for _ in range(100):
    before = p.desired_curvature
    goal = p.curvature(p.step(142.))
    assert abs(goal - before) <= abs(p.curvature(102.5) - p.curvature(100.)) + 1e-9
    p.desired_curvature, _ = clip_curvature(p.cs.vEgo, before, goal, p.lp.roll)
    if not p.angle_plan_limited:
      break
  assert not p.angle_plan_limited


def test_confirmed_limit_keeps_saturation_visible():
  from openpilot.common.realtime import DT_CTRL
  from openpilot.selfdrive.controls.lib.latcontrol_angle import LatControlAngle

  p = Planner()
  cp = angle.get_safety_CP()
  lac = LatControlAngle(cp, None, None, DT_CTRL)
  # Even if downstream rate limiting keeps the current command close to the wheel,
  # restricting the model request must count towards the existing warning timer.
  for _ in range(round(cp.steerLimitTimer / DT_CTRL) + 1):
    p.step(142.)
    _, _, state = lac.update(True, p.cs, p.VM, p.lp, False, p.curvature(76.), None, p.angle_plan_limited, 0.4)
  assert state.saturated
