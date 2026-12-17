"""
This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Limit excess steering reference lead on the Mazda V6.4 simulator when the EPS runs out of authority.
"""
import math

from opendbc.car import structs
from opendbc.car.mazda import angle
from opendbc.car.mazda.eps_model import UNITS_TO_COUNTS
from opendbc.car.mazda.values import CarControllerParams, MazdaFlags
from opendbc.car.vehicle_model import VehicleModel
from openpilot.cereal import custom
import openpilot.cereal.messaging as messaging
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_CTRL

# eps-cfw 0f9b8e3, cal_target_r9b (0x19, 0x0DB3). The two cascaded proportional gains
# have their own knots. The output ceiling comes from the pinned opendbc table.
_FIRMWARE = (0x19, 0x0DB3)
_SPEED_RAW = (0, 40, 80, 120, 160, 240)  # 0.5 km/h
_KPO = (171080, 177660, 42112, 29610, 38164, 49350)
_KPI = (11306, 11306, 56530, 113060, 113060, 113060)
_I_MAX = (13107200, 13107200, 90374144, 56492032, 56492032, 56492032)
_Q16 = 1 << 16
_ANGLE_UNITS_PER_DEG = 160
_FAST_SERVICES = ['carState', 'carStateSP', 'carOutput']
_SERVICES = [*_FAST_SERVICES, 'vehicleParameters']
_NO_CAUSE = custom.CarStateZP.AngleEps.Cause.none


def _gain(table: tuple[int, ...], speed_raw: int) -> float:
  # Firmware interp() floors the reciprocal and truncates signed products toward zero.
  for i, hi in enumerate(_SPEED_RAW[1:]):
    if speed_raw < hi:
      lo = _SPEED_RAW[i]
      frac = (speed_raw - lo) * (_Q16 // (hi - lo))
      return (table[i] + int((table[i + 1] - table[i]) * frac / _Q16)) / _Q16
  return table[-1] / _Q16


def lead_degrees(speed_raw: int) -> float:
  """Stationary P-only error budget with room for the largest opposing integral term.

  At rest the linear part of stage_loop asks for Kpi * Kpo * error. The real loop also
  shapes the reference, caps rate, adds feed-forward and handles stalls. This is a soft
  planning bound during measured saturation, never a conversion from torque to wheel angle.
  """
  # V6.3 high-gain runs exceeded the acceleration benchmark at 28-35 km/h.
  # Use the extra lead through 20 km/h and blend back to V6.2 by 28 km/h.
  previous = angle.v62_angle_limit(speed_raw)
  fraction = min(1., max(0., (56 - speed_raw) / 16.))
  ceiling = previous + fraction * (angle.v64_angle_limit(speed_raw) - previous)
  reserve = min(ceiling, _gain(_I_MAX, speed_raw))
  return (ceiling + reserve) / (_gain(_KPO, speed_raw) * _gain(_KPI, speed_raw) * _ANGLE_UNITS_PER_DEG)


def angle_plan_curvature(cp: structs.CarParams, sm: messaging.SubMaster, vm: VehicleModel, requested: float,
                         previous: float, was_limited: bool) -> float:
  """Trim only an outward model request. The normal lane-change and curvature limits run afterwards."""
  if (cp.brand != 'mazda' or cp.steerControlType != structs.CarParams.SteerControlType.angle or
      not cp.flags & MazdaFlags.ANGLE_EPS or not math.isfinite(requested)):
    return requested

  eps = sm['carStateSP'].zoompilot.angleEps
  if ((not eps.atLimit and not was_limited) or (eps.firmwareBuild, eps.firmwareCalId) != _FIRMWARE or
      angle.V6_4 != _FIRMWARE or eps.epsReason != angle.Reason.STEERING or
      eps.cause.raw != _NO_CAUSE or eps.feedbackCause.raw != _NO_CAUSE or
      eps.torqueSlewQ10 != angle.V64_RL_Q10):
    return requested

  # Require recent 100 Hz samples even when replay relaxes SubMaster liveness.
  if not sm.all_checks(_SERVICES) or any(sm.frame - sm.recv_frame[s] > 2 for s in _FAST_SERVICES):
    return requested
  cs, lp = sm['carState'], sm['vehicleParameters']
  raw = eps.speedRaw
  if (cs.steeringPressed or cs.standstill or not cs.canValid or cs.steerFaultTemporary or cs.steerFaultPermanent or
      not lp.valid or raw > 1023 or not 0 < cs.vEgo < math.inf or
      not abs(cs.vEgoRaw * CV.MS_TO_KPH - raw * 0.5) <= angle.SPEED_MISMATCH_KPH):
    return requested

  # carOutput.torque is LKAS_EFFECTIVE on this path. A demand flag alone can also mean
  # stall compensation or slew. Require delivered output within one 12 ms report of the rail.
  ceiling = angle.v64_angle_limit(raw) * UNITS_TO_COUNTS
  delivered = sm['carOutput'].actuatorsOutput.torque * CarControllerParams.STEER_MAX
  tolerance = 3 * eps.torqueSlewQ10 / 1024 * UNITS_TO_COUNTS + 4  # three EPS ticks plus one CAN count step
  if not math.isclose(eps.torqueLimit * CarControllerParams.STEER_MAX, ceiling, abs_tol=0.001) or not math.isfinite(delivered):
    return requested
  at_ceiling = eps.atLimit and abs(abs(delivered) - ceiling) <= tolerance
  if not at_ceiling and not was_limited:
    return requested

  wheel = cs.steeringAngleDeg
  direction = math.copysign(1., wheel)
  target = math.degrees(vm.get_steer_from_curvature(-requested, cs.vEgo, lp.roll)) + lp.angleOffsetDeg
  if not (wheel * delivered > 0 and (target - wheel) * direction > 0):
    return requested

  # Stop building excess lead without commanding an unwind. Pulling the target back
  # at a stall would also reverse the EPS rate feed-forward. On release, let the plan
  # grow at most one sender step per frame until it catches up with the model.
  last = math.degrees(vm.get_steer_from_curvature(-previous, cs.vEgo, lp.roll)) + lp.angleOffsetDeg
  step = angle.MAX_ANGLE_RATE_DEG_S * DT_CTRL
  bound = abs(wheel) + lead_degrees(raw) if at_ceiling else abs(target)
  bound = max(bound, direction * last)
  if was_limited and last * direction > 0:
    bound = min(bound, direction * last + step)
  if not abs(wheel) < bound < abs(target):
    return requested
  bounded = direction * bound
  result = -vm.calc_curvature(math.radians(bounded - lp.angleOffsetDeg), cs.vEgo, lp.roll)
  # Bank and offset can move the curvature zero. Never add curvature or change its sign.
  return result if result * requested > 0 and abs(result) < abs(requested) else requested
