"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import math

from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CAR
from opendbc.car.tesla.interface import CarInterface as TeslaCarInterface
from opendbc.car.tesla.values import CAR as TESLA_CAR
from opendbc.car.vehicle_model import VehicleModel
from opendbc.sunnypilot.car.hyundai.lfa_alt import LFA_ALT_ANGLE_LIMITS
from opendbc.sunnypilot.car.hyundai.values import HyundaiFlagsSP
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.controls.lib.latcontrol_angle import STEER_ANGLE_SATURATION_THRESHOLD
from openpilot.selfdrive.controls.lib.latcontrol_curvature import LAT_ACCEL_SATURATION_THRESHOLD
from openpilot.sunnypilot.selfdrive.controls.controlsd_ext import ControlsExt


class TestAngleSaturation(OpenpilotTestCase):
  @classmethod
  def setUpClass(cls):
    super().setUpClass()
    cls.CP = CarInterface.get_non_essential_params(CAR.KIA_SPORTAGE_HEV_2026)
    cls.CP_SP = CarInterface.get_non_essential_params_sp(cls.CP, CAR.KIA_SPORTAGE_HEV_2026)
    cls.VM = VehicleModel(cls.CP)

  def _threshold_deg(self, v_ego):
    return math.degrees(self.VM.get_steer_from_curvature(LAT_ACCEL_SATURATION_THRESHOLD / v_ego ** 2, v_ego, 0.))

  def test_threshold_scales_with_speed(self):
    assert self._threshold_deg(10.) > 10.
    assert self._threshold_deg(30.) < 3.5

  def test_gap_around_threshold(self):
    for v_ego in (5., 10., 20., 30.):
      threshold = self._threshold_deg(v_ego)
      for sign in (1, -1):
        assert not ControlsExt.angle_limited_by_safety(self.CP, self.CP_SP, self.VM, 10. + sign * threshold * 0.95, 10., v_ego)
        assert ControlsExt.angle_limited_by_safety(self.CP, self.CP_SP, self.VM, 10. + sign * threshold * 1.05, 10., v_ego)

  def test_low_speed_lag_not_limited(self):
    assert not ControlsExt.angle_limited_by_safety(self.CP, self.CP_SP, self.VM, 20., 12., 7.)

  def test_standstill_never_limited(self):
    assert not ControlsExt.angle_limited_by_safety(self.CP, self.CP_SP, self.VM, 90., 0., 0.)

  def test_lfa_alt_max_angle_limited(self):
    CP_SP = CarInterface.get_non_essential_params_sp(self.CP, CAR.KIA_SPORTAGE_HEV_2026)
    CP_SP.flags |= HyundaiFlagsSP.CANFD_LFA_ALT_STEER.value
    max_angle = LFA_ALT_ANGLE_LIMITS.STEER_ANGLE_MAX
    v_ego = 5.1

    # Pinned at the max angle with a gap too small in lat accel to count on its own
    assert self._threshold_deg(v_ego) > 35.
    for sign in (1, -1):
      assert ControlsExt.angle_limited_by_safety(self.CP, CP_SP, self.VM, sign * (max_angle + 35.), sign * max_angle, v_ego)
      assert not ControlsExt.angle_limited_by_safety(self.CP, CP_SP, self.VM, sign * max_angle, sign * (max_angle - 35.), v_ego)
      # Other Hyundai angle cars can go past the LFA_ALT max angle
      assert not ControlsExt.angle_limited_by_safety(self.CP, self.CP_SP, self.VM, sign * (max_angle + 35.), sign * max_angle, v_ego)

  def test_tesla_keeps_fixed_threshold(self):
    CP = TeslaCarInterface.get_non_essential_params(TESLA_CAR.TESLA_MODEL_Y)
    CP_SP = TeslaCarInterface.get_non_essential_params_sp(CP, TESLA_CAR.TESLA_MODEL_Y)
    VM = VehicleModel(CP)
    for v_ego in (5., 10., 20., 30.):
      for sign in (1, -1):
        assert not ControlsExt.angle_limited_by_safety(CP, CP_SP, VM, 10. + sign * STEER_ANGLE_SATURATION_THRESHOLD * 0.95, 10., v_ego)
        assert ControlsExt.angle_limited_by_safety(CP, CP_SP, VM, 10. + sign * STEER_ANGLE_SATURATION_THRESHOLD * 1.05, 10., v_ego)
