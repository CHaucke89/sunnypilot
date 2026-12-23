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
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.controls.lib.latcontrol_angle import STEER_ANGLE_SATURATION_THRESHOLD
from openpilot.selfdrive.controls.lib.latcontrol_curvature import LAT_ACCEL_SATURATION_THRESHOLD
from openpilot.sunnypilot.selfdrive.controls.controlsd_ext import ControlsExt


class TestAngleSaturation(OpenpilotTestCase):
  @classmethod
  def setUpClass(cls):
    super().setUpClass()
    cls.CP = CarInterface.get_non_essential_params(CAR.KIA_EV9)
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
        assert not ControlsExt.angle_limited_by_safety(self.CP, self.VM, 10. + sign * threshold * 0.95, 10., v_ego)
        assert ControlsExt.angle_limited_by_safety(self.CP, self.VM, 10. + sign * threshold * 1.05, 10., v_ego)

  def test_low_speed_lag_not_limited(self):
    assert not ControlsExt.angle_limited_by_safety(self.CP, self.VM, 20., 12., 7.)

  def test_standstill_never_limited(self):
    assert not ControlsExt.angle_limited_by_safety(self.CP, self.VM, 90., 0., 0.)

  def test_tesla_keeps_fixed_threshold(self):
    CP = TeslaCarInterface.get_non_essential_params(TESLA_CAR.TESLA_MODEL_Y)
    VM = VehicleModel(CP)
    for v_ego in (5., 10., 20., 30.):
      for sign in (1, -1):
        assert not ControlsExt.angle_limited_by_safety(CP, VM, 10. + sign * STEER_ANGLE_SATURATION_THRESHOLD * 0.95, 10., v_ego)
        assert ControlsExt.angle_limited_by_safety(CP, VM, 10. + sign * STEER_ANGLE_SATURATION_THRESHOLD * 1.05, 10., v_ego)
