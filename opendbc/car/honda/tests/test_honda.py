import unittest

import numpy as np

from opendbc.car.honda.carcontroller import compute_nidec_alt_pcm_gas
from opendbc.car.honda.values import CAR, CarControllerParams, HondaFlags


class TestHondaFingerprint(unittest.TestCase):
  def test_tja_bosch_only(self):
    for car_model in CAR:
      if car_model.config.flags & HondaFlags.BOSCH_TJA_CONTROL:
        assert car_model.config.flags & HondaFlags.BOSCH, "Nidec car found with TJA control"


class TestNidecAltPcmGas(unittest.TestCase):
  def setUp(self):
    self.params = CarControllerParams

  def test_table(self):
    assert len(self.params.NIDEC_ALT_GAS_BP) == len(self.params.NIDEC_ALT_GAS_V)
    assert list(self.params.NIDEC_ALT_GAS_BP) == sorted(self.params.NIDEC_ALT_GAS_BP)
    assert list(self.params.NIDEC_ALT_GAS_V) == sorted(self.params.NIDEC_ALT_GAS_V)
    assert self.params.NIDEC_ALT_GAS_V[-1] == self.params.NIDEC_GAS_MAX

  def test_range_even_monotonic(self):
    prev = 0
    for accel in np.arange(self.params.NIDEC_ACCEL_MIN, self.params.NIDEC_ACCEL_MAX + 0.01, 0.01):
      gas = compute_nidec_alt_pcm_gas(float(accel), self.params)
      assert isinstance(gas, int)
      assert gas % 2 == 0
      assert self.params.NIDEC_ALT_GAS_V[0] <= gas <= self.params.NIDEC_GAS_MAX
      assert gas >= prev
      prev = gas

  def test_points(self):
    # holding speed or slowing: stock like low limit
    assert compute_nidec_alt_pcm_gas(-1.0, self.params) == 46
    assert compute_nidec_alt_pcm_gas(0.0, self.params) == 46
    assert compute_nidec_alt_pcm_gas(0.2, self.params) == 80
    # real acceleration: no limit, same as before
    assert compute_nidec_alt_pcm_gas(0.4, self.params) == 198
    assert compute_nidec_alt_pcm_gas(1.6, self.params) == 198
