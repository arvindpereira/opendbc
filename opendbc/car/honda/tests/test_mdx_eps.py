import unittest

from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.values import CAR


class TestMdxEps(unittest.TestCase):
  @staticmethod
  def interface(model, alpha=False):
    cp = CarInterface.get_params(model, {0: {}, 1: {0x1be: 3, 0x1a3: 8}, 2: {0x33da: 5}}, [], alpha, False, False)
    return CarInterface(cp.as_reader())

  @staticmethod
  def status(ci, time_ns, active):
    frame = ci.CC.packer.make_can_msg("STEER_STATUS", ci.CC.CAN.pt, {"STEER_CONTROL_ACTIVE": int(active)})
    return ci.update([(time_ns, [frame])])

  def test_feedback_uses_last_status_time(self):
    for alpha in (False, True):
      with self.subTest(alpha=alpha):
        ci = self.interface(CAR.ACURA_MDX_4G, alpha)
        initial = ci.update([])
        self.assertEqual((initial.steerControlActive, initial.steerStatusMonoTime), (False, 0))

        active = self.status(ci, 10_000_000_000, True)
        self.assertEqual((active.steerControlActive, active.steerStatusMonoTime), (True, 10_000_000_000))
        # Another CAN message must not make the previous steering feedback look fresh.
        speed = ci.CC.packer.make_can_msg("ENGINE_DATA", ci.CC.CAN.pt, {})
        held = ci.update([(10_010_000_000, [speed])])
        self.assertEqual((held.steerControlActive, held.steerStatusMonoTime), (True, 10_000_000_000))

        inactive = self.status(ci, 10_020_000_000, False)
        self.assertEqual((inactive.steerControlActive, inactive.steerStatusMonoTime), (False, 10_020_000_000))

  def test_other_mdx_uses_defaults(self):
    ci = self.interface(CAR.ACURA_MDX_4G_MMR)
    state = self.status(ci, 10_000_000_000, True)
    self.assertEqual((state.steerControlActive, state.steerStatusMonoTime), (False, 0))
