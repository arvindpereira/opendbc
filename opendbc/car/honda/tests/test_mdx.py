import unittest

from opendbc.car import structs
from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.values import CAR, CruiseButtons


def interface(alpha):
  cp = CarInterface.get_params(CAR.ACURA_MDX_4G, {0: {}, 1: {0x1be: 3, 0x1a3: 8}, 2: {0x33da: 5}}, [], alpha, False, False)
  ci = CarInterface(cp.as_reader())
  ci.update([])  # Initialize Honda HUD state before applying the synthetic control inputs.
  ci.CS.out = structs.CarState(canValid=True, vEgo=10.)
  return ci


def command(alpha):
  cc = structs.CarControl(enabled=True, latActive=True, longActive=alpha)
  cc.actuators.torque = .5
  cc.actuators.accel = 1. if alpha else 0.
  return cc


def signals(ci, cc):
  _, packets = ci.apply(cc.as_reader(), ci.CC.frame * 10_000_000)
  dbc = ci.CC.packer.dbc
  return {a: {name: sig.get_raw_value(data) for name, sig in dbc.addr_to_msg[a].sigs.items()}
          for a, data, _ in packets if a in (0xe4, 0x1df, 0x296)}


class TestMDX(unittest.TestCase):
  def test_braking_while_moving(self):
    for alpha in (True, False):
      ci, cc = interface(alpha), command(alpha)
      self.assertNotEqual(signals(ci, cc)[0xe4]['STEER_TORQUE'], 0)
      ci.CS.out.brakePressed = True
      signals(ci, cc)  # ACC command packets occur every second cycle
      pkt = signals(ci, cc)
      self.assertEqual(pkt[0xe4]['STEER_TORQUE'], 0)
      self.assertEqual(pkt[0xe4]['STEER_TORQUE_REQUEST'], 0)
      if alpha:
        self.assertEqual(pkt[0x1df]['ACCEL_COMMAND'], 0)
        self.assertEqual(pkt[0x1df]['STANDSTILL_RELEASE'], 0)
      else:
        self.assertNotIn(0x1df, pkt)
      self.assertTrue(cc.latActive)
      self.assertEqual(cc.longActive, alpha)
      self.assertEqual(cc.actuators.torque, .5)

  def test_gas_override_keeps_lateral(self):
    ci, cc = interface(True), command(True)
    ci.CS.out.gasPressed = True
    pkt = signals(ci, cc)
    self.assertEqual(pkt[0xe4]['STEER_TORQUE_REQUEST'], 1)
    self.assertEqual(pkt[0x1df]['ACCEL_COMMAND'], 0)
    self.assertEqual(pkt[0x1df]['STANDSTILL_RELEASE'], 0)
    ci.CS.out.gasPressed = False
    signals(ci, cc)
    cc.longActive = False
    self.assertEqual(signals(ci, cc)[0x1df]['ACCEL_COMMAND'], 0)

  def test_stationary_hold(self):
    ci, cc = interface(True), command(True)
    cc.latActive = False
    cc.actuators.longControlState = 'stopping'
    cc.actuators.accel = -1.
    ci.CS.out.standstill = ci.CS.out.brakePressed = True
    ci.CS.out.vEgo = 0.
    pkt = signals(ci, cc)
    self.assertEqual(pkt[0x1df]['STANDSTILL'], 1)
    self.assertNotEqual(pkt[0x1df]['ACCEL_COMMAND'], 0)

  def test_stationary_brake_prevents_release(self):
    ci, cc = interface(True), command(True)
    ci.CS.out.standstill = ci.CS.out.brakePressed = True
    ci.CS.out.vEgo = 0.
    pkt = signals(ci, cc)
    self.assertEqual(pkt[0x1df]['STANDSTILL_RELEASE'], 0)
    self.assertEqual(pkt[0x1df]['ACCEL_COMMAND'], 0)

  def test_resume_cancel(self):
    ci, cc = interface(False), command(False)
    cc.cruiseControl.resume = True
    ci.CS.out.standstill = ci.CS.out.brakePressed = True
    self.assertNotIn(0x296, signals(ci, cc))
    ci.CS.out.brakePressed = False
    ci.CS.out.gasPressed = True
    self.assertNotIn(0x296, signals(ci, cc))
    cc.cruiseControl.cancel = True
    self.assertEqual(signals(ci, cc)[0x296]['CRUISE_BUTTONS'], CruiseButtons.CANCEL)

  def test_new_pedal_with_previous_command(self):
    # Rounded controller inputs from MDX logs. Keep CC unchanged across the pedal edge.
    # alpha, speed (m/s), steering torque, acceleration, gas, brake
    cases = [
      (False, 5.611, 1., 0., False, True),
      (False, 11.243, 1., 0., False, True),
      (True, 1.545, .175, 1.175, True, False),
      (True, 1.086, .216, 1.349, True, False),
      (True, 2.026, .221, .979, True, False),
      (True, 13.238, -1., -.850, False, True),
      (True, 13.971, .297, -.028, False, True),
    ]
    for alpha, speed, torque, accel, gas, brake in cases:
      with self.subTest(alpha=alpha, speed=speed):
        ci, cc = interface(alpha), command(alpha)
        ci.CS.out.vEgo = speed
        cc.actuators.torque, cc.actuators.accel = torque, accel
        before = signals(ci, cc)
        self.assertEqual(before[0xe4]['STEER_TORQUE_REQUEST'], 1)
        if alpha:
          self.assertNotEqual(before[0x1df]['ACCEL_COMMAND'], 0)
        signals(ci, cc)
        ci.CS.out.gasPressed, ci.CS.out.brakePressed = gas, brake
        after = signals(ci, cc)
        self.assertEqual(after[0xe4]['STEER_TORQUE_REQUEST'], int(not brake))
        if alpha:
          self.assertEqual(after[0x1df]['ACCEL_COMMAND'], 0)
          self.assertEqual(after[0x1df]['STANDSTILL_RELEASE'], 0)
