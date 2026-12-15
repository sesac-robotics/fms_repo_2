"""dxl_safety against a fake XL330 control table (no serial port, no motor).

The fake follows the ROBOTIS e-Manual (XL330-M288) where it is explicit: EEPROM writes need torque off; Bus Watchdog
counts the interval between instruction packets while torque is on, stops the motor, reads -1 (255) and refuses
goal writes until 0 is written. Where the manual is silent it takes the unsafe reading: a reboot leaves Goal Velocity
at 445 (read on the robot after power-up), and a goal written with torque off is applied when torque comes on.
"""
import unittest

from person_following.robot_control import dxl_safety
from person_following.robot_control.dxl_safety import Bus, MotionGuard, SafetyError

OK, COMM_FAIL, DATA_RANGE = 0, -3001, 4
EEPROM = {0, 6, 10, 11, 60}


class FakeMotor:
    def __init__(self, values=None):
        self.table = {0: 1200, 6: 53, 10: 0, 11: 1, 60: 0, 64: 0, 65: 0, 70: 0, 98: 0, 104: 445, 108: 0}
        self.table.update(values or {})
        self.velocity = 0


class FakePacket:
    """dynamixel_sdk PacketHandler stand-in; clock advanced by the test."""

    def __init__(self, motors):
        self.motors, self.now, self.log, self.fail = motors, 0., [], set()

    def _packet(self, dxl_id):
        self.tick()
        if (dxl_id, "any") in self.fail or dxl_id not in self.motors:
            return None
        motor = self.motors[dxl_id]
        motor.last_packet = self.now
        return motor

    def tick(self):
        for motor in self.motors.values():
            wd = motor.table[98]
            if motor.table[64] and 1 <= wd <= 127 and self.now - getattr(motor, "last_packet", self.now) > wd * .02:
                motor.table[98], motor.velocity = 0xFF, 0
            motor.velocity = motor.table[104] if motor.table[64] and motor.table[98] != 0xFF else 0

    def _read(self, port, dxl_id, address):
        motor = self._packet(dxl_id)
        if motor is None or (dxl_id, address, "read") in self.fail:
            return 0, COMM_FAIL, 0
        return motor.table[address] % 2 ** 32, OK, 0

    read1ByteTxRx = read2ByteTxRx = read4ByteTxRx = _read

    def _write(self, port, dxl_id, address, value):
        motor = self._packet(dxl_id)
        self.log.append((dxl_id, address, value))
        if motor is None or (dxl_id, address, "write") in self.fail:
            return COMM_FAIL, 0
        if address in EEPROM and motor.table[64]:
            return OK, DATA_RANGE
        if address == 104 and motor.table[98] == 0xFF:
            return OK, DATA_RANGE
        motor.table[address] = value - 2 ** 32 if address == 104 and value >= 2 ** 31 else value
        self.tick()
        return OK, 0

    write1ByteTxRx = write4ByteTxRx = _write

    def reboot(self, port, dxl_id):
        motor = self._packet(dxl_id)
        if motor is None:
            return COMM_FAIL, 0
        startup = motor.table[60]
        motor.table.update({64: startup & 1, 65: 0, 70: 0, 98: 0, 108: 0})   # Goal Velocity left as it was
        return OK, 0


def rig(per_motor=None):
    packet = FakePacket({i: FakeMotor((per_motor or {}).get(i)) for i in (1, 2)})
    return packet, Bus(None, packet)


def prepare(bus):
    dxl_safety.prepare(bus, [1, 2], 200, sleep=lambda _: None)


class PrepareAndArmTests(unittest.TestCase):
    def test_goal_zero_and_watchdog_are_read_back_before_any_torque(self):
        packet, bus = rig()
        prepare(bus)
        for motor in packet.motors.values():
            self.assertEqual((motor.table[64], motor.table[104], motor.table[11], motor.table[108]), (0, 0, 1, 200))
        dxl_safety.arm(bus, [1, 2])
        for motor in packet.motors.values():
            self.assertEqual((motor.table[64], motor.table[98], motor.velocity), (1, 5, 0))
        log = packet.log
        torque_on = min(i for i, w in enumerate(log) if w[1:] == (64, 1))
        for dxl_id in (1, 2):
            self.assertLess(max(i for i, w in enumerate(log) if w[:2] == (dxl_id, 104)), torque_on)
            self.assertLess(max(i for i, w in enumerate(log) if w == (dxl_id, 98, 5)), torque_on)

    def test_the_vendor_order_would_have_spun_the_wheels(self):
        packet, bus = rig()                       # what the stock sequence does: torque on, Goal 0 a second later
        packet.reboot(None, 1)
        packet.write1ByteTxRx(None, 1, 64, 1)
        self.assertEqual(packet.motors[1].velocity, 445)

    def test_automatic_torque_settings_refuse_the_start_without_writes(self):
        for values in ({60: 1}, {60: 2}, {10: 8}, {10: 9}):
            packet, bus = rig({2: values})
            with self.assertRaises(SafetyError):
                prepare(bus)
            self.assertEqual(packet.log, [], values)

    def test_model_and_firmware(self):
        for values in ({0: 1190}, {6: 45}):
            packet, bus = rig({1: values})
            with self.assertRaises(SafetyError):
                prepare(bus)
            self.assertEqual(packet.log, [])

    def test_torque_on_after_reboot_or_a_hardware_error_refuses(self):
        packet, bus = rig()
        real_reboot = packet.reboot

        def reboot(port, dxl_id):
            result = real_reboot(port, dxl_id)
            packet.motors[dxl_id].table[70] = 0x20 if dxl_id == 2 else 0
            return result
        packet.reboot = reboot
        with self.assertRaises(SafetyError):
            prepare(bus)
        self.assertTrue(all(m.table[64] == 0 for m in packet.motors.values()))

    def test_a_failure_on_either_motor_gives_no_torque_anywhere(self):
        for step in ((2, 104, "read"), (2, 98, "write"), (2, 64, "write"), (2, 98, "read"), (1, 11, "read")):
            packet, bus = rig()
            try:
                prepare(bus)
                packet.fail.add(step)
                dxl_safety.arm(bus, [1, 2])
            except SafetyError:
                pass
            else:
                self.fail(f"{step} accepted")
            self.assertTrue(all(m.table[64] == 0 and m.velocity == 0 for m in packet.motors.values()), step)

    def test_a_watchdog_read_back_mismatch_refuses(self):
        packet, bus = rig()
        prepare(bus)
        real = packet._write

        def write(port, dxl_id, address, value):
            result = real(port, dxl_id, address, 4 if address == 98 and dxl_id == 2 else value)
            return result
        packet.write1ByteTxRx = write
        with self.assertRaises(SafetyError):
            dxl_safety.arm(bus, [1, 2])
        self.assertEqual([m.table[64] for m in packet.motors.values()], [0, 0])

    def test_arm_needs_prepare(self):
        packet, bus = rig()                       # Goal Velocity 445 from power-up
        with self.assertRaises(SafetyError):
            dxl_safety.arm(bus, [1, 2])
        self.assertEqual([m.table[64] for m in packet.motors.values()], [0, 0])

    def test_a_previous_trip_is_cleared_only_by_a_new_prepare(self):
        packet, bus = rig({1: {98: 0xFF}, 2: {98: 0xFF}})
        prepare(bus)
        self.assertEqual([m.table[98] for m in packet.motors.values()], [0, 0])


class WatchdogTests(unittest.TestCase):
    def armed(self):
        packet, bus = rig()
        prepare(bus)
        dxl_safety.arm(bus, [1, 2])
        bus.write(1, "goal_velocity", 218)     # about 0.05 m/s
        bus.write(2, "goal_velocity", -218)
        return packet, bus

    def test_no_packets_for_100_ms_stops_the_motors_and_refuses_goals(self):
        packet, bus = self.armed()
        self.assertEqual(packet.motors[1].velocity, 218)
        packet.now += 0.12                      # adapter killed, hung or the line broken
        packet.tick()
        self.assertTrue(all(m.velocity == 0 and m.table[98] == 0xFF for m in packet.motors.values()))
        with self.assertRaises(SafetyError):
            bus.write(1, "goal_velocity", 218)
        self.assertEqual(packet.motors[1].velocity, 0)
        self.assertEqual(MotionGuard().step(1., commanded=True, watchdog=[bus.read(i, "bus_watchdog") for i in (1, 2)]),
                         "bus_watchdog_tripped")

    def test_status_reads_alone_keep_a_stale_goal_alive(self):
        packet, bus = self.armed()
        for _ in range(100):                    # 3 s of 30 Hz feedback reads, no new command
            packet.now += 1 / 30
            bus.read(1, "torque"); bus.read(2, "torque")
        self.assertEqual(packet.motors[1].velocity, 218)   # the Bus Watchdog never trips: MotionGuard's case

    def test_release_turns_torque_off_and_clears_the_watchdog(self):
        packet, bus = self.armed()
        dxl_safety.release(bus, [1, 2])
        self.assertTrue(all(m.table[64] == 0 and m.table[98] == 0 and m.velocity == 0
                            for m in packet.motors.values()))


class MotionGuardTests(unittest.TestCase):
    def test_motion_without_a_command_lease_faults_after_the_coast_time(self):
        guard = MotionGuard()
        self.assertIsNone(guard.step(0., commanded=True, rpm=(17., -17.)))
        self.assertIsNone(guard.step(.01, commanded=False, rpm=(17., -17.)))    # decelerating after a stop
        self.assertIsNone(guard.step(.25, commanded=False, rpm=(5., -5.)))
        self.assertEqual(guard.step(.32, commanded=False, rpm=(5., -5.)), "motion_without_command")
        guard = MotionGuard()
        self.assertIsNone(guard.step(0., commanded=False, rpm=(17., 0.)))
        self.assertIsNone(guard.step(.2, commanded=False, rpm=(1., -2.)))       # stopped in time: no fault
        self.assertIsNone(guard.step(.6, commanded=False, rpm=(17., 0.)))       # a new episode starts at 0.6
        self.assertEqual(guard.step(.95, commanded=False, rpm=(17., 0.)), "motion_without_command")

    def test_watchdog_values(self):
        guard = MotionGuard()
        self.assertIsNone(guard.step(0., commanded=True, watchdog=[5, 5]))
        self.assertEqual(guard.step(0., commanded=True, watchdog=[5, 0]), "bus_watchdog_changed")
        self.assertEqual(guard.step(0., commanded=True, watchdog=[255, 5]), "bus_watchdog_tripped")


if __name__ == "__main__":
    unittest.main()
