"""XL330 safety sequence for the dedicated follow motor adapter (Dynamixel Protocol 2.0, velocity mode).

No vendor file is changed: motor_node wraps the vendor driver and calls these functions with its port and packet
handlers. Both motors are checked before either gets torque, and every write is read back.

  prepare  (torque stays off)
           model 1200 (XL330-M288-T) and firmware >= 46 (Startup Configuration and Drive Mode bit 3 exist);
           Startup Configuration 0 (no torque at startup, no RAM restore) and Drive Mode bit 3 clear (no torque on a
           goal update): read only, a set bit refuses the start; torque off; reboot (clears a hardware error, as the
           vendor initialization did); torque still off and no hardware error; Bus Watchdog 0 (clears a trip);
           velocity mode; Goal Velocity 0 (a powered-up motor can hold a nonzero goal: 445 was read on the robot);
           profile acceleration.
  arm      Goal Velocity still 0 and Bus Watchdog = WATCHDOG_UNITS on every motor, then torque on each. Any failure
           turns torque off on every motor and raises.
  release  Goal 0, torque off, Bus Watchdog 0 (normal shutdown, best effort).

Bus Watchdog (98, 20 ms units) acts while torque is on: when no instruction packet reaches a motor for its time,
the motor stops, the register reads -1 (255 unsigned) and goal writes are refused until 0 is written. Nothing here
writes 0 after a trip except the next prepare, that is a new adapter start by the operator. Every instruction
packet refreshes it, the 30 Hz feedback read and status reads included, so it covers a killed, hung or disconnected
adapter, not a stale command inside a live one. That case is the 300 ms command lease plus MotionGuard below.
"""
import time

MODEL_XL330_M288 = 1200
MIN_FIRMWARE = 46
VELOCITY_MODE = 1
WATCHDOG_UNITS = 5                      # 100 ms
WATCHDOG_TRIPPED = 0xFF                 # -1 read as an unsigned byte
STARTUP_TORQUE_ON, STARTUP_RAM_RESTORE = 0x01, 0x02
DRIVE_TORQUE_ON_BY_GOAL = 0x08
ADDR = dict(model=(0, 2), firmware=(6, 1), drive_mode=(10, 1), operating_mode=(11, 1), startup=(60, 1),
            torque=(64, 1), led=(65, 1), hardware_error=(70, 1), bus_watchdog=(98, 1), goal_velocity=(104, 4),
            profile_acceleration=(108, 4))


class SafetyError(RuntimeError):
    pass


class Bus:
    """Checked register access over the vendor's dynamixel_sdk port and packet handlers."""

    def __init__(self, port, packet, success=0):
        self.port, self.packet, self.success = port, packet, success

    def read(self, dxl_id, name):
        address, size = ADDR[name]
        call = {1: self.packet.read1ByteTxRx, 2: self.packet.read2ByteTxRx, 4: self.packet.read4ByteTxRx}[size]
        value, result, error = call(self.port, dxl_id, address)
        if result != self.success or error:
            raise SafetyError(f"motor {dxl_id}: read {name} failed (result {result}, error {error})")
        return value - 2 ** 32 if size == 4 and value >= 2 ** 31 else value

    def write(self, dxl_id, name, value, *, verify=True):
        address, size = ADDR[name]
        call = {1: self.packet.write1ByteTxRx, 4: self.packet.write4ByteTxRx}[size]
        result, error = call(self.port, dxl_id, address, value % 2 ** (8 * size))
        if result != self.success or error:
            raise SafetyError(f"motor {dxl_id}: write {name}={value} failed (result {result}, error {error})")
        if verify and self.read(dxl_id, name) != value:
            raise SafetyError(f"motor {dxl_id}: {name} read back differs from {value}")

    def reboot(self, dxl_id):
        result, error = self.packet.reboot(self.port, dxl_id)
        if result != self.success or error:
            raise SafetyError(f"motor {dxl_id}: reboot failed (result {result}, error {error})")


def prepare(bus, ids, profile_acceleration=200, *, settle_s=0.5, sleep=time.sleep):
    """Bring every motor to a verified torque-off velocity-mode state with Goal Velocity 0. Raises SafetyError."""
    if len(set(ids)) != len(ids) or not ids:
        raise SafetyError("motor ids must be distinct")
    for dxl_id in ids:                                 # read-only checks on every motor before any write
        model, firmware = bus.read(dxl_id, "model"), bus.read(dxl_id, "firmware")
        if model != MODEL_XL330_M288 or firmware < MIN_FIRMWARE:
            raise SafetyError(f"motor {dxl_id}: model {model} firmware {firmware} not verified")
        startup, drive = bus.read(dxl_id, "startup"), bus.read(dxl_id, "drive_mode")
        if startup & (STARTUP_TORQUE_ON | STARTUP_RAM_RESTORE) or drive & DRIVE_TORQUE_ON_BY_GOAL:
            raise SafetyError(f"motor {dxl_id}: automatic torque or RAM restore configured "
                              f"(startup {startup}, drive mode {drive})")
    for dxl_id in ids:
        if bus.read(dxl_id, "torque"):
            bus.write(dxl_id, "torque", 0)
        bus.reboot(dxl_id)
        sleep(settle_s)
        if bus.read(dxl_id, "torque") != 0:
            raise SafetyError(f"motor {dxl_id}: torque on after reboot")
        error = bus.read(dxl_id, "hardware_error")
        if error:
            raise SafetyError(f"motor {dxl_id}: hardware error {error}")
        bus.write(dxl_id, "bus_watchdog", 0)
        if bus.read(dxl_id, "operating_mode") != VELOCITY_MODE:
            bus.write(dxl_id, "operating_mode", VELOCITY_MODE)
        bus.write(dxl_id, "goal_velocity", 0)
        bus.write(dxl_id, "profile_acceleration", profile_acceleration)


def arm(bus, ids, watchdog_units=WATCHDOG_UNITS):
    """Bus Watchdog on every motor, then torque on every motor. On any failure torque is turned off everywhere."""
    if not 1 <= watchdog_units <= 127:
        raise SafetyError("Bus Watchdog units out of range")
    try:
        for dxl_id in ids:
            if bus.read(dxl_id, "torque") != 0 or bus.read(dxl_id, "goal_velocity") != 0:
                raise SafetyError(f"motor {dxl_id}: not prepared (torque off, Goal Velocity 0)")
            if bus.read(dxl_id, "operating_mode") != VELOCITY_MODE:
                raise SafetyError(f"motor {dxl_id}: not in velocity mode")
            bus.write(dxl_id, "bus_watchdog", watchdog_units)
        for dxl_id in ids:
            bus.write(dxl_id, "torque", 1)
    except SafetyError:
        disarm(bus, ids)
        raise
    for dxl_id in ids:                                 # status light only: armed
        try:
            bus.write(dxl_id, "led", 1, verify=False)
        except SafetyError:
            pass


def disarm(bus, ids):
    """Torque off on every motor (best effort). True when every write succeeded."""
    ok = True
    for dxl_id in ids:
        try:
            bus.write(dxl_id, "torque", 0, verify=False)
        except SafetyError:
            ok = False
    return ok


def release(bus, ids):
    """Normal shutdown: Goal 0 (refused after a trip, harmless), torque off, Bus Watchdog 0. Best effort."""
    for dxl_id in ids:
        for name, value in (("goal_velocity", 0), ("torque", 0), ("bus_watchdog", 0)):
            try:
                bus.write(dxl_id, name, value, verify=False)
            except SafetyError:
                pass


class MotionGuard:
    """Checks of a running adapter, once per status read. step() returns a fault reason (latched by the caller:
    zero, torque off, every nonzero command refused until a new adapter start) or None.
      bus_watchdog_tripped     a motor reports a Bus Watchdog trip (-1)
      bus_watchdog_changed     a motor no longer holds the armed Bus Watchdog value
      motion_without_command   a wheel turns faster than still_rpm for longer than max_coast_s while no command
                               lease is active (a stale goal, or the robot pushed): the feedback reads keep the
                               Bus Watchdog alive, so this is the check for a stale command in a live adapter."""

    def __init__(self, watchdog_units=WATCHDOG_UNITS, still_rpm=3.0, max_coast_s=0.3):
        self.watchdog_units, self.still_rpm, self.max_coast_s = watchdog_units, still_rpm, max_coast_s
        self.moving_since = None

    def step(self, now_s, *, commanded, rpm=None, watchdog=None):
        if watchdog is not None:
            if any(v == WATCHDOG_TRIPPED for v in watchdog):
                return "bus_watchdog_tripped"
            if any(v != self.watchdog_units for v in watchdog):
                return "bus_watchdog_changed"
        if commanded or rpm is None or max(abs(v) for v in rpm) <= self.still_rpm:
            self.moving_since = None
            return None
        self.moving_since = now_s if self.moving_since is None else self.moving_since
        return "motion_without_command" if now_s - self.moving_since > self.max_coast_s else None
