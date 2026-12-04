#!/usr/bin/env python3
# File name   : Robot.py
# Website     : www.Adeept.com
# Author      : Adeept
import logging
import os
import subprocess
import threading
import time
import random
import yaml

from Hardware import LineTracking, Ultrasonic
from Hardware.BatteryMonitor import BatteryMonitor
from Hardware.Buzzer import Buzzer
from Hardware.Motor import MotorBank
from Hardware.OLED import OLED
from Hardware.pca9685 import PCA9685
from Hardware.SystemInfo import SystemInfo
from Hardware.WS2812 import WS2812
from Motion.calibration import ServoCalibration
from Motion.servo_bank import ServoBank

_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
_SERVER_DIR = os.path.dirname(os.path.abspath(__file__))
with open(os.path.join(_SERVER_DIR, "runtime.yml"), encoding="utf-8") as _f:
    _RUNTIME_CFG = yaml.safe_load(_f) or {}
_MOTOR_CFG = _RUNTIME_CFG.get("motor") or {}
_JOG_CFG = _RUNTIME_CFG.get("jog") or {}
_BATTERY_CFG = _RUNTIME_CFG.get("battery") or {}


def _motor(value):
    return int(str(value).strip().upper().lstrip("M"))

logger = logging.getLogger(__name__)
__all__ = ["Robot"]


class Robot:
    # PCA9685
    PCA_BUS, PCA_ADDRESS, PWM_FREQ = 1, 0x5F, 50

    # Skid steer: motor numbers per track and polarity come from runtime.yml
    TRACK_LEFT = tuple(_motor(n) for n in (_MOTOR_CFG.get("left") or ("M1",)))
    TRACK_RIGHT = tuple(_motor(n) for n in (_MOTOR_CFG.get("right") or ("M2",)))
    MOTOR_NUMBERS = tuple(dict.fromkeys(TRACK_LEFT + TRACK_RIGHT))
    MOTOR_DIRECTION = {_motor(k): int(v) for k, v in (_MOTOR_CFG.get("direction") or {}).items()}
    TURN_RATIO = float(_MOTOR_CFG.get("turn_ratio", 1.0))

    # Servo layout: joint name -> PCA9685 channel.
    SERVO_JOINTS = {"arm": 0, "hand": 1, "wrist": 2, "grip": 3, "tilt": 4}
    SERVO_COUNT = max(SERVO_JOINTS.values()) + 1
    SERVO_MAX_VEL, SERVO_MAX_ACC = 120.0, 800.0

    # Driving
    DEFAULT_SPEED = 60
    # Press-and-hold joint jog: degrees per step and step period
    JOG_STEP = float(_JOG_CFG.get("step", 3.0))
    JOG_PERIOD = float(_JOG_CFG.get("period", 0.05))

    # Servo ticker
    TICK = 0.01

    # Buzzer startup chime
    STARTUP_BEEP = [["C5", 0.12]]
    # WS2812 startup breathing
    WS2812_BREATH = (0, 80, 255)
    # Obstacle avoidance
    AVOID_SPEED, AVOID_SLOW_SPEED = 50, 40
    AVOID_CLEAR_CM, AVOID_SLOW_CM = 50.0, 30.0
    AVOID_TURN = 0.6
    # Keep_distance / follow
    FOLLOW_SPEED, FOLLOW_MIN_CM, FOLLOW_MAX_CM, FOLLOW_DEADBAND = 35, 25.0, 40.0, 5.0
    # Line tracking
    LINE_SPEED, LINE_TURN = 20, 0.6
    # Background mode tick
    MODE_TICK = 0.15

    # Vision tracking
    VISION_TICK, VISION_TIMEOUT = 0.1, 0.2
    VISION_SPEED, VISION_TURN, VISION_DEADBAND = 25, 0.8, 0.06
    # Camera tilt while line following: degrees below neutral, 0 disables
    VISION_TILT, VISION_TILT_DURATION = 20.0, 0.4

    # OLED status
    OLED_TITLE = "Adeept RaspTank Metal"
    STATUS_TICK, NETWORK_TICK = 1.0, 60.0
    MODE_LABELS = {"drive": "DRIVE", "arm": "ARM", "avoid": "AVOID", "line": "LINE",
                   "follow": "FOLLOW", "vision_line": "VIS LINE",
                   "vision_color": "VIS COLOR", "vision_motion": "VIS MOTION"}

    # Mode names
    VISION_MODES = ("vision_line", "vision_color", "vision_motion")
    AUTO_MODES = ("avoid", "line", "follow") + VISION_MODES

    def __init__(self, cal_path=None, vision=None, profile=None):
        # Runtime state
        self._profile = str(profile or "").lower()
        self._lock = threading.RLock()
        self._oled_lock = threading.Lock()
        self._oled_lines = None
        self._network = ("Offline", "-")
        self._network_at = 0.0
        self._status_stop = self._status_thread = None
        self._closed = False
        self._speed = float(self.DEFAULT_SPEED)
        self._direction = 0
        self._turn = 0
        self._steer_offset = 0.0
        self._mode = "drive"
        self._mode_stop = self._mode_thread = None
        self._avoid_phase = self._avoid_ticks = 0
        self._avoid_side = 1
        # Press-and-hold joint jog
        self._jog_stop = self._jog_thread = None
        self._jog_channel = None
        # Vision
        self._vision = vision
        self._vision_seq = self._vision_width = 0
        # PCA9685, motors and servo bank
        self._pca = PCA9685(bus_num=self.PCA_BUS, address=self.PCA_ADDRESS, freq=self.PWM_FREQ)
        self._motors = MotorBank(self._pca, motors=self.MOTOR_NUMBERS, directions=self.MOTOR_DIRECTION)
        count = self.SERVO_COUNT
        cal = ServoCalibration.load(path=cal_path, count=count)
        config = cal.to_config()
        for channel in config:
            config[channel].update(max_vel=self.SERVO_MAX_VEL, max_acc=self.SERVO_MAX_ACC)
        self._bank = ServoBank(pca=self._pca, count=count, config=config)
        self._bank.jump_all({ch: j.neutral for ch, j in enumerate(self._bank.joints)})
        # Servo ticker
        self._ticker_stop = threading.Event()
        self._ticker = threading.Thread(target=self._tick_loop, name="robot-servo-tick", daemon=True)
        self._ticker.start()
        # Sensors and peripherals
        self._ultra = Ultrasonic()
        self._line = LineTracking()
        self._battery = BatteryMonitor(
            r_upper=float(_BATTERY_CFG.get("r_upper", 10)),
            r_lower=float(_BATTERY_CFG.get("r_lower", 10)),
            adc_vref=float(_BATTERY_CFG.get("adc_vref", 5.25)),
        )
        self._buzzer = Buzzer()
        self._system_info = SystemInfo()
        self._ws2812 = WS2812(bright=128)

        self._ws2812.start()
        self._ws2812.start_breath(*self.WS2812_BREATH)

        self._buzzer.play(self.STARTUP_BEEP)

        self._oled = None
        try:
            self._oled = OLED()
        except Exception as e:
            logger.warning("Failed to initialize OLED, Please check whether the OLED is installed.")

        if self._oled is not None:
            self._oled_status()
            self._status_stop = threading.Event()
            self._status_thread = threading.Thread(target=self._status_loop, args=(self._status_stop,), name="robot-status", daemon=True)
            self._status_thread.start()

    def _network_status(self):
        try:
            config = subprocess.run(["ifconfig", "wlan0"], capture_output=True, text=True, timeout=0.5)
            ip = next((line.split()[1] for line in config.stdout.splitlines()
                       if line.strip().startswith("inet ") and len(line.split()) > 1), "")
            link = subprocess.run(["iw", "dev", "wlan0", "link"],
                                  capture_output=True, text=True, timeout=0.5)
            mode = "Station Mode" if "Connected" in link.stdout else "AP Mode"
        except Exception:
            mode = ""
            ip = ""
        return mode, ip

    def _battery_text(self):
        try:
            return "%.0f%%" % self._battery.read().percent
        except Exception:
            return "--"

    def _oled_status(self):
        if self._oled is None:
            return
        now = time.monotonic()
        if now - self._network_at >= self.NETWORK_TICK:
            self._network = self._network_status()
            self._network_at = now
        net, ip = self._network
        mode = self.MODE_LABELS.get(self._mode, self._mode)
        profile = "Profile: " + (self._profile if self._profile else "-")
        lines = [self.OLED_TITLE, profile, "Net: " + net, "IP: " + ip,
                 "Bat:  " + self._battery_text(), "Mode: " + mode]
        if lines != self._oled_lines:
            with self._oled_lock:
                try:
                    self._oled.show_lines(lines, font_size=10, line_height=10)
                    self._oled_lines = lines
                except Exception as exc:
                    logger.warning("OLED status failed: %s", exc)

    def _status_loop(self, stop):
        while not stop.wait(self.STATUS_TICK):
            self._oled_status()

    def _tick_loop(self):
        stop, period, last = self._ticker_stop, self.TICK, time.monotonic()
        while not stop.is_set():
            now = time.monotonic()
            with self._lock:
                try:
                    self._bank.update(now - last)
                except Exception as exc:
                    logger.error("servo tick failed: %s", exc)
                    return
            last = now
            stop.wait(max(0.0, period - (time.monotonic() - now)))

    def _stop_ticker(self):
        stop, self._ticker_stop = self._ticker_stop, None
        if stop is not None:
            stop.set()
        thread, self._ticker = self._ticker, None
        if thread is not None and thread.is_alive():
            thread.join(timeout=0.5)

    def _stop_status(self):
        stop, self._status_stop = self._status_stop, None
        if stop is not None:
            stop.set()
        thread, self._status_thread = self._status_thread, None
        if thread is not None and thread.is_alive():
            thread.join(timeout=1.0)

    def _ensure_open(self):
        if self._closed:
            raise RuntimeError("Robot is closed")

    def drive(self, speed=None, direction=1, motor_no=None):
        """Drive both tracks: speed 0..100 (None = set_speed), direction, motor_no (None = all)."""
        self._ensure_open()
        auto = self._mode in self.AUTO_MODES
        self._stop_mode()
        if auto:
            with self._lock:
                self._center_all()
        with self._lock:
            self._direction = -1 if direction < 0 else 1
            self._turn = 0
            self._steer_offset = 0.0
            self._apply_throttle(speed, motor_no)

    def _apply_throttle(self, speed=None, motor_no=None):
        speed = self._speed if speed is None else speed
        if motor_no is not None:
            self._motors.drive(speed, self._direction, motor_no)
            return
        if self._turn:
            value = self._turn * speed * self.TURN_RATIO
            self._track(self.TRACK_LEFT, value)
            self._track(self.TRACK_RIGHT, -value)
            return
        offset = self._steer_offset * (-1.0 if self._direction < 0 else 1.0)
        self._track(self.TRACK_LEFT, self._direction * speed * (1.0 + offset))
        self._track(self.TRACK_RIGHT, self._direction * speed * (1.0 - offset))

    def _track(self, numbers, value):
        value = max(-100.0, min(100.0, value))
        sign = 1 if value > 0 else -1 if value < 0 else 0
        for number in numbers:
            self._motors.drive(abs(value), sign, number)

    def _drive_at(self, speed, direction):
        """Drive at a mode speed without touching the user's set_speed()."""
        with self._lock:
            self._direction = -1 if direction < 0 else 1
            self._turn = 0
            self._apply_throttle(speed)

    def _coast(self):
        with self._lock:
            self._direction = self._turn = 0
            self._steer_offset = 0.0
            self._apply_throttle()

    def forward(self):
        self.drive(self._speed, 1)

    def backward(self):
        self.drive(self._speed, -1)

    def turn(self, direction):
        """Skid steer in place: direction > 0 right, < 0 left, the tracks counter-rotate."""
        self._ensure_open()
        self._stop_mode()
        self._turn = 1 if direction > 0 else -1
        with self._lock:
            self._direction = 0
            self._steer_offset = 0.0
            self._apply_throttle()

    def turn_left(self):
        self.turn(-1)

    def turn_right(self):
        self.turn(1)

    def stop(self):
        auto = self._mode in self.AUTO_MODES
        self._stop_mode()
        with self._lock:
            self._direction = self._turn = 0
            self._steer_offset = 0.0
            self._apply_throttle()
            if auto:
                self._center_all()

    def set_speed(self, speed):
        speed = max(0.0, min(100.0, float(speed)))
        with self._lock:
            self._speed = speed
            self._apply_throttle()

    def halt(self):
        """stop() plus every servo back to its calibrated neutral."""
        auto = self._mode in self.AUTO_MODES
        self.stop()
        if not auto:
            with self._lock:
                self._center_all()

    def _center_all(self):
        for channel, joint in enumerate(self._bank.joints):
            self._bank.move_to(channel, joint.neutral)
        self._steer_offset = 0.0

    def steer(self, offset):
        """Differential mix: -1 full left .. +1 full right, applied by the next throttle write."""
        self._steer_offset = max(-1.0, min(1.0, float(offset)))
        return self._steer_offset

    def _resolve(self, joint):
        """Joint name or channel number -> channel."""
        channel = joint if isinstance(joint, int) else self.SERVO_JOINTS.get(str(joint).lower())
        if channel is None or not 0 <= channel < self.SERVO_COUNT:
            raise ValueError("joint must be one of %s, got %r" % (sorted(self.SERVO_JOINTS), joint))
        return channel

    def move_joint(self, joint, angle, duration=None):
        channel = self._resolve(joint)
        self._ensure_open()
        if self._mode != "arm":
            self.stop()
            self._mode = "arm"
            self._oled_status()
        with self._lock:
            self._bank.move_to(channel, angle, duration=duration)

    def jog_joint(self, joint, direction):
        channel = self._resolve(joint)
        self._ensure_open()
        self.jog_stop()
        direction = 1.0 if direction >= 0 else -1.0
        if self._mode != "arm":
            self.stop()
            self._mode = "arm"
            self._oled_status()
        self._jog_channel = channel
        self._jog_stop = threading.Event()
        self._jog_thread = threading.Thread(
            target=self._jog_loop, args=(channel, direction),
            name="robot-jog-ch%d" % channel, daemon=True)
        self._jog_thread.start()

    def _jog_loop(self, channel, direction):
        stop, period, step = self._jog_stop, self.JOG_PERIOD, self.JOG_STEP
        while not stop.wait(period):
            with self._lock:
                joint = self._bank.joints[channel]
                target = joint.angle if joint.target is None else joint.target
                self._bank.move_to(channel, target + direction * step)

    def jog_stop(self):
        """Hold every jogging joint at its current angle."""
        stop, self._jog_stop = self._jog_stop, None
        thread, self._jog_thread = self._jog_thread, None
        if stop is not None:
            stop.set()
        if thread is not None and thread.is_alive():
            thread.join(timeout=0.3)
        if self._jog_channel is not None:
            with self._lock:
                self._bank.joints[self._jog_channel].stop()
            self._jog_channel = None

    @property
    def battery(self):
        return self._battery

    @property
    def buzzer(self):
        return self._buzzer

    @property
    def oled(self):
        return self._oled

    @property
    def system_info(self):
        return self._system_info

    @property
    def ws2812(self):
        return self._ws2812

    @property
    def mode(self):
        """drive / arm / avoid / line / follow / vision_line / vision_color / vision_motion."""
        return self._mode

    def automatic(self):
        self._start_mode("avoid", self._avoid_step)

    def track_line(self):
        self._start_mode("line", self._line_step)

    def keep_distance(self):
        self._start_mode("follow", self._follow_step)

    def vision_line(self):
        self._start_mode("vision_line", self._vision_line_step, self.VISION_TICK, vision_mode="findline")
        self._tilt_offset(self.VISION_TILT, self.VISION_TILT_DURATION)

    def _tilt_offset(self, offset, duration=None):
        """Aim the camera gimbal: positive looks down, mapping through the joint polarity."""
        with self._lock:
            joint = self._bank.joints[self._resolve("tilt")]
            joint.move_to(joint.to_absolute(offset), duration=duration)

    def vision_color(self):
        self._start_mode("vision_color", self._vision_color_step, self.VISION_TICK, vision_mode="findColor")

    def vision_motion(self):
        """Chase the largest moving object (Vision "watchDog")."""
        self._start_mode("vision_motion", self._vision_motion_step, self.VISION_TICK, vision_mode="watchDog")

    def _vision_result(self):
        seq, result = self._vision.wait_result(self._vision_seq, self.VISION_TIMEOUT)
        if result is None:
            return None
        self._vision_seq = seq
        return result

    def _vision_drive(self, error):
        offset = 0.0 if abs(error) < self.VISION_DEADBAND else error * self.VISION_TURN
        self.steer(offset)
        self._drive_at(self.VISION_SPEED, 1)

    def _vision_line_step(self):
        result = self._vision_result()
        if result is None:
            self._coast()
        elif result.line_found:
            self._vision_drive(result.line_error)
        else:
            self._coast()

    def _vision_color_step(self):
        result = self._vision_result()
        if result is None:
            self._coast()
        elif result.color_detected:
            self._vision_drive(result.color_error_x)
        else:
            self._coast()

    def _vision_motion_step(self):
        self._vision_result()

    def _start_mode(self, mode, step, period=None, vision_mode=None):
        self._ensure_open()
        self._stop_mode()
        if vision_mode is not None:
            self._vision.start()
            self._vision.set_mode(vision_mode)
            self._vision_width = self._vision.system().width
            self._vision_seq = self._vision.result_seq()
        with self._lock:
            self._direction = self._turn = 0
            self._steer_offset = 0.0
            self._apply_throttle()
            self._center_all()
        self._avoid_phase = self._avoid_ticks = 0
        self._mode = mode
        self._mode_stop = threading.Event()
        self._mode_thread = threading.Thread(target=self._mode_loop, args=(step, self._mode_stop, period), name="robot-" + mode, daemon=True)
        self._mode_thread.start()
        self._oled_status()

    def _stop_mode(self):
        previous = self._mode
        was_vision = self._mode in self.VISION_MODES
        stop, thread = self._mode_stop, self._mode_thread
        self._mode_stop = self._mode_thread = None
        if previous == "arm" or previous == "vision_line":
            with self._lock:
                self._center_all()
        self._mode = "drive"
        self._turn = 0
        if stop is not None:
            stop.set()
        if thread is not None and thread.is_alive():
            thread.join(timeout=1.0)
        if was_vision and self._vision is not None and self._vision.is_running():
            self._vision.set_mode("none")
        if previous != "drive":
            self._oled_status()

    def _mode_loop(self, step, stop, period):
        while not stop.is_set():
            try:
                step()
            except Exception as exc:
                if not stop.is_set():
                    logger.error("%s failed: %s", step.__name__, exc)
                    if self._mode in self.VISION_MODES:
                        self._tilt_offset(0.0)
                return
            stop.wait(self.MODE_TICK if period is None else period)

    def _avoid_step(self):
        dist = self._ultra.get_distance()
        if dist > self.AVOID_CLEAR_CM:
            self.steer(0.0)
            self._drive_at(self.AVOID_SPEED, 1)
            time.sleep(1)
        elif dist > self.AVOID_SLOW_CM:
            self._coast()
            self._avoid_side = random.choice([-1, 1])
            self.steer(self._avoid_side * self.AVOID_TURN)
            self._drive_at(self.AVOID_SLOW_SPEED, 1)
            time.sleep(2)
        else:
            self.steer(0.0)
            self._drive_at(self.AVOID_SLOW_SPEED, -1)
            time.sleep(2)

    def _line_step(self):
        """1 = white, 0 = black: steer toward the sensor that still sees the line."""
        left, middle, right = self._line.read()
        if middle == 0:
            offset = 0.0 if left == right else (-self.LINE_TURN if left == 0 else self.LINE_TURN)
        elif left == 0 and right == 1:
            offset = -self.LINE_TURN
        elif left == 1 and right == 0:
            offset = self.LINE_TURN
        elif left == 0 and right == 0:
            offset = 0.0
        else:
            self.steer(0.0)
            self._coast()
            return
        self.steer(offset)
        self._drive_at(self.LINE_SPEED, 1)
        time.sleep(1)

    def _follow_step(self):
        """Keep 25..40 cm behind the object in front, deadband avoids hunting."""
        dist = self._ultra.get_distance()
        if dist > self.FOLLOW_MAX_CM + self.FOLLOW_DEADBAND:
            self._drive_at(self.FOLLOW_SPEED, 1)
        elif dist < self.FOLLOW_MIN_CM - self.FOLLOW_DEADBAND:
            self._drive_at(self.FOLLOW_SPEED, -1)
        else:
            self._coast()

    def close(self):
        if self._closed:
            return
        self._stop_status()
        self._stop_mode()
        self.jog_stop()
        self._closed = True
        self._stop_ticker()
        with self._lock:
            self._motors.close()
            self._bank.close()
            if self._ultra is not None:
                self._ultra.close()
            if self._line is not None:
                self._line.close()
            self._ultra = self._line = None
            for device in (self._battery, self._buzzer, self._oled, self._ws2812):
                if device is not None:
                    device.close()
            self._battery = self._buzzer = self._oled = None
            self._system_info = self._ws2812 = None
            self._pca.deinit()

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        self.close()
        return False


if __name__ == "__main__":
    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(name)s: %(message)s")
    with Robot() as robot:
        try:
            robot.set_speed(35)
            robot.forward(); time.sleep(1.5)
            robot.backward(); time.sleep(1.5)
            robot.set_speed(50)
            robot.turn_left(); time.sleep(1.2)
            robot.turn_right(); time.sleep(1.2)
            robot.stop(); time.sleep(0.5)

            for name in ("arm", "hand", "wrist", "grip", "tilt"):
                robot.move_joint(name, 45); time.sleep(0.9)
                robot.move_joint(name, 135, duration=0.4); time.sleep(0.5)
                robot.move_joint(name, 90); time.sleep(0.9)

            robot.automatic(); time.sleep(4)
            robot.stop(); time.sleep(0.5)

            robot.track_line(); time.sleep(4)
            robot.stop(); time.sleep(0.5)

            robot.keep_distance(); time.sleep(4)
            robot.halt()
        except KeyboardInterrupt:
            pass
        finally:
            robot.halt()
