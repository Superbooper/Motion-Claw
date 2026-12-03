"""Host-side mocked behavior checks for the glove sketch's safety math.

The repository does not include an ESP32/Arduino compiler. These tests exercise
the documented control equations with fake servo outputs and check that the
production sketch wires the corresponding safety paths into the right states.
"""

from pathlib import Path
import math
import re
import unittest


SKETCH = Path(__file__).parents[1] / "glove_logger.ino"
SOURCE = SKETCH.read_text(encoding="utf-8")


def function_body(signature):
    start = SOURCE.index(signature)
    opening = SOURCE.index("{", start)
    depth = 0
    for pos in range(opening, len(SOURCE)):
        if SOURCE[pos] == "{":
            depth += 1
        elif SOURCE[pos] == "}":
            depth -= 1
            if depth == 0:
                return SOURCE[opening + 1 : pos]
    raise AssertionError(f"unbalanced body for {signature}")


def wrap180(value):
    while value > 180.0:
        value -= 360.0
    while value < -180.0:
        value += 360.0
    return value


def ema_deadzone(value, previous, alpha=0.22, deadzone=0.45):
    if abs(value - previous) < deadzone:
        return previous
    return alpha * value + (1.0 - alpha) * previous


def quaternion_for_axis_angle(axis, angle_deg):
    norm = math.sqrt(sum(component * component for component in axis))
    unit = [component / norm for component in axis]
    half = math.radians(angle_deg) / 2.0
    return [math.cos(half), *(component * math.sin(half) for component in unit)]


def quaternion_grip_measure(q, bend_axis):
    norm = math.sqrt(sum(component * component for component in q))
    q = [component / norm for component in q]
    w, x, y, z = q
    vector_norm = math.sqrt(x * x + y * y + z * z)
    magnitude = math.degrees(2.0 * math.atan2(vector_norm, abs(w)))
    negate = w < 0.0
    if abs(w) < 1e-7:
        for component in (x, y, z):
            if component != 0.0:
                negate = component < 0.0
                break
    if negate:
        w, x, y, z = [-component for component in (w, x, y, z)]
    if vector_norm < 1e-8:
        signed = 0.0
    else:
        angle = math.degrees(2.0 * math.atan2(vector_norm, max(-1.0, min(1.0, w))))
        projection = (x * bend_axis[0] + y * bend_axis[1] + z * bend_axis[2]) / vector_norm
        signed = angle * max(-1.0, min(1.0, projection))
    return magnitude, signed


def normalized_grip(signed_angle, magnitude, invert, neutral=False, opened=0.0, closed=60.0):
    adjusted = -signed_angle if invert else signed_angle
    value = max(0.0, min(1.0, (adjusted - opened) / (closed - opened)))
    return 0.0 if neutral and magnitude <= 1.0 else value


def track_wrapped_samples(degrees):
    accumulated = filtered = previous_raw = 0.0
    for value in degrees:
        raw = wrap180(value)
        accumulated += wrap180(raw - previous_raw)
        filtered = ema_deadzone(accumulated, filtered)
        previous_raw = raw
    for _ in range(100):
        filtered = ema_deadzone(accumulated, filtered)
    return accumulated, filtered


class FakeServo:
    def __init__(self, opened, closed, max_rate):
        self.opened = opened
        self.closed = closed
        self.max_rate = max_rate
        self.commands = []

    def command_at(self, progression):
        angle = self.opened + progression * (self.closed - self.opened)
        self.commands.append(round(angle))
        return angle


class MockSafetyBehaviorTests(unittest.TestCase):
    def test_reported_compile_error_is_removed(self):
        body = function_body("void serviceRunServos(")
        self.assertIn("calculateServoTargets();", body)
        self.assertNotIn("updateServoTargets", SOURCE)

    def test_30_and_120_degree_slow_rotations_accumulate_before_filtering(self):
        for final in (30.0, 120.0, -30.0, -120.0):
            samples = [final * n / 200.0 for n in range(1, 201)]
            accumulated, filtered = track_wrapped_samples(samples)
            self.assertAlmostEqual(accumulated, final, delta=0.05)
            self.assertAlmostEqual(filtered, final, delta=0.7)
        body = function_body("void updateRelativeControl(")
        self.assertIn("accumulatedAngles[0]+=wrap180", body)
        self.assertIn("accumulatedAngles[2]+=wrap180", body)
        self.assertIn("emaDeadzone(accumulatedAngles[0]", body)
        self.assertIn("emaDeadzone(accumulatedAngles[2]", body)

    def test_x_axis_signed_motion_maps_to_base_in_both_directions(self):
        self.assertRegex(SOURCE, r"BASE_CONTROL_AXIS\s*=\s*WRIST_X")
        input_min, input_max = -60.0, 60.0
        output_min, output_max = 30.0, 150.0
        def mapped(x):
            return output_min + (x - input_min) * (output_max - output_min) / (input_max - input_min)
        self.assertGreater(mapped(20.0), mapped(0.0))
        self.assertLess(mapped(-20.0), mapped(0.0))

    def test_crossing_euler_wrap_does_not_reverse_accumulated_target(self):
        accumulated, filtered = track_wrapped_samples([178.0, 179.0, 179.5, 180.0, 180.5, 181.0, 182.0])
        self.assertGreater(accumulated, 180.0)
        self.assertGreater(filtered, 180.0)
        self.assertIn("wrap180(r-previousRawEuler[0])", function_body("void updateRelativeControl("))

    def test_slow_and_sustained_closing_latch_timeout(self):
        timeout_ms = 700
        reset_progress = 0.03
        active_since = None
        progress = 0.0
        latched_at = None
        for now in range(0, 4001, 20):
            target = now / 4000.0
            if target <= reset_progress and progress <= 0.10:
                active_since = None
            elif active_since is None:
                active_since = now
            progress = target
            if active_since is not None and now - active_since >= timeout_ms:
                latched_at = now
                break
        self.assertIsNotNone(latched_at)
        self.assertLess(latched_at, 4000)

        active_since = None
        for now in range(0, 1001, 20):
            target = 1.0
            if target > reset_progress and active_since is None:
                active_since = now
            if active_since is not None and now - active_since >= timeout_ms:
                break
        self.assertEqual(now, timeout_ms)
        self.assertIn("clawTimeoutLatched=true;", function_body("void faultClawTimeout("))
        self.assertIn("releaseClawTorque()", function_body("void latchFault("))
        arm_gate = function_body("bool allArmGatesValid(")
        self.assertIn("rateBudget0", arm_gate)
        self.assertIn("rateBudget1", arm_gate)
        self.assertIn("SERVO_PERIOD_US/1000.0f+1.0f", arm_gate)
        self.assertIn("CLAW_CLOSE_TIMEOUT_MS", function_body("void observeClawClosing("))

    def test_paired_claws_follow_one_progression_with_each_rate_respected(self):
        star = FakeServo(30.0, 120.0, 9.0)
        heart = FakeServo(150.0, 60.0, 9.0)
        shared_rate = min(star.max_rate / abs(star.closed - star.opened), heart.max_rate / abs(heart.closed - heart.opened))
        progression = 0.0
        for _ in range(50):
            previous = progression
            progression = min(1.0, progression + shared_rate * 0.02)
            star_angle = star.command_at(progression)
            heart_angle = heart.command_at(progression)
            self.assertLessEqual(abs(star_angle - (star.opened + previous * (star.closed - star.opened))), star.max_rate * 0.02 + 1e-6)
            self.assertLessEqual(abs(heart_angle - (heart.opened + previous * (heart.closed - heart.opened))), heart.max_rate * 0.02 + 1e-6)
        self.assertAlmostEqual(star_angle, star.opened + progression * (star.closed - star.opened))
        self.assertAlmostEqual(heart_angle, heart.opened + progression * (heart.closed - heart.opened))
        body = function_body("void serviceRunServos(")
        self.assertIn("proposedProgress", body)
        self.assertIn("clawProgressRate()", body)

    def test_zeroed_open_pose_is_open_with_either_inversion_setting(self):
        magnitude, signed = quaternion_grip_measure([1.0, 0.0, 0.0, 0.0], [1.0, 0.0, 0.0])
        for invert in (False, True):
            grip = normalized_grip(signed, magnitude, invert, neutral=True)
            self.assertEqual(grip, 0.0)
            self.assertEqual(30.0 + grip * (120.0 - 30.0), 30.0)
        body = function_body("void updateRelativeControl(")
        self.assertIn("atCapturedOpenPose", body)
        self.assertIn("if(atCapturedOpenPose)grip=0.0f", body)
        self.assertIn("GripRawDeg=%.2f", function_body("void logStatus("))
        self.assertIn("GripRawDeg=%.2f", function_body("void logDiagnostic("))

    def test_nearly_identical_finger_orientations_have_continuous_grip(self):
        axis = [math.sqrt(0.5), -math.sqrt(0.5), 0.0]
        first = [0.8, 0.60001, -0.60000, 0.0]
        second = [0.8, 0.60000, -0.60001, 0.0]
        first_mag, first_signed = quaternion_grip_measure(first, axis)
        second_mag, second_signed = quaternion_grip_measure(second, axis)
        first_grip = normalized_grip(first_signed, first_mag, False, opened=0.0, closed=90.0)
        second_grip = normalized_grip(second_signed, second_mag, False, opened=0.0, closed=90.0)
        self.assertLess(abs(first_grip - second_grip), 0.001)
        body = function_body("float quaternionAngleAlongGripAxisDeg(")
        self.assertIn("GRIP_BEND_AXIS", body)
        self.assertNotIn("dominant", body)
        self.assertNotIn("signedQuaternionAngleDeg", SOURCE)

    def test_quaternion_q_and_minus_q_have_identical_grip_readings(self):
        axis = [math.sqrt(0.5), -math.sqrt(0.5), 0.0]
        q = quaternion_for_axis_angle(axis, 41.0)
        mag_a, signed_a = quaternion_grip_measure(q, axis)
        mag_b, signed_b = quaternion_grip_measure([-component for component in q], axis)
        self.assertAlmostEqual(mag_a, mag_b, places=10)
        self.assertAlmostEqual(signed_a, signed_b, places=10)

    def test_grip_is_monotonic_for_opening_and_closing_in_both_axis_directions(self):
        axis = [1.0, 0.0, 0.0]
        for invert, physical_sign in ((False, 1.0), (True, -1.0)):
            values = []
            for angle in (0.0, 5.0, 15.0, 30.0, 45.0, 60.0):
                q = quaternion_for_axis_angle(axis, physical_sign * angle)
                magnitude, signed = quaternion_grip_measure(q, axis)
                values.append(normalized_grip(signed, magnitude, invert, neutral=(angle == 0.0)))
            self.assertEqual(values[0], 0.0)
            self.assertTrue(all(a <= b for a, b in zip(values, values[1:])))
            self.assertAlmostEqual(values[-1], 1.0)
        update = function_body("void updateRelativeControl(")
        self.assertIn("GRIP_INVERT?-gripAxisAngleDeg:gripAxisAngleDeg", update)
        self.assertIn("quaternionAngleMagnitudeDeg(delta)", update)

    def test_invalid_defaults_and_runtime_faults_prevent_unsafe_commands(self):
        self.assertIn("SERVO_CLAW_STAR_PIN,  -1,-1,-1,-1,-1", SOURCE)
        self.assertIn("VERIFY_SERVO_LIMITS = false", SOURCE)
        self.assertIn("VERIFY_SERVO_PULSE_RANGES = false", SOURCE)
        self.assertIn("pulseMinUs<MIN_PULSE_WIDTH", SOURCE)
        self.assertIn("pulseMaxUs>MAX_PULSE_WIDTH", SOURCE)
        self.assertIn("attachAngle<c.safeMinDeg||attachAngle>c.safeMaxDeg", SOURCE)
        self.assertIn("safeIntMin=(int)ceilf(c.safeMinDeg),safeIntMax=(int)floorf(c.safeMaxDeg)", SOURCE)
        self.assertIn("invalid runtime servo target", function_body("void serviceRunServos("))

    def test_sensor_faults_release_claws_and_disarm_cannot_clear_fault(self):
        release = function_body("void releaseClawTorque(")
        self.assertIn("detachOneTracked(0)", release)
        self.assertIn("detachOneTracked(1)", release)
        self.assertIn("if(state==FAULT)", function_body("void disarm("))
        self.assertNotIn("faultMask=0", function_body("void disarm("))

    def test_boot_and_calibration_never_attach_or_write_servos(self):
        for signature in ("void setup(", "void beginCalibration(", "void finishCalibration("):
            body = function_body(signature)
            self.assertNotRegex(body, r"\.attach\s*\(")
            self.assertNotRegex(body, r"->write\s*\(")
            self.assertNotRegex(body, r"\.write\s*\(")
        self.assertIn("if(state==WARMUP)", function_body("void disarm("))
        self.assertIn("resetStillWindow();validSensorMask=0;lastValidSensorSampleUs=0", function_body("void disarm("))

    def test_cpp_delimiters_are_balanced(self):
        # Structural smoke check only; this is not a substitute for a C++ build.
        stripped = re.sub(r"/\*.*?\*/|//[^\n]*|\"(?:\\.|[^\"\\])*\"|'(?:\\.|[^'\\])*'", "", SOURCE, flags=re.S)
        pairs = {"}": "{", ")": "(", "]": "["}
        stack = []
        for char in stripped:
            if char in "{([":
                stack.append(char)
            elif char in pairs:
                self.assertTrue(stack, f"unexpected {char}")
                self.assertEqual(stack.pop(), pairs[char])
        self.assertFalse(stack)


if __name__ == "__main__":
    unittest.main()
