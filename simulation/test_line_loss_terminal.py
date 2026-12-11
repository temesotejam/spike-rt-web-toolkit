"""Regression guards for the SPIKE-RT line-loss terminal state.

These tests inspect the simulation-branch firmware C source. They are source-level
state-machine checks, not hardware tests and not a physical motor simulation.
"""
from pathlib import Path
import re
import unittest

from simulation.line_loss_lifecycle import LineLossLifecycle

SOURCE = Path(__file__).resolve().parents[1] / "apps/assignments/PID_Line_Tracer_V2/PID_Line_Tracer_V2.c"
CODE = SOURCE.read_text(encoding="utf-8")


def block_after(pattern: str) -> str:
    match = re.search(pattern, CODE)
    if not match:
        raise AssertionError(f"Could not find C source pattern: {pattern}")
    start = CODE.find("{", match.start())
    depth = 0
    for index in range(start, len(CODE)):
        if CODE[index] == "{":
            depth += 1
        elif CODE[index] == "}":
            depth -= 1
            if depth == 0:
                return CODE[start + 1:index]
    raise AssertionError(f"Unclosed C block for pattern: {pattern}")


class LineLossTerminalStateTests(unittest.TestCase):
    def test_recovery_limit_latches_diagnostic_hold_without_breaking_loop(self):
        limit = block_after(
            r"if\s*\(!line_loss_hold\s*&&\s*\(lost_us\s*>=\s*RECOVERY_MAX_US"
        )
        self.assertIn("line_loss_hold = true;", limit)
        self.assertIn("RUN_END_LINE_LOST", limit)
        self.assertIn('hub_display_char(\'X\')', limit)
        self.assertIn("pup_motor_brake(motor_left);", limit)
        self.assertIn("pup_motor_brake(motor_right);", limit)
        self.assertNotIn("break;", limit)

    def test_latched_hold_commands_zero_and_brakes_each_motor(self):
        hold = block_after(r"if\s*\(line_loss_hold\)\s*")
        self.assertIn("recovery_braking = true;", hold)
        self.assertIn("recovery_stage = 6U;", hold)
        self.assertRegex(hold, r"left_speed\s*=\s*right_speed\s*=\s*0")
        command = block_after(
            r"const\s+pbio_error_t\s+left_result\s*=\s*recovery_braking"
        )
        self.assertIn("pup_motor_brake(motor_left)", command)
        self.assertIn("pup_motor_brake(motor_right)", command)

    def test_user_short_press_ends_hold_without_relabeling_as_force_sensor(self):
        force = block_after(r"if\s*\(force_event\s*==\s*FORCE_PRESS_SHORT\)")
        self.assertIn("run_finished = true;", force)
        self.assertIn("if (!line_loss_hold) latest_run_end_reason = RUN_END_FORCE_SENSOR;", force)
        self.assertIn("if (!line_loss_hold) latest_run_error_code = RUN_ERROR_FORCE_SENSOR_SHORT_PRESS;", force)

    def test_led_off_is_menu_transition_not_line_loss_hold_action(self):
        clear = block_after(r"static\s+void\s+clear_line_status_light\s*\(")
        self.assertIn("hub_light_off();", clear)
        hold = block_after(r"if\s*\(line_loss_hold\)\s*")
        self.assertNotIn("hub_light_off", hold)
        menu = block_after(r"static\s+app_mode_t\s+select_mode\s*\(")
        self.assertIn("clear_line_status_light();", menu)

    def test_recovery_limit_remains_bounded(self):
        self.assertRegex(CODE, r"#define\s+RECOVERY_MAX_MM\s+120\.0f")
        self.assertRegex(CODE, r"#define\s+RECOVERY_MAX_US\s+3000000U")



class LineLossLifecycleModelTests(unittest.TestCase):
    def test_recovery_limit_enters_hold_without_powering_off(self):
        model = LineLossLifecycle()
        model.observe_recovery(lost_us=3_000_000, lost_mm=40.0)
        self.assertEqual(model.state, "LINE_LOST_HOLD")
        self.assertEqual(model.end_reason, "LINE_LOST")
        self.assertEqual((model.left_motor_command, model.right_motor_command), (0, 0))
        self.assertEqual(model.display, "X")
        self.assertEqual(model.led_mode, "LINE_STATUS")
        self.assertTrue(model.hub_powered)

    def test_distance_limit_also_enters_hold(self):
        model = LineLossLifecycle()
        model.observe_recovery(lost_us=500_000, lost_mm=120.0)
        self.assertEqual(model.state, "LINE_LOST_HOLD")
        self.assertEqual(model.end_reason, "LINE_LOST")

    def test_menu_transition_can_turn_led_off_without_power_loss(self):
        model = LineLossLifecycle()
        model.observe_recovery(lost_us=3_000_000, lost_mm=20.0)
        model.force_short_press()
        self.assertEqual(model.state, "MENU")
        self.assertEqual(model.end_reason, "LINE_LOST")
        self.assertEqual(model.led_mode, "OFF")
        self.assertTrue(model.hub_powered)

    def test_normal_force_short_press_is_distinct_from_line_loss(self):
        model = LineLossLifecycle()
        model.force_short_press()
        self.assertEqual(model.state, "MENU")
        self.assertEqual(model.end_reason, "FORCE_SENSOR")

    def test_program_exit_is_distinct_from_hub_power_off(self):
        model = LineLossLifecycle()
        model.force_long_press()
        self.assertEqual(model.state, "PROGRAM_EXIT")
        self.assertEqual(model.end_reason, "PROGRAM_EXIT")
        self.assertTrue(model.hub_powered)


if __name__ == "__main__":
    unittest.main(verbosity=2)
