"""Regression guards for the SPIKE-RT line-loss terminal state.

These tests inspect the simulation-branch firmware C source. They are source-level
state-machine checks, not hardware tests and not a physical motor simulation.
"""
from pathlib import Path
import re
import unittest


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
    def test_recovery_limit_stops_run_not_program(self):
        limit = block_after(r"if\s*\(lost_us\s*>=\s*RECOVERY_MAX_US")
        for token in ("RUN_END_LINE_LOST", "latest_run_end_hrt = now_hrt;",
                      "pup_motor_brake(motor_left);", "pup_motor_brake(motor_right);",
                      "break;"):
            self.assertIn(token, limit)
        self.assertNotIn("ext_tsk", limit)
        self.assertNotIn("clear_latest_run_log", limit)

    def test_no_diagnostic_hold_loop(self):
        self.assertNotIn("line_loss_hold", CODE)

    def test_recovery_limit_remains_bounded(self):
        self.assertRegex(CODE, r"#define\s+RECOVERY_MAX_MM\s+120\.0f")
        self.assertRegex(CODE, r"#define\s+RECOVERY_MAX_US\s+3000000U")

    def test_both_dark_alone_does_not_trigger_line_loss(self):
        match = re.search(r"const bool boundary_lost\s*=\s*(.*?);", CODE, re.S)
        self.assertIsNotNone(match)
        self.assertIn("LINE_STATE_BOTH_WHITE", match.group(1))
        self.assertNotIn("LINE_STATE_BOTH_DARK", match.group(1))

    def test_both_dark_uses_reduced_speed_without_recovery(self):
        self.assertRegex(
            CODE,
            r"if\s*\(\(recovery\s*\|\|\s*both_dark_uncertain\)\s*&&\s*base_speed\s*>\s*LINE_BOTH_DARK_MAX_SPEED\)",
        )

    def test_curve_recovery_alternates_once_after_timeout(self):
        self.assertRegex(CODE, r"#define\s+RECOVERY_CURVE_REVERSE_US\s+900000U")
        self.assertIn("recovery_curve_scan_reversed", CODE)
        self.assertIn("recovery_direction = -recovery_direction;", CODE)
        self.assertIn("recovery_us >= RECOVERY_CURVE_REVERSE_US", CODE)

    def test_curve_recovery_can_follow_confirmed_opposite_edge(self):
        curve = block_after(r"if\s*\(recovery_on_curve\)\s*\{\s*/\* Corner recovery")
        self.assertIn("opposite", curve)
        self.assertIn("side_confidence >= LINE_SIDE_SCAN_CONFIDENCE", curve)
        self.assertIn("recovery_direction = (float)line_side", curve)

    def test_both_dark_holds_last_reliable_error(self):
        self.assertRegex(
            CODE,
            r"else if\s*\(boundary_lost\s*\|\|\s*transition_uncertain\s*\|\|\s*both_dark_uncertain\)",
        )


class SyslogFormatTests(unittest.TestCase):
    def test_literal_syslog_formats_match_toppers_supported_subset(self):
        calls = re.findall(r'\bsyslog\s*\(\s*[^,]+,\s*((?:"(?:\\.|[^"\\])*"\s*)+)', CODE)
        self.assertGreater(len(calls), 0)
        for fmt in calls:
            with self.subTest(fmt=fmt):
                specs = re.findall(r'%(?:%|[0-9]*[ltT]?[duxXpcs])', fmt)
                self.assertNotIn("%", re.sub(r'%(?:%|[0-9]*[ltT]?[duxXpcs])', "", fmt))
                self.assertLessEqual(sum(spec != "%%" for spec in specs), 5)


if __name__ == "__main__":
    unittest.main(verbosity=2)
