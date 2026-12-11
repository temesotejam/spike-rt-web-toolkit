"""Small deterministic model of the firmware's line-loss terminal lifecycle.

This models software states only. It cannot model electrical power, brownouts,
hub firmware resets, or physical motor dynamics.
"""
from dataclasses import dataclass


@dataclass
class LineLossLifecycle:
    max_distance_mm: float = 120.0
    max_time_us: int = 3_000_000
    state: str = "RUNNING"
    end_reason: str = "RUNNING"
    left_motor_command: int = 100
    right_motor_command: int = 100
    led_mode: str = "LINE_STATUS"
    display: str = "L"
    hub_powered: bool = True

    def observe_recovery(self, lost_us: int, lost_mm: float) -> None:
        if self.state != "RUNNING":
            return
        if lost_us >= self.max_time_us or lost_mm >= self.max_distance_mm:
            self.state = "LINE_LOST_HOLD"
            self.end_reason = "LINE_LOST"
            self.left_motor_command = 0
            self.right_motor_command = 0
            self.led_mode = "LINE_STATUS"
            self.display = "X"

    def force_short_press(self) -> None:
        if self.state == "LINE_LOST_HOLD":
            self.state = "MENU"
            self.left_motor_command = 0
            self.right_motor_command = 0
            self.led_mode = "OFF"
            self.display = "M"
        elif self.state == "RUNNING":
            self.state = "MENU"
            self.end_reason = "FORCE_SENSOR"
            self.left_motor_command = 0
            self.right_motor_command = 0
            self.led_mode = "OFF"
            self.display = "M"

    def force_long_press(self) -> None:
        self.state = "PROGRAM_EXIT"
        self.end_reason = "PROGRAM_EXIT"
        self.left_motor_command = 0
        self.right_motor_command = 0
        self.display = "E"
