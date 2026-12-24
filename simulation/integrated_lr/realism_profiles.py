"""Optional plant-only hypothesis profiles. No firmware changes.
Legacy defaults are intentionally retained to make historical runs reproducible.
The enhanced profile combines moderate assumptions; none are fitted to a new
physical measurement. Overrides expose uncertainty without changing control."""
from dataclasses import dataclass

@dataclass(frozen=True)
class Model:
    profile: str = "legacy"
    grid_scale: float = 1.0
    line_width_mm: float = 20.0
    deadband_dps: float | None = None
    red_cup_radius_mm: float | None = None
    grid_cup_radius_mm: float | None = None
    mirror_grid_cup: bool = False
    no_tangent: bool = False
    front_extra_mm: float = 0.0
    optical_factor: int = 1
    event_sensor: bool = False
    sensor_phase: int = 0
    motor_stress: bool = False
    read_cost_us: int | None = None
    extra_cycle_us: int = 0
    optical_surround: float | None = None
    color_mix: float = 0.0
    area_surface: bool = False
    field_profile: str = "off"

    def plant_parameters(self, route, disturbance, forward, footprint, geo):
        if self.profile == "legacy":
            p={}
        else:
            # Independent phase, unequal optical widths and sequential API latency.
            # Swap the asymmetry for deterministic scenario coverage.
            sign=-1 if disturbance in ("real_d","real_w","inverse","real_t","real_x") else 1
            p={
                "HOST_REALISM":"1", "HOST_INDEPENDENT_SENSOR_CLOCK":"1",
                "HOST_SENSOR_PERIOD_B_MS":str(9 if sign==1 else 13),
                "HOST_SENSOR_PERIOD_D_MS":str(13 if sign==1 else 9),
                "HOST_SENSOR_DELAY_B_MS":str(4 if sign==1 else 7),
                "HOST_SENSOR_DELAY_D_MS":str(7 if sign==1 else 4),
                "HOST_SENSOR_SIGMA_B_MM":str((footprint-sign*2)/4),
                "HOST_SENSOR_SIGMA_D_MM":str((footprint+sign*2)/4),
                "HOST_RGB_READ_US":"2000", "HOST_CONTROL_JITTER_US":"1500",
                "HOST_SPATIAL_LIGHT":"1", "HOST_LIGHT_TINT":"1.0",
                "HOST_SPEED_RESPONSE_SCALE":".95", "HOST_BRAKE_TAU":".085",
                "HOST_BATTERY_MV":"7600", "HOST_TRACE_INTERVAL_US":"20000",
                "HOST_CUP_YAW_DEG":"0", # do not double-count old cup proxy
                "HOST_CUP_REACTION":".08", "HOST_CUP_SHADOW":"2",
            }
        if self.optical_surround is not None:p["HOST_OPTICAL_SURROUND"]=str(self.optical_surround)
        if self.color_mix:p["HOST_COLOR_MIX"]=str(self.color_mix)
        if self.optical_factor>1:
            p["HOST_OPTICAL_FACTOR"]=str(self.optical_factor)
        if self.event_sensor:
            p.update(HOST_EVENT_SENSOR="1",HOST_SENSOR_PHASE_SEED=str(self.sensor_phase))
        if self.motor_stress:
            # Alternative hypotheses, NOT claimed as measured SPIKE properties.
            p.update(HOST_BREAKAWAY_DPS="4",HOST_ACCEL_LIMIT_DPS2="2200",
                     HOST_TURN_SCRUB="0.06",HOST_REVERSAL_TAU_SCALE="1.35")
        if self.read_cost_us is not None:p["HOST_RGB_READ_US"]=str(self.read_cost_us)
        if self.extra_cycle_us:p["HOST_EXTRA_CYCLE_US"]=str(self.extra_cycle_us)
        if self.deadband_dps is not None or self.profile!="legacy":
            p["HOST_MOTOR_DEADBAND_DPS"]=str(self.deadband_dps if self.deadband_dps is not None else 1)
        red_radius=self.red_cup_radius_mm if self.red_cup_radius_mm is not None else (25 if self.profile!="legacy" else 0)
        grid_radius=self.grid_cup_radius_mm if self.grid_cup_radius_mm is not None else (25 if self.profile!="legacy" else 0)
        if red_radius:
            rx,ry=geo[route]["red"]
            p.update(HOST_RED_CUP_RADIUS_MM=str(red_radius),HOST_RED_CUP_X_PX=str(rx),HOST_RED_CUP_Y_PX=str(ry),HOST_CUP_YAW_DEG="0")
        if grid_radius and (route=="R" or self.mirror_grid_cup):
            # R location comes from the recorded rules diagram. L placement was
            # not confirmed; mirroring is an explicitly opt-in sensitivity test.
            cx=min(geo[route]["xs"]) if route=="R" else max(geo[route]["xs"])
            cy=min(geo[route]["ys"])
            p.update(HOST_GRID_CUP_RADIUS_MM=str(grid_radius),HOST_GRID_CUP_X_PX=str(cx),HOST_GRID_CUP_Y_PX=str(cy))
        if self.no_tangent:p["HOST_NO_TANGENT"]="1"
        if self.front_extra_mm:p["HOST_FRONT_EXTRA_MM"]=str(self.front_extra_mm)
        return p
