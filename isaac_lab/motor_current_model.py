"""Per-servo current forecast and motor effort for the explicit actuator."""
import json
from pathlib import Path

import torch


MODEL_PATH = Path(__file__).resolve().parent / "configs" / "motor_current_six_terms.json"
MODEL_REVISION = "six_term_current_common_speed_3000_v1"
INPUT_ORDER = ("capped_current_a", "signed_goal_error_raw", "signed_motor_speed_raw_s",
               "estimated_pwm_abs_fraction", "signed_goal_change_raw", "latest_current_a")


class MotorCurrentModel:
    """Forecast the magnitude of servo feedback current at a 20 ms horizon."""

    # Preserve the previous nominal PWM/effort scale and direction crossover.
    nominal_supply_v = (6.8, 6.7, 6.8, 6.75, 6.7, 6.7, 6.7, 6.8, 6.7, 6.8, 6.8, 6.8)
    back_emf_v_per_rad_s = 0.56673325231
    nominal_amp_per_v = 0.14422106232
    nominal_free_speed_rad_s = 6.8 / back_emf_v_per_rad_s

    def __init__(self, *, device, dtype, nm_per_pwm):
        profile = json.loads(MODEL_PATH.read_text(encoding="utf-8"))
        if (profile["revision"] != MODEL_REVISION or profile["motor_id_order"] != "1..12"
                or tuple(profile["input_order"]) != INPUT_ORDER):
            raise ValueError("Incompatible motor current model profile")
        self.slopes = torch.tensor(profile["slopes"], device=device, dtype=dtype)
        self.input_limits = torch.tensor(
            [float("inf") if value is None else value for value in profile["input_limits"]],
            device=device, dtype=dtype,
        )
        self.output_limit_a = profile["output_limit_a"]
        if self.slopes.shape != (12, 6) or self.input_limits.shape != (6,):
            raise ValueError("Incompatible motor current model coefficient layout")
        nominal = torch.tensor(self.nominal_supply_v, device=device, dtype=dtype)
        self.torque_per_amp = 1000.0 * nm_per_pwm / (nominal * self.nominal_amp_per_v)
        self.pwm_per_rad_s = 1000.0 * self.back_emf_v_per_rad_s / nominal

    def predict(self, previous_a, position_error_raw, speed_raw_s, pwm, goal_change_raw):
        """All signals are in physical motor ID order, with signed raw speed."""
        inputs = torch.stack((previous_a, position_error_raw, speed_raw_s,
                              pwm.abs() / 1000.0, goal_change_raw, previous_a), dim=-1)
        limited = torch.clamp(inputs, -self.input_limits, self.input_limits)
        return (limited * self.slopes).sum(dim=-1).clamp(0.0, self.output_limit_a)

    def motor_effort(self, current_a, pwm, velocity_rad_s):
        """Recover shaft torque direction from PWM and speed, without solving supply voltage."""
        direction = torch.sign(pwm - self.pwm_per_rad_s * velocity_rad_s)
        return current_a * self.torque_per_amp * direction
