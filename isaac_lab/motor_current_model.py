"""Fitted servo-current magnitude and shaft torque for the explicit actuator."""
import json
import math
from pathlib import Path

import torch


MODEL_PATH = Path(__file__).with_name("configs") / "motor_current_42_terms.json"
MODEL_REVISION = "recorded_pid_current_partial_strength_42_v1"
COEFFICIENT_ORDER = (
    "signed_error", "signed_speed", "absolute_duty", "signed_goal_change",
    "error_excess_and_duty", "high_duty_slow", "error_duty_slow", "high_duty_squared",
    "error_excess", "sustained_overload", "rising_overload", "wrong_direction_load",
    "high_duty_goal_change", "drive_speed_drop", "drive_error_growth", "high_error_duty_rise",
    "sustained_slow_load", "stalled_closing", "prior_drive", "pose_drive",
    "pose_squared_drive", "applied_drive_slow", "applied_drive_error", "applied_drive_transition",
    "integrated_load", "earlier_error_duty", "all_motor_pwm_squares", "all_large_pwm_share",
    "whole_effort_history", "other_recent_effort_change", "high_drive_small_travel_20ms",
    "high_drive_small_travel_60ms", "error_drive_small_travel_20ms", "hold_drive_small_travel",
    "same_leg_stalled_drive", "scheduled_support_drive", "scheduled_swing_drive",
    "after_planned_touchdown", "cross_phase_burden", "raw_prior_current", "capped_prior_current",
)


class MotorCurrentModel:
    """Evaluate the fitted 20 ms forecast in physical motor ID order."""

    torque_per_amp = 0.765
    nominal_free_speed_rad_s = 6.8 / 0.56673325231

    def __init__(self, *, device, dtype, control_period_s, zero_pwm_brake_fraction=0.0,
                 active_brake_nm_s_rad_by_motor=None):
        if not 0.0 <= zero_pwm_brake_fraction <= 1.0:
            raise ValueError("Zero-PWM brake fraction must be between 0 and 1")
        self.zero_pwm_brake_fraction = zero_pwm_brake_fraction
        self.active_brake_nm_s_rad = None
        if active_brake_nm_s_rad_by_motor is not None:
            coefficients = tuple(active_brake_nm_s_rad_by_motor)
            if len(coefficients) != 12 or any(not math.isfinite(v) or v < 0 for v in coefficients):
                raise ValueError("Expected 12 finite, nonnegative motor brake coefficients")
            if any(coefficients):
                if zero_pwm_brake_fraction:
                    raise ValueError("Use one electrical brake model at a time")
                self.active_brake_nm_s_rad = torch.tensor(coefficients, device=device, dtype=dtype)
        profile = json.loads(MODEL_PATH.read_text(encoding="utf-8"))
        if (profile["revision"] != MODEL_REVISION or profile["motor_id_order"] != "1..12"
                or tuple(profile["coefficient_order"]) != COEFFICIENT_ORDER):
            raise ValueError("Incompatible motor current model profile")
        self.coefficients = torch.tensor(profile["coefficients"], device=device, dtype=dtype)
        if self.coefficients.shape != (12, len(COEFFICIENT_ORDER)) or not self.coefficients.isfinite().all():
            raise ValueError("Invalid motor current model coefficients")
        self.output_limit_a = profile["output_limit_a"]
        self.basis = profile["basis"]
        self.peak = profile["peak"]
        if self.peak["profile"] != "exponential":
            raise ValueError("Unsupported motor current correction profile")
        # The extra slot covers a reset refresh between two regular PID ticks.
        self.history_samples = math.ceil(0.100 / control_period_s) + 1
        # Scale for the optional zero-PWM brake model.
        nominal_v = torch.tensor(
            (6.8, 6.7, 6.8, 6.75, 6.7, 6.7, 6.7, 6.8, 6.7, 6.8, 6.8, 6.8),
            device=device, dtype=dtype,
        )
        self.pwm_per_rad_s = 1000.0 * 0.56673325231 / nominal_v

    def new_history(self, motors):
        num_envs, num_motors = motors.shape
        window = (num_envs, self.history_samples, num_motors)
        return {
            "age_ms": motors.new_full(window[:2], torch.inf),
            "positions": motors.new_zeros(window),
            "pwm": motors.new_zeros(window),
            "error": torch.zeros_like(motors),
            "speed": torch.zeros_like(motors),
            "overload_mean": torch.zeros_like(motors),
            "travel_60": torch.zeros_like(motors),
            "valid_60": torch.zeros((num_envs, 1), device=motors.device, dtype=torch.bool),
            "travel_increases": torch.zeros_like(motors, dtype=torch.long),
            "peak_active": torch.zeros_like(motors, dtype=torch.bool),
            "peak_ms": torch.zeros_like(motors),
        }

    @staticmethod
    def _window_travel(path, age_ms, anchor_ms, window_ms):
        # Include the distance traveled since the last sample at or before the cutoff.
        valid = age_ms.isfinite()
        coverage = (valid & (age_ms >= window_ms - 1.e-4)).any(dim=1, keepdim=True)
        intervals = valid & (anchor_ms < window_ms - 1.e-4)
        return (path * intervals.unsqueeze(-1)).sum(dim=1), coverage

    def _drive(self, duty):
        knee = self.basis["duty_knee"]
        return (duty - knee).clamp_min(0) / (1 - knee)

    def features(self, position, error, speed, pwm, goal_change, previous_error, previous_speed,
                 previous_pwm, applied_pwm, previous_integral, pid_error, overload_mean, previous_overload, travel_20,
                 valid_20, travel_60, valid_60, held_fraction, leg_phase, duty_factor, previous_a):
        """Assemble the fixed fitted basis from aligned current and history samples."""
        cfg = self.basis
        duty = (pwm.abs() / 1000).clamp_max(1)
        previous_duty = (previous_pwm.abs() / 1000).clamp_max(1)
        excess = (error.abs() - cfg["error_knee"]).clamp_min(0) / 100
        drive = self._drive(duty)
        overload = drive * excess
        slow = (1 + (speed / cfg["slow_scale"]).square()).reciprocal()
        arrival = (applied_pwm.abs() / 1000).clamp_max(1)
        pose = (position - 2048) / 600
        small_20 = (1 - travel_20 / cfg["short_travel_cap"]).clamp(0, 1) * valid_20
        small_60 = (1 - travel_60 / cfg["long_travel_cap"]).clamp(0, 1) * valid_60
        aim = drive * small_20
        other_same_leg_aim = aim.reshape(-1, 4, 3).sum(dim=-1).repeat_interleave(3, dim=-1) - aim
        leg_overload = overload.reshape(-1, 4, 3).sum(dim=-1).repeat_interleave(3, dim=-1)
        all_overload = overload.sum(dim=-1, keepdim=True)
        overload_change = overload - previous_overload
        other_change = (overload_change.sum(dim=-1, keepdim=True) - overload_change).clamp_min(0)
        support = leg_phase < duty_factor
        aggregate_knee = cfg["aggregate_pwm_knee"]
        # Feature anchors fall back to the first sample, whereas previous PID
        # diagnostics are zero before the first PID output.
        has_previous = previous_speed.isfinite()
        speed_anchor = torch.where(has_previous, previous_speed, speed)
        error_anchor = torch.where(has_previous, previous_error, error)
        duty_anchor = torch.where(has_previous, previous_duty, duty)
        features = {
            "signed_error": error.clamp(-cfg["error_cap"], cfg["error_cap"]) / 100,
            "signed_speed": speed / 1000,
            "absolute_duty": duty,
            "signed_goal_change": goal_change.clamp(-cfg["change_cap"], cfg["change_cap"]) / 100,
            "error_excess_and_duty": overload,
            "high_duty_slow": drive * slow,
            "error_duty_slow": overload * slow,
            "high_duty_squared": drive.square(),
            "error_excess": excess,
            "sustained_overload": overload_mean,
            "rising_overload": (overload - overload_mean).clamp_min(0),
            "wrong_direction_load": overload * (-error.sign() * speed / 1000).clamp(0, 1),
            "high_duty_goal_change": drive * goal_change.abs().clamp_max(160) / 100,
            "drive_speed_drop": drive * ((speed_anchor.abs() - speed.abs()) / 1000).clamp(0, 2),
            "drive_error_growth": drive * ((error.abs() - error_anchor.abs()) / 100).clamp(0, 3),
            "high_error_duty_rise": excess * (duty - duty_anchor).clamp_min(0),
            "sustained_slow_load": overload_mean * slow,
            "stalled_closing": drive * (error.sign() * (speed_anchor - speed) / 1000).clamp(0, 2),
            "prior_drive": self._drive(duty_anchor),
            "pose_drive": pose * drive,
            "pose_squared_drive": pose.square() * drive,
            "applied_drive_slow": arrival * slow,
            "applied_drive_error": arrival * excess,
            "applied_drive_transition": (duty - arrival).clamp_min(0) * excess,
            "integrated_load": previous_integral.abs().clamp_max(100) / 100 * drive,
            "earlier_error_duty": pid_error.abs().clamp_max(450) / 100 * drive,
            "all_motor_pwm_squares": duty.square().mean(dim=-1, keepdim=True).expand_as(duty),
            "all_large_pwm_share": ((duty - aggregate_knee) / (1 - aggregate_knee)).clamp(0, 1)
                .mean(dim=-1, keepdim=True).expand_as(duty),
            "whole_effort_history": overload_mean.mean(dim=-1, keepdim=True).expand_as(duty),
            "other_recent_effort_change": other_change / 12,
            "high_drive_small_travel_20ms": aim,
            "high_drive_small_travel_60ms": drive * small_60,
            "error_drive_small_travel_20ms": overload * small_20,
            "hold_drive_small_travel": aim * held_fraction,
            "same_leg_stalled_drive": other_same_leg_aim,
            "scheduled_support_drive": drive * support,
            "scheduled_swing_drive": drive * ~support,
            "after_planned_touchdown": drive * torch.exp(-leg_phase / cfg["touchdown_decay"]),
            "cross_phase_burden": (all_overload - leg_overload) * support,
            "raw_prior_current": previous_a,
            "capped_prior_current": previous_a.clamp_max(self.peak["prior_current_cap"]),
        }
        return torch.stack([features[name] for name in COEFFICIENT_ORDER], dim=-1)

    def predict(self, history, *, position, error, speed, pwm, goal_change, applied_pwm, previous_integral,
                elapsed_ms, leg_phase, duty_factor, previous_a, update):
        """Forecast current and advance causal history for the selected environments."""
        age_ms = history["age_ms"] + elapsed_ms
        have_history = age_ms[:, :1].isfinite()
        younger_ms = torch.cat((torch.zeros_like(elapsed_ms), age_ms[:, :-1]), dim=1)
        samples = torch.cat((position.unsqueeze(1), history["positions"]), dim=1)
        path = torch.diff(samples, dim=1).abs()
        travel_20, valid_20 = self._window_travel(path, age_ms, younger_ms, 20)
        travel_60, valid_60 = self._window_travel(path, age_ms, younger_ms, 60)
        previous_pwm = history["pwm"][:, 0]
        high_same_direction = ((history["pwm"].abs() >= self.basis["ramp_history_pwm"])
                               & (history["pwm"] * previous_pwm.unsqueeze(1) > 0))
        contiguous = (~high_same_direction).cumsum(dim=1) == 0
        interval_ms = torch.where(age_ms.isfinite(), age_ms.clamp_max(100) - younger_ms.clamp_max(100), 0)
        held_fraction = (interval_ms.unsqueeze(-1) * contiguous).sum(dim=1) / 100
        held_fraction *= interval_ms.sum(dim=1, keepdim=True) >= 85

        speed = speed.nan_to_num().clamp(-3000, 3000)
        drive = self._drive((pwm.abs() / 1000).clamp_max(1))
        overload = drive * (error.abs() - self.basis["error_knee"]).clamp_min(0) / 100
        previous_error = history["error"]
        previous_overload = (self._drive((previous_pwm.abs() / 1000).clamp_max(1))
                             * (previous_error.abs() - self.basis["error_knee"]).clamp_min(0) / 100)
        previous_overload = torch.where(have_history, previous_overload, overload)
        decay = torch.exp(-elapsed_ms / self.basis["history_ms"])
        overload_mean = torch.where(have_history, torch.lerp(overload, history["overload_mean"], decay), overload)

        peak = self.peak
        known_travel = history["valid_60"]
        increases = torch.where(known_travel & valid_60 & (travel_60 > history["travel_60"]),
                                history["travel_increases"] + 1, 0)
        motion_gate = valid_60 & ((travel_60 <= peak["ramp_travel"])
                                  | (known_travel & (increases < peak["motion_increases"])))
        strength = torch.minimum(
            (pwm.abs() - peak["pwm_start_raw"]) / (peak["pwm_full_raw"] - peak["pwm_start_raw"]),
            (error.abs() - peak["error_start_raw"]) / (peak["error_full_raw"] - peak["error_start_raw"]),
        ).clamp(0, 1) * motion_gate
        active = strength > 0
        peak_ms = torch.where(active & history["peak_active"] & (pwm * previous_pwm > 0),
                              history["peak_ms"] + elapsed_ms, 0).clamp_max(peak["ramp_time_ms"])
        seed = peak["initial_progress_equivalent_ms"] / peak["ramp_time_ms"]
        progress = seed + (1 - seed) * peak_ms / peak["ramp_time_ms"]
        ramp = (peak["ramp_cap"] / math.expm1(peak["k"])) * torch.expm1(peak["k"] * progress) * strength

        inputs = self.features(
            position, error, speed, pwm, goal_change, previous_error,
            torch.where(have_history, history["speed"], torch.inf), previous_pwm, applied_pwm,
            previous_integral, previous_error,
            overload_mean, previous_overload, travel_20, valid_20, travel_60, valid_60,
            held_fraction, leg_phase, duty_factor, previous_a,
        )
        predicted = ((inputs * self.coefficients).sum(dim=-1) + ramp).clamp(0, self.output_limit_a)

        history["age_ms"] = torch.where(update, younger_ms, history["age_ms"])
        history["positions"] = torch.where(update.unsqueeze(-1), samples[:, :-1], history["positions"])
        next_pwm = torch.cat((pwm.unsqueeze(1), history["pwm"][:, :-1]), dim=1)
        history["pwm"] = torch.where(update.unsqueeze(-1), next_pwm, history["pwm"])
        for name, value in (("error", error), ("speed", speed), ("overload_mean", overload_mean),
                            ("travel_60", travel_60), ("valid_60", valid_60), ("travel_increases", increases),
                            ("peak_active", active), ("peak_ms", peak_ms)):
            history[name] = torch.where(update, value, history[name])
        return predicted

    def motor_effort(self, current_a, pwm, velocity_rad_s):
        """Convert feedback-current magnitude to signed servo output-shaft torque."""
        fitted_torque = current_a * self.torque_per_amp * pwm.sign()
        if self.active_brake_nm_s_rad is not None:
            return fitted_torque - self.active_brake_nm_s_rad * velocity_rad_s
        if self.zero_pwm_brake_fraction == 0.0:
            return fitted_torque

        # An ideal short of the winding lets back EMF drive a reverse current.
        # Estimate 3 ohm from the C001 rated test point of 2 A stall at 6 V.
        # Use 6.8 V as the existing crossover's nominal voltage reference.
        brake_current = velocity_rad_s * self.pwm_per_rad_s * (6.8 / (1000.0 * 3.0))
        brake_torque = -self.zero_pwm_brake_fraction * self.torque_per_amp * brake_current
        # The fitted current is a servo feedback estimate, not a second winding current.
        return torch.where(pwm == 0, brake_torque, fitted_torque)
