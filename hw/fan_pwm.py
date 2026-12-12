"""GPIO12 PWM Fan Driver with strict safety limits and guaranteed shutdown.

Supports:
1. Linux sysfs Hardware PWM (`/sys/class/pwm/pwmchip*/pwm0`) when `dtoverlay pwm pin=12 func=4` is loaded
2. `lgpio.tx_pwm` fallback on BCM12 at FAN_PWM_FREQ_HZ (250 Hz) when sysfs PWM is unavailable
3. Dry-run / simulation mode (`dry_run=True`) for unit testing without hardware actuation

All limits come exclusively from `hw/limits.py` (AGENTS.md section 3-2).
"""

from __future__ import annotations

import atexit
from pathlib import Path
import time

from hw.limits import (
    FAN_GPIO_BCM,
    FAN_MAX_DUTY,
    FAN_MAX_SLEW_PER_STEP,
    REFERENCE_RATE_HZ,
    FAN_MIN_DUTY,
    FAN_PWM_FREQ_HZ,
    clamp,
)


class FanPWMDriver:
    def __init__(
        self,
        gpio_bcm: int = FAN_GPIO_BCM,
        freq_hz: int = FAN_PWM_FREQ_HZ,
        dry_run: bool = False,
        prefer_hardware_pwm: bool = True,
        rate_hz: float = REFERENCE_RATE_HZ,
    ):
        # Per-step slew scales with the loop rate so the limit in duty/s never changes
        self.max_slew_per_step = FAN_MAX_SLEW_PER_STEP * REFERENCE_RATE_HZ / float(rate_hz)
        self.gpio_bcm = gpio_bcm
        self.freq_hz = freq_hz
        self.dry_run = dry_run
        self.backend = "dry_run" if dry_run else "uninitialized"
        self._current_duty = 0.0
        self._closed = False
        self._lgpio_handle: int | None = None
        self._sysfs_pwm_dir: Path | None = None

        if not self.dry_run:
            if prefer_hardware_pwm and self._try_init_sysfs_pwm():
                self.backend = "sysfs_hw_pwm"
            else:
                self._init_lgpio_pwm()
                self.backend = "lgpio_pwm"
            atexit.register(self.close)

    def _try_init_sysfs_pwm(self) -> bool:
        """Use kernel hardware PWM0 on BCM12 if /sys/class/pwm/pwmchip* is exported and writable."""
        pwm_root = Path("/sys/class/pwm")
        if not pwm_root.exists():
            return False
        for chip in sorted(pwm_root.glob("pwmchip*")):
            pwm0 = chip / "pwm0"
            try:
                if not pwm0.exists():
                    (chip / "export").write_text("0\n", encoding="utf-8")
                    time.sleep(0.05)
                period_ns = int(round(1_000_000_000 / self.freq_hz))
                (pwm0 / "duty_cycle").write_text("0\n", encoding="utf-8")
                (pwm0 / "period").write_text(f"{period_ns}\n", encoding="utf-8")
                (pwm0 / "enable").write_text("1\n", encoding="utf-8")
                self._sysfs_pwm_dir = pwm0
                return True
            except Exception:
                continue
        return False

    def _init_lgpio_pwm(self) -> None:
        import lgpio

        self._lgpio = lgpio
        self._lgpio_handle = lgpio.gpiochip_open(0)
        lgpio.gpio_claim_output(self._lgpio_handle, self.gpio_bcm, 0)
        lgpio.tx_pwm(self._lgpio_handle, self.gpio_bcm, self.freq_hz, 0.0)

    @property
    def current_duty(self) -> float:
        return self._current_duty

    def set_duty(self, requested_duty: float, apply_slew_limit: bool = True) -> tuple[float, bool]:
        """Set fan PWM duty in [0.0, 1.0] respecting hw/limits.py bounds and slew limit.

        Returns:
            (applied_duty, was_clipped)
        """
        if self._closed:
            raise RuntimeError("FanPWMDriver is already closed")

        duty, was_clipped = clamp(requested_duty, FAN_MIN_DUTY, FAN_MAX_DUTY, name="fan_duty")
        if apply_slew_limit and duty > 0.0:
            delta = duty - self._current_duty
            if delta > self.max_slew_per_step:
                duty = self._current_duty + self.max_slew_per_step
            elif delta < -self.max_slew_per_step:
                duty = self._current_duty - self.max_slew_per_step

        self._apply_raw_duty(duty)
        self._current_duty = duty
        return duty, was_clipped

    def emergency_stop(self) -> None:
        """Immediately force fan PWM output to 0.0 bypassing slew limiter."""
        if not self._closed:
            self._apply_raw_duty(0.0)
            self._current_duty = 0.0

    def _apply_raw_duty(self, duty: float) -> None:
        if self.dry_run:
            return
        if self.backend == "sysfs_hw_pwm" and self._sysfs_pwm_dir is not None:
            period_ns = int(round(1_000_000_000 / self.freq_hz))
            duty_ns = max(0, min(period_ns, int(round(duty * period_ns))))
            (self._sysfs_pwm_dir / "duty_cycle").write_text(f"{duty_ns}\n", encoding="utf-8")
        elif self.backend == "lgpio_pwm" and self._lgpio_handle is not None:
            self._lgpio.tx_pwm(self._lgpio_handle, self.gpio_bcm, self.freq_hz, round(duty * 100.0, 3))

    def close(self) -> None:
        if self._closed:
            return
        try:
            self._apply_raw_duty(0.0)
            self._current_duty = 0.0
            if self.backend == "sysfs_hw_pwm" and self._sysfs_pwm_dir is not None:
                try:
                    (self._sysfs_pwm_dir / "enable").write_text("0\n", encoding="utf-8")
                except Exception:
                    pass
            elif self.backend == "lgpio_pwm" and self._lgpio_handle is not None:
                try:
                    self._lgpio.tx_pwm(self._lgpio_handle, self.gpio_bcm, self.freq_hz, 0.0)
                    self._lgpio.gpio_write(self._lgpio_handle, self.gpio_bcm, 0)
                    self._lgpio.gpio_free(self._lgpio_handle, self.gpio_bcm)
                    self._lgpio.gpiochip_close(self._lgpio_handle)
                except Exception:
                    pass
        finally:
            self._closed = True
