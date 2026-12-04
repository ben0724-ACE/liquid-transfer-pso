"""Simulate open-cup transport with a conventional S-shaped speed profile."""

from dataclasses import dataclass
from math import ceil, cos, exp, hypot, log, pi, sin, sqrt, tanh


GRAVITY = 9.81  # m/s²
FIRST_MODE_ROOT = 1.84118378134  # First positive root of J₁′ for a circular cup.
MAX_SPEED_M_S = 0.70
MAX_ACCEL_M_S2 = 2.00


@dataclass(frozen=True)
class Cup:
    radius_m: float = 0.040
    liquid_depth_m: float = 0.060
    rim_height_m: float = 0.075
    damping_ratio: float = 0.030
    rim_margin_m: float = 0.003
    ready_band_m: float = 0.001

    @property
    def frequency_rad_s(self):
        wave_number = FIRST_MODE_ROOT / self.radius_m
        return sqrt(GRAVITY * wave_number * tanh(wave_number * self.liquid_depth_m))

    @property
    def excursion_limit_m(self):
        # Keep a small clearance between the moving liquid and the rim.
        return self.rim_height_m - self.liquid_depth_m - self.rim_margin_m


def speed_ramp(time_s, duration_s, top_speed):
    """Return distance, speed and acceleration along a cubic speed ramp."""
    fraction = time_s / duration_s
    position = top_speed * duration_s * (fraction**3 - 0.5 * fraction**4)
    speed = top_speed * (3 * fraction**2 - 2 * fraction**3)
    acceleration = 6 * top_speed * fraction * (1 - fraction) / duration_s
    return position, speed, acceleration


@dataclass(frozen=True)
class MotionProfile:
    distance_m: float
    rise_s: float
    cruise_s: float
    fall_s: float

    @property
    def arrival_s(self):
        return self.rise_s + self.cruise_s + self.fall_s

    @property
    def peak_speed(self):
        # The average speed on either ramp is half the peak speed.
        return self.distance_m / (self.cruise_s + 0.5 * (self.rise_s + self.fall_s))

    @property
    def peak_acceleration(self):
        return 1.5 * self.peak_speed / min(self.rise_s, self.fall_s)

    def sample(self, time_s):
        """Return position, speed and signed acceleration in SI units."""
        if time_s <= 0:
            return 0.0, 0.0, 0.0
        if time_s >= self.arrival_s:
            return self.distance_m, 0.0, 0.0

        top_speed = self.peak_speed
        if time_s < self.rise_s:
            return speed_ramp(time_s, self.rise_s, top_speed)
        if time_s < self.rise_s + self.cruise_s:
            return top_speed * (time_s - 0.5 * self.rise_s), top_speed, 0.0

        # Reuse the ramp with time counted back from arrival for braking.
        distance_left, speed, accel = speed_ramp(
            self.arrival_s - time_s, self.fall_s, top_speed
        )
        return self.distance_m - distance_left, speed, -accel


@dataclass
class Simulation:
    # Rows: time, position, speed, acceleration, wall offset, decay envelope.
    # The envelope is computed only after the carrier stops.
    rows: list
    arrival_s: float
    wait_s: float

    @property
    def ready_s(self):
        return self.arrival_s + self.wait_s

    @property
    def peak_excursion_m(self):
        return max(abs(row[4]) for row in self.rows)


def slosh_step(height, rate, step, decay, omega_squared, forces):
    """Advance one liquid mode with RK4 using start, midpoint and end forcing."""
    start, middle, end = forces

    def slope(q, q_rate, force):
        return force - 2 * decay * q_rate - omega_squared * q

    k1, l1 = rate, slope(height, rate, start)
    k2 = rate + l1 * step / 2
    l2 = slope(height + k1 * step / 2, k2, middle)
    k3 = rate + l2 * step / 2
    l3 = slope(height + k2 * step / 2, k3, middle)
    k4 = rate + l3 * step
    l4 = slope(height + k3 * step, k4, end)
    return (
        height + step / 6 * (k1 + 2 * k2 + 2 * k3 + k4),
        rate + step / 6 * (l1 + 2 * l2 + 2 * l3 + l4),
    )


def simulate(profile, cup, max_step_s=0.002):
    """Return motion and wall elevation. Positive elevation is at the front wall."""
    omega = cup.frequency_rad_s
    decay = cup.damping_ratio * omega
    omega_d = sqrt(omega**2 - decay**2)
    # Under constant acceleration, this gain gives a wall offset of -R*a/g.
    forcing_gain = omega**2 * cup.radius_m / GRAVITY

    arrival = profile.arrival_s
    steps = ceil(arrival / max_step_s)
    step = arrival / steps
    height = height_rate = 0.0
    rows = []
    for index in range(steps):
        time = index * step
        motion = profile.sample(time)
        rows.append((time, *motion, height, None))
        acceleration = (
            motion[2],
            profile.sample(time + step / 2)[2],
            profile.sample(time + step)[2],
        )
        height, height_rate = slosh_step(
            height, height_rate, step, decay, omega**2,
            tuple(-forcing_gain * value for value in acceleration),
        )

    # Wait for the whole decay envelope to fit inside the sealing band.
    # The liquid can cross its resting level several times before then.
    sine_term = (height_rate + decay * height) / omega_d
    arrival_envelope = hypot(height, sine_term)
    wait = (
        log(arrival_envelope / cup.ready_band_m) / decay
        if arrival_envelope > cup.ready_band_m
        else 0.0
    )
    # Keep a short tail for plotting and include the exact seal-ready time.
    stop_offsets = [index * max_step_s for index in range(ceil((wait + 0.6) / max_step_s))]
    stop_offsets = sorted(set([*stop_offsets, wait]))
    for offset in stop_offsets:
        fade = exp(-decay * offset)
        phase = omega_d * offset
        wall_height = fade * (height * cos(phase) + sine_term * sin(phase))
        rows.append((arrival + offset, profile.distance_m, 0.0, 0.0,
                     wall_height, fade * arrival_envelope))

    return Simulation(rows, arrival, wait)
