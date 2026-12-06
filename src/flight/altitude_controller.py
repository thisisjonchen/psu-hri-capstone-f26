"""Height P and climb-rate PI control with a thrust curve and tilt compensation."""
from __future__ import division

import math

from flight.settings import load_flight_settings


TAKEOFF_DECELERATION_S = 1.0


class AltitudeController(object):
    def __init__(self, hover_throttle=1510.0, takeoff_throttle=1490.0,
                 throttle_range=(1200.0, 1700.0), height_p=0.8, rate_p=1.43,
                 rate_i=0.71, rate_i_limit=0.71, climb_limit=0.3, descent_limit=0.2,
                 takeoff_rate=0.10, thrust_expo=0.65, max_boost_tilt_deg=10.0,
                 takeoff_throttle_ramp_s=2.0, landing_rate=0.15, landing_final_rate=0.10,
                 landing_slow_height_m=0.15, flight_settings=None, landing_final_rate_i=None,
                 landing_throttle_trim_us=None, landing_throttle_trim_full_height_m=None,
                 landing_throttle_trim_start_height_m=None,
                 landing_downward_correction_limit=None):
        flight = load_flight_settings() if flight_settings is None else flight_settings
        altitude = flight.get('altitude', {})
        if landing_final_rate_i is None:
            landing_final_rate_i = altitude.get('landing_final_rate_i', rate_i)
        if landing_throttle_trim_us is None:
            landing_throttle_trim_us = altitude.get('landing_throttle_trim_us', 0.0)
        if landing_throttle_trim_full_height_m is None:
            landing_throttle_trim_full_height_m = altitude.get('landing_throttle_trim_full_height_m', 0.0)
        if landing_throttle_trim_start_height_m is None:
            landing_throttle_trim_start_height_m = altitude.get('landing_throttle_trim_start_height_m',
                                                              landing_slow_height_m)
        if landing_downward_correction_limit is None:
            landing_downward_correction_limit = rate_i_limit
        lower, upper = throttle_range
        values = (hover_throttle, takeoff_throttle, lower, upper, height_p, rate_p, rate_i_limit,
                  climb_limit, descent_limit, takeoff_rate, max_boost_tilt_deg,
                  takeoff_throttle_ramp_s, landing_rate, landing_final_rate, landing_slow_height_m,
                  landing_throttle_trim_start_height_m)
        if (not all(not math.isnan(v) and not math.isinf(v) and v > 0 for v in values)
                or not 0 <= rate_i < float('inf')
                or not 0 <= landing_final_rate_i < float('inf')
                or not rate_i_limit <= landing_downward_correction_limit < float('inf')
                or (landing_downward_correction_limit > rate_i_limit
                    and not 0 <= landing_throttle_trim_full_height_m < landing_slow_height_m)
                or not 1000 < lower < min(hover_throttle, takeoff_throttle) <= max(hover_throttle, takeoff_throttle) < upper <= 2000
                or not 0 <= landing_throttle_trim_us <= hover_throttle - lower
                or (landing_throttle_trim_us
                    and not 0 <= landing_throttle_trim_full_height_m < landing_throttle_trim_start_height_m)
                or not 0 <= thrust_expo < 1 or not max_boost_tilt_deg < 90
                or landing_final_rate > landing_rate):
            raise ValueError('Invalid altitude controller settings')
        self.hover_throttle, self.takeoff_throttle = hover_throttle, takeoff_throttle
        self.throttle_range = throttle_range
        self.height_p, self.rate_p = height_p, rate_p
        self.rate_i, self.rate_i_limit = rate_i, rate_i_limit
        self.climb_limit, self.descent_limit = climb_limit, descent_limit
        self.takeoff_rate = takeoff_rate
        self.takeoff_throttle_ramp_s = takeoff_throttle_ramp_s
        self.landing_rate, self.landing_final_rate = landing_rate, landing_final_rate
        self.landing_slow_height_m = landing_slow_height_m
        self.landing_final_rate_i = landing_final_rate_i
        self.landing_extra_downward_correction = landing_downward_correction_limit - rate_i_limit
        self.thrust_expo = thrust_expo
        self.min_boost_cos = math.cos(math.radians(max_boost_tilt_deg))
        self.gravity = flight['gravity_m_s2']
        self.max_floor_height = flight['max_floor_height_m']
        self.landing_throttle_trim_start_height_m = landing_throttle_trim_start_height_m
        self.landing_throttle_trim_full_height_m = landing_throttle_trim_full_height_m
        hover_thrust = self.thrust(hover_throttle)
        trim_thrust = self.thrust(hover_throttle - landing_throttle_trim_us)
        self.landing_trim_acceleration = min(rate_i_limit, self.gravity * (1 - trim_thrust / hover_thrust))
        self.reset()

    def reset(self):
        self.integral = 0.0
        self.time = None
        self.takeoff = None
        self.landing_ground = None
        self.target = None

    def start_takeoff(self, height, now):
        """Ramp the target up from the current height."""
        self.reset()
        self.takeoff = (now, height)

    def cancel_takeoff(self):
        self.takeoff = None

    def start_landing(self, ground_height):
        if not 0 <= ground_height <= self.max_floor_height:
            raise ValueError('Landing requires a valid preflight floor height')
        self.takeoff = None
        self.landing_ground = ground_height

    def cancel_landing(self):
        self.landing_ground = None

    def thrust(self, throttle):
        """Approximate thrust from RC throttle; Betaflight also scales and mixes it."""
        a = (throttle - 1000.0) / 1000.0
        return (1 - self.thrust_expo) * a + self.thrust_expo * a * a

    def throttle(self, thrust):
        e = self.thrust_expo
        a = thrust if e == 0 else ((e - 1) + math.sqrt((1 - e) ** 2 + 4 * e * max(0.0, thrust))) / (2 * e)
        return 1000.0 + 1000.0 * a

    def step(self, desired_height, height, climb_rate, tilt_cos, now):
        """Return the throttle command for the measured height and climb rate (m, m/s)."""
        dt = 0.0 if self.time is None else max(0.0, now - self.time)
        self.time = now
        hover = self.hover_throttle
        self.target = desired_height
        feed_forward = 0.0
        if self.takeoff is not None:
            started, start = self.takeoff
            elapsed = max(0.0, now - started)
            progress = min(1.0, elapsed / self.takeoff_throttle_ramp_s)
            hover = self.takeoff_throttle + (self.hover_throttle - self.takeoff_throttle) * progress
            cruise_time = max(0.0, desired_height - start) / self.takeoff_rate
            deceleration = min(TAKEOFF_DECELERATION_S, cruise_time)
            brake_at = cruise_time - 0.5 * deceleration
            remaining = brake_at + deceleration - elapsed
            if elapsed < brake_at:
                self.target = start + self.takeoff_rate * elapsed
                feed_forward = self.takeoff_rate
            elif remaining > 0.0:
                # The climb feed-forward is the slope of the height target.
                feed_forward = self.takeoff_rate * remaining / deceleration
                self.target = desired_height - 0.5 * feed_forward * remaining
            elif progress >= 1.0:
                self.takeoff = None
        rate_target = max(-self.descent_limit, min(self.climb_limit,
                                                    feed_forward + self.height_p * (self.target - height)))
        rate_i = self.rate_i
        landing_trim = 0.0
        downward_limit = self.rate_i_limit
        if self.landing_ground is not None:
            self.target = self.landing_ground
            descent = self.landing_rate
            clearance = height - self.landing_ground
            if clearance <= self.landing_slow_height_m:
                descent = self.landing_final_rate
                rate_i = self.landing_final_rate_i
                if self.landing_extra_downward_correction:
                    span = self.landing_slow_height_m - self.landing_throttle_trim_full_height_m
                    progress = min(1., (self.landing_slow_height_m - clearance) / span)
                    downward_limit += self.landing_extra_downward_correction * progress**2 * (3. - 2. * progress)
            trim_start = self.landing_throttle_trim_start_height_m
            if self.landing_trim_acceleration and clearance < trim_start:
                trim_span = trim_start - self.landing_throttle_trim_full_height_m
                progress = min(1., (trim_start - clearance) / trim_span)
                landing_trim = self.landing_trim_acceleration * progress**2 * (3. - 2. * progress)
            rate_target = -min(self.descent_limit, descent)
        rate_error = rate_target - climb_rate
        previous = self.integral
        # Include the trim in the downward correction limit and keep the integral out of saturation.
        self.integral = max(landing_trim - downward_limit, min(self.rate_i_limit,
                                                                 self.integral + rate_i * rate_error * dt))
        acceleration = self.rate_p * rate_error + self.integral - landing_trim
        command = self.throttle(self.thrust(hover) * (1 + acceleration / self.gravity))
        # Tilt compensation assumes thrust is proportional to squared throttle above idle.
        command = 1000.0 + (command - 1000.0) / math.sqrt(max(self.min_boost_cos, min(1.0, tilt_cos)))
        lower, upper = self.throttle_range
        if (command > upper and rate_error > 0) or (command < lower and rate_error < 0):
            self.integral = previous  # Anti-windup: do not integrate into saturation.
        return max(lower, min(upper, command))
