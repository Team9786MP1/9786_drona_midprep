"""Independent IMU validation and barometric landing for the Gazebo model.

Ground pressure must be calibrated on the stationary pads before flight is
enabled. No vision, odometry, or simulator truth enters this helper. Pressure
provides vertical feedback only: horizontal braking is a zero velocity request
to Gazebo's onboard velocity controller, not horizontal position feedback.
"""
from collections import deque
import math


def sensor_fresh(t,stamp,timeout):
    """Compare ROS-time sensor ages at nanosecond, not float, precision."""
    if not (math.isfinite(t) and math.isfinite(stamp)):
        return False
    elapsed=round(t*1e9)-round(stamp*1e9)
    return 0<=elapsed<round(timeout*1e9)


def validated_attitude(quaternion,covariance):
    """Reject unavailable, malformed or implausibly scaled IMU attitudes."""
    if (len(quaternion)!=4 or len(covariance)!=9 or covariance[0]<0 or
            not all(math.isfinite(v) for v in tuple(quaternion)+tuple(covariance))):
        raise ValueError('IMU orientation is unavailable or nonfinite')
    length=math.sqrt(sum(v*v for v in quaternion))
    if not .95 <= length <= 1.05:
        raise ValueError('IMU orientation is not a unit quaternion')
    return tuple(v/length for v in quaternion)


class BarometricLanding:
    """Latched bounded descent, stopping after stable pressure at pad height.

    This supports the simulation's native velocity controller, not physical
    Pluto flight firmware. It never sends a motor-disarm command. A lost or
    invalid independent sensor stops descent and reports LANDING_SENSOR_HOLD.
    """
    def __init__(self,*,descent_speed=.18,pressure_timeout=.35,
                 calibration_sec=.75,touchdown_sec=1.0,timeout_cap=.35):
        if not (0 < descent_speed <= .22 and 0 < pressure_timeout <= timeout_cap and
                calibration_sec >= .5 and touchdown_sec >= .5):
            raise ValueError('Invalid landing limits')
        self.descent_speed=descent_speed
        self.pressure_timeout=pressure_timeout
        self.calibration_sec=calibration_sec
        self.touchdown_sec=touchdown_sec
        self.ground_pressure=None
        self.last_pressure_at=None
        self.altitude=None
        self.vertical_speed=0.
        self.samples=deque()
        self.requested=False
        self.landed=False
        self.near_floor_since=None

    def observe_pressure(self,pressure,stamp):
        if (not math.isfinite(pressure) or not 30000 < pressure < 120000 or
                not math.isfinite(stamp)):
            self.last_pressure_at=None
            self.samples.clear()
            self.near_floor_since=None
            return False
        # Delayed valid packets do not supersede a more recent observation.
        if self.last_pressure_at is not None and stamp<=self.last_pressure_at:
            return False
        previous=self.last_pressure_at
        self.last_pressure_at=stamp
        if self.ground_pressure is None:
            # A flight-time clock reset must never recalibrate altitude in air.
            if self.requested:
                return True
            self.samples.append((stamp,pressure))
            while self.samples and stamp-self.samples[0][0]>self.calibration_sec+.05:
                self.samples.popleft()
            values=[p for _,p in self.samples]
            if (len(values)>=10 and stamp-self.samples[0][0]>=self.calibration_sec
                    and max(values)-min(values)<=.6):
                self.ground_pressure=sum(values)/len(values)
                self.altitude=0.
            return True
        height=44330.*(1.-(pressure/self.ground_pressure)**.190294957)
        if previous is not None and self.altitude is not None:
            dt=stamp-previous
            if dt>0:
                # Smooth pressure-derived speed for stable-touchdown detection.
                blend=dt/(.25+dt)
                self.vertical_speed+=(height-self.altitude)/dt*blend-self.vertical_speed*blend
        self.altitude=height
        return True

    def reset_clock(self):
        """Discard time-dependent and preflight calibration on a clock rewind."""
        self.ground_pressure=None
        self.last_pressure_at=None
        self.altitude=None
        self.vertical_speed=0.
        self.samples.clear()
        self.near_floor_since=None

    def ready(self,t):
        return (self.ground_pressure is not None and self.last_pressure_at is not None
                and sensor_fresh(t,self.last_pressure_at,self.pressure_timeout))

    def start(self):
        if not self.requested:
            self.requested=True
            self.near_floor_since=None

    def command(self,t):
        if not self.requested:
            return None
        zero=(0.,0.,0.)
        if not self.ready(t):
            self.near_floor_since=None
            return zero,'LANDING_SENSOR_HOLD'
        if self.landed:
            return zero,'ONBOARD_LANDED'
        if not -.12 <= self.altitude <= 10.:
            self.near_floor_since=None
            return zero,'LANDING_SENSOR_HOLD'
        at_floor=(self.altitude<=.015 and abs(self.vertical_speed)<.06)
        if at_floor:
            if self.near_floor_since is None:self.near_floor_since=t
            if t-self.near_floor_since>=self.touchdown_sec:
                self.landed=True
                return zero,'ONBOARD_LANDED'
        else:
            self.near_floor_since=None
        # Keep a slow downward request near the calibrated pad: this permits
        # actual ground contact rather than hovering just above the floor.
        speed=self.descent_speed if self.altitude>.15 else min(.06,self.descent_speed)
        return (0.,0.,-speed),'ONBOARD_LANDING'
