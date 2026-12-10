"""Deterministic motion controller; no ROS or hardware dependencies."""
from dataclasses import dataclass
import math
import uuid

from tag_distance_mission.route import DEFAULT_ROUTE, validate_route
from tag_distance_mission.reflector import MODES, observed_tag


@dataclass(frozen=True)
class Settings:
    route: tuple = DEFAULT_ROUTE
    segment_m: float = .5
    reference_mode: str = 'tag_station'
    round_trip: bool = False
    external_capture: bool = False
    capture_start_tag: int = 16
    capture_motion_position_tolerance_m: float = .03
    capture_motion_heading_tolerance_rad: float = .08
    capture_motion_linear_mps: float = .03
    capture_motion_angular_radps: float = .08
    turnaround_tag: int = 1
    return_speed_mps: float = .2
    return_end_slow_distance_m: float = .30
    return_home_search_speed_mps: float = .04
    return_home_search_extra_m: float = .10
    return_home_search_timeout_sec: float = 20.
    return_home_capture_m: float = .07
    reflector_camera_x_m: float = -.39
    reflector_camera_y_m: float = 0.
    compensate_station_offset: bool = True
    use_taught_parking: bool = False
    taught_approach_m: float = .10
    taught_forward_tolerance_m: float = .02
    taught_trim_step_m: float = .05
    taught_trim_speed_mps: float = .04
    taught_reverse_max_m: float = .10
    taught_max_trim_steps: int = 10
    taught_trim_timeout_sec: float = 8.
    intermediate_stop_m: float = 0.
    intermediate_dwell_sec: float = 5.
    cruise_mps: float = .2
    minimum_mps: float = .015
    slow_distance_m: float = .10
    stop_allowance_m: float = .008
    station_tolerance_m: float = .05
    max_start_error_m: float = .15
    max_lateral_m: float = .04
    max_heading_rad: float = .174533
    dwell_sec: float = 5.
    settle_sec: float = .5
    stopped_mps: float = .005
    stopped_radps: float = .02
    sensor_timeout_sec: float = .3
    pose_timeout_sec: float = .5
    tag_wait_sec: float = 30.
    travel_timeout_sec: float = 60.
    tag_samples: int = 8
    tag_spread_m: float = .01
    max_angular_radps: float = .5
    reverse_max_angular_radps: float = .15
    reverse_angular_accel_radps2: float = .3
    reverse_center_gain: float = .002
    reverse_front_heading_gain: float = .003
    reverse_yaw_damping: float = .25
    reverse_heading_filter_sec: float = .1
    reverse_heading_guidance_filter_sec: float = .1
    reverse_heading_confirm_samples: int = 3
    reverse_heading_correction_limit_radps: float = .01
    reverse_front_steering_sign: float = 1.
    reverse_front_turn_scale: float = .5
    reverse_rear_assist_fraction: float = .25
    reverse_heading_min_scale: float = .75
    reverse_turn_activation_error: float = 5.
    reverse_min_effective_angular_radps: float = .04

    def __post_init__(self):
        for name, value in vars(self).items():
            if name in ('compensate_station_offset', 'use_taught_parking', 'round_trip', 'external_capture'):
                if type(value) is not bool:
                    raise ValueError(f'{name} must be boolean')
            elif name == 'reference_mode':
                if value not in MODES:
                    raise ValueError('unknown reference_mode')
            elif name == 'capture_start_tag':
                if type(value) is not int:
                    raise ValueError('capture_start_tag must be an integer')
            elif name == 'reverse_heading_confirm_samples':
                if type(value) is not int or not 1 <= value <= 10:
                    raise ValueError('reverse_heading_confirm_samples must be an integer from 1 to 10')
            elif name == 'reverse_front_steering_sign':
                if value not in (-1., 1.):
                    raise ValueError('reverse_front_steering_sign must be -1 or 1')
            elif name in ('capture_motion_position_tolerance_m', 'capture_motion_heading_tolerance_rad',
                          'capture_motion_linear_mps', 'capture_motion_angular_radps'):
                if not math.isfinite(value) or value <= 0:
                    raise ValueError(f'{name} must be finite and positive')
            elif name in ('reflector_camera_x_m', 'reflector_camera_y_m'):
                if not math.isfinite(value):
                    raise ValueError('reflector offsets must be finite')
            elif name == 'intermediate_stop_m':
                if not math.isfinite(value) or value < 0:
                    raise ValueError('intermediate_stop_m must be finite and nonnegative')
            elif name != 'route' and (not math.isfinite(value) or value <= 0):
                raise ValueError(f'{name} must be finite and positive')
        validate_route(self.route)
        if self.reverse_heading_correction_limit_radps > self.reverse_max_angular_radps:
            raise ValueError('reverse heading correction limit exceeds reverse turn limit')
        if self.external_capture and not (self.round_trip and self.use_taught_parking):
            raise ValueError('external capture requires taught round-trip route; ends at turnaround tag')
        if self.external_capture and (
                self.capture_start_tag not in self.route or
                self.route.index(self.capture_start_tag) > self.route.index(self.turnaround_tag)):
            raise ValueError('capture_start_tag must be on the outbound route at or before the turnaround tag')
        if self.round_trip and (
                self.reference_mode != 'reflector_next_tag' or not self.use_taught_parking or
                type(self.turnaround_tag) is not int or len(self.route) < 3 or
                self.route[-1] != 0 or self.route[-2] != self.turnaround_tag or
                any(a - b != 1 for a, b in zip(self.route, self.route[1:])) or
                self.return_speed_mps > self.cruise_mps or
                self.return_speed_mps < self.minimum_mps or
                self.return_end_slow_distance_m <= self.stop_allowance_m):
            raise ValueError('round trip requires a descending route ending [turnaround_tag, 0]')
        if self.round_trip and not (
                self.minimum_mps <= self.return_home_search_speed_mps <= self.return_speed_mps and
                self.stop_allowance_m < self.return_home_capture_m < self.taught_reverse_max_m and
                self.return_home_capture_m < self.return_end_slow_distance_m and
                self.return_home_search_extra_m <= self.taught_reverse_max_m):
            raise ValueError('inconsistent return home visual search settings')
        if (not isinstance(self.tag_samples, int) or self.tag_samples < 3 or
                self.minimum_mps > self.cruise_mps or
                self.stop_allowance_m >= self.segment_m or
                self.max_start_error_m >= self.segment_m or
                self.stop_allowance_m >= self.station_tolerance_m):
            raise ValueError('inconsistent control limits')
        if self.intermediate_stop_m and not (
                self.max_start_error_m + self.stop_allowance_m < self.intermediate_stop_m <
                self.segment_m - self.stop_allowance_m):
            raise ValueError('intermediate stop must lie safely inside the Tag-to-Tag segment')
        if self.use_taught_parking and (
                self.reference_mode != 'reflector_next_tag' or
                not self.compensate_station_offset or self.intermediate_stop_m != 0. or
                not self.stop_allowance_m < self.taught_forward_tolerance_m <= self.station_tolerance_m or
                not self.stop_allowance_m < self.taught_trim_step_m <= self.taught_approach_m or
                not self.stop_allowance_m < self.taught_reverse_max_m <=
                self.taught_approach_m + self.station_tolerance_m or
                self.taught_approach_m >= self.segment_m-self.max_start_error_m-self.stop_allowance_m or
                not self.minimum_mps <= self.taught_trim_speed_mps <= self.cruise_mps or
                type(self.taught_max_trim_steps) is not int):
            raise ValueError('inconsistent taught parking settings')


def wrap(angle):
    return (angle + math.pi) % (2 * math.pi) - math.pi


class ReverseHeadingAssist:
    """Use front/rear electromagnetic samples for reverse center and heading."""

    def __init__(self, center_gain, heading_gain, yaw_damping=0., filter_sec=.1,
                 guidance_filter_sec=0., correction_limit=None,
                 activation_error=0., confirm_samples=1):
        if (not all(math.isfinite(value) for value in (center_gain, heading_gain)) or
                center_gain <= 0 or heading_gain <= 0):
            raise ValueError('reverse line assist settings must be finite and positive')
        if (not all(math.isfinite(value) for value in (yaw_damping, filter_sec)) or
                yaw_damping < 0 or filter_sec <= 0):
            raise ValueError('reverse yaw damping settings must be finite and nonnegative')
        if (not math.isfinite(guidance_filter_sec) or guidance_filter_sec < 0 or
                not math.isfinite(activation_error) or activation_error < 0 or
                type(confirm_samples) is not int or confirm_samples < 1):
            raise ValueError('invalid reverse heading guidance filter settings')
        if correction_limit is not None and (
                not math.isfinite(correction_limit) or correction_limit <= 0):
            raise ValueError('reverse heading correction limit must be finite and positive')
        self.center_gain = center_gain
        self.heading_gain = heading_gain
        self.yaw_damping = yaw_damping
        self.filter_sec = filter_sec
        self.guidance_filter_sec = guidance_filter_sec
        self.correction_limit = correction_limit
        self.activation_error = activation_error
        self.confirm_samples = confirm_samples
        self.last_stamp = None
        self.filtered_yaw_rate = 0.
        self.filtered_guidance = 0.
        self.guidance_sign = 0
        self.guidance_samples = 0
        self.front_reference = None
        self.rear_reference = None
        self.center_offset = 0.
        self.drift = 0.
        self.available = False
        self.guidance_correction = 0.
        self.damping_correction = 0.
        self.correction = 0.

    def reset(self):
        self.front_reference = None
        self.rear_reference = None
        self.center_offset = 0.
        self.drift = 0.
        self.last_stamp = None
        self.filtered_yaw_rate = 0.
        self.filtered_guidance = 0.
        self.guidance_sign = 0
        self.guidance_samples = 0
        self.available = False
        self.guidance_correction = 0.
        self.damping_correction = 0.
        self.correction = 0.

    def update(self, front_sample, rear_sample, yaw_rate=0., dt=None, stamp=None):
        if stamp is not None:
            if self.last_stamp is not None:
                dt = stamp - self.last_stamp
            self.last_stamp = stamp
        if dt is None:
            dt = .05
        dt = max(0., min(.2, dt))
        if math.isfinite(yaw_rate):
            alpha = dt / (self.filter_sec + dt) if dt > 0 else 0.
            self.filtered_yaw_rate += alpha * (yaw_rate - self.filtered_yaw_rate)
        self.damping_correction = -self.yaw_damping * self.filtered_yaw_rate

        front_error = front_sample[2] if front_sample is not None and len(front_sample) > 2 else None
        rear_error = rear_sample[2] if rear_sample is not None and len(rear_sample) > 2 else None
        valid = (front_sample is not None and rear_sample is not None and
                 front_sample[1] and rear_sample[1] and
                 front_error is not None and rear_error is not None and
                 math.isfinite(front_error) and math.isfinite(rear_error))
        self.available = bool(valid)
        if not valid:
            self.drift = 0.
            self.center_offset = 0.
            self.filtered_guidance = 0.
            self.guidance_sign = 0
            self.guidance_samples = 0
            self.guidance_correction = 0.
            self.correction = self.damping_correction
            return self.correction
        if self.front_reference is None:
            self.front_reference = front_error
            self.rear_reference = rear_error
        front_delta = front_error - self.front_reference
        rear_delta = rear_error - self.rear_reference
        # The rear module faces backwards. Average its sign-corrected error
        # with the front error for centerline position, and use their
        # disagreement for heading.
        self.center_offset = (front_delta - rear_delta) / 2.
        self.drift = (front_delta + rear_delta) / 2.
        raw_guidance = (self.center_gain * self.center_offset -
                        self.heading_gain * self.drift)
        error = max(abs(self.center_offset), abs(self.drift))
        if error >= self.activation_error and raw_guidance != 0.:
            sign = 1 if raw_guidance > 0. else -1
            if sign == self.guidance_sign:
                self.guidance_samples += 1
            else:
                self.guidance_sign = sign
                self.guidance_samples = 1
        else:
            self.guidance_sign = 0
            self.guidance_samples = 0
        target = raw_guidance if self.guidance_samples >= self.confirm_samples else 0.
        if self.guidance_filter_sec:
            alpha = dt / (self.guidance_filter_sec + dt) if dt > 0 else 0.
            self.filtered_guidance += alpha * (target - self.filtered_guidance)
        else:
            self.filtered_guidance = target
        if self.correction_limit is None:
            self.guidance_correction = self.filtered_guidance
        else:
            self.guidance_correction = max(-self.correction_limit,
                                           min(self.correction_limit, self.filtered_guidance))
        self.correction = self.guidance_correction + self.damping_correction
        return self.correction


class Controller:
    def __init__(self, settings=None, point_in_base=None):
        self.config = settings or Settings()
        if point_in_base is None:
            if self.config.reference_mode == 'reflector_next_tag':
                raise ValueError('reflector mode requires calibrated point_in_base')
            point_in_base = (0., 0.)
        if len(point_in_base) != 2 or not all(math.isfinite(v) for v in point_in_base):
            raise ValueError('invalid tracked point')
        self.point_in_base = tuple(point_in_base)
        self.turnaround_index = (self.config.route.index(self.config.turnaround_tag)
                                 if self.config.round_trip else -1)
        self.leg = 'OUTBOUND'
        self.state = 'IDLE'
        self.reason = ''
        self.station = (self.config.route.index(self.config.capture_start_tag)
                        if self.config.external_capture else 0)
        self.odom = None
        self.line_sample = None
        self.rear_line_sample = None
        self.follow_sample = None
        self.rear_follow_sample = None
        self.samples = []
        self.last_pose_stamp = -math.inf
        self.last_step = None
        self.still_since = None
        self.still_count = 0
        self.stopped_at = None
        self.phase_since = None
        self.origin = None
        self.target = 0.
        self.progress = 0.
        self.offset = None
        self.final_target = 0.
        self.intermediate_pending = False
        self.arrival_verification = None
        self.final_odom_error = None
        self.final_odom_lateral_error = None
        self.departure_yaw_error = 0.
        self.departure_lateral_error = 0.
        self.trimming = False
        self.trim_direction = 0
        self.trim_attempts = 0
        self.reverse_trim_total_m = 0.
        self.outbound_distance = None
        self.return_distance = 0.
        self.return_target = 0.
        self.settle_next_state = 'WAIT_TAG'
        self.station_error = None
        self.reverse_turn = 0.
        self.reverse_turn_stamp = None
        self.reverse_heading = ReverseHeadingAssist(
            self.config.reverse_center_gain, self.config.reverse_front_heading_gain,
            self.config.reverse_yaw_damping, self.config.reverse_heading_filter_sec,
            self.config.reverse_heading_guidance_filter_sec,
            self.config.reverse_heading_correction_limit_radps,
            self.config.reverse_turn_activation_error,
            self.config.reverse_heading_confirm_samples)
        self.home_pose = None
        self.home_pose_count = 0
        self.home_tag_seen = False
        self.completed_round_trips = 0
        self.capture_run_id = uuid.uuid4().hex
        self.capture_token = None
        self.capture_acknowledged = False
        self.capture_finish_after_ack = False
        self.capture_origin = None
        self.captured_tags = []
        self.missed_tags = []
        self.consecutive_tag_misses = 0

    def acknowledge_capture(self, token, final=False):
        if self.state != 'CAPTURE_WAIT' or not token or token != self.capture_token:
            raise ValueError('capture acknowledgement does not match current station')
        self.capture_acknowledged = True
        self.capture_finish_after_ack = bool(final)

    def _smooth_reverse_turn(self, now, desired):
        # The rear module faces backwards. Keep its steering sign, but avoid
        # sudden full-lock corrections and abrupt left/right reversals.
        dt = .05 if self.reverse_turn_stamp is None else now - self.reverse_turn_stamp
        if dt > .15:
            self.reverse_turn = 0.
            dt = .05
        dt = max(0., min(dt, .1))
        limit = self.config.reverse_max_angular_radps
        desired = max(-limit, min(limit, desired))
        change = self.config.reverse_angular_accel_radps2 * dt
        self.reverse_turn += max(-change, min(change, desired - self.reverse_turn))
        self.reverse_turn_stamp = now
        return self.reverse_turn

    @property
    def expected_tag(self):
        return self.config.route[self.station]

    @property
    def observation_tag(self):
        return observed_tag(self.config.route, self.station, self.config.reference_mode)

    def abort(self, reason):
        self.state, self.reason = 'ERROR', str(reason)

    @property
    def active_sensor_side(self):
        if self.trim_direction < 0 or (self.leg == 'RETURN_HOME' and
                                       self.state in ('SETTLING', 'WAIT_TAG')):
            return 'rear'
        return 'front'

    def active_line_sample(self):
        return self.rear_line_sample if self.active_sensor_side == 'rear' else self.line_sample

    def active_follow_sample(self):
        return self.rear_follow_sample if self.active_sensor_side == 'rear' else self.follow_sample

    def invalidate_odometry(self, reason):
        self.odom = None
        self.still_since = None
        self.still_count = 0
        self.abort(reason)

    def start(self, now):
        if self.state != 'IDLE':
            raise ValueError('start requires IDLE; after stopping call /distance/reset')
        self.station = (self.config.route.index(self.config.capture_start_tag)
                        if self.config.external_capture else 0)
        self.trimming = False
        self.trim_direction = 0
        self.trim_attempts = 0
        self.reverse_trim_total_m = 0.
        self.outbound_distance = None
        self.return_distance = 0.
        self.return_target = 0.
        self.leg = 'OUTBOUND'
        self.reverse_heading.reset()
        self._settle(now)

    def reset(self, now):
        """Clear a stopped task without authorizing motion or reusing old data."""
        if self.state not in ('IDLE', 'DONE', 'ERROR'):
            raise ValueError('task is active; call /distance/stop and wait until stationary first')
        cfg = self.config
        if not math.isfinite(now) or not self._fresh(self.odom, now, cfg.sensor_timeout_sec):
            raise ValueError('reset requires fresh valid odometry')
        if (self.still_since is None or self.still_count < 3 or
                self.odom[0] - self.still_since < cfg.settle_sec or
                abs(self.odom[4]) > cfg.stopped_mps or abs(self.odom[5]) > cfg.stopped_radps):
            raise ValueError('reset requires confirmed standstill; wait until the vehicle stops')
        # Also discard cached sensor data. A later start must obtain fresh
        # measurements, settle again, and reacquire the initial station's Tag.
        self.__init__(cfg, self.point_in_base)

    def _settle(self, now, intermediate=False, next_state='WAIT_TAG'):
        self.state = 'MID_SETTLING' if intermediate else 'SETTLING'
        self.settle_next_state = next_state
        self.phase_since = now
        self.still_since = None
        self.still_count = 0
        self.stopped_at = None
        self.samples.clear()
        self.station_error = None
        self.arrival_verification = None

    def _begin_taught_trim(self, now, forward, lateral, yaw, direction=1):
        if self.trim_attempts >= self.config.taught_max_trim_steps:
            self.abort('taught parking trim attempt limit reached')
            return
        distance = -forward if direction > 0 else forward
        if direction < 0:
            remaining = self.config.taught_reverse_max_m - self.reverse_trim_total_m
            if remaining <= self.config.stop_allowance_m:
                self.abort('taught reverse correction limit reached')
                return
            distance = min(distance, remaining)
        if distance <= self.config.stop_allowance_m:
            self.abort('taught parking trim distance is below stop allowance')
            return
        self.trim_attempts += 1
        self.trimming = True
        self.trim_direction = direction
        if direction < 0:
            self.reverse_heading.reset()
        self.origin = self.odom[1:4]
        self.departure_yaw_error, self.departure_lateral_error = yaw, lateral
        self.target = min(distance, self.config.taught_trim_step_m)
        self.progress = 0.
        self.phase_since = now
        self.state = 'DRIVING'

    def _begin_return(self, now):
        if not self._fresh(self.line_sample, now, self.config.sensor_timeout_sec):
            self.abort('missing or stale front line at return departure')
            return
        if not self.line_sample[1]:
            self.abort('front electromagnetic line absent at return departure')
            return
        if not self._fresh(self.follow_sample, now, self.config.sensor_timeout_sec):
            self.abort('missing or stale front follower at return departure')
            return
        if not self._fresh(self.rear_line_sample, now, self.config.sensor_timeout_sec):
            self.abort('missing or stale rear line at return departure')
            return
        if not self.rear_line_sample[1]:
            self.abort('rear electromagnetic line absent at return departure')
            return
        if self.outbound_distance is None or self.outbound_distance <= self.config.stop_allowance_m:
            self.abort('return outbound distance reference is missing or too short')
            return
        # Replay the measured net travel distance, not a projection onto an
        # initial heading or a line between two odometry coordinates.
        self.return_target = self.outbound_distance
        self.return_distance = 0.
        self.target = self.return_target
        self.progress = 0.
        self.phase_since = now
        self.leg = 'RETURN'
        self.reverse_heading.reset()
        self.state = 'RETURN_DRIVING'

    def _reverse_turn(self, now, angular, scale, invert=False, responsive_heading=True,
                      front_primary=False):
        self.reverse_heading.update(
            self.line_sample, self.rear_line_sample,
            self.odom[5] if self.odom is not None else 0.,
            stamp=now)
        primary_turn = angular * scale
        if front_primary:
            # This chassis' front module reports a turn sign that remains
            # correct while reversing. Reduce its reverse authority to avoid
            # long-distance oscillation while retaining the field-verified sign.
            primary_turn *= (self.config.reverse_front_steering_sign *
                             self.config.reverse_front_turn_scale)
        if self.reverse_heading.available:
            heading_turn = self.reverse_heading.guidance_correction
            if primary_turn != 0.:
                heading_turn = math.copysign(
                    min(abs(heading_turn),
                        self.config.reverse_rear_assist_fraction * abs(primary_turn)),
                    heading_turn)
            desired = primary_turn + heading_turn
        else:
            desired = primary_turn
        desired += self.reverse_heading.damping_correction
        if invert:
            desired = -desired
        desired = max(-self.config.max_angular_radps,
                      min(self.config.max_angular_radps, desired))
        return self._smooth_reverse_turn(now, desired)

    def odometry(self, stamp, x, y, yaw, speed, angular):
        values = (stamp, x, y, yaw, speed, angular)
        if not all(math.isfinite(v) for v in values):
            self.invalidate_odometry('nonfinite odometry')
            return
        if self.odom is not None:
            dt = stamp - self.odom[0]
            if dt <= 0:
                return
            if dt > self.config.sensor_timeout_sec:
                self.still_since = None
                self.still_count = 0
                if self.state in ('MID_DWELL', 'WAIT_TAG'):
                    self.abort('odometry gap while waiting at station')
            if self.state not in ('IDLE', 'ERROR', 'DONE'):
                displacement = math.hypot(x - self.odom[1], y - self.odom[2])
                if (displacement > .02 + .3 * dt or
                        abs(wrap(yaw - self.odom[3])) > .05 + 1.0 * dt):
                    self.abort('odometry discontinuity or unexpected motion')
            if (self.config.round_trip and self.outbound_distance is not None and
                    self.state not in ('IDLE', 'ERROR', 'DONE')):
                if dt > self.config.sensor_timeout_sec:
                    self.abort('odometry gap during distance measurement')
                else:
                    # Signed body-longitudinal travel: reverse parking trims
                    # subtract from the outbound total. Pure yaw adds no travel.
                    middle_yaw = self.odom[3] + .5 * wrap(yaw - self.odom[3])
                    travel = ((x - self.odom[1]) * math.cos(middle_yaw) +
                              (y - self.odom[2]) * math.sin(middle_yaw))
                    if self.leg == 'OUTBOUND':
                        self.outbound_distance += travel
                    elif self.leg == 'RETURN':
                        self.return_distance -= travel
        self.odom = values
        if abs(speed) <= self.config.stopped_mps and abs(angular) <= self.config.stopped_radps:
            if self.still_since is None:
                self.still_since = stamp
            self.still_count += 1
        else:
            self.still_since = None
            self.still_count = 0
            if self.state in ('WAIT_TAG', 'MID_DWELL'):
                # A transient velocity reading invalidates the stationary
                # samples, but does not latch an error. Keep commanding zero,
                # then reacquire standstill and restart the full dwell.
                self._settle(stamp, intermediate=self.state == 'MID_DWELL')

    def line(self, stamp, detected, side='front', error=None):
        sample = (stamp, bool(detected), error)
        if side == 'front':
            self.line_sample = sample
        elif side == 'rear':
            self.rear_line_sample = sample
        else:
            self.abort('unknown electromagnetic sensor side')

    def follow(self, stamp, velocity, angular, side='front'):
        if not all(math.isfinite(v) for v in (stamp, velocity, angular)):
            self.abort('nonfinite follower command')
            return
        sample = (stamp, velocity, angular)
        if side == 'front':
            self.follow_sample = sample
        elif side == 'rear':
            self.rear_follow_sample = sample
        else:
            self.abort('unknown follower sensor side')

    def pose(self, stamp, tag, forward, lateral, yaw):
        if self.state == 'RETURN_SEARCH':
            if (tag != self.config.route[0] or
                    not all(math.isfinite(v) for v in (stamp, forward, lateral, yaw)) or
                    stamp <= self.phase_since or
                    (self.home_pose is not None and stamp <= self.home_pose[0])):
                return
            if (self.home_pose is None or
                    stamp - self.home_pose[0] > self.config.pose_timeout_sec):
                self.home_pose_count = 0
            self.home_pose = (stamp, forward, lateral, yaw)
            self.home_pose_count += 1
            self.home_tag_seen = True
            return
        if (self.state != 'WAIT_TAG' or tag != self.expected_tag or
                not all(math.isfinite(v) for v in (stamp, forward, lateral, yaw)) or
                stamp <= self.stopped_at or stamp <= self.last_pose_stamp):
            return
        if self.samples and stamp - self.samples[-1][0] > self.config.pose_timeout_sec:
            self.samples.clear()
        self.last_pose_stamp = stamp
        self.samples.append((stamp, forward, lateral, yaw))
        self.samples = self.samples[-self.config.tag_samples:]

    def _fresh(self, sample, now, timeout):
        return sample is not None and 0 <= now - sample[0] <= timeout

    def _update_segment_progress(self):
        dx, dy = self.odom[1] - self.origin[0], self.odom[2] - self.origin[1]
        heading = self.origin[2]
        lateral_origin = 0.
        if self.config.reference_mode == 'reflector_next_tag':
            px, py = self.point_in_base
            start_yaw, yaw = self.origin[2], self.odom[3]
            dx += ((math.cos(yaw)-math.cos(start_yaw))*px -
                   (math.sin(yaw)-math.sin(start_yaw))*py)
            dy += ((math.sin(yaw)-math.sin(start_yaw))*px +
                   (math.cos(yaw)-math.cos(start_yaw))*py)
            heading -= self.departure_yaw_error
            lateral_origin = self.departure_lateral_error
        c, s = math.cos(heading), math.sin(heading)
        self.progress = dx*c + dy*s
        if self.trim_direction < 0:
            self.progress = -self.progress
        lateral = -dx*s + dy*c + lateral_origin
        if (self.progress < -.02 or abs(lateral) > self.config.max_lateral_m or
                abs(wrap(self.odom[3] - heading)) > self.config.max_heading_rad):
            self.abort('vehicle departed the straight segment corridor')
            return None
        return lateral

    def step(self, now):
        zero = (0., 0.)
        if not math.isfinite(now):
            self.abort('invalid clock')
        if self.last_step is not None and now < self.last_step:
            self.abort('clock moved backwards')
        self.last_step = now
        if self.state in ('IDLE', 'DONE', 'ERROR'):
            return zero
        cfg = self.config
        for name, sample in (('odometry', self.odom),
                             (f'{self.active_sensor_side} line', self.active_line_sample()),
                             (f'{self.active_sensor_side} follower', self.active_follow_sample())):
            if not self._fresh(sample, now, cfg.sensor_timeout_sec):
                self.abort(f'missing or stale {name}')
                return zero
        if self.state == 'CAPTURE_WAIT':
            displacement = math.hypot(self.odom[1]-self.capture_origin[0],
                                      self.odom[2]-self.capture_origin[1])
            yaw_change = abs(wrap(self.odom[3]-self.capture_origin[2]))
            linear_speed = abs(self.odom[4])
            angular_speed = abs(self.odom[5])
            if (displacement > cfg.capture_motion_position_tolerance_m or
                    yaw_change > cfg.capture_motion_heading_tolerance_rad or
                    linear_speed > cfg.capture_motion_linear_mps or
                    angular_speed > cfg.capture_motion_angular_radps):
                self.abort(f'external capture motion exceeded: displacement={displacement:.3f}m '
                           f'yaw={math.degrees(yaw_change):.1f}deg speed={linear_speed:.3f}m/s '
                           f'angular={angular_speed:.3f}rad/s')
                return zero
            if self.still_since is None:
                return zero
            if self.capture_acknowledged:
                self.captured_tags.append(self.expected_tag)
                self.capture_token = None
                if self.capture_finish_after_ack or self.station == self.turnaround_index:
                    self.state = self.leg = 'DONE'
                    self.capture_finish_after_ack = False
                elif not self.active_line_sample()[1]:
                    self.abort('line absent after external capture')
                else:
                    self._depart(now, self.station_error['forward_m'],
                                 self.station_error['lateral_m'], self.station_error['yaw_rad'])
            return zero
        if self.state in ('MID_SETTLING', 'MID_DWELL'):
            lateral = self._update_segment_progress()
            if lateral is None:
                return zero
            if math.hypot(self.progress - self.target, lateral) > cfg.station_tolerance_m:
                self.abort('odometric midpoint position outside tolerance')
                return zero
        if self.state in ('SETTLING', 'MID_SETTLING'):
            if now - self.phase_since > 5.:
                self.abort('vehicle did not stop')
            elif (self.still_since is not None and self.still_count >= 3 and
                  self.odom[0] - self.still_since >= cfg.settle_sec):
                if self.trim_direction:
                    lateral = self._update_segment_progress()
                    if lateral is None:
                        return zero
                    if self.trim_direction < 0:
                        self.reverse_trim_total_m += max(0., self.progress)
                        if self.reverse_trim_total_m > cfg.taught_reverse_max_m:
                            self.abort('taught reverse correction limit exceeded')
                            return zero
                    self.trim_direction = 0
                    self.trimming = False
                self.stopped_at = now
                self.phase_since = now
                if self.state == 'SETTLING' and self.observation_tag is None:
                    lateral = self._update_segment_progress()
                    if lateral is None:
                        return zero
                    self.final_odom_error = self.progress-self.target
                    self.final_odom_lateral_error = lateral
                    if math.hypot(self.final_odom_error, lateral) > cfg.station_tolerance_m:
                        self.abort('final odometric position outside tolerance')
                        return zero
                    self.offset = None
                    self.arrival_verification = 'odometry_only'
                    self.state = 'DONE'
                    return zero
                self.state = ('MID_DWELL' if self.state == 'MID_SETTLING'
                              else self.settle_next_state)
            return zero
        if self.state == 'MID_DWELL':
            if self.still_since is None:
                self._settle(now, intermediate=True)
                return zero
            if now - self.stopped_at < cfg.intermediate_dwell_sec:
                return zero
            if not self.active_line_sample()[1]:
                self.abort('line absent at midpoint departure')
                return zero
            # Preserve the original odometry origin. Coast at the midpoint is
            # part of the whole segment, not an error added to another 0.5 m.
            self.target = self.final_target
            self.phase_since = now
            self.state = 'DRIVING'
            return zero
        if self.state == 'WAIT_TAG':
            if self.still_since is None:
                self._settle(now)
                return zero
            if now - self.phase_since > cfg.tag_wait_sec:
                missed_tag = self.expected_tag
                if not cfg.external_capture:
                    self.abort(f'timed out waiting for fresh stable Tag {missed_tag}')
                    return zero
                self.missed_tags.append(missed_tag)
                self.consecutive_tag_misses += 1
                if self.consecutive_tag_misses >= 2:
                    self.abort(f'two consecutive station Tags were not detected: {self.missed_tags[-2:]}')
                    return zero
                final_station = (self.turnaround_index if cfg.round_trip else len(cfg.route) - 1)
                if self.station >= final_station:
                    self.abort(f'missing Tag {missed_tag} at the end of the outbound route; no next 0.5 m station')
                    return zero
                self._depart(now, 0., 0., 0.)
                # A missed station has no visual offset. Move a full segment
                # from the measured position, then reacquire at the next Tag.
                self.final_target = cfg.segment_m
                self.target = cfg.segment_m
                self.intermediate_pending = False
                return zero
            if (len(self.samples) < cfg.tag_samples or
                    not self._fresh(self.samples[-1], now, cfg.pose_timeout_sec)):
                return zero
            means = [sum(s[i] for s in self.samples) / len(self.samples) for i in (1, 2, 3)]
            if any(abs(s[i] - means[i-1]) > cfg.tag_spread_m
                   for s in self.samples for i in (1, 2)):
                return zero
            if any(abs(wrap(s[3] - means[2])) > .035 for s in self.samples):
                return zero
            forward, lateral, yaw = means
            self.offset = forward
            self.station_error = dict(forward_m=forward, lateral_m=lateral, yaw_rad=yaw)
            return_home = cfg.round_trip and self.leg == 'RETURN_HOME'
            taught_arrival = cfg.use_taught_parking and (self.station > 0 or return_home or cfg.external_capture)
            limit = (cfg.station_tolerance_m if self.station > 0 or return_home or cfg.external_capture
                     else cfg.max_start_error_m)
            early_limit = cfg.taught_approach_m + cfg.station_tolerance_m
            if taught_arrival and forward < -cfg.taught_forward_tolerance_m:
                if (-forward > early_limit or abs(lateral) > cfg.max_lateral_m or
                        abs(yaw) > cfg.max_heading_rad):
                    self.abort('taught approach position/heading outside correction range')
                    return zero
                if not self.active_line_sample()[1]:
                    self.abort('line absent before taught parking trim')
                    return zero
                self._begin_taught_trim(now, forward, lateral, yaw)
                return zero
            if taught_arrival and forward > cfg.taught_forward_tolerance_m:
                if (forward > cfg.taught_reverse_max_m or
                        abs(lateral) > cfg.max_lateral_m or abs(yaw) > cfg.max_heading_rad):
                    self.abort('taught reverse position/heading outside correction range')
                    return zero
                if not self.active_line_sample()[1]:
                    self.abort('line absent before taught reverse trim')
                    return zero
                self._begin_taught_trim(now, forward, lateral, yaw, direction=-1)
                return zero
            if (abs(forward) > limit or abs(lateral) > cfg.max_lateral_m or
                    abs(yaw) > cfg.max_heading_rad or
                    ((self.station > 0 or return_home or cfg.external_capture) and
                     math.hypot(forward, lateral) > cfg.station_tolerance_m)):
                self.abort('visual station position/heading outside tolerance')
                return zero
            self.consecutive_tag_misses = 0
            self.arrival_verification = 'vision_taught_pose' if cfg.use_taught_parking else 'vision'
            if cfg.external_capture:
                self.state = 'CAPTURE_WAIT'
                self.capture_origin = self.odom[1:4]
                self.capture_token = f'{self.capture_run_id}:{self.station}:{self.expected_tag}'
                self.capture_acknowledged = False
                return zero
            if return_home:
                self.arrival_verification = 'return_home_taught_pose'
                self.completed_round_trips = 1
                self.state = 'DONE'
                self.leg = 'DONE'
                return zero
            if self.station == len(cfg.route) - 1 and not cfg.round_trip:
                self.state = 'DONE'
                return zero
            if self.station > 0 and now - self.stopped_at < cfg.dwell_sec:
                return zero
            if cfg.round_trip and self.station == self.turnaround_index:
                self._begin_return(now)
                return zero
            if not self.active_line_sample()[1]:
                self.abort('line absent at departure')
                return zero
            self._depart(now, forward, lateral, yaw)
            return zero
        if self.state == 'DRIVING':
            if not self.active_line_sample()[1]:
                self.abort('electromagnetic line lost')
                return zero
            timeout = cfg.taught_trim_timeout_sec if self.trimming else cfg.travel_timeout_sec
            if now - self.phase_since > timeout:
                self.abort('taught parking trim timed out' if self.trimming else 'segment travel timed out')
                return zero
            if self._update_segment_progress() is None:
                return zero
            remaining = self.target - self.progress
            if remaining <= cfg.stop_allowance_m:
                if self.trimming:
                    self.trimming = False
                    self._settle(now)
                elif self.intermediate_pending:
                    self.intermediate_pending = False
                    self._settle(now, intermediate=True)
                else:
                    self.station += 1
                    self._settle(now)
                return zero
            cruise = cfg.taught_trim_speed_mps if self.trimming else cfg.cruise_mps
            # Every trim starts beyond this deadband, so its first command
            # reaches the configured trim speed before tapering near target.
            slow_distance = (min(cfg.slow_distance_m, cfg.taught_forward_tolerance_m)
                             if self.trimming else cfg.slow_distance_m)
            allowed = min(cruise, max(cfg.minimum_mps, cruise * remaining / slow_distance))
            _, velocity, angular = self.active_follow_sample()
            if velocity <= 0:
                self.abort('follower is not commanding forward motion')
                return zero
            scale = min(1., allowed / velocity)
            turn = max(-cfg.max_angular_radps, min(cfg.max_angular_radps, angular * scale))
            if self.trim_direction < 0:
                # Short reverse parking trims invert the rear-module steering
                # sign and use the bounded reverse turn-rate ramp.
                return -velocity * scale, self._reverse_turn(
                    now, angular, scale, invert=True, responsive_heading=False)
            return velocity * scale, turn
        if self.state == 'RETURN_DRIVING':
            if not self._fresh(self.rear_line_sample, now, cfg.sensor_timeout_sec):
                self.abort('missing or stale rear line during return')
                return zero
            if not self.active_line_sample()[1]:
                self.abort('front electromagnetic line lost')
                return zero
            if not self.rear_line_sample[1]:
                self.abort('rear electromagnetic line lost')
                return zero
            if now - self.phase_since > cfg.travel_timeout_sec:
                self.abort('reverse return travel timed out')
                return zero
            self.progress = self.return_distance
            if self.progress < -.02:
                self.abort('reverse return odometry indicates forward motion')
                return zero
            remaining = self.return_target - self.progress
            if remaining <= cfg.return_end_slow_distance_m:
                self.station = 0
                self.trimming = False
                self.trim_direction = 0
                self.trim_attempts = 0
                self.reverse_trim_total_m = 0.
                self.home_pose = None
                self.home_pose_count = 0
                self.home_tag_seen = False
                self.phase_since = now
                self.state = 'RETURN_SEARCH'
                return zero
            cruise = cfg.return_speed_mps
            allowed = min(cruise, max(cfg.minimum_mps,
                                      cruise * remaining / cfg.return_end_slow_distance_m))
            _, velocity, angular = self.active_follow_sample()
            if velocity <= 0:
                self.abort('follower is not commanding forward motion')
                return zero
            scale = min(1., allowed / velocity)
            turn = max(-cfg.max_angular_radps,
                       min(cfg.max_angular_radps,
                           angular * scale))
            return -velocity * scale, self._reverse_turn(
                now, angular, scale, front_primary=True)
        if self.state == 'RETURN_SEARCH':
            self.progress = self.return_distance
            if not self._fresh(self.rear_line_sample, now, cfg.sensor_timeout_sec):
                self.abort('missing or stale rear line during home search')
                return zero
            if not self.active_line_sample()[1]:
                self.abort('front electromagnetic line lost during home search')
                return zero
            if not self.rear_line_sample[1]:
                self.abort('rear electromagnetic line lost during home search')
                return zero
            if self.progress < -.02:
                self.abort('reverse home search odometry indicates forward motion')
                return zero
            if now - self.phase_since > cfg.return_home_search_timeout_sec:
                self.abort('home visual search timed out')
                return zero
            if self.progress >= self.return_target + cfg.return_home_search_extra_m:
                self.abort('home visual search distance limit reached')
                return zero
            if self.home_tag_seen and not self._fresh(self.home_pose, now, cfg.pose_timeout_sec):
                # Once the home marker is seen, do not continue blindly if it
                # disappears. Reacquire a stationary reference before trimming.
                self.leg = 'RETURN_HOME'
                self._settle(now)
                return zero
            if (self.home_pose_count >= 3 and
                    self._fresh(self.home_pose, now, cfg.pose_timeout_sec) and
                    (self.home_pose[1] <= cfg.return_home_capture_m or
                     abs(self.home_pose[2]) > cfg.max_lateral_m or
                     abs(self.home_pose[3]) > cfg.max_heading_rad)):
                # Moving observations only trigger a stop. Completion requires
                # fresh stationary samples and the existing taught-pose checks.
                self.leg = 'RETURN_HOME'
                self._settle(now)
                return zero
            _, velocity, angular = self.active_follow_sample()
            if velocity <= 0:
                self.abort('rear follower is not commanding motion during home search')
                return zero
            scale = min(1., cfg.return_home_search_speed_mps / velocity)
            return -velocity * scale, self._reverse_turn(
                now, angular, scale, front_primary=True)
        self.abort('unknown state')
        return zero

    def _depart(self, now, forward, lateral, yaw):
        cfg = self.config
        if cfg.round_trip and self.station == 0 and self.outbound_distance is None:
            self.outbound_distance = 0.
        correction = forward if cfg.compensate_station_offset else 0.
        self.reverse_trim_total_m = 0.
        self.final_target = cfg.segment_m - correction
        self.intermediate_pending = cfg.intermediate_stop_m > 0
        self.target = cfg.intermediate_stop_m-correction if self.intermediate_pending else self.final_target
        if cfg.use_taught_parking and observed_tag(cfg.route, self.station+1, cfg.reference_mode) is not None:
            self.target -= cfg.taught_approach_m
        self.trimming = False
        self.trim_attempts = 0
        self.origin = self.odom[1:4]
        self.departure_yaw_error, self.departure_lateral_error = yaw, lateral
        self.progress = 0.
        self.state, self.phase_since = 'DRIVING', now

    def status(self):
        result = dict(state=self.state, reason=self.reason, station=self.station,
                      expected_tag=self.expected_tag, target_m=self.target,
                      progress_m=self.progress, station_offset_m=self.offset)
        if self.config.external_capture:
            result.update(external_capture=True, capture_start_tag=self.config.capture_start_tag,
                          capture_token=self.capture_token, capture_run_id=self.capture_run_id,
                          captured_tags=list(self.captured_tags), missed_tags=list(self.missed_tags),
                          consecutive_tag_misses=self.consecutive_tag_misses)
        if self.config.round_trip:
            result.update(leg=self.leg, turnaround_tag=self.config.turnaround_tag,
                          return_target_m=self.return_target,
                          return_progress_m=(self.progress if self.leg == 'RETURN' else None),
                          active_line_sensor=self.active_sensor_side,
                           return_steering_source=(
                               'front_follower_with_rear_assist_and_yaw_damping'
                               if self.reverse_heading.available else 'front_follower'),
                          reverse_center_offset=(self.reverse_heading.center_offset
                                                 if self.reverse_heading.available else None),
                          reverse_heading_drift=(self.reverse_heading.drift
                                                 if self.reverse_heading.available else None),
                          reverse_guidance_correction=self.reverse_heading.guidance_correction,
                          reverse_filtered_yaw_rate=self.reverse_heading.filtered_yaw_rate,
                          reverse_damping_correction=self.reverse_heading.damping_correction,
                          reverse_heading_correction=self.reverse_heading.correction,
                          outbound_distance_m=self.outbound_distance,
                          home_tag_seen=self.home_tag_seen,
                          home_visual_offset_m=(self.home_pose[1] if self.home_pose else None),
                          completed_round_trips=self.completed_round_trips)
        if self.config.reference_mode == 'reflector_next_tag':
            result.update(observation_tag=self.observation_tag, reference_point='reflector',
                          arrival_verification=self.arrival_verification,
                          final_odometry_error_m=self.final_odom_error,
                          final_odometry_lateral_error_m=self.final_odom_lateral_error)
        if self.config.use_taught_parking:
            result.update(parking_reference='taught_pose', trimming=self.trimming,
                          trim_attempts=self.trim_attempts,
                          trim_direction=('reverse' if self.trim_direction < 0 else
                                          'forward' if self.trim_direction > 0 else None),
                          reverse_trim_total_m=self.reverse_trim_total_m,
                          station_error=self.station_error)
        return result
