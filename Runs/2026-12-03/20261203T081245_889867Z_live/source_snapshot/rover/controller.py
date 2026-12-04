"""Hybrid acquisition/track/hold/stop supervisor with realizable car commands."""
import numpy as np
from .model import approach_gains, design, polar_output
from .observer import Observer
from .sensing import estimate


class Tracker:
    def __init__(self, cfg):
        self.cfg = cfg
        self.observer = Observer(cfg)
        self.K = design(cfg)['K']
        self.integral = 0.
        self.mode = 'ACQUIRE'
        self.reason = 'waiting_for_measurements'
        self.consecutive = 0
        self.last_accepted = -np.inf
        self.last_seq = None
        self.last_control_time = None
        self.speed_est = 0.
        self.steer_est = 0.
        self.speed_command = 0.
        self.steer_command = 0.
        self.stop_latched = False
        self.stop_reason = 'near_target_latched'
        self.horn_center = 0.
        self.scan_start = 0.
        self.accepted = 0
        self.rejected = 0
        self.gate_rejects = 0
        # Terminal phase of an approach with terminal_confirm: 'approach' -> 'pause' -> latch, or 'creep'.
        self.terminal = 'approach'
        self.pause_start = None
        self.pause_pairs = 0
        self.pause_cycles = 0
        self.ff_state = None   # low-passed (speed, yaw-rate) pursuit feedforward

    def _odometry(self):
        """Dead-reckoned (speed, yaw rate) for the observer. odometry_scale is the measured floor travel per
        commanded metre (Tier 1: the rover covered about 25 % less than commanded); the actuator model
        still predicts the commanded speed, so the scale applies to the observer only."""
        v = self.cfg.get('odometry_scale', 1.)*self.speed_est
        return v, v/self.cfg['wheelbase']*np.tan(self.steer_est)

    def advance(self, now):
        if self.last_control_time is None:
            self.last_control_time = now
            return
        dt = now-self.last_control_time
        if dt < -1e-9:
            raise ValueError('nonmonotonic runtime clock')
        if dt > 1e-9:
            # An actuator model is a prediction, not measured odometry.
            self.speed_est += (1-np.exp(-dt/self.cfg['tau_speed']))*(self.speed_command-self.speed_est)
            self.steer_est += (1-np.exp(-dt/self.cfg['tau_steer']))*(self.steer_command-self.steer_est)
            self.observer.predict(now, *self._odometry())
        self.last_control_time = now

    def ingest(self, pair, now):
        self.advance(now)
        if self.last_seq is not None and not 0 < ((pair.seq-self.last_seq) & 0xffffffff) < 0x80000000:
            self.rejected += 1
            return False, 'duplicate_or_reset'
        self.last_seq = pair.seq
        measurement, reason = estimate(pair, self.cfg)
        age = now-pair.time
        if measurement is None or age < -.001 or age > self.cfg['max_measurement_age']:
            self.rejected += 1
            return False, reason if measurement is None else 'stale_measurement'
        was_initialized = self.observer.initialized
        ok, reason = self.observer.correct(measurement)
        if not ok and reason == 'innovation_gate' and self.observer.stationary:
            # A kept stationary belief can be wrong; repeated gate rejections restart it from fresh pairs.
            self.gate_rejects += 1
            if self.gate_rejects >= self.cfg.get('gate_reset_count', 4):
                self.observer = Observer(self.cfg); self.gate_rejects = 0
                was_initialized = False
                ok, reason = self.observer.correct(measurement)
        if ok:
            self.gate_rejects = 0
            if not was_initialized:
                self.observer.predict(now, self._odometry()[0], 0.)
            self.last_accepted = pair.time
            self.horn_center = float(np.rad2deg(measurement.y[1]))
            self.consecutive = min(self.cfg['acquire_pairs'], self.consecutive + 1)
            self.accepted += 1
            term = self.cfg.get('terminal_confirm')
            if term and self.terminal == 'pause' and pair.time >= self.pause_start+term.get('settle_s', .3):
                self.pause_pairs += 1
        else:
            self.rejected += 1
        return ok, reason

    def command(self, now):
        speed, steering = self._control(now)
        if self.cfg.get('fixed_follower'):
            # Progress-report experiment 2: the follower stays put and only the horn tracks,
            # so the observer must propagate zero follower motion.
            self.speed_command = self.steer_command = 0.
            return 0., 0.
        return speed, steering

    def _control(self, now):
        self.advance(now)
        cfg = self.cfg
        if self.stop_latched:
            return self._stop('STOP', self.stop_reason)
        if not self.observer.initialized:
            return self._stop('ACQUIRE', 'waiting_for_measurements')
        # coast_s (follow mission only): after the last accepted pair, keep driving on the EKF prediction
        # (constant-velocity target, dead-reckoned own motion) for up to coast_s beyond the timeout instead
        # of stopping at once. Safety is unchanged: the governor below uses rho_hat - 3 sigma_rho and the
        # uncertain_state HOLD uses sigma, and both grow during prediction, so coasting slows and stops by itself.
        coast = cfg.get('coast_s', 0.) if cfg.get('mission', 'follow') == 'follow' and self.mode == 'TRACK' else 0.
        if now-self.last_accepted > cfg['timeout']+coast:
            # Clear stale target belief; reacquisition requires fresh consecutive pairs. A stationary
            # beacon's position stays valid (own motion is dead-reckoned) unless the silence outlasts
            # stationary_hold_s, which suggests the kept belief points the horn the wrong way.
            if not self.observer.stationary or now-self.last_accepted > cfg.get('stationary_hold_s', 4.):
                self.observer = Observer(cfg)
            self.consecutive = 0
            self.scan_start = now
            return self._stop('HOLD', 'measurement_timeout')
        y, R, _ = polar_output(self.observer.state, self.observer.covariance)
        rho, beta = y
        sigma_r, sigma_b = np.sqrt(np.maximum(0, np.diag(R)))
        if self.consecutive < cfg['acquire_pairs'] and self.mode != 'TRACK':
            return self._stop('ACQUIRE', 'confirming_target')
        if sigma_r > cfg['max_range_std'] or sigma_b > np.deg2rad(cfg['max_bearing_std_deg']):
            return self._stop('HOLD', 'uncertain_state')
        if abs(beta) > np.deg2rad(55):
            return self._stop('HOLD', 'outside_forward_tracking_cone')
        # This bound assumes the calibrated range error model; acoustic fading can violate it.
        delay = cfg['timeout'] + cfg['tau_speed']
        available = rho-3*sigma_r-cfg['clearance']-cfg['stop_margin']
        approach = cfg.get('mission','follow') == 'approach'
        term = cfg.get('terminal_confirm') if approach else None
        if available <= 0:
            if rho <= cfg['clearance']+cfg['stop_margin']+.1:
                self.stop_latched = True
                return self._stop('STOP', 'near_target_latched')
            # Near the stand-off a blocked governor means "stop and confirm", which the terminal phase
            # does anyway: a pause is a stop, and its decision is bounded by max_cycles.
            if term and (self.terminal != 'approach' or rho <= cfg['desired_range']+term['pause_band_m']):
                if self.terminal != 'pause':
                    self.terminal, self.pause_start, self.pause_pairs = 'pause', now, 0
                held = self._terminal(now, rho)
                return held if held is not None else self._hold_still('confirming_standoff')
            # A widened uncertainty interval is not evidence of physical proximity.
            # Stop, but allow fresh observations to recover before permanently latching.
            return self._stop('HOLD', 'clearance_uncertain')
        decel = cfg['braking_deceleration']
        safe_speed = max(0., -decel*delay+np.sqrt((decel*delay)**2+2*decel*available))
        x = self.observer.state
        target_speed = np.hypot(x[2], x[3])
        # With approach_design, the bearing-only label is a real baseline (constant speed, fixed bearing gain,
        # range used only for the stop); without it all labels share the legacy fixed-gain approach law.
        baseline = approach and cfg['controller'] == 'bearing_only' and cfg.get('approach_design') is not None
        k_rho = k_beta = None
        if approach and not baseline:
            k_rho, k_beta = approach_gains(cfg, rho, self.speed_est, cfg['controller'])
        if term:
            held = self._terminal(now, rho)
            if held is not None:
                return held
        else:
            terminal_braking = self.speed_est**2/(2*cfg['braking_deceleration'])+self.speed_est*cfg['dt']+.02
            terminal_band = terminal_braking if k_rho is None else max(terminal_braking,cfg['min_speed']/k_rho+.02)
            if approach and rho <= cfg['desired_range']+terminal_band:
                self.stop_latched = True
                self.stop_reason = 'stationary_target_standoff'
                return self._stop('STOP', self.stop_reason)
        eps = float(np.arctan2(x[3], x[2])) if target_speed > .05 else 0.
        # The heading gain is used only in its local design region.
        eps = float(np.clip(eps, -np.deg2rad(45), np.deg2rad(45)))
        error = rho-cfg['desired_range']
        pursuit = (cfg.get('pursuit_feedforward', False) and not approach
                   and cfg['controller'] in ('lqi', 'place'))
        if pursuit:
            # LOS / pursuit feedforward from the EKF's target-velocity estimate (follower frame):
            #   rho'    = v_par - v_f cos(beta)                     -> v_ff   = v_par / cos(beta)
            #   lambda' = (v_perp + v_f sin(beta)) / rho, beta' = lambda' - omega -> omega_ff = lambda'
            # so the feedback u only has to remove the errors (beta' = -k beta, rho' ~ -k e).
            # The heading state eps is then redundant (it is the linearized lambda' term), so it is not fed back.
            # It replaces the fixed nominal_speed + K eps of the plain law, which assumed v_t = v0.
            u = -self.K @ np.array([error, beta, 0., self.integral])
            c, s = np.cos(beta), np.sin(beta)
            v_par, v_perp = x[2]*c+x[3]*s, -x[2]*s+x[3]*c
            g = cfg.get('feedforward_gain', 1.)
            v_ff = max(0., v_par)/max(c, .5)
            # The horn sits horn_offset_m ahead of the rear axle, so yawing also moves the sensor sideways:
            # beta' = (v_perp + v_f sin beta)/rho - omega (1 + l cos(beta)/rho) -> divide by (rho + l cos beta).
            ell = cfg.get('horn_offset_m', 0.)
            yaw_ff = (v_perp+self.speed_est*s)/max(rho+ell*c, .3)
            # feedforward_tau_s low-passes both terms: the EKF velocity moves with every 0.5 s pair, and an
            # unfiltered feedforward passes that noise straight to the motor command.
            tau = cfg.get('feedforward_tau_s', 0.)
            k = 1. if tau <= 0 or self.ff_state is None else 1-np.exp(-cfg['dt']/tau)
            prev = self.ff_state if self.ff_state is not None else (v_ff, yaw_ff)
            self.ff_state = (prev[0]+k*(v_ff-prev[0]), prev[1]+k*(yaw_ff-prev[1]))
            v_ff, yaw_ff = self.ff_state
            # feedforward_terms: 'both' (default), 'speed' or 'yaw' (LOS-rate steering only).
            terms = cfg.get('feedforward_terms', 'both')
            desired_speed = g*v_ff+u[0] if terms in ('both', 'speed') else cfg['nominal_speed']+u[0]
            if terms in ('both', 'yaw'):
                u[1] += g*yaw_ff
            else:
                u[1] -= self.K[1, 2]*eps   # keep the plain law's heading term when the yaw feedforward is off
        else:
            u = -self.K @ np.array([error, beta, eps, self.integral])
            desired_speed = cfg['baseline_speed'] if cfg['controller'] == 'bearing_only' else cfg['nominal_speed']+u[0]
        if baseline:
            desired_speed = cfg['baseline_speed']
            u[1] = cfg['baseline_bearing_gain']*beta
        elif approach:
            desired_speed = k_rho*error
            u[1] = k_beta*beta
        creep = bool(term) and self.terminal == 'creep'
        if creep:
            desired_speed = term['creep_speed']
        limit = min(cfg['max_speed'], safe_speed)
        speed = float(np.clip(desired_speed, 0, limit))
        # Large bearing => reduce forward speed while retaining feasible curvature.
        speed *= max(.25, np.cos(beta)**2)
        if creep and limit >= cfg['min_speed']:
            speed = max(speed, cfg['min_speed'])   # the cos^2 cut must not stall the creep in the deadband
        if 0 < speed < cfg['min_speed']:
            speed = 0.
        max_yaw = speed/cfg['wheelbase']*np.tan(np.deg2rad(cfg['max_steer_deg']))
        yaw = float(np.clip(u[1], -max_yaw, max_yaw))
        steering = float(np.arctan2(cfg['wheelbase']*yaw, speed)) if speed > 0 else 0.
        if cfg['controller'] != 'bearing_only' and cfg.get('mission','follow') == 'follow':
            # Back calculation tracks the actually realizable speed, with a 1 s unwind time.
            ki = -self.K[0, 3]
            unwind = (speed-desired_speed)/ki if abs(ki) > 1e-8 else 0.
            self.integral = float(np.clip(self.integral+cfg['dt']*(error+unwind),
                                         -cfg['integral_limit'], cfg['integral_limit']))
        self.mode, self.reason = 'TRACK', 'tracking'
        # Plain floats: numpy scalars leak into logs and JSON summaries otherwise.
        self.speed_command, self.steer_command = float(speed), float(steering)
        return self.speed_command, self.steer_command

    def _stop(self, mode, reason):
        self.mode, self.reason = mode, reason
        self.speed_command = self.steer_command = 0.
        # integral_on_stop = 'hold' keeps the learned speed offset through short HOLD/ACQUIRE stops
        # (it is frozen while stopped, since no integration happens here); 'reset' is the original behaviour.
        if self.cfg.get('integral_on_stop', 'reset') == 'reset' or mode == 'STOP':
            self.integral = 0.
        return 0., 0.

    def _terminal(self, now, rho):
        """Pause, confirm, creep (terminal_confirm): the stand-off is never latched on readings taken
        while driving.

        Within pause_band_m of d* the rover stops and waits for `pairs` fresh pairs captured at rest
        (settle_s after the stop, so without motor noise). With the stationary-target observer they are
        averaged with the whole approach. Then it latches if rho_hat <= d* + accept_band_m, creeps at
        creep_speed if rho_hat is still within the pause band, or resumes the approach law beyond it.
        A creep pauses again at d* + accept_band_m. max_cycles bounds the loop; overshoot cannot be undone
        (no reverse), so a reading below d* also latches after its confirmation."""
        term = self.cfg['terminal_confirm']; d = self.cfg['desired_range']
        if self.terminal == 'pause':
            # pause_timeout_s: rejected pairs at rest must not hold the rover forever; decide on what is there.
            if self.pause_pairs < term['pairs'] and now-self.pause_start < term.get('pause_timeout_s', 6.):
                return self._hold_still('confirming_standoff')
            self.pause_cycles += 1
            if rho <= d+term['accept_band_m'] or self.pause_cycles >= term['max_cycles']:
                self.stop_latched = True
                self.stop_reason = 'stationary_target_standoff'
                return self._stop('STOP', self.stop_reason)
            self.terminal = 'creep' if rho <= d+term['pause_band_m'] else 'approach'
            return None
        if rho <= d+(term['accept_band_m'] if self.terminal == 'creep' else term['pause_band_m']):
            self.terminal, self.pause_start, self.pause_pairs = 'pause', now, 0
            return self._hold_still('confirming_standoff')
        return None

    def _hold_still(self, reason):
        # Stopped but still tracking: the horn keeps following the estimate and pairs keep correcting it.
        self.mode, self.reason = 'TRACK', reason
        self.speed_command = self.steer_command = 0.
        return 0., 0.

    def horn_command(self, now):
        # Horn span may be asymmetric: [-horn_limit_deg, +horn_limit_left_deg] (servo range).
        lo = -(self.cfg['horn_limit_deg']-self.cfg['dither_deg'])
        hi = self.cfg.get('horn_limit_left_deg', self.cfg['horn_limit_deg'])-self.cfg['dither_deg']
        if self.mode == 'TRACK' and self.observer.initialized:
            self.horn_center = float(np.rad2deg(np.arctan2(self.observer.state[1], self.observer.state[0])))
        if self.mode == 'TRACK' or now-self.last_accepted < 3.:
            return float(np.clip(self.horn_center, lo, hi))
        # Stationary scan; never rotate the chassis for acquisition.
        centers = [float(np.clip(self.horn_center, lo, hi)), lo, 0., hi]
        return centers[int((now-self.scan_start)/(self.cfg['measurement_period']*(self.cfg['acquire_pairs']+1))) % len(centers)]
