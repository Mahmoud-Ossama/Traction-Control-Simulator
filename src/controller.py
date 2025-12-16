"""
TractionController: FSM-based traction + launch control.
Modes: LAUNCH, RACE, WET, FAULT
Events: slip_high, launch_done, sensor_fault
Supports TC enable/disable and external throttle input.

TC actively limits slip to target values, which IMPROVES acceleration
because the tire force curve drops after peak slip.
"""


class TractionController:
    # Modes
    LAUNCH = "LAUNCH"
    RACE = "RACE"
    WET = "WET"
    FAULT = "FAULT"
    
    def __init__(self, mode=RACE):
        self.mode = mode
        
        # Slip targets by mode - these are the OPTIMAL slip values
        self.slip_targets = {
            self.LAUNCH: 0.12,  # slightly aggressive
            self.RACE: 0.10,    # optimal grip
            self.WET: 0.06,     # conservative for wet
            self.FAULT: 0.04,   # very safe
        }
        
        # Torque limits by mode (N·m) - INCREASED for more wheelspin potential
        self.torque_limits = {
            self.LAUNCH: 600.0,
            self.RACE: 600.0,
            self.WET: 400.0,
            self.FAULT: 200.0,
        }
        
        # Control state
        self.torque_cmd = 0.0
        self.slip_high_timer = 0
        self.launch_speed_threshold = 15.0  # m/s (~54 km/h)
        
        # Traction control state
        self.tc_enabled = True
        self.external_throttle = None  # None = auto, 0.0-1.0 = user control
        
        # Statistics
        self.torque_cuts = 0
        self.mode_switches = 0
    
    def set_tc_enabled(self, enabled):
        """Enable or disable traction control"""
        self.tc_enabled = enabled
    
    def set_external_throttle(self, throttle):
        """Set external throttle input (0.0 to 1.0) or None for auto"""
        self.external_throttle = throttle
    
    def step(self, v_measured, wheel_speed_measured, dt):
        """
        Compute torque command based on measurements.
        
        Args:
            v_measured: vehicle speed (m/s) or None if sensor fault
            wheel_speed_measured: wheel speed (m/s) or None if fault
            dt: time step (s)
        
        Returns:
            torque_cmd (N·m)
        """
        max_torque = self.torque_limits[self.mode]
        
        # If external throttle is active, use it as base torque
        if self.external_throttle is not None:
            base_torque = self.external_throttle * max_torque
        else:
            base_torque = None  # Will use automatic ramping
        
        # Sensor fault detection
        if v_measured is None or wheel_speed_measured is None:
            self._transition_to(self.FAULT)
            self.torque_cmd = self._safe_torque()
            return self.torque_cmd
        
        # Compute slip
        epsilon = 0.1
        slip = (wheel_speed_measured - v_measured) / max(v_measured, epsilon)
        
        # Mode transitions
        if self.mode == self.LAUNCH and v_measured > self.launch_speed_threshold:
            self._transition_to(self.RACE)
        
        # Slip-based control (Traction Control)
        target_slip = self.slip_targets[self.mode]
        slip_error = slip - target_slip
        
        if base_torque is not None:
            # User is controlling throttle
            self.torque_cmd = base_torque
            
            # Apply traction control intervention if enabled
            # TC reacts QUICKLY and AGGRESSIVELY to prevent wheelspin
            if self.tc_enabled and slip_error > 0.02:  # React earlier (2% over target)
                self.slip_high_timer += dt
                if self.slip_high_timer > 0.02:  # React after just 20ms
                    # Aggressive TC intervention - proportional to slip error
                    # The more slip, the more we cut torque
                    reduction_factor = min(slip_error * 5.0, 0.8)  # Up to 80% cut
                    self.torque_cmd *= (1.0 - reduction_factor)
                    self.torque_cuts += 1
            else:
                self.slip_high_timer = 0
        else:
            # Automatic throttle mode
            if self.tc_enabled and slip_error > 0.02:  # slip too high
                self.slip_high_timer += dt
                if self.slip_high_timer > 0.02:  # React quickly
                    # Aggressive cut
                    self.torque_cmd *= 0.5
                    self.torque_cuts += 1
            else:
                self.slip_high_timer = 0
                # Gradually increase torque
                self.torque_cmd += 30.0 * dt / 0.02
        
        # Clamp
        self.torque_cmd = max(0.0, min(self.torque_cmd, max_torque))
        
        return self.torque_cmd
    
    def _transition_to(self, new_mode):
        if new_mode != self.mode:
            self.mode = new_mode
            self.mode_switches += 1
            self.slip_high_timer = 0
    
    def _safe_torque(self):
        """Return safe torque during fault"""
        return self.torque_limits[self.FAULT] * 0.3
    
    def reset(self, mode=None):
        """Reset controller state"""
        if mode is not None:
            self.mode = mode
        self.torque_cmd = 0.0
        self.slip_high_timer = 0
        self.torque_cuts = 0
        self.mode_switches = 0
        self.external_throttle = None
