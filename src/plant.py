"""
VehiclePlant: Simplified single-wheel vehicle dynamics model.
Tracks vehicle speed (v), wheel angular speed (omega), and computes slip ratio.

Uses a realistic tire force model where force DROPS after peak slip,
making wheelspin actually hurt acceleration.
"""
import math


class VehiclePlant:
    def __init__(self, mass=300.0, wheel_radius=0.33, mu=0.9, dt=0.02):
        """
        Args:
            mass: vehicle mass (kg)
            wheel_radius: tire radius (m)
            mu: tire-road friction coefficient (0.9=dry, 0.5=wet, 0.2=ice)
            dt: simulation time step (s)
        """
        self.mass = mass
        self.wheel_radius = wheel_radius
        self.mu = mu
        self.dt = dt
        
        # State
        self.v = 0.0          # vehicle speed (m/s)
        self.omega = 0.0      # wheel angular velocity (rad/s)
        
        # Constants - MORE POWERFUL ENGINE to make TC matter
        self.I_wheel = 1.0    # wheel rotational inertia (kg·m²) - slightly lower
        self.drag_coeff = 0.35 # air drag coefficient
        self.max_torque = 600.0  # Max engine torque (N·m) - INCREASED from 400
        
    @property
    def wheel_speed(self):
        """Linear speed at wheel edge (m/s)"""
        return self.omega * self.wheel_radius
    
    @property
    def slip_ratio(self):
        """
        Slip ratio: (wheel_speed - vehicle_speed) / reference_speed
        
        Uses proper denominator to avoid division by zero at low speeds.
        At standstill, use wheel speed as reference if wheel is spinning.
        """
        # Use the maximum of vehicle speed and wheel speed as reference
        # This prevents infinite slip at standstill
        v_ref = max(self.v, self.wheel_speed, 1.0)  # minimum 1 m/s reference
        raw_slip = (self.wheel_speed - self.v) / v_ref
        return raw_slip
    
    @property
    def slip_ratio_clamped(self):
        """Slip ratio clamped to realistic range [-1, 1] for display/stats"""
        return max(-1.0, min(self.slip_ratio, 1.0))
    
    def step(self, torque_cmd):
        """
        Advance physics by one time step.
        
        Args:
            torque_cmd: engine torque command (N·m), clamped to max_torque
        """
        torque_cmd = max(0.0, min(torque_cmd, self.max_torque))
        
        # Tire force using simplified Pacejka-like model
        # Force rises to peak at optimal slip, then DROPS with more slip
        slip = self.slip_ratio
        slip_abs = min(abs(slip), 1.0)  # clamp to [0, 1]
        
        normal_force = self.mass * 9.81
        max_tire_force = self.mu * normal_force
        
        # Pacejka-like curve parameters
        optimal_slip = 0.10  # Peak grip at 10% slip
        
        if slip_abs <= optimal_slip:
            # Rising region: linear increase to peak
            force_ratio = slip_abs / optimal_slip
        else:
            # Falling region: force DROPS after peak (this is key!)
            # At 100% slip, force drops to ~40% of peak
            overshoot = (slip_abs - optimal_slip) / (1.0 - optimal_slip)
            force_ratio = 1.0 - 0.6 * overshoot  # drops to 0.4 at full slip
        
        tire_force = force_ratio * max_tire_force
        if slip < 0:
            tire_force = -tire_force
        
        # Vehicle dynamics: F_net = tire_force - drag
        drag = self.drag_coeff * self.v**2
        accel = (tire_force - drag) / self.mass
        self.v += accel * self.dt
        self.v = max(0.0, self.v)  # no negative speed
        
        # Wheel dynamics: torque - brake torque from tire force
        brake_torque = tire_force * self.wheel_radius
        wheel_accel = (torque_cmd - brake_torque) / self.I_wheel
        self.omega += wheel_accel * self.dt
        self.omega = max(0.0, self.omega)  # no negative rotation
    
    def reset(self):
        """Reset to standstill"""
        self.v = 0.0
        self.omega = 0.0
