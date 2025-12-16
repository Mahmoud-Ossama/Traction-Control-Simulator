"""
Sensors: Read plant state with optional noise/faults.
"""
import random


class Sensors:
    def __init__(self, plant, noise_stddev=0.0):
        """
        Args:
            plant: VehiclePlant instance
            noise_stddev: Gaussian noise level (m/s) for speed measurements
        """
        self.plant = plant
        self.noise_stddev = noise_stddev
        self._fault_active = False
    
    def read_vehicle_speed(self):
        """Measured vehicle speed (m/s)"""
        if self._fault_active:
            return None
        v = self.plant.v
        if self.noise_stddev > 0:
            v += random.gauss(0, self.noise_stddev)
        return max(0.0, v)
    
    def read_wheel_speed(self):
        """Measured wheel linear speed (m/s)"""
        if self._fault_active:
            return None
        ws = self.plant.wheel_speed
        if self.noise_stddev > 0:
            ws += random.gauss(0, self.noise_stddev)
        return max(0.0, ws)
    
    def inject_fault(self, active=True):
        """Simulate sensor dropout"""
        self._fault_active = active
    
    @property
    def fault_active(self):
        return self._fault_active
