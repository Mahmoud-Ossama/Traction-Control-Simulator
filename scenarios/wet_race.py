"""
Scenario 2: Wet Road Racing
Conservative driving on wet road (μ=0.5) in WET mode.
Demonstrates increased torque cuts and careful traction management for sport cars.
"""
import sys
import os
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))

from src.plant import VehiclePlant
from src.controller import TractionController
from src.sensors import Sensors
from src.simulation import run_simulation
from src.visualizer import Visualizer


def main():
    print("=" * 60)
    print("SCENARIO 2: WET ROAD RACING")
    print("=" * 60)
    print("Configuration:")
    print("  - Road condition: WET (μ=0.5)")
    print("  - Initial mode: WET")
    print("  - Expected: Slower acceleration, more torque cuts")
    print("=" * 60)
    
    # Setup
    plant = VehiclePlant(mass=300.0, wheel_radius=0.33, mu=0.5, dt=0.02)
    controller = TractionController(mode=TractionController.WET)
    sensors = Sensors(plant, noise_stddev=0.0)
    visualizer = Visualizer(width=1200, height=800, target_fps=50)
    
    # Run with visualization
    log = run_simulation(plant, controller, sensors, num_ticks=600, visualizer=visualizer)
    
    # Cleanup
    visualizer.close()
    
    # Results
    print("\nResults:")
    print(f"  Final speed: {plant.v * 3.6:.1f} km/h")
    print(f"  Final mode: {controller.mode}")
    print(f"  Torque cuts: {controller.torque_cuts}")
    print(f"  Mode switches: {controller.mode_switches}")
    print("=" * 60)


if __name__ == "__main__":
    main()
