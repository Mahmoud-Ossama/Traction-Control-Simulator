"""
Scenario 4: Interactive Mode
Full user control with throttle slider and TC toggle.
Use this to experiment with traction control on/off and different throttle inputs.

Controls:
  - Mouse drag on throttle slider (right side)
  - [↑/↓] keys to adjust throttle
  - [SPACE] full throttle (hold)
  - [T] toggle traction control on/off
  - [R] reset simulation
  - [1/2/3] switch modes (LAUNCH/RACE/WET)
  - [ESC] quit
"""
import sys
import os
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))

from src.plant import VehiclePlant
from src.controller import TractionController
from src.sensors import Sensors
from src.simulation import run_interactive_simulation
from src.visualizer import Visualizer


def main():
    print("=" * 70)
    print("INTERACTIVE MODE - SPORT CAR TRACTION CONTROL")
    print("=" * 70)
    print("\nControls:")
    print("  [↑/↓]    - Adjust throttle")
    print("  [SPACE]  - Full throttle (hold)")
    print("  [T]      - Toggle Traction Control ON/OFF")
    print("  [R]      - Reset simulation")
    print("  [1/2/3]  - Switch mode (LAUNCH/RACE/WET)")
    print("  [ESC]    - Quit")
    print("\nMouse:")
    print("  - Drag the throttle slider on the right")
    print("  - Click buttons in the control panel")
    print("=" * 70)
    print("\nStarting interactive simulation...")
    print("Try turning TC OFF and applying full throttle to see wheel spin!")
    print("=" * 70)
    
    # Setup - start on dry road in RACE mode
    plant = VehiclePlant(mass=300.0, wheel_radius=0.33, mu=0.9, dt=0.02)
    controller = TractionController(mode=TractionController.RACE)
    sensors = Sensors(plant, noise_stddev=0.0)
    visualizer = Visualizer(width=1200, height=800, target_fps=50)
    
    # Run interactive simulation (no tick limit)
    log = run_interactive_simulation(plant, controller, sensors, visualizer)
    
    # Cleanup
    visualizer.close()
    
    # Results
    print("\n" + "=" * 70)
    print("SESSION ENDED")
    print("=" * 70)
    if log.data:
        print(f"  Total time: {log.data[-1]['time']:.1f}s")
        print(f"  Final speed: {plant.v * 3.6:.1f} km/h")
        print(f"  Final mode: {controller.mode}")
        print(f"  Torque cuts: {controller.torque_cuts}")
        print(f"  Mode switches: {controller.mode_switches}")
    print("=" * 70)


if __name__ == "__main__":
    main()
