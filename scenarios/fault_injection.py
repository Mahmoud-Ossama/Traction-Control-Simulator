"""
Scenario 3: Sensor Fault Injection
Dry road start with sensor dropout at tick 100.
Demonstrates fault detection and safe mode degradation for sport car traction control.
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
    print("SCENARIO 3: SENSOR FAULT INJECTION")
    print("=" * 60)
    print("Configuration:")
    print("  - Road condition: DRY (μ=0.9)")
    print("  - Initial mode: RACE")
    print("  - Fault injection: Tick 100 (sensor dropout)")
    print("  - Expected: Mode switch to FAULT, torque reduction")
    print("=" * 60)
    
    # Setup
    plant = VehiclePlant(mass=300.0, wheel_radius=0.33, mu=0.9, dt=0.02)
    controller = TractionController(mode=TractionController.RACE)
    sensors = Sensors(plant, noise_stddev=0.0)
    visualizer = Visualizer(width=1200, height=800, target_fps=50)
    
    # Custom simulation loop with fault injection
    log = run_simulation_with_fault(plant, controller, sensors, visualizer)
    
    # Cleanup
    visualizer.close()
    
    # Results
    print("\nResults:")
    print(f"  Final speed: {plant.v * 3.6:.1f} km/h")
    print(f"  Final mode: {controller.mode}")
    print(f"  Torque cuts: {controller.torque_cuts}")
    print(f"  Mode switches: {controller.mode_switches}")
    print("=" * 60)


def run_simulation_with_fault(plant, controller, sensors, visualizer, fault_tick=100):
    """Custom simulation with fault injection at specific tick"""
    from src.simulation import SimulationLog
    
    log = SimulationLog()
    dt = plant.dt
    num_ticks = 600
    fault_injected = False
    
    for tick in range(num_ticks):
        time = tick * dt
        
        # Inject fault at specified tick
        if tick == fault_tick and not fault_injected:
            print(f"\n[FAULT INJECTED at tick {tick}]")
            sensors.inject_fault(True)
            fault_injected = True
        
        # Read sensors
        v_meas = sensors.read_vehicle_speed()
        ws_meas = sensors.read_wheel_speed()
        
        # Controller step
        torque_cmd = controller.step(v_meas, ws_meas, dt)
        
        # Plant step
        plant.step(torque_cmd)
        
        # Log
        log.record(
            tick=tick,
            time=time,
            mode=controller.mode,
            v=plant.v,
            wheel_speed=plant.wheel_speed,
            slip=plant.slip_ratio,
            torque_cmd=torque_cmd
        )
        
        # Visualize
        if visualizer:
            visualizer.update(plant, controller, tick, time)
            if visualizer.should_quit():
                break
    
    return log


if __name__ == "__main__":
    main()
