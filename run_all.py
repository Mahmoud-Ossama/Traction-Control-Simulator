"""
Run All Scenarios
Executes all three scenarios sequentially and provides a summary comparison.
Press ESC or close window to skip to next scenario.
"""
import sys
import os
sys.path.insert(0, os.path.abspath(os.path.dirname(__file__)))

from src.plant import VehiclePlant
from src.controller import TractionController
from src.sensors import Sensors
from src.simulation import run_simulation
from src.visualizer import Visualizer


def run_scenario(name, plant, controller, sensors, num_ticks=600):
    """Run a single scenario with visualization"""
    print("\n" + "=" * 70)
    print(f"RUNNING: {name}")
    print("=" * 70)
    
    visualizer = Visualizer(width=1200, height=800, target_fps=50)
    log = run_simulation(plant, controller, sensors, num_ticks, visualizer)
    visualizer.close()
    
    return {
        'name': name,
        'final_speed': plant.v * 3.6,
        'final_mode': controller.mode,
        'torque_cuts': controller.torque_cuts,
        'mode_switches': controller.mode_switches,
    }


def main():
    print("=" * 70)
    print("SPORT CAR TRACTION + LAUNCH CONTROL - ALL SCENARIOS")
    print("Cyber-Physical Systems Demonstration")
    print("=" * 70)
    print("\nPress ESC or close window to skip to next scenario")
    print("=" * 70)
    
    results = []
    
    # Scenario 1: Dry Launch
    plant1 = VehiclePlant(mass=300.0, wheel_radius=0.33, mu=0.9, dt=0.02)
    controller1 = TractionController(mode=TractionController.LAUNCH)
    sensors1 = Sensors(plant1, noise_stddev=0.0)
    results.append(run_scenario("Scenario 1: Dry Road Launch", plant1, controller1, sensors1, 600))
    
    # Scenario 2: Wet Race
    plant2 = VehiclePlant(mass=300.0, wheel_radius=0.33, mu=0.5, dt=0.02)
    controller2 = TractionController(mode=TractionController.WET)
    sensors2 = Sensors(plant2, noise_stddev=0.0)
    results.append(run_scenario("Scenario 2: Wet Road Racing", plant2, controller2, sensors2, 600))
    
    # Scenario 3: Fault Injection
    plant3 = VehiclePlant(mass=300.0, wheel_radius=0.33, mu=0.9, dt=0.02)
    controller3 = TractionController(mode=TractionController.RACE)
    sensors3 = Sensors(plant3, noise_stddev=0.0)
    
    # Custom loop for fault injection
    visualizer = Visualizer(width=1200, height=800, target_fps=50)
    fault_tick = 100
    
    print("\n" + "=" * 70)
    print("RUNNING: Scenario 3: Sensor Fault Injection")
    print(f"Fault will be injected at tick {fault_tick}")
    print("=" * 70)
    
    from src.simulation import SimulationLog
    log = SimulationLog()
    dt = plant3.dt
    
    for tick in range(600):
        if tick == fault_tick:
            sensors3.inject_fault(True)
            print(f"\n[FAULT INJECTED at tick {tick}]")
        
        v_meas = sensors3.read_vehicle_speed()
        ws_meas = sensors3.read_wheel_speed()
        torque_cmd = controller3.step(v_meas, ws_meas, dt)
        plant3.step(torque_cmd)
        log.record(tick, tick * dt, controller3.mode, plant3.v, plant3.wheel_speed, plant3.slip_ratio, torque_cmd)
        
        visualizer.update(plant3, controller3, tick, tick * dt)
        if visualizer.should_quit():
            break
    
    visualizer.close()
    
    results.append({
        'name': 'Scenario 3: Fault Injection',
        'final_speed': plant3.v * 3.6,
        'final_mode': controller3.mode,
        'torque_cuts': controller3.torque_cuts,
        'mode_switches': controller3.mode_switches,
    })
    
    # Summary Table
    print("\n" + "=" * 70)
    print("SUMMARY - ALL SCENARIOS")
    print("=" * 70)
    print(f"{'Scenario':<35} {'Speed (km/h)':<15} {'Mode':<10} {'Cuts':<8} {'Switches':<10}")
    print("-" * 70)
    for r in results:
        print(f"{r['name']:<35} {r['final_speed']:<15.1f} {r['final_mode']:<10} {r['torque_cuts']:<8} {r['mode_switches']:<10}")
    print("=" * 70)
    
    print("\nKey Observations:")
    print("  1. Dry launch achieves highest speed with LAUNCH→RACE transition")
    print("  2. Wet conditions show more torque cuts and conservative control")
    print("  3. Fault injection triggers safety mode with reduced torque")
    print("=" * 70)


if __name__ == "__main__":
    main()
