"""
Simulation: Main loop tying plant, sensors, and controller together.
Supports interactive mode with user controls for throttle and TC.
"""


class SimulationLog:
    def __init__(self):
        self.data = []
    
    def record(self, tick, time, mode, v, wheel_speed, slip, torque_cmd, tc_enabled=True):
        self.data.append({
            'tick': tick,
            'time': time,
            'mode': mode,
            'v': v,
            'wheel_speed': wheel_speed,
            'slip': slip,
            'torque_cmd': torque_cmd,
            'tc_enabled': tc_enabled,
        })
    
    def summary(self):
        if not self.data:
            return "No data"
        last = self.data[-1]
        return (f"Final: {last['v']*3.6:.1f} km/h, "
                f"Mode: {last['mode']}, "
                f"Total ticks: {len(self.data)}")
    
    def clear(self):
        """Clear all recorded data"""
        self.data = []


def run_simulation(plant, controller, sensors, num_ticks=500, visualizer=None):
    """
    Run closed-loop simulation.
    
    Args:
        plant: VehiclePlant instance
        controller: TractionController instance
        sensors: Sensors instance
        num_ticks: number of simulation steps
        visualizer: optional Visualizer instance for real-time display
    
    Returns:
        SimulationLog
    """
    log = SimulationLog()
    dt = plant.dt
    
    for tick in range(num_ticks):
        time = tick * dt
        
        # Handle interactive controls if visualizer is present
        if visualizer:
            inputs = visualizer.get_user_inputs()
            
            # Handle reset request
            if inputs['reset_requested']:
                plant.reset()
                controller.reset()
                log.clear()
                visualizer.clear_requests()
                continue
            
            # Handle mode change request
            if inputs['mode_change']:
                controller._transition_to(inputs['mode_change'])
                visualizer.clear_requests()
            
            # Update TC state
            controller.set_tc_enabled(inputs['tc_enabled'])
            
            # Update throttle - if user is actively controlling
            if inputs['user_throttle_active'] and inputs['throttle'] > 0:
                controller.set_external_throttle(inputs['throttle'])
            else:
                controller.set_external_throttle(None)  # Auto mode
        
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
            torque_cmd=torque_cmd,
            tc_enabled=controller.tc_enabled
        )
        
        # Visualize
        if visualizer:
            visualizer.update(plant, controller, tick, time)
            if visualizer.should_quit():
                break
    
    return log


def run_interactive_simulation(plant, controller, sensors, visualizer, max_ticks=None):
    """
    Run an interactive simulation that continues until user quits.
    
    Args:
        plant: VehiclePlant instance
        controller: TractionController instance
        sensors: Sensors instance
        visualizer: Visualizer instance (required for interactive mode)
        max_ticks: Optional maximum ticks (None = run indefinitely)
    
    Returns:
        SimulationLog
    """
    log = SimulationLog()
    dt = plant.dt
    tick = 0
    
    while not visualizer.should_quit():
        time = tick * dt
        
        # Get user inputs
        inputs = visualizer.get_user_inputs()
        
        # Handle reset request
        if inputs['reset_requested']:
            plant.reset()
            controller.reset()
            log.clear()
            tick = 0
            visualizer.clear_requests()
            continue
        
        # Handle mode change request
        if inputs['mode_change']:
            controller._transition_to(inputs['mode_change'])
            visualizer.clear_requests()
        
        # Update TC state
        controller.set_tc_enabled(inputs['tc_enabled'])
        
        # Update throttle
        if inputs['user_throttle_active'] and inputs['throttle'] > 0:
            controller.set_external_throttle(inputs['throttle'])
        else:
            controller.set_external_throttle(None)
        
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
            torque_cmd=torque_cmd,
            tc_enabled=controller.tc_enabled
        )
        
        # Visualize
        visualizer.update(plant, controller, tick, time)
        
        tick += 1
        
        # Check max ticks
        if max_ticks and tick >= max_ticks:
            break
    
    return log
