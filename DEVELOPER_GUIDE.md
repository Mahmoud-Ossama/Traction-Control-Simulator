# Developer Guide for LLMs: F1 Traction + Launch Control Simulator

## Project Overview

**Type:** Cyber-Physical System (CPS) Simulation  
**Domain:** Automotive Control Systems  
**Implementation:** Python + Pygame  
**Architecture:** Model-View-Controller (Plant-Controller-Visualizer)

This is a hybrid system simulator demonstrating **discrete state machines** (FSM) coupled with **continuous dynamics** (vehicle physics). It models Formula 1-style traction and launch control with real-time visualization.

---

## Directory Structure

```
Launch_control/
├── README.md                    # User-facing documentation
├── requirements.txt             # Dependencies (pygame>=2.5.0)
├── run_all.py                   # Main entry point: runs all scenarios
├── src/                         # Core library modules
│   ├── __init__.py             # Package marker
│   ├── plant.py                # Physical plant simulation
│   ├── controller.py           # FSM traction controller
│   ├── sensors.py              # Sensor abstraction layer
│   ├── simulation.py           # Simulation loop orchestrator
│   └── visualizer.py           # Pygame real-time dashboard
└── scenarios/                   # Executable demonstration scripts
    ├── dry_launch.py           # Scenario 1: Aggressive start
    ├── wet_race.py             # Scenario 2: Low friction
    └── fault_injection.py      # Scenario 3: Sensor failure
```

---

## Core Concepts & CPS Mapping

### 1. Physical Plant (`src/plant.py`)

**Purpose:** Models continuous vehicle dynamics.

**Key Equations:**
- Vehicle longitudinal motion: `v' = (F_tire - F_drag) / m`
- Wheel rotational dynamics: `ω' = (T_engine - T_brake) / I_wheel`
- Slip ratio: `s = (v_wheel - v_vehicle) / max(v_vehicle, ε)`

**State Variables:**
- `v` (float): Vehicle linear speed (m/s)
- `omega` (float): Wheel angular velocity (rad/s)

**Parameters:**
- `mass`: Vehicle mass (kg), default 300
- `wheel_radius`: Tire radius (m), default 0.33
- `mu`: Road friction coefficient (0.9=dry, 0.5=wet, 0.2=ice)
- `dt`: Discrete time step (s), default 0.02 (50 Hz)

**Methods:**
- `step(torque_cmd)`: Euler integration one time step forward
- `reset()`: Return to standstill (v=0, ω=0)

**Physics Notes:**
- Tire force uses simplified linear model with saturation at peak slip (~0.15)
- Drag force: `F_drag = c * v²`
- Normal force determines max tire force: `F_max = μ * m * g`

---

### 2. Controller (`src/controller.py`)

**Purpose:** Implements a 4-mode FSM with slip-based feedback control.

**Finite State Machine:**

```
Modes: {LAUNCH, RACE, WET, FAULT}

Transitions:
  LAUNCH → RACE    : when v > 15 m/s (54 km/h)
  ANY → FAULT      : when sensor dropout detected
  (WET and RACE are terminal states unless fault occurs)
```

**Mode Parameters:**

| Mode    | Slip Target | Max Torque | Purpose                |
|---------|-------------|------------|------------------------|
| LAUNCH  | 0.20        | 400 N·m    | Aggressive start       |
| RACE    | 0.12        | 400 N·m    | Normal driving         |
| WET     | 0.08        | 300 N·m    | Low friction safety    |
| FAULT   | 0.05        | 150 N·m    | Sensor failure fallback|

**Control Law:**
```python
slip_error = slip_measured - slip_target

if slip_error > 0.05:  # Threshold
    if timer > 0.1s:   # Debounce
        torque -= 50   # Aggressive cut
        torque_cuts++
else:
    torque += 20       # Gentle ramp up
```

**Key Attributes:**
- `mode` (str): Current FSM state
- `torque_cmd` (float): Actuator command (0-400 N·m)
- `slip_high_timer` (float): Debounce timer for sustained slip
- `torque_cuts` (int): Statistics counter
- `mode_switches` (int): Transition counter

**Guards (Conditions):**
- Slip threshold: `slip > target + 0.05`
- Launch exit: `v > launch_speed_threshold`
- Sensor fault: `v_measured is None`

---

### 3. Sensors (`src/sensors.py`)

**Purpose:** Abstraction layer between plant and controller. Models sensor imperfections.

**Capabilities:**
- **Noise injection**: Gaussian noise (configurable `noise_stddev`)
- **Fault injection**: `inject_fault(True)` → returns `None` for all readings
- **Measurements**: `read_vehicle_speed()`, `read_wheel_speed()`

**Usage Pattern:**
```python
sensors = Sensors(plant, noise_stddev=0.1)
v = sensors.read_vehicle_speed()  # Plant's v + noise
sensors.inject_fault(True)
v = sensors.read_vehicle_speed()  # Returns None
```

---

### 4. Simulation Loop (`src/simulation.py`)

**Purpose:** Orchestrates closed-loop execution: Sensor → Controller → Actuator → Plant.

**Algorithm:**
```
for tick in 0..N:
    # Sense
    v_measured = sensors.read_vehicle_speed()
    ws_measured = sensors.read_wheel_speed()
    
    # Compute
    torque_cmd = controller.step(v_measured, ws_measured, dt)
    
    # Actuate
    plant.step(torque_cmd)
    
    # Log & Visualize
    log.record(tick, time, mode, v, slip, torque)
    if visualizer: visualizer.update(plant, controller, tick, time)
```

**Key Class: `SimulationLog`**
- Records trajectory: `{tick, time, mode, v, wheel_speed, slip, torque_cmd}`
- `summary()`: Returns human-readable final state

**Function: `run_simulation(plant, controller, sensors, num_ticks, visualizer=None)`**
- Returns: `SimulationLog` instance

---

### 5. Visualizer (`src/visualizer.py`)

**Purpose:** Real-time Pygame dashboard with enhanced visuals.

**Components:**

| Element           | Location      | Description                              |
|-------------------|---------------|------------------------------------------|
| Title Bar         | Top center    | "F1 TRACTION CONTROL" + subtitle         |
| Speedometer       | Left (200,250)| Analog gauge, 0-300 km/h, needle, glow   |
| Mode Indicator    | Right (750,180)| Colored box with glow (LAUNCH/RACE/WET/FAULT) |
| Slip Gauge        | Center (420)  | Horizontal bar, target zone, red glow if high |
| Torque Bar        | Bottom-left   | Gradient fill (green→yellow→red)         |
| Wheel Speed       | Bottom-right  | Purple bar                               |
| Info Panel        | Bottom        | Tick, time, cuts, switches, μ            |
| Particles         | Dynamic       | Spawn when slip is high                  |

**Visual Effects:**
- **Glow effects**: Multi-layer transparent rects around mode indicator
- **Particle system**: Spawns red particles during high slip, fade out over 30 frames
- **Dynamic background**: Color changes based on mode (FAULT=red tint) and μ (dry=blue, wet=dark)
- **Gradient bars**: Torque bar interpolates colors based on fill ratio

**Key Methods:**
- `update(plant, controller, tick, time)`: Render one frame at `target_fps`
- `should_quit()`: Returns `True` if user closes window or presses ESC
- `close()`: Cleanup pygame resources

**Performance:**
- Target: 50 FPS (configurable)
- Uses `pygame.display.flip()` + `clock.tick(fps)`

---

## Scenario Descriptions

### Scenario 1: Dry Launch (`scenarios/dry_launch.py`)

**Setup:**
- Road: μ=0.9 (dry asphalt)
- Mode: LAUNCH
- Duration: 600 ticks (12 seconds)

**Expected Behavior:**
1. Aggressive torque ramp
2. Mode transition LAUNCH → RACE at v ≈ 15 m/s
3. Minimal torque cuts (good traction)
4. Final speed: ~80-100 km/h

**Key Observation:** Demonstrates optimal traction control with mode switching.

---

### Scenario 2: Wet Race (`scenarios/wet_race.py`)

**Setup:**
- Road: μ=0.5 (wet surface)
- Mode: WET
- Duration: 600 ticks

**Expected Behavior:**
1. Conservative torque limit (300 N·m)
2. More frequent torque cuts (wheel slip easier)
3. Lower slip target (0.08 vs 0.12)
4. Final speed: ~60-70 km/h

**Key Observation:** Demonstrates adaptive control for degraded conditions.

---

### Scenario 3: Fault Injection (`scenarios/fault_injection.py`)

**Setup:**
- Road: μ=0.9
- Mode: RACE
- Fault: Sensor dropout at tick=100

**Expected Behavior:**
1. Normal acceleration 0-100 ticks
2. At tick 100: sensors return `None`
3. Controller detects fault → transitions to FAULT mode
4. Torque drops to safe level (45 N·m = 150 * 0.3)
5. Vehicle coasts, slip reduces

**Key Observation:** Demonstrates fault tolerance and safety degradation.

---

## Code Patterns & Idioms

### Pattern 1: Discrete Time Simulation
```python
dt = 0.02  # Fixed time step
for tick in range(num_ticks):
    time = tick * dt
    # ... update logic
```
**Why:** Deterministic, reproducible, easy to debug. Avoids real-time clock issues.

### Pattern 2: Guard-Based Transitions
```python
if self.mode == self.LAUNCH and v_measured > threshold:
    self._transition_to(self.RACE)
```
**Why:** Explicit, testable conditions for FSM transitions.

### Pattern 3: Sensor Abstraction
```python
v = sensors.read_vehicle_speed()  # May return None
if v is None:
    # Handle fault
```
**Why:** Decouples controller from plant, enables fault injection without modifying plant.

### Pattern 4: Statistics Tracking
```python
self.torque_cuts += 1
self.mode_switches += 1
```
**Why:** Enables quantitative comparison across scenarios.

### Pattern 5: Clamping/Saturation
```python
torque_cmd = max(0.0, min(torque_cmd, max_torque))
```
**Why:** Models actuator limits (real engines can't produce negative or infinite torque).

---

## Key Parameters for Tuning

| Parameter | Location | Default | Effect |
|-----------|----------|---------|--------|
| `mass` | Plant | 300 kg | Heavier = slower acceleration |
| `mu` | Plant | 0.9 | Lower = more slip, harder control |
| `dt` | Plant | 0.02 s | Smaller = more accurate, slower sim |
| `slip_targets` | Controller | 0.20/0.12/0.08 | Higher = more aggressive, riskier |
| `launch_speed_threshold` | Controller | 15 m/s | When to exit LAUNCH mode |
| `torque_limits` | Controller | 400/300/150 | Mode-specific power caps |
| `noise_stddev` | Sensors | 0.0 | Measurement uncertainty |

---

## Extending the Project

### Add a New Mode
1. Add mode constant in `TractionController`: `SPORT = "SPORT"`
2. Define parameters in `__init__`: `self.slip_targets[self.SPORT] = 0.15`
3. Add transition logic in `step()`: `if button_pressed: self._transition_to(self.SPORT)`
4. Update visualizer colors in `_draw_mode_indicator()`

### Add a New Sensor
1. Extend `Sensors` class: `def read_temperature(self): return self.plant.temp + noise`
2. Pass new measurement to controller: `temp = sensors.read_temperature()`
3. Use in control law: `if temp > 100: reduce_torque()`

### Add More Physics
1. In `plant.py`, add state variable: `self.tire_temp = 25.0`
2. Update in `step()`: `self.tire_temp += heat_generation * dt`
3. Modify `mu` dynamically: `effective_mu = self.mu * temp_factor(self.tire_temp)`

### Export Data
```python
import csv
with open('log.csv', 'w', newline='') as f:
    writer = csv.DictWriter(f, fieldnames=['tick', 'time', 'v', 'slip', 'torque'])
    writer.writeheader()
    writer.writerows(log.data)
```

---

## Testing & Validation

### Invariants to Check
1. **Safety**: `0 <= v` and `0 <= omega` (no negative speeds)
2. **Actuator limits**: `0 <= torque_cmd <= 400`
3. **Fault response**: `if sensors.fault_active: controller.mode == FAULT`
4. **Launch exit**: `if mode==LAUNCH and v>15: eventually mode==RACE`

### Expected Ranges (Dry, 600 ticks)
- Final speed: 70-110 km/h
- Torque cuts: 5-30
- Mode switches: 1-2
- Max slip: < 0.5

### Debugging Tips
1. **Plant explodes (v → ∞)**: Check `dt` too large or tire force unbounded
2. **Controller stuck**: Print mode transitions, check guard conditions
3. **Visualization slow**: Reduce `target_fps` or simplify drawing
4. **Import errors**: Verify `sys.path` includes project root

---

## CPS Lecture Mapping

| Lecture Topic | Implementation |
|---------------|----------------|
| Discrete Dynamics (L4) | FSM modes in `controller.py` |
| Extended State Machines (L5) | Timers (`slip_high_timer`), guards, actions |
| Sequential Composition (L6) | LAUNCH → RACE transition |
| Continuous Dynamics (L3) | ODE integration in `plant.step()` |
| Sensors & Actuators (L1) | `sensors.py` + torque command |
| Feedback Control (L3) | Slip error → torque adjustment |
| Safety Analysis (L5) | Fault mode, torque limits |
| Hybrid Systems (L6) | Discrete FSM + continuous physics |

---

## Performance Characteristics

**Computational Complexity:**
- Plant step: O(1) - fixed arithmetic operations
- Controller step: O(1) - conditional checks + arithmetic
- Visualizer frame: O(n) where n = number of visual elements (~10-20)
- Overall: Linear in `num_ticks`, ~50 Hz real-time capable

**Memory:**
- Log storage: O(num_ticks) - one dict per tick
- Plant/Controller state: O(1) - fixed number of floats
- Visualizer: O(particles) - particle list grows/shrinks dynamically

---

## Common Modifications for LLMs

### To Make It More Challenging
- Add 4-wheel model with differential slip
- Implement PID controller instead of threshold-based
- Add steering dynamics and lateral slip
- Model tire temperature affecting μ

### To Simplify for Teaching
- Remove particle effects from visualizer
- Use only 2 modes (NORMAL, FAULT)
- Replace physics with linear model: `v' = torque / mass`
- Remove sensor noise

### To Add More CPS Concepts
- Add **reachability analysis**: compute unsafe state regions
- Add **formal verification**: prove `mode==FAULT → torque < threshold`
- Add **event logging**: timestamp every mode transition
- Add **model-checking**: verify liveness properties (eventually reaches target speed)

---

## API Quick Reference

### Plant
```python
plant = VehiclePlant(mass=300, wheel_radius=0.33, mu=0.9, dt=0.02)
plant.step(torque_cmd)  # Advance physics
v = plant.v             # Read speed
slip = plant.slip_ratio # Computed property
```

### Controller
```python
controller = TractionController(mode=TractionController.LAUNCH)
torque = controller.step(v_measured, ws_measured, dt)
mode = controller.mode  # Current state
cuts = controller.torque_cuts  # Statistics
```

### Sensors
```python
sensors = Sensors(plant, noise_stddev=0.1)
v = sensors.read_vehicle_speed()
sensors.inject_fault(True)
```

### Simulation
```python
log = run_simulation(plant, controller, sensors, num_ticks=500, visualizer=viz)
print(log.summary())
```

### Visualizer
```python
viz = Visualizer(width=1000, height=700, target_fps=50)
viz.update(plant, controller, tick, time)
if viz.should_quit(): break
viz.close()
```

---

## Dependencies & Environment

**Required:**
- Python 3.8+
- pygame 2.5.0+

**Optional:**
- matplotlib (for post-simulation plotting)
- numpy (for advanced signal processing)

**Installation:**
```powershell
pip install -r requirements.txt
```

**Tested On:**
- Windows 10/11
- Python 3.10

---

## Troubleshooting

**Issue:** ModuleNotFoundError: No module named 'src'  
**Fix:** Run from project root, not from `scenarios/` or `src/`

**Issue:** Pygame window freezes  
**Fix:** Ensure `visualizer.update()` called in loop, check event handling

**Issue:** Physics unstable (speeds explode)  
**Fix:** Reduce `dt` or check tire force clamping in `plant.py`

**Issue:** No mode transitions  
**Fix:** Verify guard conditions, print `v_measured` and thresholds

**Issue:** Slow simulation  
**Fix:** Reduce `target_fps` or disable particle effects

---

## License & Attribution

This is an educational project for Cyber-Physical Systems coursework.  
Free to use, modify, and extend for academic purposes.

---

**End of Developer Guide**
