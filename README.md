# Sport Car Traction Control Simulator

A Cyber-Physical System (CPS) demonstration of sport car traction control with real-time Pygame visualization.

## What It Does

Simulates a sport car with:
- **Continuous dynamics**: wheel speed, vehicle speed, slip ratio, engine torque
- **Discrete controller**: Traction control with slip-based torque limiting
- **User control**: Throttle and brake pedals
- **Real-time dashboard**: Speedometer, slip indicator, TC status, pedal displays

## Quick Start

```powershell
# Install dependencies
pip install -r requirements.txt

# Run the simulator
python main.py
```

## Controls

| Key | Action |
|-----|--------|
| **W** or **↑** | Accelerate (throttle) |
| **S** or **↓** | Brake |
| **SPACE** | Full throttle (hold) |
| **T** | Toggle Traction Control ON/OFF |
| **R** | Reset (stop car) |
| **1** | Dry road (μ=0.9) |
| **2** | Wet road (μ=0.5) |
| **3** | Ice road (μ=0.2) |
| **ESC** | Quit |

## Try This!

1. Start the car - press **W** to accelerate gradually
2. Watch the speedometer climb with TC keeping wheelspin in check
3. Press **T** to turn OFF traction control
4. Floor it with **SPACE** - watch the slip percentage spike!
5. Change to wet (**2**) or ice (**3**) to see TC work harder

## CPS Concepts Demonstrated

- **Plant**: Vehicle dynamics (mass, tire friction, drag)
- **Sensors**: Speed measurements with slip calculation
- **Controller**: Traction control with slip threshold detection
- **Actuator**: Engine torque command (bounded, saturated)
- **Safety**: TC intervention when wheel slip exceeds target
