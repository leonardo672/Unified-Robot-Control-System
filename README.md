# Unified Robot Control System

> **About this repository.** This repository documents the architecture and design of a private robotics simulation project. The source code is kept private; this README presents the system design, control theory, and engineering decisions behind it. It is a design write-up and case study, not a runnable package.

A production-grade robotics simulation platform with clean architecture, real-time control, and comprehensive data visualization. The system implements a 2-link robotic arm with PID control, motor dynamics, sensor models, and an interactive GUI.

## Table of Contents
- [Overview](#overview)
- [System Architecture](#system-architecture)
- [Features](#features)
- [Technical Stack](#technical-stack)
- [How It Works](#how-it-works)
- [Core Components](#core-components)
- [Configuration](#configuration)
- [System Behavior & Performance](#system-behavior--performance-characteristics)
- [Testing](#testing)
- [Conclusion](#conclusion)

## Overview

The Unified Robot Control System is a comprehensive simulation platform designed for control-systems education, research, and development. It provides a single source of truth for system state, clean layer separation, and real-time visualization of a 2-link robotic arm under PID control.

### Key Capabilities
- Real-time simulation of 2-link robotic arm dynamics
- PID control with anti-windup and derivative filtering
- Multiple sensor models (encoders, torque sensors, current sensors)
- Interactive GUI with real-time plotting
- Data logging to database (Access/SQLite)
- Configurable system parameters
- Comprehensive debug and tracing capabilities

## System Architecture

The system follows a strict layered architecture with clear separation of concerns.

<img width="750" height="850" alt="System_Architecture" src="https://github.com/user-attachments/assets/1230539f-25c5-49ac-8000-9497af06ca80" />

### Data Flow

```
Target Position → Inverse Kinematics → Joint References → PID Controllers →
Motor Voltages → Torque Generation → Arm Dynamics → Position Feedback →
Sensors → GUI Display → Database Logging
```

## Features

### Core Features
- **Single Source of Truth**: Centralized `SystemState` dataclass
- **Real-time Simulation**: Configurable time steps (default 1ms)
- **Multiple Simulation Modes**: Realtime, Accelerated, Stepwise
- **PID Control**: Anti-windup, derivative filtering, output limiting
- **Motor Models**: DC motor with electrical and mechanical dynamics
- **Arm Dynamics**: 2-link planar arm with Lagrangian mechanics
- **Sensor Models**: Encoders, torque sensors, current sensors with noise

### GUI Features
- **Interactive Control**: Set target positions via GUI
- **Real-time Visualization**: Animated arm movement
- **PID Tuning**: Live gain adjustment with presets
- **Motor Control**: Direct voltage control for testing
- **Performance Analysis**: Real-time metrics display
- **Data Export**: JSON export of simulation data
- **History Tracking**: Plot position, error, and torque history

### Advanced Features
- **Safety Limits**: Velocity, torque, voltage monitoring
- **Error Handling**: Comprehensive error codes and messages
- **Data Logging**: Database storage with buffer management
- **Restart Capability**: Full system reset with new parameters
- **Debug Mode**: Extensive trace logging for diagnostics
- **Configuration Management**: Centralized config file

## Technical Stack

### Core Dependencies
- **Python 3.8+**: Primary programming language
- **NumPy 1.24.3**: Numerical computing
- **SciPy 1.10.1**: Scientific computing, dynamics
- **Matplotlib 3.7.2**: Visualization and plotting
- **Tkinter**: GUI framework (built-in)
- **pyodbc 5.0.1**: Database connectivity (optional)

### Optional Dependencies
- **pandas**: Data analysis
- **numba**: Performance optimization
- **pytest**: Unit testing
- **black**: Code formatting
- **pylint**: Code linting

## How It Works

The platform is organized as a real-time control loop running on a fixed time step (default 1ms). Each tick advances the system through a complete sensing-to-actuation cycle, with all state held in a single centralized object so that every layer reads from and writes to one consistent source of truth.

### The Control Loop

1. **Target specification** — A desired Cartesian end-effector position is provided through the GUI.
2. **Inverse kinematics** — The target is converted into joint-space reference angles.
3. **PID control** — Each joint's controller computes a corrective output from the error between reference and measured position, with anti-windup and derivative filtering applied.
4. **Motor dynamics** — Controller outputs become motor voltages, which drive a DC motor model (back-EMF, current, torque).
5. **Arm dynamics** — Resulting torques feed the 2-link Lagrangian dynamics model, producing joint accelerations integrated into new positions and velocities.
6. **Sensing** — Encoder, torque, and current sensors read the new state with realistic quantization and noise.
7. **Feedback & display** — Sensor readings close the loop, drive the real-time visualization, and are buffered to the database.

### Interacting with the System

The GUI is organized into focused tabs, each mapping to a stage of the loop above:

- **Arm Control** — Enter X/Y coordinates and command a move; the arm animates to target while the status bar reports progress.

<img width="750" height="650" alt="Screenshot (2397)" src="https://github.com/user-attachments/assets/c9880365-f2c7-45e5-8934-6b501e100faa" />

  *Arm Control tab — enter X/Y coordinates and command a move to target.*

- **PID Tuning** — Select a joint, adjust Kp/Ki/Kd live (or apply a preset), and observe the response in real-time plots.

<img width="750" height="650" alt="Screenshot (1974)" src="https://github.com/user-attachments/assets/49b4e21d-a2a3-4528-83b8-d595205cc8cc" />

  *PID Tuning tab — adjust gains and monitor the joint response.*

- **Motor Control** — Drive a motor directly via a voltage slider to test open-loop behavior.

<img width="750" height="650" alt="Screenshot (1976)" src="https://github.com/user-attachments/assets/e8013ef8-38c5-4593-bf06-29c6ca420b76" />

  *Motor Control tab — direct voltage control for testing.*

- **Analysis** — View comprehensive performance metrics (errors, torques, positions) and export simulation data.

<img width="750" height="650" alt="Screenshot (1977)" src="https://github.com/user-attachments/assets/df2430d8-7d02-4fb1-9b17-1dc1edba78bc" />

  *Analysis tab — view metrics and export data.*

## Core Components

### 1. RobotCore (`core/robot_core.py`)
The central system orchestrator maintaining single source of truth.

**Key Methods:**
- `step()`: Execute one simulation step (1ms loop)
- `run()`: Run simulation for a specified duration
- `reset()`: Reset system to initial state
- `register_plant() / register_controller() / register_sensor()`: Component registration

### 2. SystemState (`core/system_state.py`)
Dataclass holding complete system state — **Single Source of Truth**.

**State Variables:**
- `time`: Current simulation time
- `joint_positions`, `joint_velocities`, `joint_accelerations`
- `motor_voltages`, `motor_currents`, `motor_torques`
- `controller_outputs`, `references`, `errors`
- `sensor_readings`, `metrics`, `error_code`

### 3. ArmPlant (`plant/arm_plant.py`)
Physical model of the robotic arm combining motors and dynamics.

**Capabilities:**
- DC motor models with electrical dynamics
- 2-link arm dynamics (Lagrangian mechanics)
- Forward/Inverse kinematics
- Workspace validation
- `compute_dynamics()`: Updates positions based on torques

### 4. MotorModel (`plant/motor_model.py`)
DC motor model with electrical and mechanical dynamics.

**Equations:**
- Back EMF: `Vb = Ke × ω`
- Current: `I = (V - Vb) / R`
- Torque: `τ = Kt × I`
- Mechanical: `J dω/dt = τ - Bω`

### 5. ArmDynamics (`plant/arm_dynamics.py`)
2-link arm dynamics using Lagrangian mechanics.

**Equation of Motion:**
`M(q)q̈ + C(q,q̇) + G(q) + F(q̇) = τ`

**Where:**
- `M(q)`: Mass matrix (configuration-dependent inertia)
- `C(q,q̇)`: Coriolis and centrifugal terms
- `G(q)`: Gravity terms
- `F(q̇)`: Friction terms
- `τ`: Applied motor torques

**Key Method:**
- `compute_accelerations(torques, positions, velocities)`: Solves for joint accelerations (q̈)

### 6. PIDController (`control/pid_controller.py`)
Advanced PID implementation with anti-windup and derivative filtering.

**Algorithm:**
- `error = reference - feedback`
- `P = Kp × error`
- `I += Ki × error × dt`
- `D = Kd × (error - previous_error) / dt`
- `output = P + I + D`

**Features:**
- **Anti-windup protection**: Prevents integral term saturation
- **Derivative filtering**: Smooths noisy derivative signals
- **Output limiting**: Respects voltage/current limits
- **Gain presets**: Ziegler-Nichols, Cohen-Coon, critical damping
- **Performance metrics**: Rise time, overshoot, settling time, steady-state error

**Key Methods:**
- `compute(reference, feedback, dt)`: Returns control output
- `set_gains(kp, ki, kd)`: Update PID gains
- `reset()`: Clear integral term and history
- `set_preset(preset_name)`: Apply predefined tuning parameters

### 7. Sensor Models (`sensors/`)

| Sensor | File | Function |
|--------|------|----------|
| **Encoder** | `encoder.py` | Position measurement with quantization (4096 CPR) and noise (σ=0.001) |
| **TorqueSensor** | `torque_sensor.py` | Torque measurement with noise (σ=0.01) |
| **CurrentSensor** | `current_sensor.py` | Current monitoring with noise (σ=0.01) |
| **TemperatureSensor** | `temperature_sensor.py` | Thermal modeling based on current |

### 8. DataLogger (`data/data_logger.py`)
Database logging with buffer management.

**Features:**
- Buffered writing (default 100 records)
- Access DB and SQLite support
- Error logging
- Query capabilities
- Automatic flushing

### 9. GUI Components (`gui/`)

| Component | File | Purpose |
|-----------|------|---------|
| **MainWindow** | `main_window.py` | Main application window with notebook tabs |
| **ArmTab** | `arm_tab.py` | Arm control interface, visualization, target input |
| **PIDTab** | `pid_tab.py` | PID gain tuning with real-time plots |
| **MotorTab** | `motor_tab.py` | Direct motor voltage control |
| **AnalysisTab** | `analysis_tab.py` | Performance metrics and data export |

### 10. Utilities (`utils/`)

| Utility | File | Purpose |
|---------|------|---------|
| **MathUtils** | `math_utils.py` | Kinematics, angle wrapping, filters, PID metrics |
| **Validation** | `validation.py` | Input validation for positions, voltages, torques |
| **Visualization** | `visualization.py` | Plotting helpers for arm, PID response, motor response |

## Configuration

System parameters are centralized in a single configuration module, making the simulation fully tunable without touching core logic.

```python
# Simulation parameters
SIM_CONFIG.dt = 0.001              # Time step (s)
SIM_CONFIG.real_time_factor = 1.0  # Simulation speed

# Arm parameters
ARM_CONFIG.link1_length = 1.0      # meters
ARM_CONFIG.link2_length = 0.8      # meters
ARM_CONFIG.link1_mass = 1.2        # kg

# PID defaults
PID_CONFIG.default_kp = 1.0
PID_CONFIG.default_ki = 0.1
PID_CONFIG.default_kd = 0.05

# Safety limits
SAFETY_LIMITS['max_voltage'] = 24.0  # V
SAFETY_LIMITS['max_torque'] = 15.0   # Nm
```

### Configuration Reference

```python
@dataclass
class SimulationConfig:
    dt: float = 0.001               # Time step (s)
    default_duration: float = 10.0  # Default run time
    real_time_factor: float = 1.0   # Speed multiplier
    sensor_noise_std: float = 0.001 # Encoder noise
    encoder_resolution: int = 12    # Bits

@dataclass
class PIDConfig:
    default_kp: float = 1.0
    default_ki: float = 0.1
    default_kd: float = 0.05
    output_limits: tuple = (-24.0, 24.0)
    integral_limits: tuple = (-5.0, 5.0)
    tuning_presets: dict = {...}

SAFETY_LIMITS = {
    'max_torque': 15.0,
    'max_speed': 5.0,
    'max_voltage': 24.0,
    'max_current': 8.0,
}
```

## System Behavior & Performance Characteristics

### Target Reaching Logic

The system employs a Cartesian error threshold to determine when the target position has been successfully reached. The end-effector position is calculated via forward kinematics and compared to the desired target coordinates.

**Current threshold:** `0.1m` (10 centimeters)

### Rationale

This threshold value was selected based on the following considerations:

| Context | Typical Precision | Applicability |
|---------|-------------------|---------------|
| Industrial robots | ±0.1mm | Not applicable (educational simulation) |
| Human demonstration | 2-5cm | Reference point |
| Visual feedback | 10cm | Clearly observable in GUI |
| **This implementation** | **10cm** | **Optimal for educational purposes** |

### Expected Behavior

Due to the inherent characteristics of PID control and the presence of friction, gravity, and sensor noise, the system exhibits **limit cycle oscillations** around the target position. This is normal and expected — the arm continuously corrects itself within a bounded region rather than coming to a perfect standstill.

The arm will:
- Approach the target region
- Oscillate within approximately ±0.1-0.15m of the target
- Never achieve a perfect steady-state error of zero

### Configuration Note

The `0.1m` threshold is a configurable parameter, adjustable in `arm_tab.py`:

```python
self.target_threshold = 0.1  # Increase to 0.2 or 0.3 for earlier "success" detection
```

## Testing

The project includes a comprehensive test suite to verify core functionality and prevent regressions.

### Test Structure

```
tests/
├── __init__.py
├── test_math_utils.py      # Mathematical function tests
├── test_pid_controller.py  # PID algorithm tests
├── test_motor_model.py     # DC motor model tests
├── test_arm_dynamics.py    # 2-link dynamics tests
└── test_system_flow.py     # End-to-end integration tests
```

### Test Coverage

| Test File | Verifies |
|-----------|----------|
| `test_math_utils.py` | Kinematics, angle wrapping, clamping |
| `test_pid_controller.py` | PID computation, integral accumulation, gain setting |
| `test_motor_model.py` | Torque calculation, back EMF, current limiting |
| `test_arm_dynamics.py` | Mass matrix, gravity effects, friction |
| `test_system_flow.py` | Complete data flow from reference to position |

### Sample Test Run

```
collected 20 items
tests/test_math_utils.py ......                          [ 30%]
tests/test_pid_controller.py .......                     [ 65%]
tests/test_motor_model.py ......                         [ 95%]
tests/test_arm_dynamics.py .                             [100%]

=================== 20 passed in 1.13s ===================
```

## Conclusion

The Unified Robot Control System demonstrates a production-grade implementation of a 2-link robotic arm simulation with clean architecture, real-time control, and comprehensive data visualization. Built with Python and industry-standard libraries, it serves as both an educational platform for control systems and a foundation for further robotics development.

**Key Achievements:**
- Clean layer separation with single source of truth
- Real-time PID control with anti-windup
- Accurate physics simulation (Lagrangian dynamics)
- Comprehensive sensor models with noise
- Interactive GUI with real-time visualization
- Complete test suite with 20+ passing tests

---

*This README documents the design of a private project. For inquiries about the system, please reach out via the contact details on my profile.*
