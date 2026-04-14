# DYNAMIXEL MuJoCo SysID

This repository provides a pipeline to perform System Identification (SysID) for DYNAMIXEL actuators using MuJoCo's sysid toolbox. The workflow involves sending multi-sine current (torque) excitation signals to the actuator at 1kHz, recording position and velocity feedback, and fitting these real-world trajectories to a MuJoCo model.

## Prerequisites

### Hardware
- A DYNAMIXEL actuator capable of **Current Control Mode** (e.g., X-Series: XM430, XH430).
- U2D2 or a similar USB-to-RS485/TTL adapter.
- Sufficient power supply for the motor.
- **IMPORTANT**: The motor must be secured safely. System identification excites the motor at various frequencies and amplitudes, which can cause erratic or violent shaking.

### Software Dependencies
Ensure you have Python 3.8+ installed. It is highly recommended to set up the project within a python virtual environment using `uv`, an extremely fast Python package manager.

```bash
# Create a virtual environment using uv
uv venv

# Activate the virtual environment
source .venv/bin/activate

# Install the required dependencies blisteringly fast
uv pip install -r requirements.txt
```

## Setup Configuration

Before running any scripts, you must configure `config.json` with the parameters specific to your hardware setup.

1. **`serial_port`**: The port to which your U2D2 is connected (e.g., `/dev/ttyUSB0` or `COM3`).
2. **`baudrate`**: Recommended minimum is 3,000,000 (3M) or 4,000,000 (4M) bps to ensure stable 1kHz read/write loops.
3. **`motor_id`**: The ID of the DYNAMIXEL (Default: 1).
4. **`control_addresses`**: Dependent on your DYNAMIXEL series. You must refer to the [Robotis e-Manual](https://emanual.robotis.com/) for your specific motor model and update these addresses (e.g., Goal Current, Present Position).

## Workflow

### 1. Generate Excitation Signals
First, generate the multi-sine arrays for both low-frequency and high-frequency regimens.

```bash
python generate_excitation.py
```
This will create numpy array files (e.g., `excitation_low.npy` and `excitation_high.npy`) containing target currents.

### 2. Collect Data
Ensure your motor is powered, safely secured, and `config.json` is accurate. Run the data collection loop. The loop will use `perf_counter` to maintain a strict 1kHz cycle.

```bash
python collect_data.py --profile low
python collect_data.py --profile high
```
Position, velocity, and commanded current data will be saved to the `data/` directory.

### 3. Run MuJoCo SysID
Use the recorded CSV files to optimize the MuJoCo model (`sysid_motor.xml`).

```bash
python run_sysid.py
```
This script will output the estimated inertial and frictional properties of your DYNAMIXEL.

*(Note: The initial implementation is purely Python. Performance tuning for the 1kHz loop relies heavily on the operating system's scheduler. If latency spikes occur, the `collect_data.py` segment may be migrated to C++ in later iterations.)*
