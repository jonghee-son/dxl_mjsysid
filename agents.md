# AI Agent Instructions for DYNAMIXEL MuJoCo SysID

This repository contains tools for system identification (sysid) of DYNAMIXEL actuators using real-world multi-sine torque excitation and MuJoCo's sysid toolbox.

## Core Directives for Agents

1. **Safety First**: Working with real actuators is dangerous. When writing or modifying code that sends commands to the motor (especially `collect_data.py`), ensure torque limits or current bounds are explicitly checked. Do not command maximum torque immediately.
2. **Timing Constraints**: The data collection loop MUST run at ~1kHz. The current Python implementation uses `time.perf_counter()` and a tight spin loop. 
    - **Do not introduce blocking I/O calls** (e.g., `print()` or writing to disk per iteration) inside the inner 1kHz loop.
    - All data must be collected in pre-allocated NumPy arrays and saved to disk *after* the recording duration is met.
3. **Hardware Agnosticism**: The user might change DYNAMIXEL models, IDs, or baudrates. All logic should read from `config.json`. Do not hardcode Control Table Addresses (like Goal Current, Present Position, etc.), as these differ between MX, X, and P series DYNAMIXELs.
4. **Transition to C++**: The user prefers to eventually transition the inner loop (`collect_data.py`) to C++ for performance. Keep the Python architecture clean and modular so that it can be easily ported to C++ when required. The multi-sine generator and `sysid` optimization scripts will remain in Python.
5. **MuJoCo SysID**: The sysid optimization process requires `time`, `qpos`, `qvel`, and `actuator_force` (or `ctrl`). Ensure CSV outputs from data collection align with the naming conventions expected by your sysid parsing logic.

## Project Structure
- `config.json`: Master configuration containing user-defined variables (serial port, baudrate, control table addresses, etc).
- `generate_excitation.py`: Generates the multi-sine arrays and saves them to a NumPy archive.
- `collect_data.py`: The 1kHz execution loop using `dynamixel-sdk`.
- `run_sysid.py`: Integrates with MuJoCo sysid tools to estimate parameters (armature inertia, friction, etc.).
- `sysid_motor.xml`: The base MuJoCo model used as the target for system identification.
