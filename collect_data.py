import os
import sys
import json
import time
import argparse
import numpy as np
import pandas as pd
from dynamixel_sdk import *

def main():
    parser = argparse.ArgumentParser(description="DYNAMIXEL SysID Data Collection")
    parser.add_argument("--profile", choices=["low", "high"], required=True, help="Excitation profile to run")
    args = parser.parse_args()

    # Load configuration
    with open("config.json", "r") as f:
        config = json.load(f)

    # Config extraction
    DEVICENAME = config["hardware"]["serial_port"]
    BAUDRATE = config["hardware"]["baudrate"]
    PROTOCOL_VERSION = config["hardware"]["protocol_version"]
    DXL_ID = config["hardware"]["motor_id"]

    ADDR_TORQUE_ENABLE = config["control_addresses"]["torque_enable"]
    ADDR_OPERATING_MODE = config["control_addresses"]["operating_mode"]
    ADDR_GOAL_CURRENT = config["control_addresses"]["goal_current"]
    ADDR_PRESENT_POSITION = config["control_addresses"]["present_position"]
    ADDR_PRESENT_VELOCITY = config["control_addresses"]["present_velocity"]

    CURRENT_CONTROL_MODE = config["modes"]["current_control_mode"]

    # Load Excitation Signal
    profile_name = f"{args.profile}_freq"
    signal_file = f"data/excitation_{profile_name}.npy"
    if not os.path.exists(signal_file):
        print(f"Error: {signal_file} not found. Run generate_excitation.py first.")
        sys.exit(1)
        
    goal_currents = np.load(signal_file)
    total_steps = len(goal_currents)
    sample_rate = config["excitation"]["sample_rate_hz"]
    dt = 1.0 / sample_rate

    # Initialize handlers
    portHandler = PortHandler(DEVICENAME)
    packetHandler = PacketHandler(PROTOCOL_VERSION)

    if not portHandler.openPort():
        print("Failed to open the port")
        sys.exit(1)
    if not portHandler.setBaudRate(BAUDRATE):
        print("Failed to change the baudrate")
        sys.exit(1)

    # Disable torque before changing operating mode
    packetHandler.write1ByteTxRx(portHandler, DXL_ID, ADDR_TORQUE_ENABLE, 0)
    
    # Set to Current Control Mode
    packetHandler.write1ByteTxRx(portHandler, DXL_ID, ADDR_OPERATING_MODE, CURRENT_CONTROL_MODE)
    
    # Enable Torque
    dxl_comm_result, dxl_error = packetHandler.write1ByteTxRx(portHandler, DXL_ID, ADDR_TORQUE_ENABLE, 1)
    if dxl_comm_result != COMM_SUCCESS:
        print(f"Error enabling torque: {packetHandler.getTxRxResult(dxl_comm_result)}")
        sys.exit(1)

    # We will use GroupSyncRead for efficient reading if possible, but for a single motor 
    # two fast read4Byte function calls also generally fit in 1kHz budget.
    # To maximize speed, we will use individual reads.
    
    # Preallocate data arrays for speed
    timestamps = np.zeros(total_steps)
    measured_pos = np.zeros(total_steps)
    measured_vel = np.zeros(total_steps)
    measured_current = np.zeros(total_steps)

    print("Starting data collection in 3 seconds...")
    time.sleep(3.0)
    print("Collecting data...")

    # For fast casting
    int2byte = lambda x: (x).to_bytes(2, byteorder='little', signed=True)

    start_time = time.perf_counter()
    next_time = start_time + dt

    for i in range(total_steps):
        # 1. Wait until the next time step (Spin Loop for high precision)
        while time.perf_counter() < next_time:
            pass
            
        current_time_hr = time.perf_counter()
        next_time += dt
        timestamps[i] = current_time_hr - start_time
        
        # 2. Command Target Torque (Current)
        target = int(goal_currents[i])
        # Writing 2 byte goal current directly
        # Note: If Goal Current is a 2-byte register length
        packetHandler.write2ByteTxRx(portHandler, DXL_ID, ADDR_GOAL_CURRENT, max(0, target) if target >=0 else (65536 + target))

        # 3. Read Feedback
        pos, _, _ = packetHandler.read4ByteTxRx(portHandler, DXL_ID, ADDR_PRESENT_POSITION)
        vel, _, _ = packetHandler.read4ByteTxRx(portHandler, DXL_ID, ADDR_PRESENT_VELOCITY)
        
        # Depending on integer representation, convert unsigned to signed 32 bit if necessary
        if pos > 2147483647:
            pos -= 4294967296
        if vel > 2147483647:
            vel -= 4294967296

        measured_pos[i] = pos
        measured_vel[i] = vel
        measured_current[i] = target  # Logging target current for sysid

    # Disable torque
    packetHandler.write1ByteTxRx(portHandler, DXL_ID, ADDR_TORQUE_ENABLE, 0)
    portHandler.closePort()

    # Calculate actual FPS achieved
    actual_duration = timestamps[-1]
    achieved_fps = total_steps / actual_duration
    print(f"Data collection completed. Target FPS: {sample_rate}, Achieved FPS: {achieved_fps:.2f}")

    # Save data
    df = pd.DataFrame({
        "time": timestamps,
        "qpos": measured_pos,
        "qvel": measured_vel,
        "ctrl": measured_current  # sysid will use this as the applied effort
    })
    
    out_file = f"data/sysid_{profile_name}.csv"
    df.to_csv(out_file, index=False)
    print(f"Data saved to {out_file}")

if __name__ == "__main__":
    main()
