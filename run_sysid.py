import os
import argparse
import pandas as pd
import numpy as np
import mujoco
from scipy.optimize import minimize
import mujoco_sysid

def simulate_trajectory(model, data, ctrl_seq, dt=0.001):
    """
    Simulates the model given a control sequence and returns the resulting
    position and velocity trajectories.
    """
    n_steps = len(ctrl_seq)
    sim_qpos = np.zeros(n_steps)
    sim_qvel = np.zeros(n_steps)
    
    # Reset model to zero state
    mujoco.mj_resetData(model, data)
    
    for i in range(n_steps):
        data.ctrl[0] = ctrl_seq[i]
        mujoco.mj_step(model, data)
        sim_qpos[i] = data.qpos[0]
        sim_qvel[i] = data.qvel[0]
        
    return sim_qpos, sim_qvel

def cost_function(params, model, data, real_qpos, real_qvel, ctrl_seq):
    """
    Cost function for system identification via simulation matching.
    params = [armature, frictionloss, damping]
    """
    armature, frictionloss, damping = params
    
    # Ensure physical viability (non-negative)
    if armature < 0 or frictionloss < 0 or damping < 0:
        return 1e9

    # Update MuJoCo model parameters
    model.dof_armature[0] = armature
    model.dof_frictionloss[0] = frictionloss
    model.dof_damping[0] = damping

    sim_qpos, sim_qvel = simulate_trajectory(model, data, ctrl_seq)
    
    # Compute Mean Squared Error. Weight position and velocity.
    mse_pos = np.mean((sim_qpos - real_qpos)**2)
    mse_vel = np.mean((sim_qvel - real_qvel)**2)
    
    return mse_pos + 0.1 * mse_vel

def main():
    parser = argparse.ArgumentParser(description="Run SysID Optimization")
    parser.add_argument("--profile", choices=["low", "high"], default="high", help="Profile data to use")
    args = parser.parse_args()

    data_file = f"data/sysid_{args.profile}_freq.csv"
    if not os.path.exists(data_file):
        print(f"Data file {data_file} not found. Needs to be collected first.")
        return

    print(f"Loading sysid data from {data_file}...")
    df = pd.read_csv(data_file)
    
    # Assume units are directly mapped. Ideally, DYNAMIXEL positions/velocities/currents
    # need scaling to SI units (rad, rad/s, Nm) depending on the exact motor specifications.
    # Below we use raw or pre-scaled data. 
    real_qpos = df['qpos'].values
    real_qvel = df['qvel'].values
    ctrl_seq = df['ctrl'].values

    # Load Model
    model = mujoco.MjModel.from_xml_path("sysid_motor.xml")
    data = mujoco.MjData(model)

    print("Starting optimization... (This may take some time)")
    
    # Initial guess [armature, frictionloss, damping]
    initial_guess = [0.01, 0.01, 0.1]
    
    # Bounds to keep values positive
    bounds = [(0, 1.0), (0, 5.0), (0, 5.0)]

    result = minimize(
        cost_function,
        initial_guess,
        args=(model, data, real_qpos, real_qvel, ctrl_seq),
        method="L-BFGS-B",
        bounds=bounds,
        options={"disp": True, "maxiter": 50}
    )

    if result.success:
        print("\nOptimization Successful!")
        print(f"Identified Armature Inertia: {result.x[0]:.6f}")
        print(f"Identified Friction Loss:   {result.x[1]:.6f}")
        print(f"Identified Damping:         {result.x[2]:.6f}")
        
        # Save identified parameters
        with open(f"data/identified_params_{args.profile}.json", "w") as f:
            import json
            json.dump({
                "armature": result.x[0],
                "frictionloss": result.x[1],
                "damping": result.x[2]
            }, f, indent=4)
    else:
        print("\nOptimization Failed.")
        print(result.message)

if __name__ == "__main__":
    main()
