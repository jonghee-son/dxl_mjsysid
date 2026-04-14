import json
import numpy as np
import os

def generate_multisine(sample_rate, f_min, f_max, num_components, duration, max_amplitude):
    """
    Generates a multi-sine trajectory with Schroeder phase to minimize crest factor.
    """
    N = int(sample_rate * duration)
    t = np.arange(N) / sample_rate
    
    # Frequencies linearly or logarithmically spaced? Linear is common for sysid multi-sines,
    # but logarithmic provides better low-frequency resolution. We'll use logarithmic spacing here.
    frequencies = np.logspace(np.log10(f_min), np.log10(f_max), num_components)
    
    # Schroeder phase minimizes crest factor for flat amplitude spectrum
    phases = -np.pi * (np.arange(1, num_components + 1)**2) / num_components
    
    signal = np.zeros(N)
    for k, f in enumerate(frequencies):
        signal += np.sin(2 * np.pi * f * t + phases[k])
        
    # Normalize to max_amplitude
    max_val = np.max(np.abs(signal))
    if max_val > 0:
        signal = (signal / max_val) * max_amplitude
        
    # Convert to integer as DYNAMIXEL registers deal with integer targets
    return signal.astype(np.int32)

def main():
    with open("config.json", "r") as f:
        config = json.load(f)
        
    sample_rate = config["excitation"]["sample_rate_hz"]
    
    if not os.path.exists("data"):
        os.makedirs("data")

    for profile in ["low_freq", "high_freq"]:
        prof_config = config["excitation"][profile]
        
        signal = generate_multisine(
            sample_rate=sample_rate,
            f_min=prof_config["f_min"],
            f_max=prof_config["f_max"],
            num_components=prof_config["num_components"],
            duration=prof_config["duration_sec"],
            max_amplitude=prof_config["max_current_ma"]
        )
        
        np.save(f"data/excitation_{profile}.npy", signal)
        print(f"Generated {profile} excitation signal: min={signal.min()}, max={signal.max()}, max_allowed={prof_config['max_current_ma']}")

if __name__ == "__main__":
    main()
