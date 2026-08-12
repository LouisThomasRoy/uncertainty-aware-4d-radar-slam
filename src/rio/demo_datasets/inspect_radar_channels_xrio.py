#!/usr/bin/env python3
import rosbag
import sensor_msgs.point_cloud2 as pc2
import numpy as np

# FILES TO CHECK
REF_BAG = 'demo_x_rio.bag'        # The working dataset from them
MY_BAG  = 'converted_rio.bag'           # Your original dataset

def inspect_bag(bag_name, topic, field_mapping):
    print(f"--- Inspecting {bag_name} [{topic}] ---")
    try:
        bag = rosbag.Bag(bag_name)
    except Exception as e:
        print(f"Could not open {bag_name}: {e}")
        return

    all_vals = {name: [] for name in field_mapping.keys()}
    field_names_list = list(field_mapping.values())
    
    msg_count = 0
    SKIP_COUNT = 500  # Skip the first 500 messages
    LIMIT_COUNT = 100  # Only analyze 50 messages after skipping
    
    found_any = False
    
    for _, msg, _ in bag.read_messages(topics=[topic]):
        msg_count += 1
        
        # Skip logic
        if msg_count <= SKIP_COUNT:
            if msg_count % 100 == 0:
                print(f"    Skipping messahe {msg_count}...")
            continue
        
        if msg_count > SKIP_COUNT + LIMIT_COUNT:
            break
        
        found_any = True
        
        for p in pc2.read_points(msg, field_names=field_names_list, skip_nans=True):
            for i, name in enumerate(field_mapping.keys()):
                all_vals[name].append(p[i])
        
    # Print Stats
    for name, vals in all_vals.items():
        if len(vals) == 0:
            print(f"  {name}: NO DATA FOUND")
            continue
            
        v = np.array(vals)
        print(f"  {name}:")
        print(f"    Min:  {v.min():.2f}")
        print(f"    Max:  {v.max():.2f}")
        print(f"    Mean: {v.mean():.2f}")
        print(f"    Med:  {np.median(v):.2f}")
        
    bag.close()
    print("")

if __name__ == "__main__":
    # 1. Check Their Data (What x-rio expects)
    # They usually map: snr_db -> snr_db, noise_db -> noise_db
    inspect_bag(REF_BAG, '/sensor_platform/radar_left/scan', {
        'SNR (Expectation)': 'snr_db',
        'Noise (Expectation)': 'noise_db',
        'Doppler': 'v_doppler_mps'
    })

    # 2. Check Your Data (What you are providing)
    # You have: cross_section
    inspect_bag(MY_BAG, '/radar0/scan', {
        'Your CrossSection': 'snr_db',
        'Your Velocity': 'v_doppler_mps'
    })