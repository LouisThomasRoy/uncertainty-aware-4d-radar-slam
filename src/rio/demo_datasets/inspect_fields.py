#!/usr/bin/env python3
import rosbag
import sensor_msgs.point_cloud2 as pc2

REF_BAG = 'demo_x_rio.bag'
MY_BAG  = 'converted_rio.bag'

def print_structure(bag_name, topic):
    print(f"--- Structure of {bag_name} ---")
    try:
        bag = rosbag.Bag(bag_name)
        # Read just ONE message
        for _, msg, _ in bag.read_messages(topics=[topic]):
            print(f"Topic: {topic}")
            print(f"Point Step: {msg.point_step} bytes")
            print("Fields:")
            # Sort by offset to see the layout clearly
            sorted_fields = sorted(msg.fields, key=lambda f: f.offset)
            for f in sorted_fields:
                print(f"  - Name: '{f.name}' | Offset: {f.offset} | Type: {f.datatype}")
            break
        bag.close()
    except Exception as e:
        print(f"Error: {e}")
    print("")

if __name__ == "__main__":
    # Check the Reference (Expectation)
    # Note: Use the topic you found earlier, e.g. /sensor_platform/radar_left/scan
    print_structure(REF_BAG, '/sensor_platform/radar_center/scan') 

    # Check Your Bag
    print_structure(MY_BAG, '/radar0/scan')