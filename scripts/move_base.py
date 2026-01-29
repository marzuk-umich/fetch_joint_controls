#!/usr/bin/env python
"""
Fetch Robot Base Movement Script

Reads velocity commands from a text file and executes them sequentially.
Each command is held for exactly 0.5 seconds.

File format (vel_cmds.txt):
- One velocity command per line
- Format: linear_x, angular_z
- Units: linear_x in m/s, angular_z in rad/s
- Lines starting with # are treated as comments
- Empty lines are ignored

Example:
1.25000, -1.04720
1.25000, -1.04720
# This is a comment
0.67033, -0.20813
"""

import rospy
import os
from geometry_msgs.msg import Twist

def load_velocity_commands(file_path):
    """
    Load velocity commands from a text file.
    Expected format: linear_x, angular_z (one pair per line)
    """
    vels = []
    
    if not os.path.exists(file_path):
        rospy.logerr(f"Velocity commands file not found: {file_path}")
        return []
    
    try:
        with open(file_path, 'r') as f:
            for line_num, line in enumerate(f, 1):
                line = line.strip()
                
                # Skip empty lines and comments
                if not line or line.startswith('#'):
                    continue
                
                try:
                    # Parse comma-separated values
                    parts = line.split(',')
                    if len(parts) != 2:
                        rospy.logwarn(f"Skipping line {line_num}: Expected 2 values, got {len(parts)}")
                        continue
                    
                    linear_x = float(parts[0].strip())
                    angular_z = float(parts[1].strip())
                    vels.append((linear_x, angular_z))
                    
                except ValueError as e:
                    rospy.logwarn(f"Skipping line {line_num}: Could not parse values - {e}")
                    continue
        
        rospy.loginfo(f"Loaded {len(vels)} velocity commands from {file_path}")
        return vels
        
    except Exception as e:
        rospy.logerr(f"Error reading velocity commands file: {e}")
        return []

# Load velocity commands from file
VEL_COMMANDS_FILE = "/home/marzukkp/splanipulation/vel_cmds.txt"
VELS = load_velocity_commands(VEL_COMMANDS_FILE)

def main():
    rospy.init_node("fetch_velocity_sequence_discrete")
    pub = rospy.Publisher("/fetch/cmd_vel", Twist, queue_size=10)

    # Check if we have velocity commands loaded
    if not VELS:
        rospy.logerr("No velocity commands loaded! Please check the file and try again.")
        return
    
    rospy.loginfo(f"Starting velocity sequence with {len(VELS)} commands")

    # each step lasts exactly dt seconds
    dt = rospy.Duration.from_sec(0.5)
    # dt = rospy.Duration.from_sec(0.82)

    # republish during each step (controller expects continuous cmd_vel)
    hold_rate = rospy.Rate(20)  # 20 Hz

    rospy.sleep(0.5)  # let pub connect
    twist = Twist()
    rospy.sleep(1) 

    for i, (lin, ang) in enumerate(VELS):
        start = rospy.Time.now()
        end = start + dt
        twist.linear.x = lin
        twist.linear.y = 0.0
        twist.linear.z = 0.0
        twist.angular.x = twist.angular.y = 0.0
        twist.angular.z = ang

        rospy.loginfo("Step %d/%d: v=%.5f m/s, w=%.5f rad/s",
                      i+1, len(VELS), lin, ang)

        # keep publishing the same command until 0.5 s elapses
        while not rospy.is_shutdown() and rospy.Time.now() < end:
            pub.publish(twist)
            hold_rate.sleep()

    # hard stop at the end (publish a few times)
    twist.linear.x = twist.angular.z = 0.0
    for _ in range(5):
        pub.publish(twist)
        hold_rate.sleep()
    rospy.loginfo("Sequence complete, robot stopped.")

if __name__ == "__main__":
    try:
        main()
    except rospy.ROSInterruptException:
        pass
