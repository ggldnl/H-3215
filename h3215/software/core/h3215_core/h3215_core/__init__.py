"""H-3215's high-level interface: the ROS nodes above the control loop.

    posture   stands the robot up into its home pose, or relaxes it (torque off)
    monitor   battery state and servo health, from the servos' own readings

and, without ROS (numpy only):

    kinematics  the legs read from the model: forward and inverse kinematics
    animations  pet animations: body moves the legs follow by IK, whatever the legs are
"""
