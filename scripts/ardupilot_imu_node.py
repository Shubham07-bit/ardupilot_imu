#!/usr/bin/env python3

import rospy
from sensor_msgs.msg import Imu
from pymavlink import mavutil

def set_message_rate(master, message_id, rate_hz):
    if rate_hz <= 0:
        interval_us = -1
    else:
        interval_us = int(1e6 / rate_hz)

    master.mav.command_long_send(
        master.target_system,
        master.target_component,
        mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
        0,
        message_id,
        interval_us,
        0, 0, 0, 0, 0
    )

def main():
    rospy.init_node("ardupilot_imu_node")

    # -------- Parameters --------
    conn_str  = rospy.get_param("~mavlink/connection")
    baudrate  = rospy.get_param("~mavlink/baudrate")
    msg_id    = rospy.get_param("~imu/message_id")
    rate_hz   = rospy.get_param("~imu/rate_hz")
    frame_id  = rospy.get_param("~frame_id", "imu_link")

    ts_mode   = rospy.get_param("~timestamp/mode", "ros")
    ts_offset = rospy.get_param("~timestamp/offset_sec", 0.0)

    rospy.loginfo(f"Timestamp mode: {ts_mode}")

    # -------- MAVLink --------
    rospy.loginfo(f"Connecting to ardupilot at {conn_str} (baudrate: {baudrate})...")
    
    # Wait a bit for device to be ready
    rospy.sleep(1)
    
    master = mavutil.mavlink_connection(conn_str, baud=baudrate)
    
    # Flush serial buffer and wait for heartbeat with retry logic
    if hasattr(master.port, 'flushInput'):
        master.port.flushInput()
    max_retries = 5
    for attempt in range(max_retries):
        try:
            rospy.loginfo(f"Waiting for heartbeat (attempt {attempt+1}/{max_retries})...")
            master.wait_heartbeat(timeout=3)
            break
        except (TypeError, AttributeError, Exception) as e:
            rospy.logwarn(f"Heartbeat attempt {attempt+1}/{max_retries} failed: {type(e).__name__}: {e}")
            if attempt == max_retries - 1:
                rospy.logerr("Failed to receive heartbeat after retries")
                raise
            if hasattr(master.port, 'flushInput'):
                master.port.flushInput()
            rospy.sleep(1)
    
    rospy.loginfo("MAVLink connected")

    set_message_rate(master, msg_id, rate_hz)
    rospy.loginfo(f"Requested IMU rate: {rate_hz} Hz")

    # -------- ROS publisher --------
    pub = rospy.Publisher("imu/data", Imu, queue_size=50)

    imu_msg = Imu()
    imu_msg.header.frame_id = frame_id
    
    # Orientation not available in HIGHRES_IMU (no quaternion provided)
    imu_msg.orientation_covariance[0] = -1
    
    # # TODO: Set proper covariance values for angular_velocity and linear_acceleration
    # # For now, use a default small value (in SI units: rad^2/s^2 and m^2/s^4)
    # for i in range(9):
    #     imu_msg.angular_velocity_covariance[i] = 1e-4 if i % 4 == 0 else 0
    #     imu_msg.linear_acceleration_covariance[i] = 0.01 if i % 4 == 0 else 0

    rate = rospy.Rate(rate_hz)

    while not rospy.is_shutdown():
        try:
            msg = master.recv_match(type='HIGHRES_IMU', blocking=True, timeout=2)
            if msg is None:
                continue

            # -------- Timestamp handling --------
            if ts_mode == "ros":
                imu_msg.header.stamp = rospy.Time.now()

            elif ts_mode == "mavlink":
                imu_msg.header.stamp = rospy.Time.from_sec(
                    msg.time_usec * 1e-6
                )

            elif ts_mode == "mavlink_offset":
                imu_msg.header.stamp = rospy.Time.from_sec(
                    msg.time_usec * 1e-6 + ts_offset
                )

            else:
                rospy.logwarn_throttle(5, "Unknown timestamp mode, using ROS time")
                imu_msg.header.stamp = rospy.Time.now()

            # -------- IMU data --------
            imu_msg.linear_acceleration.x = msg.xacc
            imu_msg.linear_acceleration.y = msg.yacc
            imu_msg.linear_acceleration.z = msg.zacc

            imu_msg.angular_velocity.x = msg.xgyro
            imu_msg.angular_velocity.y = msg.ygyro
            imu_msg.angular_velocity.z = msg.zgyro

            pub.publish(imu_msg)
        except (TypeError, AttributeError, ValueError) as e:
            rospy.logwarn_throttle(5, f"Error processing message: {e}")
            continue
        
        rate.sleep()

if __name__ == "__main__":
    main()