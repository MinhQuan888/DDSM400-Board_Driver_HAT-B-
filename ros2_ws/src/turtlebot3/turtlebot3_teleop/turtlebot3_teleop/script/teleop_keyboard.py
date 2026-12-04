#!/usr/bin/env python3
# Modified from Robotis turtlebot3_teleop for W/A/S/D + Space controls on ROS 2 Jazzy.

import os
import select
import sys

from geometry_msgs.msg import Twist
from geometry_msgs.msg import TwistStamped
import rclpy
from rclpy.clock import Clock
from rclpy.qos import QoSProfile

if os.name == 'nt':
    import msvcrt
else:
    import termios
    import tty

BURGER_MAX_LIN_VEL = 0.22
BURGER_MAX_ANG_VEL = 2.84

WAFFLE_MAX_LIN_VEL = 0.26
WAFFLE_MAX_ANG_VEL = 1.82

LIN_VEL_STEP_SIZE = 0.02
ANG_VEL_STEP_SIZE = 0.2

TURTLEBOT3_MODEL = os.environ.get('TURTLEBOT3_MODEL', 'burger')

msg = """
Control Your Robot (DDSM400 / TurtleBot3)!
---------------------------
Moving around:
        w
   a    s    d

w / s : tien / lui (tang / giam van toc dai)
a / d : quay trai / quay phai (tang / giam van toc goc)
space (hoac k) : DUNG KHAN CAP (force stop)

CTRL-C to quit
"""


def get_key(settings):
    if os.name == 'nt':
        return msvcrt.getch().decode('utf-8')
    tty.setraw(sys.stdin.fileno())
    rlist, _, _ = select.select([sys.stdin], [], [], 0.1)
    if rlist:
        key = sys.stdin.read(1)
    else:
        key = ''

    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
    return key


def print_vels(target_linear_velocity, target_angular_velocity):
    print('currently:\tlinear velocity {0:.3f}\t angular velocity {1:.3f} '.format(
        target_linear_velocity,
        target_angular_velocity))


def make_simple_profile(output_vel, input_vel, slop):
    if input_vel > output_vel:
        output_vel = min(input_vel, output_vel + slop)
    elif input_vel < output_vel:
        output_vel = max(input_vel, output_vel - slop)
    else:
        output_vel = input_vel
    return output_vel


def constrain(input_vel, low_bound, high_bound):
    if input_vel < low_bound:
        return low_bound
    elif input_vel > high_bound:
        return high_bound
    return input_vel


def check_linear_limit_velocity(velocity):
    if TURTLEBOT3_MODEL == 'burger':
        return constrain(velocity, -BURGER_MAX_LIN_VEL, BURGER_MAX_LIN_VEL)
    return constrain(velocity, -WAFFLE_MAX_LIN_VEL, WAFFLE_MAX_LIN_VEL)


def check_angular_limit_velocity(velocity):
    if TURTLEBOT3_MODEL == 'burger':
        return constrain(velocity, -BURGER_MAX_ANG_VEL, BURGER_MAX_ANG_VEL)
    return constrain(velocity, -WAFFLE_MAX_ANG_VEL, WAFFLE_MAX_ANG_VEL)


def publish_vel(pub, use_stamped, lin, ang):
    if not use_stamped:
        twist = Twist()
        twist.linear.x = float(lin)
        twist.angular.z = float(ang)
        pub.publish(twist)
    else:
        twist_stamped = TwistStamped()
        twist_stamped.header.stamp = Clock().now().to_msg()
        twist_stamped.header.frame_id = ''
        twist_stamped.twist.linear.x = float(lin)
        twist_stamped.twist.angular.z = float(ang)
        pub.publish(twist_stamped)


def main():
    settings = None
    if os.name != 'nt':
        settings = termios.tcgetattr(sys.stdin)

    rclpy.init()
    ros_distro = os.environ.get('ROS_DISTRO', 'jazzy')
    use_stamped = (ros_distro != 'humble')
    qos = QoSProfile(depth=10)
    node = rclpy.create_node('teleop_keyboard')
    if not use_stamped:
        pub = node.create_publisher(Twist, 'cmd_vel', qos)
    else:
        pub = node.create_publisher(TwistStamped, 'cmd_vel', qos)

    status = 0
    target_linear_velocity = 0.0
    target_angular_velocity = 0.0
    control_linear_velocity = 0.0
    control_angular_velocity = 0.0

    try:
        print(msg)
        while True:
            key = get_key(settings).lower()
            if key == 'w':
                target_linear_velocity = check_linear_limit_velocity(
                    target_linear_velocity + LIN_VEL_STEP_SIZE)
                status += 1
                print_vels(target_linear_velocity, target_angular_velocity)
            elif key == 's' or key == 'x':
                target_linear_velocity = check_linear_limit_velocity(
                    target_linear_velocity - LIN_VEL_STEP_SIZE)
                status += 1
                print_vels(target_linear_velocity, target_angular_velocity)
            elif key == 'a':
                target_angular_velocity = check_angular_limit_velocity(
                    target_angular_velocity + ANG_VEL_STEP_SIZE)
                status += 1
                print_vels(target_linear_velocity, target_angular_velocity)
            elif key == 'd':
                target_angular_velocity = check_angular_limit_velocity(
                    target_angular_velocity - ANG_VEL_STEP_SIZE)
                status += 1
                print_vels(target_linear_velocity, target_angular_velocity)
            elif key == ' ' or key == 'k':
                target_linear_velocity = 0.0
                control_linear_velocity = 0.0
                target_angular_velocity = 0.0
                control_angular_velocity = 0.0
                print_vels(target_linear_velocity, target_angular_velocity)
            elif key == '\x03':
                break

            if status == 20:
                print(msg)
                status = 0

            control_linear_velocity = make_simple_profile(
                control_linear_velocity,
                target_linear_velocity,
                LIN_VEL_STEP_SIZE / 2.0)

            control_angular_velocity = make_simple_profile(
                control_angular_velocity,
                target_angular_velocity,
                ANG_VEL_STEP_SIZE / 2.0)

            publish_vel(pub, use_stamped, control_linear_velocity, control_angular_velocity)

    except Exception as e:
        print(e)

    finally:
        publish_vel(pub, use_stamped, 0.0, 0.0)
        if os.name != 'nt' and settings is not None:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
