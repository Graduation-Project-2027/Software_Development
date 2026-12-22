#!/usr/bin/env python3
"""Joint states for the scissor lift's passive joints (pins + lead screw).

The lift is a closed loop with one degree of freedom.  The URDF actuates it
through a single prismatic joint, lift_joint (platform height above the lowered
pose [m]); the arms, carriage, slider blocks and screw are separate revolute
joints in a tree.  Their angles follow from the height through asin/acos, which
URDF <mimic> cannot express, so this node computes them:

    theta = asin(h / 2a + sin(theta0))   arm angle above horizontal
    q     = theta - theta0               arm swing
    d     = D0 - 2a cos(theta)           carriage travel toward the motor
    screw = d / (lead / 2 pi)            motor / lead screw angle

and publishes them on joint_states for robot_state_publisher.  lift_joint itself
comes from Gazebo (sim) or the CAN bridge (real robot) and is not republished.

Parameters
    prefix          joint name prefix (multi-robot), default ""
    input_topic     where lift_joint is read from, default "joint_states"
    passthrough     republish the whole input message with the lift joints
                    added (for joint_state_publisher_gui in display_urdf)
    sim_commands    also publish Float64 position commands on
                    lift_sim/<joint>/cmd_pos for the Gazebo controllers
    rate            Hz at which the last pose is re-sent, default 30

    ros2 run amr_description lift_joint_states
    python3 lift_joint_states.py --table      print height -> joint table (no ROS)
"""
import math
import sys

A = 0.0625                     # half arm, end pin -> crossing pin [m]
D0 = 0.119                     # base pivot -> carriage pin span, lowered [m]
LEAD = 0.008                   # screw lead [m/rev] (T8, 4-start)
RATIO = LEAD / (2 * math.pi)   # carriage travel per screw radian [m/rad]
THETA0 = math.acos(D0 / (2 * A))
TRAVEL = 0.088                 # rail envelope [m]
LIFT_MAX = 2 * A * (math.sin(math.acos((D0 - TRAVEL) / (2 * A))) - math.sin(THETA0))

LIFT_JOINT = "lift_joint"
# multiple of the arm swing q for each pin joint
PINS = {"lift_arm_b_joint": 1.0, "lift_arm_f_joint": -2.0,
        "lift_carriage_joint": 1.0, "lift_slider_joint": -1.0}
SCREW = "lift_screw_joint"
JOINTS = [SCREW] + list(PINS)


def joints_from_height(h):
    """Every passive lift joint for platform height h [m] (clamped to the stroke)."""
    h = min(max(h, 0.0), LIFT_MAX)
    theta = math.asin(min(1.0, h / (2 * A) + math.sin(THETA0)))
    q = theta - THETA0
    d = D0 - 2 * A * math.cos(theta)
    out = {SCREW: d / RATIO}
    out.update({name: k * q for name, k in PINS.items()})
    return out


def height_from_screw(angle):
    """Platform height [m] for a screw angle [rad] (inverse, for checks)."""
    d = min(max(angle * RATIO, 0.0), TRAVEL)
    return 2 * A * (math.sin(math.acos((D0 - d) / (2 * A))) - math.sin(THETA0))


def main():
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Float64

    class LiftJointStates(Node):
        def __init__(self):
            super().__init__("lift_joint_states")
            self.prefix = self.declare_parameter("prefix", "").value
            topic = self.declare_parameter("input_topic", "joint_states").value
            self.passthrough = self.declare_parameter("passthrough", False).value
            sim = self.declare_parameter("sim_commands", False).value
            rate = self.declare_parameter("rate", 30.0).value
            self.lift = self.prefix + LIFT_JOINT
            self.names = [self.prefix + n for n in JOINTS]
            self.height = 0.0
            self.pub = self.create_publisher(JointState, "joint_states", 10)
            self.cmd = ({n: self.create_publisher(Float64, f"lift_sim/{n}/cmd_pos", 10)
                         for n in self.names} if sim else {})
            self.create_subscription(JointState, topic, self.on_state, 10)
            if not self.passthrough:
                # also keeps the linkage in TF before the lift first reports
                self.create_timer(1.0 / rate, lambda: self.publish(None))

        def on_state(self, msg):
            if self.lift not in msg.name:
                return              # includes our own messages on joint_states
            i = msg.name.index(self.lift)
            if i < len(msg.position):
                self.height = msg.position[i]
            if self.passthrough:
                self.publish(msg)   # otherwise the timer sends it (Gazebo can
                                    # publish joint_states every physics step)

        def publish(self, src):
            q = joints_from_height(self.height)
            out = JointState()
            if self.passthrough and src is not None:
                keep = [(n, p) for n, p in zip(src.name, src.position) if n not in self.names]
                out.header.stamp = src.header.stamp
                out.name = [n for n, _ in keep]
                out.position = [p for _, p in keep]
            else:
                out.header.stamp = self.get_clock().now().to_msg()
            # Assign whole lists: on a message field that was never set, position is an array.array
            # and "+= list" raises TypeError.
            out.name = list(out.name) + list(self.names)
            out.position = list(out.position) + [q[n] for n in JOINTS]
            self.pub.publish(out)
            for n, base in zip(self.names, JOINTS):
                if n in self.cmd:
                    self.cmd[n].publish(Float64(data=q[base]))

    rclpy.init()
    node = LiftJointStates()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    if "--table" in sys.argv:
        print(f"theta0 {math.degrees(THETA0):.2f} deg, stroke {LIFT_MAX * 1e3:.1f} mm")
        print("height[mm]  screw[rev]  arm_b[deg]")
        for i in range(10):
            h = LIFT_MAX * i / 9
            q = joints_from_height(h)
            print(f"{h * 1e3:9.1f}  {q[SCREW] / (2 * math.pi):9.2f}  "
                  f"{math.degrees(q['lift_arm_b_joint']):9.2f}")
    else:
        main()
