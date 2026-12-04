#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String

import mujoco
import time
import numpy as np
from scipy.spatial.transform import Rotation

class IK_Nero(Node):
    def __init__(self):
        super().__init__("ik_nero")

        self.robot_scene = None
        self.joint_names = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "joint7"]

        self.joints_state = None
        self.desired_pose = None
        
        self.last_desired_recieved = None
        self.heartbeat = False

        self.control_timer = self.create_timer(0.005, self.control_cb)  # 200 Hz, igual que el feedback del brazo

        self.setup_parameters()
        self.init_simulation()
        self.init_communications()

        self.get_logger().info("Nodo IK iniciado")

    def setup_parameters(self):
        self.declare_parameter("robot_path", "scene_nero_cubo.xml")
        self.declare_parameter("alpha", 0.1)
        self.declare_parameter("max_step_joint", 0.004)
        self.declare_parameter("waypoint_timeout", 1.0)

        self.robot_scene = self.get_parameter("robot_path").value
        self.alpha = self.get_parameter("alpha").value
        self.max_step_joint = self.get_parameter("max_step_joint").value
        self.waypoint_timeout = self.get_parameter("waypoint_timeout").value

    def init_simulation(self):
        self.model = mujoco.MjModel.from_xml_path(self.robot_scene) 
        self.data = mujoco.MjData(self.model)
        
        self.jacp = np.zeros((3, self.model.nv))
        self.jacr = np.zeros((3, self.model.nv))

        self.pinch_site_id = self.model.site('pinch_site').id
        self.tip_site_id = self.model.site('tip_site').id

        

    def init_communications(self):
        self.joint_states_sub = self.create_subscription(JointState, "/feedback/joint_states", self.update_state_cb, 10)
        self.desired_pose_sub = self.create_subscription(PoseStamped, "/ik/desired_pose", self.update_desired_pose_cb, 10)
        
        self.control_joints_pub = self.create_publisher(JointState, "/control/move_j", 10)
        self.ik_state = self.create_publisher(String, "/ik/state", 10)

    def update_state_cb(self, msg):
        joints_state = []

        for joint_name in self.joint_names:
            if joint_name not in msg.name:
                self.get_logger().warn(f"MENSAJE DESCARTADO - Falta {joint_name} en /joint_states.")
                return

            index = msg.name.index(joint_name)
            joints_state.append(msg.position[index])

        self.joints_state = np.array(joints_state)

    def update_desired_pose_cb(self, msg):
        pos = msg.pose.position
        ori = msg.pose.orientation

        quat = np.array([ori.w, ori.x, ori.y, ori.z])  # ROS: xyzw -> MuJoCo: wxyz
        norm = np.linalg.norm(quat)
        
        if norm < 1e-6:
            self.get_logger().warn("POSE DESCARTADA - Objetivo con cuaternión nulo.")
            return

        R = np.zeros(9)
        mujoco.mju_quat2Mat(R, quat / norm)

        self.desired_pose = {"pos": np.array([pos.x, pos.y, pos.z]), "rot": R.reshape(3, 3)}

        self.last_desired_recieved = time.monotonic()

        if not self.heartbeat:
            self.get_logger().info(f"POSE RECIBIDA - {self.desired_pose}")
            self.heartbeat = True

    def inverse_kinematics(self):
        if (self.joints_state is None) or (self.desired_pose is None):
            return

        self.data.qpos[:7] = self.joints_state
        mujoco.mj_forward(self.model, self.data)

        pinch_pos = self.data.site_xpos[self.pinch_site_id]
        pinch_rot = self.data.site_xmat[self.pinch_site_id].reshape(3,3)

        # self.get_logger().info(f"Pinch Position = {pinch_pos} | Rotation = {pinch_rot}")

        error_pos = self.desired_pose["pos"] - pinch_pos

        R_error = self.desired_pose["rot"] @ pinch_rot.T
        error_rot = Rotation.from_matrix(R_error).as_rotvec()
        
        error = np.concatenate([error_pos, error_rot])

        # Cinemática Inversa
        mujoco.mj_jacSite(self.model, self.data, self.jacp, self.jacr, self.pinch_site_id)
        jac = np.vstack([self.jacp, self.jacr])[:, :7]
        jac_inv = np.linalg.pinv(jac)
        delta_q = jac_inv @ error

        return delta_q * self.alpha


    def publish_control_joints(self, step):
        if step is None:
            return

        target_q = self.joints_state + step

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.joint_names
        msg.position = target_q.tolist()

        self.control_joints_pub.publish(msg)

    def control_cb(self):
        timed_out = False

        if self.last_desired_recieved is not None:
            time_since_last_command = time.monotonic() - self.last_desired_recieved
            timed_out = time_since_last_command > self.waypoint_timeout

        if timed_out:
            if self.heartbeat:
                self.get_logger().info(f"HEARTBEAT TIMEOUT - Brazo sin objetivo hace {time_since_last_command:.2f}.")
                self.get_logger().info("Deteniendo brazo...")
                self.heartbeat = False

            return

        step = self.inverse_kinematics()

        if step is None:
            return

        step_norm = np.linalg.norm(step)
        if step_norm > self.max_step_joint:
            step = step * (self.max_step_joint / step_norm)

        self.publish_control_joints(step)

        


def main(args=None):
    rclpy.init(args=args)
    ik_node = IK_Nero()
    rclpy.spin(ik_node)
    rclpy.shutdown()

if __name__ == "__main__":
    main()
