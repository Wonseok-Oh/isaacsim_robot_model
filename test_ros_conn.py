'''
test_drive.py

Author: Wonseok Oh
Date: Aug 8th, 2025
'''
# test_drive.py (최종 버전: ROS2 제어)

from isaacsim import SimulationApp
simulation_app = SimulationApp({"headless": False})

# 필요한 모듈 import
from isaacsim.core.api.world import World
from isaacsim.core.utils.stage import open_stage
from isaacsim.core.utils.types import ArticulationAction
from isaacsim.core.prims import Articulation
from isaacsim.core.utils.nucleus import get_assets_root_path
from pxr import Sdf, Usd, UsdPhysics
import numpy as np
import time

# --- ROS2 Bridge import ---
from isaacsim.ros2.bridge import ROS2BridgeExtension
from isaacsim.ros2.bridge import read_camera_info
import rclpy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan, Imu
from nav_msgs.msg import Odometry
from std_msgs.msg import Header
from omni.isaac.sensor import _sensor
from isaacsim.sensors.camera import Camera
from isaacsim.sensors.physics import IMUSensor
from isaacsim.sensors.rtx import LidarRtx

# ----------------------------------------------------
# 튜닝을 통해 찾아낸 최종 calibration_factor를 여기에 입력
# 예시 값 (실제 튜닝 결과로 나온 값으로 대체하세요)
CALIBRATION_FACTOR = 1.0001
# ----------------------------------------------------

# 전역 변수로 바퀴 속도를 저장합니다.
left_wheel_velocity = 0.0
right_wheel_velocity = 0.0

# Wheelbase와 Wheel Radius 설정
WHEEL_RADIUS = 0.1
WHEEL_BASE = 0.430

# def set_velocity_drive(joint_path: str, damping=5000.0, max_force=100000.0):
#     joint_prim = stage.GetPrimAtPath(joint_path)
#     if not joint_prim.IsValid():
#         print(f"Joint {joint_path} not found.")
#         return
    
#     drive_api = UsdPhysics.DriveAPI.Apply(joint_prim, "angular")
#     drive_api.CreateTypeAttr().Set("force")
#     drive_api.CreateStiffnessAttr().Set(0.0)
#     drive_api.CreateDampingAttr().Set(damping)
#     drive_api.CreateMaxForceAttr().Set(max_force)

# --- ROS2 Twist 메시지 콜백 함수 ---
def twist_callback(msg: Twist):
    global left_wheel_velocity, right_wheel_velocity
    
    # 선형 및 각속도 명령어를 가져옵니다.
    linear_vel = msg.linear.x
    angular_vel = msg.angular.z
    
    # Differential Drive 로직으로 바퀴 속도를 계산합니다.
    left_wheel_velocity = (linear_vel - (angular_vel * WHEEL_BASE / 2.0)) / WHEEL_RADIUS
    right_wheel_velocity = (linear_vel + (angular_vel * WHEEL_BASE / 2.0)) / WHEEL_RADIUS
    
    # 계산된 속도를 출력하여 확인합니다.
    print(f"Received cmd_vel: linear={linear_vel:.2f}, angular={angular_vel:.2f}")
    print(f"Calculated wheel velocities: left={left_wheel_velocity:.2f}, right={right_wheel_velocity:.2f}")

# ----------------------------------------------------

# load saved usd file
usd_path = "/home/twinny/autosw2/wonseok/robot_scene.usd"
open_stage(usd_path)
simulation_app.update()

# ✅ 월드 초기화
world = World()
world.scene.add_default_ground_plane()
rclpy.init()
node = rclpy.create_node('isaac_sim_node')
# --- ROS2 Bridge 초기화 ---
ros2_bridge = ROS2BridgeExtension()
# ------------------------

world.reset()

robot = WheeledRobot(
    prim_path="/nargo",
    name="nargo_robot",
    wheel_dof_names=["left_wheel_joint", "right_wheel_joint"],
    create_robot=False
)

stage = world.scene.stage
robot_prim = stage.GetPrimAtPath("/nargo")
if not robot_prim.HasAttribute("articulation:root"):
    robot_prim.CreateAttribute("articulation:root", Sdf.ValueTypeNames.Bool).Set(True)

robot.initialize()

world.step()


# --- ROS2 센서 설정 및 발행 ---
# (이 부분은 이전 코드와 동일합니다.)
velodyne_path = "/nargo/base_link/lidar/nargo/base_link/lidar/sensor"
lidar1_path = "/nargo/base_link/chassis_link/laser1/sensor"
lidar2_path = "/nargo/base_link/chassis_link/laser2/sensor"
zed_x_camera_path = "/nargo/base_link/front_top_camera_link/base_link/ZED_X/sensor"
imu_path = "/nargo/base_link/chassis_link/imu_link/imu_sensor"

# --- USD 파일에 저장된 센서 Prim을 기반으로 객체 생성 ---
velo_config = "Velodyne_VLP16"
tim781_config = "tim781"
velodyne_obj = LidarRtx(prim_path=velodyne_path, config_file_name=velo_config)
lidar1_obj = LidarRtx(prim_path=lidar1_path)
lidar2_obj = LidarRtx(prim_path=lidar2_path)
imu_obj = IMUSensor(prim_path=imu_path)
camera_obj = Camera(prim_path=zed_x_camera_path)

# Subscriber and publisher
node.create_subscription(
    Twist,
    '/twinny_robot/VelControl',
    twist_callback,
    10 # QoS depth
)

lidar1_pub = node.create_publisher(LaserScan, "/scan1", 10)
lidar2_pub = node.create_publisher(LaserScan, "/scan2", 10)
imu_pub = node.create_publisher(Imu, "/imu/data", 10)
odom_pub = node.create_publisher(Odometry, "/twinny_robot/DeadReckoning", 10)

print("ROS2 Bridge and sensors initialized.")
print("Subscribed to /cmd_vel topic for robot control.")
# ----------------------------------------

# --- ROS2 명령어 구독 설정 ---
ros2_sim.add_sub_callback(
    topic_name="/cmd_vel",
    callback_fn=twist_callback,
    msg_type=Twist
)
print("Subscribed to /cmd_vel topic for robot control.")
# -----------------------------

while simulation_app.is_running():
    # ROS2 메시지 처리
    rclpy.spin_once(node, timeout_sec=0.01)

    world.step(render=True)
    
    # ------------------ 센서 데이터 발행 로직 ------------------
    now = node.get_clock().now()
    header = Header()
    header.stamp = now.to_msg()
    
    # Lidar1 데이터 발행
    ros2_bridge.get_lidar_data()
    lidar1_reading = lidar_sensor_interface.get_lidar_reading(lidar1_path)
    if lidar1_reading:
        # Isaac Lidar 데이터 형식을 ROS LaserScan 메시지로 변환
        msg = ros2_bridge.create_ros2_laserscan(lidar1_reading, header, "laser1")
        if msg:
            lidar1_pub.publish(msg)

    # Lidar2 데이터 발행
    lidar2_reading = lidar_sensor_interface.get_lidar_reading(lidar2_path)
    if lidar2_reading:
        msg = ros2_bridge.create_ros2_laserscan(lidar2_reading, header, "laser2")
        if msg:
            lidar2_pub.publish(msg)

    # IMU 데이터 발행
    imu_reading = imu_sensor_interface.get_sensor_reading(imu_path)
    if imu_reading:
        msg = ros2_bridge.create_ros2_imu(imu_reading, header, "imu_link")
        if msg:
            imu_pub.publish(msg)
    
    # TODO: Odometry 데이터를 발행하는 로직을 여기에 추가해야 합니다.
    # robot.get_world_pose(), robot.get_velocities() 등을 사용
    
    # -----------------------------------------------------------
    
    # 로봇의 속도를 적용합니다.
    wheel_velocities = np.array([left_wheel_velocity, right_wheel_velocity])
    robot.apply_action(ArticulationAction(joint_velocities=wheel_velocities))

simulation_app.close()