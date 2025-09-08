'''
 add_sensors_ros.py

 Author: Wonseok Oh
 Date: August 12th, 2025
'''

from isaacsim.simulation_app import SimulationApp

# headless=True 로 설정하면 GUI 없이 실행됨
usd_path = "/home/twinny/autosw2/wonseok/robot_base_scene.usd"
# usd_path = "/home/twinny/autosw2/wonseok/robot_scene.usd"
# simulation_app =SimulationApp({"headless": False, "open_usd": usd_path})
simulation_app = SimulationApp({"headless": False})
simulation_app.update()

# Isaac Sim의 에셋 경로를 가져옵니다.
# 필요한 모듈 import
import omni.kit.app
kit_app = omni.kit.app.get_app()
ext_manager = kit_app.get_extension_manager()
from isaacsim.core.api.world import World
from isaacsim.core.utils.stage import open_stage, add_reference_to_stage
from isaacsim.core.utils.types import ArticulationAction
from isaacsim.core.prims import Articulation
from isaacsim.robot.wheeled_robots.robots import WheeledRobot
import omni.kit.commands
from pxr import Gf, UsdGeom, UsdPhysics, Sdf, Usd, UsdShade
from isaacsim.core.utils.nucleus import get_assets_root_path


# from isaacsim.ros2.bridge import read_camera_info
# from omni.isaac.sensor import _sensor
from isaacsim.sensors.camera import Camera
from isaacsim.sensors.physics import IMUSensor
from isaacsim.sensors.physx import RotatingLidarPhysX
from isaacsim.sensors.rtx import LidarRtx
import carb
# --- Replicator import ---
import omni.replicator.core as AnnotatorRegistry
from omni.replicator.core.scripts.writers import WriterRegistry
import omni.replicator.core as rep
# -------------------------
import numpy as np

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


# Custm Annotator class
class LidarSensorAnnotator(rep.annotators.Annotator):
    """
    Custom annotator that read sensor data from RotatinigLidarPhysX
    """
    def __init__(self, sensor: RotatingLidarPhysX):
        self.sensor = sensor
        self.data = {"point_cloud": None} # data structure for Writer

    def __call__(self):
        sensor_data = self.sensor.get_current_frame()
        if "point_cloud" in sensor_data:
            self.data["point_cloud"] = sensor_data["point_cloud"]
        return self.data
    

# load saved usd file
# print("Opening stage...")

# usd_path = "omniverse://localhost/NVIDIA/Assets/Scenes/Simple.usd"
open_stage(usd_path)

# print("Stage opened successfully. Attempting to update app...")
simulation_app.update()
print("App updated successfully.")

# ✅ 월드 초기화
world = World()
world.scene.add_default_ground_plane()


stage = world.scene.stage
for prim in stage.TraverseAll():
    print(f"Prim Path: {prim.GetPath()}")
    print(f"   Prim Type: {prim.GetTypeName()}")


robot = WheeledRobot(
    prim_path="/nargo",
    name="nargo_robot",
    wheel_dof_names=["left_wheel_joint", "right_wheel_joint"],
    create_robot=False
)

world.reset()

print("World reset!")
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan, Imu
from nav_msgs.msg import Odometry
from std_msgs.msg import Header
# --- ROS2 Twist 메시지 콜백 함수 ---
def twist_callback(msg: Twist):
    """
    receive Twist msg and calculate each wheel's speed.
    """
    global left_wheel_velocity, right_wheel_velocity
    
    # 선형 및 각속도 명령어를 가져옵니다.
    linear_vel: float = msg.linear.x
    angular_vel: float = msg.angular.z
    
    # Differential Drive 로직으로 바퀴 속도를 계산합니다.
    left_wheel_velocity = (linear_vel - (angular_vel * WHEEL_BASE / 2.0)) / WHEEL_RADIUS
    right_wheel_velocity = (linear_vel + (angular_vel * WHEEL_BASE / 2.0)) / WHEEL_RADIUS
    
    # 계산된 속도를 출력하여 확인합니다.
    print(f"Received cmd_vel: linear={linear_vel:.2f}, angular={angular_vel:.2f}")
    print(f"Calculated wheel velocities: left={left_wheel_velocity:.2f}, right={right_wheel_velocity:.2f}")

# ----------------------------------------------------

# rclpy.init()
# node = rclpy.create_node('isaac_sim_node')
# print("rclpy init!")

stage = world.scene.stage
robot_prim = stage.GetPrimAtPath("/nargo")
if not robot_prim.HasAttribute("articulation:root"):
    robot_prim.CreateAttribute("articulation:root", Sdf.ValueTypeNames.Bool).Set(True)

robot.initialize()

world.step()

# ----------------------------------------------------
# 4. VLP-16 모델 (colored) 로드 및 센서 기능 추가 코드
# ----------------------------------------------------
prim_path = "/nargo"
# 센서가 부착될 부모 경로 (로봇의 base_link)
parent_prim_path = f"{prim_path}/base_link"
# Lidar 모델을 위한 빈 프리미티브(Xform) 경로
lidar_xform_path = f"{parent_prim_path}/lidar"
# Lidar 센서 기능 프리미티브 경로
lidar_sensor_path = f"{lidar_xform_path}/sensor"
# VLP-16 모델 파일 경로 (색상이 적용된 USD 파일을 사용합니다)
vlp16_colored_usd_path = "/home/twinny/autosw2/wonseok/vlp16_colored.usd"

# 4-1. VLP-16 모델을 위한 빈 Xform 프리미티브 생성
# 이 Xform은 Lidar 모델과 센서 기능을 모두 담는 부모 역할을 합니다.
omni.kit.commands.execute(
    "CreatePrim",
    prim_path=lidar_xform_path,
    prim_type="Xform"
)
lidar_xform_prim = stage.GetPrimAtPath(lidar_xform_path)
if lidar_xform_prim.IsValid():
    # 'xformOp:translate' 속성을 직접 가져와서 값을 설정합니다.
    translate_attr = lidar_xform_prim.GetAttribute("xformOp:translate")
    translate_attr.Set(Gf.Vec3f(0.0, 0.0, 1.4973)) # 원하는 Z 값으로 변경

    # 'xformOp:orient' 속성을 직접 가져와서 값을 설정합니다.
    orient_attr = lidar_xform_prim.GetAttribute("xformOp:orient")
    orient_attr.Set(Gf.Quatd(1.0, 0.0, 0.0, 0.0))
else:
    print(f"Error: Prim not found after creation at {lidar_xform_path}.")
    simulation_app.close()
    exit()
    
# 4-2. 생성된 Xform 프리미티브에 VLP-16 모델 USD 파일 레퍼런스 추가
# 이 부분이 실제 VLP-16의 형태(mesh)를 시뮬레이션에 불러오는 과정입니다.
prim_created = add_reference_to_stage(
    usd_path=vlp16_colored_usd_path,
    prim_path=lidar_xform_path
)

# 생성된 prim이 유효한지 확인합니다.
if prim_created.IsValid():
    print(f"Lidar mesh loaded successfully at: {prim_created.GetPath()}")
    
    # 레퍼런스가 추가된 프리미티브를 다시 가져와서 메쉬가 있는지 확인
    loaded_prim = prim_created
    # loaded_prim의 자식 프리미티브를 검색하여 메쉬가 있는지 확인합니다.
    # usdcat으로 파일을 열어 메쉬 프리미티브의 정확한 경로를 확인하세요.
    children_prims = loaded_prim.GetChildren()
    mesh_found = False
    for child in children_prims:
        # Mesh 프리미티브인지 확인
        if child.IsA(UsdGeom.Mesh):
            print(f"Mesh found in the loaded USD at: {child.GetPath()}")
            mesh_found = True
            break
    
    if not mesh_found:
        print("Warning: Loaded USD file does not seem to contain a Mesh primitive.")

else:
    print(f"Error: Failed to load Lidar mesh from {vlp16_colored_usd_path} to {lidar_xform_path}")
    simulation_app.close()
    exit()

lidar_config = "Velodyne_VLP16"

# 4-3. Add PhysX LiDAR to VLP-16 
velodyne_sensor = RotatingLidarPhysX(
    prim_path = lidar_sensor_path,
    rotation_frequency=10,
    fov=(360.0, 30.0),
    resolution=(1.0, 2.0),
    valid_range=(0.3, 100.0)
)
velodyne_sensor.add_point_cloud_data_to_frame()
velodyne_sensor.add_intensity_data_to_frame()
velodyne_sensor.initialize()

# --- ROS2 Bridge import ---
ext_manager.set_extension_enabled_immediate("isaacsim.ros2.bridge", True)
from isaacsim.ros2.bridge import ROS2BridgeExtension
from sensor_msgs.msg import PointCloud2, PointField
import rclpy

# --- ROS2 Bridge 초기화 ---
ros2_bridge = ROS2BridgeExtension()
# ------------------------
rclpy.init()
node = rclpy.create_node(node_name="test_node")
points_pub = node.create_publisher(msg_type=PointCloud2, topic="/velodyne_points", qos_profile=2)

print("Manual ROS2 Publisher for Lidar is ready")



# 4-3. VLP-16 모델에 RTX Lidar 센서 기능 추가 -- deprecated due to errors...
# velodyne_obj = LidarRtx(prim_path=lidar_sensor_path, config_file_name=lidar_config)
# writer1 = rep.writers.get("RtxLidar" + "ROS2PublishPointCloud")
# writer1.initialize(topicName="/velodyne_points", frameId="velodyne")
# writer1.attach([velodyne_obj.get_render_product_path()])


# print(f"RTX Lidar functionality attached to VLP-16 colored model at: {lidar_sensor_path}")
# ----------------------------------------------------


# ----------------------------------------------------
# 5. Stereolabs ZED X Camera 센서 부착 코드
# ----------------------------------------------------

# # Nucleus 서버의 ZED X 카메라 에셋 경로
# zed_x_asset_path = assets_root_path + "/Isaac/Sensors/Stereolabs/ZED_X/ZED_X.usd"
# # ZED_X.usd 파일 내의 프리미티브 경로
# zed_x_prim_path_in_file = "/Root/base_link/ZED_X"

# # URDF에 이미 존재하는 링크에 카메라 에셋을 참조시킵니다.
# camera_link_path = f"{prim_path}/base_link/front_top_camera_link"
# camera_link_prim = stage.GetPrimAtPath(camera_link_path)

# if assets_root_path and camera_link_prim.IsValid():
#     # 1. 'front_top_camera_link'에 ZED X 에셋을 참조합니다.
#     prim_created = add_reference_to_stage(
#         usd_path=zed_x_asset_path,
#         prim_path=camera_link_path
#     )

#     if prim_created.IsValid():
#         print(f"Predefined Stereolabs ZED X camera asset loaded successfully at: {prim_created.GetPath()}")
        
#         # 2. 'front_top_camera_link'에 RigidBodyAPI가 있는지 확인하고 없으면 추가합니다.
#         # FixJoint는 두 개의 RigidBody를 연결합니다.
#         # if not camera_link_prim.HasAPI(UsdPhysics.RigidBodyAPI):
#         #     UsdPhysics.RigidBodyAPI.Apply(camera_link_prim)
#         #     print(f"Applied RigidBodyAPI to {camera_link_prim.GetPath()}.")
#         camera_link_prim_API = UsdPhysics.RigidBodyAPI.Apply(camera_link_prim)
#         camera_link_prim_API.GetRigidBodyEnabledAttr().Set(False)
#         base_link_prim = stage.GetPrimAtPath(f"{prim_path}/base_link")

#         # 3. 'FixJoint' 생성
#         # joint_name = "zed_x_fix_joint"
#         # omni.kit.commands.execute(
#         #     "CreateJointCommand",
#         #     stage=stage, #f"/nargo/joints/{joint_name}",
#         #     joint_type="Fixed",
#         #     from_prim=base_link_prim,
#         #     to_prim=camera_link_prim
#         # )
#         # print(f"FixJoint created to attach ZED X to base_link.")

#         # # 4. Rigidbody 중첩 오류 해결을 위해 'base_link'에 xformStack reset 속성 추가
#         # if camera_link_prim.IsValid():
#         #     # xformStack:reset 속성을 명시적으로 추가합니다.
#         #     camera_link_prim.CreateAttribute("xformStack:reset", Sdf.ValueTypeNames.Bool).Set(True)
#         #     print(f"Added xformStack:reset attribute to base_link.")
                
#         # 5. 카메라 위치와 방향 설정 (URDF에 설정된 값을 사용합니다.)
#         # 이 코드는 URDF의 fixed joint에 의해 자동으로 처리되므로, 추가적인 코드가 필요 없을 수 있습니다.
#         # 만약 URDF의 fixed joint가 아닌 별도의 Xform을 사용한다면 아래 코드를 활용합니다.
#         translate_attr = camera_link_prim.GetAttribute("xformOp:translate")
#         orient_attr = camera_link_prim.GetAttribute("xformOp:orient")
        
#         if translate_attr.IsValid() and orient_attr.IsValid():
#             translate_attr.Set(Gf.Vec3f(0.1, 0.0, 1.385))
#             orient_attr.Set(Gf.Quatd(Gf.Rotation(Gf.Vec3d(0, 0, 1), 90).GetQuat()))
#             print(f"Set position and orientation for {camera_link_prim.GetPath()}")
#         else:
#             print(f"Error: xformOp attributes still not found after creation.")
#     else:
#         print(f"Error: Failed to load ZED X asset. Please check the paths.")
#         simulation_app.close()
#         exit()
# else:
#     print(f"Error: Prim not found at {camera_link_path} or assets root path is not set.")
#     simulation_app.close()
#     exit()

# sick_tim781_asset_path = assets_root_path + "/Isaac/Sensors/SICK/tim781.usd"

# # ----------------------------------------------------
# # 6. SICK TIM781 센서 부착
# # ----------------------------------------------------

# # URDF에 정의된 laser1, laser2 링크에 부착합니다.
# laser1_prim_path = f"{prim_path}/base_link/chassis_link/laser1"
# laser2_prim_path = f"{prim_path}/base_link/chassis_link/laser2"

# if assets_root_path:
#     # --- laser1에 SICK TIM781 부착 ---
#     prim_created_laser1 = add_reference_to_stage(
#         usd_path=sick_tim781_asset_path,
#         prim_path=laser1_prim_path
#     )

#     if prim_created_laser1.IsValid():
#         print(f"SICK TIM781 attached to laser1 successfully at: {prim_created_laser1.GetPath()}")
#         # 센서 기능이 asset에 포함되어 있으므로 추가적인 코드가 필요 없습니다.
#     else:
#         print(f"Error: Failed to load SICK TIM781 for laser1. Please check the path.")

#     # --- laser2에 SICK TIM781 부착 ---
#     prim_created_laser2 = add_reference_to_stage(
#         usd_path=sick_tim781_asset_path,
#         prim_path=laser2_prim_path
#     )

#     if prim_created_laser2.IsValid():
#         print(f"SICK TIM781 attached to laser2 successfully at: {prim_created_laser2.GetPath()}")
#         # 센서 기능이 asset에 포함되어 있으므로 추가적인 코드가 필요 없습니다.
#     else:
#         print(f"Error: Failed to load SICK TIM781 for laser2. Please check the path.")
# else:
#     print("Warning: Could not find nucleus assets root path. Skipping SICK TIM781 attachment.")


# # ----------------------------------------------------
# # 7. IMU 센서 부착
# # ----------------------------------------------------

# # IMU가 부착될 링크 경로
# imu_link_path = f"{prim_path}/base_link/chassis_link/imu_link"

# # IMU 센서 기능만 추가합니다.
# omni.kit.commands.execute(
#     "IsaacSensorCreateImuSensor",
#     path="imu_sensor",
#     parent=imu_link_path,
#     sensor_period=100,
#     linear_acceleration_filter_size=1,
#     angular_velocity_filter_size=1,
#     orientation_filter_size=1,
#     translation=Gf.Vec3d(0,0,0),
#     orientation=Gf.Quatd(1,0,0,0)
# )

# print(f"IMU sensor attached to: {imu_link_path}")
# --- 포인트 클라우드 메시지를 만드는 헬퍼 함수 ---
def create_point_cloud_ros_msg(frame_id: str, points: np.ndarray) -> PointCloud2:
    """Numpy 배열을 sensor_msgs/PointCloud2 메시지로 변환합니다."""
    header = Header(frame_id=frame_id)
    # PointCloud2 필드 정의 (x, y, z, intensity)
    fields = [
        PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
        PointField(name='intensity', offset=12, datatype=PointField.FLOAT32, count=1),
    ]
    
    msg = PointCloud2(
        header=header,
        height=1,
        width=len(points),
        is_dense=False,
        is_bigendian=False,
        fields=fields,
        point_step=16,  # 4 fields * 4 bytes/field (float32)
        row_step=16 * len(points),
        data=points.astype(np.float32).tobytes()
    )
    return msg

# 7. 시뮬레이션 루프
world.reset()
dt = world.get_physics_dt()
print(f"dt: {dt}, 1/dt: {1.0/dt}")
step_counter = 0
lidar_step = 6
# 1. 6스텝 동안 쌓일 데이터의 최대 크기 예상
# 이 값들은 Lidar 설정에 맞게 수정해야 합니다.
h_res = 1.0  # horizontal_resolution
v_res = 2.0  # vertical_resolution
h_fov = 360.0 # horizontal_fov
v_fov = 30.0 # vertical_fov
rot_freq = 10.0 # rotation_frequency
sim_freq = 1.0 / dt # 시뮬레이션 주파수 (보통 60Hz)

points_per_step = int((h_fov / h_res) * (v_fov / v_res + 1) * (rot_freq / sim_freq))
buffer_size = int(points_per_step * 6 * 1.2)

print(f"Pre-allocating buffer for {buffer_size} points.")

# 2. 비어있는 (buffer_size, 4) 모양의 큰 Numpy 배열을 미리 할당
#    np.zeros가 np.empty보다 안전합니다 (메모리를 0으로 초기화)
aggregated_buffer = np.zeros((buffer_size, 4), dtype=np.float32)

current_row_index = 0

while simulation_app.is_running():
    # rclpy.spin_once(node, timeout_sec=dt)
    world.step(render=True)

    step_counter += 1

    # Read lidar data
    lidar_data = velodyne_sensor.get_current_frame()
    

    # 'point_cloud'와 'intensity' 키가 모두 있는지 확인합니다.
    if "point_cloud" in lidar_data and "intensity" in lidar_data:
        # 1. 위치(positions)와 강도(intensities) 데이터를 각각 추출합니다.
        positions = lidar_data["point_cloud"]   # 모양: (channels, points_per_channel, 3)
        intensities = lidar_data["intensity"] # 모양: (channels, points_per_channel)

        # 데이터가 비어있지 않은지 확인합니다.
        if positions.size > 0:
            # --- 데이터 형태 변환 (가장 중요한 부분) ---

            # 2. 3차원 위치 데이터를 2차원 배열로 펼칩니다.
            #    (channels, points, 3) -> (total_points, 3)
            reshaped_positions = positions.reshape(-1, 3)

            # 3. 2차원 강도 데이터를 2차원 배열(열 벡터)로 펼칩니다.
            #    (channels, points) -> (total_points, 1)
            reshaped_intensities = intensities.reshape(-1, 1)

            # 4. 두 배열을 수평으로 합쳐 최종 (total_points, 4) 배열을 만듭니다.
            #    이것이 바로 x, y, z, intensity 데이터입니다.
            points_with_intensity = np.hstack((reshaped_positions, reshaped_intensities))
            # ----------------------------------------

            # print(f"shape: {points_with_intensity.shape}")
            num_new_points = points_with_intensity.shape[0]
            
            if current_row_index + num_new_points <= buffer_size:
                aggregated_buffer[current_row_index : current_row_index + num_new_points, :] = points_with_intensity
                
                # 다음 데이터를 채울 위치로 인덱스 이동
                current_row_index += num_new_points
            else:
                print("[Warning] Buffer is full! Some points are being dropped.")


    
    if step_counter >= lidar_step:
        if current_row_index > 0:
            full_scan = aggregated_buffer[:current_row_index, :]

            pc_msg = create_point_cloud_ros_msg("velodyne", full_scan)
            points_pub.publish(pc_msg)

            
        step_counter = 0
        current_row_index = 0

            
