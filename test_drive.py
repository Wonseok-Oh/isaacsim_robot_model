'''
test_drive.py

Date: July 28ty, 2025
Author: Wonseok Oh
Description: load a stage, and test driving
'''
from isaacsim import SimulationApp
simulation_app = SimulationApp({"headless": False})

from isaacsim.core.api.simulation_context import SimulationContext
from isaacsim.core.utils.stage import open_stage
from isaacsim.core.api.world import World
from isaacsim.core.utils.types import ArticulationAction
from isaacsim.robot.wheeled_robots.robots import WheeledRobot
from isaacsim.robot.wheeled_robots.controllers.wheel_base_pose_controller import WheelBasePoseController
from isaacsim.robot.wheeled_robots.controllers.differential_controller import DifferentialController

import numpy as np
from pxr import Sdf, Usd, UsdPhysics

# 아래 임포트 추가
import imgui
import omni.ui as ui
import omni.ext
import time
# def set_velocity_drive(joint_path: str, damping=0.1, max_force=10000.0):
#     joint_prim = stage.GetPrimAtPath(joint_path)
#     if not joint_prim.IsValid():
#         print(f"Joint {joint_path} not found.")
#         return
    
#     # stiffness 0 --> velocity control
#     joint_prim.CreateAttribute("drive:stiffness", Sdf.ValueTypeNames.Float).Set(0.0)
#     joint_prim.CreateAttribute("drive:damping", Sdf.ValueTypeNames.Float).Set(damping)
#     joint_prim.CreateAttribute("drive:maxForce", Sdf.ValueTypeNames.Float).Set(max_force)
#     joint_prim.CreateAttribute("drive:targetVelocity", Sdf.ValueTypeNames.Float).Set(0.0)  # 초기값

# load saved usd file
usd_path = "/home/twinny/autosw2/wonseok/robot_scene.usd"
open_stage(usd_path)
simulation_app.update()

# ✅ 월드 초기화
world = World()
world.scene.add_default_ground_plane()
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

# set_velocity_drive("/nargo/joints/left_wheel_joint")
# set_velocity_drive("/nargo/joints/right_wheel_joint")

print("joint names: ", robot._articulation_view.joint_names)
world.scene.add(robot)
world.step()

left_wheel_prim = stage.GetPrimAtPath("/nargo/joints/left_wheel_joint")
right_wheel_prim = stage.GetPrimAtPath("/nargo/joints/right_wheel_joint")


# controller settinig
controller = WheelBasePoseController(
    name="pose_controller",
    open_loop_wheel_controller=DifferentialController(
        name="diff_controller",
        wheel_radius=0.1,
        wheel_base=0.430
    ),
    is_holonomic=False
)

# ----------------- ImGui 창 설정 시작 -----------------
# 보정 계수를 저장할 전역 변수
calibration_factor = 1.0

# UI를 그리는 함수
# def build_ui():
#     global calibration_factor
    
#     # VStack 컨테이너를 사용하여 위젯들을 수직으로 배치
#     with ui.VStack(height=0):
#         ui.Spacer(height=10)
        
#         ui.Label("Right wheel Calibration Factor", alignment=ui.Alignment.CENTER)
#         ui.Spacer(height=5)
        
#         with ui.HStack():
#             ui.Label("값: ", width=50)
            
#             # SimpleFloatModel을 사용하여 UI와 변수를 연결
#             model = ui.SimpleFloatModel(calibration_factor)
            
#             # 슬라이더 값이 변경되었을 때 호출될 콜백 함수를 등록
#             def on_value_changed(m):
#                 global calibration_factor
#                 calibration_factor = m.get_value_as_float()
#                 print(f"Calibration factor updated to: {calibration_factor}")
            
#             model.add_value_changed_fn(on_value_changed)
            
#             ui.FloatSlider(model, min=0.5, max=1.5, step=0.01)
        
#         ui.Spacer(height=10)

# Window 객체 생성
# 이 시점에는 Window만 생성되고, 내용은 아직 그려지지 않습니다.
# ui_window = ui.Window("Robot control Panel", width=300, height=150)

# Window 객체의 frame에 build_ui 함수를 등록하여 UI를 그립니다.
# 시뮬레이션 루프가 돌면서 이 함수가 자동으로 호출됩니다.
# ui_window.frame.set_build_fn(build_ui)
# ----------------- ImGui 창 설정 끝 -----------------

# goal setting
# goal_position = np.array([10.0, 0.0])
# pose = robot.get_world_pose()

# --- 자동 튜닝 변수 및 설정 ---
# P 제어기 게인 (튜닝 필요)
Kp = 0.05 
Ki = 0.1  # 적분 게인 추가 (매우 작은 값으로 시작)
# 목표 직진 속도 (rad/s)
base_speed = 5.0
# 튜닝이 완료될 때까지의 시간
tuning_duration = 10.0 # 10초 동안 튜닝

# 튜닝된 calibration_factor를 저장할 변수
found_calibration_factor = 1.0

# 적분 항을 위한 변수
integral_error = 0.0

print("WheeledRobot's internally stored wheel DOF indices:", robot._wheel_dof_indices)

# 여기서 _wheel_dof_indices의 크기가 2가 아니라면 문제가 있는 것입니다.
if len(robot._wheel_dof_indices) != 2:
    print("ERROR: WheeledRobot failed to find both wheel joints.")
    print("Please check if the joint names in your USD file match the names in wheel_dof_names.")
    simulation_app.close()
    exit() # 프로그램 종료

# --- 시뮬레이션 루프 ---
print("--- 10초간 calibration factor 자동 튜닝 시작 ---")
start_time = time.time()
while simulation_app.is_running() and (time.time() - start_time) < tuning_duration:
    world.step(render=True)
    
    # Get actual wheel velocities
    actual_velocities_array = robot._articulation_view.get_joint_velocities(joint_indices=robot._wheel_dof_indices)
    flat_velocities = actual_velocities_array.flatten()
    if len(flat_velocities) >= 2:
        left_actual_vel = flat_velocities[0]
        right_actual_vel = flat_velocities[1]
    else:
        left_actual_vel = 0.0
        right_actual_vel = 0.0
    
    # Calculate the error between the two wheels
    error = left_actual_vel - right_actual_vel
    
    # Use a P-controller to find the correction needed to make them equal
    correction = Kp * error
    
    # Apply the correction to the base speed
    left_final_vel = base_speed - correction
    right_final_vel = base_speed + correction
    
    # Apply the commanded velocities
    robot.apply_wheel_actions(ArticulationAction(
        joint_velocities=np.array([left_final_vel, right_final_vel])
    ))
    
    # Continuously update the calibration factor as the system stabilizes
    if right_final_vel != 0:
        found_calibration_factor = left_final_vel / right_final_vel
        
    print(f"Current Calibration Factor: {found_calibration_factor:.4f}, Actual Error: {error:.4f}")


# 튜닝 종료 후 최종 calibration_factor 출력
print("\n--- 튜닝 완료 ---")
print(f"최종 calibration_factor: {found_calibration_factor:.4f}")

# 튜닝된 값으로 로봇 테스트
print("\n--- 튜닝된 값으로 로봇 직진 테스트 ---")
test_duration = 5.0
start_time2 = time.time()
while simulation_app.is_running() and (time.time() - start_time2) < test_duration:
    world.step(render=True)
    
    left_vel = base_speed * found_calibration_factor
    right_vel = base_speed 
    
    wheel_action = ArticulationAction(
        joint_velocities=np.array([left_vel, right_vel])
    )
    robot.apply_wheel_actions(wheel_action)

# simulation_app.close()    # ------------------------------------
#articulation list:  ['left_wheel_joint', 'omni_joint_front_left_x', 
# 'omni_joint_front_right_x', 'omni_joint_rear_left_x',
# 'omni_joint_rear_right_x', 'right_wheel_joint', 
# 'omni_joint_front_left_y', 'omni_joint_front_right_y',
# 'omni_joint_rear_left_y', 'omni_joint_rear_right_y', 
# 'omni_joint_front_left_z', 'omni_joint_front_right_z', 
# 'omni_joint_rear_left_z', 'omni_joint_rear_right_z']
