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

# --- 시뮬레이션 루프 ---
# goal setting
goal_position = np.array([2.0, 0.0])
CALIBRATION_FACTOR = 1.0001
while simulation_app.is_running():
    world.step(render=True)

    # current pose
    position, orientation = robot.get_world_pose()

    # controller로부터 명령 생성
    action: ArticulationAction = controller.forward(
        start_position=position,
        start_orientation=orientation,
        goal_position=goal_position
    )  

    # ----------------------------------------------------
    # 찾은 calibration factor를 여기에 적용합니다.
    # controller가 계산한 속도에 보정 계수를 곱합니다.
    left_vel = action.joint_velocities[0] * CALIBRATION_FACTOR
    right_vel = action.joint_velocities[1]
    
    # 보정된 속도 명령을 로봇에 적용합니다.
    robot.apply_wheel_actions(ArticulationAction(
        joint_velocities=np.array([left_vel, right_vel])
    ))
    # ----------------------------------------------------

    print(f"\n--- Simulation Step ---")
    print(f"Robot World Position: {position}")
    print(f"Controller Commanded Velocities: L={action.joint_velocities[0]:.4f}, R={action.joint_velocities[1]:.4f}")
    print(f"Calibrated Velocities Applied: L={left_vel:.4f}, R={right_vel:.4f}")
    
    # 로봇이 목표에 도달하면 시뮬레이션 종료
    distance_to_goal = np.linalg.norm(goal_position - position[:2])
    if distance_to_goal < 0.1:
        print("Goal reached!")
        break

simulation_app.close()
# simulation_app.close()    # ------------------------------------
#articulation list:  ['left_wheel_joint', 'omni_joint_front_left_x', 
# 'omni_joint_front_right_x', 'omni_joint_rear_left_x',
# 'omni_joint_rear_right_x', 'right_wheel_joint', 
# 'omni_joint_front_left_y', 'omni_joint_front_right_y',
# 'omni_joint_rear_left_y', 'omni_joint_rear_right_y', 
# 'omni_joint_front_left_z', 'omni_joint_front_right_z', 
# 'omni_joint_rear_left_z', 'omni_joint_rear_right_z']
