'''
 urdf_cad_robot_base.py

 Author: Wonseok Oh
 Date: August 12th, 2025
'''

from isaacsim.simulation_app import SimulationApp

# headless=True 로 설정하면 GUI 없이 실행됨
simulation_app = SimulationApp({"headless": False})
# Isaac Sim의 에셋 경로를 가져옵니다.
from omni.isaac.core.utils.nucleus import get_assets_root_path
assets_root_path = get_assets_root_path()

# Isaac Sim 초기화 후 필요한 모듈 import
import numpy as np
from pxr import Gf, UsdGeom, UsdPhysics, Sdf, Usd, UsdShade
from omni.usd import get_context
import omni.kit.commands
import omni.replicator.core as rep
from isaacsim.core.prims import SingleXFormPrim
from isaacsim.asset.importer.urdf import _urdf
from isaacsim.core.api.objects import DynamicSphere
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.core.api import World





def create_material(stage, path, static_frction,
                    dynamic_friction, restitution):
    """
    Create material
    """
    material = UsdShade.Material.Define(stage, path)
    physx_material = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
    physx_material.CreateStaticFrictionAttr().Set(static_frction)
    physx_material.CreateDynamicFrictionAttr().Set(dynamic_friction)
    physx_material.CreateRestitutionAttr().Set(restitution)
    return material


def set_joint_drive_properties(stage, joint_path: str, stiffness: float,
                               damping: float, max_force: float, drive_type: str = "force"):
    """
    주어진 joint path의 PhysX Drive 속성을 설정합니다.
    Jetbot의 일반적인 설정을 따릅니다.
    """
    joint_prim = stage.GetPrimAtPath(joint_path)
    if not joint_prim.IsValid():
        print(f"Error: Joint prim not found at {joint_path}.")
        return

    # PhysX Drive API 적용
    drive_api = UsdPhysics.DriveAPI.Apply(
        joint_prim, "angular")  # 회전 조인트는 "angular" drive

    # Drive 타입 설정
    drive_api.CreateTypeAttr().Set(drive_type)

    # Stiffness 및 Damping 설정
    drive_api.CreateStiffnessAttr().Set(stiffness)
    drive_api.CreateDampingAttr().Set(damping)

    # Max Force 설정 (매우 중요!)
    drive_api.CreateMaxForceAttr().Set(max_force)

    # targetVelocity는 force drive에서 직접 사용되지 않지만,
    # apply_wheel_actions() 같은 고수준 API에서 내부적으로 사용될 수 있으므로
    # 초기값을 0으로 설정해두는 것은 나쁘지 않습니다.
    # drive_api.CreateTargetVelocityAttr().Set(0.0)
    print(
        f"Configured joint drive for {joint_path}: Type={drive_type}, Stiffness={stiffness}, Damping={damping}, MaxForce={max_force}")


# 1. 시뮬레이션 환경 초기화
world = World(stage_units_in_meters=1.0)
world.scene.add_default_ground_plane()
stage = world.scene.stage

# 2. URDF Import 설정
urdf_path = "/home/twinny/autosw2/wonseok/robot.urdf"  # URDF 파일 경로

# Acquire the URDF extension interface for parsing and importing URDF filesc
urdf_interface = _urdf.acquire_urdf_interface()

# Acquire the URDF extension interface for parsing and importing URDF files
import_config = _urdf.ImportConfig()
import_config.fix_base = False
import_config.make_default_prim = True
import_config.self_collision = False
import_config.convex_decomp = False
import_config.distance_scale = 1.0
import_config.density = 0.0

# 3. URDF 로봇 불러오기
# Parse the robot's URDF file to generate a robot model
result, robot_model = omni.kit.commands.execute(
    "URDFParseFile",
    urdf_path=urdf_path,
    import_config=import_config
)
print("URDF parse result:", result)
print("robot_model:", robot_model)

result, prim_path = omni.kit.commands.execute(
    "URDFImportRobot",
    urdf_robot=robot_model,
    import_config=import_config
)

wheel_material = create_material(
    stage, "/nargo/Materials/WheelMaterial", 0.9, 0.8, 0.1)
caster_material = create_material(
    stage, "/nargo/Materials/CasterMaterial", 0.2, 0.1, 0.0)


def bind_material(stage, link_path, material):
    prim = stage.GetPrimAtPath(link_path)
    UsdShade.MaterialBindingAPI(prim).Bind(material)


bind_material(stage, "/nargo/left_wheel", wheel_material)
bind_material(stage, "/nargo/right_wheel", wheel_material)
bind_material(stage, "/nargo/base_link/omni_wheel_front_left", caster_material)
bind_material(
    stage,
    "/nargo/base_link/omni_wheel_front_right",
    caster_material)
bind_material(stage, "/nargo/base_link/omni_wheel_rear_left", caster_material)
bind_material(stage, "/nargo/base_link/omni_wheel_rear_right", caster_material)

# --- 중요: 바퀴 조인트에 PhysX Drive 설정 적용 ---
# 바퀴 조인트의 정확한 경로를 찾아야 합니다.
# URDF에서 joint 이름이 'left_wheel_joint', 'right_wheel_joint' 등으로 정의되었을 것입니다.
# USD 파일을 열어서 해당 조인트의 정확한 경로를 확인하세요.
left_wheel_joint_path = f"{prim_path}/joints/left_wheel_joint" # 예시 경로, URDF에 따라 다름
right_wheel_joint_path = f"{prim_path}/joints/right_wheel_joint" # 예시 경로, URDF에 따라 다름
NARGO_STIFFNESS = 0
NARGO_DAMPING= 175
NARGO_MAX_FORCE = 100000.0

# 드라이브 타입은 'force'로 지정
set_joint_drive_properties(stage, left_wheel_joint_path,
                           stiffness=NARGO_STIFFNESS, # 속도/힘 제어에서는 stiffness를 0으로 설정
                           damping=NARGO_DAMPING, # 댐핑은 바퀴 회전 감쇠에 중요
                           max_force=NARGO_MAX_FORCE, # 매우 높은 값으로 설정
                           drive_type="force") # drive type을 force로 명시

set_joint_drive_properties(stage, right_wheel_joint_path,
                           stiffness=NARGO_STIFFNESS,
                           damping=NARGO_DAMPING,
                           max_force=NARGO_MAX_FORCE,
                           drive_type="force")



# ----------------------------------------------------
# 6. 로봇 모델 USD 파일 저장
# ----------------------------------------------------
get_context().save_as_stage("/home/twinny/autosw2/wonseok/robot_base_scene.usd")

# 7. 시뮬레이션 루프
world.reset()
while simulation_app.is_running():
    world.step(render=True)
