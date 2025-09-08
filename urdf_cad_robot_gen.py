'''
 urdf_cad_robot.py

 Author: Wonseok Oh
 Date: August 5th, 2025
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
# 4. VLP-16 모델 (colored) 로드 및 센서 기능 추가 코드
# ----------------------------------------------------

# 센서가 부착될 부모 경로 (로봇의 base_link)
parent_prim_path = f"{prim_path}/base_link"
# Lidar 모델을 위한 빈 프리미티브(Xform) 경로
lidar_xform_path = f"{parent_prim_path}/lidar"
# Lidar 센서 기능 프리미티브 경로
lidar_sensor_path = "/sensor"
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

# 4-3. VLP-16 모델에 RTX Lidar 센서 기능 추가
# 센서 기능 프리미티브를 위에서 만든 Xform 프리미티브에 부착합니다.
_, lidar_sensor = omni.kit.commands.execute(
    "IsaacSensorCreateRtxLidar",
    path=lidar_sensor_path,
    parent=lidar_xform_path,
    config=lidar_config,
    # 여기서는 translation과 orientation을 0으로 설정합니다.
    # 이미 부모인 lidar_xform_path의 위치와 방향이 설정되었기 때문입니다.
    translation=Gf.Vec3f(0.0, 0.0, 0.0),
    orientation=Gf.Quatd(1.0, 0.0, 0.0, 0.0)
)

print(f"RTX Lidar functionality attached to VLP-16 colored model at: {lidar_sensor_path}")
# ----------------------------------------------------


# ----------------------------------------------------
# 5. Stereolabs ZED X Camera 센서 부착 코드
# ----------------------------------------------------

# Nucleus 서버의 ZED X 카메라 에셋 경로
zed_x_asset_path = assets_root_path + "/Isaac/Sensors/Stereolabs/ZED_X/ZED_X.usd"
# ZED_X.usd 파일 내의 프리미티브 경로
zed_x_prim_path_in_file = "/Root/base_link/ZED_X"

# URDF에 이미 존재하는 링크에 카메라 에셋을 참조시킵니다.
camera_link_path = f"{prim_path}/base_link/front_top_camera_link"
camera_link_prim = stage.GetPrimAtPath(camera_link_path)

if assets_root_path and camera_link_prim.IsValid():
    # 1. 'front_top_camera_link'에 ZED X 에셋을 참조합니다.
    prim_created = add_reference_to_stage(
        usd_path=zed_x_asset_path,
        prim_path=camera_link_path
    )

    if prim_created.IsValid():
        print(f"Predefined Stereolabs ZED X camera asset loaded successfully at: {prim_created.GetPath()}")
        
        # 2. 'front_top_camera_link'에 RigidBodyAPI가 있는지 확인하고 없으면 추가합니다.
        # FixJoint는 두 개의 RigidBody를 연결합니다.
        # if not camera_link_prim.HasAPI(UsdPhysics.RigidBodyAPI):
        #     UsdPhysics.RigidBodyAPI.Apply(camera_link_prim)
        #     print(f"Applied RigidBodyAPI to {camera_link_prim.GetPath()}.")
        camera_link_prim_API = UsdPhysics.RigidBodyAPI.Apply(camera_link_prim)
        camera_link_prim_API.GetRigidBodyEnabledAttr().Set(False)
        base_link_prim = stage.GetPrimAtPath(f"{prim_path}/base_link")

        # 3. 'FixJoint' 생성
        # joint_name = "zed_x_fix_joint"
        # omni.kit.commands.execute(
        #     "CreateJointCommand",
        #     stage=stage, #f"/nargo/joints/{joint_name}",
        #     joint_type="Fixed",
        #     from_prim=base_link_prim,
        #     to_prim=camera_link_prim
        # )
        # print(f"FixJoint created to attach ZED X to base_link.")

        # # 4. Rigidbody 중첩 오류 해결을 위해 'base_link'에 xformStack reset 속성 추가
        # if camera_link_prim.IsValid():
        #     # xformStack:reset 속성을 명시적으로 추가합니다.
        #     camera_link_prim.CreateAttribute("xformStack:reset", Sdf.ValueTypeNames.Bool).Set(True)
        #     print(f"Added xformStack:reset attribute to base_link.")
                
        # 5. 카메라 위치와 방향 설정 (URDF에 설정된 값을 사용합니다.)
        # 이 코드는 URDF의 fixed joint에 의해 자동으로 처리되므로, 추가적인 코드가 필요 없을 수 있습니다.
        # 만약 URDF의 fixed joint가 아닌 별도의 Xform을 사용한다면 아래 코드를 활용합니다.
        translate_attr = camera_link_prim.GetAttribute("xformOp:translate")
        orient_attr = camera_link_prim.GetAttribute("xformOp:orient")
        
        if translate_attr.IsValid() and orient_attr.IsValid():
            translate_attr.Set(Gf.Vec3f(0.1, 0.0, 1.385))
            orient_attr.Set(Gf.Quatd(Gf.Rotation(Gf.Vec3d(0, 0, 1), 90).GetQuat()))
            print(f"Set position and orientation for {camera_link_prim.GetPath()}")
        else:
            print(f"Error: xformOp attributes still not found after creation.")
    else:
        print(f"Error: Failed to load ZED X asset. Please check the paths.")
        simulation_app.close()
        exit()
else:
    print(f"Error: Prim not found at {camera_link_path} or assets root path is not set.")
    simulation_app.close()
    exit()

sick_tim781_asset_path = assets_root_path + "/Isaac/Sensors/SICK/tim781.usd"

# ----------------------------------------------------
# 6. SICK TIM781 센서 부착
# ----------------------------------------------------

# URDF에 정의된 laser1, laser2 링크에 부착합니다.
laser1_prim_path = f"{prim_path}/base_link/chassis_link/laser1"
laser2_prim_path = f"{prim_path}/base_link/chassis_link/laser2"

if assets_root_path:
    # --- laser1에 SICK TIM781 부착 ---
    prim_created_laser1 = add_reference_to_stage(
        usd_path=sick_tim781_asset_path,
        prim_path=laser1_prim_path
    )

    if prim_created_laser1.IsValid():
        print(f"SICK TIM781 attached to laser1 successfully at: {prim_created_laser1.GetPath()}")
        # 센서 기능이 asset에 포함되어 있으므로 추가적인 코드가 필요 없습니다.
    else:
        print(f"Error: Failed to load SICK TIM781 for laser1. Please check the path.")

    # --- laser2에 SICK TIM781 부착 ---
    prim_created_laser2 = add_reference_to_stage(
        usd_path=sick_tim781_asset_path,
        prim_path=laser2_prim_path
    )

    if prim_created_laser2.IsValid():
        print(f"SICK TIM781 attached to laser2 successfully at: {prim_created_laser2.GetPath()}")
        # 센서 기능이 asset에 포함되어 있으므로 추가적인 코드가 필요 없습니다.
    else:
        print(f"Error: Failed to load SICK TIM781 for laser2. Please check the path.")
else:
    print("Warning: Could not find nucleus assets root path. Skipping SICK TIM781 attachment.")


# ----------------------------------------------------
# 7. IMU 센서 부착
# ----------------------------------------------------

# IMU가 부착될 링크 경로
imu_link_path = f"{prim_path}/base_link/chassis_link/imu_link"

# IMU 센서 기능만 추가합니다.
omni.kit.commands.execute(
    "IsaacSensorCreateImuSensor",
    path="imu_sensor",
    parent=imu_link_path,
    sensor_period=100,
    linear_acceleration_filter_size=1,
    angular_velocity_filter_size=1,
    orientation_filter_size=1,
    translation=Gf.Vec3d(0,0,0),
    orientation=Gf.Quatd(1,0,0,0)
)

print(f"IMU sensor attached to: {imu_link_path}")

# ----------------------------------------------------
# 6. 로봇 모델 USD 파일 저장
# ----------------------------------------------------
get_context().save_as_stage("/home/twinny/autosw2/wonseok/robot_scene.usd")

# 7. 시뮬레이션 루프
world.reset()
while simulation_app.is_running():
    world.step(render=True)
