from omni.isaac.core.utils.stage import add_reference_to_stage, create_prim
from omni.isaac.core.world import World
from pxr import UsdGeom, Gf

# 1. 시뮬레이션 환경 초기화
world = World()
world.scene.add_default_ground_plane()

# 2. URDF로부터 변환된 로봇 본체 불러오기
robot_usd_path = "/path/to/converted_robot.usd"  # URDF → USD 변환 후 경로
add_reference_to_stage(usd_path=robot_usd_path, prim_path="/World/MyRobot")

# 3. CAD로부터 변환된 Omni Wheel Visual 불러오기
omniwheel_visual_path = "/path/to/omniwheel_visual.usd"  # CAD → USD 변환 후 경로
add_reference_to_stage(usd_path=omniwheel_visual_path, prim_path="/World/MyRobot/OmniWheelVisual")

# 4. 보조 바퀴 Collision을 Ball처럼 설정
create_prim("/World/MyRobot/OmniWheelCollision", "Sphere", 
            radius=0.03, translation=(0.2, 0.0, 0.05))  # 위치는 실제 모델에 맞게 조정

# 5. 보조 바퀴에 물리 속성 부여
from omni.isaac.core.prims import RigidPrim
omniwheel_collision = RigidPrim("/World/MyRobot/OmniWheelCollision", name="omniwheel_collision")
omniwheel_collision.enable_rigid_body()

# 6. 시뮬레이션 시작
world.reset()
