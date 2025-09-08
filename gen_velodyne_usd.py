from isaacsim.simulation_app import SimulationApp

# headless=True 로 설정하면 GUI 없이 실행됨
simulation_app = SimulationApp({"headless": False})

from isaaclab.sim.converters import MeshConverter, MeshConverterCfg
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.core.api.world import World
from pxr import Gf, UsdGeom, UsdPhysics, Sdf, Usd, UsdShade
from omni.usd import get_context

import omni.kit.commands
import numpy as np

cfg = MeshConverterCfg(
    asset_path="/home/twinny/autosw2/wonseok/simplified/lidar.obj",
    usd_dir="/home/twinny/autosw2/wonseok",
    usd_file_name="vlp16.usd",
    force_usd_conversion=True,
    make_instanceable=False,
    collision_approximation="convexDecomposition",
    translation=(0.0, 0.0, 0.0),
    scale=(1.0, 1.0, 1.0)
)

converter = MeshConverter(cfg)
usd_path = converter.usd_path
print("Complete USD file generation: ", usd_path)

# 시뮬레이션 월드 초기화
world = World()
world.scene.add_default_ground_plane()
stage = world.scene.stage
world.reset()

# --------------------------------------------------------------------------
# 2. 생성된 USD 파일에 재질 적용
# --------------------------------------------------------------------------

# a. VLP-16 USD 파일 로드
vlp16_prim_path = "/lidar"
original_usd_path = "/home/twinny/autosw2/wonseok/vlp16.usd"
add_reference_to_stage(usd_path=original_usd_path, prim_path=vlp16_prim_path)
print(f"2. Loading {vlp16_prim_path}...")

# b. 색상을 입힐 메쉬 프리미티브 찾기
# MeshConverter는 일반적으로 'vlp16'이라는 이름의 Mesh 프리미티브를 생성합니다.
mesh_path = f"{vlp16_prim_path}/geometry/mesh" 
mesh_prim = stage.GetPrimAtPath(mesh_path)

# c. 정점(points) 데이터 가져오기
mesh_geom = UsdGeom.Mesh(mesh_prim)
points_attr = mesh_geom.GetPointsAttr()
if not points_attr.HasAuthoredValue():
    print("Error: Mesh has no points attribute. Exiting.")
    simulation_app.close()
    exit()

points = np.array(points_attr.Get())
num_points = points.shape[0]

# d. 색상 정보가 담길 배열 초기화 (모든 정점의 기본 색상은 회색)
# Gf.Vec3f는 R, G, B 값을 float(0~1)로 담습니다.
colors = np.array([Gf.Vec3f(0.5, 0.5, 0.5)] * num_points)

# e. 원통의 몸통 부분에 해당하는 정점의 좌표 범위 설정 (!!! 이 값을 튜닝해야 함 !!!)
# 시뮬레이션에서 Lidar의 크기를 측정하여 이 값을 정하세요.
MIN_Z = 0.02
MAX_Z = 0.055
RADIUS = 0.06

# f. 조건에 맞는 정점(vertex)에 청록색 입히기
for i, point in enumerate(points):
    x, y, z = point
    # 원통의 높이(z)와 반지름(sqrt(x^2+y^2))을 기준으로 정점 선택
    if MIN_Z <= z <= MAX_Z and (x**2 + y**2) <= RADIUS**2:
        colors[i] = Gf.Vec3f(0.0, 0.5, 0.5) # 청록색

# g. primvar:displayColor 속성 생성 및 색상 데이터 바인딩
# primvar:displayColor는 각 정점의 색상을 지정하는 표준 방식입니다.
display_color_primvar = mesh_geom.CreateDisplayColorPrimvar(UsdGeom.Tokens.vertex)
display_color_primvar.Set(colors)

print(f"3. {np.count_nonzero(colors[:, 1])} vertices were colored teal.")



# --------------------------------------------------------------------------
# 3. 새로운 스테이지에 수정된 'lidar' 프리미티브만 복사하여 저장
# --------------------------------------------------------------------------
final_colored_usd_path = "/home/twinny/autosw2/wonseok/vlp16_colored.usd"

# 새로운 메모리 스테이지를 생성
new_stage = Usd.Stage.CreateInMemory()
new_root_layer = new_stage.GetRootLayer()
new_root_layer.Clear() # 혹시 모를 기존 내용을 삭제

# 기존 스테이지에서 'lidar' 프리미티브의 prim spec을 가져옵니다.
source_layer = stage.GetRootLayer()
# USD 파일의 루트 프리미티브 이름이 'lidar_to_color' 안에 있는 'lidar'라고 가정
source_prim_spec_path = Sdf.Path("/lidar")

# Sdf.CopySpec을 사용하여 prim spec을 복사합니다.
# source_layer의 source_prim_spec_path에 있는 스펙을 new_root_layer의 '/' 경로로 복사
Sdf.CopySpec(source_layer, source_prim_spec_path, new_root_layer, Sdf.Path("/lidar"))

# --- 이 부분에 'defaultPrim' 설정 코드 추가 ---
# 저장하기 전에, 'lidar' 프리미티브를 defaultPrim으로 설정합니다.
new_stage.SetDefaultPrim(new_stage.GetPrimAtPath("/lidar"))
# -----------------------------------------------


# 새 스테이지를 저장
new_root_layer.Export(final_colored_usd_path)

print(f"Final colored USD file saved at: {final_colored_usd_path}")


# 4. 시뮬레이션 종료
world.reset()
while simulation_app.is_running():
    world.step(render=True)
simulation_app.close()

