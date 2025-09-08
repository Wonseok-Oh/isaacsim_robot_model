import asyncio
from isaacsim.simulation_app import SimulationApp
simulation_app = SimulationApp({"headless": True})

import omni.kit.asset_converter

async def convert_mesh_to_usd(input_path, output_path):
    context = omni.kit.asset_converter.AssetConverterContext()
    context.ignore_materials = False
    context.merge_all_meshes = True
    context.use_meter_as_world_unit = True

    converter = omni.kit.asset_converter.get_instance()
    task = converter.create_converter_task(input_path, output_path, None, context)
    success = await task.wait_until_finished()
    if success:
        print(f"✅ Converted: {input_path} → {output_path}")
    else:
        print(f"❌ Conversion failed for: {input_path}")

# 실행
asyncio.get_event_loop().run_until_complete(
    convert_mesh_to_usd("/home/twinny/autosw2/wonseok/simplified/omni-wheel.obj", "/home/twinny/autosw2/wonseok/simplified/omni-wheel.usd")
)
