"""Load NVIDIA's stock Simple Room and check its composed geometry in headless Kit."""
import traceback

from isaacsim import SimulationApp

app = SimulationApp({"headless": True, "sync_loads": True, "multi_gpu": False})
try:
    import omni.timeline
    import omni.usd
    from isaacsim.core.experimental.utils.stage import is_stage_loading
    from isaacsim.storage.native import get_assets_root_path
    from pxr import UsdGeom

    root = get_assets_root_path()
    if not root:
        raise RuntimeError("Isaac asset root is unreachable")
    scene = root.rstrip("/") + "/Isaac/Environments/Simple_Room/simple_room.usd"
    context = omni.usd.get_context()
    if not context.open_stage(scene):
        raise RuntimeError(f"Could not open {scene}")
    app.update()
    app.update()
    while is_stage_loading():
        app.update()
    stage = context.get_stage()
    meshes = sum(prim.IsA(UsdGeom.Mesh) for prim in stage.Traverse())
    if meshes == 0:
        raise RuntimeError("Simple Room has no composed meshes")
    timeline = omni.timeline.get_timeline_interface()
    timeline.play()
    for _ in range(10):
        app.update()
    timeline.stop()
    print(f"STOCK_SCENE_OK meshes={meshes} updates=10 stage={stage.GetRootLayer().identifier}", flush=True)
except BaseException:
    # Fast shutdown can exit from inside close(), before Python unwinds the exception.
    traceback.print_exc()
    app.close(exit_code=1)
    raise
else:
    app.close()
