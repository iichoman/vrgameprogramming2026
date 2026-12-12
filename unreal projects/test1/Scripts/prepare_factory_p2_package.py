"""Prepare CPU-readable copies of P2 geometry in the isolated packaging project."""
from pathlib import Path
import unreal

project = Path(unreal.Paths.convert_relative_path_to_full(unreal.Paths.project_dir())).resolve()
if not (project / ".factory-p2-cook").is_file():
    raise RuntimeError("This script expects a temporary PackageFactoryP2 project")

assets = unreal.EditorAssetLibrary
root = "/Game/DigitalTwin/Factory/CPUPrimitives"
assets.make_directory(root)
for name in ("Cube", "Cylinder", "Sphere"):
    destination = f"{root}/{name}"
    if not assets.does_asset_exist(destination):
        if not assets.duplicate_asset(f"/Engine/BasicShapes/{name}", destination):
            raise RuntimeError(f"Cannot duplicate {name}")

registry = unreal.AssetRegistryHelpers.get_asset_registry()
registry.search_all_assets(True)
count = 0
for folder in ("/Game/DigitalTwin", "/Game/Robot"):
    for info in registry.get_assets_by_path(folder, recursive=True):
        if str(info.asset_class_path.asset_name) != "StaticMesh":
            continue
        mesh = info.get_asset()
        if not mesh:
            raise RuntimeError(f"Cannot load {info.package_name}")
        if not mesh.get_editor_property("allow_cpu_access"):
            mesh.set_editor_property("allow_cpu_access", True)
            if not assets.save_loaded_asset(mesh, only_if_is_dirty=False):
                raise RuntimeError(f"Cannot save CPU-readable geometry {info.package_name}")
        count += 1
if not count:
    raise RuntimeError("No factory geometry was found")
(project / ".factory-p2-cpu-ready").write_text(str(count), encoding="ascii")

