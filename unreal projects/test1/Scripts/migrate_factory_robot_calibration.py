"""Convert factory_p1 legacy robot actors to serialized calibration; never touch source maps."""
import unreal, json, shutil
from pathlib import Path
from datetime import datetime

p = Path(unreal.Paths.project_dir()).resolve()
levels = unreal.get_editor_subsystem(unreal.LevelEditorSubsystem)
actors = unreal.get_editor_subsystem(unreal.EditorActorSubsystem)
target = p / 'Content/DigitalTwin/Maps/factory_p1.umap'
backup = p / 'Saved/FactoryRobotMigrationBackups' / datetime.now().strftime('%Y%m%d_%H%M%S')
backup.mkdir(parents=True, exist_ok=True)
shutil.copy2(target, backup / target.name)
assert levels.load_level('/Game/DigitalTwin/Maps/factory_p1')
def runtime():
    found = [a for a in actors.get_all_level_actors() if isinstance(a, unreal.FactoryRuntime)]
    assert len(found) == 1, 'Expected exactly one factory runtime'
    return found[0]
def arms():
    world = unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem).get_editor_world()
    return unreal.GameplayStatics.get_all_actors_of_class(world, unreal.RobotArm)
def rails():
    return sorted((a.get_path_name(), a.static_mesh_component.static_mesh.get_path_name())
        for a in actors.get_all_level_actors() if isinstance(a, unreal.StaticMeshActor)
        and a.static_mesh_component.static_mesh and unreal.Name('WheelTransport187') in a.tags)
r = runtime()
legacy = [a.get_path_name() for a in arms() if not isinstance(a.get_owner(), unreal.FactoryAssemblyEquipment)]
rail_before = rails()
r.call_method('BuildPreview')
assert len(r.get_editor_property('robot_calibrations')) == 3
# Template clearing is asserted by the native lifecycle test.
assert all(isinstance(a.get_owner(), unreal.FactoryAssemblyEquipment) for a in arms()), 'Unexpected unmanaged robot; inspect instead of bulk deleting'
layout = json.loads(r.get_editor_property('initial_layout_json'))
expected = len([i for i in layout['items'] if i.get('type_id', '').startswith('assembly_')])
# Schema uses the registered type identifier; keep the count independently observable.
actual = len(arms())
assert actual == expected and actual > 0, f'Runtime arm count {actual}, layout count {expected}'
r.call_method('BuildPreview')
assert len(arms()) == actual
assert rails() == rail_before
assert levels.save_current_level()
assert levels.load_level('/Game/DigitalTwin/Maps/factory_p1')
r = runtime()
assert len(r.get_editor_property('robot_calibrations')) == 3
# Template clearing is asserted by the native lifecycle test.
assert len(arms()) == 0, 'Generated or legacy robot actors were serialized into the map'
r.call_method('BuildPreview')
assert len(arms()) == actual
assert rails() == rail_before
report = dict(success=True, removed_legacy_actors=legacy, calibration_count=3,
              runtime_robot_count=actual, persisted_robot_actors=0,
              repeated_preview_and_reload=True, rail_preserved=True, backup=str(backup))
(p / 'Saved/FactoryRobotMigrationReport.json').write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding='utf8')
