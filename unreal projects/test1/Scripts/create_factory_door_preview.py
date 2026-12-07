"""Create a door-only Chaos development map from the integrated factory."""
import hashlib
from pathlib import Path
import unreal

project = Path(unreal.Paths.project_dir())
source = '/Game/DigitalTwin/Maps/factory_p1'
target = '/Game/DigitalTwin/Maps/factory_door_preview'
source_file = project / 'Content/DigitalTwin/Maps/factory_p1.umap'
before = hashlib.sha256(source_file.read_bytes()).hexdigest()
if not unreal.EditorAssetLibrary.does_asset_exist(target):
    assert unreal.EditorAssetLibrary.duplicate_asset(source, target), 'Map duplication failed'
levels = unreal.get_editor_subsystem(unreal.LevelEditorSubsystem)
assert levels.load_level(target), 'Cannot load door preview map'
actors = unreal.get_editor_subsystem(unreal.EditorActorSubsystem).get_all_level_actors()
runtimes = [a for a in actors if a.get_class().get_path_name() == '/Script/test1.FactoryRuntime']
assert len(runtimes) == 1, 'Expected one factory runtime'
runtime = runtimes[0]
runtime.set_editor_property('use_assembly_integration', True)
runtime.set_editor_property('door_only_preview', True)
runtime.set_actor_label('문 전용 Chaos 시험')
assert runtime.get_editor_property('test_assembly_line'), 'Assembly line reference lost during duplication'
assert levels.save_current_level(), 'Cannot save door preview map'
assert hashlib.sha256(source_file.read_bytes()).hexdigest() == before, 'Source map changed'
unreal.log('DOOR_PREVIEW_MAP_READY ' + target)
