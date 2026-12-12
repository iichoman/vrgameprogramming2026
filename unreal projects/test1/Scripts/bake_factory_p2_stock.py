"""Bake or verify the editor layout against the 13 actual supplies from the P2 Chaos test."""
import json
import math
from pathlib import Path

import unreal


LEVEL = "/Game/DigitalTwin/Maps/factory_p2"
SAVED = Path(unreal.Paths.project_saved_dir()).resolve()
BENCH = "module:Seat_Folding_Bench"
PREVIEW_TAG = "FactoryP2FoldedStock"


def transform(row):
    pose = unreal.Transform()
    pose.translation = unreal.Vector(*row["position_cm"])
    pose.rotation = unreal.Quat(*row["rotation_xyzw"])
    pose.scale3d = unreal.Vector(*row["scale"])
    return pose


def matches(pose, row):
    p, q, s = pose.translation, pose.rotation, pose.scale3d
    dot = sum(a * b for a, b in zip((q.x, q.y, q.z, q.w), row["rotation_xyzw"]))
    return (math.dist((p.x, p.y, p.z), row["position_cm"]) < .02
            and abs(abs(dot) - 1) < 1.e-6 and math.dist((s.x, s.y, s.z), row["scale"]) < .001)


def place(component, row, bake):
    if bake and not matches(component.get_world_transform(), row):
        component.get_owner().modify()
        component.modify()
        component.set_world_transform(transform(row), False, True)
    assert matches(component.get_world_transform(), row), component.get_path_name()


def folded_preview(actors, inventory, original, row, bake):
    # Keep the original rear CAD and its mounted frame for segmentation and the receiving jig.
    parts = original.get_editor_property("mesh_parts")
    if bake and any(p.get_editor_property("preview_visible") for p in parts):
        original.modify()
        for part in parts:
            part.set_editor_property("preview_visible", False)
        original.set_editor_property("mesh_parts", parts)
        original.call_method("RebuildVisuals")
    original_meshes = [c for c in original.get_components_by_class(unreal.StaticMeshComponent)
                       if c.get_editor_property("static_mesh")]
    if bake:
        for component in original_meshes:
            component.modify()
            component.set_visibility(False)
            component.set_hidden_in_game(True)
    assert not any(c.is_visible() for c in original_meshes), [c.get_name() for c in original_meshes if c.is_visible()]
    previews = [a for a in inventory if a.actor_has_tag(PREVIEW_TAG)]
    assert len(previews) <= 1
    preview = previews[0] if previews else None
    surfaces = row["surfaces"]
    assert len(surfaces) == 6
    if bake:
        if preview and not isinstance(preview, unreal.FactoryFoldingBench):
            assert actors.destroy_actor(preview)
            preview = None
        if preview is None:
            preview = actors.spawn_actor_from_class(unreal.FactoryFoldingBench, transform(row).translation)
        preview.modify()
        preview.set_actor_label("후석 공급대 · 접이식 모듈")
        preview.set_folder_path("FactoryP2/Supply")
        preview.set_editor_property("tags", [PREVIEW_TAG])
        preview.set_editor_property("is_editor_only_actor", False)
        preview.set_actor_hidden_in_game(False)
        preview.set_actor_transform(transform(row), False, True)
        assert preview.call_method("PrepareFoldedStock")
    assert isinstance(preview, unreal.FactoryFoldingBench) and not preview.get_editor_property("is_editor_only_actor")
    assert not preview.get_editor_property("hidden") and not preview.get_editor_property("vehicle_frame")
    meshes = [c for c in preview.get_components_by_class(unreal.StaticMeshComponent) if c.get_editor_property("static_mesh")]
    assert len(meshes) == len(surfaces)
    cloth = [c for c in meshes if c.get_editor_property("static_mesh").get_name().endswith("_Seat")]
    assert len(cloth) == 3
    for component in cloth:
        scale = component.get_editor_property("relative_scale3d")
        assert max(abs(v - .78) for v in (scale.x, scale.y, scale.z)) < 1.e-4, (component.get_name(), scale)
    back, = [c for c in cloth if "_Back_L_" in c.get_editor_property("static_mesh").get_name()]
    hinge = back.get_attach_parent().get_editor_property("relative_rotation")
    assert abs(hinge.pitch - 24.) < .02, hinge
    for surface in surfaces:
        possible = [c for c in meshes if c.get_editor_property("static_mesh").get_path_name() == surface["mesh"]]
        component = next((c for c in possible if matches(c.get_world_transform(), surface)), None)
        assert component and component.is_visible() and not component.get_editor_property("hidden_in_game"), surface["mesh"]
        meshes.remove(component)



def run():
    bake = "-BakeFactoryStock" in unreal.SystemLibrary.get_command_line().split()
    stock = json.loads((SAVED / "FactoryP2InitialStock.json").read_text(encoding="utf-8-sig"))
    items = [i for i in stock if i not in ("vehicle_1", "carriage")]
    assert len(items) == 13 and BENCH in items
    levels = unreal.get_editor_subsystem(unreal.LevelEditorSubsystem)
    assert levels.load_level(LEVEL)
    actors = unreal.get_editor_subsystem(unreal.EditorActorSubsystem)
    factory, = [a for a in actors.get_all_level_actors() if isinstance(a, unreal.FactoryRuntime)]
    if bake:
        factory.modify()
        assert factory.call_method("RefreshAssemblyHardware")
    inventory = actors.get_all_level_actors()
    arms = [a for a in inventory if isinstance(a, unreal.FactoryCabinArm)]
    arm_ids = [str(a.get_editor_property("item_id")) for a in arms]
    for robot in ("default_seat_robot", "default_seat_robot_right", "default_glazing_robot"):
        assert arm_ids.count(robot) == 1, arm_ids
    track = [c for c in factory.get_components_by_class(unreal.StaticMeshComponent) if c.component_has_tag("FactorySkidTrack")]
    # The four fixed guard pieces surround the actual Traverse187 CAD.
    # Count guides and verify their coverage instead of counting decorative ties.
    layout = json.loads(factory.get_editor_property("initial_layout_json"))
    pitch = layout["p2_pitch_cm"]
    assert len(track) == 4 and pitch > 0, (len(track), pitch)
    centres = {i["id"]: i["position_cm"] for i in layout["items"]}
    wheel = centres["default_assembly_wheel_left"][0]
    line, = [a for a in inventory if isinstance(a, unreal.AutonomousAssemblyLine)]
    assert abs(line.get_editor_property("door_station_offset_cm").x - 3*pitch) < .01
    for arm in arms:
        target = centres[str(arm.get_editor_property("item_id"))]
        pos = arm.get_actor_location()
        assert math.dist(target, (pos.x, pos.y)) < .02, (target, pos)
    for key, row in stock.items():
        if key in ("carriage", "vehicle_1"):
            continue
        bay = (0 if "wheel" in key else 3 if "door" in key else
               2 if "Glass" in key or "Windshield" in key else 1)
        assert abs(row["position_cm"][0] - (wheel + bay*pitch)) < pitch/2, (key, row["position_cm"])
    guides, plates, belts, uniform = [], [], [], 0
    for actor in inventory:
        if not actor.actor_has_tag("WheelTransport187") or not actor.get_attach_parent_actor():
            continue
        mesh = actor.get_component_by_class(unreal.StaticMeshComponent).get_editor_property("static_mesh")
        if not mesh:
            continue
        scale = actor.get_actor_transform().scale3d
        if mesh.get_name().startswith("0187_201_"):
            plates.append(actor)
            assert abs(scale.x - scale.z) < .0001
        elif abs(mesh.get_bounds().box_extent.x - 56) < .01:
            guides.append(actor)
            assert abs(scale.y - scale.z) < .0001
        else:
            assert max(abs(scale.x - scale.z), abs(scale.y - scale.z)) < .0001, (actor.get_name(), scale)
            uniform += 1
        belts.extend(actor.get_components_by_class(unreal.ProceduralMeshComponent))
    assert len(plates) == 1 and len(guides) == 2 and len(belts) == 2, (len(plates), len(guides), len(belts))
    for guide in guides:
        centre, extent = guide.get_actor_bounds(False, False)
        assert centre.x - extent.x < stock["vehicle_1"]["position_cm"][0] - 145.
        assert centre.x + extent.x > wheel + 3*pitch + 300. + 145.
    unreal.log("P2_TRACK_OK pitch_cm=%g uniform=%d guide_cm=%.1f" % (pitch, uniform, extent.x*2))
    by_name = {a.get_name(): a for a in inventory}
    # Move the carrier/chassis first. Some of the original visible modules are their children.
    for key in ["carriage", "vehicle_1", *items]:
        if key == BENCH:
            continue
        row = stock[key]
        owner = by_name[row["owner"]]
        scene = {c.get_name(): c for c in owner.get_components_by_class(unreal.SceneComponent)}
        place(scene[row["component"]], row, bake)
    original, = [a for a in inventory if isinstance(a, unreal.VehicleProcessModule)
                 and str(a.get_editor_property("module_id")) == "Seat_Rear"]
    folded_preview(actors, inventory, original, stock[BENCH], bake)
    if bake:
        assert levels.save_current_level()
    (SAVED / "FactoryP2EditorStockReport.json").write_text(json.dumps({
        "success": True, "saved_level": LEVEL, "baked_this_run": bake, "supplies": sorted(items),
        "folded_surfaces": len(stock[BENCH]["surfaces"]), "robot_ids": arm_ids, "fixed_track_pieces": len(track),
    }, indent=2), encoding="utf-8")
    unreal.log("FACTORY_P2_EDITOR_STOCK_OK bake=%s supplies=%d" % (bake, len(items)))


run()
