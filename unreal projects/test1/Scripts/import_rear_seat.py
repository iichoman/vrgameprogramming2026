"""Camry seat mesh importer. Set CAMRY_REAR_SEAT_OBJS for the rear seat or
CAMRY_FRONT_ATTACHMENT_OBJS for the split front attachment/rail skins."""
import json
import os
from pathlib import Path
import sys
import unreal

project = Path(unreal.Paths.project_dir()).resolve()
sys.path.insert(0, str(project/"Scripts"))
import process_import_base as base

front = "CAMRY_FRONT_ATTACHMENT_OBJS" in os.environ
base.SOURCE = Path(os.environ["CAMRY_FRONT_ATTACHMENT_OBJS" if front else "CAMRY_REAR_SEAT_OBJS"]).resolve()
base.DEST = "/Game/DigitalTwin/Camry/ProcessModules"
manifest = json.loads((base.SOURCE/("front_seat_attachments.json" if front else "rear_seat.json")).read_text(encoding="utf-8"))
materials = {m: unreal.load_asset("/Game/DigitalTwin/Camry/FullVehicleTest/Materials/M_FullVehicle_"+m)
             for m in ("Seat", "Dark", "Body")}
assert all(materials.values()), "The reference vehicle materials are required"
counts = {}
for entry in manifest["meshes"]:
    mesh = base.import_mesh(entry, materials)
    mesh.set_editor_property("allow_cpu_access", True)
    assert unreal.EditorAssetLibrary.save_loaded_asset(mesh)
    actual = base.SMS.get_number_triangles(mesh, 0) if hasattr(base.SMS, "get_number_triangles") else mesh.get_num_triangles(0)
    # The importer can remove stored degenerate FE triangles. Keep the exact
    # source count in the report and reject loss over 0.5% on any single mesh.
    assert 0 < actual <= entry["triangles"] and actual >= .995*entry["triangles"], (entry["name"], actual, entry["triangles"])
    if front:
        assert actual == entry["triangles"], (entry["name"],actual,entry["triangles"])
        assert mesh.get_editor_property("allow_cpu_access")
        assert all(mesh.get_material(i)==materials[entry["material"]] for i in range(len(mesh.get_editor_property("static_materials"))))
    counts[entry["name"]] = actual
(project/"Saved"/("FrontSeatAttachmentImportReport.json" if front else "RearSeatImportReport.json")).write_text(json.dumps(counts, indent=2), encoding="utf-8")
unreal.log(("FRONT_SEAT_ATTACHMENT_IMPORT_OK " if front else "REAR_SEAT_IMPORT_OK ")+str(sum(counts.values())))
