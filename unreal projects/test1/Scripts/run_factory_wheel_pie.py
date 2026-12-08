"""Run the native wheel station through Play and end PIE before closing the editor."""
import time
from pathlib import Path

import unreal


levels = unreal.get_editor_subsystem(unreal.LevelEditorSubsystem)
world = unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem).get_editor_world()
name = "FactoryP2WheelsPIE.json" if world.get_name() == "factory_p2" else "FactoryWheelsPIE.json"
report = Path(unreal.Paths.convert_relative_path_to_full(unreal.Paths.project_saved_dir())) / name
started = time.time_ns()
phase = "start"
next_check = 0.0


def tick(_delta):
    global phase, next_check
    now = time.monotonic()
    if now < next_check:
        return
    next_check = now + 0.25
    if phase == "start":
        levels.editor_request_begin_play()
        phase = "running"
    elif phase == "running" and report.is_file() and report.stat().st_mtime_ns >= started:
        levels.editor_request_end_play()
        phase = "ending"
    elif phase == "ending" and not levels.is_in_play_in_editor():
        unreal.unregister_slate_post_tick_callback(handle)
        unreal.EditorPythonScripting.set_keep_python_script_alive(False)


unreal.EditorPythonScripting.set_keep_python_script_alive(True)
handle = unreal.register_slate_post_tick_callback(tick)
