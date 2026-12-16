"""Web interface: upload an object STL, run the mission, download the results.

Runs continue in the background if the browser tab is closed; come back with the
run ID to download the results.
"""

import html
import json
import shutil
import subprocess
import sys
import threading
import time
import uuid
from pathlib import Path

import gradio as gr

ROOT = Path(__file__).resolve().parent
RUNS = ROOT / "app_runs"
RUNS.mkdir(exist_ok=True)
gr.set_static_paths(paths=[RUNS])
KEEP_RUNS = 3              # a full-quality point cloud is several GB
ONE_AT_A_TIME = threading.Lock()
QUALITY = {
    "Full (scoring quality)": ["--voxel", "0.002", "--max-stations", "80"],
    "Quick preview": ["--voxel", "0.010", "--max-stations", "24"],
}


def worker(out, command):
    with open(out / "live.log", "a") as log, ONE_AT_A_TIME:
        log.write("Starting mission\n")
        log.flush()
        code = subprocess.call(command, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT)
    (out / "exit_code").write_text(str(code))


def prune():
    finished = sorted((d for d in RUNS.iterdir() if (d / "exit_code").exists()), key=lambda d: d.stat().st_mtime)
    for old in finished[:-KEEP_RUNS]:
        shutil.rmtree(old, ignore_errors=True)


def viewer(replay_path):
    """The replay page inline. Gradio will not serve HTML files directly, so it goes in an iframe."""
    text = html.escape(Path(replay_path).read_text(), quote=True)
    return (f'<iframe srcdoc="{text}" sandbox="allow-scripts" title="3D replay" '
            'style="width:100%;height:680px;border:0;border-radius:8px"></iframe>')


def results(run_id):
    run_id = (run_id or "").strip()
    out = RUNS / run_id
    if not run_id.isalnum() or not out.is_dir():
        return None, None, None, "No run with that ID.", ""
    log = ((out / "live.log").read_text() if (out / "live.log").exists() else "") or "Waiting for an earlier run to finish"
    tail = "\n".join(log.splitlines()[-18:])
    if not (out / "exit_code").exists():
        return None, None, None, tail, gr.skip()
    if (out / "exit_code").read_text() != "0":
        return None, None, None, "Run failed:\n" + tail, ""
    report = json.loads((out / "run_report.json").read_text())
    tail += (f"\nCollisions: {len(report['collisions'])}. "
             f"Simulated mission time: {report['total_mission_time_min']} min.")
    return (str(out / "scan.ply"), str(out / "run_report.json"), str(out / "replay.html"), tail,
            viewer(out / "replay.html"))


def start(object_file, seed, quality):
    if not object_file or Path(object_file).suffix.lower() != ".stl":
        raise gr.Error("Upload an object STL first.")
    prune()
    run_id = uuid.uuid4().hex[:12]
    out = RUNS / run_id
    out.mkdir()
    shutil.copy(object_file, out / "object.stl")
    command = [sys.executable, "-u", str(ROOT / "run_mission.py"), "--object", str(out / "object.stl"),
               "--output", str(out / "scan.ply"), "--seed", str(int(seed)), *QUALITY[quality]]
    threading.Thread(target=worker, args=(out, command), daemon=True).start()
    while True:
        finished = (out / "exit_code").exists()
        yield (run_id, *results(run_id))
        if finished:
            return
        time.sleep(3)


with gr.Blocks(title="Hangar Scan Challenge") as demo:
    gr.Markdown(
        "# Autonomous hangar scanning\n"
        "Upload an object STL. The simulator places it in the hangar; the system then has to find it with its "
        "sensors, scan it and return one stitched point cloud.\n\n"
        "A full run takes tens of minutes and produces a large file. **Note the run ID**: the run continues if "
        "you close the tab. The 3D replay of the mission appears below the files when the run finishes.")
    with gr.Row():
        stl = gr.File(label="Object STL", file_types=[".stl"], type="filepath")
        with gr.Column():
            seed = gr.Number(label="Placement seed", value=42, precision=0)
            quality = gr.Radio(list(QUALITY), value="Full (scoring quality)", label="Quality")
            button = gr.Button("Run mission", variant="primary")
    with gr.Row():
        run_id = gr.Textbox(label="Run ID")
        check = gr.Button("Get results for this run ID")
    log = gr.Textbox(label="Live log", lines=19)
    with gr.Row():
        ply = gr.File(label="Stitched point cloud (PLY)")
        report = gr.File(label="Run report")
        replay = gr.File(label="3D replay (download)")
    view = gr.HTML()
    button.click(start, [stl, seed, quality], [run_id, ply, report, replay, log, view], concurrency_limit=None)
    check.click(results, run_id, [ply, report, replay, log, view])


if __name__ == "__main__":
    demo.queue().launch(server_name="0.0.0.0")
