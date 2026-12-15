"""Web interface: upload an object STL, run the mission, download the results."""

import json
import subprocess
import sys
import uuid
from pathlib import Path

import gradio as gr

ROOT = Path(__file__).resolve().parent
RUNS = ROOT / "app_runs"
QUALITY = {
    "Full (scoring quality)": ["--voxel", "0.004", "--max-stations", "80"],
    "Quick preview": ["--voxel", "0.010", "--max-stations", "24"],
}


def run(object_file, seed, quality):
    if not object_file or Path(object_file).suffix.lower() != ".stl":
        raise gr.Error("Upload an object STL first.")
    out = RUNS / uuid.uuid4().hex
    out.mkdir(parents=True)
    command = [sys.executable, "-u", str(ROOT / "run_mission.py"), "--object", str(Path(object_file).resolve()),
               "--output", str(out / "scan.ply"), "--seed", str(int(seed)), *QUALITY[quality]]
    lines = []
    process = subprocess.Popen(command, cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    try:
        for line in process.stdout:
            lines.append(line.rstrip())
            yield None, None, None, "\n".join(lines[-18:])
        process.wait()
    finally:
        if process.poll() is None:
            process.kill()
    if process.returncode != 0:
        raise gr.Error("Run failed:\n" + "\n".join(lines[-8:]))
    report = json.loads((out / "run_report.json").read_text())
    lines.append(f"Collisions: {len(report['collisions'])}. Simulated mission time: {report['total_mission_time_min']} min.")
    yield str(out / "scan.ply"), str(out / "run_report.json"), str(out / "replay.html"), "\n".join(lines[-18:])


with gr.Blocks(title="Hangar Scan Challenge") as demo:
    gr.Markdown(
        "# Autonomous hangar scanning\n"
        "Upload an object STL. The simulator places it in the hangar, and the system has to find it "
        "with its sensors, scan it and return one stitched point cloud.\n\n"
        "A full run takes a long time (tens of minutes) and produces a large file. "
        "Keep this tab open. Download `replay.html` and open it in a browser to watch the mission in 3D.")
    with gr.Row():
        stl = gr.File(label="Object STL", file_types=[".stl"], type="filepath")
        with gr.Column():
            seed = gr.Number(label="Placement seed", value=42, precision=0)
            quality = gr.Radio(list(QUALITY), value="Full (scoring quality)", label="Quality")
            button = gr.Button("Run mission", variant="primary")
    log = gr.Textbox(label="Live log", lines=18)
    with gr.Row():
        ply = gr.File(label="Stitched point cloud (PLY)")
        report = gr.File(label="Run report")
        replay = gr.File(label="3D replay")
    button.click(run, [stl, seed, quality], [ply, report, replay, log], concurrency_limit=1)


if __name__ == "__main__":
    demo.queue().launch(server_name="0.0.0.0")
