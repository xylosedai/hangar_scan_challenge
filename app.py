import subprocess
import sys
import uuid
from pathlib import Path

import gradio as gr


PROJECT_DIR = Path(__file__).resolve().parent
HANGAR_PATH = PROJECT_DIR / "assets" / "Hangar_model.stl"
CONFIG_PATH = PROJECT_DIR / "config" / "sensors.yaml"
RUNS_DIR = PROJECT_DIR / "app_runs"

RUNS_DIR.mkdir(exist_ok=True)


def run_simulation(object_file, seed, layout, mobile_sensor):
    if not object_file:
        raise gr.Error("Upload an object STL first.")

    object_path = Path(object_file)

    if not object_path.is_file():
        raise gr.Error("The uploaded STL file could not be found.")

    if object_path.suffix.lower() != ".stl":
        raise gr.Error("Please upload an STL file.")

    if not HANGAR_PATH.is_file():
        raise gr.Error("The hangar STL is missing from the assets directory.")

    run_dir = RUNS_DIR / str(uuid.uuid4())
    output_dir = run_dir / "output"
    output_dir.mkdir(parents=True)

    ply_path = output_dir / "scan.ply"
    report_path = output_dir / "run_report.json"

    command = [
        sys.executable,
        str(PROJECT_DIR / "main.py"),
        "--hangar", str(HANGAR_PATH),
        "--object", str(object_path.resolve()),
        "--config", str(CONFIG_PATH),
        "--output", str(ply_path),
        "--seed", str(int(seed)),
        "--layout", layout,
        "--mobile-sensor", mobile_sensor,
    ]

    try:
        result = subprocess.run(
            command,
            cwd=run_dir,
            capture_output=True,
            text=True,
            timeout=600,
        )
    except subprocess.TimeoutExpired:
        raise gr.Error("Simulation exceeded the 10-minute time limit.")

    if result.returncode != 0:
        error = (result.stderr or result.stdout)[-5000:]
        raise gr.Error(f"Simulation failed:\n{error}")

    if not ply_path.is_file() or not report_path.is_file():
        raise gr.Error("Simulation finished but expected output files are missing.")

    log = result.stdout[-5000:]

    return str(ply_path), str(report_path), log


with gr.Blocks(title="Hangar Scan Challenge") as demo:
    gr.Markdown(
        """
        # Autonomous Hangar Scanning
        Upload an object STL to simulate autonomous LiDAR scanning
        and download the reconstructed point cloud.
        """
    )

    object_input = gr.File(
        label="Object STL",
        file_types=[".stl"],
        type="filepath",
    )

    with gr.Row():
        seed_input = gr.Number(
            label="Random seed",
            value=42,
            precision=0,
        )

        layout_input = gr.Radio(
            choices=["corners", "midpoints"],
            value="corners",
            label="Fixed sensor layout",
        )

        mobile_input = gr.Radio(
            choices=["none", "viewpoint", "rail"],
            value="none",
            label="Mobile sensor strategy",
        )

    run_button = gr.Button("Run simulation", variant="primary")

    ply_output = gr.File(label="Download reconstructed point cloud (PLY)")
    report_output = gr.File(label="Download run report (JSON)")
    log_output = gr.Textbox(label="Simulation log", lines=12)

    run_button.click(
        fn=run_simulation,
        inputs=[
            object_input,
            seed_input,
            layout_input,
            mobile_input,
        ],
        outputs=[
            ply_output,
            report_output,
            log_output,
        ],
    )


if __name__ == "__main__":
    demo.launch()
