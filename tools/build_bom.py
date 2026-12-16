"""Generate docs/BOM_and_writeup.pdf (needs reportlab). Results come from docs/results.json."""

import json
from pathlib import Path

from reportlab.lib import colors
from reportlab.lib.pagesizes import landscape, letter
from reportlab.lib.styles import getSampleStyleSheet
from reportlab.platypus import PageBreak, Paragraph, SimpleDocTemplate, Spacer, Table, TableStyle

ROOT = Path(__file__).resolve().parents[1]
results = json.loads((ROOT / "docs/results.json").read_text())
styles = getSampleStyleSheet()
body, small = styles["BodyText"], styles["BodyText"].clone("small", fontSize=7.5, leading=9)
link = lambda url, text: f'<link href="{url}" color="blue">{text}</link>'

FARO = link("https://content.dicarlotech.com/hubfs/2025%20Leica%20RTC%20vs%20FARO%20Core%20100%20Premium%20200.pdf", "DiCarlo comparison sheet")
HUSKY = link("https://www.roboticscenter.ai/store/product/clearpath-robotics-clearpath-husky-a300", "roboticscenter.ai listing")
OS1 = link("https://www.ebay.com/itm/406943935536", "eBay listing, new, $6,525")
CRANE = link("https://www.mazzellacompanies.com/learning-center/what-is-the-cost-of-an-overhead-crane/", "Mazzella crane cost guide ($40k-100k)")
LIFT = link("https://automationdistribution.com/Ewellix-liftkit-ur-600-1100-601-vertical-axis-for-collaborative-robots-cobots/", "Automation Distribution listing")
OWN = "Tentative engineering estimate (structure)"

# (item, make and model, quantity, unit price USD, source, notes / justification)
ITEMS = [
    ("Terrestrial laser scanner", "FARO Focus Premium", 6, 52500, FARO,
     "PREMIUM. The only item that produces scored points. 2 mm 3D accuracy and 0.3 mm noise at 10 m make the 3 mm "
     "threshold reachable; the same sheet lists the Leica RTC360 base price at $85,000, so six FARO units save about "
     "$195k. Four ride rovers and two hang from the cranes so stations run in parallel."),
    ("Mobile robot", "Clearpath Husky A300 (80 Ah)", 4, 29325, HUSKY,
     "PREMIUM. Carries a scanner under wings and fuselage, where the cranes cannot see. Commercial base with about "
     "16 h runtime, so no charging stop is needed. Fewer rovers would save money but lengthen the mission."),
    ("Rover lift column", "Ewellix LIFTKIT-UR-600 (600 mm stroke)", 4, 13873, LIFT,
     "PREMIUM. Scanner at 0.85 m to work under low surfaces and 1.45 m elsewhere. In our 4.6 m table-like test "
     "structure, a fixed-height mast scored 62 % coverage and the lift scored over 90 %."),
    ("Navigation lidar (on rovers)", "Ouster OS1-32", 4, 6525, OS1,
     "3D obstacle sensing: a 2D safety lidar would miss overhangs such as engine nacelles."),
    ("Discovery lidar (fixed, corners)", "Ouster OS1-32", 4, 6525, OS1,
     "Instant first look at the floor; the crane scanners add a fine sweep for small parts."),
    ("Bridge crane (underslung, below existing crane)", "Konecranes or Demag single-girder, about 67 m span", 2, 100000, CRANE,
     "PREMIUM. Reaches upper surfaces without anything driving next to them. Price taken at the top of the guide's "
     "range because the span is unusually long; a vendor quote is required."),
    ("Crane runway rails and supports", "Fabricated steel, two 77 m rails", 1, 60000, OWN, "Carries both bridges."),
    ("Telescopic mast and trolley drive", "Custom, 16.7 m stroke", 2, 30000, OWN, "Lowers an inverted scanner."),
    ("Rover brackets", "Lift and lidar mounting brackets", 4, 500, OWN, "Column base sits 0.15 m above the floor."),
    ("Checkerboard targets", "Printed flat targets on walls and structure", results["target_count"], 20, OWN,
     "Fiducials used to solve every station pose."),
    ("Target survey and commissioning", "Total-station survey service", 1, 5000, OWN, "One-off."),
    ("Compute and network", "Workstation plus industrial Wi-Fi", 1, 6000, OWN, "Planning and merging."),
    ("Spare scanner batteries and chargers", "FARO and rover accessories", 1, 4000, OWN, "Hot swap, about 4 h per pack."),
]

story = [Paragraph("Hangar Scan Challenge: hardware bill of materials", styles["Title"])]
rows = [["Item", "Make and model", "Qty", "Unit USD", "Total USD", "Price source", "Notes and cost justification"]]
total = 0
for item, model, qty, unit, source, note in ITEMS:
    total += qty * unit
    rows.append([Paragraph(item, small), Paragraph(model, small), str(qty), f"{unit:,}", f"{qty * unit:,}",
                 Paragraph(source, small), Paragraph(note, small)])
rows.append(["Total", "", "", "", f"{total:,}", "", ""])
table = Table(rows, colWidths=[92, 92, 24, 44, 48, 86, 340], repeatRows=1)
table.setStyle(TableStyle([
    ("GRID", (0, 0), (-1, -1), 0.4, colors.grey), ("BACKGROUND", (0, 0), (-1, 0), colors.HexColor("#dce6f0")),
    ("FONT", (0, 0), (-1, 0), "Helvetica-Bold", 7.5), ("FONT", (0, 1), (-1, -1), "Helvetica", 7.5),
    ("VALIGN", (0, 0), (-1, -1), "TOP")]))
story += [table, Spacer(1, 8), Paragraph(
    "Perception sensors: 14 of the 20 allowed (6 laser scanners, 8 lidars). Prices are public list, reseller or "
    "marketplace figures, not quotes. Items marked as tentative estimates have no external source.", body), PageBreak()]


def h(text):
    story.append(Paragraph(text, styles["Heading2"]))


def p(text):
    story.append(Paragraph(text, body))
    story.append(Spacer(1, 4))


story.append(Paragraph("System write-up", styles["Title"]))
h("Architecture")
p("Stop-and-scan survey with three kinds of platform: four fixed Ouster OS1-32 lidars for a first look, four Husky "
  "A300 rovers carrying FARO Focus Premium scanners on lift columns (0.85 m or 1.45 m), and two underslung bridge cranes that lower an inverted "
  "FARO from 17.7 m to as low as 1 m. The bridges run at 18.6 m, below the hangar's existing crane. The simulator "
  "(simulation/) alone holds the object mesh. The pipeline (pipeline/, run_mission.py) receives sensor-frame points, "
  "target observations, the hangar STL and the target survey.")
h("Scan strategy")
p("1. Fixed lidars and four coarse crane scans; returns not explained by the hangar map are the object. "
  "2. A sparse ring or grid of floor stations exposes undersides. 3. Greedy next-best-station planning: the observed "
  "surface is voxelised with normals; each candidate is scored by the expected newly covered surface (visibility "
  "raycast against observed voxels, point density from range and incidence) divided by travel plus scan time. The "
  "scanner resolution is chosen per station for about 4.5 mm spacing, and the azimuth window is limited to the sector "
  "holding the object. The run stops when no station would add at least 0.25 % of the observed surface.")
h("Position estimation")
p("No simulator ground truth is used. At every stop the scanner measures checkerboard targets (surveyed with 0.5 mm "
  "error) and a range-weighted least-squares rigid fit with outlier rejection gives the 6-DoF pose. A station with too "
  "few or nearly collinear targets is discarded. Rovers drive on odometry and their own lidar; that coarse estimate is "
  "never used for stitching.")
h("Registration and merging")
p("All platforms register to the same surveyed target frame, so no cloud-to-cloud ICP is needed. Returns are "
  "transformed with the estimated pose and merged by keeping the first measured point in each 4 mm voxel. Points are "
  "never averaged or generated. Tiles stream to disk, so memory stays bounded.")
h("Motion, collisions, time and energy")
p("Rovers drive with the lift lowered and raise it only where the sensed map shows headroom. They plan with Dijkstra search on a 0.25 m grid built from the hangar mesh and sensed points, replanning when the "
  "lidar finds an obstruction. Crane trolleys travel with the mast retracted and descend only over columns whose "
  "observed height leaves clearance. Each robot reserves its upcoming path so others plan around it. Robot surfaces "
  "are checked against the true object and hangar meshes along every move, and robots against each other over the "
  "whole timeline; contacts are logged and shown in the replay. Mission time sums drive, crane and scan times per platform. "
  "Battery use is reported per platform (scanner about 4 h per pack, rover about 16 h).")
h("Sensor models")
p("FARO: published ranging noise inflated 1.5 times, +/-1 mm range bias per station, 19 arcsec angular noise, 60 degree "
  "blind cone, 82 degree incidence limit, 1 million points/s (half the published maximum). Lidars: 2 cm range noise. "
  "Full values and datasheet links are in config/system.yaml.")
h("Results (offline evaluator, 200,000 surface samples)")
rows = [["Test object", "3 mm coverage", "RMS error", "Stations", "Mission time", "Collisions"]]
for r in results["runs"]:
    rows.append([r["name"], f'{r["coverage"]:.1f} %', f'{r["rms"]:.2f} mm', str(r["stations"]),
                 f'{r["minutes"]:.1f} min', str(r["collisions"])])
t = Table(rows, colWidths=[260, 80, 70, 55, 80, 60], repeatRows=1)
t.setStyle(TableStyle([("GRID", (0, 0), (-1, -1), 0.4, colors.grey), ("FONT", (0, 0), (-1, 0), "Helvetica-Bold", 8),
                       ("FONT", (0, 1), (-1, -1), "Helvetica", 8)]))
story.append(t)
p("Faces resting on the floor cannot be seen and count against coverage.")
h("Limitations")
p("Simulation only. Not modelled: scanners blocked by other robots, mast sway and crane deflection during a scan, "
  "mixed-pixel noise at edges, reflective or dark surfaces, and target damage or dirt. The long-span bridges and long "
  "mast are the highest engineering risk. The lift column and FARO body in the replay are built from datasheet dimensions "
  "because no public CAD model was available. The through-chassis lift bracket on the Husky needs mechanical design.")

SimpleDocTemplate(str(ROOT / "docs/BOM_and_writeup.pdf"), pagesize=landscape(letter), leftMargin=28,
                  rightMargin=28, topMargin=28, bottomMargin=28).build(story)
print("total", total)
