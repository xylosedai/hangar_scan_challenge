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
MAST = link("https://p7f.vogel.de/wcms/5e/c5/5ec5095917ad8/telescopic-mast-201904-de.pdf", "SERAPID TeleMast sheet (specs only)")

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
     "PREMIUM. Scanner at 0.87 m to work under low surfaces and 1.47 m elsewhere. In our 4.6 m table-like test "
     "structure, a fixed-height mast scored 62 % coverage and the lift scored over 90 %."),
    ("Navigation lidar (on rovers)", "Ouster OS1-32", 4, 6525, OS1,
     "3D obstacle sensing: a 2D safety lidar would miss overhangs such as engine nacelles."),
    ("Discovery lidar (fixed, corners)", "Ouster OS1-32", 4, 6525, OS1,
     "Instant first look at the floor; the crane scanners add a fine sweep for small parts."),
    ("Bridge crane (underslung, below existing crane)", "Konecranes or Demag single-girder, about 67 m span", 2, 100000, CRANE,
     "PREMIUM. Reaches upper surfaces without anything driving next to them. Price taken at the top of the guide's "
     "range because the span is unusually long; a vendor quote is required."),
    ("Crane runway rails and hangers", "Fabricated steel, two 77 m rails", 1, 60000, OWN, "Hung from the roof structure; carries both bridges."),
    ("Rigid-chain column and trolley drive", "Custom, 16.7 m stroke", 2, 30000, OWN,
     "Lowers an inverted scanner; the chain stores in a magazine on the trolley. Not a catalogue item: the closest "
     "published telescopic mast (" + MAST + ") strokes 9 m from a 3 m retracted height, so this needs vendor engineering."),
    ("Rover brackets", "Lift adapter and lidar post", 4, 500, OWN,
     "Column bolts to the floor of the Husky's open top tray; a 75 mm adapter carries the scanner; the OS1 sits on the front rim."),
    ("Fixed lidar wall brackets", "0.4 m steel arm and plate", 4, 100, OWN, "Holds each corner lidar off the wall at 17 m."),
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
  "A300 rovers carrying FARO Focus Premium scanners on lift columns (0.87 m or 1.47 m), and two underslung bridge cranes that lower an inverted "
  "FARO from 17.7 m to as low as 1 m. The bridges run at 18.6 m, below the hangar's existing crane. The simulator "
  "(simulation/) alone holds the object mesh and the true robot poses. The pipeline (pipeline/, run_mission.py) sends "
  "motion commands and receives what hardware would report: sensor-frame points, target observations, odometry and "
  "gyro readings, plus the hangar STL and the target survey. A test checks that pipeline/ never imports the truth side.")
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
  "few or nearly collinear targets is discarded. While driving, each rover starts from a surveyed home dock, "
  "integrates wheel odometry and a gyro (modelled with slip, bias and noise) and corrects x, y and heading by fitting "
  "OS1 sweeps to the hangar mesh; returns from the object do not lie on the mesh and are rejected. The lidar mount has "
  "a modelled 10 mm / 0.15 degree calibration error. This driving estimate is used to steer only, never for stitching. "
  "Cranes use absolute encoders, with a modelled 20 mm error at each stop.")
h("Registration and merging")
p("All platforms register to the same surveyed target frame, so no cloud-to-cloud ICP is needed. Returns are "
  "transformed with the estimated pose and merged by keeping the first measured point in each 4 mm voxel. Points are "
  "never averaged or generated. Tiles stream to disk, so memory stays bounded.")
h("Motion, collisions, time and energy")
p("Every actuator follows a trapezoidal profile. Rover: 1.0 m/s (rated 2.0), 0.5 m/s2, turning on the spot at "
  "0.8 rad/s, 1.0 rad/s2. Lift: 0.04 m/s (rated 0.08), 0.04 m/s2. Crane bridge and trolley: 0.5 m/s, 0.1 m/s2. Crane "
  "column: 0.25 m/s, 0.05 m/s2. Speeds below ratings and the accelerations are our assumptions.")
p("Rovers drive with the lift lowered and raise it only where the sensed map shows headroom. They plan with Dijkstra "
  "search on a 0.25 m grid built from the hangar mesh and sensed points, shorten the route to straight legs, and replan "
  "when the lidar finds an obstruction. Crane trolleys travel with the column retracted and descend only over spots "
  "whose observed height leaves clearance. Each robot reserves its upcoming path so others plan around it.")
p("The simulator checks each named part (chassis, lift column, lidar, scanner, girder, end trucks, trolley, column) "
  "against the true object and hangar meshes along every move, including lift raising and turns, and robots against "
  "each other over the whole timeline. Any contact is logged with its time and parts and marked in the replay. "
  "No planned contact with the object is used; the only intended contacts are rover wheels on the floor, crane wheels "
  "on the runway and wall brackets on the walls.")
p("Mission time is the finish time of the last platform. Battery use is reported per platform (scanner about 4 h per "
  "pack, rover about 16 h).")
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
p("Simulation only. Not modelled: scanners or lidars blocked by other robots, column sway and crane deflection during a scan, "
  "mixed-pixel noise at edges, reflective or dark surfaces, and target damage or dirt. The long-span bridges, the "
  "16.7 m rigid-chain column and the load on the roof structure are the highest engineering risks and have not been "
  "verified by a vendor.")
h("Models in the 3D replay")
p("Husky A300, Ouster OS1 and Ewellix lift links are the manufacturers' or Clearpath's published meshes (BSD-3-Clause). "
  "No public CAD model was found for the FARO Focus: it is modelled from its datasheet dimensions with a fixed foot, a "
  "turning head and a spinning mirror. Cranes, runway and brackets are custom equipment modelled by us, with moving "
  "bridge, trolley, column and wheels. The collision check uses simpler envelopes around the same parts.")

SimpleDocTemplate(str(ROOT / "docs/BOM_and_writeup.pdf"), pagesize=landscape(letter), leftMargin=28,
                  rightMargin=28, topMargin=28, bottomMargin=28).build(story)
print("total", total)
