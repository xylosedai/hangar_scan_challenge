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
LIFT = link("https://automationdistribution.com/Ewellix-liftkit-ur-600-1100-601-vertical-axis-for-collaborative-robots-cobots/", "Automation Distribution listing")
CLAMP = link("https://www.markertek.com/product/chf-cma360/chief-i-beam-clamp-black", "Markertek listing")
COLUMN = link("https://www.fullcompass.com/prod/089673-chief-cms0810-8-10-adjustable-extension-column", "Full Compass listing")
OWN = "Our estimate (no external price)"
PRODUCT, CUSTOM, SERVICE = "Commercial product", "Custom structure", "Service"

# (type, item, make and model, quantity, unit price USD, source, notes / justification)
ITEMS = [
    (PRODUCT, "Terrestrial laser scanner", "FARO Focus Premium", 12, 52500, FARO,
     "PREMIUM. The only item that produces scored points. 2 mm 3D accuracy and 0.3 mm noise at 10 m make the 3 mm "
     "threshold reachable; the same sheet lists the Leica RTC360 base price at $85,000. Four ride rovers; eight are "
     "fixed under the roof. In tests, six roof scanners instead of eight lost 1 to 3 points of coverage."),
    (PRODUCT, "Mobile robot", "Clearpath Husky A300 (80 Ah)", 4, 29325, HUSKY,
     "PREMIUM. Carries a scanner under wings and fuselage, which the roof scanners cannot see. About 16 h runtime."),
    (PRODUCT, "Rover lift column", "Ewellix LIFTKIT-UR-600 (600 mm stroke)", 4, 13873, LIFT,
     "PREMIUM. Scanner at 0.87 m to work under low surfaces and 1.47 m elsewhere."),
    (PRODUCT, "Navigation lidar (on rovers)", "Ouster OS1-32", 4, 6525, OS1,
     "3D obstacle sensing: a 2D safety lidar would miss overhangs such as engine nacelles."),
    (PRODUCT, "Roof beam clamp", "Chief CMA360 I-beam clamp", 8, 318.40, CLAMP,
     "Rated 113 kg. Holds one column on a roof beam. The beam and flange width need a site survey."),
    (PRODUCT, "Drop column", "Chief CMS0810, 8 to 10 ft adjustable, 1.5 in NPT", 8, 256.80, COLUMN,
     "Rated 227 kg. The simulated drop is about 2.8 m."),
    (PRODUCT, "Scanner power and trigger", "FARO automation interface option and adapter", 8, 3000, OWN,
     "Allowance only: FARO publishes no price, and must confirm mains power and triggering for the Premium."),
    (CUSTOM, "Scanner plate", "Machined plate, 3/8-16 and four M5 screws, 1.5 in NPT collar", 8, 250, OWN,
     "Follows FARO's upside-down mounting guidance, with lock screws and no quick-release."),
    (CUSTOM, "Bracing wires and safety tether", "Assembled from stock rigging", 8, 250, OWN,
     "Damps column sway and catches the scanner. Sized after a site survey; not simulated."),
    (CUSTOM, "Rover brackets", "Lift adapter and lidar post", 4, 500, OWN,
     "Column bolts to the floor of the Husky's open top tray; the OS1 sits on the front rim."),
    (CUSTOM, "Checkerboard targets", "Printed flat targets on walls and structure", results["target_count"], 20, OWN,
     "Fiducials used to solve every station pose."),
    (SERVICE, "Installation", "Cabling, data network drops and lift hire", 1, 15000, OWN, "One-off."),
    (SERVICE, "Target survey and commissioning", "Total-station survey", 1, 5000, OWN, "One-off."),
    (PRODUCT, "Compute and network", "Workstation and industrial Wi-Fi (model not selected)", 1, 6000, OWN,
     "Planning and merging."),
    (PRODUCT, "Spare scanner batteries and chargers", "FARO and rover accessories", 1, 4000, OWN,
     "Charged between runs."),
]

story = [Paragraph("Hangar Scan Challenge: hardware bill of materials", styles["Title"])]
rows = [["Type", "Item", "Make and model", "Qty", "Unit USD", "Total USD", "Price source", "Notes and cost justification"]]
total, by_type = 0, {}
for kind, item, model, qty, unit, source, note in ITEMS:
    total += qty * unit
    by_type[kind] = by_type.get(kind, 0) + qty * unit
    rows.append([Paragraph(kind, small), Paragraph(item, small), Paragraph(model, small), str(qty), f"{unit:,.0f}",
                 f"{qty * unit:,.0f}", Paragraph(source, small), Paragraph(note, small)])
rows.append(["Total", "", "", "", "", f"{total:,.0f}", "", ""])
table = Table(rows, colWidths=[52, 80, 88, 22, 40, 46, 76, 332], repeatRows=1)
table.setStyle(TableStyle([
    ("GRID", (0, 0), (-1, -1), 0.4, colors.grey), ("BACKGROUND", (0, 0), (-1, 0), colors.HexColor("#dce6f0")),
    ("FONT", (0, 0), (-1, 0), "Helvetica-Bold", 7.5), ("FONT", (0, 1), (-1, -1), "Helvetica", 7.5),
    ("VALIGN", (0, 0), (-1, -1), "TOP")]))
story += [table, Spacer(1, 8), Paragraph(
    ", ".join(f"{k}: ${v:,.0f}" for k, v in by_type.items()) + ". "
    "Perception sensors: 16 of the 20 allowed (12 laser scanners, 4 lidars). Prices are public list, reseller or "
    "marketplace figures, not quotes. Items marked as our estimate have no external source.", body), PageBreak()]


def h(text):
    story.append(Paragraph(text, styles["Heading2"]))


def p(text):
    story.append(Paragraph(text, body))
    story.append(Spacer(1, 4))


story.append(Paragraph("System write-up", styles["Title"]))
h("Architecture")
p("Stop-and-scan survey with two kinds of platform: eight FARO Focus Premium scanners fixed head-down under the roof, "
  "and four Husky A300 rovers carrying the same scanner on lift columns (0.87 m or 1.47 m). The simulator "
  "(simulation/) alone holds the object mesh and the true robot poses. The pipeline (pipeline/, run_mission.py) sends "
  "motion commands and receives what hardware would report: sensor-frame points, target observations, odometry and "
  "gyro readings, plus the hangar STL and the target survey. A test checks that pipeline/ never imports the truth side.")
h("Scan strategy")
p("1. All eight roof scanners take a coarse scan at the same time; returns not explained by the hangar map are the "
  "object. 2. A sparse ring or grid of floor stations exposes undersides. 3. Greedy next-best-station planning: the "
  "observed surface is voxelised with normals; each candidate is scored by the expected newly covered surface "
  "(visibility raycast against observed voxels, point density from range and incidence) divided by travel plus scan "
  "time. A roof scanner has one viewpoint and takes a detailed scan if it still adds enough. Rovers move to the best "
  "next spot. The run stops when no station would add at least 0.25 % of the observed surface.")
h("Which parts are commercial and which are custom")
p("Everything that moves or senses is a catalogue product: the rover, its lift, the lidars and the scanners. Custom "
  "parts are passive: the scanner plate, the bracing, the rover brackets and the targets. Nothing moves overhead.")
p("We removed an earlier design with two bridge cranes and a 16.7 m telescoping column. The column is a lifting "
  "mechanism rather than a structure and we found no product for it; the bridges needed a span of about 67 m, over "
  "twice the 30 m Konecranes publishes for its CXT crane; and a second runway hung from the roof would cross the "
  "path of the hangar's existing crane.")
h("Feasibility of the roof mounts")
p("Scanner optical centres are at 24.5 m, above the existing crane (girders to 22.69 m, trolley to 23.39 m). The roof "
  "above each point is at 27.5 m, so the column is about 2.8 m long, inside the product's 8 to 10 ft range; the "
  "mission stops if it is not. The scanner weighs 4.4 kg against a 113 kg clamp rating and a 227 kg column rating. "
  "The hangar model gives the roof surface only: the steel at each point, column sway and bracing need a structural "
  "engineer. FARO permits upside-down use on a rigid, vibration-free mount; its dust and water rating then does not "
  "apply.")
h("Position estimation")
p("No simulator ground truth is used. At every stop the scanner measures checkerboard targets (surveyed with 0.5 mm "
  "error) and a range-weighted least-squares rigid fit with outlier rejection gives the 6-DoF pose. A station with too "
  "few or nearly collinear targets is discarded. While driving, each rover starts from a surveyed home dock, "
  "integrates wheel odometry and a gyro (modelled with slip, bias and noise) and corrects x, y and heading by fitting "
  "OS1 sweeps to the hangar mesh; returns from the object do not lie on the mesh and are rejected. The lidar mount has "
  "a modelled 10 mm / 0.15 degree calibration error. This driving estimate is used to steer only, never for stitching. "
  "Roof scanners are placed within a few centimetres of plan in the simulator; their true pose is solved from targets.")
h("Registration and merging")
p("All platforms register to the same surveyed target frame, so no cloud-to-cloud ICP is needed. Returns are "
  "transformed with the estimated pose and merged one measured point per 4 mm voxel, preferring the point taken from "
  "the shortest range. Points are never moved, averaged or generated. Tiles stream to disk, so memory stays bounded.")
h("Motion, collisions, time and energy")
p("Every actuator follows a trapezoidal profile. Rover: 1.0 m/s (rated 2.0), 0.5 m/s2, turning on the spot at "
  "0.8 rad/s, 1.0 rad/s2. Lift: 0.04 m/s (rated 0.08), 0.04 m/s2. Speeds below ratings and the accelerations are our assumptions.")
p("Rovers drive with the lift lowered and raise it only where the sensed map shows headroom. They plan with Dijkstra "
  "search on a 0.25 m grid built from the hangar mesh and sensed points, shorten the route to straight legs, and replan "
  "when the lidar finds an obstruction. Each robot reserves its upcoming path so others plan around it.")
p("The simulator checks each rover part (chassis, lift column, lidar, scanner) against the true object and hangar "
  "meshes along every move, including lift raising and turns, rovers against each other over the whole timeline, and "
  "each roof mount (scanner, column, clamp) against the object and hangar. Any contact is logged with its time and "
  "parts and marked in the replay.")
p("Mission time is the finish time of the last platform. Roof scanners run on mains. Each rover's battery use and "
  "recharge time are reported: scanner pack about 4 h run, 4 h charge (the charge time is our assumption; we found no "
  "published figure), Husky 80 Ah about 16 h run, 8 h charge on the standard charger. No mission needs a charge or "
  "battery swap midway.")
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
p("Simulation only. Not modelled: scanners or lidars blocked by other robots or mounts, column sway, the existing "
  "crane at other positions, mixed-pixel noise at edges, reflective or dark surfaces, and target damage or dirt. The "
  "main open risks are the roof steel at the mounting points, column stiffness, and FARO's confirmation of remote "
  "power and triggering (FARO has discontinued its older scanner SDK).")
h("Models in the 3D replay")
p("Husky A300, Ouster OS1 and Ewellix lift links are the manufacturers' or Clearpath's published meshes (BSD-3-Clause). "
  "No public CAD model was found for the FARO Focus: it is modelled from its datasheet dimensions with a fixed foot, a "
  "turning head and a spinning mirror. The column is drawn from its published pipe size, the clamp approximately (no "
  "dimension drawing was found), and the plate and brackets are our designs. The collision check uses simple envelopes "
  "around the same parts.")

SimpleDocTemplate(str(ROOT / "docs/BOM_and_writeup.pdf"), pagesize=landscape(letter), leftMargin=28,
                  rightMargin=28, topMargin=28, bottomMargin=28).build(story)
print("total", total)
