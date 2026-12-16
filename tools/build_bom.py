"""Generate docs/BOM_and_writeup.pdf in the layout of GMR's sample BOM (needs reportlab). Results come from docs/results.json."""

import json
from pathlib import Path

from reportlab.lib import colors
from reportlab.lib.pagesizes import landscape, letter
from reportlab.lib.styles import ParagraphStyle
from reportlab.platypus import PageBreak, Paragraph, SimpleDocTemplate, Spacer, Table, TableStyle

ROOT = Path(__file__).resolve().parents[1]
results = json.loads((ROOT / "docs/results.json").read_text())
DATE = "2026-12-16"

INK, GREY, RULE = colors.HexColor("#1f1f1f"), colors.HexColor("#6b6b6b"), colors.HexColor("#d4d2cc")
GOLD, BAND = colors.HexColor("#9a6b0f"), colors.HexColor("#f4e8c6")


def style(name, size, color=INK, bold=False, **extra):
    extra.setdefault("leading", size * 1.25)
    return ParagraphStyle(name, fontName="Helvetica-Bold" if bold else "Helvetica", fontSize=size,
                          textColor=color, **extra)


H1 = style("h1", 17, bold=True, spaceAfter=6)
TITLE = style("title", 19, bold=True, spaceAfter=4)
H2 = style("h2", 10, bold=True, spaceBefore=8, spaceAfter=3)
body = style("body", 8.5, leading=12)
intro = style("intro", 8.5, GREY, leading=12)
cell, muted = style("cell", 7.5), style("muted", 7, GREY)
note = style("note", 6.5, GREY, leading=8.2)
num = style("num", 7.5, alignment=2)
head_style = style("head", 6.5, GREY, bold=True)
section = style("section", 7.5, GOLD, bold=True)
stat_label, stat_value = style("sl", 7, GREY), style("sv", 13, bold=True)

link = lambda url, text: f'<link href="{url}" color="#9a6b0f">{text}</link>'
FARO = link("https://content.dicarlotech.com/hubfs/2025%20Leica%20RTC%20vs%20FARO%20Core%20100%20Premium%20200.pdf", "dicarlotech.com")
HUSKY = link("https://www.roboticscenter.ai/store/product/clearpath-robotics-clearpath-husky-a300", "roboticscenter.ai")
OS1 = link("https://www.ebay.com/itm/406943935536", "ebay.com")
LIFT = link("https://automationdistribution.com/Ewellix-liftkit-ur-600-1100-601-vertical-axis-for-collaborative-robots-cobots/", "automationdistribution.com")
CLAMP = link("https://www.markertek.com/product/chf-cma360/chief-i-beam-clamp-black", "markertek.com")
COLUMN = link("https://www.fullcompass.com/prod/089673-chief-cms0810-8-10-adjustable-extension-column", "fullcompass.com")
OWN = "estimate, see note"
NO_PRICE = ("estimate", "quote required")


def pm15(price):
    return round(price * 0.85), round(price * 1.15)


# (item, make, model, quantity, unit price, (low, high) unit price, basis, source, note)
SECTIONS = [
    ("Ground system", [
        ("Mobile robot", "Clearpath", "Husky A300, 80 Ah battery", 4, 29325, pm15(29325), "distributor", HUSKY,
         "<b>Justification:</b> The roof scanners cannot see bellies or lower wing surfaces, so a scanner has to drive "
         "there. The Husky carries the lift, scanner and lidar, and runs about 16 h on one charge. Four work in parallel, "
         "which shortens the mission."),
        ("Rover scanner", "FARO", "Focus Premium", 4, 52500, pm15(52500), "distributor", FARO,
         "<b>Justification:</b> 2 mm 3D accuracy and 0.3 mm ranging noise at 10 m make the 3 mm threshold reachable. "
         "The same sheet lists the Leica RTC360 base price at $85,000."),
        ("Rover lift column", "Ewellix", "LIFTKIT-UR-600, 600 mm stroke", 4, 13873, pm15(13873), "distributor", LIFT,
         "<b>Justification:</b> Holds the scanner at 0.87 m under low surfaces and at 1.47 m elsewhere. In an earlier "
         "test on our 4.6 m table-like structure, a fixed-height mast covered 62 % and the lift over 90 %."),
        ("Navigation lidar", "Ouster", "OS1-32", 4, 6525, pm15(6525), "marketplace", OS1,
         "A 3D lidar sees overhangs such as engine nacelles, which a 2D safety lidar misses."),
        ("Rover brackets", "Custom fabrication", "Lift adapter and lidar post", 4, 500, (300, 900), "estimate", OWN,
         "The column bolts to the floor of the Husky's open top tray; the OS1 sits on the front rim."),
        ("Lift power converter", "Various", "24 V, 10 A DC-DC, not yet selected", 4, 150, (80, 300), "estimate", OWN,
         "The lift can draw 10 A at 24 V, more than the Husky's 5 A 24 V outlet, so it is fed from the "
         "battery-voltage output."),
        ("Spare batteries and chargers", "Various", "FARO and rover accessories", 1, 4000, (2500, 6000), "estimate", OWN,
         "Packs are recharged between runs."),
    ]),
    ("Roof system", [
        ("Roof scanner", "FARO", "Focus Premium", 8, 52500, pm15(52500), "distributor", FARO,
         "<b>Justification:</b> These see the upper surfaces with nothing moving overhead. On the 787 sample, a design test "
         "at 4 mm point spacing covered 67 % with rovers only and 92 % with eight roof scanners added. Six instead of eight would "
         "save about $113,000 and lose 1 to 3 points of coverage."),
        ("Roof beam clamp", "Chief", "CMA360 I-beam clamp", 8, 318.40, pm15(318.40), "distributor", CLAMP,
         "Rated 113 kg. The beam and flange width at each point need a site survey."),
        ("Drop column", "Chief", "CMS0810, 8 to 10 ft, 1.5 in NPT", 8, 256.80, pm15(256.80), "distributor", COLUMN,
         "Rated 227 kg. The simulated drop is about 2.8 m."),
        ("Scanner power and trigger", "FARO", "Automation interface option and adapter", 8, 3000, (1000, 6000),
         "quote required", OWN,
         "FARO publishes no price. FARO must also confirm mains power and remote triggering for the Premium."),
        ("Scanner plate", "Custom fabrication", "3/8-16 and four M5 screws, 1.5 in NPT collar", 8, 250, (150, 500),
         "estimate", OWN, "Follows FARO's upside-down mounting guidance, with lock screws and no quick-release."),
        ("Bracing and safety tether", "Custom assembly", "Stock wire rope and fittings", 8, 250, (100, 500),
         "estimate", OWN, "Limits column sway and catches the scanner. Sized after a site survey; not simulated."),
    ]),
    ("Compute and networking", [
        ("Workstation and Wi-Fi", "Various", "Model not yet selected", 1, 6000, (4000, 9000), "estimate", OWN,
         "Runs planning and merging."),
    ]),
    ("Calibration", [
        ("Checkerboard targets", "Printed in house", "Flat targets on walls and structure",
         results["target_count"], 20, (10, 40), "estimate", OWN, "Every station pose is solved from these."),
        ("Target survey and commissioning", "Survey service", "Total-station survey", 1, 5000, (3000, 8000),
         "estimate", OWN, "One-off."),
    ]),
    ("Integration and installation", [
        ("Installation", "Electrical and rigging contractors", "Cabling, data drops and lift hire", 1, 15000,
         (10000, 30000), "estimate", OWN, "One-off."),
    ]),
]

WIDTHS = [92, 104, 24, 58, 52, 50, 80, 276]
money = lambda v: f"${v:,.0f}"
rows = [[Paragraph(t, head_style) for t in
         ("ITEM", "MAKE AND MODEL", "QTY", "UNIT PRICE", "EXTENDED", "BASIS", "SOURCE", "NOTES")]]
looks = [("VALIGN", (0, 0), (-1, -1), "TOP"), ("LINEBELOW", (0, 0), (-1, 0), 0.8, INK),
         ("LINEBELOW", (0, 1), (-1, -1), 0.4, RULE), ("TOPPADDING", (0, 0), (-1, -1), 4),
         ("BOTTOMPADDING", (0, 0), (-1, -1), 5), ("LEFTPADDING", (0, 0), (-1, -1), 3),
         ("RIGHTPADDING", (0, 0), (-1, -1), 3)]
total = low_total = high_total = lines = unpriced = unpriced_value = 0
for name, items in SECTIONS:
    looks.append(("SPAN", (0, len(rows)), (-1, len(rows))))
    looks.append(("NOSPLIT", (0, len(rows)), (-1, len(rows) + 1)))
    rows.append([Paragraph(name.upper(), section)] + [""] * 7)
    sub = sub_low = sub_high = 0
    for item, make, model, qty, unit, (low, high), basis, source, text in items:
        sub, sub_low, sub_high = sub + qty * unit, sub_low + qty * low, sub_high + qty * high
        lines += 1
        if basis in NO_PRICE:
            unpriced, unpriced_value = unpriced + 1, unpriced_value + qty * unit
        rows.append([Paragraph(item, cell), [Paragraph(make, cell), Paragraph(model, muted)], Paragraph(str(qty), num),
                     [Paragraph(money(unit), num), Paragraph(f"{money(low)} to {money(high)}", style("r", 5.8, GREY, alignment=2))],
                     Paragraph(money(qty * unit), num), Paragraph(basis, muted), Paragraph(source, muted),
                     Paragraph(text, note)])
    bold = style("b", 7.5, bold=True)
    looks += [("BACKGROUND", (0, len(rows)), (-1, len(rows)), BAND), ("SPAN", (0, len(rows)), (3, len(rows))),
              ("SPAN", (6, len(rows)), (7, len(rows)))]
    rows.append([Paragraph(f"Subtotal, {name.lower()}", bold), "", "", "",
                 Paragraph(money(sub), style("bn", 7.5, bold=True, alignment=2)), "",
                 Paragraph(f"Range {money(sub_low)} to {money(sub_high)}", muted), ""])
    total, low_total, high_total = total + sub, low_total + sub_low, high_total + sub_high
looks += [("LINEABOVE", (0, len(rows)), (-1, len(rows)), 0.8, INK), ("SPAN", (0, len(rows)), (3, len(rows))),
          ("SPAN", (6, len(rows)), (7, len(rows)))]
rows.append([Paragraph("Total", style("t", 8, bold=True)), "", "", "",
             Paragraph(money(total), style("tn", 8, bold=True, alignment=2)), "",
             Paragraph(f"Range {money(low_total)} to {money(high_total)}", style("tr", 7.5, bold=True)), ""])

stats = [("POINT ESTIMATE", money(total)), ("RANGE", f"{money(low_total)} to {money(high_total)}"),
         ("LINE ITEMS", str(lines)),
         ("NO PUBLIC PRICE", f"{unpriced} lines, {100 * unpriced_value / total:.0f}% of the value")]
boxes = Table([[[Paragraph(a, stat_label), Spacer(1, 3), Paragraph(b, stat_value)] for a, b in stats]],
              colWidths=[160, 230, 110, 236])
boxes.setStyle(TableStyle([("BOX", (0, 0), (-1, -1), 0.6, RULE), ("INNERGRID", (0, 0), (-1, -1), 0.6, RULE),
                           ("TOPPADDING", (0, 0), (-1, -1), 7), ("BOTTOMPADDING", (0, 0), (-1, -1), 9),
                           ("LEFTPADDING", (0, 0), (-1, -1), 9)]))

story = [Paragraph("Hangar Scan Challenge: bill of materials", TITLE), Paragraph(
    "Four Clearpath Husky A300 rovers carry FARO Focus Premium scanners on Ewellix lifts, with Ouster OS1-32 lidars. "
    "Eight more FARO scanners hang from the hangar roof on Chief columns. 16 of the 20 allowed perception sensors. "
    "Prices are in USD. They are estimates from public sources, not quotes. For each item of premium hardware, the "
    f"Notes column gives the justification. The system write-up is at the end. Date: {DATE}.", intro),
    Spacer(1, 8), boxes, Spacer(1, 10)]
table = Table(rows, colWidths=WIDTHS, repeatRows=1)
table.setStyle(TableStyle(looks))
story += [table, PageBreak()]

story.append(Paragraph("Assumptions and exclusions", H1))
for title, texts in [
    ("Scope", ["The BOM covers everything the system adds to the hangar. The hangar's existing crane is not used."]),
    ("Prices and ranges", [
        "A price from a single reseller, distributor or marketplace listing has a range of plus or minus 15 %.",
        "Lines marked estimate or quote required have no public price. Their point values and ranges are our own "
        "engineering judgement. Replace them with quotes. Fabricated parts are priced as materials plus outside "
        "fabrication."]),
    ("Technical assumptions", [
        "The roof has a steel beam with a suitable flange at each of the eight mounting points. This needs a site "
        "survey and a structural engineer.",
        "Bracing can hold each column still enough for FARO's vibration-free mounting requirement.",
        "The FARO automation interface can power and trigger a Focus Premium. FARO must confirm it.",
        "The total includes no safety-rated scanners or separate wireless emergency stop."]),
    ("Excluded from the total", ["Facility power and charging outlets", "Integration labour: software development and testing on real hardware",
                                 "Transport, import duties and sales tax"])]:
    story.append(Paragraph(title, H2))
    story += [Paragraph(t, body) for t in texts]
story.append(PageBreak())


def h(text):
    story.append(Paragraph(text, H2))


def p(text):
    story.append(Paragraph(text, body))
    story.append(Spacer(1, 4))


story.append(Paragraph("System write-up", H1))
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
  "transformed with the estimated pose and merged one measured point per 2 mm voxel, preferring the point taken from "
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
p("Mission time is the finish time of the last platform. Roof scanners run on mains. No mission needs a charge or "
  "battery swap midway.")
p("Batteries: each rover scanner runs on its own FARO pack (about 4 h run; the 4 h charge time is our assumption, as we "
  "found no published figure). The Husky's 2,048 Wh battery (80 Ah, 8 h charge on the standard charger) is drained by "
  "load. Standby (64 W) and driving (about 258 W) come from Clearpath's published runtimes, applied at our 1 m/s "
  "although they assume 2 m/s and a 50 kg payload. Added on top: OS1 20 W, lift 240 W while moving (published maximum), "
  "and our assumptions of 10 W lift idle, 60 W computer and Wi-Fi, and 85 % converter efficiency. Each run reports the "
  "energy used and the recharge time.")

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
t.setStyle(TableStyle([("LINEBELOW", (0, 0), (-1, -1), 0.4, RULE), ("FONT", (0, 0), (-1, 0), "Helvetica-Bold", 8),
                       ("FONT", (0, 1), (-1, -1), "Helvetica", 8)]))
story.append(t)
p("Faces resting on the floor cannot be seen and count against coverage.")
h("Limitations")
p("Simulation only. Not modelled: scanners or lidars blocked by other robots or mounts, column sway, the existing "
  "crane at other positions, mixed-pixel noise at edges, reflective or dark surfaces, target damage or dirt, and "
  "finding the targets in scan data (modelled as measurement noise on known targets). The "
  "main open risks are the roof steel at the mounting points, column stiffness, and FARO's confirmation of remote "
  "power and triggering (FARO has discontinued its older scanner SDK). Full-quality output is large: about 5.8 GB for "
  "the 787.")
h("Models in the 3D replay")
p("The replay builds each robot from a URDF file (assets/urdf) with its links and joints, and names each product on screen.")
p("Husky A300, Ouster OS1 and Ewellix lift links are the manufacturers' or Clearpath's published meshes (BSD-3-Clause). "
  "No public CAD model was found for the FARO Focus: it is modelled from its datasheet dimensions with a fixed foot, a "
  "turning head and a spinning mirror. The column is drawn from its published pipe size, the clamp approximately (no "
  "dimension drawing was found), and the plate and brackets are our designs. The collision check uses simple envelopes "
  "around the same parts.")


def footer(canvas, doc):
    canvas.setFont("Helvetica", 6.5)
    canvas.setFillColor(GREY)
    canvas.drawString(28, 18, "Hangar Scan Challenge. Bill of materials and system write-up. Prices are estimates, not quotes.")
    canvas.drawRightString(landscape(letter)[0] - 28, 18, f"Page {doc.page}")


SimpleDocTemplate(str(ROOT / "docs/BOM_and_writeup.pdf"), pagesize=landscape(letter), leftMargin=28,
                  rightMargin=28, topMargin=28, bottomMargin=34,
                  title="Hangar Scan Challenge: bill of materials").build(story, onFirstPage=footer, onLaterPages=footer)
print("total", round(total), "range", low_total, high_total, "lines", lines, "no public price", unpriced)
