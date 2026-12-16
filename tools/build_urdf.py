"""Write the URDF files the 3D replay builds its robots from. Dimensions come from config/system.yaml.

    python tools/build_urdf.py
"""

from pathlib import Path
from xml.sax.saxutils import quoteattr

import yaml

ROOT = Path(__file__).resolve().parents[1]
ROOF_Z = 27.5        # roof height above the scanners in the supplied hangar; the replay adjusts per mount


def xyz(values):
    return " ".join(f"{v:.4g}" for v in values)


def link(name, *visuals):
    """visuals: (mesh, colour as RRGGBB, scale)."""
    out = [f'  <link name={quoteattr(name)}>']
    for mesh, colour, *scale in visuals:
        rgba = xyz([int(colour[i:i + 2], 16) / 255 for i in (0, 2, 4)] + [1])
        size = f' scale="{xyz(scale[0])}"' if scale else ""
        out.append(f'    <visual><geometry><mesh filename="../models/{mesh}.stl"{size}/></geometry>'
                   f'<material name="c{colour}"><color rgba="{rgba}"/></material></visual>')
    return "\n".join(out + ["  </link>"])


def joint(name, kind, parent, child, origin=(0, 0, 0), rpy=(0, 0, 0), axis=None, limit=None, mimic=None):
    out = [f'  <joint name="{name}" type="{kind}">',
           f'    <parent link="{parent}"/><child link="{child}"/>',
           f'    <origin xyz="{xyz(origin)}" rpy="{xyz(rpy)}"/>']
    if axis:
        out.append(f'    <axis xyz="{xyz(axis)}"/>')
    if limit:
        out.append(f'    <limit lower="{limit[0]}" upper="{limit[1]}" effort="{limit[2]}" velocity="{limit[3]}"/>')
    if mimic:
        out.append(f'    <mimic joint="{mimic}"/>')
    return "\n".join(out + ["  </joint>"])


def faro(parent, origin, rpy=(0, 0, 0)):
    """FARO Focus Premium: fixed foot, head turning about its vertical axis, spinning mirror."""
    return [
        link("faro_focus_premium_foot", ("faro_focus/foot", "30353c")),
        joint("faro_mount", "fixed", parent, "faro_focus_premium_foot", origin, rpy),
        link("faro_focus_premium_head", ("faro_focus/head", "d9dde2"), ("faro_focus/glass", "15202c")),
        joint("faro_head", "continuous", "faro_focus_premium_foot", "faro_focus_premium_head", axis=(0, 0, 1)),
        link("faro_focus_premium_mirror", ("faro_focus/mirror", "9fc4e8")),
        joint("faro_mirror", "continuous", "faro_focus_premium_head", "faro_focus_premium_mirror", axis=(0, 1, 0)),
    ]


def rover(cfg):
    r = cfg["rover"]
    off, base = r["chassis_offset_m"], r["column_base_z_m"]
    lx, ly, lz = r["lidar_mount_m"]
    stage = (r["scanner_height_m"] - r["scanner_low_m"]) / 2      # two lift stages share the stroke
    lift = base + 0.03
    speed = r["lift_speed_mps"] / 2
    parts = [link("base_link"),
             link("husky_a300_chassis", ("husky_a300/chassis", "e8b21f")),
             joint("chassis_mount", "fixed", "base_link", "husky_a300_chassis", (off, 0, 0.165))]
    for end, x in (("rear", -0.256), ("front", 0.256)):
        for side, y in (("left", 0.281), ("right", -0.281)):
            name = f"husky_a300_{end}_{side}_wheel"
            parts += [link(name, (f"husky_a300/wheel_{side}", "23262b")),
                      joint(f"{end}_{side}_wheel", "continuous", "husky_a300_chassis", name, (x, y, 0), axis=(0, 1, 0))]
    parts += [
        link("ewellix_liftkit_plate", ("ewellix_lift/plate", "8c99a8")),
        joint("lift_plate_mount", "fixed", "base_link", "ewellix_liftkit_plate", (0, 0, base)),
        link("ewellix_liftkit_base", ("ewellix_lift/base", "b8c0ca")),
        joint("lift_base_mount", "fixed", "base_link", "ewellix_liftkit_base", (0, 0, lift)),
        link("ewellix_liftkit_lower", ("ewellix_lift/lower", "9aa4b0")),
        joint("lift_stage_1", "prismatic", "ewellix_liftkit_base", "ewellix_liftkit_lower", axis=(0, 0, 1),
              limit=(0, stage, 500, speed)),
        link("ewellix_liftkit_upper", ("ewellix_lift/upper", "cfd5dd")),
        joint("lift_stage_2", "prismatic", "ewellix_liftkit_lower", "ewellix_liftkit_upper", axis=(0, 0, 1),
              limit=(0, stage, 500, speed), mimic="lift_stage_1"),
        link("custom_lift_adapter", ("brackets/lift_adapter", "59626e")),
        joint("adapter_mount", "fixed", "ewellix_liftkit_upper", "custom_lift_adapter", (0, 0, base + 0.5 - lift)),
        *faro("ewellix_liftkit_upper", (0, 0, r["scanner_low_m"] - lift)),
        link("custom_lidar_post", ("brackets/lidar_post", "59626e")),
        joint("lidar_post_mount", "fixed", "base_link", "custom_lidar_post", (lx, ly, lz - 0.059)),
        link("ouster_os1_32", ("ouster_os1/os1", "3a4450")),
        joint("lidar_mount", "fixed", "base_link", "ouster_os1_32", (lx, ly, lz - 0.036)),
    ]
    return "husky_a300_scan_rover", parts


def roof(cfg):
    m, z = cfg["overhead_mount"], cfg["overhead_scanner"]["positions_m"][0][2]
    plate_top, clamp = m["plate_top_above_centre_m"], m["clamp_height_m"]
    drop = ROOF_Z - clamp - z - plate_top
    parts = [link("base_link"),                                   # the scanner's mirror centre
             *faro("base_link", (0, 0, 0), (3.14159265, 0, 0)),   # head down
             link("custom_scanner_plate", ("overhead_mount/plate", "59626e")),
             joint("plate_mount", "fixed", "base_link", "custom_scanner_plate", (0, 0, plate_top - 0.012)),
             link("chief_cms0810_column", ("overhead_mount/column", "b8c0ca", (1, 1, round(drop + 0.03, 3)))),
             joint("column_mount", "fixed", "base_link", "chief_cms0810_column", (0, 0, plate_top)),
             link("chief_cma360_clamp", ("overhead_mount/clamp", "30353c")),
             joint("clamp_mount", "fixed", "base_link", "chief_cma360_clamp", (0, 0, plate_top + drop))]
    return "faro_focus_roof_scanner", parts


if __name__ == "__main__":
    config = yaml.safe_load((ROOT / "config/system.yaml").read_text())
    (ROOT / "assets/urdf").mkdir(exist_ok=True)
    for name, parts in (rover(config), roof(config)):
        path = ROOT / f"assets/urdf/{name}.urdf"
        path.write_text(f'<?xml version="1.0"?>\n<robot name="{name}">\n' + "\n".join(parts) + "\n</robot>\n")
        print(path.relative_to(ROOT))
