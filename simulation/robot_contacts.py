"""Robot-to-robot contact detection over the whole mission timeline."""

import numpy as np


def _state(track, times):
    k = np.asarray(track, float)
    values = [np.interp(times, k[:, 0], k[:, i]) for i in (1, 2, 3)]
    yaw = np.interp(times, k[:, 0], np.unwrap(k[:, 4]))
    return np.stack(values, 1), yaw


def _rectangles_overlap(p, yaw_p, q, yaw_q, half_length, half_width):
    """Separating-axis test for two equal oriented rectangles."""
    def corners(centre, yaw):
        c, s = np.cos(yaw), np.sin(yaw)
        local = np.array([[1, 1], [1, -1], [-1, -1], [-1, 1]]) * (half_length, half_width)
        return local @ np.array([[c, s], [-s, c]]) + centre
    a, b = corners(p, yaw_p), corners(q, yaw_q)
    for yaw in (yaw_p, yaw_p + np.pi / 2, yaw_q, yaw_q + np.pi / 2):
        axis = np.array([np.cos(yaw), np.sin(yaw)])
        pa, pb = a @ axis, b @ axis
        if pa.max() < pb.min() or pb.max() < pa.min():
            return False
    return True


def find_robot_contacts(agents, config, step_s=0.25):
    """agents: list of (name, kind, track) with track rows [t, x, y, z, yaw]."""
    rover, crane = config["rover"], config["crane"]
    half_l, half_w = rover["length_m"] / 2, rover["width_m"] / 2
    offset = rover["chassis_offset_m"]
    end = max(track[-1][0] for _, _, track in agents)
    times = np.arange(0.0, end + step_s, step_s)
    states = [(name, kind, *_state(track, times)) for name, kind, track in agents]
    found = []
    for i, (name_a, kind_a, a, yaw_a) in enumerate(states):
        for name_b, kind_b, b, yaw_b in states[i + 1:]:
            flat = np.linalg.norm(a[:, :2] - b[:, :2], axis=1)
            parts = ("chassis", "chassis")
            if kind_a == "rover" and kind_b == "rover":
                near = np.flatnonzero(flat < 2 * np.hypot(half_l + offset, half_w))
                centre = lambda p, yaw, n: p[n, :2] + offset * np.array([np.cos(yaw[n]), np.sin(yaw[n])])
                hits = [n for n in near if _rectangles_overlap(centre(a, yaw_a, n), yaw_a[n], centre(b, yaw_b, n),
                                                               yaw_b[n], half_l, half_w)]
            elif kind_a == "crane" and kind_b == "crane":
                parts = ("bridge end trucks", "bridge end trucks")
                hits = np.flatnonzero(np.abs(a[:, 0] - b[:, 0]) < 2.0)       # end truck length
            else:
                r, c = (a, b) if kind_a == "rover" else (b, a)
                parts = ("lift / scanner", "mast / scanner") if kind_a == "rover" else ("mast / scanner", "lift / scanner")
                below = c[:, 2] - 0.2 < r[:, 2] + 0.2                        # crane head reaches rover height
                hits = np.flatnonzero(below & (flat < crane["mast_radius_m"] + half_w))
            last = -1e9
            for n in hits:
                if times[n] - last > 20:
                    found.append({"robot": name_a, "part": parts[0], "with": name_b, "with_part": parts[1], "time_s": round(float(times[n]), 1),
                                  "position_m": np.round(a[n], 2).tolist()})
                last = times[n]
    return found
