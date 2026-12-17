"""Rerun surface fields for the equal split, one ear and load per frame."""

import numpy as np
import rerun as rr


def colors(values, limit):
    x = np.clip(values / limit, 0, 1)
    ramp = np.array([[35, 38, 115], [20, 165, 196], [244, 221, 60], [214, 51, 38]])
    return np.column_stack(
        [np.interp(x, np.linspace(0, 1, len(ramp)), channel) for channel in ramp.T]
    ).astype(np.uint8)


class Recorder:
    def __init__(self, path, application="fork_fea"):
        self.rec = rr.RecordingStream(application)
        self.rec.save(str(path))
        self.frame = 0

    def log(self, design, ear, fixture, case, field):
        factor = -0.5 if case == "side" and ear.endswith("tapped") else 0.5
        self.surface(
            f"{design} / {ear} / {fixture} / {case} / 50% share",
            field,
            factor,
            20,
            0.2,
            40,
        )

    def surface(self, title, field, factor, amplification, travel, limit):
        self.rec.set_time("case", sequence=self.frame)
        self.frame += 1
        disp = field.displacement * factor
        magnitude = np.linalg.norm(disp, axis=1)
        stress = field.stress * abs(factor)
        self.rec.log(
            "description",
            rr.TextDocument(
                f"{title}\n"
                f"{field.mass_g:.2f} g per modeled plate. {amplification}x deformation. Blue to red, clipped.\n"
                f"Left displacement 0–{travel} mm. Right averaged von Mises 0–{limit} MPa."
            ),
        )
        for key, value in (
            ("mass_g", field.mass_g),
            ("max_mm", magnitude.max()),
            ("max_smoothed_MPa", stress.max()),
        ):
            self.rec.log(key, rr.Scalars(float(value)))
        width = np.ptp(field.points[:, 0]) + 30
        for name, offset, rgb in (
            ("displacement", 0, colors(magnitude, travel)),
            ("stress", width, colors(stress, limit)),
        ):
            self.rec.log(
                f"plate/{name}",
                rr.Mesh3D(
                    vertex_positions=field.points
                    + amplification * disp
                    + [offset, 0, 0],
                    triangle_indices=field.triangles,
                    vertex_colors=rgb,
                ),
            )

    def close(self):
        self.rec.flush()
        self.rec.disconnect()
