"""Portable SolidCraft sections. Detailed fit meshes come from the original solids."""

import manifold3d as mf
import numpy as np

from robot.arm import catalog
from robot.arm.routing import unit
from robot.arm.turned import Section
from robot.arm.vision.mounts import X, Y


def profiles(part):
    """Turn the tube. Use equal-volume silhouettes for the camera and hardware.

    Project sockets from the clamp screw side and open up the seat as a
    cutaway so the carbon insertion is visible. The flat profiles are only
    for the editable assembly. Never use them to export the six print meshes.
    """
    c = catalog.load().cameras
    pair, axis = part.frame
    along, across, _ = pair.rotation.T
    if part.name.endswith("_tube"):
        r, bore = c.tube_od / 2, c.tube_id / 2
        length = pair.length
        yield Section(
            "new",
            pair.start,
            across,
            along,
            ((bore, 0), (r, 0), (r, length), (bore, length)),
        )
        return
    socket = part.name.endswith("_socket")
    if socket or "_root_" in part.name or "_tip_" in part.name:
        u, n, origin = along, across, pair.start
    else:
        n = np.array(axis)
        u = unit(np.cross(n, X if abs(n[0]) < 0.9 else Y))
        origin = np.array(part.at)
    v = np.cross(n, u)
    r = np.array([u, v, n])
    local = part.geometry.transform(np.column_stack((r, -r @ origin)))
    silhouette = local.project()
    if socket:
        radius = (c.tube_od + pair.socket.allowance) / 2
        seat = mf.CrossSection.square([pair.length, radius * 2]).translate([0, -radius])
        silhouette -= seat
    silhouette = silhouette.simplify(0.00001)
    depth = part.volume / silhouette.area()
    offset = n @ (part.at - origin)
    plane = origin + n * (offset - depth / 2)
    outer, *holes = sorted(
        silhouette.to_polygons(), key=lambda p: -abs(mf.CrossSection([p]).area())
    )
    yield Section("new", plane, u, v, tuple(map(tuple, outer)), depth)
    for hole in holes:
        yield Section(
            "cut", plane - n * depth, u, v, tuple(map(tuple, hole)), 3 * depth
        )
