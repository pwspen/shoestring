"""Mesh the box and cylinder subset of SolidCraft used by printable fixtures."""

import manifold3d as mf
import trimesh


def mesh(steps: list[dict]) -> trimesh.Trimesh:
    """Evaluate the jig's box and cylinder operations without the desktop CAD app."""
    bodies: dict[str, mf.Manifold] = {}
    for step in steps:
        p = step["params"]
        if step["command"] == "solid.box":
            tool = mf.Manifold.cube((p["length"], p["width"], p["height"])).translate(
                p["corner"]
            )
        else:
            tool = mf.Manifold.cylinder(p["height"], p["diameter"] / 2, quality=96)
            if p["axis"] == "X":
                tool = tool.rotate((0, 90, 0))
            tool = tool.translate(p["base"])
        if p["operation"] == "new":
            bodies[p["body_name"]] = tool
        else:
            bodies[p["targets"][0]] -= tool
    result = mf.Manifold.batch_boolean(list(bodies.values()), mf.OpType.Add).to_mesh()
    return trimesh.Trimesh(result.vert_properties[:, :3], result.tri_verts)
