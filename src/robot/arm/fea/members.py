"""Shared voxel reconstruction for manufacturability feedback and final meshing."""

import numpy as np
from scipy import ndimage

SUB = 6


def trim_severed(before, opened, keep):
    """Discard one-ended remnants split off a larger member by opening.

    Compare free material only. Otherwise every rib is still connected
    through the prescribed rim. Preserve bridges with distinct contacts.
    """
    parent, _ = ndimage.label(before & ~keep)
    children, _ = ndimage.label(opened & ~keep)
    counts = np.bincount(children.ravel())
    owners = {}
    discard = []
    for i, b in sorted(
        enumerate(ndimage.find_objects(children), 1), key=lambda item: -counts[item[0]]
    ):
        region = children[b] == i
        # Opening can split a component, but cannot join different parents.
        original = parent[b][region][0]
        if original not in owners:
            owners[original] = i
            continue
        padded = tuple(slice(max(0, s.start - 1), s.stop + 1) for s in b)
        contact = (
            ndimage.binary_dilation(children[padded] == i)
            & keep[padded]
            & opened[padded]
        )
        if ndimage.label(contact, structure=np.ones((3, 3, 3)))[1] < 2:
            discard.append((b, region))
    for b, region in discard:
        opened[b][region] = False
    return len(discard)


class Reconstruction:
    def __init__(self, study, cells, fixed, pitch):
        self.study = study
        self.pitch = pitch
        self.low = cells.min(axis=0) - 3
        ids = cells - self.low
        self.indices = tuple(ids.T)
        self.centers = tuple((ids * SUB).T)
        self.shape = ids.max(axis=0) + 4
        if study.mirror_z and self.low[2] * 2 + self.shape[2] - 1:
            raise ValueError("Mirror plane must bisect the design grid")
        self.zoom = ((self.shape - 1) * SUB + 1) / self.shape
        self.passes = 4 if study.sharpening else 3
        self.keep = None
        if study.member_radius or study.prune_cells:
            keep = np.zeros(self.shape)
            keep[tuple(ids[fixed].T)] = 1
            self.keep = ndimage.zoom(keep, self.zoom, order=1) > 0.25
            if study.mirror_z:
                self.keep |= self.keep[:, :, ::-1]
        if study.member_radius:
            self.passes = int(np.ceil(study.member_radius * SUB / pitch))

    def surface(self, values):
        study = self.study
        rho = np.zeros(self.shape)
        rho[self.indices] = values
        if study.mirror_z:
            rho = np.maximum(rho, rho[:, :, ::-1])
        field = ndimage.gaussian_filter(rho, 0.86 if study.sharpening else 0.52)
        field = ndimage.zoom(field, self.zoom, order=3)
        n = round(values.sum() * SUB**3)
        level = np.partition(field.ravel(), -n)[-n]
        before = field > level
        del field
        opened = ndimage.binary_opening(before, iterations=self.passes)
        lost = 0
        if study.member_radius:
            lost = trim_severed(before, opened, self.keep)
        solid = ndimage.binary_fill_holes(
            ndimage.binary_closing(opened, iterations=self.passes)
        )
        if study.prune_cells:
            labels, _ = ndimage.label(solid & ~self.keep)
            counts = np.bincount(labels.ravel())
            for i, bounds in enumerate(ndimage.find_objects(labels), 1):
                span = max(s.stop - s.start for s in bounds)
                if counts[i] < study.prune_cells * SUB**3 and span < 7 * SUB:
                    solid[bounds][labels[bounds] == i] = False
        field = ndimage.gaussian_filter(solid.astype(float), 2.3) - 0.43
        if study.blend:
            field = study.blend(
                field * np.sqrt(2 * np.pi) * 2.3 * self.pitch / SUB,
                self.low * self.pitch,
                self.pitch / SUB,
            )
        return field, lost

    def occupancy(self, values):
        field, lost = self.surface(values)
        # Average the final isosurface over each brick, sharing boundary
        # samples equally between neighbors. Keep the stencil symmetric.
        fraction = (field > 0).astype(float)
        weights = np.ones(SUB + 1) / SUB
        weights[[0, -1]] *= 0.5
        for axis in range(3):
            fraction = ndimage.convolve1d(fraction, weights, axis=axis)
        return fraction[self.centers], lost

    def sensitivity(self, gradient):
        # Straight-through approximation to the discrete opening. Spread
        # strain energy into neighboring cells that could widen the member.
        field = np.zeros(self.shape)
        field[self.indices] = gradient
        return ndimage.gaussian_filter(field, 0.86 if self.study.sharpening else 0.52)[
            self.indices
        ]
