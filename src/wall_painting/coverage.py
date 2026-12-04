"""Idealized wall-frame raster planning; NO joint-space execution or contact control."""
from dataclasses import dataclass
import numpy as np

@dataclass(frozen=True)
class Wall:
    # Main 2024 slide example: width 800mm, height 2800mm, wall plane at y=1000mm.
    # x_min=-0.4m is a NEW assumption to fit the original reference point O.
    width: float = 0.8
    height: float = 2.8
    y: float = 1.0
    x_min: float = -0.4

    def __post_init__(self):
        if self.width <= 0 or self.height <= 0 or not np.all(np.isfinite([self.width,self.height,self.y,self.x_min])):
            raise ValueError("Wall measurements must be finite and dimensions positive")


def raster_path(wall: Wall, stroke_width: float = 0.2, sample_step: float = 0.1) -> np.ndarray:
    """Cartesian TARGETS for alternating full-height strokes, with no robot feasibility claims.

    For a clean first version, wall width must divide exactly by the assumed roller width.
    Each stroke is represented with a dense, 10cm vertical sample spacing.
    """
    if not np.isfinite(stroke_width) or stroke_width <= 0 or not np.isfinite(sample_step) or sample_step <= 0:
        raise ValueError("stroke_width/sample_step must be positive and finite")
    n = round(wall.width / stroke_width)
    if n < 1 or not np.isclose(n*stroke_width, wall.width, atol=1e-9):
        raise ValueError("Demo requires wall width divisible by stroke width")
    points = []
    vertical_samples = max(2, int(np.ceil(wall.height/sample_step)) + 1)
    for stripe_idx in range(n):
        x = wall.x_min + (stripe_idx + 0.5)*stroke_width
        z_values = np.linspace(0,wall.height,vertical_samples)
        if stripe_idx % 2:
            z_values = z_values[::-1]
        for z in z_values:
            points.append([x, wall.y, z])
    return np.array(points, dtype=float)


def idealized_coverage(wall: Wall, path: np.ndarray, stroke_width: float = 0.2,
                       nx: int = 80, nz: int = 280) -> tuple[np.ndarray, float]:
    """Footprint-based coverage only: assumes complete ideal vertical strokes, no robot physics.

    A cell is painted if its X coordinate is within width/2 of at least one stripe
    AND its Z is inside the vertical envelope of that stripe. This ignores tool tilt,
    contact pressure, paint deposition, occlusion, joint limits and obstacles.
    """
    if nx <= 0 or nz <= 0 or stroke_width <= 0:
        raise ValueError("grid cells and stroke width must be positive")
    arr = np.asarray(path, dtype=float)
    if arr.ndim != 2 or arr.shape[1] != 3 or not np.all(np.isfinite(arr)):
        raise ValueError("path must be a finite N×3 array")
    xgrid = wall.x_min + (np.arange(nx)+0.5)*wall.width/nx
    zgrid = (np.arange(nz)+0.5)*wall.height/nz
    cover = np.zeros((nz,nx), dtype=bool)
    unique_x = np.unique(np.round(arr[:,0],decimals=10))
    for x in unique_x:
        stripe = arr[np.isclose(arr[:,0], x)]
        zlow, zhigh = np.min(stripe[:,2]), np.max(stripe[:,2])
        covered_x = np.abs(xgrid-x) <= stroke_width/2 + 1e-12
        covered_z = (zgrid >= zlow - 1e-12) & (zgrid <= zhigh + 1e-12)
        cover |= np.outer(covered_z,covered_x)
    return cover, float(cover.mean())
