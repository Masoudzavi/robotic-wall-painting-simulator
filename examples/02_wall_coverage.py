"""Lesson 3: idealized geometric raster, not real painted area."""
from wall_painting.coverage import Wall, raster_path, idealized_coverage

wall = Wall()
for width in (0.10, 0.20, 0.40):
    path = raster_path(wall, stroke_width=width, sample_step=0.1)
    _, coverage = idealized_coverage(wall, path, stroke_width=width)
    print(f"virtual width={width:.2f} m, samples={len(path)}, ideal footprint={coverage*100:.1f}%")
print("NOTE: assumes all desired strokes completed, ignores robot motion/paint contact.")
