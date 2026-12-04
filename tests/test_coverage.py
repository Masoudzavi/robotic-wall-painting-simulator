import numpy as np
import pytest
from wall_painting.coverage import Wall,raster_path,idealized_coverage

def test_raster_has_four_centerline_strokes():
    w=Wall(); path=raster_path(w,stroke_width=0.2,sample_step=.1)
    centers=np.unique(np.round(path[:,0],6))
    np.testing.assert_allclose(centers,[-.3,-.1,.1,.3],atol=1e-10)
    assert len(path)==4*29
    assert np.min(path[:,2])==pytest.approx(0.)
    assert np.max(path[:,2])==pytest.approx(2.8)

def test_path_alternates_stroke_direction():
    p=raster_path(Wall());assert p[0,2]<p[28,2]
    assert p[29,2]>p[57,2]

def test_idealized_geometry_only_coverage():
    w=Wall();p=raster_path(w)
    grid,ratio=idealized_coverage(w,p)
    assert grid.shape==(280,80)
    assert ratio==pytest.approx(1.0)

def test_bad_width_rejected():
    with pytest.raises(ValueError):raster_path(Wall(),stroke_width=.3)

def test_missing_last_stroke_produces_partial_coverage():
    w=Wall();p=raster_path(w)
    grid,ratio=idealized_coverage(w,p[:-29],stroke_width=.2)
    assert ratio==pytest.approx(.75)
