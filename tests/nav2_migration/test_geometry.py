import math
import numpy as np
import pytest
from nav2_geometry import (decode_depth, project_depth, rotation_matrix,
                          obstacle_mask, grid_centers, sample_costmap, keepout_mask)


@pytest.mark.parametrize("encoding,kind,scale", [("32FC1", "f4", 1), ("16UC1", "u2", .001)])
@pytest.mark.parametrize("big", [False, True])
@pytest.mark.parametrize("padding", [0, 1, 3])
def test_depth_encoding_and_padded_rows(encoding, kind, scale, big, padding):
    a = np.array([[100, 200], [300, 400]], dtype=(">" if big else "<")+kind)
    raw = b"".join(row.tobytes()+bytes(padding*a.itemsize) for row in a)
    result = decode_depth(raw, 2, 2, (2+padding)*a.itemsize, encoding, big)
    np.testing.assert_allclose(result, a.astype(np.float32)*scale)


@pytest.mark.parametrize("height,width,step,encoding", [(0,2,8,"32FC1"), (2,0,8,"32FC1"),
        (2,2,7,"32FC1"), (2,2,4,"32FC1"), (2,2,8,"rgb8"), (100,100,400,"32FC1")])
def test_invalid_depth_rejected(height,width,step,encoding):
    with pytest.raises(ValueError):
        decode_depth(bytes(16), height, width, step, encoding, False)


def test_optical_projection_filters_nan_inf_and_limits():
    depth = np.array([[1,np.nan,2], [np.inf,.1,3]], np.float32)
    pts = project_depth(depth, (2,2,1,0), stride=1)
    np.testing.assert_allclose(pts, [[-.5,0,1], [1,0,2]])


@pytest.mark.parametrize("angle", [-math.pi, -1, 0, .4, math.pi])
def test_quaternion_rotation_and_normalization(angle):
    r = rotation_matrix((0,0,2*math.sin(angle/2),2*math.cos(angle/2)))
    np.testing.assert_allclose(r @ np.array([1,0,0]), [math.cos(angle), math.sin(angle),0], atol=1e-15)
    np.testing.assert_allclose(r @ r.T, np.eye(3), atol=1e-15)


def test_height_filter_uses_actual_original_cutoff():
    # Identity transforms isolate the original world-height criterion.
    points = np.array([[1,0,.139], [1,0,.141], [1,0,1.51], [.2,0,.5], [2.7,0,.5]])
    mask, rough, ok = obstacle_mask(points, (0,0,0), (0,0,0,1), (0,0,0), (0,0,0,1))
    assert mask.tolist() == [False,True,False,False,False] and ok and not rough


def test_rough_floor_and_pitch_filter():
    points = np.tile([1,0,.1], (8,1))
    marked, rough, ok = obstacle_mask(points, (0,0,0), (0,0,0,1), (0,0,0), (0,0,0,1))
    assert rough and ok and not marked.any()
    marked, rough, ok = obstacle_mask(points, (0,0,0), (0,0,0,1), (0,0,0), (0,math.sin(.3/2),0,math.cos(.3/2)))
    assert not ok and not marked.any()


@pytest.mark.parametrize("yaw", [0, math.pi/2, -0.8])
@pytest.mark.parametrize("res", [.05,.2,1.0])
def test_rotated_costmap_sampling(yaw, res):
    a = np.arange(12).reshape(3,4)
    x, y = grid_centers(4,3,res,(1.1,-.7,yaw))
    np.testing.assert_array_equal(sample_costmap(a,res,(1.1,-.7,yaw),x,y),a)


def test_outside_is_unknown_not_edge_clipped():
    a = np.array([[100,20], [30,40]])
    x = np.array([[-.01,.01,1.1,2.01]])
    y = np.array([[.01,.01,.01,.01]])
    np.testing.assert_array_equal(sample_costmap(a,1,(0,0,0),x,y),[[-1,100,20,-1]])


@pytest.mark.parametrize("margin", [0,.25,.45])
def test_bounds_mask_includes_footprint_margin(margin):
    x,y = grid_centers(80,60,.1,(-4,-3,0))
    mask = keepout_mask(80,60,.1,(-4,-3,0),(-2,2,-1,1),margin)
    inside = (x>=-2+margin)&(x<=2-margin)&(y>=-1+margin)&(y<=1-margin)
    np.testing.assert_array_equal(mask == 0, inside)


@pytest.mark.parametrize("bounds,margin", [((1,-1,-1,1),0), ((-1,1,-1,1),2),
    ((-1,1,-1,1),-.1), ((-1,float('nan'),-1,1),.1)])
def test_invalid_bounds(bounds, margin):
    with pytest.raises(ValueError):
        keepout_mask(2,2,1,(0,0,0),bounds,margin)
