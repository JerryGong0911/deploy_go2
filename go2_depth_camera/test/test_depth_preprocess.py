import numpy as np
import pytest

from go2_depth_camera.depth_preprocess import DepthPreprocessConfig, preprocess_depth


def cfg(**kw):
    base = dict(out_width=2, out_height=2, near_clip=0.0, far_clip=10.0,
                normalize=False, interpolation='area')
    base.update(kw)
    return DepthPreprocessConfig(**base)


def test_area_averages_blocks():
    d = np.array([[1, 1, 2, 2],
                  [1, 1, 2, 2],
                  [3, 3, 4, 4],
                  [3, 3, 4, 8]], np.float32)
    out = preprocess_depth(d, cfg())
    assert out.dtype == np.float32 and out.shape == (2, 2)
    np.testing.assert_allclose(out, [[1, 2], [3, 5]], atol=1e-6)


def test_area_fractional_overlap():
    # 3 -> 2 columns: [0, 1.5) and [1.5, 3)
    out = preprocess_depth(np.array([[1, 2, 4]], np.float32), cfg(out_height=1))
    np.testing.assert_allclose(out, [[(1 + 0.5 * 2) / 1.5, (0.5 * 2 + 4) / 1.5]], atol=1e-6)


def test_nearest():
    out = preprocess_depth(np.arange(1, 7, dtype=np.float32)[None],
                           cfg(out_width=3, out_height=1, interpolation='nearest'))
    np.testing.assert_array_equal(out, [[1, 3, 5]])


def test_crop_invalid_clip_normalize():
    c = cfg(crop_top=1, crop_left=1, out_width=2, out_height=1, near_clip=1.0,
            far_clip=3.0, normalize=True, interpolation='nearest')
    d = np.array([[9, 9, 9],
                  [9, 0.5, np.nan]], np.float32)
    np.testing.assert_allclose(preprocess_depth(d, c), [[0.0, 1.0]])  # near, NaN -> far
    d = np.array([[9, 9, 9],
                  [9, 0.0, 2.0]], np.float32)
    np.testing.assert_allclose(preprocess_depth(d, c), [[1.0, 0.5]])  # 0 = invalid -> far


def test_input_not_modified():
    d = np.array([[0.0, 20.0], [1.0, 2.0]], np.float32)
    before = d.copy()
    preprocess_depth(d, cfg(out_width=1, out_height=1))
    np.testing.assert_array_equal(d, before)


def test_rejects_bad_params():
    with pytest.raises(ValueError):
        cfg(near_clip=2.0, far_clip=2.0)
    with pytest.raises(ValueError):
        cfg(interpolation='cubic')
    with pytest.raises(ValueError):
        preprocess_depth(np.ones((4, 4), np.float32), cfg(crop_left=3, crop_right=1))
