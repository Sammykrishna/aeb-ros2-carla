import numpy as np

from aeb_detector.views import merge_views, to_full_image, wide_and_centre


def test_views_cover_the_whole_image_and_its_middle():
    img = np.zeros((1080, 1920, 3), np.uint8)
    img[540, 960] = 255
    wide, mid, scale, corner = wide_and_centre(img, 960)
    assert wide.shape == mid.shape == (540, 960, 3)
    assert scale == 2.0 and corner == (480, 270)
    assert mid[270, 480, 0] == 255


def test_boxes_come_back_in_full_image_pixels():
    rows = np.array([[10.0, 20.0, 30.0, 40.0, 0.9, 0.0]])
    assert np.allclose(to_full_image(rows, 2.0, (0, 0))[0, :4], [20, 40, 60, 80])
    assert np.allclose(to_full_image(rows, 1.0, (480, 270))[0, :4], [490, 290, 510, 310])


def test_an_object_in_both_views_is_reported_once():
    wide = np.array([[900.0, 500.0, 1000.0, 600.0, 0.9, 2.0]])
    mid = np.array([[905.0, 502.0, 998.0, 598.0, 0.8, 2.0], [700.0, 500.0, 710.0, 530.0, 0.6, 0.0]])
    out = merge_views(wide, mid)
    assert len(out) == 2 and out[1, 0] == 700.0


def test_an_empty_view_changes_nothing():
    none, one = np.empty((0, 6)), np.array([[1.0, 2.0, 3.0, 4.0, 0.9, 0.0]])
    assert len(merge_views(none, one)) == 1 and len(merge_views(one, none)) == 1 and len(merge_views(none, none)) == 0
