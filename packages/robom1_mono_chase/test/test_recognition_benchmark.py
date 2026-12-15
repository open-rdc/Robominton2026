"""Validate benchmark truth geometry and metrics, without downloading models."""
import numpy as np

from robom1_mono_chase.synthetic_camera import render_ball_image
from robom1_mono_chase.recognition_benchmark import dataset,intersection_over_union,summarize,centre_hit


def test_shared_projection_and_visibility():
    image,truth = render_ball_image([2.12,0.,1.],[1.,0.,0.],0.,0.,500.)
    assert truth['fully_visible']
    assert truth['bbox_xyxy'] == [308,228,333,253]
    np.testing.assert_allclose(truth['optical_xyz_m'],[0.,0.,1.])
    assert tuple(image[240,320]) == (245,245,245)
    hidden,truth = render_ball_image([2.12,0.,1.],[1.,0.,0.],0.,0.,500.,visible=False)
    assert truth['bbox_xyxy'] is None
    assert np.all(hidden == np.array([35,45,25]))


def test_identical_inputs_and_known_counts():
    first,second = dataset(),dataset()
    assert len(first) == 60 and sum(sample['positive'] for sample in first) == 48
    for a,b in zip(first,second):
        assert a['id'] == b['id']
        np.testing.assert_array_equal(a['image'],b['image'])
    assert all(s['truth']['fully_visible'] for s in first if s['positive'])
    assert all(s['truth']['bbox_xyxy'] is None for s in first if not s['positive'])


def test_iou_and_precision_with_wrong_target_and_empty_frame():
    assert intersection_over_union([0,0,10,10],[0,0,10,10]) == 1.
    assert intersection_over_union([0,0,10,10],[20,20,30,30]) == 0.
    assert intersection_over_union(None,[0,0,10,10]) == 0.
    rows = []
    for positive,predicted,matched in [(True,True,True),(True,True,False),(False,True,False),(False,False,False)]:
        rows.append(dict(positive=positive,predicted=predicted,matched=matched,processing_ms=10.,
                         position_error_m=(.1 if matched else None),centre_error_px=(1. if matched else None)))
    result = summarize(rows)
    assert result['recall'] == .5 and result['precision'] == 1/3
    assert result['negative_false_positive_rate'] == .5
    assert result['tp'] == 1 and result['fn'] == 1 and result['fp'] == 2
    assert result['position_rmse_m'] == .1


def test_centre_hit_does_not_imply_tight_box():
    truth = [295,215,306,226]
    oversized = [280.,200.,320.,240.]
    assert centre_hit(oversized,truth)
    assert intersection_over_union(oversized,truth) < .5
    assert not centre_hit(None,truth)
