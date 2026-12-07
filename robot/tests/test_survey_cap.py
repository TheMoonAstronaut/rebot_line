from pathlib import Path
from types import SimpleNamespace
import numpy as np
import pytest
from rebot_line_robot.skills.wrist_pick_and_place.survey_hull import measure_cap


def recorded_cap():
    with np.load(Path(__file__).parent/'fixtures/survey-cap-c-noise.npz', allow_pickle=False) as f:
        sample = SimpleNamespace(frame=SimpleNamespace(bgr=f['bgr'], depth_m=f['depth'], intrinsics=f['K']),
                                 base_from_optical=f['T'])
        return sample, f['mask']


def test_survey_rejects_discontinuous_edge_noise_instead_of_losing_the_real_cap():
    sample, mask = recorded_cap()
    center, quality, face = measure_cap(sample, mask)
    assert len(face) >= 1000
    np.testing.assert_allclose(center, [.41463,-.20469,.14895], atol=.001)
    assert quality['neighbor_depth_step_m'] == .003


def test_missing_cap_depth_still_rejects():
    sample, mask = recorded_cap()
    sample.frame.depth_m[:] = 0.
    with pytest.raises(ValueError):
        measure_cap(sample, mask)
