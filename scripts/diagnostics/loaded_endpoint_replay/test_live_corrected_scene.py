import pytest

from live_corrected_scene import correction


def test_live_position_correction_refuses_missing_nonfinite_or_displaced_inputs():
    origin = [0.,0.,0.]
    assert correction(origin,[0.,.004,0.])==[0.,.004,0.]
    for bad in (None,[0.,float('nan'),0.],[0.,.002,0.],[0.,.0061,0.]):
        with pytest.raises(ValueError,match='out-of-envelope'):
            correction(origin,bad)
