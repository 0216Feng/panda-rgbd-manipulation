import pytest
from fuse_side_depth import fuse, match


def planes(*rows):
    return dict(faces=[dict(axis=axis,plane=plane,count=10) for axis,plane in rows])


def test_complementary_faces_cannot_reuse_unsynchronized_frames():
    left = [{'stamp_ns':t} for t in (100_000_000,200_000_000,300_000_000)]
    right = [{'stamp_ns':t} for t in (120_000_000,280_000_000)]
    assert [(a['stamp_ns'],b['stamp_ns']) for a,b in match(left,right)] == [
        (100_000_000,120_000_000),(300_000_000,280_000_000)]


def test_requires_independent_top_and_compatible_repeated_faces():
    reference = [.54,.1,.04]
    left = planes((0,.565),(1,.125))
    right = planes((0,.565),(2,.08))
    assert fuse(left,right,reference)['center_m'] == pytest.approx(reference)
    assert not fuse(left,planes((0,.570),(2,.08)),reference)['valid']
    assert not fuse(left,planes((0,.565)),reference)['valid']
    assert not fuse(planes((0,.565)),right,reference)['valid']
