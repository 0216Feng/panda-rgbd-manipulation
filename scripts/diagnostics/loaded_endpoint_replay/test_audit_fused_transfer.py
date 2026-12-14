import pytest
from audit_fused_transfer import grade


def records(row,fk):
    return '\n'.join(f'SPLINE {i} {row}\nCARRY_FK {i} {fk}' for i in range(27))


@pytest.mark.parametrize('row,fk,wanted',[
    ('SAMPLED 307 0 .01 target_cube table','0 .0001 .001',True),
    ('SAMPLED 307 1 .01 target_cube table','0 0 0',False),
    ('SAMPLED 307 0 .0049 target_cube table','0 0 0',False),
    ('REFUSED dynamic bound','0 0 0',False),
    ('SAMPLED 307 0 .01 target_cube table','.0011 0 0',False),
    ('SAMPLED 307 0 .01 target_cube table','0 .011 0',False),
    ('SAMPLED 307 0 .01 target_cube table','0 0 .003',False)])
def test_carry_verdict_requires_dynamics_geometry_clearance_and_endpoint(row,fk,wanted):
    assert all(r['passed']==wanted for r in grade(records(row,fk),154))


def test_missing_samples_refused():
    with pytest.raises((RuntimeError,ValueError)):grade(records('SAMPLED 305 0 .01 a b','0 0 0'),154)
