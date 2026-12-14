from pathlib import Path
import pytest
from panda_manipulation.model_check_session import GenerationSession,bound_checker,_current


def test_session_only_handles_the_bound_binary_and_exact_parameters(tmp_path):
    params=tmp_path/'model.yaml';params.write_text('same')
    a=tmp_path/'native';b=tmp_path/'other'
    s=GenerationSession(a,params,tmp_path);token=_current.set(s)
    try:
        assert bound_checker(a,params) is s
        assert bound_checker(b,params)==b
        with pytest.raises(ValueError):bound_checker(a,tmp_path/'different.yaml')
        params.write_text('changed')
        with pytest.raises(ValueError):s.check(params,tmp_path,tmp_path/'input.txt',tmp_path/'log.log',None,1.)
        with pytest.raises(ValueError):s.check(params,tmp_path.parent,tmp_path.parent/'a.txt',tmp_path.parent/'b.log',None,1.)
    finally:_current.reset(token)
    assert bound_checker(a,params)==a
