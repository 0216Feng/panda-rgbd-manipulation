import pytest

from diagnostics import run_release_waveform_study as study


def test_completed_slot_replays_after_interruption_but_is_never_redispatched(tmp_path,monkeypatch):
    calls=[]
    def collect(command,root,destination,log,tag,pause):
        calls.append(destination.name)
        destination.mkdir()
        (destination/'result.json').write_text('{}')
        log.write_text('controller exit')
        return dict(return_code=1,cancelled=False,producer_result_present=True,
                    cleanup=dict(forced=False,remaining=[]))
    monkeypatch.setattr(study,'run_collector',collect)
    first=study.collect_once(tmp_path,'native_linear',['same'],'test',lambda:None)
    study.checkpoint(tmp_path/'native_linear-readback.json',dict(passed=False))
    assert study.collect_once(tmp_path,'native_linear',['same'],'test',lambda:None)==first
    study.checkpoint(tmp_path/'native_linear-readback.json',dict(passed=False))
    assert calls==['native_linear']
    with pytest.raises(ValueError,match='checkpoint changed'):
        study.checkpoint(tmp_path/'native_linear-readback.json',dict(passed=True))
    (tmp_path/'native_quintic.log').write_text('crashed before receipt')
    with pytest.raises(ValueError,match='lacks a completed'):
        study.collect_once(tmp_path,'native_quintic',['same'],'test',lambda:None)
    assert calls==['native_linear']
