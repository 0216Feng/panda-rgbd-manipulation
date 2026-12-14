from compare_live_views import summarize


def test_comparison_uses_each_cameras_own_pixel_scale():
    reference = {'overhead':[{'area_px':4000.}], 'side':[{'area_px':200.}]}
    current = {'overhead':[{'area_px':1000.}], 'side':[{'area_px':180.}]}
    result = summarize(reference,current)
    assert result['overhead']['retained_ratio'] == .25
    assert result['side']['retained_ratio'] == .9


def test_missing_or_unseen_is_not_a_comparable_cameras_control():
    data = summarize({'overhead':[{'area_px':0.}],'side':[]},
                     {'overhead':[{'area_px':800.}],'side':[{'area_px':120.}]})
    assert not data['overhead']['comparable']
    assert not data['side']['comparable']
