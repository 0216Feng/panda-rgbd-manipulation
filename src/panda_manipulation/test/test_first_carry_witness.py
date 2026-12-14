from panda_manipulation.first_carry_witness import contact_context, first_excursion


def test_contact_context_detects_fleeting_foreign_pair_and_missing_sample():
    stamp=100_000_000
    rows=[dict(stamp_ns=stamp+k*1_000_000,seq=40+k,force={'foreign':[], 'bilateral':True}) for k in range(-7,8)]
    rows[7]['force']={'foreign':['obstacle'], 'bilateral':False}
    context=contact_context(rows,stamp,6_000_000)
    assert context['contiguous_source_coverage']
    assert context['first_foreign_ns']==stamp and context['non_bilateral_samples']==1
    assert not contact_context(rows[:5]+rows[6:],stamp,6_000_000)['contiguous_source_coverage']


def test_first_excursion_uses_original_rotation_and_translation_limits():
    a=dict(relative_deg=1.,relative_translation_m=.002)
    assert first_excursion([a]) is None
    b=dict(relative_deg=.5,relative_translation_m=.0021)
    assert first_excursion([a,b,dict(relative_deg=8.,relative_translation_m=.002)]) is b
