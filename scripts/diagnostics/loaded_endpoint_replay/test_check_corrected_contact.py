import pytest

from check_corrected_contact import contact_passed, lift_edges, parse_contacts


def test_both_fingers_required_with_no_early_or_unintended_contact():
    open_row = 'GRASP 0 .035 0 0 0'
    closed_row = 'GRASP 0 .024 0 0 0 panda_leftfinger/target_cube panda_rightfinger/target_cube'
    assert contact_passed(parse_contacts(open_row+'\n'+closed_row))
    assert not contact_passed(parse_contacts(open_row+'\n'+closed_row.rsplit(' ',1)[0]))
    assert not contact_passed(parse_contacts(open_row+' panda_leftfinger/target_cube\n'+closed_row))
    assert not contact_passed(parse_contacts(open_row+'\n'+closed_row.replace('0 0 0 panda','0 0 1 panda')))


def test_lift_parser_does_not_accept_missing_samples_or_nonfinite_clearance():
    with pytest.raises(ValueError,match='incomplete'):
        lift_edges('',[('1-0',5)])
    with pytest.raises(ValueError,match='invalid'):
        lift_edges('EDGE 1-0 5 0 0 0 nan finger obstacle',[('1-0',5)])
