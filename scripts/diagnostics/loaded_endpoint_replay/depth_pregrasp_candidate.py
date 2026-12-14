"""Bind a plan-only depth candidate to the independently screened axial branch."""
from audit_grasp_depth import audit
from audit_overhead_reference import read
from check_grasp_depth import POLICIES
from pitch_pregrasp_candidate import from_screen_row


def is_screened_offset(value, candidates):
    return value in (-1.5,-3.) and value in candidates


def load_candidate(run,source,geometry,offset_mm,axis='depth'):
    checked = audit(run,source)
    candidates = checked['sampled_candidates_mm']
    allowed = (is_screened_offset(offset_mm,candidates) if axis=='depth'
               else axis=='world-y' and offset_mm in (-6.,3.) and offset_mm in candidates)
    if not allowed or checked['policy']!=POLICIES[axis]:
        raise ValueError('translation branch did not pass its own sampled geometry')
    index,row = next((index,row) for index,row in enumerate(read(run/'result.json')['rows'])
                     if row['offset_mm']==offset_mm)
    offset = {'depth_offset_mm' if axis=='depth' else 'world_y_offset_mm':offset_mm}
    return from_screen_row(run,run/str(index),row,geometry,20.,**offset)
