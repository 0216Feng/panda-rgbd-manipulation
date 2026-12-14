"""Read-only geometric admission, separate from the frozen placement policy."""
from math import cos, hypot, isfinite, radians, sin

INTERMEDIATE_YAWS = (45, 135, 225, 315)


def admit_footprint(scene, center, yaw):
    if type(yaw) is not int or yaw not in INTERMEDIATE_YAWS:
        raise ValueError('yaw is outside the declared intermediate grid')
    if (scene['frame_id'] != 'panda_link0' or len(center) != 3
            or not all(isfinite(v) for v in center)):
        raise ValueError('invalid base-frame payload center')
    boxes = {box['id']: box for box in scene['boxes']}
    if len(boxes) != len(scene['boxes']) or boxes['target_cube']['size'] != [.05, .05, .08]:
        raise ValueError('expected unique world boxes and the original square payload')
    h = [.025, .025, .04]
    t = radians(yaw)
    u, v = (cos(t), sin(t)), (-sin(t), cos(t))

    def footprint(axis):
        return h[0]*abs(sum(a*b for a, b in zip(u, axis))) + h[1]*abs(sum(a*b for a, b in zip(v, axis)))

    x, y = (1., 0.), (0., 1.)
    table = boxes['table']
    support = [table['size'][i]/2. - abs(center[i]-table['pose_xyz'][i]) - footprint(axis)
               for i, axis in enumerate((x, y))]
    height = center[2] - h[2] - table['pose_xyz'][2] - table['size'][2]/2.
    if min(support) < .005 or not 0. < height <= .002:
        raise ValueError('rotated footprint is outside the supported table interior or height')
    separations = {}
    for name, box in boxes.items():
        if name == 'target_cube':
            continue
        p = [a-b for a, b in zip(center, box['pose_xyz'])]
        half = [s/2. for s in box['size']]
        gaps = [abs(p[2])-h[2]-half[2]]
        for axis in (x, y, u, v):
            gaps.append(abs(sum(a*b for a, b in zip(p[:2], axis))) - footprint(axis)
                        - sum(s*abs(a) for s, a in zip(half[:2], axis)))
        separations[name] = max(gaps)
    for plane in scene['planes']:
        *normal, offset = plane['coefficients']
        extent = footprint(normal[:2]) + h[2]*abs(normal[2])
        distance = sum(n*(p-q) for n, p, q in zip(normal, center, plane['pose_xyz'])) + offset
        if hypot(*normal) < 1e-9:
            raise ValueError('invalid collision plane')
        separations[plane['id']] = (distance-extent)/hypot(*normal)
    if not all(isfinite(gap) and gap > 1e-9 for gap in separations.values()):
        raise ValueError('rotated payload touches or intersects world geometry')
    return dict(yaw_deg=yaw, support_margin_xy_m=support, table_gap_m=height,
                separating_axis_gap_m=separations)
