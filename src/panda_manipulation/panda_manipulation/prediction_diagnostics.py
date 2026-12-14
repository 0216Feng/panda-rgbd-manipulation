"""Observation-only Cartesian IK validity evidence; never a success override."""
from math import isfinite

POLICY='cartesian_ik_validity_observation_v1'
SCOPE='cartesian_ik_validity_callback_only'
ARM=[f'panda_joint{i}' for i in range(1,8)]


def observation(response):
    return dict(policy=POLICY,scope=SCOPE,available=response.cartesian_diagnostics_available,
        validity_checks=response.cartesian_validity_checks,bound_rejections=response.cartesian_bound_rejections,
        collision_rejections=response.cartesian_collision_rejections,
        first_collision_body_a=response.first_collision_body_a,first_collision_body_b=response.first_collision_body_b,
        collision_details_error=response.collision_details_error,
        first_collision_joint_names=list(response.first_collision_joint_names),
        first_collision_joint_positions=list(response.first_collision_joint_positions))


def errors(value,mode):
    try:
        if value['policy']!=POLICY or value['scope']!=SCOPE or type(value['available']) is not bool:
            raise ValueError('diagnostic policy, scope or availability differs')
        counts=[value[key] for key in ('validity_checks','bound_rejections','collision_rejections')]
        if any(type(count) is not int or not 0<=count<=4096 for count in counts) or sum(counts[1:])>counts[0]:
            raise ValueError('diagnostic callback counts differ')
        a,b,detail=[value[key] for key in ('first_collision_body_a','first_collision_body_b','collision_details_error')]
        names,positions=value['first_collision_joint_names'],value['first_collision_joint_positions']
        if any(not isinstance(text,str) for text in (a,b,detail)) or not isinstance(names,list) or not isinstance(positions,list):
            raise ValueError('diagnostic collision detail types differ')
        if not value['available']:
            if any(counts) or a or b or detail or names or positions:
                raise ValueError('unavailable diagnostics contain invented observations')
        elif type(mode) is not int or mode!=1:
            raise ValueError('callback observation belongs to another prediction mode')
        if counts[2]:
            if (names!=ARM or len(positions)!=7 or
                    any(type(p) not in (int,float) or not isfinite(p) for p in positions)):
                raise ValueError('first collision candidate requires seven finite arm joints')
            if not (a and b) and not detail:
                raise ValueError('first collision has neither a pair nor a detail error')
        elif a or b or detail or names or positions:
            raise ValueError('collision details exist without a rejected collision')
        return []
    except (ValueError,KeyError,TypeError,AttributeError,OverflowError) as error:
        return ['private Cartesian diagnostics: '+str(error)]
