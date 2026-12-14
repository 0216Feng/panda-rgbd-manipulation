"""Independent qualification: synchronous measured-state admission before staged Python transfer."""
from functools import partial
import sys
import run_stock_obstacle_qualification as base
from panda_manipulation.settled_obstacle_qualification import scene_registry as protocol

POLICY='scene_agreed_stock_obstacle_session_v1'
plan=partial(base.plan,registry=protocol,session_policy=POLICY)


class Session(base.Session):
    policy=POLICY
    cohort_protocol=protocol
    validate=staticmethod(partial(base.validate,registry=protocol,session_policy=POLICY))

    def summary(self):
        value=super().summary()
        value['release_obstacle_limits_met']=(self.base['body']['mode']=='cohort' and self.state=='COMPLETED'
            and value['recorded_tasks']==60 and value['source_successes']==30 and all(
                b['gate']=='PASS_SCENE' and len(b['strata'])==3 and all(
                    s['recorded']==10 and s['successes']>=9 for s in b['strata'].values())
                for b in value['backends'].values()))
        return value


def qualification_reference(path,commit,runtime,profile,family,*,session_type=Session):
    # Replay all three source and six task captures, not just a copied readiness summary.
    return base.goal.base.qualification_reference(path,commit,runtime,profile,family,session_type=session_type,adapter_type=base.Adapter)


class Adapter(base.Adapter):
    def qualification_reference(self,path,commit,runtime,profile):
        return qualification_reference(path,commit,runtime,profile,self.store.base['body']['family'],session_type=type(self.store))


if __name__=='__main__':
    try:raise SystemExit(base.goal.base.main(session_type=Session,adapter_type=Adapter,make_plan=plan,qualify=qualification_reference))
    except (OSError,ValueError,KeyError,TypeError) as exc:
        print('REFUSED: '+str(exc),file=sys.stderr);raise SystemExit(2)
