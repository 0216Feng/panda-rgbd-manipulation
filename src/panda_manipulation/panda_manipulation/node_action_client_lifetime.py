"""Replay actual per-command node-owned client reuse; not a hang-cause proof."""
POLICY='node_owned_action_clients_v1'
ENDPOINTS={'arm':'/execute_trajectory','hand':'/panda_hand_controller/follow_joint_trajectory'}


def native_readback_errors(result, *, complete=True):
    try:
        if result['controller_client_lifetime_policy']!=POLICY:
            raise ValueError('node-owned arm/hand client policy differs')
        history=result['controller_client_history']
        if not isinstance(history,list) or not 1<=len(history)<=128:
            raise ValueError('bounded node-lifetime dispatch history missing')
        seen=set()
        for sequence,client in enumerate(history,1):
            slot=client['slot']
            if (client.get('event')!='action_client_lifetime' or not isinstance(client.get('stage'),str) or not client['stage']
                    or client['policy']!=POLICY or slot not in ENDPOINTS or client['action_name']!=ENDPOINTS[slot]
                    or type(client['dispatch_sequence']) is not int or client['dispatch_sequence']!=sequence
                    or type(client['creation_count']) is not int or client['creation_count']!=1
                    or type(client['reused']) is not bool or client['reused']!=(slot in seen)):
                raise ValueError('node-lifetime client creation/reuse history differs')
            seen.add(slot)
        counts=result['controller_client_creations']
        if (set(counts)!=set(ENDPOINTS) or any(type(counts[k]) is not int or counts[k]!=(1 if k in seen else 0)
            for k in ENDPOINTS) or complete and seen!=set(ENDPOINTS)):
            raise ValueError('client creation counts or complete slot coverage differ')
        events=result['execution_events']
        commands=[(i,e) for i,e in enumerate(events) if e.get('event')=='controller_command']
        clients=[(i,e) for i,e in enumerate(events) if e.get('event')=='action_client_lifetime']
        if not commands or len(clients)!=len(commands):raise ValueError('per-command client reuse evidence missing')
        if [e for _,e in clients]!=history[-len(clients):]:
            raise ValueError('current task dispatches are not the node-lifetime history suffix')
        for (ci,command),(ai,client) in zip(commands,clients):
            slot=client['slot']
            names=command['joint_names']
            if len(names)==2 and set(names)=={'panda_finger_joint1','panda_finger_joint2'}:
                expected_slot='hand'
            elif len(names)==7 and set(names)=={f'panda_joint{i}' for i in range(1,8)}:
                expected_slot='arm'
            else:
                raise ValueError('actual command joint set is not the expected arm/hand slot')
            if (ai!=ci+1 or client['stage']!=command['stage'] or client['policy']!=POLICY
                    or slot!=expected_slot or client['action_name']!=ENDPOINTS[slot]
                    or type(client['creation_count']) is not int or client['creation_count']!=1):
                raise ValueError('client slot, endpoint, creation or actual command order differs')
        return []
    except (ValueError,KeyError,TypeError,AttributeError,IndexError) as error:
        return ['native client lifetime: '+str(error)]
