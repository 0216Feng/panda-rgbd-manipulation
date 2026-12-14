"""Bound and independently verify the opt-in Gazebo Stop handshake."""

from hashlib import sha256
import json
import os
from pathlib import Path
import re
import subprocess

from . import fresh_stop_supervisor

PROTOCOL = 'panda_sdk_stop_same_client_v1'
RECOVERY_PROTOCOL = fresh_stop_supervisor.PROTOCOL
CLIENT_SHA_KEY = 'stop_client_sha256'
SUPERVISOR_SHA_KEY = 'stop_supervisor_sha256'
BUDGET_MS = 2000
PACKAGE = 'panda_gazebo_lifecycle'
EXECUTABLE = 'panda_sdk_stop_client'
RECOVERY_EXECUTABLE = 'panda_sdk_stop_recovery_client'
REPLY_FLAGS = {'sent','received','handled','data'}


def installed_client(*, recovery=False):
    from ament_index_python.packages import get_package_prefix
    try:
        name = RECOVERY_EXECUTABLE if recovery else EXECUTABLE
        path = Path(get_package_prefix(PACKAGE)) / 'lib' / PACKAGE / name
    except LookupError as error:
        raise OSError(f'{PACKAGE} stop client package is not installed') from error
    if not path.is_file() or not os.access(path, os.X_OK):
        raise OSError(f'{PACKAGE} stop client is not executable')
    return path


def client_digest(path):
    return sha256(path.read_bytes()).hexdigest()


def supervisor_digest():
    return client_digest(Path(fresh_stop_supervisor.__file__))


def _reply_matches(value, data):
    return (isinstance(value, dict) and set(value) == REPLY_FLAGS
            and all(value[key] is True for key in ('sent', 'received', 'handled'))
            and value['data'] is data)


def _phase_receipt(value, phase, started):
    return (isinstance(value,dict) and set(value)==(REPLY_FLAGS|{'phase','start_ns','return_ns'})
            and value['phase']==phase and all(type(value[key]) is bool for key in REPLY_FLAGS)
            and type(value['start_ns']) is int and type(value['return_ns']) is int
            and started<=value['start_ns']<=value['return_ns'])


def _recovery_ack(data):
    if (set(data) != {'protocol','budget_ns','hedge_ns','start_ns','deadline_ns','decision_ns','selected',
                     'permit_sent_ns','accepted','reason','forced_cleanup','workers'}
            or type(data['budget_ns']) is not int or data['budget_ns'] != fresh_stop_supervisor.BUDGET_NS
            or type(data['hedge_ns']) is not int or data['hedge_ns'] != fresh_stop_supervisor.HEDGE_NS
            or data['accepted'] is not True or data['forced_cleanup'] is not False or data['reason']!='stop_receipt'):
        return False
    times = [data[key] for key in ('start_ns','permit_sent_ns','decision_ns','deadline_ns')]
    workers, selected = data['workers'],data['selected']
    if (not all(type(t) is int for t in times) or times!=sorted(times) or times[0]<0
            or times[-1]-times[0]!=fresh_stop_supervisor.BUDGET_NS or data['permit_sent_ns']>=data['deadline_ns']
            or not isinstance(workers,list) or not 1<=len(workers)<=2 or type(selected) is not int or not 0<=selected<len(workers)):
        return False
    for index,worker in enumerate(workers):
        if (not isinstance(worker,dict)
                or set(worker)!={'started_ns','warmup','stop','cancelled_without_permit','return_code','issues'}
                or type(worker['started_ns']) is not int or not data['start_ns']<=worker['started_ns']<=data['permit_sent_ns']
                or type(worker['return_code']) is not int or type(worker['cancelled_without_permit']) is not bool
                or worker['issues'] != []
                or (index==1 and worker['started_ns']<data['start_ns']+fresh_stop_supervisor.HEDGE_NS)):
            return False
        warm, stop_reply = worker['warmup'],worker['stop']
        if warm is None:
            if index==selected or not worker['cancelled_without_permit']:
                return False
        elif (not _phase_receipt(warm,'warmup',worker['started_ns']) or warm['sent'] is not True
              or (warm['received'] and (not warm['handled'] or warm['data']))
              or (not warm['received'] and (warm['handled'] or warm['data']))):
            return False
        if index==selected:
            if (worker['cancelled_without_permit'] or worker['return_code']!=0 or not warm['received']
                    or warm['return_ns']>data['permit_sent_ns']
                    or not _phase_receipt(stop_reply,'stop',data['permit_sent_ns'])
                    or not all(stop_reply[key] for key in REPLY_FLAGS) or stop_reply['return_ns']>data['decision_ns']):
                return False
        elif stop_reply is not None:
            return False
    return True


def has_warmed_ack(report, *, recovery=False):
    if not isinstance(report, dict):
        return False
    digest = report.get(CLIENT_SHA_KEY)
    protocol = RECOVERY_PROTOCOL if recovery else PROTOCOL
    if (report.get('client_protocol') != protocol or report.get('requested') is not True
            or type(report.get('return_code')) is not int or report['return_code'] != 0
            or not isinstance(digest, str) or not re.fullmatch('[0-9a-f]{64}', digest)):
        return False
    supervisor_sha = report.get(SUPERVISOR_SHA_KEY)
    if recovery:
        if not isinstance(supervisor_sha,str) or not re.fullmatch('[0-9a-f]{64}',supervisor_sha):
            return False
    elif SUPERVISOR_SHA_KEY in report:
        return False
    try:
        data = json.loads(report['response'])
    except (KeyError, TypeError, ValueError):
        return False
    if not isinstance(data,dict) or data.get('protocol') != protocol:
        return False
    if recovery:
        return _recovery_ack(data)
    return (set(data) == {'protocol', 'total_budget_ms', 'elapsed_us', 'warmup', 'stop'}
            and type(data['total_budget_ms']) is int and data['total_budget_ms'] == BUDGET_MS
            and type(data['elapsed_us']) is int and 0<=data['elapsed_us']<=BUDGET_MS*1000
            and _reply_matches(data['warmup'], False) and _reply_matches(data['stop'], True))


def request_warmed_stop(report, environment, *, recovery=False):
    report['client_protocol'] = RECOVERY_PROTOCOL if recovery else PROTOCOL
    if not environment.get('GZ_PARTITION'):
        raise ValueError('warmed Stop requires an owned transport partition')
    client = installed_client(recovery=True) if recovery else installed_client()
    digest = client_digest(client)
    report[CLIENT_SHA_KEY] = digest
    if recovery:
        supervisor = supervisor_digest()
        report[SUPERVISOR_SHA_KEY] = supervisor
        receipt = fresh_stop_supervisor.supervise(client,environment)
        report.update(return_code=0 if receipt['accepted'] else 1,response=json.dumps(receipt,sort_keys=True),error='')
        if supervisor_digest()!=supervisor:
            report.pop(SUPERVISOR_SHA_KEY)
            raise ValueError('warmed Stop supervisor changed around invocation')
    else:
        result = subprocess.run([str(client)], env=environment, capture_output=True, text=True, timeout=5)
        report.update(return_code=result.returncode, response=result.stdout.strip(), error=result.stderr.strip())
    if client_digest(client) != digest:
        report.pop(CLIENT_SHA_KEY)
        raise ValueError('warmed Stop client changed around invocation')
    report['acknowledged'] = has_warmed_ack(report,recovery=recovery)
