"""Read startup geometry with retries inside one absolute admission window."""

from math import isfinite


MAX_PENDING_READS = 5


def read_geometry_until_deadline(
    client, request, *, remaining_s, schedule, dispose_timer, retry_period_s, received, failed, attempted,
):
    """Use one callback group for the timers, responses, and terminal decision."""
    pending = []
    timers = []
    closed = False

    def complete(*, response=None, reason=None):
        nonlocal closed
        if closed:
            return
        closed = True
        for timer in timers:
            dispose_timer(timer)
        current = list(pending)
        pending.clear()
        for future in current:
            try:
                client.remove_pending_request(future)
            except (ValueError, RuntimeError) as error:
                reason = (reason + "; " if reason else "") + f"pending geometry read removal: {error}"
        if reason is not None:
            failed(reason)
        else:
            received(response)

    def expire():
        complete(reason="service response timed out")

    def response_done(done):
        if closed or done not in pending:
            return
        pending.remove(done)
        if remaining_s() <= 0.0:
            expire()
            return
        try:
            response = done.result()
        except Exception as error:
            if not pending:
                complete(reason=f"service error: {error}")
            return
        complete(response=response)

    def submit():
        if closed:
            return
        remaining = remaining_s()
        if remaining <= 0.0:
            expire()
            return
        if len(pending) >= MAX_PENDING_READS:
            return
        if not client.service_is_ready():
            if not pending:
                complete(reason="service unavailable")
            return
        attempted(remaining)
        try:
            future = client.call_async(request)
        except Exception as error:
            if not pending:
                complete(reason=f"service request error: {error}")
            return
        pending.append(future)
        future.add_done_callback(response_done)

    budget = remaining_s()
    if not isfinite(budget) or budget <= 0.0:
        expire()
        return
    timers.append(schedule(budget, expire))
    if 0.0 < retry_period_s < budget:
        timers.append(schedule(retry_period_s, submit))
    submit()
