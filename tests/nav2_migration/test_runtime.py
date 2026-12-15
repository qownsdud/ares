from concurrent.futures import Future
from types import SimpleNamespace as NS
import json
import pytest
from nav2_runtime import ActionPool, Gate, status_matches, worker_status


class Handle:
    def __init__(self, accepted=True):
        self.accepted = accepted
        self.result = Future()
        self.cancels = []
    def get_result_async(self):
        return self.result
    def cancel_goal_async(self):
        future = Future()
        self.cancels.append(future)
        return future
    def finish(self, status=4, error=0):
        self.result.set_result(NS(status=status, result=NS(error_code=error)))


class Client:
    def __init__(self):
        self.requests = []
        self.ready = True
    def send_goal_async(self, goal):
        future = Future()
        self.requests.append((goal, future))
        return future
    def server_is_ready(self):
        return self.ready
    def accept(self, index=-1, accepted=True):
        handle = Handle(accepted)
        self.requests[index][1].set_result(handle)
        return handle


def test_late_acceptance_is_canceled_and_not_marked_idle():
    pool, client = ActionPool(), Client()
    ticket = pool.send(client, object())
    pool.cancel_all()
    assert not pool.idle and ticket.cancel_requested
    handle = client.accept()
    assert len(handle.cancels) == 1
    handle.cancels[0].set_result(NS(goals_canceling=[1]))
    assert not pool.idle  # cancel acknowledgement is NOT terminal
    handle.finish(status=5)
    assert pool.idle and ticket.done and pool.take_events() == [ticket]


def test_preemption_tracks_every_old_goal():
    pool, client = ActionPool(), Client()
    old = pool.send(client, 1)
    h1 = client.accept()
    latest = pool.send(client, 2)
    h2 = client.accept()
    h1.finish(6)
    assert not pool.idle and old.done and not latest.done
    pool.cancel_all()
    assert not h1.cancels and len(h2.cancels) == 1
    h2.finish(5)
    assert pool.idle


@pytest.mark.parametrize("status", [4, 5, 6])
def test_terminal_statuses(status):
    pool, client = ActionPool(), Client()
    ticket = pool.send(client, "goal")
    handle = client.accept()
    handle.finish(status)
    assert ticket.status == status and pool.idle


def test_rejection_is_terminal():
    pool, client = ActionPool(), Client()
    ticket = pool.send(client, "goal")
    client.accept(accepted=False)
    assert ticket.done and not ticket.accepted and pool.idle


def test_acceptance_timeout_is_fail_closed_even_after_late_finish():
    now = [0.0]
    pool, client = ActionPool(lambda: now[0]), Client()
    ticket = pool.send(client, "goal")
    now[0] = 6.0
    assert pool.check_timeouts() and ticket.cancel_requested
    handle = client.accept()
    handle.finish(5)
    assert pool.idle and pool.fault
    with pytest.raises(RuntimeError):
        pool.send(client, "never")


def test_cancellation_timeout_does_not_clear_ticket():
    now = [0.0]
    pool, client = ActionPool(lambda: now[0]), Client()
    ticket = pool.send(client, "goal")
    client.accept()
    pool.cancel_all()
    now[0] = 6
    assert pool.check_timeouts() and not pool.idle


def test_rejected_cancel_waits_for_natural_terminal_result():
    pool, client = ActionPool(), Client()
    ticket = pool.send(client, "goal")
    handle = client.accept()
    pool.cancel_all()
    handle.cancels[0].set_result(NS(goals_canceling=[], return_code=1))
    assert not pool.idle
    handle.finish(4)
    assert ticket.cancel_requested and pool.idle


def test_server_disappearance_faults():
    now = [0.0]
    pool, client = ActionPool(lambda: now[0]), Client()
    pool.send(client, "goal")
    client.accept()
    client.ready = False
    pool.check_timeouts()
    now[0] = 2.1
    assert "disappeared" in pool.check_timeouts()


@pytest.mark.parametrize("stage", ["send", "accept", "result", "cancel"])
def test_transport_errors_latch_fault(stage):
    pool, client = ActionPool(), Client()
    if stage == "send":
        def fail(_):
            raise RuntimeError("transport")
        client.send_goal_async = fail
        pool.send(client, 1)
    else:
        pool.send(client, 1)
        if stage == "accept":
            client.requests[-1][1].set_exception(RuntimeError("transport"))
        else:
            h = client.accept()
            if stage == "result":
                h.result.set_exception(RuntimeError("transport"))
            else:
                pool.cancel_all()
                h.cancels[0].set_exception(RuntimeError("transport"))
    assert pool.fault and not pool.idle


@pytest.mark.parametrize("text", ["{}", "null", "[]", "bad", '{"session":"x","epoch":true,"enabled":true}',
    '{"session":"x","epoch":-1,"enabled":true}', '{"session":"","epoch":1,"enabled":true}',
    '{"session":"x","epoch":1,"enabled":1}'])
def test_invalid_gate(text):
    with pytest.raises((ValueError, TypeError)):
        Gate.decode(text)


@pytest.mark.parametrize("enabled", [True, False])
@pytest.mark.parametrize("idle", [True, False])
@pytest.mark.parametrize("healthy", [True, False])
def test_gate_status(enabled, idle, healthy):
    gate = Gate("session", 5, enabled)
    assert Gate.decode(gate.encode()) == gate
    data = worker_status(gate, idle=idle, healthy=healthy)
    assert status_matches(data, gate) == healthy
    assert status_matches(data, gate, require_idle=True) == (healthy and idle)
    assert not status_matches(data, Gate("other-process", 5, enabled))
    assert not status_matches(data, Gate("session", 6, enabled))
    assert not status_matches(data, Gate("session", 5, not enabled))


@pytest.mark.parametrize("text", ["", "bad", "{}", "null", "[]"])
def test_bad_worker_status_is_not_ready(text):
    assert not status_matches(text, Gate("x", 1, False), require_idle=True)
