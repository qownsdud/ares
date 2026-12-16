"""ROS-independent action bookkeeping and exploration hand-off protocol.

The executor owns all ROS callbacks. No nested spin, no assumed cancellation
acknowledgement: a goal is quiescent only after rejection or a terminal result.
An uncertain action lifetime latches a fault instead of authorizing more motion.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import json
import threading
import time
from typing import Any, Callable


@dataclass(frozen=True)
class Gate:
    session: str
    epoch: int
    enabled: bool

    @property
    def key(self):
        return self.session, self.epoch

    def encode(self) -> str:
        return json.dumps(vars(self), separators=(",", ":"))

    @classmethod
    def decode(cls, text: str) -> Gate:
        value = json.loads(text)
        if (not isinstance(value, dict) or not isinstance(value.get("session"), str)
                or not value["session"] or type(value.get("epoch")) is not int
                or value["epoch"] < 0 or type(value.get("enabled")) is not bool):
            raise ValueError("invalid exploration gate")
        return cls(value["session"], value["epoch"], value["enabled"])


@dataclass
class Ticket:
    number: int
    tag: Any
    client: Any
    sent_at: float
    handle: Any = None
    done: bool = False
    cancel_requested: bool = False
    cancel_sent_at: float | None = None
    result: Any = None
    error: str = ""
    accepted: bool = False
    status: int | None = None
    server_lost_at: float | None = None


class ActionPool:
    """Track all requests, including goals accepted after a cancel request.

    FollowPath updates may preempt their predecessors. They all remain tracked
    until terminal so a mode switch cannot race an old request/goal handle.
    """
    def __init__(self, clock: Callable[[], float] = time.monotonic):
        self.clock = clock
        self.lock = threading.RLock()
        self.tickets: dict[int, Ticket] = {}
        self.events: deque[Ticket] = deque()
        self.sequence = 0
        self.fault = ""

    @property
    def idle(self) -> bool:
        with self.lock:
            return not self.tickets

    def send(self, client, goal, tag=None) -> Ticket:
        with self.lock:
            if self.fault:
                raise RuntimeError(self.fault)
            self.sequence += 1
            ticket = Ticket(self.sequence, tag, client, self.clock())
            self.tickets[ticket.number] = ticket
            try:
                future = client.send_goal_async(goal)
                future.add_done_callback(lambda f: self._accepted(ticket, f))
            except Exception as exc:
                # Transport failure does not prove that the server did not act.
                self.fault = f"send_goal outcome unknown: {exc}"
                ticket.error = self.fault
            return ticket

    def _accepted(self, ticket, future):
        with self.lock:
            try:
                ticket.handle = future.result()
                if ticket.handle is None or not ticket.handle.accepted:
                    ticket.error = "goal rejected"
                    self._finish(ticket)
                    return
                ticket.accepted = True
                ticket.handle.get_result_async().add_done_callback(
                    lambda f: self._result(ticket, f))
                if ticket.cancel_requested:
                    self._cancel(ticket)
            except Exception as exc:
                self.fault = f"goal acceptance/result request failed: {exc}"
                ticket.error = self.fault

    def _result(self, ticket, future):
        with self.lock:
            try:
                wrapped = future.result()
                ticket.status = wrapped.status
                ticket.result = wrapped.result
                self._finish(ticket)
            except Exception as exc:
                self.fault = f"terminal result unavailable: {exc}"
                ticket.error = self.fault

    def _finish(self, ticket):
        ticket.done = True
        self.tickets.pop(ticket.number, None)
        self.events.append(ticket)

    def _cancel(self, ticket):
        if ticket.handle is not None and ticket.cancel_sent_at is None and not ticket.done:
            ticket.cancel_sent_at = self.clock()
            try:
                ticket.handle.cancel_goal_async().add_done_callback(
                    lambda f: self._cancel_response(ticket, f))
            except Exception as exc:
                self.fault = f"cancel transport failed: {exc}"

    def _cancel_response(self, ticket, future):
        try:
            future.result()
            # ACCEPT/REJECT is not a terminal result. Keep waiting in either case.
        except Exception as exc:
            with self.lock:
                if not ticket.done:
                    self.fault = f"cancel response unavailable: {exc}"

    def cancel(self, ticket):
        with self.lock:
            ticket.cancel_requested = True
            self._cancel(ticket)

    def cancel_all(self):
        with self.lock:
            for ticket in list(self.tickets.values()):
                self.cancel(ticket)

    def check_timeouts(self, acceptance_timeout=5.0, cancel_timeout=5.0):
        with self.lock:
            now = self.clock()
            for ticket in list(self.tickets.values()):
                if ticket.accepted:
                    if ticket.client.server_is_ready():
                        ticket.server_lost_at = None
                    elif ticket.server_lost_at is None:
                        ticket.server_lost_at = now
                    elif now-ticket.server_lost_at > 2.0:
                        self.fault = "action server disappeared with a live goal"
                        self.cancel(ticket)
                if ticket.handle is None and now - ticket.sent_at > acceptance_timeout:
                    self.fault = "goal acceptance timed out; motion ownership unknown"
                    self.cancel(ticket)
                if (ticket.cancel_sent_at is not None
                        and now - ticket.cancel_sent_at > cancel_timeout):
                    self.fault = "goal cancellation did not reach terminal state"
            return self.fault

    def take_events(self):
        with self.lock:
            result = list(self.events)
            self.events.clear()
            return result


def worker_status(gate: Gate | None, *, idle: bool, healthy: bool, moving=False) -> str:
    return json.dumps({
        "session": gate.session if gate else "", "epoch": gate.epoch if gate else -1,
        "enabled": bool(gate and gate.enabled), "idle": bool(idle),
        "healthy": bool(healthy), "moving": bool(moving),
    }, separators=(",", ":"))


def status_matches(text: str, gate: Gate, *, require_idle=False) -> bool:
    try:
        obj = json.loads(text)
        return (obj["session"] == gate.session and obj["epoch"] == gate.epoch
                and obj["enabled"] is gate.enabled and obj["healthy"] is True
                and (not require_idle or obj["idle"] is True))
    except (ValueError, TypeError, KeyError):
        return False
