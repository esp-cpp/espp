#!/usr/bin/env python3
"""Wheel smoke test: import espp and assert the RTPS RMI/AMI binding surface is
exposed. Used by cibuildwheel (see pyproject.toml [tool.cibuildwheel]).

This is a binding-presence check, not a functional round-trip - a full in-process
demo needs multicast discovery and lives in the dockerised interop harness (see
python/rtps_rpc_demo.py). Catches a dropped/renamed binding after a build change.
"""

import re
import sys

import espp

p = espp.RtpsParticipant

methods = [
    # pub/sub
    "add_writer", "add_reader", "publish",
    # a new interface address (issue #973)
    "set_interface_address",
    # services (RMI) - ROS 2 + native
    "add_service_server", "add_service_client",
    "add_native_service_server", "add_native_service_client",
    # actions (AMI) - ROS 2 + native
    "add_action_server", "add_action_client",
    "add_native_action_server", "add_native_action_client",
]
classes = [
    "ServiceClient", "ActionClient", "ActionGoalHandle",
    "NativeServiceClient", "NativeActionClient", "NativeGoalHandle",
]

# Methods on the client / goal-handle classes (the full client call surface).
class_methods = {
    "ServiceClient": ["call", "call_async", "call_future", "pending_count", "server_count"],
    "NativeServiceClient": ["call", "call_async", "call_future", "pending_count"],
    "ActionClient": ["send_goal", "cancel_goal"],
    "NativeActionClient": ["send_goal", "cancel_goal"],
    "ActionGoalHandle": ["goal", "publish_feedback", "succeed", "abort", "canceled", "is_canceling"],
    "NativeGoalHandle": ["goal", "publish_feedback", "succeed", "abort", "canceled", "is_canceling"],
}

missing = [m for m in methods if not hasattr(p, m)] + [c for c in classes if not hasattr(p, c)]
for cls, method_names in class_methods.items():
    handle = getattr(p, cls, None)
    missing += [f"{cls}.{m}" for m in method_names if handle is None or not hasattr(handle, m)]

# Keyword arguments added later (pybind11 puts the signature in the docstring).
kwargs = {
    "Config": ["receive_workers", "receive_worker_task", "reactor_task", "job_retry_task",
               "protocol_task", "reply_hold_task"],
    "add_action_server": ["max_goals_in_flight", "execute_workers", "execute_task", "result_timeout",
                          "unknown_goal_response"],
    "add_native_action_server": ["max_goals_in_flight", "execute_workers", "execute_task"],
    "add_service_client": ["request_timeout", "max_pending_requests"],
    "add_native_service_client": ["request_timeout", "max_pending_requests"],
    "add_action_client": ["request_timeout"],
}
for name, args in kwargs.items():
    target = p.Config.__init__ if name == "Config" else getattr(p, name, None)
    doc = (target.__doc__ if target is not None else None) or ""
    # pybind11 renders the signature on the first line, "name: type = default"
    # per argument (none of these is overloaded, which would list one
    # signature per line instead); the prose below it may mention an argument
    # that was dropped from the signature, so only the signature counts.
    signature = doc.splitlines()[0] if doc else ""
    missing += [f"{name}({a}=)" for a in args if re.search(rf"\b{a}:", signature) is None]

if missing:
    print("espp RTPS binding surface INCOMPLETE, missing:", missing, file=sys.stderr)
    sys.exit(1)

print(f"espp {espp.__version__}: RTPS pub/sub + RMI/AMI (services, actions, native) bindings ok")
