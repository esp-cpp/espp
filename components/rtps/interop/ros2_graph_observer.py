#!/usr/bin/env python3
"""Log which participants publish on a topic, as one long-lived ROS 2 node sees it.

Used by the interop harness to prove that a peer's old identity (a restarted
or readdressed participant's previous GUID) is disposed rather than left to
its lease. The ROS 2 daemon cannot do that for two stacks at once: there is one
daemon per ROS_DOMAIN_ID, whatever RMW_IMPLEMENTATION a client sets, so a
second `ros2 daemon start` reuses the first. One observer per RMW (started
with that RMW_IMPLEMENTATION) gives each stack its own view.

Prints one line whenever the set of publishers changes (and once at start):
    GRAPH <unix time> <count> <prefixes>
<prefixes> lists each publisher's GUID prefix (the first 12 bytes of its
endpoint gid) in hex, sorted and comma-separated, or "-" when there is none.
A disposed identity disappears from the set; a new one appears with another
prefix.

Usage: ros2_graph_observer.py TOPIC [--seconds S] [--period S]
"""

import argparse
import sys
import time

import rclpy


def parse_args(argv: list[str]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Log the GUID prefixes of a topic's publishers whenever they change."
    )
    parser.add_argument("topic")
    parser.add_argument("--seconds", type=float, default=300.0, help="how long to observe")
    parser.add_argument("--period", type=float, default=0.25, help="seconds between looks")
    return parser.parse_args(argv)


def prefixes(node, topic: str) -> str:
    found = sorted(
        bytes(info.endpoint_gid[:12]).hex() for info in node.get_publishers_info_by_topic(topic)
    )
    return f"{len(found)} {','.join(found) if found else '-'}"


def main() -> int:
    args = parse_args(sys.argv[1:])
    rclpy.init()
    node = rclpy.create_node("graph_observer")
    start = time.time()
    last = None
    while time.time() - start < args.seconds:
        # spinning keeps the node's graph events flowing on every RMW
        rclpy.spin_once(node, timeout_sec=args.period)
        now = prefixes(node, args.topic)
        if now != last:
            print(f"GRAPH {time.time():.3f} {now}", flush=True)
            last = now
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
