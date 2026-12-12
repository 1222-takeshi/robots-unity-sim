#!/usr/bin/env python3
"""ROS-TCP-Endpoint を、executor だけ差し替えて起動する（Endpoint のソースは変えない）。
  ENDPOINT_EXECUTOR=mt（上流と同じ MultiThreadedExecutor）| st（SingleThreadedExecutor）| events（rclpy.experimental.EventsExecutor）
  引数は default_server_endpoint と同じ（--ros-args -p ROS_IP:=... -p ROS_TCP_PORT:=...）
"""
import os, sys, rclpy
import ros_tcp_endpoint.server as srv
from rclpy.executors import SingleThreadedExecutor
kind = os.environ.get("ENDPOINT_EXECUTOR", "mt")
if kind not in ("mt", "st", "events"):
    sys.exit(f"[endpoint_exec] unknown ENDPOINT_EXECUTOR={kind!r} (use mt, st or events)")
if kind == "st":
    srv.MultiThreadedExecutor = lambda num_threads=None: SingleThreadedExecutor()
elif kind == "events":
    from rclpy.experimental import EventsExecutor
    srv.MultiThreadedExecutor = lambda num_threads=None: EventsExecutor()
from ros_tcp_endpoint.default_server_endpoint import main
print(f"[endpoint_exec] executor={kind}", flush=True)
main()
