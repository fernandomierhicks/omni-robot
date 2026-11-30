"""One console verb on a running stack (WSL, the ROS env, its ROS_DOMAIN_ID): python3 console_cmd.py VERB '{json args}'."""
import json
import sys

import rclpy
from omni_interfaces.srv import ConsoleCommand

rclpy.init()
n = rclpy.create_node("loc_console_cmd")
c = n.create_client(ConsoleCommand, "/console/command")
if not c.wait_for_service(timeout_sec=30):
    sys.exit("no /console/command")
f = c.call_async(ConsoleCommand.Request(verb=sys.argv[1], args=sys.argv[2] if len(sys.argv) > 2 else "{}"))
rclpy.spin_until_future_complete(n, f, timeout_sec=60)
r = f.result()
print(json.dumps(dict(ok=r.ok, message=r.message)) if r else "no answer")
