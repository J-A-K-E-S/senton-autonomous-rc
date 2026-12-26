#!/usr/bin/env python3
"""Drive the simulated SENTON with a PS5 controller from Windows, through WSL.

WSL cannot see the controller, but a Windows browser can. This script serves a
small web page. The page reads the controller and sends the stick positions
back here, and this script turns them into ROS 2 drive commands.

Run in WSL:           python3 ps5_drive.py
Open in Edge/Chrome:  http://localhost:8765
"""
import json
import math
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from rclpy.parameter import Parameter

PORT = 8765
TOPIC = "/ackermann_controller/reference"
WHEELBASE = 0.327      # metres
MAX_SPEED = 0.8        # metres per second
MAX_STEERING = 0.40    # radians, just inside the model's 0.5 wheel limit
TIMEOUT = 0.4          # stop if the page goes quiet for this long, in seconds

PAGE = """<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8"><title>SENTON drive</title>
<style>
body{font:18px system-ui;margin:24px;background:#16181d;color:#eee}
b{color:#ff9a4d} #s{font-size:24px;margin:16px 0}
</style></head><body>
<h2>SENTON drive</h2>
<div id="s">Starting...</div>
<p><b>PS5:</b> hold L1 (or R1), left stick = speed, right stick = steering.</p>
<p><b>Keyboard:</b> click this page, then hold W / S and A / D.</p>
<p>Keep this window visible, beside Gazebo.</p>
<h3>What the browser sees</h3><pre id="d">nothing yet</pre>
<script>
const keys = new Set();
addEventListener('keydown', e => keys.add(e.key.toLowerCase()));
addEventListener('keyup', e => keys.delete(e.key.toLowerCase()));
addEventListener('blur', () => keys.clear());
const dead = v => Math.abs(v) < 0.08 ? 0 : v;
let busy = false;
setInterval(async () => {
  if (busy) return;
  // Windows can list several controllers, so use whichever has L1 or R1 held
  const pads = [...navigator.getGamepads()].filter(p => p && p.connected);
  const down = (p, i) => Boolean(p.buttons[i] && p.buttons[i].pressed);
  const pad = pads.find(p => down(p, 4) || down(p, 5));
  let speed = 0, steer = 0, mode = 'No controller yet: press any button on it';
  if (pads.length) mode = 'Controller found: hold L1 to drive';
  if (pad) {
    mode = 'Driving';
    speed = -dead(pad.axes[1] || 0); steer = -dead(pad.axes[2] || 0);
  }
  document.getElementById('d').textContent = pads.map(p =>
    p.index + ': ' + p.id + '\\n   layout: ' + (p.mapping || 'unknown') +
    '\\n   buttons pressed: ' + (p.buttons.map((b, i) => b.pressed ? i : -1)
      .filter(i => i >= 0).join(', ') || 'none') +
    '\\n   sticks: ' + p.axes.map(a => a.toFixed(2)).join('  ')).join('\\n\\n');
  const on = k => keys.has(k) ? 1 : 0;
  if (on('w') || on('s')) {
    mode = 'Driving with the keyboard';
    speed = on('w') - on('s'); steer = on('a') - on('d');
  }
  busy = true;
  try {
    await fetch('/drive', {method: 'POST', body: JSON.stringify({speed, steer}),
                           signal: AbortSignal.timeout(500)});
  } catch (e) { mode = 'Lost the script: is it still running in WSL?'; }
  busy = false;
  document.getElementById('s').textContent =
    mode + '  |  speed ' + speed.toFixed(2) + '  steering ' + steer.toFixed(2);
}, 50);
</script></body></html>"""

lock = threading.Lock()
latest = {"speed": 0.0, "steer": 0.0, "time": 0.0}


def clamp(value):
    value = float(value)
    return max(-1.0, min(1.0, value)) if math.isfinite(value) else 0.0


class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        body = PAGE.encode()
        self.send_response(200)
        self.send_header("Content-Type", "text/html; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_POST(self):
        try:
            data = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
            speed, steer = clamp(data["speed"]), clamp(data["steer"])
        except (KeyError, TypeError, ValueError):
            self.send_error(400)
            return
        with lock:
            latest.update(speed=speed, steer=steer, time=time.monotonic())
        self.send_response(204)
        self.end_headers()

    def log_message(self, *args):
        pass


def drive_command():
    """Return (speed, yaw rate) using the kinematic bicycle model."""
    with lock:
        if time.monotonic() - latest["time"] > TIMEOUT:
            return 0.0, 0.0
        speed = latest["speed"] * MAX_SPEED
        steering = latest["steer"] * MAX_STEERING
    return speed, speed * math.tan(steering) / WHEELBASE


def main():
    rclpy.init()
    node = Node("ps5_drive",
                parameter_overrides=[Parameter("use_sim_time", value=True)])
    publisher = node.create_publisher(TwistStamped, TOPIC, 10)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

    server = ThreadingHTTPServer(("127.0.0.1", PORT), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    print(f"Open http://localhost:{PORT} in Edge or Chrome on Windows. Ctrl+C to stop.")

    try:
        while rclpy.ok():
            msg = TwistStamped()
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.header.frame_id = "base_link"
            msg.twist.linear.x, msg.twist.angular.z = drive_command()
            publisher.publish(msg)
            time.sleep(0.05)
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
