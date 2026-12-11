#!/usr/bin/env python3
"""Raspberry Pi motion controller: Flask supervisory layer + UDP command path."""
import json
import logging
import os
import signal
import socket
import threading
import time

from flask import Flask, jsonify, request

from motor_controller import MotorController
from safety_watchdog import SafetySupervisor
from udp_receiver import UdpReceiver, validate

HERE = os.path.dirname(os.path.abspath(__file__))
with open(os.path.join(HERE, "motor_config.json")) as f:
    cfg = json.load(f)

net, saf = cfg["network"], cfg["safety"]
motors = MotorController(cfg)
sup = SafetySupervisor(saf["cmd_timeout_ms"])
stop_evt = threading.Event()
t_start = time.monotonic()


def control_loop():
    period = 1.0 / saf["control_hz"]
    last_state = None
    while not stop_evt.is_set():
        t0 = time.monotonic()
        snap = sup.snapshot()
        if snap["state"] != last_state:
            print(f"[AMR] State: {last_state} -> {snap['state']} ({snap['reason']})", flush=True)
            last_state = snap["state"]
        cmd = sup.active_command()
        if cmd is None or cmd["safety"] == "STOP":
            motors.hard_stop()
        else:
            left, right = motors.mix(cmd["linear_x"], cmd["angular_z"], cmd["safety"])
            motors.drive(left, right)
        stop_evt.wait(max(0.0, period - (time.monotonic() - t0)))
    motors.hard_stop()


def telemetry_packet():
    s = sup.snapshot()
    return {
        "ack_seq": s["last_seq"], "status": s["state"], "reason": s["reason"],
        "left_pwm": round(motors.duty_left * 100), "right_pwm": round(motors.duty_right * 100),
        "watchdog": "TIMEOUT" if s["reason"] == "TIMEOUT" else "OK",
        "fault": s["state"] == "ESTOP",
        "uptime_s": round(time.monotonic() - t_start, 1),
    }


def telemetry_loop():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    period = 1.0 / saf["telemetry_hz"]
    while not stop_evt.wait(period):
        peer = sup.snapshot()["peer"]
        dest_ip = net.get("jetson_ip") or (peer[0] if peer else None)
        if not dest_ip:
            continue
        try:
            sock.sendto(json.dumps(telemetry_packet()).encode(), (dest_ip, net["telemetry_port"]))
        except OSError:
            pass


app = Flask(__name__)
logging.getLogger("werkzeug").setLevel(logging.WARNING)

TUNABLE = {
    "pwm": {"min_duty": (0.0, 1.0), "max_duty": (0.0, 1.0)},
    "safety": {"warn_scale": (0.0, 1.0)},
    "kinematics": {"max_linear_mps": (0.01, 5.0), "max_angular_rps": (0.01, 10.0)},
}

STATUS_PAGE = """<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1"><title>AMR Motor Controller</title>
<style>body{font-family:system-ui,sans-serif;margin:1.5rem;max-width:40rem}
pre{background:#f2f2f2;padding:1rem;border-radius:8px;overflow-x:auto}
button{font-size:1.1rem;padding:.6rem 1.2rem;margin-right:.5rem;border-radius:8px;border:0;cursor:pointer}
#e{background:#c62828;color:#fff}#r{background:#455a64;color:#fff}</style></head><body>
<h2>AMR Motor Controller</h2><p id="st">connecting…</p>
<button id="e" onclick="post('/api/estop')">E-STOP</button>
<button id="r" onclick="post('/api/estop/reset')">Reset E-Stop</button>
<pre id="j"></pre><script>
async function post(p){await fetch(p,{method:'POST'});}
async function tick(){try{const s=await (await fetch('/api/status')).json();
document.getElementById('st').textContent=s.state+' ('+s.reason+')  L '+s.left_pwm+'%  R '+s.right_pwm+'%';
document.getElementById('j').textContent=JSON.stringify(s,null,2);}catch(e){
document.getElementById('st').textContent='controller unreachable';}}
setInterval(tick,500);tick();</script></body></html>"""


@app.get("/")
def index():
    return STATUS_PAGE


@app.get("/api/health")
def health():
    return jsonify(ok=True)


@app.get("/api/status")
def status():
    s = sup.snapshot()
    t = telemetry_packet()
    s.update(left_pwm=t["left_pwm"], right_pwm=t["right_pwm"], uptime_s=t["uptime_s"],
             udp_rejected=rx.rejected if rx else None)
    return jsonify(s)


@app.post("/api/estop")
def estop():
    sup.trigger_estop("HTTP_ESTOP")
    motors.hard_stop()
    return jsonify(ok=True, state=sup.snapshot()["state"])


@app.post("/api/estop/reset")
def estop_reset():
    ok = sup.reset_estop()
    return jsonify(ok=ok, state=sup.snapshot()["state"])


@app.post("/api/cmd")
def http_cmd():
    """Bench testing only: same JSON as UDP. Stop the Jetson bridge first."""
    msg, err = validate(request.get_data())
    if err:
        return jsonify(ok=False, error=err), 400
    ok = sup.accept(msg, (request.remote_addr, 0))
    return jsonify(ok=ok, state=sup.snapshot()["state"])


@app.route("/api/config", methods=["GET", "PATCH"])
def config():
    if request.method == "PATCH":
        body = request.get_json(silent=True) or {}
        for section, values in body.items():
            if section not in TUNABLE or not isinstance(values, dict):
                return jsonify(ok=False, error=f"not tunable: {section}"), 400
            for key, val in values.items():
                bounds = TUNABLE[section].get(key)
                if bounds is None or type(val) not in (int, float) or not bounds[0] <= val <= bounds[1]:
                    return jsonify(ok=False, error=f"bad value: {section}.{key}"), 400
        for section, values in body.items():
            cfg[section].update({k: float(v) for k, v in values.items()})
        if cfg["pwm"]["min_duty"] >= cfg["pwm"]["max_duty"]:
            return jsonify(ok=False, error="min_duty must be < max_duty", config=cfg), 400
    return jsonify(ok=True, config={k: cfg[k] for k in TUNABLE})


rx = None


def _shutdown(*_):
    raise SystemExit(0)


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, _shutdown)
    rx = UdpReceiver(net["udp_bind_ip"], net["cmd_port"], sup.accept, net.get("allowed_sources"))
    rx.start()
    ctrl_thread = threading.Thread(target=control_loop, name="control", daemon=True)
    tel_thread = threading.Thread(target=telemetry_loop, name="telemetry", daemon=True)
    ctrl_thread.start()
    tel_thread.start()
    try:
        app.run(host=net["http_host"], port=net["http_port"], threaded=True, use_reloader=False)
    finally:
        stop_evt.set()
        rx.stop()
        ctrl_thread.join(timeout=1.0)
        tel_thread.join(timeout=1.0)
        motors.hard_stop()
        motors.close()
