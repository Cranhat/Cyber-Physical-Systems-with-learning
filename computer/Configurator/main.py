"""Robot settings page, talks to the robot through robot_bridge (ROS 2).

  computer/scripts/ros.cmd config      (Docker, while the bridge runs)
  ./computer/scripts/ros.sh config     (Linux)
then open http://localhost:8000
"""
import argparse
import threading
from pathlib import Path

import rclpy
import uvicorn
from fastapi import FastAPI, HTTPException
from fastapi.responses import FileResponse
from rclpy.executors import MultiThreadedExecutor

from bridge import Bridge, BridgeError
from settings import MAX_KEY_LENGTH, format_value, is_float, load_float_keys, parse_value

here = Path(__file__).parent
parser = argparse.ArgumentParser()
parser.add_argument("--host", default="127.0.0.1", help="0.0.0.0 inside Docker")
parser.add_argument("--port", type=int, default=8000, help="web page port")
parser.add_argument("--default-config", default=here.parent.parent / "robot/main/ConfigurationReader/defaultConfig.hh",
                    help="robot defaultConfig.hh, tells which settings are floats")
args = parser.parse_args()
load_float_keys(args.default_config)

rclpy.init()
bridge = Bridge()
executor = MultiThreadedExecutor()
executor.add_node(bridge)
threading.Thread(target=executor.spin, daemon=True).start()

app = FastAPI()


def settings_list(settings):
    return [
        {
            "key": key,
            "value": format_value(key, bits),
            "type": "float" if is_float(key, bits) else "int",
            "editable": len(key) <= MAX_KEY_LENGTH,
        }
        for key, bits in sorted(settings.items(), key=lambda kv: kv[0].lower())
    ]


@app.get("/")
def page():
    return FileResponse(here / "index.html")


@app.get("/api/status")
def status():
    return bridge.state()


@app.post("/api/debug")
def debug():
    try:
        return settings_list(bridge.enter_debug())
    except BridgeError as e:
        raise HTTPException(503, str(e))


@app.post("/api/configure")
def configure(changes: dict[str, str]):
    # check everything first, nothing is sent when one value is wrong
    errors, values = [], {}
    for key, text in changes.items():
        if key not in bridge.settings:
            errors.append(f"{key}: unknown setting")
        elif len(key) > MAX_KEY_LENGTH:
            errors.append(f"{key}: longer than {MAX_KEY_LENGTH} characters, robot cannot store it")
        else:
            try:
                values[key] = parse_value(key, bridge.settings[key], text)
            except ValueError as e:
                errors.append(str(e))
    if errors:
        raise HTTPException(400, "\n".join(errors))

    failed = [f"{key}: {reason}" for key, bits in values.items() if (reason := bridge.configure(key, bits))]
    if failed:
        raise HTTPException(502, "\n".join(failed))
    return settings_list(bridge.settings)


@app.post("/api/reboot")
def reboot():
    try:
        bridge.reboot()
    except BridgeError as e:
        raise HTTPException(503, str(e))
    return {"ok": True}


if __name__ == "__main__":
    print(f"settings page: http://localhost:{args.port}")
    try:
        uvicorn.run(app, host=args.host, port=args.port)
    finally:
        executor.shutdown()
        rclpy.try_shutdown()
