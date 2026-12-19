#!/usr/bin/env python3
#
# MIT License
#
# Copyright (c) 2026 NUbots
#
# This file is part of the NUbots codebase.
# See https://github.com/NUbots/NUbots for further info.
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in all
# copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
# SOFTWARE.
#
"""
Runs ON the robot: streams the left and right head cameras to NUmote over TCP.

The phone-app video stream (port 51111) only carries one camera, and DDS doesn't reach the
laptop, so this subscribes to both ROS 2 camera topics locally and forwards them as JPEGs.

Wire format, repeated per message:  <u8 stream id> <u32 LE length> <payload>
Stream ids: 0 = left camera JPEG, 1 = right camera JPEG, 2 = raw 16-bit depth PNG, 3 = detections JSON.

Run on the robot (the env vars match the robot's own camera process, otherwise no frames arrive):
	source /opt/ros/humble/setup.bash
	source <soccer agent dir>/vision_interface/share/vision_interface/local_setup.bash  # message type for the detections
	export RMW_IMPLEMENTATION=rmw_fastrtps_cpp RMW_FASTRTPS_USE_QOS_FROM_XML=0 \
		FASTRTPS_DEFAULT_PROFILES_FILE=/opt/booster/config/dds_configs/single-board_configs/fastdds_profile.xml
	export NUMOTE_STRONG_KICK_TOKEN='<same-long-random-value-configured-on-the-laptop>'
	python3 k1_camera_relay.py [port] [jpeg_quality]

The camera port is unauthenticated and read-only. An optional robot-action port accepts HMAC-authenticated kick and dance commands; keep the robot on a trusted network.
"""
import hashlib
import hmac
import json
import math
import os
import random
import socket
import struct
import sys
import threading
import time

import cv2
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from vision_interface.msg import Detections

TOPICS = ("/boostercamera/head/rgb", "/boostercamera/head/right/rgb")  # index = camera id = stream id
DEPTH_TOPIC = "/boostercamera/head/depth"
DETECTIONS_TOPIC = "/booster_vision/detection"
DEPTH_STREAM = len(TOPICS)
DETECTIONS_STREAM = DEPTH_STREAM + 1
PORT = int(sys.argv[1]) if len(sys.argv) > 1 else 51120
QUALITY = int(sys.argv[2]) if len(sys.argv) > 2 else 80  # 98 doubled CPU and Wi-Fi use for no visible gain
STRONG_KICK_PORT = int(os.environ.get("NUMOTE_STRONG_KICK_PORT", "51121"))
STRONG_KICK_TOKEN = os.environ.get("NUMOTE_STRONG_KICK_TOKEN", "")
SDK_DOMAIN_ID = int(os.environ.get("NUMOTE_BOOSTER_SDK_DOMAIN_ID", "0"))
SDK_NETWORK_INTERFACE = os.environ.get("NUMOTE_BOOSTER_SDK_NETWORK_INTERFACE", "lo")
SDK_ROBOT_NAME = os.environ.get("NUMOTE_BOOSTER_SDK_ROBOT_NAME", "")
K1_DANCE_CHOICES = (
    ("Arabic Dance", "kArbicDance"),
    ("Michael Dance 1", "kMichaelDance1"),
    ("Michael Dance 2", "kMichaelDance2"),
    ("Michael Dance 3", "kMichaelDance3"),
    ("Shan He Gu Ren Dance", "kShanHeGuRenDance"),
    ("Gai Ge Chun Feng Dance", "kGaiGeChunFengDance"),
    ("Michael Dance 1 + 2", "kMichaelDance1And2"),
)
K1_DANGEROUS_DANCE_CHOICES = (  # big whole-body moves; only reachable through their own command
    ("Boxing Style Kick", "kBoxingStyleKick"),
    ("Roundhouse Kick", "kRoundhouseKick"),
)
DANCE_COMMANDS = {"dance": K1_DANCE_CHOICES, "dangerous_dance": K1_DANGEROUS_DANCE_CHOICES}
# RotateHead's documented range; the robot side enforces it whatever the host sends
HEAD_YAW_LIMIT = 0.785  # rad, positive looks left
HEAD_PITCH_MIN, HEAD_PITCH_MAX = -0.3, 1.0  # rad, positive looks down
HEAD_STREAM_TIMEOUT = 1.0  # s without a target ends the stream; the head holds its last angle

latest = [None] * (DETECTIONS_STREAM + 1)  # (sequence, packet) per stream
seq = 0
cond = threading.Condition()
clients = 0
depth_wanted = {}  # conn -> whether that client wants depth; a client that never says wants it
sdk_lock = threading.Lock()
sdk_client = None
nonce_lock = threading.Lock()
used_nonces = {}


def to_bgr(msg):
    data = np.frombuffer(msg.data, dtype=np.uint8)
    if msg.encoding == "nv12":
        yuv = data.reshape(msg.height * 3 // 2, msg.step)[:, : msg.width]
        return cv2.cvtColor(yuv, cv2.COLOR_YUV2BGR_NV12)
    channels = 3 if msg.encoding in ("rgb8", "bgr8") else 1
    img = data.reshape(msg.height, msg.step)[:, : msg.width * channels].reshape(msg.height, msg.width, channels)
    return cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if msg.encoding == "rgb8" else img


def on_depth(msg):
    # depth is the costliest stream to encode and send, so skip it unless a client wants it
    if not any(depth_wanted.values()):
        return
    try:
        if msg.encoding != "mono16":
            raise ValueError(f"unsupported depth encoding {msg.encoding}")
        depth = np.frombuffer(msg.data, dtype=np.uint16).reshape(msg.height, msg.step // 2)[:, : msg.width]
        ok, png = cv2.imencode(
            ".png", np.ascontiguousarray(depth), [cv2.IMWRITE_PNG_COMPRESSION, 1]
        )  # lossless; low level to spare the robot's CPU
    except Exception as e:
        print(f"depth: can't encode {msg.encoding} {msg.width}x{msg.height}: {e}", flush=True)
        return
    if ok:
        publish(DEPTH_STREAM, png.tobytes())


def publish(stream, payload):
    global seq
    packet = struct.pack("<BI", stream, len(payload)) + payload
    with cond:
        seq += 1
        latest[stream] = (seq, packet)
        cond.notify_all()


def on_image(stream, to_bgr_image):
    def callback(msg):
        if not clients:  # don't spend CPU encoding when nobody is watching
            return
        try:
            ok, jpeg = cv2.imencode(".jpg", to_bgr_image(msg), [cv2.IMWRITE_JPEG_QUALITY, QUALITY])
        except Exception as e:
            print(f"stream {stream}: can't encode {msg.encoding} {msg.width}x{msg.height}: {e}", flush=True)
            return
        if ok:
            publish(stream, jpeg.tobytes())

    return callback


def on_detections(msg):
    if not clients:
        return
    objects = [
        {"label": o.label, "confidence": o.confidence, "box": [o.xmin, o.ymin, o.xmax, o.ymax]}
        for o in msg.detected_objects
    ]
    publish(DETECTIONS_STREAM, json.dumps(objects, separators=(",", ":")).encode())


def read_client_requests(conn):
    """A client may send single bytes: 1 to receive depth, 0 to stop. Older hosts send nothing."""
    try:
        while byte := conn.recv(1):
            wanted = byte != b"\x00"
            with cond:
                if conn not in depth_wanted:  # the client already disconnected
                    return
                changed = depth_wanted[conn] != wanted
                depth_wanted[conn] = wanted
            if changed:
                print(f"depth {'on' if wanted else 'off'} for a client", flush=True)
    except OSError:
        pass


def serve_client(conn, addr):
    global clients
    sent = [0] * len(latest)
    with cond:
        clients += 1
        depth_wanted[conn] = True
    threading.Thread(target=read_client_requests, args=(conn,), daemon=True).start()
    print(f"client {addr[0]} connected", flush=True)
    try:
        while True:
            with cond:
                cond.wait_for(lambda: any(f and f[0] > s for f, s in zip(latest, sent)), timeout=5)
                pending = [(cam, f) for cam, (f, s) in enumerate(zip(latest, sent)) if f and f[0] > s]
            for cam, (frame_seq, _) in pending:
                sent[cam] = frame_seq
            # a slow client only ever gets the newest frame per camera, never a backlog
            conn.sendall(b"".join(packet for _, (_, packet) in pending))
    except OSError:
        pass
    finally:
        with cond:
            clients -= 1
            depth_wanted.pop(conn, None)
        conn.close()
        print(f"client {addr[0]} disconnected", flush=True)


def accept_loop(server):
    while True:
        conn, addr = server.accept()
        conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        threading.Thread(target=serve_client, args=(conn, addr), daemon=True).start()


def authorize_strong_kick(request):
    if not STRONG_KICK_TOKEN:
        return False, "robot-action relay is not configured"
    command = request.get("command")
    if command not in ("shoot", "head_stream") and command not in DANCE_COMMANDS:
        return False, "unsupported command"

    timestamp = request.get("timestamp")
    nonce = request.get("nonce")
    signature = request.get("signature")
    if type(timestamp) is not int or not isinstance(nonce, str) or not isinstance(signature, str):
        return False, "invalid request"
    if abs(time.time() - timestamp) > 30:
        return False, "request expired"

    signed_data = f"{command}\n{timestamp}\n{nonce}".encode()
    expected = hmac.new(STRONG_KICK_TOKEN.encode(), signed_data, hashlib.sha256).hexdigest()
    if not hmac.compare_digest(signature, expected):
        return False, "invalid signature"

    now = time.time()
    with nonce_lock:
        for used_nonce, used_at in tuple(used_nonces.items()):
            if now - used_at > 60:
                del used_nonces[used_nonce]
        if nonce in used_nonces:
            return False, "request already used"
        used_nonces[nonce] = now
    return True, ""


def get_sdk_client():
    global sdk_client
    if sdk_client is None:
        import booster_robotics_sdk_python as sdk

        sdk.ChannelFactory.Instance().Init(SDK_DOMAIN_ID, SDK_NETWORK_INTERFACE)
        client = sdk.B1LocoClient()
        if SDK_ROBOT_NAME:
            client.InitWithName(SDK_ROBOT_NAME)
        else:
            client.Init()
        if not client.WaitForService(5000):
            raise RuntimeError("Booster SDK locomotion service was not found")
        sdk_client = (sdk, client)
    return sdk_client


def execute_strong_kick():
    with sdk_lock:
        sdk, client = get_sdk_client()
        status = client.SendApiRequest(sdk.LocoApiId.kShoot, "")
        if status != 0:
            raise RuntimeError(f"Booster SDK rejected kShoot (status {status})")


def execute_random_dance(choices):
    dance_name, dance_enum_name = random.choice(choices)
    print(f"dance selected: {dance_name} ({dance_enum_name})", flush=True)
    with sdk_lock:
        sdk, client = get_sdk_client()
        dance_id = int(getattr(sdk.WholeBodyDanceId, dance_enum_name))
        params = json.dumps({"dance_id": dance_id}, separators=(",", ":"))
        status = client.SendApiRequest(sdk.LocoApiId.kWholeBodyDance, params)
        if status != 0:
            raise RuntimeError(f"Booster SDK rejected {dance_name} (status {status})")
    return dance_name


def stream_head(conn, stream, addr):
    """After an authorized head_stream request: one JSON line per target, {"yaw": rad, "pitch": rad},
    in RotateHead's convention (positive yaw looks left, positive pitch looks down)."""
    conn.sendall(b'{"success":true}\n')
    conn.settimeout(HEAD_STREAM_TIMEOUT)
    print(f"head stream started from {addr[0]}", flush=True)
    last_error = None
    try:
        while True:
            line = stream.readline(256)
            if not line:
                break
            target = json.loads(line)
            yaw, pitch = float(target["yaw"]), float(target["pitch"])
            if not (math.isfinite(yaw) and math.isfinite(pitch)):
                raise ValueError("non-finite head target")
            yaw = max(-HEAD_YAW_LIMIT, min(HEAD_YAW_LIMIT, yaw))
            pitch = max(HEAD_PITCH_MIN, min(HEAD_PITCH_MAX, pitch))
            with sdk_lock:
                _, client = get_sdk_client()
                status = client.RotateHead(pitch, yaw)
            error = f"status {status}" if status else None
            if error != last_error:  # once per change, not 20 times a second
                print(f"RotateHead {'rejected: ' + error if error else 'accepted'}", flush=True)
                last_error = error
    except socket.timeout:
        print("head stream timed out; holding the last angle", flush=True)
    except Exception as e:
        print(f"head stream from {addr[0]} failed: {e}", flush=True)
    print(f"head stream from {addr[0]} ended", flush=True)


def serve_command_client(conn, addr):
    with conn:
        conn.settimeout(8)
        try:
            with conn.makefile("rb") as stream:
                line = stream.readline(4097)
                if not line or len(line) > 4096:
                    raise ValueError("invalid request size")
                request = json.loads(line)
                if not isinstance(request, dict):
                    raise ValueError("invalid request")
                authorized, error = authorize_strong_kick(request)
                if not authorized:
                    raise PermissionError(error)
                if request["command"] == "head_stream":
                    conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                    stream_head(conn, stream, addr)
                    return
            command = request["command"]
            if command == "shoot":
                execute_strong_kick()
                response = {"success": True}
            else:
                dance_name = execute_random_dance(DANCE_COMMANDS[command])
                response = {"success": True, "dance": dance_name}
            print(f"{command} accepted from {addr[0]}", flush=True)
        except Exception as e:
            response = {"success": False, "error": str(e)}
            print(f"robot-action request from {addr[0]} failed: {e}", flush=True)
        conn.sendall(json.dumps(response, separators=(",", ":")).encode() + b"\n")


def accept_command_loop(server):
    while True:
        conn, addr = server.accept()
        threading.Thread(target=serve_command_client, args=(conn, addr), daemon=True).start()


def report_started():
    """Tell the NUmote host that launched this bridge that its ports are open. No-op when started by hand."""
    address = os.environ.get("NUMOTE_BRIDGE_REPORT_ADDR")
    if not address:
        return
    host, _, port = address.rpartition(":")
    try:
        with socket.create_connection((host, int(port)), timeout=5) as conn:
            conn.sendall(os.environ.get("NUMOTE_BRIDGE_REPORT_NONCE", "").encode() + b"\n")
        print(f"reported start to host {host}", flush=True)
    except (OSError, ValueError) as e:
        print(f"could not report start to host {address}: {e}", flush=True)


def main():
    rclpy.init()
    node = rclpy.create_node("numote_camera_relay")
    for stream, topic in enumerate(TOPICS):
        node.create_subscription(Image, topic, on_image(stream, to_bgr), qos_profile_sensor_data)
    node.create_subscription(Image, DEPTH_TOPIC, on_depth, qos_profile_sensor_data)
    node.create_subscription(Detections, DETECTIONS_TOPIC, on_detections, 10)

    server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind(("0.0.0.0", PORT))
    server.listen()
    threading.Thread(target=accept_loop, args=(server,), daemon=True).start()
    print(f"camera relay on port {PORT}: {', '.join((*TOPICS, DEPTH_TOPIC, DETECTIONS_TOPIC))}", flush=True)
    if STRONG_KICK_TOKEN:
        kick_server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        kick_server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            kick_server.bind(("0.0.0.0", STRONG_KICK_PORT))
            kick_server.listen()
            threading.Thread(target=accept_command_loop, args=(kick_server,), daemon=True).start()
            print(f"authenticated robot-action relay on port {STRONG_KICK_PORT}", flush=True)
        except OSError as e:
            kick_server.close()
            print(f"strong-kick relay unavailable: {e}", flush=True)
    else:
        print("robot-action relay disabled: set NUMOTE_STRONG_KICK_TOKEN", flush=True)
    threading.Thread(
        target=report_started, daemon=True
    ).start()  # in a thread so an unreachable host can't delay frames
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
