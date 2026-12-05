#!/usr/bin/env python3
"""Receive camera + IMU from the StreamCam iOS app.

Start the USB port forward first (separate terminal):
    pymobiledevice3 usbmux forward 5555 5555
Then:
    python receiver.py            # live view
    python receiver.py --out run1 # record rgb.mp4, depth/, and sensor CSVs
"""
import argparse
import json
import os
import socket
import struct
import sys
import time

import cv2
import numpy as np

HEADER = struct.Struct("<BdI")        # type, timestamp, payload length
FRAME_HDR = struct.Struct("<II9f")    # width, height, 3x3 intrinsics (row-major)
IMU = struct.Struct("<13d")
ODOM = struct.Struct("<11d")

T_META, T_IMU, T_FRAME, T_DEPTH, T_ODOM, T_CONFIDENCE = 0, 1, 2, 3, 4, 5

IMU_COLS = ("ts,rot_x,rot_y,rot_z,uacc_x,uacc_y,uacc_z,"
            "grav_x,grav_y,grav_z,q_x,q_y,q_z,q_w")


def recv_exact(sock, n):
    buf = bytearray()
    while len(buf) < n:
        chunk = sock.recv(n - len(buf))
        if not chunk:
            raise ConnectionError("connection closed")
        buf.extend(chunk)
    return bytes(buf)


def connect(host, port):
    while True:
        try:
            s = socket.create_connection((host, port), timeout=3)
            s.settimeout(None)
            s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            return s
        except OSError:
            print(f"Waiting for {host}:{port} ... (is the usbmux forward running?)")
            time.sleep(1)


def stream(sock, out_dir):
    imu_file = None
    odom_file = None
    camera_file = None
    video = None
    if out_dir:
        os.makedirs(os.path.join(out_dir, "depth"), exist_ok=True)
        os.makedirs(os.path.join(out_dir, "confidence"), exist_ok=True)
        imu_file = open(os.path.join(out_dir, "imu.csv"), "w")
        imu_file.write(IMU_COLS + "\n")
        odom_file = open(os.path.join(out_dir, "odometry.csv"), "w")
        odom_file.write("ts,px,py,pz,vx,vy,vz,q_x,q_y,q_z,q_w,confidence\n")
        camera_file = open(os.path.join(out_dir, "camera_matrix.csv"), "w")
        camera_file.write("ts,k00,k01,k02,k10,k11,k12,k20,k21,k22\n")

    n_imu = n_frames = 0
    last_print = time.time()
    fps_text = ""

    try:
        while True:
            ptype, ts, length = HEADER.unpack(recv_exact(sock, HEADER.size))
            payload = recv_exact(sock, length)

            if ptype == T_META:
                print("meta:", json.dumps(json.loads(payload), indent=2))

            elif ptype == T_IMU:
                vals = IMU.unpack(payload)
                n_imu += 1
                if imu_file:
                    imu_file.write(f"{ts:.6f}," + ",".join(f"{v:.8f}" for v in vals) + "\n")

            elif ptype == T_FRAME:
                w, h, *k = FRAME_HDR.unpack_from(payload)
                jpeg = payload[FRAME_HDR.size:]
                n_frames += 1
                if camera_file:
                    camera_file.write(f"{ts:.6f}," + ",".join(f"{v:.8f}" for v in k) + "\n")
                img = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
                if img is not None:
                    if out_dir and video is None:
                        video = cv2.VideoWriter(
                            os.path.join(out_dir, "rgb.mp4"),
                            cv2.VideoWriter_fourcc(*"mp4v"),
                            30.0,
                            (w, h),
                        )
                        if not video.isOpened():
                            raise OSError("could not open rgb.mp4 for writing")
                    if video:
                        video.write(img)
                    cv2.putText(img, fps_text, (10, 30), cv2.FONT_HERSHEY_SIMPLEX,
                                0.9, (0, 255, 0), 2)
                    cv2.imshow("StreamCam", img)
                    if cv2.waitKey(1) & 0xFF == ord("q"):
                        sys.exit(0)

            elif ptype == T_DEPTH:
                w, h = struct.unpack_from("<II", payload)
                depth = np.frombuffer(payload, dtype="<f4", offset=8, count=w * h).reshape((h, w))
                if out_dir:
                    np.save(os.path.join(out_dir, "depth", f"{ts:.6f}.npy"), depth)

            elif ptype == T_CONFIDENCE:
                w, h = struct.unpack_from("<II", payload)
                confidence = np.frombuffer(payload, dtype=np.uint8, offset=8, count=w * h).reshape((h, w))
                if out_dir:
                    np.save(os.path.join(out_dir, "confidence", f"{ts:.6f}.npy"), confidence)

            elif ptype == T_ODOM:
                if len(payload) != ODOM.size:
                    raise ValueError(f"bad odometry payload length: {len(payload)}")
                odom = ODOM.unpack(payload)
                if odom_file:
                    odom_file.write(f"{ts:.6f}," + ",".join(f"{v:.8f}" for v in odom) + "\n")

            now = time.time()
            if now - last_print >= 1.0:
                dt = now - last_print
                fps_text = f"{n_frames / dt:.0f} fps  {n_imu / dt:.0f} Hz IMU"
                print(fps_text)
                n_imu = n_frames = 0
                last_print = now
    finally:
        if video:
            video.release()
        if imu_file:
            imu_file.close()
        if odom_file:
            odom_file.close()
        if camera_file:
            camera_file.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=5555)
    ap.add_argument("--out", help="directory to record frames and imu.csv into")
    args = ap.parse_args()

    while True:
        sock = connect(args.host, args.port)
        print("Connected.")
        try:
            stream(sock, args.out)
        except (ConnectionError, OSError) as e:
            print(f"Disconnected ({e}); retrying...")
            time.sleep(1)
        finally:
            sock.close()


if __name__ == "__main__":
    main()
