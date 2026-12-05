# StreamCam

Native iOS app that streams live camera frames (JPEG, 720p, 30 fps) and IMU (100 Hz) to a PC
over the USB cable. Camera and IMU share one clock (seconds since boot).

## 1. Build the IPA (no Mac needed)
Push this repo to GitHub. The **Build unsigned IPA** workflow runs on a macOS runner, generates
the Xcode project with XcodeGen, and uploads `StreamCam-unsigned.ipa` as an artifact
(Actions -> latest run -> Artifacts). If it fails, download the `ios-build-log` artifact.

## 2. Install with Sideloadly (Windows)
1. Install iTunes (or Apple Devices from the Microsoft Store) for the USB drivers.
2. iPhone: Settings -> Privacy & Security -> Developer Mode -> on (reboots the phone).
3. Plug in, tap Trust, drag the IPA into Sideloadly, sign in with your Apple ID, Start.
4. Settings -> General -> VPN & Device Management -> trust your Apple ID profile.
Free Apple IDs expire after 7 days; just re-sideload.

## 3. Receive on the PC
```
pip install -r receiver/requirements.txt
pymobiledevice3 usbmux forward 5555 5555      # leave running (iproxy 5555:5555 also works)
python receiver/receiver.py                   # live view; add --out run1 to record
```
Open StreamCam on the (unlocked) phone, tap **Start streaming**, then start the receiver.
Press `q` in the video window to quit.

## Packet format (little-endian)
`u8 type | f64 timestamp | u32 length | payload`
- 0 meta: JSON, sent on connect
- 1 imu: 13 x f64 (rot rate xyz, user accel xyz, gravity xyz, quaternion xyzw)
- 2 frame: u32 w, u32 h, 9 x f32 intrinsics (row-major), then JPEG bytes

## Notes
- Keep the app in the foreground with the screen on (idle timer is disabled while streaming).
- Frames are in sensor orientation (landscape), not rotated to portrait.
- Frames are dropped, not queued, if the link can't keep up (Drops counter in the app).
- Tunables (fps, IMU rate, JPEG quality, port) are constants at the top of `Streamer.swift`.
