import AVFoundation
import CoreImage
import CoreMotion
import ImageIO
import Network
import SwiftUI
import UIKit

// MARK: - Wire protocol (all little-endian)
//
// Every packet:  u8 type | f64 timestamp (seconds since boot) | u32 payload length | payload
//
//   type 0  meta   payload = UTF-8 JSON, sent once when the PC connects
//   type 1  imu    payload = 13 x f64:
//                    rotationRate x,y,z (rad/s)
//                    userAcceleration x,y,z (g, gravity removed)
//                    gravity x,y,z (g)
//                    attitude quaternion x,y,z,w
//   type 2  frame  payload = u32 width | u32 height | 9 x f32 intrinsics (row-major, 0 if
//                    unavailable) | JPEG bytes
//
// Camera and IMU timestamps share the same clock (host time, seconds since boot).

enum PacketType: UInt8 {
    case meta = 0
    case imu = 1
    case frame = 2
}

extension Data {
    mutating func appendInt<T: FixedWidthInteger>(_ value: T) {
        var x = value.littleEndian
        Swift.withUnsafeBytes(of: &x) { append(contentsOf: $0) }
    }
    mutating func appendFloat(_ value: Float) { appendInt(value.bitPattern) }
    mutating func appendDouble(_ value: Double) { appendInt(value.bitPattern) }
}

/// Tiny thread-safe integer.
final class Counter {
    private var value = 0
    private let lock = NSLock()

    func add(_ n: Int = 1) { lock.lock(); value += n; lock.unlock() }
    func set(_ n: Int) { lock.lock(); value = n; lock.unlock() }
    func get() -> Int { lock.lock(); defer { lock.unlock() }; return value }
    func takeAndReset() -> Int {
        lock.lock(); defer { lock.unlock() }
        let v = value
        value = 0
        return v
    }
}

final class Streamer: NSObject, ObservableObject, AVCaptureVideoDataOutputSampleBufferDelegate {
    // Tunables
    static let port: UInt16 = 5555
    static let targetFPS: Int32 = 30
    static let imuHz = 100.0
    static let jpegQuality = 0.6
    static let maxPendingFrames = 3

    let session = AVCaptureSession()

    @Published private(set) var running = false
    @Published private(set) var clientConnected = false
    @Published private(set) var message = "Idle"
    @Published private(set) var camFPS = 0
    @Published private(set) var imuRate = 0
    @Published private(set) var mbps = 0.0
    @Published private(set) var drops = 0

    private let netQueue = DispatchQueue(label: "streamcam.net")
    private let camQueue = DispatchQueue(label: "streamcam.camera")
    private let imuQueue: OperationQueue = {
        let q = OperationQueue()
        q.maxConcurrentOperationCount = 1
        q.qualityOfService = .userInitiated
        return q
    }()

    private var listener: NWListener?
    private var client: NWConnection?          // only touched on netQueue
    private let clientReady = Counter()        // 1 when a PC is connected
    private let pendingFrames = Counter()      // frames queued but not yet written to the socket

    private let motion = CMMotionManager()
    private let ciContext = CIContext()
    private var sessionConfigured = false
    private var statsTimer: Timer?

    private let camCount = Counter()
    private let imuCount = Counter()
    private let byteCount = Counter()
    private let dropCount = Counter()

    // MARK: Start / stop

    func start() {
        guard !running else { return }
        AVCaptureDevice.requestAccess(for: .video) { [weak self] granted in
            DispatchQueue.main.async {
                guard let self = self else { return }
                guard granted else {
                    self.message = "Camera permission denied"
                    return
                }
                self.startAfterPermission()
            }
        }
    }

    private func startAfterPermission() {
        guard configureSessionIfNeeded() else {
            message = "Camera setup failed"
            return
        }
        do {
            try startListener()
        } catch {
            message = "Listen failed: \(error.localizedDescription)"
            return
        }
        startMotion()
        camQueue.async { [weak self] in self?.session.startRunning() }

        statsTimer = Timer.scheduledTimer(withTimeInterval: 1.0, repeats: true) { [weak self] _ in
            self?.updateStats()
        }
        UIApplication.shared.isIdleTimerDisabled = true
        running = true
        message = "Waiting for PC on port \(Self.port)…"
    }

    func stop() {
        guard running else { return }
        motion.stopDeviceMotionUpdates()
        camQueue.async { [weak self] in self?.session.stopRunning() }
        statsTimer?.invalidate()
        statsTimer = nil
        netQueue.async { [weak self] in
            guard let self = self else { return }
            self.listener?.cancel()
            self.listener = nil
            self.client?.cancel()
            self.client = nil
            self.clientReady.set(0)
        }
        UIApplication.shared.isIdleTimerDisabled = false
        running = false
        clientConnected = false
        camFPS = 0
        imuRate = 0
        mbps = 0
        message = "Stopped"
    }

    private func updateStats() {
        camFPS = camCount.takeAndReset()
        imuRate = imuCount.takeAndReset()
        mbps = Double(byteCount.takeAndReset()) * 8.0 / 1_000_000.0
        drops += dropCount.takeAndReset()
    }

    // MARK: Camera

    private func configureSessionIfNeeded() -> Bool {
        if sessionConfigured { return true }

        guard
            let device = AVCaptureDevice.default(.builtInWideAngleCamera, for: .video, position: .back),
            let input = try? AVCaptureDeviceInput(device: device)
        else { return false }

        session.beginConfiguration()
        session.sessionPreset = .hd1280x720
        guard session.canAddInput(input) else {
            session.commitConfiguration()
            return false
        }
        session.addInput(input)

        let output = AVCaptureVideoDataOutput()
        output.alwaysDiscardsLateVideoFrames = true
        output.setSampleBufferDelegate(self, queue: camQueue)
        guard session.canAddOutput(output) else {
            session.commitConfiguration()
            return false
        }
        session.addOutput(output)

        if let conn = output.connection(with: .video), conn.isCameraIntrinsicMatrixDeliverySupported {
            conn.isCameraIntrinsicMatrixDeliveryEnabled = true
        }
        session.commitConfiguration()

        // Frame duration must be set after the preset is applied.
        do {
            try device.lockForConfiguration()
            let duration = CMTime(value: 1, timescale: Self.targetFPS)
            device.activeVideoMinFrameDuration = duration
            device.activeVideoMaxFrameDuration = duration
            device.unlockForConfiguration()
        } catch {
            // Fall back to the default frame rate.
        }

        sessionConfigured = true
        return true
    }

    func captureOutput(_ output: AVCaptureOutput,
                       didOutput sampleBuffer: CMSampleBuffer,
                       from connection: AVCaptureConnection) {
        camCount.add()
        guard clientReady.get() == 1 else { return }

        // Backpressure: if the link can't keep up, drop instead of building latency.
        if pendingFrames.get() >= Self.maxPendingFrames {
            dropCount.add()
            return
        }
        guard let pixelBuffer = CMSampleBufferGetImageBuffer(sampleBuffer) else { return }

        let ts = CMTimeGetSeconds(CMSampleBufferGetPresentationTimeStamp(sampleBuffer))
        let width = CVPixelBufferGetWidth(pixelBuffer)
        let height = CVPixelBufferGetHeight(pixelBuffer)

        // Intrinsics (row-major 3x3), zeros if not delivered.
        var intrinsics = [Float](repeating: 0, count: 9)
        if let attachment = CMGetAttachment(sampleBuffer,
                                            key: kCMSampleBufferAttachmentKey_CameraIntrinsicMatrix,
                                            attachmentModeOut: nil) as? Data,
           attachment.count >= MemoryLayout<matrix_float3x3>.size {
            var m = matrix_float3x3()
            _ = withUnsafeMutableBytes(of: &m) { attachment.copyBytes(to: $0) }
            intrinsics = [
                m.columns.0.x, m.columns.1.x, m.columns.2.x,
                m.columns.0.y, m.columns.1.y, m.columns.2.y,
                m.columns.0.z, m.columns.1.z, m.columns.2.z,
            ]
        }

        let image = CIImage(cvPixelBuffer: pixelBuffer)
        let options = [CIImageRepresentationOption(rawValue: kCGImageDestinationLossyCompressionQuality as String): Self.jpegQuality]
        guard let colorSpace = CGColorSpace(name: CGColorSpace.sRGB),
              let jpeg = ciContext.jpegRepresentation(of: image, colorSpace: colorSpace, options: options)
        else { return }

        var payload = Data(capacity: 44 + jpeg.count)
        payload.appendInt(UInt32(width))
        payload.appendInt(UInt32(height))
        for v in intrinsics { payload.appendFloat(v) }
        payload.append(jpeg)

        pendingFrames.add()
        send(.frame, ts: ts, payload: payload, isFrame: true)
    }

    // MARK: IMU

    private func startMotion() {
        guard motion.isDeviceMotionAvailable else {
            message = "Device motion unavailable"
            return
        }
        motion.deviceMotionUpdateInterval = 1.0 / Self.imuHz
        motion.startDeviceMotionUpdates(using: .xArbitraryZVertical, to: imuQueue) { [weak self] dm, _ in
            guard let self = self, let dm = dm else { return }
            self.imuCount.add()
            guard self.clientReady.get() == 1 else { return }

            var p = Data(capacity: 13 * 8)
            p.appendDouble(dm.rotationRate.x)
            p.appendDouble(dm.rotationRate.y)
            p.appendDouble(dm.rotationRate.z)
            p.appendDouble(dm.userAcceleration.x)
            p.appendDouble(dm.userAcceleration.y)
            p.appendDouble(dm.userAcceleration.z)
            p.appendDouble(dm.gravity.x)
            p.appendDouble(dm.gravity.y)
            p.appendDouble(dm.gravity.z)
            p.appendDouble(dm.attitude.quaternion.x)
            p.appendDouble(dm.attitude.quaternion.y)
            p.appendDouble(dm.attitude.quaternion.z)
            p.appendDouble(dm.attitude.quaternion.w)
            // CMDeviceMotion.timestamp is seconds since boot, same clock as camera PTS.
            self.send(.imu, ts: dm.timestamp, payload: p)
        }
    }

    // MARK: Networking

    private func startListener() throws {
        let params = NWParameters.tcp
        if let tcp = params.defaultProtocolStack.transportProtocol as? NWProtocolTCP.Options {
            tcp.noDelay = true
        }
        let l = try NWListener(using: params, on: NWEndpoint.Port(rawValue: Self.port)!)
        l.newConnectionHandler = { [weak self] conn in self?.accept(conn) }
        l.stateUpdateHandler = { [weak self] state in
            if case .failed(let error) = state {
                DispatchQueue.main.async { self?.message = "Listener failed: \(error)" }
            }
        }
        l.start(queue: netQueue)
        listener = l
    }

    // Runs on netQueue.
    private func accept(_ conn: NWConnection) {
        client?.cancel()
        clientReady.set(0)
        client = conn

        conn.stateUpdateHandler = { [weak self, weak conn] state in
            guard let self = self, let conn = conn else { return }
            switch state {
            case .ready:
                self.sendMeta()
                self.clientReady.set(1)
                DispatchQueue.main.async {
                    self.clientConnected = true
                    self.message = "PC connected – streaming"
                }
            case .failed, .cancelled:
                if self.client === conn {
                    self.client = nil
                    self.clientReady.set(0)
                    DispatchQueue.main.async {
                        self.clientConnected = false
                        if self.running { self.message = "Waiting for PC on port \(Self.port)…" }
                    }
                }
            default:
                break
            }
        }
        conn.start(queue: netQueue)
    }

    private func sendMeta() {
        let meta: [String: Any] = [
            "version": 1,
            "camera": "back wide",
            "resolution": "1280x720 (sensor orientation, landscape)",
            "fps": Int(Self.targetFPS),
            "imu_hz": Self.imuHz,
            "clock": "seconds since boot (shared by camera and IMU)",
            "imu_fields": [
                "rot_x", "rot_y", "rot_z",
                "uacc_x", "uacc_y", "uacc_z",
                "grav_x", "grav_y", "grav_z",
                "q_x", "q_y", "q_z", "q_w",
            ],
        ]
        if let data = try? JSONSerialization.data(withJSONObject: meta) {
            send(.meta, ts: ProcessInfo.processInfo.systemUptime, payload: data)
        }
    }

    private func send(_ type: PacketType, ts: Double, payload: Data, isFrame: Bool = false) {
        var packet = Data(capacity: 13 + payload.count)
        packet.appendInt(type.rawValue)
        packet.appendDouble(ts)
        packet.appendInt(UInt32(payload.count))
        packet.append(payload)

        netQueue.async { [weak self] in
            guard let self = self else { return }
            guard let conn = self.client, conn.state == .ready else {
                if isFrame { self.pendingFrames.add(-1) }
                return
            }
            self.byteCount.add(packet.count)
            conn.send(content: packet, completion: .contentProcessed { [weak self] _ in
                if isFrame { self?.pendingFrames.add(-1) }
            })
        }
    }
}
