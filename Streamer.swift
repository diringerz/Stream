import AVFoundation
import ARKit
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
//   type 3  depth  payload = u32 width | u32 height | width*height x f32 depth in metres
//   type 4  odom   payload = 6 x f64 position/velocity | 4 x f64 quaternion | f64 confidence
//   type 5  confidence payload = u32 width | u32 height | width*height x u8 confidence map
//
// Camera and IMU timestamps share the same clock (host time, seconds since boot).

enum PacketType: UInt8 {
    case meta = 0
    case imu = 1
    case frame = 2
    case depth = 3
    case odometry = 4
    case confidence = 5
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

final class Streamer: NSObject, ObservableObject, AVCaptureVideoDataOutputSampleBufferDelegate, AVCaptureDepthDataOutputDelegate, ARSessionDelegate {
    // Tunables
    static let port: UInt16 = 5555
    static let targetFPS: Int32 = 30
    static let imuHz = 100.0
    static let jpegQuality = 0.6
    static let maxPendingFrames = 3

    let session = AVCaptureSession()
    private let arSession = ARSession()

    @Published private(set) var running = false
    @Published private(set) var clientConnected = false
    @Published private(set) var message = "Idle"
    @Published private(set) var camFPS = 0
    @Published private(set) var imuRate = 0
    @Published private(set) var mbps = 0.0
    @Published private(set) var drops = 0
    @Published private(set) var depthAvailable = false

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
    private var arKitActive = false
    private var statsTimer: Timer?
    private var arLastPosition = SIMD3<Double>(repeating: 0)
    private var arLastTimestamp: TimeInterval?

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
        startARKit()
        camQueue.async { [weak self] in
            guard let self = self, !self.arKitActive else { return }
            self.session.startRunning()
        }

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
        arSession.pause()
        arKitActive = false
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
            let device = AVCaptureDevice.default(.builtInLiDARDepthCamera, for: .video, position: .back)
                ?? AVCaptureDevice.default(.builtInWideAngleCamera, for: .video, position: .back),
            let input = try? AVCaptureDeviceInput(device: device)
        else { return false }

        session.beginConfiguration()
        let hasLiDAR = device.deviceType == .builtInLiDARDepthCamera
        // LiDAR depth delivery is not supported with every video preset. The
        // photo preset keeps the RGB and depth outputs in a compatible format.
        session.sessionPreset = hasLiDAR ? .photo : .hd1280x720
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

        let depthOutput = AVCaptureDepthDataOutput()
        if hasLiDAR && session.canAddOutput(depthOutput) {
            depthOutput.setDelegate(self, callbackQueue: camQueue)
            depthOutput.isFilteringEnabled = true
            session.addOutput(depthOutput)
            depthOutput.connection(with: .depthData)?.isEnabled = true
            depthAvailable = true
        }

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
        if hasLiDAR && !depthAvailable {
            message = "LiDAR depth output unavailable"
        }
        return true
    }

    func depthDataOutput(_ output: AVCaptureDepthDataOutput,
                         didOutput depthData: AVDepthData,
                         timestamp: CMTime,
                         connection: AVCaptureConnection) {
        guard clientReady.get() == 1 else { return }
        if pendingFrames.get() >= Self.maxPendingFrames {
            dropCount.add()
            return
        }
        let converted: AVDepthData
        do {
            converted = try depthData.converting(toDepthDataType: kCVPixelFormatType_DepthFloat32)
        } catch {
            return
        }
        let map = converted.depthDataMap
        let width = CVPixelBufferGetWidth(map)
        let height = CVPixelBufferGetHeight(map)
        CVPixelBufferLockBaseAddress(map, .readOnly)
        defer { CVPixelBufferUnlockBaseAddress(map, .readOnly) }
        guard let base = CVPixelBufferGetBaseAddress(map) else { return }
        let count = width * height
        let values = base.bindMemory(to: Float32.self, capacity: count)
        var payload = Data(capacity: 8 + count * MemoryLayout<Float32>.size)
        payload.appendInt(UInt32(width))
        payload.appendInt(UInt32(height))
        for index in 0..<count { payload.appendFloat(values[index]) }
        pendingFrames.add()
        send(.depth, ts: CMTimeGetSeconds(timestamp), payload: payload, isFrame: true)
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

    private func startARKit() {
        guard ARWorldTrackingConfiguration.isSupported else {
            message = "ARKit world tracking unavailable"
            return
        }
        let configuration = ARWorldTrackingConfiguration()
        guard ARWorldTrackingConfiguration.supportsFrameSemantics(.sceneDepth) else {
            message = "LiDAR scene depth unavailable"
            return
        }
        configuration.frameSemantics.insert(.sceneDepth)
        configuration.videoFormat = ARWorldTrackingConfiguration.supportedVideoFormats
            .first(where: { $0.imageResolution.width == 1280 && $0.imageResolution.height == 720 })
            ?? ARWorldTrackingConfiguration.supportedVideoFormats.first!
        arSession.delegate = self
        arSession.delegateQueue = camQueue
        arSession.run(configuration, options: [.resetTracking, .removeExistingAnchors])
        arKitActive = true
        depthAvailable = true
    }

    func session(_ session: ARSession, didUpdate frame: ARFrame) {
        guard clientReady.get() == 1 else { return }
        let transform = frame.camera.transform
        let position = SIMD3<Double>(Double(transform.columns.3.x), Double(transform.columns.3.y), Double(transform.columns.3.z))
        let dt = arLastTimestamp.map { max(0.0001, frame.timestamp - $0) } ?? 0.0
        let velocity = dt > 0 ? (position - arLastPosition) / dt : SIMD3<Double>(repeating: 0)
        arLastPosition = position
        arLastTimestamp = frame.timestamp
        let quaternion = simd_quatf(transform).vector
        let confidence: Double
        switch frame.camera.trackingState {
        case .normal: confidence = 1.0
        case .limited: confidence = 0.5
        case .notAvailable: confidence = 0.0
        @unknown default: confidence = 0.0
        }

        // ARKit owns the camera while world tracking is active, so use its
        // captured image for RGB and its calibrated intrinsics as well.
        let imageBuffer = frame.capturedImage
        let imageWidth = CVPixelBufferGetWidth(imageBuffer)
        let imageHeight = CVPixelBufferGetHeight(imageBuffer)
        let cameraMatrix = frame.camera.intrinsics
        let intrinsics: [Float] = [
            cameraMatrix.columns.0.x, cameraMatrix.columns.1.x, cameraMatrix.columns.2.x,
            cameraMatrix.columns.0.y, cameraMatrix.columns.1.y, cameraMatrix.columns.2.y,
            cameraMatrix.columns.0.z, cameraMatrix.columns.1.z, cameraMatrix.columns.2.z,
        ]
        let image = CIImage(cvPixelBuffer: imageBuffer)
        let options = [CIImageRepresentationOption(rawValue: kCGImageDestinationLossyCompressionQuality as String): Self.jpegQuality]
        if let colorSpace = CGColorSpace(name: CGColorSpace.sRGB),
           let jpeg = ciContext.jpegRepresentation(of: image, colorSpace: colorSpace, options: options),
           pendingFrames.get() < Self.maxPendingFrames {
            var rgbPayload = Data(capacity: 44 + jpeg.count)
            rgbPayload.appendInt(UInt32(imageWidth))
            rgbPayload.appendInt(UInt32(imageHeight))
            for value in intrinsics { rgbPayload.appendFloat(value) }
            rgbPayload.append(jpeg)
            pendingFrames.add()
            send(.frame, ts: frame.timestamp, payload: rgbPayload, isFrame: true)
        }

        var odom = Data(capacity: 11 * 8)
        for value in [position.x, position.y, position.z, velocity.x, velocity.y, velocity.z,
                      Double(quaternion.x), Double(quaternion.y), Double(quaternion.z), Double(quaternion.w),
                      confidence] {
            odom.appendDouble(value)
        }
        send(.odometry, ts: frame.timestamp, payload: odom)

        guard let depthData = frame.sceneDepth else { return }
        let map = depthData.depthMap
        CVPixelBufferLockBaseAddress(map, .readOnly)
        defer { CVPixelBufferUnlockBaseAddress(map, .readOnly) }
        guard let base = CVPixelBufferGetBaseAddress(map) else { return }
        let width = CVPixelBufferGetWidth(map)
        let height = CVPixelBufferGetHeight(map)
        let count = width * height
        let values = base.bindMemory(to: Float32.self, capacity: count)
        var payload = Data(capacity: 8 + count * MemoryLayout<Float32>.size)
        payload.appendInt(UInt32(width))
        payload.appendInt(UInt32(height))
        for index in 0..<count { payload.appendFloat(values[index]) }
        if pendingFrames.get() < Self.maxPendingFrames {
            pendingFrames.add()
            send(.depth, ts: frame.timestamp, payload: payload, isFrame: true)
        }

        guard let confidenceMap = depthData.confidenceMap else { return }
        CVPixelBufferLockBaseAddress(confidenceMap, .readOnly)
        defer { CVPixelBufferUnlockBaseAddress(confidenceMap, .readOnly) }
        guard let confidenceBase = CVPixelBufferGetBaseAddress(confidenceMap) else { return }
        let confidenceWidth = CVPixelBufferGetWidth(confidenceMap)
        let confidenceHeight = CVPixelBufferGetHeight(confidenceMap)
        let confidenceCount = confidenceWidth * confidenceHeight
        let confidenceValues = confidenceBase.bindMemory(to: UInt8.self, capacity: confidenceCount)
        var confidencePayload = Data(capacity: 8 + confidenceCount)
        confidencePayload.appendInt(UInt32(confidenceWidth))
        confidencePayload.appendInt(UInt32(confidenceHeight))
        confidencePayload.append(Data(bytes: confidenceValues, count: confidenceCount))
        send(.confidence, ts: frame.timestamp, payload: confidencePayload)
    }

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
            "depth": AVCaptureDevice.default(.builtInLiDARDepthCamera, for: .video, position: .back) != nil,
            "depth_format": "u32 width | u32 height | float32 metres[]",
            "confidence_format": "u32 width | u32 height | uint8 confidence[]",
            "odometry_source": "ARKit world tracking with LiDAR scene depth",
            "odometry_fields": ["px", "py", "pz", "vx", "vy", "vz", "q_x", "q_y", "q_z", "q_w", "confidence"],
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
