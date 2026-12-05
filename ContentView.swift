import SwiftUI
import AVFoundation

final class PreviewView: UIView {
    override class var layerClass: AnyClass { AVCaptureVideoPreviewLayer.self }
    var previewLayer: AVCaptureVideoPreviewLayer { layer as! AVCaptureVideoPreviewLayer }
}

struct CameraPreview: UIViewRepresentable {
    let session: AVCaptureSession

    func makeUIView(context: Context) -> PreviewView {
        let view = PreviewView()
        view.previewLayer.session = session
        view.previewLayer.videoGravity = .resizeAspectFill
        return view
    }

    func updateUIView(_ uiView: PreviewView, context: Context) {}
}

struct ContentView: View {
    @EnvironmentObject var s: Streamer

    var body: some View {
        ZStack(alignment: .bottom) {
            CameraPreview(session: s.session)
                .ignoresSafeArea()

            VStack(spacing: 12) {
                HStack(spacing: 8) {
                    Circle()
                        .fill(s.clientConnected ? Color.green : (s.running ? Color.orange : Color.gray))
                        .frame(width: 10, height: 10)
                    Text(s.message)
                        .font(.subheadline)
                }

                HStack {
                    stat("Camera", "\(s.camFPS) fps")
                    stat("IMU", "\(s.imuRate) Hz")
                    stat("Rate", String(format: "%.1f Mb/s", s.mbps))
                    stat("Drops", "\(s.drops)")
                }

                Button(action: { s.running ? s.stop() : s.start() }) {
                    Text(s.running ? "Stop" : "Start streaming")
                        .font(.headline)
                        .frame(maxWidth: .infinity)
                        .padding(.vertical, 12)
                        .background(s.running ? Color.red : Color.blue)
                        .foregroundColor(.white)
                        .clipShape(RoundedRectangle(cornerRadius: 12))
                }
            }
            .padding()
            .background(.ultraThinMaterial, in: RoundedRectangle(cornerRadius: 16))
            .padding()
        }
    }

    private func stat(_ title: String, _ value: String) -> some View {
        VStack(spacing: 2) {
            Text(value).font(.system(.body, design: .monospaced)).bold()
            Text(title).font(.caption).foregroundColor(.secondary)
        }
        .frame(maxWidth: .infinity)
    }
}
