import SwiftUI

@main
struct StreamCamApp: App {
    @StateObject private var streamer = Streamer()

    var body: some Scene {
        WindowGroup {
            ContentView()
                .environmentObject(streamer)
        }
    }
}
