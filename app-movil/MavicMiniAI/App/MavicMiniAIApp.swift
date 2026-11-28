//
//  MavicMiniAIApp.swift
//  MavicMiniAI
//

import SwiftUI

@main
struct MavicMiniAIApp: App {
    @StateObject private var coordinator = FlightCoordinator()

    var body: some Scene {
        WindowGroup {
            TacticalHUDView(coordinator: coordinator)
                .preferredColorScheme(.dark)
                .statusBarHidden(true)
                .onAppear { coordinator.start() }
        }
    }
}
