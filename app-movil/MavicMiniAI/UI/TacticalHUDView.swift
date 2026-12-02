//
//  TacticalHUDView.swift
//  MavicMiniAI
//
//  Cabina tactica en SwiftUI (horizontal): video del Mavic Mini 1, cajas de deteccion, bloqueo de
//  objetivo con distancia, joysticks tactiles Modo 2 con resorte, selector de distancia de "Sigueme",
//  armado con confirmacion, voz, RTH y Boton Rojo de Panico.
//

import SwiftUI

// MARK: - Joystick tactil

struct VirtualJoystickView: View {
    let title: String
    let diameter: CGFloat
    /// Donde esta dirigiendo la IA (normalizado, y arriba positivo) para mostrarlo en verde
    let aiNeedle: CGPoint
    let onChange: (CGPoint) -> Void

    @State private var knob: CGSize = .zero
    @State private var isDragging = false

    var body: some View {
        let radius = diameter / 2
        let travel = radius - 22

        VStack(spacing: 4) {
            Text(title)
                .font(.caption2.bold())
                .foregroundColor(.white.opacity(0.85))

            ZStack {
                Circle().fill(Color.black.opacity(0.45))
                Circle().stroke(isDragging ? Color.orange : Color.green.opacity(0.7), lineWidth: 2)
                Circle().stroke(Color.white.opacity(0.15), lineWidth: 1).frame(width: diameter * 0.5)
                Rectangle().fill(Color.white.opacity(0.15)).frame(width: 1, height: diameter - 16)
                Rectangle().fill(Color.white.opacity(0.15)).frame(width: diameter - 16, height: 1)

                // Aguja de la IA (verde, hueca)
                Circle()
                    .stroke(Color.green, lineWidth: 2)
                    .frame(width: 22, height: 22)
                    .offset(x: aiNeedle.x * travel, y: -aiNeedle.y * travel)

                // Perilla manual (naranja)
                Circle()
                    .fill(isDragging ? Color.orange : Color.white.opacity(0.85))
                    .frame(width: 40, height: 40)
                    .shadow(radius: 3)
                    .offset(knob)
            }
            .frame(width: diameter, height: diameter)
            .contentShape(Circle())
            .gesture(
                DragGesture(minimumDistance: 0)
                    .onChanged { value in
                        isDragging = true
                        var dx = value.location.x - radius
                        var dy = value.location.y - radius
                        let mag = (dx * dx + dy * dy).squareRoot()
                        if mag > travel {
                            dx *= travel / mag
                            dy *= travel / mag
                        }
                        knob = CGSize(width: dx, height: dy)
                        onChange(CGPoint(x: dx / travel, y: -dy / travel))
                    }
                    .onEnded { _ in
                        isDragging = false
                        withAnimation(.interpolatingSpring(stiffness: 220, damping: 18)) {
                            knob = .zero
                        }
                        onChange(.zero)
                    }
            )
        }
    }
}

// MARK: - Overlay de detecciones

struct DetectionOverlay: View {
    let detections: [DetectionBox]
    let snapshot: StateMachineSnapshot

    /// El video es 16:9 con resizeAspect: mapear coordenadas normalizadas al rectangulo real del video
    private func videoRect(in size: CGSize) -> CGRect {
        let aspect: CGFloat = 16.0 / 9.0
        var w = size.width
        var h = w / aspect
        if h > size.height {
            h = size.height
            w = h * aspect
        }
        return CGRect(x: (size.width - w) / 2, y: (size.height - h) / 2, width: w, height: h)
    }

    var body: some View {
        Canvas { ctx, size in
            let vr = videoRect(in: size)

            func rect(_ cx: Double, _ cy: Double, _ w: Double, _ h: Double) -> CGRect {
                CGRect(
                    x: vr.minX + (cx - w / 2) * vr.width,
                    y: vr.minY + (cy - h / 2) * vr.height,
                    width: w * vr.width,
                    height: h * vr.height
                )
            }

            // Reticula central
            let c = CGPoint(x: vr.midX, y: vr.midY)
            var cross = Path()
            cross.move(to: CGPoint(x: c.x - 10, y: c.y)); cross.addLine(to: CGPoint(x: c.x + 10, y: c.y))
            cross.move(to: CGPoint(x: c.x, y: c.y - 10)); cross.addLine(to: CGPoint(x: c.x, y: c.y + 10))
            ctx.stroke(cross, with: .color(.green.opacity(0.8)), lineWidth: 1)

            for d in detections {
                let isFire = d.label == "fire" || d.label == "smoke"
                let color: Color = isFire ? .red : .yellow
                let r = rect(d.cx, d.cy, d.w, d.h)
                ctx.stroke(Path(r), with: .color(color), lineWidth: 2)
                let tag = isFire
                    ? "\(d.label.uppercased()) \(Int(d.confidence * 100))%"
                    : "Persona \(Int(d.confidence * 100))%"
                ctx.draw(
                    Text(tag).font(.caption2).foregroundColor(color),
                    at: CGPoint(x: r.minX, y: max(8, r.minY - 8)),
                    anchor: .leading
                )
            }

            if let tp = snapshot.trackedPerson {
                let color: Color = tp.isCoasting ? .orange : .green
                let r = rect(tp.cx, tp.cy, tp.w, tp.h)
                ctx.stroke(Path(r), with: .color(color), lineWidth: 3)
                var line = Path()
                line.move(to: c)
                line.addLine(to: CGPoint(x: vr.minX + tp.cx * vr.width, y: vr.minY + tp.cy * vr.height))
                ctx.stroke(line, with: .color(color), lineWidth: 1.5)

                let dist = snapshot.estimatedPersonDistM.map { String(format: " (~%.1fm)", $0) } ?? ""
                ctx.draw(
                    Text("LOCK #\(tp.targetID)\(dist)").font(.caption.bold()).foregroundColor(color),
                    at: CGPoint(x: r.minX, y: min(size.height - 8, r.maxY + 12)),
                    anchor: .leading
                )
            }
        }
        .allowsHitTesting(false)
    }
}

// MARK: - HUD principal

struct TacticalHUDView: View {
    @ObservedObject var coordinator: FlightCoordinator
    @ObservedObject var machine: DroneStateMachine
    @State private var showArmConfirm = false

    init(coordinator: FlightCoordinator) {
        self.coordinator = coordinator
        self.machine = coordinator.stateMachine
    }

    private var bannerColor: Color {
        switch machine.latestSnapshot.mode {
        case .emergencyStop: return Color.red.opacity(0.85)
        case .fireConfirmed: return Color.orange.opacity(0.85)
        default: return machine.latestSnapshot.command.activeBrake
            ? Color.orange.opacity(0.8) : Color.black.opacity(0.6)
        }
    }

    var body: some View {
        let snap = machine.latestSnapshot

        ZStack {
            Color.black.ignoresSafeArea()
            VideoLayerView(renderer: coordinator.renderer).ignoresSafeArea()
            DetectionOverlay(detections: coordinator.detections, snapshot: snap).ignoresSafeArea()

            VStack(spacing: 8) {
                topBar(snap)
                if snap.mode == .fireVerify { fireVerifyBar(snap) }
                if let alert = snap.confirmedFireAlert { fireAlertCard(alert) }
                Spacer()
                bottomControls(snap)
            }
            .padding(10)
        }
        .confirmationDialog(
            "Armar Virtual Stick",
            isPresented: $showArmConfirm,
            titleVisibility: .visible
        ) {
            Button("ARMAR (la IA podra mover el dron)", role: .destructive) { coordinator.toggleArm() }
            Button("Cancelar", role: .cancel) {}
        } message: {
            Text("Area despejada, helices libres, tu mano en el control. Mover una palanca fisica apaga la IA al instante.")
        }
    }

    // MARK: Barra superior

    private func topBar(_ snap: StateMachineSnapshot) -> some View {
        VStack(alignment: .leading, spacing: 3) {
            HStack {
                Text("MODO: \(snap.mode.rawValue)").font(.subheadline.bold())
                Spacer()
                Text(coordinator.isArmed ? "ARMADO" : "DRY-RUN (no envia)")
                    .font(.caption.bold())
                    .padding(.horizontal, 8).padding(.vertical, 2)
                    .background(coordinator.isArmed ? Color.red : Color.gray.opacity(0.6))
                    .cornerRadius(6)
                if coordinator.thermalWarning {
                    Text("CALOR").font(.caption.bold())
                        .padding(.horizontal, 6).padding(.vertical, 2)
                        .background(Color.orange).cornerRadius(6)
                }
                if coordinator.telephotoActive {
                    Text("ZOOM IA 2x").font(.caption.bold())
                        .padding(.horizontal, 6).padding(.vertical, 2)
                        .background(Color.green.opacity(0.7)).cornerRadius(6)
                }
            }
            Text(snap.statusBanner).font(.caption)
            Text(String(
                format: "ALT %.1fm | VelMax %.2fm/s (%@) | Meta Sigueme ~%.1fm | %@",
                coordinator.telemetry.altitudeM,
                machine.maxSpeedMS,
                machine.speedProfile.rawValue,
                snap.targetFollowDistM,
                coordinator.connectionStatus
            ))
            .font(.caption2).foregroundColor(.white.opacity(0.8))
            if !coordinator.actionMessage.isEmpty {
                Text(coordinator.actionMessage).font(.caption2).foregroundColor(.yellow)
            }
        }
        .foregroundColor(.white)
        .padding(8)
        .background(bannerColor)
        .cornerRadius(10)
    }

    private func fireVerifyBar(_ snap: StateMachineSnapshot) -> some View {
        VStack(spacing: 2) {
            ProgressView(value: snap.fireVerifyProgress).tint(.orange).frame(width: 260)
            Text("Analizando persistencia de humo (3.5 s)").font(.caption2).foregroundColor(.white)
        }
        .padding(6).background(Color.black.opacity(0.6)).cornerRadius(8)
    }

    private func fireAlertCard(_ alert: FireAlertEvent) -> some View {
        VStack(alignment: .leading, spacing: 2) {
            Text("INCENDIO CONFIRMADO (\(alert.label.uppercased()))").font(.caption.bold())
            Text(String(
                format: "GPS %.5f, %.5f  a %.0f m, rumbo %.0f°",
                alert.geoEstimate.latitude, alert.geoEstimate.longitude,
                alert.geoEstimate.groundDistanceM, alert.geoEstimate.bearingDeg
            )).font(.caption2)
        }
        .foregroundColor(.white)
        .padding(8).background(Color.red.opacity(0.85)).cornerRadius(8)
    }

    // MARK: Controles inferiores

    private func bottomControls(_ snap: StateMachineSnapshot) -> some View {
        HStack(alignment: .bottom) {
            VirtualJoystickView(
                title: "Yaw / Altura",
                diameter: 150,
                aiNeedle: CGPoint(x: snap.command.yawVisualRateNorm, y: snap.command.throttle / 0.60)
            ) { coordinator.leftStick = $0 }

            Spacer(minLength: 8)

            VStack(spacing: 6) {
                modeRow(snap)
                speedAndCalibrationRow
                utilityRow
                panicButton
            }

            Spacer(minLength: 8)

            VirtualJoystickView(
                title: "Pitch / Roll",
                diameter: 150,
                aiNeedle: CGPoint(
                    x: snap.command.roll / max(0.3, machine.maxSpeedMS),
                    y: snap.command.pitch / max(0.3, machine.maxSpeedMS)
                )
            ) { coordinator.rightStick = $0 }
        }
    }

    private func modeRow(_ snap: StateMachineSnapshot) -> some View {
        HStack(spacing: 6) {
            modeButton("Patrulla 5x5", mode: .patrol5x5, current: snap.mode)
            modeButton("Busca humo", mode: .scanSmoke, current: snap.mode)
            modeButton("Sigueme", mode: .followMe, current: snap.mode)
            modeButton("Hover", mode: .manualIdle, current: snap.mode)
        }
    }

    private func modeButton(_ title: String, mode: FlightMode, current: FlightMode) -> some View {
        Button(action: { coordinator.setMode(mode) }) {
            Text(title)
                .font(.caption.bold())
                .padding(.horizontal, 10).padding(.vertical, 8)
                .background(current == mode ? Color.green : Color.black.opacity(0.6))
                .foregroundColor(.white)
                .cornerRadius(8)
        }
    }

    private var speedAndCalibrationRow: some View {
        HStack(spacing: 5) {
            utilityButton("Modo:\(machine.speedProfile.rawValue)", color: .indigo) {
                coordinator.cycleSpeedProfile()
            }
            utilityButton("Vel -", color: .cyan) { coordinator.adjustSpeed(makeFaster: false) }
            utilityButton("Vel +", color: .cyan) { coordinator.adjustSpeed(makeFaster: true) }
            utilityButton("FijarAqui", color: .mint) { coordinator.calibrateCurrentFollowDistance() }
            utilityButton(
                machine.invertPitchAxis ? "Avance:INV" : "Inv.Avance",
                color: machine.invertPitchAxis ? .orange : .gray
            ) { coordinator.toggleInvertPitch() }
            utilityButton(
                machine.invertYawRollAxis ? "Giro:INV" : "Inv.Giro",
                color: machine.invertYawRollAxis ? .orange : .gray
            ) { coordinator.toggleInvertYawRoll() }
        }
    }

    private var utilityRow: some View {
        HStack(spacing: 5) {
            utilityButton("Despegar", color: .green) { coordinator.takeoff() }
            utilityButton("Aterrizar", color: .orange) { coordinator.land() }
            utilityButton("Dist -", color: .blue) { coordinator.adjustFollowDistance(makeFarther: true) }
            utilityButton("Dist +", color: .blue) { coordinator.adjustFollowDistance(makeFarther: false) }
            utilityButton(
                coordinator.usingPhoneCamera ? "Cam:iPhone" : "Cam:Dron",
                color: .teal
            ) { coordinator.toggleCameraSource() }
            utilityButton(
                coordinator.voice.isListening ? "Voz ON" : "Voz",
                color: coordinator.voice.isListening ? .green : .gray
            ) { coordinator.toggleVoice() }
            utilityButton(coordinator.isArmed ? "ARMADO" : "Armar", color: coordinator.isArmed ? .green : .red) {
                coordinator.toggleArm()
            }
            utilityButton("RTH", color: .purple) { coordinator.returnHome() }
        }
    }

    private func utilityButton(_ title: String, color: Color, action: @escaping () -> Void) -> some View {
        Button(action: action) {
            Text(title)
                .font(.caption.bold())
                .padding(.horizontal, 10).padding(.vertical, 8)
                .background(color.opacity(0.8))
                .foregroundColor(.white)
                .cornerRadius(8)
        }
    }

    private var panicButton: some View {
        Button(action: { coordinator.panic() }) {
            Text("PANICO")
                .font(.headline.bold())
                .foregroundColor(.white)
                .frame(width: 130, height: 46)
                .background(Color.red)
                .cornerRadius(23)
                .shadow(radius: 4)
        }
    }
}
