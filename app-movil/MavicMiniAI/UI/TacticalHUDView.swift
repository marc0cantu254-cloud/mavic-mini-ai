//
//  TacticalHUDView.swift
//  MavicMiniAI
//
//  Interfaz Monocromatica Minimalista (Blanco, Gris y Negro; solo PANICO en rojo):
//  - Pantalla principal despejada: solo Video en vivo, Joysticks monocromaticos, boton de Voz y PANICO.
//  - Boton lateral flotante estilo iPhone AssistiveTouch (arrastrable en los bordes con auto-anclaje):
//    al tocarlo, todas las funciones de vuelo (Sigueme, Patrulla, Busca Humo, Hover, Velocidad,
//    Distancia, Despegar/Aterrizar, Camara e Inversores) se desprenden fisicamente desde el boton
//    con animacion escalonada de resorte (spring) y vuelven a contraerse dentro de el al cerrarlo.
//

import SwiftUI

// MARK: - Joystick Tactil Monocromatico (Negro / Gris / Blanco)

struct VirtualJoystickView: View {
    let title: String
    let diameter: CGFloat
    /// Posicion normalizada de la aguja de la IA (blanco/gris sutil)
    let aiNeedle: CGPoint
    let onChange: (CGPoint) -> Void

    @State private var knob: CGSize = .zero
    @State private var isDragging = false

    var body: some View {
        let radius = diameter / 2
        let travel = radius - 22

        VStack(spacing: 4) {
            Text(title)
                .font(.caption2.weight(.semibold))
                .foregroundColor(Color(white: 0.82))

            ZStack {
                Circle()
                    .fill(Color.black.opacity(0.52))
                Circle()
                    .stroke(isDragging ? Color.white : Color(white: 0.55).opacity(0.65), lineWidth: 1.5)
                Circle()
                    .stroke(Color.white.opacity(0.14), lineWidth: 1)
                    .frame(width: diameter * 0.5)
                Rectangle()
                    .fill(Color.white.opacity(0.12))
                    .frame(width: 1, height: diameter - 18)
                Rectangle()
                    .fill(Color.white.opacity(0.12))
                    .frame(width: diameter - 18, height: 1)

                // Indicador de movimiento de la IA (aro blanco/gris limpio)
                Circle()
                    .stroke(Color(white: 0.88).opacity(0.80), lineWidth: 1.8)
                    .frame(width: 22, height: 22)
                    .offset(
                        x: max(-1.0, min(1.0, aiNeedle.x)) * travel,
                        y: -max(-1.0, min(1.0, aiNeedle.y)) * travel
                    )

                // Perilla tactil monocromatica
                Circle()
                    .fill(isDragging ? Color.white : Color(white: 0.82))
                    .frame(width: 38, height: 38)
                    .overlay(
                        Circle().stroke(Color.black.opacity(0.35), lineWidth: 1)
                    )
                    .shadow(color: Color.black.opacity(0.55), radius: 4, x: 0, y: 2)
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
                        withAnimation(.interpolatingSpring(stiffness: 230, damping: 19)) {
                            knob = .zero
                        }
                        onChange(.zero)
                    }
            )
        }
    }
}

// MARK: - Overlay Monocromatico de Detecciones

struct DetectionOverlay: View {
    let detections: [DetectionBox]
    let snapshot: StateMachineSnapshot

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

            // Reticula central blanca/gris minimalista
            let c = CGPoint(x: vr.midX, y: vr.midY)
            var cross = Path()
            cross.move(to: CGPoint(x: c.x - 10, y: c.y))
            cross.addLine(to: CGPoint(x: c.x + 10, y: c.y))
            cross.move(to: CGPoint(x: c.x, y: c.y - 10))
            cross.addLine(to: CGPoint(x: c.x, y: c.y + 10))
            ctx.stroke(cross, with: .color(Color.white.opacity(0.65)), lineWidth: 1)

            for d in detections {
                let isFire = d.label == "fire" || d.label == "smoke"
                let strokeCol = isFire ? Color.white : Color(white: 0.78)
                let r = rect(d.cx, d.cy, d.w, d.h)
                ctx.stroke(Path(r), with: .color(strokeCol.opacity(0.85)), lineWidth: 1.5)
                let tag = isFire
                    ? "\(d.label.uppercased()) \(Int(d.confidence * 100))%"
                    : "ID \(Int(d.confidence * 100))%"
                ctx.draw(
                    Text(tag).font(.caption2).foregroundColor(strokeCol),
                    at: CGPoint(x: r.minX, y: max(8, r.minY - 8)),
                    anchor: .leading
                )
            }

            if let tp = snapshot.trackedPerson {
                let lockColor = tp.isCoasting ? Color(white: 0.72) : Color.white
                let r = rect(tp.cx, tp.cy, tp.w, tp.h)
                ctx.stroke(Path(r), with: .color(lockColor), lineWidth: 2.5)

                var line = Path()
                line.move(to: c)
                line.addLine(to: CGPoint(x: vr.minX + tp.cx * vr.width, y: vr.minY + tp.cy * vr.height))
                ctx.stroke(line, with: .color(lockColor.opacity(0.8)), lineWidth: 1.2)

                let dist = snapshot.estimatedPersonDistM.map { String(format: "  %.2fm", $0) } ?? ""
                ctx.draw(
                    Text("LOCK #\(tp.targetID)\(dist)").font(.caption.bold()).foregroundColor(lockColor),
                    at: CGPoint(x: r.minX, y: min(size.height - 8, r.maxY + 12)),
                    anchor: .leading
                )
            }
        }
        .allowsHitTesting(false)
    }
}

// MARK: - Boton Lateral Estilo iPhone AssistiveTouch + Menu Desplegable con Resorte

struct AssistiveTouchPuckIcon: View {
    let isOpen: Bool

    var body: some View {
        ZStack {
            RoundedRectangle(cornerRadius: 15, style: .continuous)
                .fill(Color(white: 0.12).opacity(0.86))
                .overlay(
                    RoundedRectangle(cornerRadius: 15, style: .continuous)
                        .stroke(Color.white.opacity(0.28), lineWidth: 1)
                )
                .shadow(color: Color.black.opacity(0.55), radius: 8, x: 0, y: 3)

            if isOpen {
                Image(systemName: "xmark")
                    .font(.system(size: 18, weight: .bold))
                    .foregroundColor(.white)
            } else {
                // Anillos concentricos clasicos de AssistiveTouch en blanco y gris
                Circle()
                    .fill(Color(white: 0.45).opacity(0.55))
                    .frame(width: 36, height: 36)
                Circle()
                    .fill(Color(white: 0.72).opacity(0.75))
                    .frame(width: 26, height: 26)
                Circle()
                    .fill(Color.white.opacity(0.95))
                    .frame(width: 16, height: 16)
            }
        }
        .frame(width: 52, height: 52)
    }
}

/// Logo minimalista monocromatico que aparece justo debajo del AssistiveTouch indicando el modo activo
struct ActiveModeUnderPuckBadge: View {
    let icon: String

    var body: some View {
        ZStack {
            Circle()
                .fill(Color(white: 0.12).opacity(0.88))
                .overlay(
                    Circle().stroke(Color.white.opacity(0.32), lineWidth: 1)
                )
                .shadow(color: Color.black.opacity(0.45), radius: 4, x: 0, y: 2)

            Image(systemName: icon)
                .font(.system(size: 14, weight: .semibold))
                .foregroundColor(.white)
        }
        .frame(width: 30, height: 30)
    }
}

/// Capsula individual monocromatica que se "desprende" fisicamente desde el boton AssistiveTouch
struct DetachedMenuChip: View {
    let icon: String
    let label: String
    let isActive: Bool
    let isExpanded: Bool
    let originDelta: CGSize
    let index: Int
    let action: () -> Void

    var body: some View {
        Button(action: action) {
            HStack(spacing: 6) {
                Image(systemName: icon)
                    .font(.system(size: 12, weight: .semibold))
                Text(label)
                    .font(.system(size: 12, weight: .semibold))
                    .lineLimit(1)
            }
            .padding(.horizontal, 11)
            .padding(.vertical, 8)
            .foregroundColor(isActive ? Color.black : Color.white)
            .background(
                Capsule()
                    .fill(isActive ? Color.white : Color(white: 0.14).opacity(0.92))
            )
            .overlay(
                Capsule()
                    .stroke(isActive ? Color.white : Color(white: 0.42).opacity(0.75), lineWidth: 1)
            )
            .shadow(color: Color.black.opacity(0.45), radius: 4, x: 0, y: 2)
        }
        .buttonStyle(.plain)
        .offset(isExpanded ? .zero : originDelta)
        .scaleEffect(isExpanded ? 1.0 : 0.08)
        .opacity(isExpanded ? 1.0 : 0.0)
        .animation(
            .spring(response: 0.38, dampingFraction: 0.74)
                .delay(isExpanded ? Double(index) * 0.018 : 0.0),
            value: isExpanded
        )
    }
}

// MARK: - HUD Principal Minimalista

struct TacticalHUDView: View {
    @ObservedObject var coordinator: FlightCoordinator
    @ObservedObject var machine: DroneStateMachine

    @State private var menuOpen = false
    /// Lado donde esta anclado el boton AssistiveTouch (true = borde derecho, false = borde izquierdo)
    @State private var dockedRight = true
    /// Altura relativa [0.22 .. 0.72] del boton lateral en pantalla
    @State private var puckNormalizedY: CGFloat = 0.44
    @GestureState private var dragTranslation: CGSize = .zero

    init(coordinator: FlightCoordinator) {
        self.coordinator = coordinator
        self.machine = coordinator.stateMachine
    }

    var body: some View {
        let snap = machine.latestSnapshot

        GeometryReader { geo in
            let size = geo.size
            let puckPos = currentPuckPosition(in: size)

            ZStack {
                Color.black.ignoresSafeArea()
                VideoLayerView(renderer: coordinator.renderer).ignoresSafeArea()
                DetectionOverlay(detections: coordinator.detections, snapshot: snap).ignoresSafeArea()

                // 1. Capa base del HUD (Barra superior sutil + Joysticks + SOLO Voz y PANICO abajo)
                VStack(spacing: 6) {
                    topMonochromeBar(snap)
                    if snap.mode == .fireVerify { fireVerifyBar(snap) }
                    if let alert = snap.confirmedFireAlert { fireAlertCard(alert) }
                    Spacer()
                    bottomMinimalBar(snap)
                }
                .padding(.horizontal, 12)
                .padding(.vertical, 8)

                // 2. Fondo sutil para cerrar el menu AssistiveTouch tocando afuera
                if menuOpen {
                    Color.black.opacity(0.32)
                        .ignoresSafeArea()
                        .transition(.opacity)
                        .onTapGesture {
                            closeMenu()
                        }
                }

                // 3. Panel flotante cuyas opciones se desprenden desde la posicion del boton lateral
                assistiveDetachedPanel(in: size, puckPos: puckPos, snap: snap)
                    .allowsHitTesting(menuOpen)

                // 4. Boton Lateral estilo iPhone AssistiveTouch (siempre accesible y arrastrable)
                AssistiveTouchPuckIcon(isOpen: menuOpen)
                    .position(
                        x: puckPos.x + dragTranslation.width,
                        y: puckPos.y + dragTranslation.height
                    )
                    .onTapGesture {
                        withAnimation(.spring(response: 0.36, dampingFraction: 0.75)) {
                            menuOpen.toggle()
                        }
                    }
                    .gesture(
                        DragGesture(minimumDistance: 8)
                            .updating($dragTranslation) { value, state, _ in
                                state = value.translation
                            }
                            .onEnded { value in
                                let finalX = puckPos.x + value.translation.width
                                let finalY = puckPos.y + value.translation.height
                                withAnimation(.spring(response: 0.32, dampingFraction: 0.78)) {
                                    dockedRight = finalX >= (size.width * 0.5)
                                    let clampedY = max(size.height * 0.20, min(size.height * 0.72, finalY))
                                    puckNormalizedY = clampedY / max(1.0, size.height)
                                }
                            }
                    )

                // 5. Logo del modo activo debajo del AssistiveTouch (Sigueme, Patrulla, Busca Humo o Hover)
                if let modeIcon = activeModeBadgeIcon(for: snap.mode) {
                    ActiveModeUnderPuckBadge(icon: modeIcon)
                        .position(
                            x: puckPos.x + dragTranslation.width,
                            y: puckPos.y + dragTranslation.height + 44
                        )
                        .opacity(menuOpen ? 0.0 : 1.0)
                        .scaleEffect(menuOpen ? 0.5 : 1.0)
                        .animation(.spring(response: 0.30, dampingFraction: 0.75), value: snap.mode)
                        .animation(.spring(response: 0.28, dampingFraction: 0.80), value: menuOpen)
                        .allowsHitTesting(false)
                }
            }
        }
    }

    // MARK: - Posicion del Boton Lateral

    private func currentPuckPosition(in size: CGSize) -> CGPoint {
        let marginX: CGFloat = 34
        let x = dockedRight ? (size.width - marginX) : marginX
        let y = max(76, min(size.height - 96, size.height * puckNormalizedY))
        return CGPoint(x: x, y: y)
    }

    private func closeMenu() {
        withAnimation(.spring(response: 0.30, dampingFraction: 0.82)) {
            menuOpen = false
        }
    }

    // MARK: - Opciones que se desprenden del AssistiveTouch

    private func assistiveDetachedPanel(
        in size: CGSize,
        puckPos: CGPoint,
        snap: StateMachineSnapshot
    ) -> some View {
        // El panel aparece justo al costado interior del boton lateral y cada chip nace desde `originDelta`
        let panelCenterX: CGFloat = dockedRight
            ? max(size.width * 0.50, puckPos.x - 235)
            : min(size.width * 0.50, puckPos.x + 235)
        let panelCenterY: CGFloat = max(size.height * 0.48, min(size.height * 0.54, puckPos.y))
        let originDelta = CGSize(
            width: puckPos.x - panelCenterX,
            height: puckPos.y - panelCenterY
        )

        return VStack(alignment: dockedRight ? .trailing : .leading, spacing: 8) {
            // Fila 1: Modos principales de IA y Vuelo Autonomo
            HStack(spacing: 7) {
                DetachedMenuChip(
                    icon: "figure.walk",
                    label: "Sigueme",
                    isActive: snap.mode == .followMe,
                    isExpanded: menuOpen,
                    originDelta: originDelta,
                    index: 0
                ) {
                    coordinator.setMode(.followMe)
                    closeMenu()
                }

                DetachedMenuChip(
                    icon: "square.dashed",
                    label: "Patrulla 5x5",
                    isActive: snap.mode == .patrol5x5,
                    isExpanded: menuOpen,
                    originDelta: originDelta,
                    index: 1
                ) {
                    coordinator.setMode(.patrol5x5)
                    closeMenu()
                }

                DetachedMenuChip(
                    icon: "dot.radiowaves.left.and.right",
                    label: "Busca Humo",
                    isActive: snap.mode == .scanSmoke,
                    isExpanded: menuOpen,
                    originDelta: originDelta,
                    index: 2
                ) {
                    coordinator.setMode(.scanSmoke)
                    closeMenu()
                }

                DetachedMenuChip(
                    icon: "pause.circle",
                    label: "Hover",
                    isActive: snap.mode == .manualIdle,
                    isExpanded: menuOpen,
                    originDelta: originDelta,
                    index: 3
                ) {
                    coordinator.setMode(.manualIdle)
                    closeMenu()
                }
            }

            // Fila 2: Modo de Velocidad y Ajuste fino de Velocidad
            HStack(spacing: 7) {
                DetachedMenuChip(
                    icon: "speedometer",
                    label: "Modo: \(machine.speedProfile.rawValue) (\(String(format: "%.2f", machine.maxSpeedMS))m/s)",
                    isActive: machine.speedProfile == .sport,
                    isExpanded: menuOpen,
                    originDelta: originDelta,
                    index: 4
                ) {
                    coordinator.cycleSpeedProfile()
                }

                DetachedMenuChip(
                    icon: "minus",
                    label: "Vel -",
                    isActive: false,
                    isExpanded: menuOpen,
                    originDelta: originDelta,
                    index: 5
                ) {
                    coordinator.adjustSpeed(makeFaster: false)
                }

                DetachedMenuChip(
                    icon: "plus",
                    label: "Vel +",
                    isActive: false,
                    isExpanded: menuOpen,
                    originDelta: originDelta,
                    index: 6
                ) {
                    coordinator.adjustSpeed(makeFaster: true)
                }
            }

            // Fila 3: Acciones fisicas del dron (Fijar Aqui, Despegar, Aterrizar, Armar)
            HStack(spacing: 7) {
                DetachedMenuChip(
                    icon: "eye",
                    label: machine.gazeOnlyFollow ? "Solo Mirada (Fijo)" : "Dist 1.0m Activa",
                    isActive: machine.gazeOnlyFollow,
                    isExpanded: menuOpen,
                    originDelta: originDelta,
                    index: 7
                ) {
                    coordinator.calibrateCurrentFollowDistance()
                }

                DetachedMenuChip(
                    icon: "arrow.up.to.line",
                    label: "Despegar",
                    isActive: false,
                    isExpanded: menuOpen,
                    originDelta: originDelta,
                    index: 8
                ) {
                    coordinator.takeoff()
                    closeMenu()
                }

                DetachedMenuChip(
                    icon: "arrow.down.to.line",
                    label: "Aterrizar",
                    isActive: false,
                    isExpanded: menuOpen,
                    originDelta: originDelta,
                    index: 9
                ) {
                    coordinator.land()
                    closeMenu()
                }

                DetachedMenuChip(
                    icon: "bolt.horizontal",
                    label: coordinator.isArmed ? "ARMADO" : "Armar",
                    isActive: coordinator.isArmed,
                    isExpanded: menuOpen,
                    originDelta: originDelta,
                    index: 10
                ) {
                    coordinator.toggleArm()
                }
            }

            // Fila 4: Camara e Inversores de Ejes
            HStack(spacing: 7) {
                DetachedMenuChip(
                    icon: "camera.rotate",
                    label: coordinator.usingPhoneCamera ? "Cam: iPhone" : "Cam: Dron",
                    isActive: !coordinator.usingPhoneCamera,
                    isExpanded: menuOpen,
                    originDelta: originDelta,
                    index: 11
                ) {
                    coordinator.toggleCameraSource()
                }

                DetachedMenuChip(
                    icon: "arrow.up.arrow.down",
                    label: machine.invertPitchAxis ? "Avance: INV" : "Inv. Avance",
                    isActive: machine.invertPitchAxis,
                    isExpanded: menuOpen,
                    originDelta: originDelta,
                    index: 12
                ) {
                    coordinator.toggleInvertPitch()
                }

                DetachedMenuChip(
                    icon: "arrow.left.arrow.right",
                    label: machine.invertYawRollAxis ? "Giro: INV" : "Inv. Giro",
                    isActive: machine.invertYawRollAxis,
                    isExpanded: menuOpen,
                    originDelta: originDelta,
                    index: 13
                ) {
                    coordinator.toggleInvertYawRoll()
                }
            }
        }
        .padding(12)
        .background(
            RoundedRectangle(cornerRadius: 20, style: .continuous)
                .fill(Color.black.opacity(menuOpen ? 0.62 : 0.0))
                .overlay(
                    RoundedRectangle(cornerRadius: 20, style: .continuous)
                        .stroke(Color.white.opacity(menuOpen ? 0.16 : 0.0), lineWidth: 1)
                )
        )
        .position(x: panelCenterX, y: panelCenterY)
    }

    private func activeModeBadgeIcon(for mode: FlightMode) -> String? {
        switch mode {
        case .followMe:
            return "figure.walk"
        case .patrol5x5:
            return "square.dashed"
        case .scanSmoke, .fireVerify, .fireConfirmed:
            return "dot.radiowaves.left.and.right"
        case .manualIdle:
            return "pause.circle"
        case .emergencyStop:
            return nil
        }
    }

    // MARK: - Barra Superior Monocromatica

    private func topMonochromeBar(_ snap: StateMachineSnapshot) -> some View {
        VStack(alignment: .leading, spacing: 3) {
            HStack(spacing: 8) {
                Text(snap.mode.rawValue)
                    .font(.subheadline.weight(.bold))
                    .foregroundColor(.white)

                Spacer()

                monochromeBadge(
                    coordinator.isArmed ? "ARMADO" : "STANDBY",
                    inverted: coordinator.isArmed
                )
                if coordinator.telephotoActive {
                    monochromeBadge("ZOOM 2X", inverted: false)
                }
                if coordinator.thermalWarning {
                    monochromeBadge("TEMP ALTA", inverted: true)
                }
            }

            Text(snap.statusBanner)
                .font(.caption)
                .foregroundColor(Color(white: 0.86))

            Text(String(
                format: "ALT %.1fm  |  %@ %.2fm/s  |  Meta %.2fm  |  %@",
                coordinator.telemetry.altitudeM,
                machine.speedProfile.rawValue,
                machine.maxSpeedMS,
                snap.targetFollowDistM,
                coordinator.connectionStatus
            ))
            .font(.caption2)
            .foregroundColor(Color(white: 0.68))

            if !coordinator.actionMessage.isEmpty {
                Text(coordinator.actionMessage)
                    .font(.caption2.weight(.medium))
                    .foregroundColor(Color(white: 0.90))
            }
        }
        .padding(.horizontal, 12)
        .padding(.vertical, 8)
        .background(
            RoundedRectangle(cornerRadius: 12, style: .continuous)
                .fill(Color.black.opacity(0.68))
                .overlay(
                    RoundedRectangle(cornerRadius: 12, style: .continuous)
                        .stroke(Color.white.opacity(0.16), lineWidth: 1)
                )
        )
    }

    private func monochromeBadge(_ text: String, inverted: Bool) -> some View {
        Text(text)
            .font(.system(size: 10, weight: .bold))
            .padding(.horizontal, 7)
            .padding(.vertical, 3)
            .foregroundColor(inverted ? Color.black : Color.white)
            .background(
                Capsule().fill(inverted ? Color.white : Color(white: 0.24))
            )
    }

    private func fireVerifyBar(_ snap: StateMachineSnapshot) -> some View {
        VStack(spacing: 3) {
            ProgressView(value: snap.fireVerifyProgress)
                .tint(.white)
                .frame(width: 240)
            Text("Verificando persistencia de humo (3.5 s)")
                .font(.caption2)
                .foregroundColor(Color(white: 0.88))
        }
        .padding(8)
        .background(Color.black.opacity(0.75))
        .cornerRadius(10)
    }

    private func fireAlertCard(_ alert: FireAlertEvent) -> some View {
        VStack(alignment: .leading, spacing: 2) {
            Text("INCENDIO CONFIRMADO (\(alert.label.uppercased()))")
                .font(.caption.bold())
            Text(String(
                format: "GPS %.5f, %.5f  |  Dist %.0fm  |  Rumbo %.0f°",
                alert.geoEstimate.latitude,
                alert.geoEstimate.longitude,
                alert.geoEstimate.groundDistanceM,
                alert.geoEstimate.bearingDeg
            ))
            .font(.caption2)
            .foregroundColor(Color(white: 0.85))
        }
        .foregroundColor(.white)
        .padding(9)
        .background(
            RoundedRectangle(cornerRadius: 10, style: .continuous)
                .fill(Color(white: 0.12).opacity(0.92))
                .overlay(
                    RoundedRectangle(cornerRadius: 10, style: .continuous)
                        .stroke(Color.white, lineWidth: 1.5)
                )
        )
    }

    // MARK: - Controles Inferiores en Pantalla (SOLO Joysticks + Voz + PANICO Rojo)

    private func bottomMinimalBar(_ snap: StateMachineSnapshot) -> some View {
        HStack(alignment: .bottom) {
            VirtualJoystickView(
                title: "Yaw / Altura",
                diameter: 146,
                aiNeedle: CGPoint(
                    x: snap.command.yawVisualRateNorm,
                    y: snap.command.throttle / MavicMiniConstants.maxSafeVerticalSpeedMS
                )
            ) { coordinator.leftStick = $0 }

            Spacer(minLength: 12)

            // Unicos dos botones visibles en la pantalla principal: VOZ (blanco/gris/negro) y PANICO (rojo)
            HStack(spacing: 14) {
                voiceMainButton
                panicRedButton
            }
            .padding(.bottom, 6)

            Spacer(minLength: 12)

            VirtualJoystickView(
                title: "Pitch / Roll",
                diameter: 146,
                aiNeedle: CGPoint(
                    x: snap.command.roll / max(0.3, machine.maxSpeedMS),
                    y: snap.command.pitch / max(0.3, machine.maxSpeedMS)
                )
            ) { coordinator.rightStick = $0 }
        }
    }

    private var voiceMainButton: some View {
        let active = coordinator.voice.isListening
        return Button(action: { coordinator.toggleVoice() }) {
            HStack(spacing: 6) {
                Image(systemName: active ? "mic.fill" : "mic.slash")
                    .font(.system(size: 14, weight: .semibold))
                Text(active ? "Voz ON" : "Voz")
                    .font(.subheadline.weight(.semibold))
            }
            .foregroundColor(active ? Color.black : Color.white)
            .frame(width: 112, height: 44)
            .background(
                Capsule()
                    .fill(active ? Color.white : Color(white: 0.14).opacity(0.88))
            )
            .overlay(
                Capsule()
                    .stroke(Color.white.opacity(active ? 1.0 : 0.30), lineWidth: 1)
            )
            .shadow(color: Color.black.opacity(0.45), radius: 4, x: 0, y: 2)
        }
        .buttonStyle(.plain)
    }

    /// Unico boton en color ROJO de toda la aplicacion
    private var panicRedButton: some View {
        Button(action: { coordinator.panic() }) {
            Text("PANICO")
                .font(.subheadline.weight(.bold))
                .foregroundColor(.white)
                .frame(width: 124, height: 44)
                .background(
                    Capsule().fill(Color.red)
                )
                .shadow(color: Color.black.opacity(0.50), radius: 5, x: 0, y: 2)
        }
        .buttonStyle(.plain)
    }
}
