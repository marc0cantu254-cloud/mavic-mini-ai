//
//  FlightTypes.swift
//  MavicMiniAI
//
//  Estructuras centrales de telemetria, comandos Virtual Stick (20 Hz),
//  cajas de deteccion Core ML y eventos de alerta para el DJI Mavic Mini 1.
//

import Foundation
import CoreGraphics

/// Constantes opticas y de seguridad del DJI Mavic Mini 1 (MT1SS5 / MT1SD25)
public enum MavicMiniConstants {
    /// FOV horizontal real en modo video 16:9 (FOV diagonal = 83 deg)
    public static let horizontalFOVDeg: Double = 73.7
    /// FOV vertical real en modo video 16:9
    public static let verticalFOVDeg: Double = 45.7
    /// Tope duro de velocidad autonoma por seguridad (0.5 a 1.0 m/s en especificacion)
    public static let maxSafeAutonomousSpeedMS: Double = 0.85
    /// Velocidad angular maxima autonoma en Yaw (grados/segundo)
    public static let maxSafeYawRateDegS: Double = 45.0
    /// Velocidad vertical maxima autonoma en Throttle (m/s)
    public static let maxSafeVerticalSpeedMS: Double = 0.60
    /// Rango fisico de las palancas del control remoto DJI en MSDK v4 [-660 .. +660]
    public static let djiRCStickMaxRawValue: Double = 660.0
}

/// Perfiles de Velocidad de Vuelo (seleccionables en vivo desde el HUD)
public enum FlightSpeedProfile: String, CaseIterable, Identifiable {
    case cine   = "CINE (Lento)"
    case normal = "NORMAL"
    case sport  = "RAPIDO"

    public var id: String { rawValue }

    public var defaultSpeedMS: Double {
        switch self {
        case .cine:   return 0.30
        case .normal: return 0.55
        case .sport:  return 0.85
        }
    }

    public var maxYawRateDegS: Double {
        switch self {
        case .cine:   return 22.0
        case .normal: return 34.0
        case .sport:  return 45.0
        }
    }
}

/// Modos de la Maquina de Estados de Vuelo
public enum FlightMode: String, CaseIterable, Identifiable {
    case manualIdle    = "MANUAL / HOVER (PILOTO)"
    case patrol5x5     = "PATRULLA 5x5m"
    case scanSmoke     = "BUSCA HUMO 360"
    case fireVerify    = "VERIFICANDO INCENDIO"
    case fireConfirmed = "ALERTA INCENDIO!"
    case followMe      = "SIGUEME (LARGO ALCANCE)"
    case emergencyStop = "PARADA EMERGENCIA"

    public var id: String { rawValue }
}

/// Paquete exacto de control que se envia a 20 Hz a DJIVirtualStickFlightControlData + DJIGimbal
public struct VirtualStickCommand: Equatable {
    /// Avanzar (+) / Retroceder (-) en m/s [-0.85 .. +0.85]
    public var pitch: Double = 0.0
    /// Desplazamiento lateral Derecha (+) / Izquierda (-) en m/s [-0.85 .. +0.85]
    public var roll: Double = 0.0
    /// Giro Horario (+) / Antihorario (-) en deg/s, o rumbo absoluto [-180..180] si yawIsAngleMode == true
    public var yaw: Double = 0.0
    /// Subir (+) / Bajar (-) altura en m/s [-0.60 .. +0.60]
    public var throttle: Double = 0.0
    /// false = DJIVirtualStickYawControlModeAngularVelocity, true = DJIVirtualStickYawControlModeAngle
    public var yawIsAngleMode: Bool = false
    /// Deflexion visual normalizada [-1.0 .. +1.0] para dibujar el joystick izquierdo en el HUD
    public var yawVisualRateNorm: Double = 0.0
    /// Angulo vertical de la camara [-90.0 mirando al suelo .. 0.0 mirando al horizonte]
    public var gimbalPitchDeg: Double = -14.0
    /// Indica si el Escudo Frontal (Profundidad + Flujo Optico) bloqueo el avance en este ciclo
    public var activeBrake: Bool = false

    public init(
        pitch: Double = 0.0,
        roll: Double = 0.0,
        yaw: Double = 0.0,
        throttle: Double = 0.0,
        yawIsAngleMode: Bool = false,
        yawVisualRateNorm: Double = 0.0,
        gimbalPitchDeg: Double = -14.0,
        activeBrake: Bool = false
    ) {
        self.pitch = pitch
        self.roll = roll
        self.yaw = yaw
        self.throttle = throttle
        self.yawIsAngleMode = yawIsAngleMode
        self.yawVisualRateNorm = yawVisualRateNorm
        self.gimbalPitchDeg = gimbalPitchDeg
        self.activeBrake = activeBrake
    }

    public static let zeroHover = VirtualStickCommand()
}

/// Entrada de Joysticks Modo 2 (tactiles en pantalla o palancas fisicas del control DJI) en [-1.0 .. +1.0]
public struct ManualStickInput: Equatable {
    /// Stick Izquierdo Y: Subir (+) / Bajar (-)
    public var throttle: Double = 0.0
    /// Stick Izquierdo X: Giro Derecha (+) / Izquierda (-)
    public var yaw: Double = 0.0
    /// Stick Derecho Y: Avanzar (+) / Retroceder (-)
    public var pitch: Double = 0.0
    /// Stick Derecho X: Derecha (+) / Izquierda (-)
    public var roll: Double = 0.0

    public init(throttle: Double = 0.0, yaw: Double = 0.0, pitch: Double = 0.0, roll: Double = 0.0) {
        self.throttle = throttle
        self.yaw = yaw
        self.pitch = pitch
        self.roll = roll
    }

    public var maxDeflection: Double {
        max(max(abs(throttle), abs(yaw)), max(abs(pitch), abs(roll)))
    }
}

/// Telemetria en tiempo real proveniente de DJIFlightControllerState y DJIRemoteController
public struct DroneTelemetry: Equatable {
    public var latitude: Double = 19.432608
    public var longitude: Double = -99.133209
    public var altitudeM: Double = 12.0
    public var headingDeg: Double = 0.0
    public var velocityForwardMS: Double = 0.0
    public var velocityRightMS: Double = 0.0
    public var batteryPct: Int = 95
    /// Deflexion maxima [0.0 .. 1.0] detectada en las palancas fisicas del mando DJI
    public var rcPhysicalStickDeflection: Double = 0.0
    public var isConnected: Bool = false
    public var isFlying: Bool = false

    public init() {}
}

/// Caja de deteccion normalizada [0.0 .. 1.0] entregada por Vision / Core ML (YOLO11n)
public struct DetectionBox: Equatable, Identifiable {
    public let id = UUID()
    public let label: String       // "person", "smoke", "fire"
    public let confidence: Double
    public let cx: Double          // Centro X [0..1] (0 = izquierda, 1 = derecha)
    public let cy: Double          // Centro Y [0..1] (0 = arriba, 1 = abajo)
    public let w: Double           // Ancho [0..1]
    public let h: Double           // Alto [0..1]

    public init(label: String, confidence: Double, cx: Double, cy: Double, w: Double, h: Double) {
        self.label = label
        self.confidence = confidence
        self.cx = cx
        self.cy = cy
        self.w = w
        self.h = h
    }

    public var x1: Double { max(0.0, cx - w * 0.5) }
    public var y1: Double { max(0.0, cy - h * 0.5) }
    public var x2: Double { min(1.0, cx + w * 0.5) }
    public var y2: Double { min(1.0, cy + h * 0.5) }
}

/// Objetivo humano enganchado con identidad persistente para el modo "Sigueme"
public struct TrackedTarget: Equatable {
    public let targetID: Int
    public let cx: Double
    public let cy: Double
    public let w: Double
    public let h: Double
    public let vx: Double
    public let vy: Double
    public let confidence: Double
    public let isCoasting: Bool
}

/// Coordenada GPS calculada a distancia mediante raycasting trigonometrico (Altura + Gimbal + Brujula)
public struct GeoPointEstimate: Equatable {
    public let latitude: Double
    public let longitude: Double
    public let groundDistanceM: Double
    public let bearingDeg: Double
}

/// Alerta confirmada tras superar la ventana anti-falsas alarmas de 3.5 segundos (>= 70% persistencia)
public struct FireAlertEvent: Equatable {
    public let label: String
    public let confidence: Double
    public let persistenceRatio: Double
    public let geoEstimate: GeoPointEstimate
    public let droneAltitudeM: Double
    public let gimbalPitchDeg: Double
    public let timestamp: Date = Date()
}

/// Fotografia instantanea del estado completo a 20 Hz para actualizar Virtual Stick y la UI en SwiftUI
public struct StateMachineSnapshot: Equatable {
    public let mode: FlightMode
    public let command: VirtualStickCommand
    public let statusBanner: String
    public let trackedPerson: TrackedTarget?
    public let estimatedPersonDistM: Double?
    public let targetFollowDistM: Double
    public let fireVerifyProgress: Double
    public let confirmedFireAlert: FireAlertEvent?
    public let frontalHazardScore: Double
    public let patrolLegIndex: Int
    public let patrolLegDistanceM: Double
}
