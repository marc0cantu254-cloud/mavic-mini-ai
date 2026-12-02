//
//  FlightTypes.swift
//  MavicMiniAI
//
//  Estructuras centrales de telemetria, comandos Virtual Stick (20 Hz),
//  detecciones fusionadas (YOLO11n + Esqueleto Humano Apple Vision + Huella de Color)
//  y perfiles reales de persecucion para el DJI Mavic Mini 1.
//

import Foundation
import CoreGraphics

/// Constantes opticas y fisicas calibradas para el DJI Mavic Mini 1 (MT1SS5 / MT1SD25)
public enum MavicMiniConstants {
    /// FOV horizontal real en modo video 16:9 (FOV diagonal = 83 deg)
    public static let horizontalFOVDeg: Double = 73.7
    /// FOV vertical real en modo video 16:9
    public static let verticalFOVDeg: Double = 45.7
    /// Velocidad horizontal maxima permitida en modo Sport (2.00 m/s con rampa progresiva equilibrada)
    public static let maxSafeAutonomousSpeedMS: Double = 2.00
    /// Velocidad angular maxima en Yaw (85 deg/s para giros rapidos de mirada en modo Sport)
    public static let maxSafeYawRateDegS: Double = 85.0
    /// Velocidad vertical maxima en Throttle (m/s)
    public static let maxSafeVerticalSpeedMS: Double = 0.65
    /// Rango fisico de las palancas del control remoto DJI en MSDK v4 [-660 .. +660]
    public static let djiRCStickMaxRawValue: Double = 660.0
}

/// Perfiles de Velocidad de Vuelo (seleccionables en vivo desde el HUD)
public enum FlightSpeedProfile: String, CaseIterable, Identifiable {
    case cine   = "CINE"
    case normal = "NORMAL"
    case sport  = "SPORT"

    public var id: String { rawValue }

    /// Velocidad maxima en m/s:
    /// - CINE (0.50 m/s): interiores o espacios reducidos (ajustable hasta 0.20 m/s con Vel -)
    /// - NORMAL (1.30 m/s): paso real de caminata humana (~4.7 km/h)
    /// - SPORT (2.20 m/s): persecucion agil / paso rapido (~8.0 km/h)
    public var defaultSpeedMS: Double {
        switch self {
        case .cine:   return 0.35  // Exactamente la velocidad ultra suave actual
        case .normal: return 1.05  // Paso firme de caminata manteniendo 1.00m
        case .sport:  return 1.85  // Persecucion rapida y energetica con rampa progresiva
        }
    }

    public var maxYawRateDegS: Double {
        switch self {
        case .cine:   return 24.0  // Giro de mirada suave tipo cine (igual al actual)
        case .normal: return 52.0  // Giro de mirada agil (mas del doble de rapido)
        case .sport:  return 82.0  // Giro de mirada instantaneo y amortiguado
        }
    }
}

/// Modos de la Maquina de Estados de Vuelo
public enum FlightMode: String, CaseIterable, Identifiable {
    case manualIdle    = "MANUAL / HOVER"
    case patrol5x5     = "PATRULLA 5x5m"
    case scanSmoke     = "BUSCA HUMO 360"
    case fireVerify    = "VERIFICANDO INCENDIO"
    case fireConfirmed = "ALERTA INCENDIO!"
    case followMe      = "SIGUEME PRO"
    case emergencyStop = "PARADA EMERGENCIA"

    public var id: String { rawValue }
}

/// Paquete exacto de control que se envia a 20 Hz a DJIVirtualStickFlightControlData + DJIGimbal
public struct VirtualStickCommand: Equatable {
    /// Avanzar (+) / Retroceder (-) en m/s [-2.20 .. +2.20]
    public var pitch: Double = 0.0
    /// Desplazamiento lateral Derecha (+) / Izquierda (-) en m/s [-1.50 .. +1.50]
    public var roll: Double = 0.0
    /// Giro Horario (+) / Antihorario (-) en deg/s, o rumbo absoluto [-180..180] si yawIsAngleMode == true
    public var yaw: Double = 0.0
    /// Subir (+) / Bajar (-) altura en m/s [-0.65 .. +0.65]
    public var throttle: Double = 0.0
    /// false = DJIVirtualStickYawControlModeAngularVelocity, true = DJIVirtualStickYawControlModeAngle
    public var yawIsAngleMode: Bool = false
    /// Deflexion visual normalizada [-1.0 .. +1.0] para dibujar el joystick izquierdo en el HUD
    public var yawVisualRateNorm: Double = 0.0
    /// Angulo vertical de la camara [-90.0 mirando al suelo .. 0.0 mirando al horizonte]
    public var gimbalPitchDeg: Double = -12.0
    /// Indica si el Escudo Frontal bloqueo el avance en este ciclo
    public var activeBrake: Bool = false

    public init(
        pitch: Double = 0.0,
        roll: Double = 0.0,
        yaw: Double = 0.0,
        throttle: Double = 0.0,
        yawIsAngleMode: Bool = false,
        yawVisualRateNorm: Double = 0.0,
        gimbalPitchDeg: Double = -12.0,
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
    public var throttle: Double = 0.0
    public var yaw: Double = 0.0
    public var pitch: Double = 0.0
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
    public var altitudeM: Double = 1.8
    public var headingDeg: Double = 0.0
    public var velocityForwardMS: Double = 0.0
    public var velocityRightMS: Double = 0.0
    public var batteryPct: Int = 95
    public var rcPhysicalStickDeflection: Double = 0.0
    public var isConnected: Bool = false
    public var isFlying: Bool = false

    public init() {}
}

/// Caja de deteccion enriquecida con escala esqueletica inmune a recorte de piernas y firma de color
public struct DetectionBox: Equatable, Identifiable {
    public let id = UUID()
    public let label: String                // "person", "smoke", "fire"
    public let confidence: Double
    public let cx: Double                   // Centro X [0..1] (pecho/torso cuando hay esqueleto)
    public let cy: Double                   // Centro Y [0..1]
    public let w: Double                    // Ancho visual [0..1]
    public let h: Double                    // Alto visual [0..1]
    /// Escala efectiva de cuerpo completo compensada con hombros/torso (no salta cuando a 1.5m se cortan las piernas!)
    public let effectiveScale: Double
    /// Firma cromatica normalizada del torso (RGB/Luma/Croma) para re-identificacion de tu ropa
    public let torsoSignature: [Float]?

    public init(
        label: String,
        confidence: Double,
        cx: Double,
        cy: Double,
        w: Double,
        h: Double,
        effectiveScale: Double? = nil,
        torsoSignature: [Float]? = nil
    ) {
        self.label = label
        self.confidence = confidence
        self.cx = cx
        self.cy = cy
        self.w = w
        self.h = h
        self.effectiveScale = effectiveScale ?? h
        self.torsoSignature = torsoSignature
    }

    public var x1: Double { max(0.0, cx - w * 0.5) }
    public var y1: Double { max(0.0, cy - h * 0.5) }
    public var x2: Double { min(1.0, cx + w * 0.5) }
    public var y2: Double { min(1.0, cy + h * 0.5) }
}

/// Objetivo humano enganchado con cinematica real compensada por giro del dron
public struct TrackedTarget: Equatable {
    public let targetID: Int
    public let cx: Double
    public let cy: Double
    public let w: Double
    public let h: Double
    public let effectiveScale: Double
    public let estimatedDistanceM: Double
    /// Velocidad horizontal real en imagen (compensada por el giro Yaw del propio dron)
    public let vx: Double
    public let vy: Double
    /// Velocidad radial real en m/s (+ alejandose del dron, - acercandose al dron)
    public let radialVelocityMS: Double
    public let confidence: Double
    public let isCoasting: Bool
    public let coastProgress: Double
}

/// Coordenada GPS calculada a distancia mediante raycasting trigonometrico
public struct GeoPointEstimate: Equatable {
    public let latitude: Double
    public let longitude: Double
    public let groundDistanceM: Double
    public let bearingDeg: Double
}

/// Alerta confirmada tras superar la ventana anti-falsas alarmas de 3.5 segundos
public struct FireAlertEvent: Equatable {
    public let label: String
    public let confidence: Double
    public let persistenceRatio: Double
    public let geoEstimate: GeoPointEstimate
    public let droneAltitudeM: Double
    public let gimbalPitchDeg: Double
    public let timestamp: Date = Date()
}

/// Fotografia instantanea del estado completo a 20 Hz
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
