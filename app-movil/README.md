# Fase 2 y 3 (`/app-movil/MavicMiniAI`): app iOS en Swift

> Estado: **código escrito pero aún NO compilado ni probado** (no hay Xcode en Windows). La primera
> compilación real será en la Fase 4 (GitHub Actions en macOS). Espera algunos errores de compilación
> y ajustes de API del SDK de DJI en esa primera pasada.

## Estructura

| Carpeta | Archivo | Responsabilidad |
| :--- | :--- | :--- |
| `Core/` | `FlightTypes.swift` | Telemetría, `VirtualStickCommand`, `ManualStickInput`, detecciones, alertas. |
| `Core/` | `PIDController.swift` | PID con derivada filtrada, curva Expo, distancia de *Sígueme*, GPS de incendios. |
| `Core/` | `TargetPersonTracker.swift` | Tracker de identidad de largo alcance (predicción + escala + coasting). |
| `Core/` | `SafetyWatchdog.swift` | Palancas físicas RC, topes de velocidad/altura, Dead-Man de visión. |
| `Core/` | `VirtualStickManager.swift` | Bucle 20 Hz a DJI MSDK v4, gimbal, despegue/aterrizaje/RTH, **timeout de comando obsoleto**. |
| `Core/` | `DroneStateMachine.swift` | Estados (manual, patrulla, humo, verificación, sígueme, emergencia). |
| `Vision/` | `VisionPipeline.swift` | Core ML + Vision: YOLO personas/fuego, Zoom 2×, flujo óptico + profundidad, throttling térmico. |
| `Vision/` | `VideoFrameSources.swift` | Cámara del iPhone (simulación) y video del Mavic vía `DJIVideoPreviewer`. |
| `Voice/` | `VoiceCommandManager.swift` | Voz es-MX on-device, palabras completas, cooldown. |
| `UI/` | `TacticalHUDView.swift`, `VideoLayerView.swift` | Cabina SwiftUI: video, cajas, joysticks táctiles, armado, RTH, pánico. |
| `App/` | `FlightCoordinator.swift`, `DJIConnection.swift`, `MavicMiniAIApp.swift` | Cableado general, registro del SDK, entrada de la app. |

## Modelos Core ML (del notebook de Colab)

Arrastra al target de Xcode (con "Add to target" marcado): `YOLO11n_Person.mlpackage`,
`YOLO11n_FireSmoke.mlpackage`, `DepthAnythingV2_Small.mlpackage`. Si falta alguno, el HUD no se cae:
simplemente esa función no produce detecciones (la barra superior no lo avisa aún; ver `modelsStatus`).

## Seguridad: cómo funciona el armado

1. La app inicia **desarmada** ("DRY-RUN"): los modos de IA calculan comandos y los muestran, pero **no se envía nada al dron**.
2. **Armar IA** pide confirmación y activa Virtual Stick.
3. Mover una **palanca física** del control apaga Virtual Stick de inmediato (con Virtual Stick activo el firmware ignora las palancas, por eso hay que apagarlo).
4. Si la app se congela, el bucle de 20 Hz fuerza *hover* tras 300 ms sin comandos nuevos; si se congela la visión, los modos de IA fuerzan *hover* tras 350 ms.

## Pendiente de validar en hardware (con hélices fuera y simulador de DJI Assistant 2)

- Intercambio de ejes `pitch`/`roll` en modo `body` + `velocity` (`useDJIBodyVelocityAxisSwap`).
- Puente de frames `DJIVideoPreviewer` → `CVPixelBuffer` (nombres exactos según tu versión de DJIWidget).
- Signo y escala del flujo óptico (`flowNormalization`) y umbral de profundidad.
- Latencia real video→inferencia→comando y calibración de las ganancias PID.
