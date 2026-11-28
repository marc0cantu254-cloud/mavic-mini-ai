//
//  VoiceCommandManager.swift
//  MavicMiniAI
//
//  Comandos de voz en espanol (es-MX) con SFSpeechRecognizer, preferentemente on-device
//  (funciona sin red en campo). Detecta palabras completas (no subcadenas) para evitar falsos
//  positivos, aplica cooldown y reinicia la sesion tras cada comando para no re-disparar.
//
//  Comandos: "sigueme", "patrulla", "busca humo / fuego / incendio", "detente / alto / basta / stop",
//  "emergencia / panico". Ojo: viento y ruido de helices degradan el reconocimiento; los botones
//  tactiles siguen siendo la via confiable.
//

import Foundation
import Speech
import AVFoundation

public enum VoiceCommand: Equatable {
    case followMe
    case patrol
    case scanSmoke
    case stop
    case panic
}

public final class VoiceCommandManager: NSObject, ObservableObject {
    @Published public private(set) var isListening = false
    @Published public private(set) var lastHeard = ""
    @Published public private(set) var statusMessage = "Voz apagada"

    public var onCommand: ((VoiceCommand) -> Void)?

    private let recognizer = SFSpeechRecognizer(locale: Locale(identifier: "es-MX"))
    private let audioEngine = AVAudioEngine()
    private var request: SFSpeechAudioBufferRecognitionRequest?
    private var task: SFSpeechRecognitionTask?
    private var wantsListening = false
    private var lastCommandTime: TimeInterval = 0
    private let cooldownSec: TimeInterval = 1.5

    // MARK: - API publica

    public func start() {
        wantsListening = true
        SFSpeechRecognizer.requestAuthorization { [weak self] status in
            DispatchQueue.main.async {
                guard let self = self else { return }
                guard status == .authorized else {
                    self.statusMessage = "Permiso de reconocimiento de voz denegado"
                    self.wantsListening = false
                    return
                }
                AVAudioSession.sharedInstance().requestRecordPermission { granted in
                    DispatchQueue.main.async {
                        guard granted else {
                            self.statusMessage = "Permiso de microfono denegado"
                            self.wantsListening = false
                            return
                        }
                        self.beginSession()
                    }
                }
            }
        }
    }

    public func stop() {
        wantsListening = false
        teardown()
        isListening = false
        statusMessage = "Voz apagada"
    }

    // MARK: - Sesion de reconocimiento

    private func beginSession() {
        guard wantsListening else { return }
        guard let recognizer = recognizer, recognizer.isAvailable else {
            statusMessage = "Reconocedor es-MX no disponible"
            return
        }
        teardown()

        do {
            let session = AVAudioSession.sharedInstance()
            try session.setCategory(.playAndRecord, mode: .measurement, options: [.duckOthers, .allowBluetooth])
            try session.setActive(true, options: .notifyOthersOnDeactivation)

            let req = SFSpeechAudioBufferRecognitionRequest()
            req.shouldReportPartialResults = true
            req.contextualStrings = ["sígueme", "patrulla", "busca humo", "detente", "emergencia", "pánico"]
            if recognizer.supportsOnDeviceRecognition { req.requiresOnDeviceRecognition = true }
            request = req

            let input = audioEngine.inputNode
            let format = input.outputFormat(forBus: 0)
            input.removeTap(onBus: 0)
            input.installTap(onBus: 0, bufferSize: 1024, format: format) { [weak req] buffer, _ in
                req?.append(buffer)
            }
            audioEngine.prepare()
            try audioEngine.start()

            task = recognizer.recognitionTask(with: req) { [weak self] result, error in
                DispatchQueue.main.async { self?.handle(result: result, error: error) }
            }
            isListening = true
            statusMessage = recognizer.supportsOnDeviceRecognition ? "Escuchando (on-device)" : "Escuchando (requiere red)"
        } catch {
            statusMessage = "Error de audio: \(error.localizedDescription)"
            isListening = false
            scheduleRestart(after: 1.5)
        }
    }

    private func handle(result: SFSpeechRecognitionResult?, error: Error?) {
        if let result = result {
            let transcript = result.bestTranscription.formattedString
            lastHeard = transcript

            let now = ProcessInfo.processInfo.systemUptime
            if now - lastCommandTime >= cooldownSec, let command = Self.parse(transcript) {
                lastCommandTime = now
                onCommand?(command)
                scheduleRestart(after: 0.3) // limpia la transcripcion acumulada
                return
            }
            if result.isFinal {
                scheduleRestart(after: 0.3)
                return
            }
        }
        if error != nil {
            // Apple corta sesiones largas (~1 min) o por silencio: reiniciar
            scheduleRestart(after: 0.8)
        }
    }

    private func scheduleRestart(after delay: TimeInterval) {
        guard wantsListening else { return }
        teardown()
        DispatchQueue.main.asyncAfter(deadline: .now() + delay) { [weak self] in
            self?.beginSession()
        }
    }

    private func teardown() {
        task?.cancel()
        task = nil
        request?.endAudio()
        request = nil
        if audioEngine.isRunning { audioEngine.stop() }
        audioEngine.inputNode.removeTap(onBus: 0)
    }

    // MARK: - Parser (palabras completas, sin acentos)

    static func parse(_ transcript: String) -> VoiceCommand? {
        let folded = transcript.folding(
            options: [.diacriticInsensitive, .caseInsensitive],
            locale: Locale(identifier: "es")
        )
        let words = Set(folded.split { !$0.isLetter }.map(String.init))

        // Prioridad: seguridad primero
        if !words.isDisjoint(with: ["panico", "emergencia"]) { return .panic }
        if !words.isDisjoint(with: ["detente", "alto", "basta", "stop"]) { return .stop }
        if words.contains("sigueme") { return .followMe }
        if words.contains("patrulla") { return .patrol }
        if !words.isDisjoint(with: ["humo", "fuego", "incendio"]) { return .scanSmoke }
        return nil
    }
}
