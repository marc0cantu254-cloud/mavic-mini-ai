//
//  DJIConnection.swift
//  MavicMiniAI
//
//  Registro del DJI Mobile SDK v4 y deteccion de conexion del Mavic Mini 1 (RC conectado por cable).
//  Sin los pods (DJI-SDK-iOS), este archivo queda vacio y la app corre en modo simulacion.
//

import Foundation

#if canImport(DJISDK)
import DJISDK

public final class DJIConnectionManager: NSObject, DJISDKManagerDelegate {
    public var onStatus: ((String) -> Void)?
    public var onConnected: (() -> Void)?
    public var onDisconnected: (() -> Void)?

    public func register() {
        onStatus?("Registrando SDK de DJI...")
        DJISDKManager.registerApp(with: self)
    }

    // MARK: DJISDKManagerDelegate

    public func appRegisteredWithError(_ error: Error?) {
        DispatchQueue.main.async {
            if let error = error {
                self.onStatus?("Registro DJI fallido: \(error.localizedDescription). Revisa DJISDKAppKey e internet.")
                return
            }
            self.onStatus?("SDK DJI registrado. Conecta el control remoto al iPhone por cable.")
            DJISDKManager.startConnectionToProduct()
        }
    }

    public func didUpdateDatabaseDownloadProgress(_ progress: Progress) {}

    public func productConnected(_ product: DJIBaseProduct?) {
        DispatchQueue.main.async {
            self.onStatus?("Conectado: \(product?.model ?? "producto DJI")")
            self.onConnected?()
        }
    }

    public func productDisconnected() {
        DispatchQueue.main.async {
            self.onStatus?("Dron desconectado")
            self.onDisconnected?()
        }
    }
}
#endif
