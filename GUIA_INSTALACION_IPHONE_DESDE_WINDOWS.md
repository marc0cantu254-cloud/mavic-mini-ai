# Fase 4: Guía Paso a Paso para Compilar e Instalar en tu iPhone desde Windows

Esta guía te lleva desde tu laptop Windows hasta tener la app **MavicMini AI** instalada en tu iPhone (sin comprar una Mac y sin pagar la cuenta de \$99 USD de Apple Developer).

---

## Paso 1: Obtener tu `DJISDKAppKey` gratuita (3 minutos)

Para que el SDK de DJI desbloquee la comunicación por cable con el control remoto de tu **Mavic Mini 1**, DJI te pide una llave gratuita ligada al `Bundle Identifier` de la app:

1. Entra a [https://developer.dji.com/user/apps/](https://developer.dji.com/user/apps/) e inicia sesión con tu cuenta de DJI.
2. Haz clic en **Create App**:
   * **App Type:** `Mobile SDK`
   * **Platform:** `iOS`
   * **App Name:** `MavicMiniAI`
   * **Bundle Identifier:** **`com.marc0.mavicminiai`** *(Debe coincidir exactamente con el que configuramos en [project.yml](file:///c:/DjiMavic%20AI/app-movil/project.yml))*.
   * **Category:** `Education / Research`
3. Copia la cadena **`App Key`** de 24 caracteres que te genera DJI y pégala en [Info.plist](file:///c:/DjiMavic%20AI/app-movil/MavicMiniAI/Info.plist) donde dice `PEGA_AQUI_TU_DJI_APP_KEY` (o guárdala como Secret en GitHub llamado `DJI_SDK_APP_KEY`).

---

## Paso 2: Subir a GitHub para que la Mac en la Nube compile tu `.ipa`

Ya dejé configurado el archivo **[.github/workflows/ios-build.yml](file:///c:/DjiMavic%20AI/.github/workflows/ios-build.yml)** y el **[.gitignore](file:///c:/DjiMavic%20AI/.gitignore)** (que ignora las carpetas pesadas `datasets/` y `.venv/`, pero **sí sube tu modelo entrenado `yolo11n_fire_smoke.pt`**).

Cuando subas esta carpeta `C:\DjiMavic AI` a un repositorio tuyo en GitHub:
1. Ve a la pestaña **Actions** de tu repositorio en GitHub.
2. Verás corriendo el flujo **"Build iOS App (.ipa para Sideloadly)"** en una Mac virtual (`macos-14`).
3. Ese flujo hace todo automáticamente:
   * Toma tu modelo entrenado `ia-modelos/yolo11n_fire_smoke.pt` y `yolo11n.pt` y los convierte a formato de Apple (**`YOLO11n_FireSmoke.mlpackage`** y **`YOLO11n_Person.mlpackage`** en resolución HD `544×960` con `FP16` y `nms=True`).
   * Genera el proyecto de Xcode con `XcodeGen` e instala `DJI-SDK-iOS (v4.16.2)` y `DJIWidget` con CocoaPods.
   * Compila la app y te deja abajo un botón de descarga llamado **`MavicMiniAI-iPhone-IPA`**.
4. Descarga ese `.zip` a tu Windows y extráelo: adentro viene **`MavicMiniAI-unsigned.ipa`**.

---

## Paso 3: Instalar el `.ipa` en tu iPhone desde Windows con Sideloadly

1. En tu laptop Windows, descarga e instala:
   * **iTunes** y **iCloud para Windows** (las versiones directas de la web de Apple, para tener los drivers USB del iPhone).
   * **Sideloadly** (gratis en [https://sideloadly.io/](https://sideloadly.io/)).
2. Conecta tu iPhone por cable USB a tu Windows y dale a **"Confiar en esta computadora"** en la pantalla del iPhone.
3. Abre **Sideloadly**:
   * Arrastra el archivo **`MavicMiniAI-unsigned.ipa`** al cuadro `IPA` de Sideloadly.
   * Escribe tu correo de **Apple ID** y haz clic en **Start** (te pedirá tu contraseña de Apple para firmar el `.ipa` con tu certificado personal gratuito de 7 días).
4. En tu iPhone:
   * Ve a `Configuración -> General -> Administración de dispositivos y VPN`, selecciona tu Apple ID y toca **"Confiar"**.
   * Si usas iOS 16 o superior, activa el **Modo Desarrollador** en `Configuración -> Privacidad y seguridad -> Modo desarrollador`.

---

## Paso 4: Protocolo de Prueba Segura antes del Primer Vuelo Real

Sigue este orden estricto para validar todo sin arriesgar tu Mavic Mini 1:

1. **Prueba 1 (En tu escritorio sin dron):** Abre `MavicMini AI` en tu iPhone. Como inicia en modo **`DRY-RUN (no envía)`** con la cámara trasera del iPhone, verifica que se vean las cajas amarillas de `Persona`, los joysticks táctiles Modo 2 y que los comandos de voz (*"sígueme"*, *"patrulla"*, *"busca humo"*, *"detente"*) cambien de modo en la barra superior.
2. **Prueba 2 (Con el Mavic Mini 1 SIN HÉLICES + Simulador DJI Assistant 2 en tu Windows):**
   * Quítale las 4 hélices al Mavic Mini 1.
   * Conecta el dron por micro-USB a tu laptop Windows y abre **DJI Assistant 2 (For Mavic) -> Simulator -> Start Simulating**.
   * Conecta el control remoto a tu iPhone y prende el control y el dron.
   * En la app del iPhone verás `Conectado: Mavic Mini` y el video de la cámara del dron.
   * Toca **`Armar IA`** y confirma: prueba mover hacia adelante en el simulador para verificar que el eje `Pitch` avanza y que al tocar cualquier **palanca física del control remoto** el letrero cambie de inmediato a `DRY-RUN / Virtual Stick APAGADO`.
3. **Prueba 3 (Primer vuelo en campo abierto):**
   * Despega manualmente con el control remoto a una altura libre de obstáculos (`10 – 15 metros`).
   * Activa un modo a la vez con una mano siempre sobre las palancas físicas.
