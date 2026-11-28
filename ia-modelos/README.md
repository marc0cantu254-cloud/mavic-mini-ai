# Fase 1 v2 (`/ia-modelos`): Cerebro de IA de Largo Alcance + Joysticks Modo 2

Este módulo contiene el **piloto matemático PID con curva Expo**, el **reconocimiento de personas a larga distancia (HD + Zoom Digital 2×)**, y la **Cabina Táctica HUD v2** con **Joysticks Interactivos Modo 2** controlables con Mouse o Teclado.

## Cómo abrir el Simulador en tu Windows

Haz doble clic en **`iniciar_simulador.bat`**.

### Control de Joysticks en Vivo (Modo 2 estándar DJI)
Puedes mover las palancas tú mismo en cualquier momento (incluso para quitarle el mando suavemente a la IA):
* **Con el Mouse:** Haz clic y arrastra directamente cualquiera de los dos joysticks en pantalla (al soltarlos regresan solos al centro con resorte amortiguado).
* **Stick Izquierdo (`W / S` y `A / D`):**
  * `W` / `S` → Subir / Bajar altura (`Throttle`)
  * `A` / `D` → Girar izquierda / derecha (`Yaw`)
* **Stick Derecho (`Flechas` o `I / J / K / L`):**
  * `Flecha Arriba` / `Flecha Abajo` (`I` / `K`) → Avanzar / Retroceder (`Pitch`)
  * `Flecha Izq` / `Flecha Der` (`J` / `L`) → Desplazamiento lateral (`Roll`)

### Modos de IA y Ajuste de Distancia Lejana
* **`[3]`**: **Modo Sígueme de Largo Alcance** (por defecto mantiene **~11.4 m**, detectando personas hasta a **25–30 m** con Zoom IA 2×).
* **`[-]` / `[+]`**: **Alejar o acercar** en vivo la distancia a la que te sigue el dron (desde `~5.5 m` hasta `~25 m`).
* **`[1]`**: **Patrulla Autónoma 5×5 m** (giros exactos de 90° por brújula).
* **`[2]`**: **Escaneo 360° Busca Humo**.
* **`[0]`**: Volver a **Modo Manual / Hover**.
* **`[Z]`**: Inyectar/Quitar foco de **Humo/Fuego** (prueba del verificador de 3.5 s + GPS).
* **`[X]`**: Acercar/Quitar **Pared Frontal** (prueba del freno automático anticolisión).
* **`[V]`**: Alternar entre tu **Webcam HD (1280×720)** y la **Arena Virtual Lejana**.
* **`[ESPACIO]`**: **Botón Rojo de Pánico** | **`[ESC]`**: Salir.
