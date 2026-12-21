# Robot Balancín Seguidor de Línea con Control PID

Proyecto del **Laboratorio N°2** de la asignatura *Fundamentos de Robótica (92019-0)* — Departamento de Ingeniería Mecánica, Universidad de Santiago de Chile (S2-2026).

**Integrantes (Grupo 2):** Alejandro Alarcón, Lucas Araneda, Luciana Bravo y Matías Vallejos.

## Descripción general

Robot balancín a escala de dos ruedas coaxiales (Ø 32 mm, masa armada 274 ± 2 g) con chasis modular impreso en 3D (PLA) y uniones apernadas M3, controlado mediante una arquitectura **PID en cascada** no bloqueante en un microcontrolador **ESP32**:

- **Lazo interno de equilibrio (PID, 200 Hz / Ts = 5 ms):** Regula el ángulo de inclinación θ estimado mediante filtro complementario (α = 0,98; τ = 0,245 s) sobre una IMU MPU-6050, con derivada sobre el giroscopio (N = 100 rad/s), saturación en ±6 V, anti-windup y compensación de zona muerta (`DEAD 18 / 27`).
- **Lazo externo de velocidad (PI, 50 Hz / 20 ms):** Realimentado por los encoders de dos motorreductores N20 (6 V, 300 RPM), genera la referencia angular θref acotada a ±2° (`MAXANG`, ±5° en simulación) y se complementa con autoajuste lento del cero mecánico (`AUTOTRIM`).
- **Lazo diferencial de seguimiento de línea (PD, 200 Hz):** Lee los 6 sensores analógicos centrales (D2–D7, espaciados 12 mm) del arreglo infrarrojo HY-S301 montado en un portasensor flotante, compensa la curva experimental del sensor (rango lineal −16 a +20 mm) y aplica actuación diferencial saturada en ±0,5 V.
- **Aplicación móvil y seguridad:** Operación en modo manual y seguimiento de línea desde la app Android **Balancín 32 (v1.1.2)** por Bluetooth clásico SPP (`BALANCIN`), con telemetría a 25 Hz, exportación CSV, ajuste remoto de ganancias y parada segura ante caída (|θ| > 30°), fallo de IMU, pérdida de comunicación o pérdida de línea (> 0,3 s).

**Principales resultados experimentales:** equilibrio continuo de **95,9 s** en modo angular (RMS 0,76°, pico 2,8°) y récord de **219,6 s** con lazo de velocidad y compensación de zona muerta activos (superando el requisito mínimo de 30 s).

## Estructura del repositorio

- `firmware/`: Código fuente del ESP32 (`src/balancin/main.cpp` y `platformio.ini` para PlatformIO / core Arduino 3.x).
- `app_android/`: Proyecto editable de Android Studio (`Balancin32/` v1.1.2 con código Java, interfaz `WebView` y pruebas unitarias) e instalador `Balancin32.apk`.
- `simulacion/`: Modelo no lineal en Simulink (`SB_bloques.slx`) y script de parámetros físicos y ganancias (`SB.m`).
- `cad_3d/`: 20 archivos `.stl` del chasis modular V0.8, soportes de motor, mordazas de electrónica y portasensor flotante.
- `electronica/`: Diagrama completo de conexiones lógicas y de potencia (`diagrama de conexiones.png`).

## Hardware y mapa de pines (ESP32 de 30 pines)

| Dispositivo | Pines del dispositivo | Pines ESP32 / Alimentación |
|---|---|---|
| IMU MPU-6050 | SCL / SDA | D22 / D21 (bus I2C `0x68`, 3,3 V) |
| Sensor IR HY-S301 | D2–D7 (analógicos) | VP, VN, D34, D35, D32, D33 (`ADC1`, compatible con BT; D1/D8 NC; IR a 3,3 V) |
| Encoder izquierdo N20 | C1 / C2 | D16 / D19 (3,3 V, signo invertido por montaje en espejo) |
| Encoder derecho N20 | C1 / C2 | D18 / D17 (3,3 V) |
| Puente H TB6612FNG | PWMA, AIN1, AIN2 | D25, D26, D27 (motor izquierdo) |
| Puente H TB6612FNG | PWMB, BIN1, BIN2 | D14, D13, D4 (motor derecho) |
| Puente H TB6612FNG | STBY / VCC | D23 / 3,3 V |
| Alimentación | Batería LiPo 2S (7,4 V) | Step-Down MINI-360 (5,0 V → VIN ESP32) y Buck-Boost (6,0 V → VM driver), GND común |

## Herramientas, librerías y versiones

- **Firmware ESP32:** PlatformIO (`pioarduino`, core Arduino 3.x para ESP32).
- **Librerías ESP32:** `Wire.h` (I2C nativa para IMU MPU-6050) y `BluetoothSerial.h` (Bluetooth clásico SPP nativa del core ESP32).
- **Aplicación móvil Android:** Android Studio · Android SDK Platform 35 (`minSdk 26` / Android 8+), Gradle 8.9, Android Gradle Plugin 8.7.3, JDK 17 y JUnit 4.13.2 (`ProtocolTest.java`, 6 pruebas unitarias). Interfaz local en HTML/CSS/JavaScript sobre `WebView`.
- **Simulación:** MATLAB / Simulink R2026b (compatible con MATLAB Online).
- **Diseño y fabricación 3D:** Autodesk Fusion 360, CadQuery (versión V0.8) y UltiMaker Cura 5.13.0 (PLA en Creality Ender-3 Pro).

## Instrucciones de uso

### 1. Simulación en MATLAB / Simulink
1. Abrir MATLAB (o MATLAB Online) y ubicarse en la carpeta `simulacion/`.
2. Ejecutar primero `SB.m` para cargar los parámetros físicos y ganancias en el *Workspace*.
3. Abrir `SB_bloques.slx`, fijar el tiempo de simulación (`Stop Time = 25`) y presionar **Run**.

### 2. Compilación y operación del firmware (ESP32)
1. **Seguridad:** Desconectar siempre la batería LiPo antes de conectar el cable USB al computador.
2. Desde la carpeta del proyecto PlatformIO en `firmware/`, ejecutar:
   - Compilar: `pio run -e balancin`
   - Cargar al ESP32: `pio run -e balancin -t upload`
   - Monitor serie (con registro): `pio device monitor -e balancin`
3. Desconectar el USB, verificar los reguladores (5,0 V y 6,0 V) y encender el interruptor general.

### 3. Aplicación móvil Android (*Balancín 32* v1.1.2)
1. **Instalación rápida:** Instalar `Balancin32.apk` (ubicado en `app_android/`) en un teléfono Android 8 o superior. Para compilar y verificar pruebas unitarias desde código fuente en Android Studio o consola: `./gradlew testDebugUnitTest assembleDebug`.
2. **Conexión y operación:** Vincular el dispositivo Bluetooth **`BALANCIN`** en los ajustes de Android, abrir *Balancín 32* y pulsar **Conectar**.
3. Con el robot vertical e inmóvil y motores desarmados, pulsar **Calibrar** (`CAL`, ≈2 s), preparar encoders si se usará control de velocidad, y luego **Activar motores** (`ARM`).
4. Operar en modo **Control** (manual), ajustar ganancias en **Ajustes PID**, conmutar a seguimiento en **Pista** o grabar/exportar registros de telemetría en **Datos** (CSV de 46 columnas). Ante cualquier anomalía, usar el botón rojo fijo **Parada de emergencia (`STOP`)**.
