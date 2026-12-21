# Robot Balancín Seguidor de Línea con Control PID

Proyecto del **Laboratorio N°2** de la asignatura *Fundamentos de Robótica (92019-0)* — Departamento de Ingeniería Mecánica, Universidad de Santiago de Chile (S2-2026).

**Integrantes (Grupo 2):** Alejandro Alarcón, Lucas Araneda, Luciana Bravo y Matías Vallejos.

## Descripción general

Robot balancín a escala de dos ruedas coaxiales (Ø 32 mm, masa armada 274 ± 2 g) con chasis modular impreso en 3D (PLA) y uniones apernadas M3, controlado mediante una arquitectura **PID en cascada** bajo **FreeRTOS en doble núcleo** sobre un microcontrolador **ESP32**:

- **Ejecución multi-núcleo (FreeRTOS):** El **Núcleo 1** ejecuta el bucle determinista de control a **200 Hz** (Ts = 5 ms), mientras que el **Núcleo 0** gestiona la tarea `commTask` (pila de 8192 B) para comandos USB/Bluetooth SPP y telemetría a **25 Hz** (trama de 49 campos), comunicándose sin bloqueos mediante cola FreeRTOS y `Snapshot` protegido con *spinlock*.
- **Lazo interno de equilibrio (PID, 200 Hz):** Estima θ con filtro complementario (α = 0,98; τ = 0,245 s) y compuerta de aceleración (0,85–1,15 g) sobre la IMU MPU-6050. Ganancias precargadas: `Kp = 24,0`, `Ki = 500,0`, `Kd = 0,25` (derivada sobre el giroscopio con filtro exponencial N = 100 rad/s), saturación ±6 V, anti-windup y compensación de zona muerta (`DEAD 18 / 27`).
- **Lazo externo de velocidad (PI, 50 Hz / 20 ms):** Encoders en cuadratura x4 por interrupciones (1440 CPR precargados, `ESIGN -1 1`, filtro τ = 60 ms). Ganancias precargadas: `VPI 16,0 / 3,2`, rampa 0,25 m/s², saturación angular `MAXANG = ±1,2°` (±5° en simulación) y `AUTOTRIM` (τ = 6 s).
- **Lazo diferencial de seguimiento de línea (PD, 200 Hz) y recuperación:** Lee los 6 sensores analógicos centrales (D2–D7, separados 12 mm) del arreglo HY-S301 montado en un portasensor flotante, resta el fondo común instantáneo, compensa la curva experimental (−16 a +20 mm) y aplica PD (`LPD 35,0 / 6,0 / 0,5 V`, N = 30 rad/s) integrado con una máquina de 9 estados (`SEGUIR`) capaz de frenar, retroceder y barrer hasta 6 s ante pérdida de línea.
- **Modo manual, prioridad de equilibrio y seguridad:** Soporta conducción manual con velocidad (±0,20 m/s) y giro diferencial independiente (`JOY`, ±0,50 V), priorizando siempre el margen de voltaje del equilibrio. Incorpora parada segura ante caída (|θ| > 30°), armado restringido (|θ − TRIM| ≤ 6° y |ω| ≤ 17,2 °/s), desborde de periodo (> 10 ms), watchdog Bluetooth (700 ms) y recuperación automática I2C de la IMU ante fallos repetidos.

**Principales resultados experimentales:** equilibrio continuo de **95,9 s** en modo angular (RMS 0,76°, pico 2,8°) y récord de **219,6 s** (4 corridas > 60 s sin intervención externa) con lazo de velocidad y compensación de zona muerta activos, superando el requisito mínimo de 30 s.

## Estructura del repositorio

- `Balancin/Balancin.ino`: Firmware completo y comentado del ESP32 (compatible con Arduino IDE 2.x y PlatformIO, core ESP32 2.x y 3.x).
- `app_android/`: Proyecto editable de Android Studio (`Balancin32/` v1.1.2 con código Java, interfaz `WebView` y pruebas unitarias) e instalador `Balancin32.apk`.
- `simulacion/`: Modelo no lineal en MATLAB/Simulink (`SB_bloques.slx`) y script de inicialización de parámetros y ganancias (`SB.m`).
- `cad_3d/`: 20 archivos `.stl` del chasis modular V0.8, soportes de motor, mordazas de electrónica y portasensor flotante.
- `electronica/`: Diagrama completo de conexiones lógicas y de potencia (`diagrama de conexiones.png`).

## Hardware y mapa de pines (ESP32 de 30 pines)

| Dispositivo | Pines del dispositivo | Pines ESP32 / Alimentación |
|---|---|---|
| IMU MPU-6050 | SCL / SDA | D22 / D21 (bus I2C `0x68` / `0x69`, 3,3 V) |
| Sensor IR HY-S301 | D2–D7 (analógicos) | VP (36), VN (39), D34, D35, D32, D33 (`ADC1`, compatible con BT; D1/D8 NC; IR a 3,3 V) |
| Encoder izquierdo N20 | EA_L / EB_L (C1 / C2) | D16 / D19 (3,3 V, `ESIGN = -1`, 1440 CPR) |
| Encoder derecho N20 | EA_R / EB_R (C1 / C2) | D18 / D17 (3,3 V, `ESIGN = +1`, 1440 CPR) |
| Puente H TB6612FNG | PWMA, AIN1, AIN2 | D25, D26, D27 (motor izquierdo, PWM 20 kHz) |
| Puente H TB6612FNG | PWMB, BIN1, BIN2 | D14, D13, D4 (motor derecho, PWM 20 kHz) |
| Puente H TB6612FNG | STBY / VCC | D23 / 3,3 V |
| Alimentación | Batería LiPo 2S (7,4 V) | Step-Down MINI-360 (5,0 V → VIN ESP32) y Buck-Boost (6,0 V → VM driver), GND común |

## Herramientas, librerías y versiones

- **Firmware ESP32:** Arduino IDE 2.x / PlatformIO (`esp32` core Arduino 2.x o 3.x, adaptación automática de LEDC).
- **Librerías nativas del ESP32:** `Arduino.h`, `Wire.h` (I2C MPU-6050), `BluetoothSerial.h` (Bluetooth clásico SPP) y `freertos/FreeRTOS.h` (`task.h`, `queue.h`).
- **Aplicación móvil Android:** Android Studio · Android SDK Platform 35 (`minSdk 26` / Android 8+), Gradle 8.9, Android Gradle Plugin 8.7.3, JDK 17 y JUnit 4.13.2 (`ProtocolTest.java`, 6 pruebas unitarias). Interfaz local en HTML/CSS/JavaScript sobre `WebView`.
- **Simulación:** MATLAB / Simulink R2026b (compatible con MATLAB Online).
- **Diseño y fabricación 3D:** Autodesk Fusion 360, CadQuery (versión V0.8) y UltiMaker Cura 5.13.0 (PLA en Creality Ender-3 Pro).

## Instrucciones de uso

### 1. Simulación en MATLAB / Simulink
1. Abrir MATLAB (o MATLAB Online) y ubicarse en la carpeta `simulacion/`.
2. Ejecutar primero `SB.m` para cargar las constantes físicas y ganancias en el *Workspace*.
3. Abrir `SB_bloques.slx`, definir el tiempo de simulación (`Stop Time = 25`) y presionar **Run**.

### 2. Compilación y carga del firmware (ESP32)
1. **Seguridad:** Desconectar siempre la batería LiPo antes de conectar el cable USB al computador.
2. Abrir `Balancin/Balancin.ino` en **Arduino IDE 2.x**, seleccionar la placa **ESP32 Dev Module**, elegir el puerto COM correspondiente y presionar **Subir** (monitor serie a `115200` baudios).
3. Desconectar el USB, verificar los reguladores (5,0 V y 6,0 V) y encender el interruptor general.

### 3. Operación y aplicación móvil Android (*Balancín 32* v1.1.2)
1. **Instalación:** Instalar `Balancin32.apk` (en `app_android/`) en un teléfono Android 8 o superior. Para compilar y ejecutar las 6 pruebas unitarias desde código fuente: `./gradlew testDebugUnitTest assembleDebug`.
2. **Conexión:** Vincular el dispositivo Bluetooth **`BALANCIN`** en los ajustes de Android, abrir *Balancín 32* y pulsar **Conectar**.
3. **Secuencia de inicio:** Con el robot vertical e inmóvil y motores desarmados, ejecutar calibración de IMU (`CAL` / `CALI`, ≈2 s); si se usará pista, deslizar los sensores sobre blanco y negro durante la calibración óptica (`LCAL` / `CALL`, 10 s); finalmente activar equilibrio (`ARM`).
4. **Modos y registro:** Operar desde **Control** (manual), ajustar ganancias en **Ajustes PID**, conmutar seguimiento en **Pista** o grabar/exportar registros en **Datos** (CSV UTF-8 de 46 columnas). Comandos adicionales disponibles por consola Bluetooth/USB: `JOY v giro`, `SEGUIR [v]`, `FRENAR`, `STATUS`, `HELP` y `STOP`.
