# Robot Balancín Seguidor de Línea con Control PID

Proyecto del **Laboratorio N°2** de la asignatura *Fundamentos de Robótica (92019-0)* — Departamento de Ingeniería Mecánica, Universidad de Santiago de Chile (S2-2026).

**Integrantes (Grupo 2):** Alejandro Alarcón, Lucas Araneda, Luciana Bravo y Matías Vallejos.

## Descripción general

Robot balancín a escala de dos ruedas coaxiales (Ø 34 mm) con chasis modular impreso en 3D (PLA), controlado mediante una arquitectura **PID en cascada** en un microcontrolador **ESP32**:
- **Lazo interno de equilibrio (PID):** Regula el ángulo de inclinación $\theta$ estimado por fusión sensorial (filtro complementario con IMU MPU-6050).
- **Lazo externo de velocidad (PI):** Realimentado por los encoders de dos motorreductores N20 (6 V, 300 RPM), genera la referencia angular $\theta_{ref}$ saturada en $\pm 5^\circ$.
- **Lazo diferencial de seguimiento de línea (PD):** Procesa el error lateral a partir de los 6 sensores analógicos centrales (D2–D7) del arreglo infrarrojo HY-S301 montado en un portasensor flotante.
- **Modos de operación:** Modo manual y modo autónomo conmutables desde una aplicación móvil Android, incluyendo parada de emergencia, telemetría en vivo y ajuste remoto de ganancias $K_p, K_i, K_d$.

## Estructura del repositorio

- `simulacion/`: Modelo no lineal en Simulink (`SB_bloques.slx`) y script de parámetros físicos y ganancias (`SB.m`).
- `cad_3d/`: Archivos `.stl` de las piezas del chasis modular, soportes de motor, mordazas de electrónica y portasensor flotante.
- `electronica/`: Diagrama de conexiones lógicas y de potencia (`conexiones_balancin.html`).
- `firmware/`: Código fuente del ESP32 comentado y organizado.
- `app_android/`: Proyecto editable (`.aia`) e instalador (`.apk`) de la aplicación móvil Android.

## Hardware y mapa de pines (ESP32 de 30 pines)

| Dispositivo | Pines del dispositivo | Pines ESP32 / Alimentación |
|---|---|---|
| IMU MPU-6050 | SCL / SDA | D22 / D21 (I2C `0x68`, 3,3 V) |
| Sensor IR HY-S301 | D2–D7 (analógicos) | VP, VN, D34, D35, D32, D33 (D1 y D8 NC; IR a 3,3 V) |
| Encoder izquierdo N20 | C1 / C2 | D18 / D19 (3,3 V) |
| Encoder derecho N20 | C1 / C2 | D16 / D17 (3,3 V) |
| Puente H TB6612FNG | PWMA, AIN1, AIN2 | D25, D26, D27 |
| Puente H TB6612FNG | PWMB, BIN1, BIN2 | D14, D13, D4 |
| Puente H TB6612FNG | STBY | D23 |
| Alimentación | LiPo 2S (7,4 V) | MINI-360 (5,0 V → VIN ESP32) y Buck-Boost (6,0 V → VM driver) |

## Librerías y versiones utilizadas

- **Entorno de desarrollo:** `[COMPLETAR: Arduino IDE 2.x / PlatformIO]`
- **Core ESP32:** `esp32` by Espressif Systems v`[COMPLETAR]`
- **IMU:** `[COMPLETAR: ej. Wire.h (nativa) / MPU6050 / I2Cdev vX.X]`
- **Comunicación inalámbrica:** `[COMPLETAR: ej. BluetoothSerial.h (nativa ESP32) / BLE]`
- **Simulación:** MATLAB / Simulink R2026b (también compatible con MATLAB Online)
- **Aplicación móvil:** `[COMPLETAR: MIT App Inventor]`

## Instrucciones de uso

### 1. Simulación en MATLAB / Simulink
1. Abrir MATLAB (o MATLAB Online) y ubicarse en la carpeta `simulacion/`.
2. Ejecutar primero `SB.m` para cargar las constantes físicas y ganancias en el *Workspace*.
3. Abrir `SB_bloques.slx`, definir el tiempo de simulación (`Stop Time = 25`) y presionar **Run**.

### 2. Compilación y operación del prototipo (ESP32)
1. **Seguridad:** Desconectar siempre la batería LiPo antes de conectar el cable USB al computador.
2. Abrir el código de la carpeta `firmware/`, seleccionar la placa **ESP32 Dev Module** e instalar las librerías indicadas arriba.
3. Compilar y cargar el firmware al ESP32.
4. Desconectar el cable USB, verificar que los reguladores estén ajustados (5,0 V y 6,0 V) y encender el interruptor general.
5. Mantener el robot quieto unos segundos para la calibración inicial de la IMU, conectar desde la aplicación Android y seleccionar el modo deseado (**Manual** o **Autónomo**).
