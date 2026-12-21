# Balancín 32 · Android 1.1.2

Aplicación móvil desarrollada en Android Studio para la supervisión,
configuración y control inalámbrico de un robot balancín de dos ruedas
con seguimiento autónomo de línea, mediante comunicación Bluetooth
con un microcontrolador ESP32.

Desarrollada como parte del Laboratorio N.º 2 de la asignatura
Fundamentos de Robótica de la Universidad de Santiago de Chile.

## Funcionalidades principales

- Comunicación Bluetooth con el ESP32.
- Control manual mediante ocho direcciones de desplazamiento.
- Selección entre modo manual y autónomo.
- Regulación de velocidad y magnitud de giro.
- Configuración de ganancias PID, PI y PD.
- Visualización de telemetría en tiempo real.
- Calibración de sensores inerciales e infrarrojos.
- Visualización del error de seguimiento de línea.
- Registro y exportación de datos en formato CSV.
- Simulación de funcionamiento sin conexión física.
- Frenado y parada de emergencia.

## Instalación directa

**Versión:** 1.1.2
**Compilación:** 7
**Sistema operativo:** Android 8.0 o superior
**Comunicación:** Bluetooth
**Dispositivo:** BALANCIN

[Descargar aplicación Balancín 32 v1.1.2](./Balancin32.apk)

1. Descargar el archivo APK desde el enlace anterior.
2. Abrir el archivo desde el dispositivo Android.
3. Autorizar la instalación desde esta fuente si es necesario.
4. Instalar y ejecutar la aplicación.
5. Conceder los permisos de Bluetooth correspondientes.
6. Establecer la conexión con el dispositivo BALANCIN.

La aplicación también permite realizar pruebas mediante un entorno
de simulación integrado.

## 1. Abrir en Android Studio

1. Descarga o clona el repositorio completo del proyecto.
2. En Android Studio selecciona **File → Open** y abre la carpeta
   **app_android**, que contiene los archivos `settings.gradle`,
   `gradlew.bat` y la carpeta `app`.
3. Espera a que termine la sincronización de Gradle. La primera vez hace falta internet para descargar las dependencias. El proyecto usa Android SDK Platform 35, Gradle 8.9 y Android Gradle Plugin 8.7.3. Se compiló con JDK 17. Si falta el SDK, instálalo desde SDK Manager. Si hay un problema de versión de Java, selecciona JDK 17 en Gradle JDK.
4. Elige el módulo **app** y un emulador o teléfono con Android 8 o posterior y WebView actualizado. Pulsa **Run ▶**. Para probar el enlace serie utiliza un Android físico.
5. Para instalar directamente la aplicación sin necesidad de
   compilar el proyecto, descarga e instala el archivo
   `Balancin32.apk` disponible en la carpeta `app_android`.

En Windows puedes verificar y generar una APK con `gradlew.bat testDebugUnitTest assembleDebug`. En Linux o macOS usa `./gradlew testDebugUnitTest assembleDebug`. El archivo nuevo aparece en `app/build/outputs/apk/debug/app-debug.apk`. La APK situada junto a la carpeta del proyecto no cambia automáticamente.

## 2. Comprobar la interfaz sin conectar el robot

La aplicación abre sin conexión y muestra los mandos bloqueados hasta recibir telemetría o iniciar la simulación. Pulsa **Iniciar simulación**. El ejemplo local representa un robot ya calibrado y armado. No envía comandos físicos ni predice la estabilidad del robot.

1. En Control, desplázate hasta las flechas. Mantén una diagonal y suéltala. En Datos puedes observar la velocidad y el giro manual.
2. Selecciona **Autónomo**. El cambio de modo por sí solo no inicia la marcha. Ajusta la consigna, pulsa **Iniciar recorrido** y confirma.
3. En Pista, pulsa **Simular pérdida de línea**. El ejemplo pasa por las fases de recuperación. Si llega a «Línea no encontrada», restaurar la línea no reinicia la marcha. Vuelve a Control y solicita otro inicio.
4. **Frenar** cancela la marcha sin solicitar desarme. **Parada de emergencia** envía STOP, desactiva los motores y puede hacer caer el robot. Sujeta el prototipo antes del desarme previsto.
5. Sal de la simulación para volver al inicio. La carpeta guia contiene capturas de referencia.

## 3. Integración con la placa

- Empareja BALANCIN en Android. Con el prototipo sujeto, la alimentación de motores desconectada durante las comprobaciones iniciales y el corte físico accesible, pulsa Conectar y concede el permiso de dispositivos cercanos. No uses simultáneamente otro emisor por USB. Al conectar se solicitan TELEM 1 y STATUS. No se envían ganancias ni ARM automáticamente.
- Comprueba en Datos → Mensajes que se reciban 49 campos y consulta Leer estado. Si solo se reciben 33 o 37, se conserva la interfaz anterior y no se habilitan los mandos exclusivos de la versión final. Verifica el firmware de la placa si no aparecen.
- Con los motores desarmados, en Control pulsa Calibrar (CALI). Mantén el chasis vertical e inmóvil hasta que la placa confirme la calibración. Requiere 400 muestras válidas. El firmware puede descartar lecturas y reiniciar la cuenta.
- Para seguimiento, en Pista pulsa Calibrar 10 s (CALL) y desplaza D2–D7 sobre blanco y negro. Comprueba la confirmación CAL_LINEA=1 y el mensaje de calibración. Si el contraste es insuficiente, la placa puede conservar la calibración anterior. Repite la prueba. Los monitores Sensores, Ejes IMU y Buscar equilibrio se cierran pulsando de nuevo el botón activo.
- El .ino precarga CPR 1440/1440, ESIGN −1/+1 y PI activo. Verifica los signos y la respuesta física antes de habilitar la marcha. Si aparece «Desactivar PI de velocidad», el PI ya está habilitado. No hace falta volver a configurarlo. Verifica primero el equilibrio sin consigna de avance. Si persiste la deriva observada, interrumpe las pruebas de conducción.
- Solo tras comprobar sensores, polaridades, parada y espacio de maniobra, activa el equilibrio desde la app. Control requiere telemetría reciente y confirmación de ARM. No se toma el control de una placa armada externamente.
- Manual permite ocho direcciones con dos ajustes independientes. Velocidad inicial 0,03 m/s, giro 0,30 V. La magnitud de giro es una orden diferencial, no un radio geométrico. Con motores desarmados, Ajustes PID permite invertir MSIGN. LSIGN en Pista ajusta por separado el sentido del PD.
- Autónomo requiere calibración de línea, detección de línea y PI. Elige el modo y confirma Iniciar recorrido. La búsqueda puede incluir retroceso y barridos. Deja espacio libre alrededor del circuito. El archivo .ino limita la búsqueda a 4 s (SEARCH_MAX_S), aunque el README del repositorio indica 6 s. El estado recibido manda sobre la interfaz.
- Al salir de la app o perder telemetría se intenta desarmar. Una pérdida física de enlace puede impedir entregar STOP. No dependas del teléfono como único medio de corte.

## 4. Protocolo y datos

| Función | Comando | Efecto |
|---|---|---|
| Manual | JOY v giro | ±0,20 m/s y ±0,50 V. Se repite cada 145 ms mientras se mantiene pulsado. La placa deja de mover por mando manual tras 500 ms sin renovación. |
| Modo | MODO MANUAL / MODO LINEA | Cancela la maniobra al cambiar de modo sin solicitar desarme. |
| Seguimiento | SEGUIR v | Consigna entre 0,01 y 0,20 m/s. La placa gestiona la recuperación. |
| Freno | FRENAR | Anula marcha y giro. El equilibrio permanece activo si estaba armado. |
| Emergencia | STOP | Desarme. Requiere rearme explícito. |

Ganancias iniciales del código recibido y de la demo: PID 24 / 500 / 0,25, VPI 16 / 3,2, MAXANG 1,2°, LPD 35 / 6 / 0,5 V. En la conexión física se leen desde STATUS. No se ha cambiado la sintonización de la placa.

Datos → Grabar → Finalizar → Guardar CSV. El archivo usa punto y coma, coma decimal y 58 columnas (origen, tiempo relativo, 49 señales, siete parámetros). Incluye EstadoLinea, VelMarcha, Busqueda_s, IMU_REC, IMU_PAUSA, IMU_ERR, CAL_N, CAL_DESC, Modo, Mando, GiroCmd y GiroManual. Sin detección, Linea_mm queda vacío. Documenta LPD y signos por separado. Guarda el registro antes de cerrar. El selector de archivos puede provocar la desconexión.

EstadoLinea: 0 detenido, 1 siguiendo, 2 frenando, 3 retrocediendo, 4 primer barrido, 5 barrido opuesto, 6 retorno, 7 centrando y 8 línea no encontrada.

## 5. Archivos y verificación

Edita app/src/main/assets para interfaz, simulación y telemetría. El código Java en app/src/main/java/cl/robotica/balancin32 gestiona Bluetooth, validación y guardado. Conserva las etiquetas de carga de panel.css, protocol.js y app.js en index.html porque MainActivity inserta estos recursos en WebView.

El instalador se genera con assembleDebug. La guía y las capturas son para verificación funcional. Quedan pendientes las pruebas con el teléfono y la placa reales. Esta actualización no corrige por sí misma la deriva mecánica ni valida la estabilidad.

