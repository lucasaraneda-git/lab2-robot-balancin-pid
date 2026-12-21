// Balancín seguidor de línea. PID de equilibrio, PI de velocidad y PD de línea.
// Control a 200 Hz y telemetría a 25 Hz. USB: 115200, Bluetooth: BALANCIN.
// CALI: calibrar IMU | CALL: calibrar línea | ARM: activar equilibrio.
// SEGUIR: iniciar marcha y recuperar la línea | VEL 0: detener avance.
// CPR y ESIGN del montaje actual precargados. TEST solo con las ruedas suspendidas.
#include <Arduino.h>
#include <Wire.h>
#include <BluetoothSerial.h>
#include <esp_arduino_version.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>

// Tipos y prototipos
// Prototipos explícitos para que Arduino reconozca los tipos definidos en este archivo.
struct Snapshot {
  float p, i, d, trim, ang, gyro, v;
  float up, ui, ud, rawAng, offsetAng;
  float cprLeft, cprRight, speedLeft, speedRight, speedAvg, target, ramp, tilt;
  float vkp, vki, maxAng, trimBase;
  float gainLeft, gainRight;
  int minLeft, minRight, slew, signL, signR;
  bool test, vel, encOK, speedOK, autoT;
  int32_t l, r;
  int pwmL, pwmR;
  uint32_t timeUs;
  bool arm, fatal, imuOK, imuRecovering, imuGap, calOK, calActive;
  uint32_t imuErrors, calDiscarded;
  int calSamples;
  float acc[3], gyr[3];  // Aceleración [g] y velocidad angular [°/s]
  // Seguimiento de linea
  float lineS[6], linePosMm, lineDer, lineU, lineKp, lineKd, lineMax;
  int lineRaw[6], lineWhite[6], lineBlack[6], lineSign;
  bool lineOn, lineSeen, lcal, lineCalOK;
  int lineState;
  float lineCruise, lineSearchTime;
  float manualTurn, manualU;
  bool manualActive;
  int manualSign;
  char status[56];
};

struct IMU {
  float a[3];
  float g[3];
};
IMU lastImu{};          // Última lectura válida del MPU
bool imuRawOn=false;    // Monitor IMU (tarea de comunicaciones)
bool lineMonOn=false;   // Monitor de línea (tarea de comunicaciones)

enum Kind {
  ARM, CAL, P, I, D, PID, TRIM, RESET_PID,
  CPR_CFG, ESIGN, VEL, VOFF, VPI, MAXANG, DEAD, GAIN, RAMP, TEST, ATRIM,
  LINE, LCAL, LPD, LSIGN, FOLLOW_LINE,
  MANUAL_DRIVE, BRAKE, MSIGN
};

struct Command {
  Kind kind;
  float a, b, c;
  bool viaBT;
};

struct Input {
  char buf[80];
  size_t len = 0;
  bool overflow = false;
};

bool readIMU(IMU &m);
float accelAngle(const IMU &m);
float pitchGyro(const IMU &m);
void calibrationStep(const IMU &m);
void applyCommand(const Command &c);
Snapshot getSnapshot();
void report(Stream &s, const Snapshot &x, float cpsL, float cpsR);
void readCommands(Stream &s, Input &in, bool viaBT);
const char *lineStateName(int state);

// Pines
constexpr int PWMA = 25, AIN1 = 26, AIN2 = 27;
constexpr int PWMB = 14, BIN1 = 13, BIN2 = 4;
constexpr int STBY = 23;

constexpr int EA_L = 16, EB_L = 19;
constexpr int EA_R = 18, EB_R = 17;

constexpr int SDA_PIN = 21;
constexpr int SCL_PIN = 22;

// Dirección del MPU6050; también se comprueba 0x69.
uint8_t MPU = 0x68;
