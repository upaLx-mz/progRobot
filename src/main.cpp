#include <Arduino.h>
#include <AccelStepper.h>
#include <MultiStepper.h>

// ==========================================
// 1. DEFINICIÓN DE PINES (RAMPS 1.6)
// ==========================================
// Motor 1 -> Socket X (theta1) - NEMA 17 + DRV8825
#define M1_STEP   54
#define M1_DIR    55
#define M1_ENABLE 38

// Motor 2 -> Socket Y (theta2) - NEMA 17 + DRV8825
#define M2_STEP   60
#define M2_DIR    61
#define M2_ENABLE 56

// Motor 3 -> Socket E0 (theta3) - NEMA 17 + DRV8825
#define M3_STEP   26
#define M3_DIR    28
#define M3_ENABLE 24

// Motor 4 -> AUX-2 (theta4) - 28BYJ-48 + ULN2003
#define M4_IN1    40
#define M4_IN2    42
#define M4_IN3    43
#define M4_IN4    44

#define LED_PIN   13

// ==========================================
// 2. CONFIGURACIÓN MECÁNICA POR EJE
// ==========================================
// Pasos totales para dar 1 vuelta completa (360°) en el eje de salida:
// - Eje 1: 200 * 32 microsteps * 6.3991 reducción = 40954.24
// - Eje 2: 200 * 4  microsteps * 5.0    reducción = 4000.0
// - Eje 3: 200 * 16 microsteps * 1.0    reducción = 3200.0
// - Eje 4: 4076.0 pasos en modo HALF4WIRE (o 2038.0 si usas FULL4WIRE) * reducción externa
const float PASOS_POR_VUELTA[4] = {
  200.0 * 32.0 * 6.3991,
  200.0 * 4.0  * 5.0,
  200.0 * 16.0 * 1.0,
  4076.0 * 1.0
};

// Invertir sentido de giro si algún motor gira al revés respecto a la gráfica 3D
const bool INVERTIR_DIR[4] = {false, false, false, false};

// Velocidad máxima en pasos/segundo por eje (el 28BYJ-48 trabaja óptimo en 450-550)
const float VEL_MAX[4] = {2500.0, 1000.0, 700.0, 500.0};

float pasosPorGrado[4];

// ==========================================
// 3. INSTANCIAS DE MOTORES
// ==========================================
AccelStepper motor1(AccelStepper::DRIVER, M1_STEP, M1_DIR);
AccelStepper motor2(AccelStepper::DRIVER, M2_STEP, M2_DIR);
AccelStepper motor3(AccelStepper::DRIVER, M3_STEP, M3_DIR);

// IMPORTANTE: En AccelStepper con ULN2003 el orden debe ser IN1, IN3, IN2, IN4
AccelStepper motor4(AccelStepper::HALF4WIRE, M4_IN1, M4_IN3, M4_IN2, M4_IN4);

MultiStepper grupoMotores;
String bufferSerial = "";

void procesarComando(String cmd);
void configurarDriverDRV(AccelStepper &m, int idx, int pinEnable);

void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);

  // Calcular factor de conversión (pasos por grado) para cada eje
  for (int i = 0; i < 4; i++) {
    pasosPorGrado[i] = PASOS_POR_VUELTA[i] / 360.0;
  }

  // Configurar los 3 drivers DRV8825 (ejes 1, 2 y 3)
  configurarDriverDRV(motor1, 0, M1_ENABLE);
  configurarDriverDRV(motor2, 1, M2_ENABLE);
  configurarDriverDRV(motor3, 2, M3_ENABLE);

  // Configurar el 28BYJ-48 + ULN2003 (eje 4)
  motor4.setMaxSpeed(VEL_MAX[3]);
  motor4.setPinsInverted(INVERTIR_DIR[3], false, false);
  motor4.enableOutputs();

  // Registrar los 4 motores en el controlador sincronizado
  grupoMotores.addStepper(motor1);
  grupoMotores.addStepper(motor2);
  grupoMotores.addStepper(motor3);
  grupoMotores.addStepper(motor4);

  Serial.println("RAMPS 1.6 4-DOF (3x NEMA17 + 1x 28BYJ-48) Lista.");
}

void loop() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n') {
      procesarComando(bufferSerial);
      bufferSerial = "";
    } else if (c != '\r') {
      bufferSerial += c;
    }
  }

  grupoMotores.run();
}

void configurarDriverDRV(AccelStepper &m, int idx, int pinEnable) {
  m.setEnablePin(pinEnable);
  // DRV8825 habilita en LOW (enableInvert = true)
  m.setPinsInverted(INVERTIR_DIR[idx], false, true);
  m.enableOutputs();
  m.setMaxSpeed(VEL_MAX[idx]);
}

void procesarComando(String cmd) {
  cmd.trim();

  if (cmd.startsWith("A:")) {
    digitalWrite(LED_PIN, !digitalRead(LED_PIN));

    String datos = cmd.substring(2);
    float angulos[4] = {0.0, 0.0, 0.0, 0.0};
    long posicionesObjetivo[4];

    int inicio = 0;
    for (int i = 0; i < 4; i++) {
      int coma = datos.indexOf(',', inicio);
      if (coma == -1) {
        angulos[i] = datos.substring(inicio).toFloat();
        break;
      } else {
        angulos[i] = datos.substring(inicio, coma).toFloat();
        inicio = coma + 1;
      }
    }

    for (int i = 0; i < 4; i++) {
      posicionesObjetivo[i] = lround(angulos[i] * pasosPorGrado[i]);
    }

    grupoMotores.moveTo(posicionesObjetivo);

    Serial.print("OK -> ");
    Serial.print(angulos[0]); Serial.print(", ");
    Serial.print(angulos[1]); Serial.print(", ");
    Serial.print(angulos[2]); Serial.print(", ");
    Serial.println(angulos[3]);
  }
  else if (cmd.startsWith("CAL:")) {
    String datos = cmd.substring(4);
    float angCal[4] = {0.0, 0.0, 0.0, 0.0};

    int inicio = 0;
    for (int i = 0; i < 4; i++) {
      int coma = datos.indexOf(',', inicio);
      if (coma == -1) {
        angCal[i] = datos.substring(inicio).toFloat();
        break;
      } else {
        angCal[i] = datos.substring(inicio, coma).toFloat();
        inicio = coma + 1;
      }
    }

    // Energizar y bloquear los 4 motores (incluye bobinas del ULN2003)
    motor1.enableOutputs();
    motor2.enableOutputs();
    motor3.enableOutputs();
    motor4.enableOutputs();

    // Fijar la posición actual en pasos equivalentes a los ángulos DH reales
    motor1.setCurrentPosition(lround(angCal[0] * pasosPorGrado[0]));
    motor2.setCurrentPosition(lround(angCal[1] * pasosPorGrado[1]));
    motor3.setCurrentPosition(lround(angCal[2] * pasosPorGrado[2]));
    motor4.setCurrentPosition(lround(angCal[3] * pasosPorGrado[3]));

    Serial.print("CAL_OK -> ");
    Serial.print(angCal[0]); Serial.print(", ");
    Serial.print(angCal[1]); Serial.print(", ");
    Serial.print(angCal[2]); Serial.print(", ");
    Serial.println(angCal[3]);
  }
  else if (cmd == "LOCK") {
    motor1.enableOutputs();
    motor2.enableOutputs();
    motor3.enableOutputs();
    motor4.enableOutputs();
    Serial.println("MOTORES_BLOQUEADOS");
  }
  else if (cmd == "FREE") {
    // Apaga DRV8825 y pone en LOW las 4 bobinas del ULN2003 para mover a mano
    motor1.disableOutputs();
    motor2.disableOutputs();
    motor3.disableOutputs();
    motor4.disableOutputs();
    Serial.println("MOTORES_LIBRES");
  }
}