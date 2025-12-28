#include <TMCStepper.h>

// ================= UART =================
#define UART_TRACKING Serial
#define UART_TMC Serial1   // Wspólny UART dla TMC (multi-drop)

// ================= TMC =================
#define R_SENSE 0.11f
#define DRIVER_X_ADDR 0b00
#define DRIVER_Y_ADDR 0b01

TMC2209Stepper driverX(&UART_TMC, R_SENSE, DRIVER_X_ADDR);
TMC2209Stepper driverY(&UART_TMC, R_SENSE, DRIVER_Y_ADDR);

// ================= PINY =================
#define SHUTTER_PIN 33

// ================= PARAMETRY =================
float Kp = 120.0;          // wzmocnienie → velocity
int32_t VMAX = 200000;     // max VACTUAL
float deadband = 0.05;     // strefa martwa

// ================= ZMIENNE =================
char mode = 'm';
float errX = 0;
float errY = 0;

// ================= FUNKCJE =================
int32_t computeVelocity(float error) {
  if (abs(error) < deadband) return 0;

  int32_t v = (int32_t)(Kp * error);
  v = constrain(v, -VMAX, VMAX);
  return v;
}

void parseUART(String line) {
  line.trim();
  if (line.length() == 0) return;

  // ===== SHUTTER =====
  if (line.startsWith("S")) {
    int z = line.substring(2).toInt();
    digitalWrite(SHUTTER_PIN, HIGH);
    delay(z);
    digitalWrite(SHUTTER_PIN, LOW);
    return;
  }

  // ===== TRACKING =====
  mode = line.charAt(0);

  int s1 = line.indexOf(' ');
  int s2 = line.indexOf(' ', s1 + 1);
  if (s1 < 0 || s2 < 0) return;

  errX = line.substring(s1 + 1, s2).toFloat();
  errY = line.substring(s2 + 1).toFloat();
}

// ================= SETUP =================
void setup() {
  pinMode(SHUTTER_PIN, OUTPUT);

  UART_TRACKING.begin(115200);

  // UART do TMC2209 (TX, RX)
  UART_TMC.begin(115200, SERIAL_8N1, 16, 17);

  // ===== TMC X =====
  driverX.begin();
  driverX.toff(4);
  driverX.rms_current(900);
  driverX.microsteps(16);
  driverX.en_spreadCycle(false);
  driverX.pwm_autoscale(true);
  driverX.VACTUAL(0);

  // ===== TMC Y =====
  driverY.begin();
  driverY.toff(4);
  driverY.rms_current(900);
  driverY.microsteps(16);
  driverY.en_spreadCycle(false);
  driverY.pwm_autoscale(true);
  driverY.VACTUAL(0);
}

// ================= LOOP =================
void loop() {
  if (UART_TRACKING.available()) {
    String line = UART_TRACKING.readStringUntil('\n');
    parseUART(line);
  }

  int32_t vX = computeVelocity(errX);
  int32_t vY = computeVelocity(errY);

  // ===== TRYBY PRACY =====
  switch (mode) {
    case 'm':   // manual / normal tracking
      driverX.VACTUAL(vX);
      driverY.VACTUAL(vY);
      break;

    case 'h':   // np. tylko oś X
      driverX.VACTUAL(vX);
      driverY.VACTUAL(0);
      break;

    case 't':   // stop
      driverX.VACTUAL(0);
      driverY.VACTUAL(0);
      break;
  }
}
