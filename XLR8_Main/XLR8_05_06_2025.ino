#include <SparkFun_TB6612.h>
#include <QTRSensors.h>
#include <SoftwareSerial.h>
#include <ezBuzzer.h>  // ezBuzzer library

//Declarando variveis dos motores
#define motorLeftSpeed 5
#define motorLeftA 8
#define motorLeftB 7
#define stby 9
#define motorRightA 10
#define motorRightB 11
#define motorRightSpeed 6

const int offsetA = 1;
const int offsetB = -1;

unsigned long sideSensorCalibrationTime = 0;
bool sideSensorsCalibrated = false;

//Estanciando biblioteca dos motores
Motor motorLeft = Motor(motorLeftA, motorLeftB, motorLeftSpeed, offsetA, stby);
Motor motorRight = Motor(motorRightA, motorRightB, motorRightSpeed, offsetB, stby);

//Variaveis Auxiliares Velocidade
#define speedMax 100
int speedMin = -20;
int speedBase = 30;

//Declarando variaveis do Array
QTRSensors arraySensors;
const uint8_t sensorCount = 6;
uint16_t valuesSensors[sensorCount];

#define emitterPin 12

// Line type detection (from reference code)
bool isWhiteLine = true;

//VARIAVEIS PID
float Kp = 1.45,
      Ki = 0.0,  // Base code does not use Ki, but we'll add it for future use
      Kd = 15.0;

uint16_t position = 0;

int error = 0;
int setPoint = 50;  // Base code maps 0-5000 to 0-100, so 50 is the middle

int P = 0;
int I = 0;
int D = 0;

int PIDValue = 0;

int lastError = 0;
int countI = 0;

/*SENSORES LATERAIS*/
#define sensorSideLeft A7
#define sensorSideRight A6

bool vSSLeft = 0,
     vSSRight = 0,
     last_vSSLeft = 0,
     last_vSSRight = 0;

// interseccao
bool inter = false;

// contadores
int inter_count = 0;
int vSSLeft_count = 0;
int vSSRight_count = 0;
int final = 0;  // Finish counter

// Individual thresholds for side sensors (from reference code)
int mediaLeft = 600;
int mediaRight = 600;

/*BLUETOOTH*/
const int pinoRX = 0;
const int pinoTX = 1;
int dadoBluetooth = 0;

SoftwareSerial bluetooth(pinoRX, pinoTX);

/*LEDs*/
#define led 4

/*BOTÔES*/
const int btnLeft = 2;
const int btnRight = 13;

// buzzer
#define BUZZER_PIN 3
ezBuzzer buzzer(BUZZER_PIN);

// Robot states (from reference code)
enum RobotState {
  STATE_IDLE,
  STATE_CALIBRATING,
  STATE_FOLLOWING,
  STATE_DEBUGGING,
  STATE_FINISHED
};
RobotState currentState = STATE_IDLE;

// Timing variables for non-blocking operations (from reference code)
unsigned long lastBluetoothCheck = 0;
const unsigned long BLUETOOTH_CHECK_INTERVAL = 50;  // ms

// --- New/Updated Helper Functions (from Reference Code) ---

void beep() {
  buzzer.beep(100);
}

void beepSequence(int count, int duration = 100) {
  for (int i = 0; i < count; i++) {
    buzzer.beep(duration);
    delay(duration * 2);  // Blocking delay is ok here, it's a short sequence
  }
}

// LED functions
void turnOnLed() {
  digitalWrite(led, HIGH);
}
void turnOffLed() {
  digitalWrite(led, LOW);
}
void blinkLed(int time) {
  digitalWrite(led, HIGH);
  delay(time);  // Blocking delay ok for short blinks
  digitalWrite(led, LOW);
}

// Non-blocking button press detection
bool isButtonPressed(int btn) {
  static unsigned long lastLeftPress = 0;
  static unsigned long lastRightPress = 0;
  unsigned long currentTime = millis();
  unsigned long debounceTime = 250;  // ms

  if (digitalRead(btn) == HIGH) {
    if (btn == btnLeft && (currentTime - lastLeftPress) > debounceTime) {
      lastLeftPress = currentTime;
      beep();
      return true;
    }
    if (btn == btnRight && (currentTime - lastRightPress) > debounceTime) {
      lastRightPress = currentTime;
      beep();
      return true;
    }
  }
  return false;
}

// Calibrate side sensors (from reference code)
void calibrateSideSensors() {
  Serial.println("Calibrating side sensors...");
  int leftSum = 0, rightSum = 0;
  const int samples = 20;
  
  for (int i = 0; i < samples; i++) {
    leftSum += analogRead(sensorSideLeft);    // *** FIXED ***
    rightSum += analogRead(sensorSideRight);  // *** FIXED ***
    delay(50);
  }
  
  mediaLeft = (leftSum / samples) + 100; // Threshold = average + offset
  mediaRight = (rightSum / samples) + 100;
  
  Serial.print("Left threshold: "); Serial.println(mediaLeft);
  Serial.print("Right threshold: "); Serial.println(mediaRight);
  sideSensorsCalibrated = true;
}

/*CONFIG INICIAL DOS SENSORES*/
void initRobot() {
  //Inicializando Array
  arraySensors.setTypeAnalog();
  arraySensors.setSensorPins((const uint8_t[]){ A5, A4, A3, A2, A1, A0 }, sensorCount);
  arraySensors.setEmitterPin(emitterPin);

  // Calibrate side sensors
  calibrateSideSensors();

  //Led
  blinkLed(500);
  blinkLed(500);

  Serial.println("Robot initialized");
}

/*FUNÇÃO PARA PISCAR LED E APITAR BUZZER NO COMEÇO DA CORRIDA*/
void startRun() {
  currentState = STATE_FOLLOWING;
  // Reset counters for new run
  final = 0;
  inter_count = 0;
  vSSLeft_count = 0;
  vSSRight_count = 0;
  inter = false;

  beepSequence(2);
  Serial.println("Starting line following");
}

/*FUNÇÃO PARA PISCAR LED E APITAR BUZZER NO FINAL DA CORRIDA*/
void finishRun() {
  currentState = STATE_FINISHED;
  motorLeft.brake();
  motorRight.brake();
  beepSequence(3);
  Serial.println("Run finished");
  // Reset after finish
  delay(3000);
  currentState = STATE_IDLE;
  Serial.println("Robot ready - Press LEFT to start, RIGHT to calibrate");
}

// --- NEW Auto-Calibration Function (from Reference Code) ---
// Improved automatic calibration
void autoCalibrate() {
  currentState = STATE_CALIBRATING;
  Serial.println("Auto calibrating sensors...");
  Serial.println("Ensure robot is ON THE LINE, then wait.");
  turnOnLed();

  // Reset calibration
  arraySensors.resetCalibration();

  // --- REMOVED INITIAL READING FROM HERE ---

  // Improved calibration movements - REDUCED TIME
  const int calibrationSteps = 100; // Reduced from 150
  const int calibrationSpeed = 120; // Reduced speed slightly
  const int calibrationDelay = 10;  // Reduced from 15

  // FIXED: Turn LEFT - spin in place
  Serial.println("Turning LEFT for calibration...");
  analogWrite(motorLeftSpeed, calibrationSpeed);    // *** FIXED ***
  digitalWrite(motorLeftA, HIGH);   // Reverse      // *** FIXED ***
  digitalWrite(motorLeftB, LOW);                    // *** FIXED ***
  
  analogWrite(motorRightSpeed, calibrationSpeed);   // *** FIXED ***
  digitalWrite(motorRightA, LOW);   // Forward      // *** FIXED ***
  digitalWrite(motorRightB, HIGH);                  // *** FIXED ***
  
  digitalWrite(stby, HIGH); // Enable motor driver  // *** FIXED ***
  
  for (uint16_t i = 0; i < calibrationSteps; i++) {
    arraySensors.calibrate();
    delay(calibrationDelay); // Total: 100 * 10ms = 1 second
  }
  
  // Brake motors
  digitalWrite(stby, LOW);                          // *** FIXED ***
  delay(250); // Shorter pause

  // FIXED: Turn RIGHT - spin in place
  Serial.println("Turning RIGHT for calibration...");
  analogWrite(motorLeftSpeed, calibrationSpeed);    // *** FIXED ***
  digitalWrite(motorLeftA, LOW);    // Forward      // *** FIXED ***
  digitalWrite(motorLeftB, HIGH);                   // *** FIXED ***
  
  analogWrite(motorRightSpeed, calibrationSpeed);   // *** FIXED ***
  digitalWrite(motorRightA, HIGH);  // Reverse      // *** FIXED ***
  digitalWrite(motorRightB, LOW);                   // *** FIXED ***
  
  digitalWrite(stby, HIGH); // Enable motor driver  // *** FIXED ***
  
  for (uint16_t i = 0; i < calibrationSteps * 2; i++) { // Spin twice as far right
    arraySensors.calibrate();
    delay(calibrationDelay); // Total: 200 * 10ms = 2 seconds
  }
  
  // Brake motors
  digitalWrite(stby, LOW);                          // *** FIXED ***
  delay(250); // Shorter pause

  // FIXED: Return to center - turn LEFT again
  Serial.println("Returning to center...");
  analogWrite(motorLeftSpeed, calibrationSpeed);    // *** FIXED ***
  digitalWrite(motorLeftA, HIGH);   // Reverse      // *** FIXED ***
  digitalWrite(motorLeftB, LOW);                    // *** FIXED ***
  
  analogWrite(motorRightSpeed, calibrationSpeed);   // *** FIXED ***
  digitalWrite(motorRightA, LOW);   // Forward      // *** FIXED ***
  digitalWrite(motorRightB, HIGH);                  // *** FIXED ***
  
  digitalWrite(stby, HIGH); // Enable motor driver  // *** FIXED ***
  
  for (uint16_t i = 0; i < calibrationSteps; i++) {
    arraySensors.calibrate();
    delay(calibrationDelay); // Total: 100 * 10ms = 1 second
  }
  
  // Brake motors
  digitalWrite(stby, LOW);                          // *** FIXED ***
  delay(250);

  // --- MOVED & FIXED LINE DETECTION ---
  // After all calibration, the min/max are set.
  // Now read the calibrated value (0-1000) of the line.
  // Assumes robot is back over the line.
  Serial.println("Reading line type...");
  uint32_t calibratedLineValue = 0;
  const int lineReadSamples = 10;
  
  for (int i = 0; i < lineReadSamples; i++) {
    arraySensors.read(valuesSensors); // Reads new CALIBRATED values (0-1000)
    calibratedLineValue += (valuesSensors[2] + valuesSensors[3]) / 2;
    delay(10); // Short delay for reading
  }
  calibratedLineValue /= lineReadSamples;

  // The midpoint of calibrated data (0-1000) is 500.
  // If the line value is > 500, it's white. If < 500, it's black.
  isWhiteLine = (calibratedLineValue > 500);
  
  Serial.print("Avg calibrated line value: "); Serial.println(calibratedLineValue);
  Serial.print("Line type: ");
  Serial.println(isWhiteLine ? "WHITE on BLACK" : "BLACK on WHITE");
  Serial.println("Calibration complete!");

  turnOffLed();
  currentState = STATE_IDLE;
  delay(500);
}

// =================================================================
// --- NEW REFACTORED PID FUNCTIONS ---
// =================================================================

/**
 * @brief Replaces reference Scan()
 * Reads the line position using the QTR library and maps it.
 */
void scanSensors() {
  // Read position based on detected line type
  if (isWhiteLine) {
    position = arraySensors.readLineWhite(valuesSensors);
  } else {
    position = arraySensors.readLineBlack(valuesSensors);
  }
  
  // Map the raw 0-5000 position to the 0-100 scale for PID
  position = map(position, 0, 5000, 0, 100);
}

/**
 * @brief Replaces reference UpdateError() and UpdateCorrection()
 * Calculates the PID correction value based on the error.
 */
void updatePID() {
  // Cálculo do PID.
  error = position - setPoint;

  P = error;
  D = (error - lastError);

  if (D >= 50) D = 50;
  if (D <= -50) D = -50;

  PIDValue = (P * Kp) + (D * Kd);

  // Atualiza os valores do erro Anterior.
  lastError = error;
}

/**
 * @brief Replaces reference Drive()
 * Applies the calculated PIDValue to the motors using the TB6612 library.
 */
void driveMotors() {
  // Atribuição da velocidade dos motores.
  // Using standard PID logic (from reference code)
  int speedLeft_calc = -(speedBase + PIDValue);
  int speedRight_calc = (speedBase - PIDValue);

  // Checa se as velocidades ultrapassam 255 ou são mensores que 0, corrige caso necessario
  if (speedRight_calc > speedMax) speedRight_calc = speedMax;
  if (speedLeft_calc > speedMax) speedLeft_calc = speedMax;

  if (speedRight_calc < speedMin) speedRight_calc = speedMin;
  if (speedLeft_calc < speedMin) speedLeft_calc = speedMin;

  int percent = 255 * speedMin / 100;

  int speedRight_mapped = map(speedRight_calc, speedMin, 100, percent, 255);
  int speedLeft_mapped = map(speedLeft_calc, speedMin, 100, percent, 255);

  //Atribui as velocidades aos motores
  motorLeft.drive(speedLeft_mapped);
  motorRight.drive(speedRight_mapped);  // Apply inversion here (from reference code)
}

/**
 * @brief Main function for following the line.
 * This now acts as a manager, calling the new functions in order.
 */
void followLine() {
  // 1. Check for markers (from your original code)
  detectMarker();

  // 2. Scan sensors (replaces reference Scan())
  scanSensors();

  // 3. Update PID (replaces reference UpdateError/UpdateCorrection())
  updatePID();

  // 4. Drive motors (replaces reference Drive())
  driveMotors();
}

// =================================================================
// --- END OF REFACTORED FUNCTIONS ---
// =================================================================


// Read side sensors with individual thresholds
void readSideSensors() {
  last_vSSLeft = vSSLeft;
  last_vSSRight = vSSRight;

  int leftValue = analogRead(sensorSideLeft);
  int rightValue = analogRead(sensorSideRight);

  vSSLeft = (leftValue > mediaLeft);
  vSSRight = (rightValue > mediaRight);
}

// Improved marker detection (from reference code)
void detectMarker() {
  readSideSensors();

  // Check for intersection
  if (!inter && vSSLeft && vSSRight) {
    inter = true;
  }

  // Left marker detection
  if (last_vSSLeft && !vSSLeft && !vSSRight) {
    if (inter) {
      intersection();
    } else {
      vSSLeft_count++;
      Serial.println("Left marker: " + String(vSSLeft_count));
      markerLeft();
    }
  }

  // Right marker detection
  if (last_vSSRight && !vSSRight && !vSSLeft) {
    if (inter) {
      intersection();
    } else {
      vSSRight_count++;
      Serial.println("Right marker: " + String(vSSRight_count));
      markerRight();
    }
  }
}


void intersection() {
  inter_count++;
  inter = false;
  Serial.println("Intersection: " + String(inter_count));
  beep();  // Audible feedback
}

void markerLeft() {
  blinkLed(150);
}

// Updated markerRight to call finishRun
void markerRight() {
  blinkLed(150);
  final++;
  Serial.println("final:" + String(final));
  if (final >= 2) {
    finishRun();
  }
}

// --- Bluetooth & Debug Functions (Merged) ---

String recebeDado() {
  switch (dadoBluetooth) {
    case '0':
      return "0";
      break;
    case '1':
      return "1";
      break;
    case '2':
      return "2";
      break;
    case '3':
      return "3";
      break;
    case '4':
      return "4";
      break;
    case '5':
      return "5";
      break;
    case '6':
      return "6";
      break;
    case '7':
      return "7";
      break;
    case '8':
      return "8";
      break;
    case '9':
      return "9";
      break;
    default:
      break;
  }
  return "";  // Added default return
}

String fazLeitura() {
  // Use non-blocking read with timeout (from reference code)
  unsigned long startTime = millis();
  while (bluetooth.available() == 0) {
    if (millis() - startTime > 5000) {
      Serial.println("Bluetooth input timeout");
      return "";
    }
    delay(50);  // Small delay while waiting
  }

  dadoBluetooth = bluetooth.read();

  return recebeDado();
}

void set_Kp() {
  String num1;
  float num2;

  //Obter as entradas
  Serial.println("Insira o primeiro digito (X.X)");
  String w = String(fazLeitura());
  Serial.println(w);
  Serial.println("Insira o segundo digito (X.X)");
  String x = String(fazLeitura());
  Serial.println(x);
  Serial.println("Insira o terceiro digito (X.X)");
  String y = String(fazLeitura());
  Serial.println(y);
  Serial.println("Insira o quarto digito (X.X)");
  String z = String(fazLeitura());
  Serial.println(z);

  num1 = w + x + "." + y + z;

  num2 = num1.toFloat();

  if (num2 > 0 && num2 <= 10.0) {  // Added validation
    Kp = num2;
    Serial.println("Kp set to: " + String(Kp, 2));
  } else {
    Serial.println("Invalid Kp value");
  }
}

void set_Kd() {
  String num1;
  float num2;

  //Obter as entradas
  Serial.println("Insira o primeiro digito (XX.X)");
  String w = String(fazLeitura());
  Serial.println(w);
  Serial.println("Insira o segundo digito (XX.X)");
  String x = String(fazLeitura());
  Serial.println(x);
  Serial.println("Insira o terceiro digito (XX.X)");
  String y = String(fazLeitura());
  Serial.println(y);
  Serial.println("Insira o quarto digito (XX.X)");
  String z = String(fazLeitura());
  Serial.println(z);

  num1 = w + x + "." + y + z;

  num2 = num1.toFloat();

  if (num2 > 0 && num2 <= 50.0) {  // Added validation
    Kd = num2;
    Serial.println("Kd set to: " + String(Kd, 2));
  } else {
    Serial.println("Invalid Kd value");
  }
}

void debugModoSensor() {
  for (int i = 0; i < 50; i++) {
    if (isWhiteLine) {
      position = arraySensors.readLineWhite(valuesSensors);
    } else {
      position = arraySensors.readLineBlack(valuesSensors);
    }
    position = map(position, 0, 5000, 0, 100);
    Serial.print("Posicao: ");
    Serial.println(position);
    delay(100);
  }
}

void debugModoLateral() {
  Serial.println("Testando esquerdo...");
  delay(1000);

  for (int i = 0; i < 10; i++) {
    Serial.print("Esquerdo: ");
    Serial.print(analogRead(sensorSideLeft));
    Serial.print(" Threshold: ");
    Serial.println(mediaLeft);
    delay(500);
  }

  Serial.println("Testando direito...");
  blinkLed(500);
  delay(1000);

  for (int i = 0; i < 10; i++) {
    Serial.print("Direito: ");
    Serial.print(analogRead(sensorSideRight));
    Serial.print(" Threshold: ");
    Serial.println(mediaRight);
    delay(500);
  }
}

void debugModoMotor() {
  int velocidade = 0;  // This is a PWM value (-255 to 255)
  Serial.println("- Motor debug mode -");
  Serial.println("V: +25%");
  Serial.println("v: -25%");
  Serial.println("f: brake motors");
  Serial.println("x: exit");

  while (true) {
    if (bluetooth.available() > 0) {
      dadoBluetooth = bluetooth.read();

      if (dadoBluetooth == 'V') {
        velocidade = min(velocidade + 64, 255);
        Serial.print("Velocidade: ");
        Serial.println(velocidade);
        motorLeft.drive(velocidade);
        motorRight.drive(velocidade * -1);  // Use inversion
      } else if (dadoBluetooth == 'v') {
        velocidade = max(velocidade - 64, -255);
        Serial.print("Velocidade: ");
        Serial.println(velocidade);
        motorLeft.drive(velocidade);
        motorRight.drive(velocidade * -1);  // Use inversion
      } else if (dadoBluetooth == 'f') {
        Serial.println("Braking");
        motorLeft.brake();
        motorRight.brake();
      } else if (dadoBluetooth == 'x') {
        motorLeft.brake();
        motorRight.brake();
        Serial.println("Exiting debug mode");
        break;
      }
    }
    delay(100);  // Poll rate
  }
}

void debug() {
  currentState = STATE_DEBUGGING;
  Serial.println("Modo debug ativado");
  Serial.println("s: teste de sensores");
  Serial.println("l: teste de sensores laterais");
  Serial.println("m: teste de motores");
  Serial.println("X: sair");

  while (currentState == STATE_DEBUGGING) {
    if (bluetooth.available() > 0) {
      dadoBluetooth = bluetooth.read();
      switch (dadoBluetooth) {
        case 's':
          debugModoSensor();
          Serial.println("Debug mode - s/l/m/X:");
          break;
        case 'l':
          debugModoLateral();
          Serial.println("Debug mode - s/l/m/X:");
          break;
        case 'm':
          Serial.println("- Menu modo motor -");
          Serial.println("V: +25%");
          Serial.println("v: -25%");
          Serial.println("f: freiar motores");
          Serial.println("x: voltar ao menu");
          debugModoMotor();
          Serial.println("Debug mode - s/l/m/X:");
          break;
        case 'X':
          currentState = STATE_IDLE;
          Serial.println("Modo debug desativado");
          Serial.println("Robot ready - Press LEFT to start, RIGHT to calibrate");
          break;
      }
    }
    delay(100);  // Poll rate
  }
}

// Function to print current values
void printCurrentValues() {
  Serial.print("Kp=");
  Serial.print(Kp, 2);
  Serial.print(" Ki=");
  Serial.print(Ki, 2);
  Serial.print(" Kd=");
  Serial.print(Kd, 2);
  Serial.print(" Base=");
  Serial.print(speedBase);
  Serial.print(" Min=");
  Serial.print(speedMin);
  Serial.print(" State=");
  Serial.println(currentState);
}

// Bluetooth command processing (Merged)
void processBluetoothCommand(int command) {
  switch (command) {
    // === NEW COMMANDS ===
    case 'y':  // Start following via Bluetooth
      if (currentState == STATE_IDLE) {
        startRun();
        while (bluetooth.available() == 0) {
          followLine();
        }
        finishRun();
        break;
      }
    case 'c':  // Calibrate via Bluetooth
      if (currentState == STATE_IDLE) {
        autoCalibrate();
      }
      break;

    // === Original Commands ===
    case '5':  // Preset
      speedBase = 25;
      Kp = 1.45;
      Kd = 15.00;
      Ki = 0.0;
      break;
    case 'o':
      set_Kp();
      break;
    case 'u':
      set_Kd();
      break;
    case 'S':
      speedBase = min(speedBase + 5, speedMax);
      break;
    case 's':
      speedBase = max(speedBase - 5, 0);  // Don't go below 0
      break;
    case 'M':                                 // Base code had this
      speedMin = min(speedMin + 5, 0);  // Don't go above 0
      break;
    case 'm':  // Base code had this
      speedMin = max(speedMin - 5, -100);
      break;
    case 'P':
      Kp = min(Kp + 0.25, 10.0);
      break;
    case 'p':
      Kp = max(Kp - 0.25, 0.0);
      break;
    case 'D':
      Kd = min(Kd + 0.25, 50.0);
      break;
    case 'd':
      Kd = max(Kd - 0.25, 0.0);
      break;
    case '1':
      if (currentState == STATE_IDLE) {
        debug();
      }
      break;
  }

  // Print current values (excluding certain commands)
  if (command != 'T' && command != 'w') {
    printCurrentValues();
  }
}

void setup() {
  Serial.begin(9600);

  //Setas os pinos como entrada ou saida (from reference code)
  pinMode(motorLeftSpeed, OUTPUT);
  pinMode(motorLeftA, OUTPUT);
  pinMode(motorLeftB, OUTPUT);
  pinMode(stby, OUTPUT);
  pinMode(motorRightA, OUTPUT);
  pinMode(motorRightB, OUTPUT);
  pinMode(motorRightSpeed, OUTPUT);

  pinMode(led, OUTPUT);
  pinMode(btnLeft, INPUT);
  pinMode(btnRight, INPUT);

  initRobot();

  bluetooth.begin(9600);
  // Clear Bluetooth buffer (from reference code)
  while (bluetooth.available()) {
    bluetooth.read();
  }

  Serial.println("Robot ready - Press LEFT to start, RIGHT to calibrate");
}

// --- NEW State Machine Loop (from Reference Code) ---
void loop() {
  buzzer.loop();  // Required for ezBuzzer

  // State machine for better control flow
  switch (currentState) {
    case STATE_IDLE:
      // Check for button presses
      if (isButtonPressed(btnLeft)) {
        startRun();
        while (!isButtonPressed(btnLeft) && bluetooth.available() == 0) {
          followLine();
        }
        finishRun();
      }
      if (isButtonPressed(btnRight)) {
        autoCalibrate();
      }
      break;

    case STATE_FOLLOWING:
      followLine();
      break;

    case STATE_CALIBRATING:
      // Calibration in progress, do nothing
      break;

    case STATE_DEBUGGING:
      // Debug mode active, handled in debug()
      break;

    case STATE_FINISHED:
      // Finished state, will reset to IDLE after delay in finishRun()
      break;
  }

  // Non-blocking Bluetooth command processing
  if (millis() - lastBluetoothCheck >= BLUETOOTH_CHECK_INTERVAL) {
    lastBluetoothCheck = millis();
    if (bluetooth.available() > 0) {
      dadoBluetooth = bluetooth.read();
      processBluetoothCommand(dadoBluetooth);
    }
  }
}
