#include <Servo.h>

Servo myservo;

// ==========================================
// 1. ULTRASONIC SENSOR PINS
// ==========================================
const int trigTank  = A0;
const int echoTank  = A1;
const int emptyDist = 16;    // 8cm এর বেশি হলে পানি নেই

const int trigFront = A2;
const int echoFront = A3;
const int safeDist  = 15;   // 15cm এর ভেতর বাধা থাকলে এড়াবে

// ==========================================
// 2. OTHER PINS
// ==========================================
const int buzzer   = A4;    
const int relayPin = A5;    // Low Level Trigger Relay (LOW = ON, HIGH = OFF)

// Flame sensors
const int leftFlame   = 4;
const int middleFlame = 5;
const int rightFlame  = 6;
const int FLAME_DETECTED = LOW;

// Motor pins (L298N)
const int motorIN1 = 7;     // Left motor
const int motorIN2 = 8;
const int motorIN3 = 9;     // Right motor
const int motorIN4 = 10;

// Enable pins (Speed)
const int enablePin1 = 3;
const int enablePin2 = 11;

// Servo Pin
const int servoPin = 12;

// ==========================================
// 3. TUNING VALUES
// ==========================================
const int DRIVE_SPEED   = 150;    
const int TURN_SPEED    = 160;    
const int BACK_SPEED    = 140;

const unsigned long STARTUP_WAIT   = 5000;   
const unsigned long BACK_TIME      = 350;    
const unsigned long TURN_TIME      = 450;    
const unsigned long FIRE_TIMEOUT   = 40000;  
const int  fireStopDist            = 20;     
const int  SERVO_CENTER = 90;
const int  SERVO_MIN    = 40;     
const int  SERVO_MAX    = 140;    
const int  SWEEP_STEP   = 1;      // সার্ভো স্মুথ করার জন্য কমানো হয়েছে
const int  SWEEP_DELAY  = 12;     // সার্ভো স্মুথ করার জন্য কমানো হয়েছে

const unsigned long FIRE_CONFIRM_MS = 500;  
const unsigned long GLITCH_MS       = 150;   
const int  MAX_SPRAYS = 5;                   

const unsigned long APPROACH_MAX_MS = 1000;

const bool WATER_CHECK_ENABLED = false;
const bool STOP_PATROL_IF_WATER_LOW = false;

// ==========================================
// 4. GLOBAL STATE
// ==========================================
const char* stateName = "BOOT";

// Tank
long tankDist = 0;
bool tankLow = false;
int  lowCnt = 0, okCnt = 0;
unsigned long lastTankRead = 0;
unsigned long lastWaterBeep = 0;

// Pump
bool pumpOn = false;

// Report
unsigned long lastReport = 0;

// ==========================================
// 5. BUZZER PATTERNS
// ==========================================
const int PAT_OBSTACLE[] = {150, -1};                         
const int PAT_WATER[]    = {120, 100, 120, 100, 120, -1};     
const int PAT_FIRE[]     = {900, -1};                         

const int* curPat = 0;
int  patIdx = 0;
bool buzzActive = false;
unsigned long patStart = 0;

void startBuzz(const int* p, bool force) {
  if (buzzActive && !force) return;
  curPat = p;
  patIdx = 0;
  patStart = millis();
  buzzActive = true;
  digitalWrite(buzzer, HIGH);
}

void updateBuzzer() {
  if (!buzzActive) return;
  if (millis() - patStart >= (unsigned long)curPat[patIdx]) {
    patIdx++;
    if (curPat[patIdx] < 0) {
      digitalWrite(buzzer, LOW);
      buzzActive = false;
      return;
    }
    patStart = millis();
    digitalWrite(buzzer, (patIdx % 2 == 0) ? HIGH : LOW);
  }
}

// ==========================================
// 6. SENSOR FUNCTIONS
// ==========================================
long readCm(int trig, int echo) {
  digitalWrite(trig, LOW);
  delayMicroseconds(2);
  digitalWrite(trig, HIGH);
  delayMicroseconds(10);
  digitalWrite(trig, LOW);
  unsigned long d = pulseIn(echo, HIGH, 25000UL);
  if (d == 0) return -1;
  return (long)(d / 58UL);
}

long frontDistance() {
  long d = readCm(trigFront, echoFront);
  if (d < 0) return 999;
  return d;
}

bool obstacleAhead() {
  if (frontDistance() < safeDist) {
    delay(30);
    if (frontDistance() < safeDist) return true;
  }
  return false;
}

void readFlames(bool &L, bool &M, bool &R) {
  L = (digitalRead(leftFlame)   == FLAME_DETECTED);
  M = (digitalRead(middleFlame) == FLAME_DETECTED);
  R = (digitalRead(rightFlame)  == FLAME_DETECTED);
}

bool fireDetected() {
  bool L, M, R;
  readFlames(L, M, R);
  if (L || M || R) {
    delay(20);
    readFlames(L, M, R);
    return (L || M || R);
  }
  return false;
}

void updateTank(bool force) {
  // FIX: পাম্প চলার সময় ট্যাংকের পানি নড়াচড়া করে, তাই তখন সেন্সর চেক করা বন্ধ।
  if (pumpOn) return; 

  if (!force && millis() - lastTankRead < 500) return;
  lastTankRead = millis();

  tankDist = readCm(trigTank, echoTank);
  bool low = (tankDist < 0) || (tankDist > emptyDist);  

  if (low) {
    if (lowCnt < 5) lowCnt++; // 3 এর বদলে 5 করা হয়েছে সেন্সর স্ট্যাবল রাখতে
    okCnt = 0;
  } else {
    if (okCnt < 3) okCnt++;
    lowCnt = 0;
  }
  if (lowCnt >= 5) tankLow = true;
  if (okCnt  >= 3) tankLow = false;

  if (!WATER_CHECK_ENABLED) tankLow = false; 
}

// ==========================================
// 7. PUMP
// ==========================================
void setPump(bool on) {
  if (on && tankLow) on = false; 
  pumpOn = on;
  digitalWrite(relayPin, on ? LOW : HIGH);   // LOW = ON
}

// ==========================================
// 8. MOTOR FUNCTIONS
// ==========================================
void stopMotors() {
  digitalWrite(motorIN1, LOW);
  digitalWrite(motorIN2, LOW);
  digitalWrite(motorIN3, LOW);
  digitalWrite(motorIN4, LOW);
  analogWrite(enablePin1, 0);
  analogWrite(enablePin2, 0);
}

void forward() {
  // User's right direction
  digitalWrite(motorIN1, LOW);
  digitalWrite(motorIN2, HIGH);
  digitalWrite(motorIN3, LOW);
  digitalWrite(motorIN4, HIGH);
  analogWrite(enablePin1, DRIVE_SPEED);
  analogWrite(enablePin2, DRIVE_SPEED);
}

void backward() {
  // User's right direction
  digitalWrite(motorIN1, HIGH);
  digitalWrite(motorIN2, LOW);
  digitalWrite(motorIN3, HIGH);
  digitalWrite(motorIN4, LOW);
  analogWrite(enablePin1, BACK_SPEED);
  analogWrite(enablePin2, BACK_SPEED);
}

void turnLeft() {          
  // Left motor Backward, Right motor Forward = Turn Left
  digitalWrite(motorIN1, HIGH);
  digitalWrite(motorIN2, LOW);
  digitalWrite(motorIN3, LOW);
  digitalWrite(motorIN4, HIGH);
  analogWrite(enablePin1, TURN_SPEED);
  analogWrite(enablePin2, TURN_SPEED);
}

void turnRight() {         
  // Left motor Forward, Right motor Backward = Turn Right
  digitalWrite(motorIN1, LOW);
  digitalWrite(motorIN2, HIGH);
  digitalWrite(motorIN3, HIGH);
  digitalWrite(motorIN4, LOW);
  analogWrite(enablePin1, TURN_SPEED);
  analogWrite(enablePin2, TURN_SPEED);
}

// ==========================================
// 9. BACKGROUND TASKS
// ==========================================
void serialReport() {
  if (millis() - lastReport < 500) return;
  lastReport = millis();

  bool L, M, R;
  readFlames(L, M, R);
  long f = frontDistance();

  Serial.print("[");
  Serial.print(stateName);
  Serial.print("] Tank: ");
  if (tankDist < 0) Serial.print("NoEcho");
  else { Serial.print(tankDist); Serial.print("cm"); }
  Serial.print(tankLow ? " (LOW)" : " (OK)");
  Serial.print(" | Front: ");
  if (f >= 999) Serial.print("Clear");
  else { Serial.print(f); Serial.print("cm"); }
  Serial.print(" | Flame L:");
  Serial.print(L);
  Serial.print(" M:");
  Serial.print(M);
  Serial.print(" R:");
  Serial.print(R);
  Serial.print(" | Pump: ");
  Serial.println(pumpOn ? "ON" : "OFF");
}

void backgroundTasks() {
  updateTank(false);
  updateBuzzer();

  if (tankLow && millis() - lastWaterBeep > 3000) {
    lastWaterBeep = millis();
    startBuzz(PAT_WATER, false);
  }

  if (pumpOn && tankLow) {
    setPump(false);
    Serial.println("!! Water low - pump OFF");
  }

  serialReport();
}

void waitMs(unsigned long ms) {
  unsigned long s = millis();
  while (millis() - s < ms) {
    backgroundTasks();
  }
}

// ==========================================
// 10. OBSTACLE AVOIDANCE
// ==========================================
void avoidObstacle() {
  static bool turnRightNext = true;   

  stateName = "AVOID";
  stopMotors();
  startBuzz(PAT_OBSTACLE, true);
  Serial.println(">> Obstacle! Avoiding...");
  waitMs(200);

  backward();
  waitMs(BACK_TIME);
  stopMotors();
  waitMs(100);

  for (int attempt = 0; attempt < 4; attempt++) {
    if (fireDetected()) return;      

    if (turnRightNext) turnRight(); else turnLeft();
    waitMs(attempt >= 2 ? TURN_TIME * 2 : TURN_TIME);   
    stopMotors();
    waitMs(100);

    if (frontDistance() >= safeDist + 5) break;
  }

  turnRightNext = !turnRightNext;
  stateName = "PATROL";
}

// ==========================================
// 11. FIRE EXTINGUISHING
// ==========================================
bool anyFlame() {
  bool L, M, R;
  readFlames(L, M, R);
  return (L || M || R);
}

bool flameSustained(unsigned long holdMs) {
  unsigned long start = millis();
  unsigned long lastSeen = start;

  while (millis() - start < holdMs) {
    backgroundTasks();
    if (anyFlame()) {
      lastSeen = millis();
    } else if (millis() - lastSeen > GLITCH_MS) {
      return false;
    }
  }
  return true;
}

void sprayOnce() {
  setPump(true);   
  Serial.println(pumpOn ? ">> Pump ON, sweeping" : ">> Pump BLOCKED (water low)");

  for (int a = SERVO_MIN; a <= SERVO_MAX; a += SWEEP_STEP) {       
    myservo.write(a);
    waitMs(SWEEP_DELAY);
  }
  for (int a = SERVO_MAX; a >= SERVO_MIN; a -= SWEEP_STEP) {       
    myservo.write(a);
    waitMs(SWEEP_DELAY);
  }
  for (int a = SERVO_MIN; a <= SERVO_CENTER; a += SWEEP_STEP) {    
    myservo.write(a);
    waitMs(SWEEP_DELAY);
  }

  setPump(false);
}

void handleFire() {
  stateName = "FIRE";
  stopMotors();
  startBuzz(PAT_FIRE, true); // ফায়ার অ্যালার্ম বাজবে
  Serial.println("!!! FIRE DETECTED !!!");

  bool L, M, R;
  readFlames(L, M, R);

  // ================== MIDDLE ==================
  if (M) {
    Serial.println("Action: Middle");
    forward();
    waitMs(200);   // একটু সামনে এগিয়ে যাবে
    stopMotors();
    
    // আগুন এখনো আছে কি না ৫ বার চেক করার বদলে একবার চেক করলেই যথেষ্ট
    readFlames(L, M, R);
    if (M || L || R) {
      Serial.println("Water Flow (Middle)");
      sprayOnce(); // এটি পাম্প (Low Trigger) অন করে সার্ভো ঘুরাবে
    }
  }
  // ================== LEFT ==================
  else if (L) {
    Serial.println("Action: Left");
    turnLeft();
    waitMs(500);   // আপনার আগের কোডের মতো ৫০০ms বামে ঘুরবে
    stopMotors();

    // ঘুরে আসার পর স্প্রে করবে
    readFlames(L, M, R);
    if (M || L || R) {
      Serial.println("Water Flow (Left)");
      sprayOnce(); 
    }
  }
  // ================== RIGHT ==================
  else if (R) {
    Serial.println("Action: Right");
    turnRight();
    waitMs(500);   // আপনার আগের কোডের মতো ৫০০ms ডানে ঘুরবে
    stopMotors();

    // ঘুরে আসার পর স্প্রে করবে
    readFlames(L, M, R);
    if (M || L || R) {
      Serial.println("Water Flow (Right)");
      sprayOnce(); 
    }
  }

  // ফিনিশ অ্যাকশন (একটু ব্রেক নিয়ে আবার পেট্রল শুরু করবে)
  stopMotors();
  Serial.println("Action Finished");
  waitMs(1000); 
  stateName = "PATROL";
}
// ==========================================
// 12. SETUP
// ==========================================
void setup() {
  Serial.begin(9600);

  digitalWrite(relayPin, HIGH);
  pinMode(relayPin, OUTPUT);
  digitalWrite(relayPin, HIGH);

  pinMode(buzzer, OUTPUT);
  digitalWrite(buzzer, LOW);

  pinMode(trigTank, OUTPUT);
  pinMode(echoTank, INPUT);
  pinMode(trigFront, OUTPUT);
  pinMode(echoFront, INPUT);

  pinMode(leftFlame, INPUT);
  pinMode(middleFlame, INPUT);
  pinMode(rightFlame, INPUT);

  pinMode(motorIN1, OUTPUT);
  pinMode(motorIN2, OUTPUT);
  pinMode(motorIN3, OUTPUT);
  pinMode(motorIN4, OUTPUT);
  pinMode(enablePin1, OUTPUT);
  pinMode(enablePin2, OUTPUT);
  stopMotors();

  myservo.attach(servoPin);
  myservo.write(SERVO_CENTER);

  Serial.println("=================================");
  Serial.println(" FIRE FIGHTING BOT - STARTING ");
  Serial.println("=================================");

  for (int i = 0; i < 3; i++) {
    updateTank(true);
    delay(60);
  }

  startBuzz(PAT_OBSTACLE, true);

  stateName = "WAIT";
  Serial.println("5 sec wait kortesi...");
  waitMs(STARTUP_WAIT);

  Serial.println("Patrol shuru!");
  stateName = "PATROL";
}

// ==========================================
// 13. MAIN LOOP
// ==========================================
void loop() {
  backgroundTasks();

  if (fireDetected()) {
    handleFire();
    return;
  }

  if (STOP_PATROL_IF_WATER_LOW && tankLow) {
    stateName = "WAIT-WATER";
    stopMotors();
    return;
  }

  if (obstacleAhead()) {
    avoidObstacle();
    return;
  }

  stateName = "PATROL";
  forward();
}