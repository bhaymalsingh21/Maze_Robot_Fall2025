/*
Bhaymal Singh - CMP 438 - Fall 2025
  Maze Explorer - Left Hand Rule 
*/

#include <Arduino.h>

// ===== SENSOR PINS =====
const int PIN_FRONT_CENTER = 5;
const int PIN_FLOOR_RIGHT  = 6;
const int PIN_FLOOR_LEFT   = 7;
const int PIN_ALIGN_RIGHT  = A0;
const int PIN_ALIGN_LEFT   = A1;
const int PIN_SIDE_LEFT    = 4;
const int PIN_SIDE_RIGHT   = 2;
const int PIN_REAR         = 3;

// ===== MOTOR PINS =====
const int ENA = 9, ENB = 10;
const int IN1 = 13, IN2 = 12, IN3 = 11, IN4 = 8;

// ===== MOTION PARAMETERS =====
const uint8_t FORWARD_SPEED = 80;
const uint8_t TURN_POWER    = 255; // High power for snappy turns
const uint8_t ALIGN_POWER   = 150;

// TIMING (Adjusted based on voltage/motor speed)
const unsigned int TURN_90_TIME     = 200; 
const unsigned int CELL_MOVE_TIME   = 500; // Max time to move one cell if no wall seen
const unsigned int POST_TURN_SETTLE = 150; // Pause after turning before moving
const unsigned int ALIGN_PULSE      = 60;  // pulse motor for alignment
const unsigned int ALIGN_COOLDOWN   = 180; // Time between alignment corrections

// SENSING PARAMETERS
const unsigned int SENSOR_SAMPLE_DELAY = 20;
const unsigned int INTERSECTION_DELAY  = 100; // Ignore intersections for this long at start of move
const unsigned int DECISION_COOLDOWN   = 400; // Time between decisions

const uint8_t MAX_MOVES = 100;
uint8_t posCount = 0;

// ===== TIMING VARIABLES =====
unsigned long lastAlignTime = 0;
unsigned long lastDecisionTime = 0;

// ===== DEBUG =====
const bool DEBUG = true;

// ===== FUNCTION DECLARATIONS =====
void setupPins();
void stopMotors();
void setMotors(int pwmR, int pwmL);
void moveForwardOneCell();
void turnLeft();
void turnRight();
void turnAround();
void alignToWalls();

bool sensorFront();
bool sensorLeftSide();
bool sensorRightSide();
bool sensorFloorLeft();
bool sensorFloorRight();
bool isFinishLine();
void exploremaze();

// ===== SETUP =====
void setup() {
  Serial.begin(9600);
  setupPins();
  delay(300);
  
  if (DEBUG) Serial.println("=== MAZE EXPLORATION START ===");
  
  exploremaze();
  
  if (DEBUG) Serial.println("=== MISSION COMPLETE (OR MAX MOVES REACHED) ===");
  stopMotors();
}

void loop() {
  // Main logic happens in exploremaze(), loop idles after completion
  delay(1000);
}

// ===== PIN SETUP =====
void setupPins() {
  pinMode(PIN_FRONT_CENTER, INPUT);
  pinMode(PIN_FLOOR_RIGHT, INPUT);
  pinMode(PIN_FLOOR_LEFT, INPUT);
  pinMode(PIN_ALIGN_RIGHT, INPUT);
  pinMode(PIN_ALIGN_LEFT, INPUT);
  pinMode(PIN_SIDE_LEFT, INPUT);
  pinMode(PIN_SIDE_RIGHT, INPUT);
  pinMode(PIN_REAR, INPUT);
  
  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  
  stopMotors();
}

// ===== MOTOR CONTROL =====
void stopMotors() {
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}

void setMotors(int pwmR, int pwmL) {
  // Right Motor
  if (pwmR >= 0) {
    analogWrite(ENA, pwmR);
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
  } else {
    analogWrite(ENA, min(255, -pwmR));
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
  }
  
  // Left Motor
  if (pwmL >= 0) {
    analogWrite(ENB, pwmL);
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
  } else {
    analogWrite(ENB, min(255, -pwmL));
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
  }
}

void alignToWalls() {
  //  "Bang-Bang" alignment
  if (millis() - lastAlignTime < ALIGN_COOLDOWN) return;
  
  
  bool leftWallClose = !digitalRead(PIN_ALIGN_LEFT);
  bool rightWallClose = !digitalRead(PIN_ALIGN_RIGHT);
  
  if (leftWallClose && !rightWallClose) {
    // Too close to left, nudge right
    setMotors(0, ALIGN_POWER);
    delay(ALIGN_PULSE);
    stopMotors();
    lastAlignTime = millis();
  } else if (rightWallClose && !leftWallClose) {
    // Too close to right, nudge left
    setMotors(ALIGN_POWER, 0);
    delay(ALIGN_PULSE);
    stopMotors();
    lastAlignTime = millis();
  }
}

void moveForwardOneCell() {
  setMotors(FORWARD_SPEED, FORWARD_SPEED);
  unsigned long startTime = millis();
  bool interruptedEarly = false;
  
  while (millis() - startTime < CELL_MOVE_TIME) {
    // 1. Emergency Stop Check
    if (sensorFront()) {
      if (DEBUG) Serial.println("Emergency Stop: Front Wall");
      stopMotors();
      delay(80);
      interruptedEarly = true;
      break; 
    }

    // 2. Alignment Check
    alignToWalls();
    
    // 3. Intersection Check
    if (millis() - startTime > INTERSECTION_DELAY) {
      // Check for openings (absence of wall + safe floor)
      bool leftOpening = !sensorLeftSide() && !sensorFloorLeft();
      bool rightOpening = !sensorRightSide() && !sensorFloorRight();
      
      if (leftOpening || rightOpening) {
        if (DEBUG) {
           Serial.print("Intersection - L:"); Serial.print(leftOpening);
           Serial.print(" R:"); Serial.println(rightOpening);
        }
        
        delay(120); 
        
        stopMotors();
        interruptedEarly = true;
        break;
      }
    }
    delay(2);
  }
  
  stopMotors();
  // Brief pause before next action to stabilize
  if (!interruptedEarly) delay(100); 
}

void turnLeft() {
  stopMotors();
  delay(50);
  
  setMotors(TURN_POWER, -TURN_POWER);
  delay(TURN_90_TIME);
  stopMotors();
  
  delay(POST_TURN_SETTLE);
}

void turnRight() {
  stopMotors();
  delay(50);
  
  setMotors(-TURN_POWER, TURN_POWER);
  delay(TURN_90_TIME);
  stopMotors();
  
  delay(POST_TURN_SETTLE);
}

void turnAround() {
  stopMotors();
  delay(50);
  
  setMotors(TURN_POWER, -TURN_POWER);
  delay(TURN_90_TIME * 2); // Approximate 180 turn
  stopMotors();
  
  delay(POST_TURN_SETTLE);
}

// ===== SENSORS =====
// Note: These return TRUE if obstacle/line is detected (Active LOW logic)
bool sensorFront() { return !digitalRead(PIN_FRONT_CENTER); }
bool sensorLeftSide() { return !digitalRead(PIN_SIDE_LEFT); }
bool sensorRightSide() { return !digitalRead(PIN_SIDE_RIGHT); }
bool sensorFloorLeft() { return !digitalRead(PIN_FLOOR_LEFT); }
bool sensorFloorRight() { return !digitalRead(PIN_FLOOR_RIGHT); }

bool isFinishLine() {
  // Simple debounce
  if (!sensorFloorLeft()) return false;
  delay(10);
  if (!sensorFloorRight()) return false;
  
  return true; // Both floor sensors see the finish line
}


// ===== EXPLORATION LOGIC =====
void exploremaze() {
  delay(100);
  lastDecisionTime = millis();
  
  while (posCount < MAX_MOVES) {
    // Cooldown logic
    while (millis() - lastDecisionTime < DECISION_COOLDOWN) {
      delay(10); 
    }
    
    if (isFinishLine()) {
      if (DEBUG) Serial.println(">>> FINISH LINE DETECTED <<<");
      break;
    }
    
    // --- SENSOR VOTING ---
    // Takes 3 samples to avoid noise
    bool front[3], left[3], right[3], floorL[3], floorR[3];
    for (int i = 0; i < 3; i++) { 
      front[i] = sensorFront();
      left[i] = sensorLeftSide();
      right[i] = sensorRightSide();
      floorL[i] = sensorFloorLeft();
      floorR[i] = sensorFloorRight();
      delay(SENSOR_SAMPLE_DELAY);
    }
    
    bool frontWall = (front[0] + front[1] + front[2]) >= 2;
    bool leftWall = (left[0] + left[1] + left[2]) >= 2;
    bool rightWall = (right[0] + right[1] + right[2]) >= 2;
    bool floorLeftOk = (floorL[0] + floorL[1] + floorL[2]) >= 2;
    bool floorRightOk = (floorR[0] + floorR[1] + floorR[2]) >= 2;
    
    // Logic: An opening exists if there is NO wall AND the floor is safe
    bool leftOpen = !leftWall && floorLeftOk;
    bool rightOpen = !rightWall && floorRightOk;
    bool frontOpen = !frontWall;
    
    if (DEBUG) {
      Serial.print("Openings - L:"); Serial.print(leftOpen);
      Serial.print(" F:"); Serial.print(frontOpen);
      Serial.print(" R:"); Serial.println(rightOpen);
    }
    
    // --- LEFT HAND RULE DECISIONS ---
    if (leftOpen) {
      if (DEBUG) Serial.println("Action: Turn LEFT");
      turnLeft();
      moveForwardOneCell();
    } 
    else if (frontOpen) {
      if (DEBUG) Serial.println("Action: Move FORWARD");
      moveForwardOneCell();
    } 
    else if (rightOpen) {
      if (DEBUG) Serial.println("Action: Turn RIGHT");
      turnRight();
      moveForwardOneCell();
    } 
    else {
      if (DEBUG) Serial.println("Action: DEAD END (Turn Around)");
      turnAround();
      moveForwardOneCell();
    }
    
    lastDecisionTime = millis();
    posCount++;
  }
}