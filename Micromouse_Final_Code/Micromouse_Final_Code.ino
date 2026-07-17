#include <Wire.h>
#include <MPU6050_tockn.h>
#include <VL53L0X.h>
#include <vector>
#include <queue>
#include <algorithm>
#include <utility> 
#include <EEPROM.h>
#include <Arduino.h>

#define TCA_ADDR 0x70
#define I2C_SDA 21
#define I2C_SCL 22
#define NUM_SENSORS 3
#define FILTER_SIZE 5
#define rightled 18
#define leftled 25
#define frontled 17
#define CELL_ENCODER_D 645


using namespace std;
#define MAZE_SIZE 8
#define EEPROM_SIZE 512
#define BUTTON_PIN 5
#define PATH_EEPROM_START 64
int absoluteDirection = 0;
float cardinalTargetYaw = 90.0;
enum RunMode {
  SEARCH_RUN,
  SPEED_RUN
};

RunMode currentMode = SEARCH_RUN;

typedef struct cell_infos{
    bool walls[4];
}cell_info;

typedef struct wall_mazes{
    cell_info cells[12][6];
}wall_maze;

struct PathStep {
  int x;
  int y;
};

vector<PathStep> optimizedPath;

// Function declarations
vector<vector<int>> floodfill(wall_maze maze, vector<pair<int,int>> end_cords);
void move_direction(pair<int,int>ncord, pair<int,int>cord, int &prev_direct);
void solve(wall_maze &maze_data, pair<int,int> start_cod, vector<pair<int,int>> end_cords, bool &goalreached, pair<int,int> &current_pos, int &prev_direct, bool speedRun = false);
void saveMazeToEEPROM(wall_maze &maze);
bool loadMazeFromEEPROM(wall_maze &maze);
void initializeMaze(wall_maze &maze);
void savePathToEEPROM(vector<PathStep> &path);
bool loadPathFromEEPROM(vector<PathStep> &path);
void optimizePath(vector<PathStep> &path);
void executeSpeedRun(vector<PathStep> &path, bool isForward);
void smoothPath(vector<PathStep> &path, vector<PathStep> &smoothedPath);
vector<PathStep> reversePath(vector<PathStep> &path);

//PID
double prevError_1 = 0;
double totalError_1 = 0;

double prevError_2 = 0;
double totalError_2 = 0;

double prevError_3 = 0;
double totalError_3 = 0;

double prevError_4 = 0;
double totalError_4 = 0;

const double desiredstate_1 = (double) 0;
const double kp_1 = 7;
const double kd_1 = 5;
const double ki_1 = 0.01;

const double desiredstate_2 = (double) 665;
const double kp_2 = 1;
const double kd_2 = 0.05;
const double ki_2 = 0.01;

double desiredstate_3 = (double) 85;
const double kp_3 = 3;
const double kd_3 = 2;
const double ki_3 = 0.01;

double desiredstate_4 = (double) -85;  // For right turns
const double kp_4 = 3;
const double kd_4 = 2;
const double ki_4 = 0.01;

// Motor and Encoder Pins
const int motor1Pin1 = 2;     
const int motor1Pin2 = 4;     
const int enc1A = 32;         
const int enc1B = 33;         
const int speedControl1 = 13; 

const int motor2Pin1 = 16;    
const int motor2Pin2 = 14;    
const int enc2A = 27;         
const int enc2B = 26;         
const int speedControl2 = 12; 

// Encoder counters
volatile long enc1Count = 0;
volatile long enc2Count = 0;
float yawOffset = 0.0;

// MPU6050
VL53L0X sensor[NUM_SENSORS];
MPU6050 mpu6050(Wire);
float targetYaw = 0;  

// Distance smoothing buffers
uint16_t distanceBuffer[NUM_SENSORS][FILTER_SIZE];
uint8_t bufferIndex[NUM_SENSORS] = {0};

// Kalman filter
class KalmanAngle {
public:
  KalmanAngle() {
    Q_angle = 0.001f; Q_bias = 0.003f; R_measure = 0.03f;
    angle = 0.0f; bias = 0.0f;
    P[0][0] = P[0][1] = P[1][0] = P[1][1] = 0.0f;
  }
  float getAngle(float newAngle, float newRate, float dt) {
    float rate = newRate - bias;
    angle += dt * rate;
    P[0][0] += dt * (dt*P[1][1] - P[0][1] - P[1][0] + Q_angle);
    P[0][1] -= dt * P[1][1]; P[1][0] -= dt * P[1][1]; P[1][1] += Q_bias * dt;
    float S = P[0][0] + R_measure;
    float K0 = P[0][0] / S, K1 = P[1][0] / S;
    float y = newAngle - angle;
    angle += K0 * y; bias += K1 * y;
    float P00 = P[0][0], P01 = P[0][1];
    P[0][0] -= K0 * P00; P[0][1] -= K0 * P01;
    P[1][0] -= K1 * P00; P[1][1] -= K1 * P01;
    return angle;
  }
private:
  float Q_angle, Q_bias, R_measure;
  float angle, bias;
  float P[2][2];
};
KalmanAngle kalmanYaw;

// timing
unsigned long lastMicros = 0;
float lastMeasuredAngle = 0.0f;

// ---------- Encoder ISRs ----------
void IRAM_ATTR encoder1ISR() { if (digitalRead(enc1B)) enc1Count--; else enc1Count++; }
void IRAM_ATTR encoder2ISR() { if (digitalRead(enc2B)) enc2Count++; else enc2Count++; }

// ---------- TCA ----------
void tcaSelect(uint8_t bus) {
  Wire.beginTransmission(TCA_ADDR);
  Wire.write(1 << bus);
  Wire.endTransmission();
}

// ========== SENSOR FUNCTIONS ==========
uint16_t getSmoothedDistance(uint8_t sensorIndex, uint16_t newValue) {
  distanceBuffer[sensorIndex][bufferIndex[sensorIndex]] = newValue;
  bufferIndex[sensorIndex] = (bufferIndex[sensorIndex] + 1) % FILTER_SIZE;

  uint32_t sum = 0;
  for (int i = 0; i < FILTER_SIZE; i++) {
    sum += distanceBuffer[sensorIndex][i];
  }
  return sum / FILTER_SIZE;
}

uint16_t readSingleSensor(uint8_t sensorIndex) {
    tcaSelect(sensorIndex + 2);
    uint16_t rawDistance = sensor[sensorIndex].readRangeContinuousMillimeters();

    if (sensor[sensorIndex].timeoutOccurred()) {
        return 8190; // Return high value for timeout
    }
    
    uint16_t smoothed = getSmoothedDistance(sensorIndex, rawDistance);
    
    // Filter out obviously wrong readings
    if (smoothed > 2000 || smoothed < 10) {
        return 8190; // Return high value for invalid readings
    }
    
    return smoothed;
}

// ========== IMPROVED WALL DETECTION ==========
bool wall_Front() {
  const int NUM_READINGS = 7;
  const uint16_t WALL_TOO_CLOSE = 20;
  const uint16_t WALL_TOO_FAR = 200;
  
  int wallDetectedCount = 0;
  
  for (int i = 0; i < NUM_READINGS; i++) {
    uint16_t distance = readSingleSensor(2);
    
    if (distance > WALL_TOO_CLOSE && distance < WALL_TOO_FAR) {
      wallDetectedCount++;
    }
    
    if (i < NUM_READINGS - 1) delay(2);
  }
  
  bool wallDetected = (wallDetectedCount >= 5);
  //digitalWrite(frontled, wallDetected ? HIGH : LOW);
  
  return wallDetected;
}

bool wall_left() {
  const int NUM_READINGS = 3;
  const uint16_t WALL_TOO_CLOSE = 10;
  const uint16_t WALL_TOO_FAR = 160;
  
  int wallDetectedCount = 0;
  
  for (int i = 0; i < NUM_READINGS; i++) {
    uint16_t distance = readSingleSensor(0);
    
    if (distance > WALL_TOO_CLOSE && distance < WALL_TOO_FAR) {
      wallDetectedCount++;
    }
    
    if (i < NUM_READINGS - 1) delay(2);
  }
  
  bool wallDetected = (wallDetectedCount >= 2);
  //digitalWrite(leftled, wallDetected ? HIGH : LOW);
  
  return wallDetected;
}

bool Wall_right() {
  const int NUM_READINGS = 3;
  const uint16_t WALL_TOO_CLOSE = 10;
  const uint16_t WALL_TOO_FAR = 160;
  
  int wallDetectedCount = 0;
  
  for (int i = 0; i < NUM_READINGS; i++) {
    uint16_t distance = readSingleSensor(1);
    
    if (distance > WALL_TOO_CLOSE && distance < WALL_TOO_FAR) {
      wallDetectedCount++;
    }
    
    if (i < NUM_READINGS - 1) delay(2);
  }
  
  bool wallDetected = (wallDetectedCount >= 2);
  //digitalWrite(rightled, wallDetected ? HIGH : LOW);
  
  return wallDetected;
}

// ---------- MPU yaw ----------
float getFilteredYaw() {
  tcaSelect(5);
  mpu6050.update();
  unsigned long now = micros();
  float dt = (now - lastMicros) / 1000000.0f;
  if (dt <= 0) dt = 0.001f;
  float measuredAngleZ = mpu6050.getAngleZ();
  float gyroRateZ = (measuredAngleZ - lastMeasuredAngle) / dt;
  float filteredYaw = kalmanYaw.getAngle(measuredAngleZ, gyroRateZ, dt);
  lastMicros = now;
  lastMeasuredAngle = measuredAngleZ;
  return filteredYaw;
}

double pid_algo(double currentreading, double& prevError, double& totalError,const double desiredstate, double kp ,double kd , double ki){
  double error = desiredstate - currentreading;

  //pid
  double Pterm = error*kp;
  double Dterm = (error-prevError)*kd;
 
  double pidValue = Pterm + Dterm;

  prevError =  error;
  pidValue = constrain(pidValue,-100,100);
  
  return pidValue;
}

// ---------- Motor ----------
void moveMotors(int leftSpeed, int rightSpeed) {
  if (leftSpeed >= 0) {
    digitalWrite(motor1Pin1, LOW); digitalWrite(motor1Pin2, HIGH);
    analogWrite(speedControl1, leftSpeed);
  } else {
    digitalWrite(motor1Pin1, HIGH); digitalWrite(motor1Pin2, LOW);
    analogWrite(speedControl1, -leftSpeed);
  }
  if (rightSpeed >= 0) {
    digitalWrite(motor2Pin1, HIGH); digitalWrite(motor2Pin2, LOW);
    analogWrite(speedControl2, rightSpeed);
  } else {
    digitalWrite(motor2Pin1, LOW); digitalWrite(motor2Pin2, HIGH);
    analogWrite(speedControl2, -rightSpeed);
  }
}

void stopMotors_left90() {
  digitalWrite(motor2Pin1, LOW);
  digitalWrite(motor2Pin2, HIGH);
  analogWrite(speedControl2, 160);

  digitalWrite(motor1Pin1, LOW);
  digitalWrite(motor1Pin2, HIGH);
  analogWrite(speedControl1, 160);   
  
  delay(20);

  digitalWrite(motor1Pin1, LOW);
  digitalWrite(motor1Pin2, LOW);
  analogWrite(speedControl1, 0);
  
  digitalWrite(motor2Pin1, LOW);
  digitalWrite(motor2Pin2, LOW);
  analogWrite(speedControl2, 0);

  delay(20);
  digitalWrite(motor2Pin1, LOW);
  digitalWrite(motor2Pin2, HIGH);
  analogWrite(speedControl2, 160);

  digitalWrite(motor1Pin1, LOW);
  digitalWrite(motor1Pin2, HIGH);
  analogWrite(speedControl1, 160);   
  
  delay(20);

  digitalWrite(motor1Pin1, LOW);
  digitalWrite(motor1Pin2, LOW);
  analogWrite(speedControl1, 0);
  
  digitalWrite(motor2Pin1, LOW);
  digitalWrite(motor2Pin2, LOW);
  analogWrite(speedControl2, 0);
}

void stopMotors_right90() {
  digitalWrite(motor1Pin1, HIGH);
  digitalWrite(motor1Pin2, LOW);
  analogWrite(speedControl1, 170);
  
  digitalWrite(motor2Pin1, HIGH);
  digitalWrite(motor2Pin2, LOW);
  analogWrite(speedControl2, 170);
  
  delay(20);

  digitalWrite(motor1Pin1, LOW);
  digitalWrite(motor1Pin2, LOW);
  analogWrite(speedControl1, 0);
  
  digitalWrite(motor2Pin1, LOW);
  digitalWrite(motor2Pin2, LOW);
  analogWrite(speedControl2, 0);
  delay(20);
  digitalWrite(motor1Pin1, HIGH);
  digitalWrite(motor1Pin2, LOW);
  analogWrite(speedControl1, 170);
  
  digitalWrite(motor2Pin1, HIGH);
  digitalWrite(motor2Pin2, LOW);
  analogWrite(speedControl2, 170);
  
  delay(20);

  digitalWrite(motor1Pin1, LOW);
  digitalWrite(motor1Pin2, LOW);
  analogWrite(speedControl1, 0);
  
  digitalWrite(motor2Pin1, LOW);
  digitalWrite(motor2Pin2, LOW);
  analogWrite(speedControl2, 0);
}

void stopMotors(bool brake = false) {
  if (brake) {
    moveMotors(-90, -70);
    delay(20);
  } else {
    moveMotors(-170, -150);
    delay(20);
    moveMotors(0, 0);
    delay(20);
    moveMotors(-170, -150);
    delay(20);
  }
  moveMotors(0, 0);
}

// ---------- PID helpers ----------
float integralError = 0;
float lastError = 0;
float integralError_1 = 0; float lastError_1 = 0;

void resetYaw() {
    yawOffset = kalmanYaw.getAngle(lastMeasuredAngle, 0, 0);
}



float pidYawControl(float targetYaw, float currentYaw) {
  float Kp = 3.0;
  float Ki = 0.01;
  float Kd = 1.8;

  float error = normalizeAngle(targetYaw - currentYaw);
  integralError += error;
  float derivative = error - lastError;
  float correction = Kp*error + Ki*integralError + Kd*derivative;
  lastError = error;
  return correction;
}

float pidWallControl(uint16_t wall_d,bool right_s = true) {
  float Kp = 0.6; //0.5
  float Ki = 0.005; //0.01
  float Kd = 0.15; //0.1
  float error;
  if (right_s){
    error = 65 - wall_d;
  }
  else{
    error = wall_d - 65;
  }

  
  integralError_1 += error;
  float derivative = error - lastError_1;
  float correction = Kp*error + Ki*integralError_1 + Kd*derivative;
  lastError_1 = error;
  return correction;
}

// ---------- TURN FUNCTIONS ----------
void turnLeft90() {
  tcaSelect(5);
  delay(25);
  mpu6050.calcGyroOffsets(false);
  delay(10);
  
  prevError_3 = 0;
  totalError_3 = 0;
  
  Serial.println("Starting left 90 turn (HYBRID)");
  
  // Update absolute direction
  absoluteDirection = (absoluteDirection + 3) % 4;
  
  // Calculate target as: current yaw + 90 degrees
  float startYaw = getFilteredYaw();
  float relativeTarget = startYaw + 180.0;
  
  // But also calculate what the cardinal angle SHOULD be
  cardinalTargetYaw = absoluteDirection * 90.0;
  
  Serial.print("Starting from: ");
  Serial.print(startYaw);
  Serial.print(" | Relative target: ");
  Serial.print(relativeTarget);
  Serial.print(" | Cardinal target: ");
  Serial.println(cardinalTargetYaw);
  
  bool brakingStarted = false;
  unsigned long turnStartTime = millis();
  
  while(millis() - turnStartTime < 3000) {
    float present_angle = getFilteredYaw();
    
    // Use relative target for smooth turning
    float angle_error = relativeTarget - present_angle;
while (angle_error > 540) angle_error -= 360;  // Instead of > 180
   while (angle_error < -180) angle_error += 360;
    
    double pid_val_3 = pid_algo(present_angle, prevError_3, totalError_3, relativeTarget, kp_3, kd_3, ki_3);
    
    double m1_speed, m2_speed;
    
    if (brakingStarted) {
      m1_speed = 120 - abs(pid_val_3) * 0.7;
      m2_speed = 150 - abs(pid_val_3) * 0.7;
    } else {
      m1_speed = 155 - (100 - abs(pid_val_3));
      m2_speed = 155 - (100 - abs(pid_val_3));
    }

    m1_speed = constrain(m1_speed, 80, 155);
    m2_speed = constrain(m2_speed, 80, 155);

    digitalWrite(motor1Pin1, HIGH);
    digitalWrite(motor1Pin2, LOW);
    analogWrite(speedControl1, m1_speed);

    digitalWrite(motor2Pin1, HIGH);
    digitalWrite(motor2Pin2, LOW);
    analogWrite(speedControl2, m2_speed);

    if (!brakingStarted && abs(angle_error) < 20) {
      brakingStarted = true;
    }

    if (abs(angle_error) <= 3) {
      stopMotors_left90();
      
      // CORRECTION PHASE: Snap to cardinal angle
      delay(100);
      float finalAngle = getFilteredYaw();
      float cardinalError = cardinalTargetYaw - finalAngle;
      while (cardinalError > 180) cardinalError -= 360;
      while (cardinalError <= -180) cardinalError += 360;
      
      Serial.print("Turn done at: ");
      Serial.print(finalAngle);
      Serial.print(" | Error from cardinal: ");
      Serial.println(cardinalError);
      
      // Small correction if needed (within ±10 degrees)
      if (abs(cardinalError) > 2 && abs(cardinalError) < 10) {
        Serial.println("Applying cardinal correction...");
        unsigned long correctionStart = millis();
        while (millis() - correctionStart < 500 && abs(cardinalError) > 1.5) {
          finalAngle = getFilteredYaw();
          cardinalError = cardinalTargetYaw - finalAngle;
          while (cardinalError > 180) cardinalError -= 360;
          while (cardinalError <= -180) cardinalError += 360;
          
          int corrSpeed = constrain(abs(cardinalError) * 15, 60, 100);
          
          if (cardinalError > 0) {
            // Need to turn more left
            digitalWrite(motor1Pin1, HIGH);
            digitalWrite(motor1Pin2, LOW);
            analogWrite(speedControl1, corrSpeed);
            digitalWrite(motor2Pin1, HIGH);
            digitalWrite(motor2Pin2, LOW);
            analogWrite(speedControl2, corrSpeed);
          } else {
            // Need to turn back right
            digitalWrite(motor1Pin1, LOW);
            digitalWrite(motor1Pin2, HIGH);
            analogWrite(speedControl1, corrSpeed);
            digitalWrite(motor2Pin1, LOW);
            digitalWrite(motor2Pin2, HIGH);
            analogWrite(speedControl2, corrSpeed);
          }
          delay(10);
        }
        stopMotors_left90();
        Serial.print("Correction complete. Final: ");
        Serial.println(getFilteredYaw());
      }
      
      enc1Count = 0;
      enc2Count = 0;
      prevError_2 = 0;
      totalError_2 = 0;
      prevError_3 = 0;
      totalError_3 = 0;
      delay(50);
      break;
    }
    
    delay(10);
  }
}

void turnRight90() {
  tcaSelect(5);
  delay(25);
  mpu6050.calcGyroOffsets(false);
  delay(10);
  
  prevError_4 = 0;
  totalError_4 = 0;
  
  Serial.println("Starting right 90 turn (HYBRID)");
  
  absoluteDirection = (absoluteDirection + 1) % 4;
  
  float startYaw = getFilteredYaw();
  float relativeTarget = startYaw - 180.0;
  cardinalTargetYaw = absoluteDirection * 90.0;
  
  Serial.print("Starting from: ");
  Serial.print(startYaw);
  Serial.print(" | Relative target: ");
  Serial.print(relativeTarget);
  Serial.print(" | Cardinal target: ");
  Serial.println(cardinalTargetYaw);
  
  bool brakingStarted = false;
  unsigned long turnStartTime = millis();
  
  while(millis() - turnStartTime < 3000) {
    float present_angle = getFilteredYaw();
    
    float angle_error = relativeTarget - present_angle;
    while (angle_error > 540) angle_error -= 360;  // Instead of > 180
   while (angle_error < -180) angle_error += 360;
    
    double pid_val_4 = pid_algo(present_angle, prevError_4, totalError_4, relativeTarget, kp_4, kd_4, ki_4);
    
    double m1_speed, m2_speed;
    
    if (brakingStarted) {
      m1_speed = 120 - abs(pid_val_4) * 0.7;
      m2_speed = 150 - abs(pid_val_4) * 0.7;
    } else {
      m1_speed = 155 - (100 - abs(pid_val_4));
      m2_speed = 155 - (100 - abs(pid_val_4));
    }

    m1_speed = constrain(m1_speed, 80, 155);
    m2_speed = constrain(m2_speed, 80, 155);

    digitalWrite(motor1Pin1, LOW);
    digitalWrite(motor1Pin2, HIGH);
    analogWrite(speedControl1, m1_speed);

    digitalWrite(motor2Pin1, LOW);
    digitalWrite(motor2Pin2, HIGH);
    analogWrite(speedControl2, m2_speed);

    if (!brakingStarted && abs(angle_error) < 20) {
      brakingStarted = true;
    }

    if (abs(angle_error) <= 3) {
      stopMotors_right90();
      
      // CORRECTION PHASE
      delay(100);
      float finalAngle = getFilteredYaw();
      float cardinalError = cardinalTargetYaw - finalAngle;
      while (cardinalError > 180) cardinalError -= 360;
      while (cardinalError <= -180) cardinalError += 360;
      
      Serial.print("Turn done at: ");
      Serial.print(finalAngle);
      Serial.print(" | Error from cardinal: ");
      Serial.println(cardinalError);
      
      if (abs(cardinalError) > 2 && abs(cardinalError) < 10) {
        Serial.println("Applying cardinal correction...");
        unsigned long correctionStart = millis();
        while (millis() - correctionStart < 500 && abs(cardinalError) > 1.5) {
          finalAngle = getFilteredYaw();
          cardinalError = cardinalTargetYaw - finalAngle;
          while (cardinalError > 180) cardinalError -= 360;
          while (cardinalError <= -180) cardinalError += 360;
          
          int corrSpeed = constrain(abs(cardinalError) * 15, 60, 100);
          
          if (cardinalError > 0) {
            digitalWrite(motor1Pin1, HIGH);
            digitalWrite(motor1Pin2, LOW);
            analogWrite(speedControl1, corrSpeed);
            digitalWrite(motor2Pin1, HIGH);
            digitalWrite(motor2Pin2, LOW);
            analogWrite(speedControl2, corrSpeed);
          } else {
            digitalWrite(motor1Pin1, LOW);
            digitalWrite(motor1Pin2, HIGH);
            analogWrite(speedControl1, corrSpeed);
            digitalWrite(motor2Pin1, LOW);
            digitalWrite(motor2Pin2, HIGH);
            analogWrite(speedControl2, corrSpeed);
          }
          delay(10);
        }
        stopMotors_right90();
        Serial.print("Correction complete. Final: ");
        Serial.println(getFilteredYaw());
      }
      
      enc1Count = 0;
      enc2Count = 0;
      prevError_2 = 0;
      totalError_2 = 0;
      prevError_4 = 0;
      totalError_4 = 0;
      delay(50);
      break;
    }
    
    delay(10);
  }
}

void turn180() {
  tcaSelect(5);
  delay(25);
  mpu6050.calcGyroOffsets(false);
  delay(10);
  
  prevError_3 = 0;
  totalError_3 = 0;
  
  Serial.println("Starting 180 turn (HYBRID)");
  
  absoluteDirection = (absoluteDirection + 2) % 4;
  
  float startYaw = getFilteredYaw();
  float relativeTarget = startYaw + 360.0;  // Your robot needs double angle
  cardinalTargetYaw = absoluteDirection * 90.0;
  
  Serial.print("Starting from: ");
  Serial.print(startYaw);
  Serial.print(" | Relative target: ");
  Serial.print(relativeTarget);
  Serial.print(" | Cardinal target: ");
  Serial.println(cardinalTargetYaw);
  
  bool brakingStarted = false;
  unsigned long turnStartTime = millis();
  
  while(millis() - turnStartTime < 4000) {
    float present_angle = getFilteredYaw();
    
    // CHANGED: Use wider normalization range for 180° turn
    float angle_error = relativeTarget - present_angle;
    // Don't normalize to ±180 range - keep full error for 180° turn
    // Only normalize if error is way off
while (angle_error > 540) angle_error -= 360;  // Instead of > 180
   while (angle_error < -180) angle_error += 360;
    
    double pid_val_3 = pid_algo(present_angle, prevError_3, totalError_3, relativeTarget, kp_3, kd_3, ki_3);
    
    double m1_speed, m2_speed;
    
    if (brakingStarted) {
      m1_speed = 100 - abs(pid_val_3) * 0.6;
      m2_speed = 130 - abs(pid_val_3) * 0.6;
    } else {
      m1_speed = 140 - (100 - abs(pid_val_3));
      m2_speed = 165 - (100 - abs(pid_val_3));
    }

    m1_speed = constrain(m1_speed, 60, 140);
    m2_speed = constrain(m2_speed, 80, 165);

    digitalWrite(motor1Pin1, HIGH);
    digitalWrite(motor1Pin2, LOW);
    analogWrite(speedControl1, m1_speed);

    digitalWrite(motor2Pin1, HIGH);
    digitalWrite(motor2Pin2, LOW);
    analogWrite(speedControl2, m2_speed);

    if (!brakingStarted && abs(angle_error) < 80) {  // Changed from 40 to 80
      brakingStarted = true;
    }

    if (abs(angle_error) <= 8) {  // Changed from 4 to 8 for larger tolerance
      stopMotors_left90();
      
      // CORRECTION PHASE
      delay(100);
      float finalAngle = getFilteredYaw();
      float cardinalError = cardinalTargetYaw - finalAngle;
      while (cardinalError > 180) cardinalError -= 360;
      while (cardinalError <= -180) cardinalError += 360;
      
      Serial.print("Turn done at: ");
      Serial.print(finalAngle);
      Serial.print(" | Error from cardinal: ");
      Serial.println(cardinalError);
      
      if (abs(cardinalError) > 3 && abs(cardinalError) < 15) {
        Serial.println("Applying cardinal correction...");
        unsigned long correctionStart = millis();
        while (millis() - correctionStart < 700 && abs(cardinalError) > 2) {
          finalAngle = getFilteredYaw();
          cardinalError = cardinalTargetYaw - finalAngle;
          while (cardinalError > 180) cardinalError -= 360;
          while (cardinalError <= -180) cardinalError += 360;
          
          int corrSpeed = constrain(abs(cardinalError) * 12, 50, 90);
          
          if (cardinalError > 0) {
            digitalWrite(motor1Pin1, HIGH);
            digitalWrite(motor1Pin2, LOW);
            analogWrite(speedControl1, corrSpeed);
            digitalWrite(motor2Pin1, HIGH);
            digitalWrite(motor2Pin2, LOW);
            analogWrite(speedControl2, corrSpeed);
          } else {
            digitalWrite(motor1Pin1, LOW);
            digitalWrite(motor1Pin2, HIGH);
            analogWrite(speedControl1, corrSpeed);
            digitalWrite(motor2Pin1, LOW);
            digitalWrite(motor2Pin2, HIGH);
            analogWrite(speedControl2, corrSpeed);
          }
          delay(10);
        }
        stopMotors_left90();
        Serial.print("Correction complete. Final: ");
        Serial.println(getFilteredYaw());
      }
      
      enc1Count = 0;
      enc2Count = 0;
      prevError_2 = 0;
      totalError_2 = 0;
      prevError_3 = 0;
      totalError_3 = 0;
      delay(50);
      break;
    }
    
    delay(10);
  }
}
void initializeAbsoluteDirection() {
  // Call this in setup() after gyro calibration
  // Assumes robot starts facing North (direction index 1)
  absoluteDirection = 1;  // 0=West, 1=North, 2=East, 3=South
  cardinalTargetYaw = 90.0;
  // Optional: Reset gyro to 90 degrees (North)
  // tcaSelect(5);
  // mpu6050.update();
  // float currentYaw = getFilteredYaw();
  // Serial.print("Initial yaw reading: ");
  // Serial.println(currentYaw);
  // Serial.println("Robot initialized facing NORTH (90°)");
}

// IMPROVED: Better angle normalization
float normalizeAngle(float angle) {
  while (angle > 180) angle -= 360;
  while (angle <= -180) angle += 360;  // Changed < to <=
  return angle;
}

void correction(){
  uint16_t distance = readSingleSensor(2) ;
  while (distance >= 50) {
    distance = readSingleSensor(2);
    float currentYaw = getFilteredYaw();
    float correction = pidYawControl(targetYaw, currentYaw);

    int baseSpeed1 = 110;
    int baseSpeed2 = 120;

    int leftSpeed  = constrain(baseSpeed1 - correction, 120, 255);
    int rightSpeed = constrain(baseSpeed2 + correction, 120, 255);

    moveMotors(leftSpeed, rightSpeed);
  }
  if (distance < 35) {
    // Too close - need to reverse
    int reverseAmount = distance;
    Serial.print("Too close! Reversing ");
    Serial.print(reverseAmount);
    Serial.println("mm");
    reverseDistance(reverseAmount);
    
  }
  stopMotors(false);
}

void reverseDistance(long distanceMM) {
  Serial.println("Reversing to correct distance...");
  
  long targetTicks = distanceMM;
  enc1Count = 0; 
  enc2Count = 0;
  targetYaw = getFilteredYaw();
  integralError = 0; 
  lastError = 0;
  uint16_t distance = readSingleSensor(2) ;

  while ( distance < targetTicks) {
    distance = readSingleSensor(2) ;
    float currentYaw = getFilteredYaw();
    float correction = pidYawControl(targetYaw, currentYaw);

    int baseSpeed1 = -150;  // Negative for reverse //90
    int baseSpeed2 = -130; //100

    int leftSpeed  = constrain(baseSpeed1 + correction, -250, -50); //-150
    int rightSpeed = constrain(baseSpeed2 - correction, -250, -50);// -150

    moveMotors(leftSpeed, rightSpeed);
    delay(20);
  }
  
  
  delay(100);
}

// ---------- DRIVING FUNCTIONS ----------
void driveStraightDistance(long distanceMM) {
  long targetTicks = distanceMM;
  
  enc1Count = 0; enc2Count = 0;
  targetYaw = getFilteredYaw();
  integralError = 0; lastError = 0;
  integralError_1 = 0; lastError_1 = 0;

  uint16_t wallDistance_R;
  uint16_t wallDistance_L;

  uint16_t pid_wallDistance;

  static bool left_s = false;
  static bool right_s = false;
  static bool last_was_left = false;  // Memory of which wall we were following
  static bool last_was_right = false;
  
  bool junctionDetected = false;
  unsigned long junctionStartTime = 0;
  Serial.println("Start driving. TargetYaw=" + String(targetYaw));

  while ( (abs(enc1Count) + abs(enc2Count)) / 2 < targetTicks ) {
    wallDistance_R = readSingleSensor(1);
    wallDistance_L = readSingleSensor(0);

// Check for four-way junction (both walls disappear)
    if (wallDistance_R > 160 && wallDistance_L > 160) {
      if (!junctionDetected) {
        Serial.println("JUNCTION DETECTED - Gyro-only mode");
        junctionDetected = true;
        junctionStartTime = millis();
        // Save which wall we were following before junction
        last_was_left = left_s;
        last_was_right = right_s;
      }
    }
    
    // Stay in gyro-only mode for 400ms after junction detection
    if (junctionDetected && (millis() - junctionStartTime < 400)) {
      // Pure gyro control, ignore walls completely
      float currentYaw = getFilteredYaw();
      float correction = pidYawControl(targetYaw, currentYaw);
      
      int baseSpeed1 = 91;
      int baseSpeed2 = 120;
      
      int leftSpeed  = constrain(baseSpeed1 - correction, 70, 150);
      int rightSpeed = constrain(baseSpeed2 + correction, 70, 170);
      
      moveMotors(leftSpeed, rightSpeed);
      delay(5);
      continue;
    } else if (junctionDetected && (millis() - junctionStartTime >= 400)) {
      // Exit junction mode
      junctionDetected = false;
      Serial.println("Exiting junction - resuming wall following");
    }

    // Wall-following logic with memory persistence
    if (wallDistance_R < 160 && wallDistance_L > 160) {
      // Only right wall available
      left_s = false;
      right_s = true;
    }
    else if (wallDistance_L < 160 && wallDistance_R > 160) {
      // Only left wall available
      left_s = true;
      right_s = false;
    }
    else if (wallDistance_R < 160 && wallDistance_L < 160) {
      // BOTH walls available - use memory to decide which to follow
      if (last_was_left) {
        // Continue following left wall
        left_s = true;
        right_s = false;
        Serial.println("Both walls detected - continuing LEFT (memory)");
      } else if (last_was_right) {
        // Continue following right wall
        left_s = false;
        right_s = true;
        Serial.println("Both walls detected - continuing RIGHT (memory)");
      } else {
        // No previous preference, default to left
        left_s = true;
        right_s = false;
        Serial.println("Both walls detected - defaulting to LEFT");
      }
    }

    // Update memory for next iteration
    if (left_s && !right_s) {
      last_was_left = true;
      last_was_right = false;
    } else if (right_s && !left_s) {
      last_was_right = true;
      last_was_left = false;
    }

    if(left_s){
      pid_wallDistance = wallDistance_L;
    }
    if(right_s){
      pid_wallDistance = wallDistance_R;
    }
    
    float yawOffset = pidWallControl(pid_wallDistance,right_s);
    Serial.print("yawOffset ||");
    Serial.println(yawOffset);
    float currentYaw = getFilteredYaw();
    float correction = pidYawControl(targetYaw + yawOffset, currentYaw);

    int baseSpeed1 = 110; //110 //140 //170
    int baseSpeed2 = 120; //120 //150 //180

    int leftSpeed  = constrain(baseSpeed1 - correction, 70, 150); //150 //200 //230
    int rightSpeed = constrain(baseSpeed2 + correction, 70, 150); //150 //200 //230

    moveMotors(leftSpeed, rightSpeed);
    delay(5); //20
  }
  stopMotors(false);

  if (wall_Front()) {
    // Take multiple readings and average
    int sensorReadings = 0;
    int validReadings = 0;
    int readingCount = 5; // Take 3 readings
    uint16_t reading;
    
    for (int i = 0; i < readingCount; i++) {
      reading = readSingleSensor(2);
      if (reading > 60 && reading < 180) { // Ignore zero or negative readings
        validReadings++;
      }
      delay(10);
    }

    
    if (validReadings > 3) {
      
      correction();
    }
  }
  
}

wall_maze maze_data={};
const int dx[] = {-1,0,1,0};
const int dy[] = {0,1,0,-1};

void setup() {
  Serial.begin(115200);
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(400000);

  pinMode(motor1Pin1, OUTPUT); pinMode(motor1Pin2, OUTPUT);
  pinMode(speedControl1, OUTPUT); pinMode(motor2Pin1, OUTPUT);
  pinMode(motor2Pin2, OUTPUT); pinMode(speedControl2, OUTPUT);

  pinMode(enc1A, INPUT_PULLUP); pinMode(enc1B, INPUT_PULLUP);
  pinMode(enc2A, INPUT_PULLUP); pinMode(enc2B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(enc1A), encoder1ISR, RISING);
  attachInterrupt(digitalPinToInterrupt(enc2A), encoder2ISR, RISING);

  pinMode(rightled, OUTPUT);
  pinMode(leftled, OUTPUT);
  pinMode(frontled, OUTPUT);

  pinMode(BUTTON_PIN, INPUT_PULLUP);
  
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    tcaSelect(i + 2);
    delay(100);
    sensor[i].setTimeout(50);
    sensor[i].setMeasurementTimingBudget(20000);
    if (sensor[i].init()) {
      sensor[i].startContinuous();
      delay(50);
    }
  }

  tcaSelect(5);
  delay(200);

  Wire.beginTransmission(0x68);
  Wire.write(0x1B);
  Wire.write(0x00);
  Wire.endTransmission();
  delay(100);

  mpu6050.begin();
  delay(100);
  Serial.println("Calibrating gyro - keep robot still!");
  mpu6050.calcGyroOffsets(true);
  delay(500);
  initializeAbsoluteDirection();
  EEPROM.begin(EEPROM_SIZE);
  
  if (!loadMazeFromEEPROM(maze_data)) {
    Serial.println("No saved maze found, initializing empty maze.");
    initializeMaze(maze_data);
  } else {
    Serial.println("Maze loaded from EEPROM.");
  }

  if (loadPathFromEEPROM(optimizedPath)) {
    Serial.println("Optimized path loaded from EEPROM.");
    Serial.print("Path length: ");
    Serial.println(optimizedPath.size());
    currentMode = SPEED_RUN;
    Serial.println("=== SPEED RUN MODE ===");
  } else {
    Serial.println("No saved path found.");
    currentMode = SEARCH_RUN;
    Serial.println("=== SEARCH RUN MODE ===");
  }
  
  Serial.println("=== MAZE SOLVER READY ===");
  Serial.println("Press button once for Search Run, twice quickly for Speed Run");
  delay(3000);
}

void initializeMaze(wall_maze &maze) {
  for(int i=0; i<12; i++){
    for(int j=0; j<6; j++){
      for(int k=0; k<4; k++){
        maze.cells[i][j].walls[k] = false;
      }
    }
  }
}

void saveMazeToEEPROM(wall_maze &maze) {
  int addr = 0;
  for(int i=0;i<12;i++){
    for(int j=0;j<6;j++){
      uint8_t b = 0;
      for(int k=0;k<4;k++){
        b |= (maze.cells[i][j].walls[k] << k);
      }
      EEPROM.write(addr++, b);
    }
  }
  EEPROM.commit();
  Serial.println("Maze saved to EEPROM.");
}

bool loadMazeFromEEPROM(wall_maze &maze) {
  int addr = 0;
  bool empty = true;
  for(int i=0;i<12;i++){
    for(int j=0;j<6;j++){
      uint8_t b = EEPROM.read(addr++);
      for(int k=0;k<4;k++){
        maze.cells[i][j].walls[k] = (b >> k) & 1;
      }
      if(b != 0) empty = false;
    }
  }
  return !empty;
}

void savePathToEEPROM(vector<PathStep> &path) {
  int addr = PATH_EEPROM_START;
  
  uint16_t pathLen = path.size();
  EEPROM.write(addr++, pathLen & 0xFF);
  EEPROM.write(addr++, (pathLen >> 8) & 0xFF);
  
  Serial.println("=== SAVING PATH TO EEPROM ===");
  for (int i = 0; i < pathLen && i < 100; i++) {
    Serial.print("Step ");
    Serial.print(i);
    Serial.print(": (");
    Serial.print(path[i].x);
    Serial.print(",");
    Serial.print(path[i].y);
    Serial.println(")");
  }
  
  for (int i = 0; i < pathLen && i < 150; i++) {
    EEPROM.write(addr++, path[i].x);
    EEPROM.write(addr++, path[i].y);
  }
  
  EEPROM.commit();
  Serial.println("Path saved to EEPROM.");
  Serial.print("Path length: ");
  Serial.println(pathLen);
}

bool loadPathFromEEPROM(vector<PathStep> &path) {
  int addr = PATH_EEPROM_START;
  
  uint16_t pathLen = EEPROM.read(addr++);
  pathLen |= (EEPROM.read(addr++) << 8);
  
  if (pathLen == 0 || pathLen > 150) {
    return false;
  }
  
  path.clear();
  
  for (int i = 0; i < pathLen; i++) {
    PathStep step;
    step.x = EEPROM.read(addr++);
    step.y = EEPROM.read(addr++);
    
    if (step.x >= 12 || step.y >= 6) {
      return false;
    }
    
    path.push_back(step);
  }
  
  return true;
}

void resetMazeEEPROM() {
  for (int i = 0; i < EEPROM_SIZE; i++) {
    EEPROM.write(i, 0x00);
  }
  EEPROM.commit();
  Serial.println("All EEPROM data reset successfully.");
}

vector<vector<int>> init_arr(){
    return vector<vector<int>> (12, vector<int>(6,-1));
}

vector<vector<int>> floodfill(wall_maze maze, vector<pair<int,int>> end_cords){
    vector<vector<int>> arr = init_arr();
    queue<pair<int,int>> queue;
    int value = 0;

    for (pair<int,int> p: end_cords){
        arr[p.first][p.second] = value;
        queue.push(p);
    }

    while (!queue.empty()){
        pair<int,int> cord = queue.front();
        queue.pop();

        for (int i=0; i<4; i++){
            int x = cord.first+dx[i];
            int y = cord.second+dy[i];
            if (x>=0 && x<12 && y>=0 && y<6
                && !maze.cells[cord.first][cord.second].walls[i] 
                && !maze.cells[x][y].walls[(i+2)%4] 
                && arr[x][y]==-1){
                
                arr[x][y] = arr[cord.first][cord.second]+1;
                pair<int,int> new_cord = {x,y};
                queue.push(new_cord);
            }
        }
    }
    return arr;
}

void optimizePath(vector<PathStep> &path) {
  if (path.size() < 3) return;
  
  Serial.println("=== OPTIMIZING PATH ===");
  Serial.print("Original path length: ");
  Serial.println(path.size());
  
  vector<PathStep> optimized;
  optimized.push_back(path[0]);  // Always keep first point
  
  for (int i = 1; i < path.size(); i++) {
    PathStep &last = optimized.back();
    PathStep &current = path[i];
    
    // Calculate direction from last kept point to current point
    int last_dx = current.x - last.x;
    int last_dy = current.y - last.y;
    
    // Normalize to get direction (-1, 0, or 1)
    int norm_last_dx = 0;
    int norm_last_dy = 0;
    if (last_dx != 0) norm_last_dx = last_dx / abs(last_dx);
    if (last_dy != 0) norm_last_dy = last_dy / abs(last_dy);
    
    bool shouldKeep = true;
    
    // Check if there's a next point to compare
    if (i < path.size() - 1) {
      PathStep &next = path[i + 1];
      
      // Calculate direction from current to next
      int next_dx = next.x - current.x;
      int next_dy = next.y - current.y;
      
      // Normalize next direction
      int norm_next_dx = 0;
      int norm_next_dy = 0;
      if (next_dx != 0) norm_next_dx = next_dx / abs(next_dx);
      if (next_dy != 0) norm_next_dy = next_dy / abs(next_dy);
      
      // If both directions are the same, we can skip this waypoint
      if (norm_last_dx == norm_next_dx && norm_last_dy == norm_next_dy) {
        shouldKeep = false;
      }
    }
    
    // Always keep the last point
    if (shouldKeep || i == path.size() - 1) {
      optimized.push_back(current);
    }
  }
  
  path = optimized;
  
  Serial.println("\nOptimized path:");
  for (int i = 0; i < path.size(); i++) {
    Serial.print("Step ");
    Serial.print(i);
    Serial.print(": (");
    Serial.print(path[i].x);
    Serial.print(",");
    Serial.print(path[i].y);
    Serial.print(")");
    
    if (i > 0) {
      int dx = path[i].x - path[i-1].x;
      int dy = path[i].y - path[i-1].y;
      int cells = max(abs(dx), abs(dy));
      
      String direction = "";
      if (dx < 0) direction = "West";
      else if (dx > 0) direction = "East";
      else if (dy < 0) direction = "South";
      else if (dy > 0) direction = "North";
      
      Serial.print(" → ");
      Serial.print(cells);
      Serial.print(" cells ");
      Serial.print(direction);
    }
    Serial.println();
  }
  
  Serial.print("\nPath optimized from ");
  Serial.print(path.size());
  Serial.print(" steps (original) to ");
  Serial.print(optimized.size());
  Serial.println(" waypoints");
}

vector<PathStep> reversePath(vector<PathStep> &path) {
  vector<PathStep> reversed;
  
  if (path.empty()) return reversed;
  
  Serial.println("=== REVERSING PATH ===");
  Serial.println("Original path (goal to start):");
  for (int i = 0; i < path.size(); i++) {
    Serial.print("Step ");
    Serial.print(i);
    Serial.print(": (");
    Serial.print(path[i].x);
    Serial.print(",");
    Serial.print(path[i].y);
    Serial.println(")");
  }
  
  for (int i = path.size() - 1; i >= 0; i--) {
    reversed.push_back(path[i]);
  }
  
  Serial.println("Reversed path (start to goal):");
  for (int i = 0; i < reversed.size(); i++) {
    Serial.print("Step ");
    Serial.print(i);
    Serial.print(": (");
    Serial.print(reversed[i].x);
    Serial.print(",");
    Serial.print(reversed[i].y);
    Serial.println(")");
  }
  
  return reversed;
}

void executeSpeedRun(vector<PathStep> &path, bool isForward) {
  if (isForward) {
    Serial.println("=== STARTING FORWARD SPEED RUN: {7,0} -> {3,4} ===");
    Serial.println("Using REVERSED optimal return path");
  } else {
    Serial.println("=== STARTING RETURN SPEED RUN: {3,4} -> {7,0} ===");
    Serial.println("Using saved optimal return path");
  }
  
  Serial.println("Ensure robot is at correct starting position");
  delay(2000);
  
  vector<PathStep> executionPath;
  if (isForward) {
    executionPath = reversePath(path);
  } else {
    executionPath = path;
  }
  
  if (executionPath.size() < 2) {
    Serial.println("Path too short!");
    return;
  }
  
  // Clean the path - remove duplicate consecutive positions (just in case)
  if (isForward){
    vector<PathStep> cleanedPath;
    cleanedPath.push_back(executionPath[0]);
    for (int idx = 1; idx < executionPath.size(); idx++) {
      if (executionPath[idx].x != cleanedPath.back().x || 
          executionPath[idx].y != cleanedPath.back().y) {
        cleanedPath.push_back(executionPath[idx]);
      }
    }
    executionPath = cleanedPath;
  }
  
  
  Serial.print("Starting at: (");
  Serial.print(executionPath[0].x);
  Serial.print(",");
  Serial.print(executionPath[0].y);
  Serial.println(")");
  
  int currentDir = 0;
  
  // Process each segment between waypoints
  for (int i = 0; i < executionPath.size() - 1; i++) {
    int dx = executionPath[i+1].x - executionPath[i].x;
    int dy = executionPath[i+1].y - executionPath[i].y;
    
    // Calculate number of cells in this segment
    int cellsToMove = max(abs(dx), abs(dy));
    
    // Normalize direction to -1, 0, or 1
    if (dx != 0) dx = dx / abs(dx);
    if (dy != 0) dy = dy / abs(dy);
    
    // Determine target direction
    int targetDir;
    if (dx == -1 && dy == 0) {
      targetDir = 0;  // West
    } else if (dx == 0 && dy == 1) {
      targetDir = 1;  // North
    } else if (dx == 1 && dy == 0) {
      targetDir = 2;  // East
    } else if (dx == 0 && dy == -1) {
      targetDir = 3;  // South
    } else {
      Serial.println("ERROR: Invalid movement direction!");
      continue;
    }
    
    // Calculate turn needed
    int turnDiff = (targetDir - currentDir + 4) % 4;
    
    // Execute turn if needed
    if (turnDiff != 0) {
      switch (turnDiff) {
        case 1:
          Serial.println("Speed Turn Right");
          turnRight90();
          break;
        case 2:
          Serial.println("Speed Turn 180");
          turn180();
          break;
        case 3:
          Serial.println("Speed Turn Left");
          turnLeft90();
          break;
      }
      currentDir = targetDir;
    }
    
    // Calculate distance and drive
    long totalDistance = cellsToMove * CELL_ENCODER_D;
    
    Serial.print("Speed Drive ");
    Serial.print(cellsToMove);
    Serial.print(" cells (");
    Serial.print(totalDistance);
    Serial.print("mm) from (");
    Serial.print(executionPath[i].x);
    Serial.print(",");
    Serial.print(executionPath[i].y);
    Serial.print(") to (");
    Serial.print(executionPath[i+1].x);
    Serial.print(",");
    Serial.print(executionPath[i+1].y);
    Serial.println(")");
    
    driveStraightDistance(totalDistance);
    
    delay(200);
  }
  
  stopMotors(true);
  if (isForward) {
    Serial.println("=== FORWARD SPEED RUN COMPLETE ===");
  } else {
    Serial.println("=== RETURN SPEED RUN COMPLETE ===");
  }
}

void solve(wall_maze &maze_data, pair<int,int> start_cod, vector<pair<int,int>> end_cords, bool &goalreached, pair<int,int> &current_pos, int &prev_direct, bool speedRun) {
    vector<vector<int>> arr = floodfill(maze_data,end_cords);
    vector<PathStep> pathSteps;
    
    PathStep startStep = {start_cod.first, start_cod.second};
    pathSteps.push_back(startStep);
    
    int x = start_cod.first;
    int y = start_cod.second;

    while (arr[x][y]!=0){
        pair<int,int> cord = {x,y};

        int min_value = arr[x][y];
        int min_x = x;
        int min_y = y;
        bool found = false;
        
        if (!speedRun) {
          if (Wall_right()){
            int dir = (prev_direct+1)%4;
            maze_data.cells[x][y].walls[dir] = true;
            int nx = x+dx[dir];
            int ny = y+dy[dir];
            if (nx>=0 && nx<12 && ny>=0 && ny<6){
              maze_data.cells[nx][ny].walls[(dir+2)%4] = true;
            }
          }

          if (wall_left()){
            int dir = (prev_direct+3)%4;
            maze_data.cells[x][y].walls[dir] = true;
            int nx = x+dx[dir];
            int ny = y+dy[dir];
            if (nx>=0 && nx<12 && ny>=0 && ny<6){
              maze_data.cells[nx][ny].walls[(dir+2)%4] = true;
            }
          }

          if (wall_Front()) {
            int dir = prev_direct;
            maze_data.cells[x][y].walls[dir] = true;
            int nx = x + dx[dir];
            int ny = y + dy[dir];
            if (nx >= 0 && nx < 12 && ny >= 0 && ny < 6) {
              maze_data.cells[nx][ny].walls[(dir + 2) % 4] = true;
            }
          }

          arr = floodfill(maze_data,end_cords);
        }
        
        for (int i=0; i<4; i++){
            int new_x = x+dx[i];
            int new_y = y+dy[i];

            if(new_x>=0 && new_x<12 && new_y>=0 && new_y<6
                && min_value>arr[new_x][new_y] 
                && !maze_data.cells[x][y].walls[i] 
                && !maze_data.cells[new_x][new_y].walls[(i+2)%4]){
                
                min_x = new_x;
                min_y = new_y;
                min_value = arr[new_x][new_y];
                found = true;
            }
        }

        if(found){
            move_direction({min_x,min_y},{x,y},prev_direct);
            PathStep step = {min_x, min_y};
            pathSteps.push_back(step);
            x=min_x;
            y=min_y;
        }else{
          break;
        }
    }

    PathStep goalStep = {x, y};
    pathSteps.push_back(goalStep);
    current_pos = {x,y};
    
    if (arr[x][y]==0){
      goalreached = true;
      
      if (!speedRun && current_pos.first == 7 && current_pos.second == 0) {
        Serial.println("=== SAVING OPTIMAL RETURN PATH ===");
        Serial.println("Optimizing path from goal {3,4} to start {7,0}...");
        optimizePath(pathSteps);
        optimizedPath = pathSteps;
        savePathToEEPROM(optimizedPath);
        Serial.println("This optimal path will be used for both directions in speed run!");
      }
    }
}

void move_direction(pair<int,int>ncord, pair<int,int>cord, int &prev_direct){
    int n_dx = ncord.first-cord.first;
    int n_dy = ncord.second-cord.second;
    int new_direct;

    if (n_dx==dx[0] && n_dy==dy[0]){
        new_direct=0;
    }else if(n_dx==dx[1] && n_dy==dy[1]){
        new_direct=1;
    }else if(n_dx==dx[2] && n_dy==dy[2]){
        new_direct=2;
    }else if(n_dx==dx[3] && n_dy==dy[3]){
        new_direct=3;
    }

    int dif = (new_direct - prev_direct + 4) % 4;
     absoluteDirection = prev_direct;
    switch (dif)
    {
    case 0:
        Serial.println("F ");
        driveStraightDistance(CELL_ENCODER_D);  // Single cell only
        break;
    case 1:
        Serial.println("R ");
        turnRight90();
        driveStraightDistance(CELL_ENCODER_D);  // Single cell only
        break;
    case 2:
        Serial.println("B ");
        turn180();
        driveStraightDistance(CELL_ENCODER_D);  // Single cell only
        break;
    case 3:
        Serial.println("L ");
        turnLeft90();
        driveStraightDistance(CELL_ENCODER_D);  // Single cell only
        break;
    }
    prev_direct = new_direct;
}

bool goalreached = false;
pair<int,int> current_pos={11,0};
bool returning = false;
int prev_direct=0;
bool waitingForStart = true;
unsigned long lastButtonPress = 0;
int buttonPressCount = 0;

void loop() {
  int buttonState = digitalRead(BUTTON_PIN);

  if (buttonState == LOW && waitingForStart) {
    unsigned long currentTime = millis();
    
    if (currentTime - lastButtonPress < 1000) {
      buttonPressCount++;
      if (buttonPressCount >= 2) {
        Serial.println("Double press - Resetting EEPROM");
        resetMazeEEPROM();
        initializeMaze(maze_data);
        optimizedPath.clear();
        currentMode = SEARCH_RUN;
        buttonPressCount = 0;
        delay(1000);
        return;
      }
    } else {
      buttonPressCount = 1;
    }
    
    lastButtonPress = currentTime;
    delay(300);
  }

  if (buttonPressCount == 1 && (millis() - lastButtonPress) > 1000 && waitingForStart) {
    waitingForStart = false;
    Serial.println("Starting run...");
    delay(500);
  }

  if (waitingForStart) {
    return;
  }

  if (currentMode == SEARCH_RUN) {
    if (!goalreached && !returning) {
      Serial.println("=== SEARCH RUN: Going to goal ===");
      vector<pair<int,int>> end_cords = {{7,3},{7,4},{8,3},{8,4}};//{{3,3},{3,4},{4,3},{4,4}};
      solve(maze_data, current_pos, end_cords, goalreached, current_pos, prev_direct, false);
      
      if (goalreached) {
        Serial.println("Goal reached! Preparing return...");
        returning = true;
        delay(2000);
      }
      
      if (!goalreached){
        for (int i=0; i<4; i++){
          maze_data.cells[current_pos.first][current_pos.second].walls[i] = false;
        }
      }
    } 
    else if (returning) {
      Serial.println("=== SEARCH RUN: Returning to start ===");
      stopMotors();
      delay(1000);
      goalreached = false;
      solve(maze_data, current_pos, {{11,0}}, goalreached, current_pos, prev_direct, false);
      returning = false;
      saveMazeToEEPROM(maze_data);
      
      Serial.println("=== SEARCH RUN COMPLETE ===");
      Serial.println("Maze and path saved. Ready for speed run!");
      Serial.println("Reset and press button for SPEED RUN");
      
      currentMode = SPEED_RUN;
      waitingForStart = true;
      buttonPressCount = 0;
    }
  } 
  else if (currentMode == SPEED_RUN) {
    if (!optimizedPath.empty()) {
      Serial.println("=== EXECUTING BIDIRECTIONAL SPEED RUN ===");
      Serial.println("Position robot at START {7,0} facing NORTH");
      delay(3000);
      
      Serial.println("--- Forward leg: {7,0} -> {3,4} ---");
      executeSpeedRun(optimizedPath, true);
      
      delay(1000);
      //Serial.println("Turning around at goal...");
      //turn180();
      delay(1000);
      
      Serial.println("--- Return leg: {3,4} -> {7,0} ---");
      executeSpeedRun(optimizedPath, false);
      
      Serial.println("=== BIDIRECTIONAL SPEED RUN COMPLETE ===");
      waitingForStart = true;
      buttonPressCount = 0;
    } else {
      Serial.println("No path available for speed run!");
      delay(5000);
    }
  }
}