#include <Arduino.h>

// --- PIN MOTOR ---
#define RF_PIN 5
#define LF_PIN 6
#define LB_PIN 9
#define RB_PIN 10

// --- PIN SENSOR (DARI HARDWARE ICHIBOT) ---
#define pin_sensor A0
#define pin_A_mux 2
#define pin_B_mux 3
#define pin_C_mux 4

// Tabel Mux (Disediakan)
boolean A[8] = {0, 0, 1, 1, 0, 1, 0, 1};
boolean B[8] = {0, 1, 1, 0, 1, 0, 0, 1};
boolean C[8] = {1, 1, 1, 1, 0, 0, 0, 0};

#define THRESHOLD 920 // (Isi dari hasil kalibrasi, misal: 860)
int baseSpeed = 50;  // (Isi kecepatan dasar, misal: 80)
#define MAX_SPEED 255 // Maksimal speed untuk cegah robot jalan terlalu cepat

// --- PID PARAMETERS ---
float Kp = ____;    // Proportional gain 
float Ki = ____;   // Integral gain 
float Kd = ____; // Derivative gain 

#define DEAD_BAND 1 // Dead band untuk error kecil

int previousError = 0;
int integralError = 0;
unsigned long lastTime = 0;
int lastValidError = 0;             // Simpan error terakhir yang valid
unsigned long lastLineDetected = 0; // Waktu terakhir garis terdeteksi
#define LINE_LOST_TIMEOUT 1000      // Timeout 1 detik (1000ms)

void setup()
{
  pinMode(RF_PIN, OUTPUT);
  pinMode(LF_PIN, OUTPUT);
  pinMode(LB_PIN, OUTPUT);
  pinMode(RB_PIN, OUTPUT);
  pinMode(pin_A_mux, OUTPUT);
  pinMode(pin_B_mux, OUTPUT);
  pinMode(pin_C_mux, OUTPUT);
  pinMode(pin_sensor, INPUT);
  Serial.begin(9600);
}

byte read_sensors()
{
  byte dataSensorBit = 0b00000000;
  for (int i = 0; i < 8; i++)
  {
    digitalWrite(pin_A_mux, A[i]);
    digitalWrite(pin_B_mux, B[i]);
    digitalWrite(pin_C_mux, C[i]);
    delayMicroseconds(50);
    int valSensor = analogRead(pin_sensor);
    if (valSensor > THRESHOLD)
    {
      dataSensorBit = dataSensorBit | (0b10000000 >> i);
    }
  }
  // Serial.println(dataSensorBit, BIN); // Nyalakan untuk debugging
  return dataSensorBit;
}

int calculate_error(byte dataSensor)
{
  int error = 0;

  // Jika semua sensor tidak mendeteksi (semua 0) - GARIS HILANG
  if (dataSensor == 0b00000000)
  {
    // Gunakan error terakhir yang valid dan tambah magnitude
    if (lastValidError > 0)
    {
      return 7; // Garis hilang di kanan, belok kanan maksimal
    }
    else if (lastValidError < 0)
    {
      return -7; // Garis hilang di kiri, belok kiri maksimal
    }
    else
    {
      return 0; // Belum ada history, stay
    }
  }

  // Jika semua sensor mendeteksi (semua 1)
  if (dataSensor == 0b11111111)
  {
    return 0; // Area terang penuh, center
  }

  // Map sensor berdasarkan posisi weighted
  // Sensor index: bit 7 ke bit 0 = sensor 0 ke 7
  // Asumsikan sensor ditaruh linear: [0] [1] [2] [3] [4] [5] [6] [7]
  // Position weight:                 -7  -5  -3  -1  +1  +3  +5  +7

  int weightedSum = 0;
  int sensorCount = 0;
  int positions[] = {-7, -5, -3, -1, 1, 3, 5, 7};

  for (int i = 0; i < 8; i++)
  {
    if ((dataSensor >> (7 - i)) & 1)
    {
      weightedSum += positions[i];
      sensorCount++;
    }
  }

  // Calculate weighted error
  if (sensorCount > 0)
  {
    error = weightedSum / sensorCount;
    lastValidError = error;      // Simpan error valid terakhir
    lastLineDetected = millis(); // Update waktu deteksi terakhir
  }
  else
  {
    error = 0;
  }

  return error;
}

// Fungsi PID Control
int pidControl(int error, unsigned long currentTime)
{
  // Calculate time delta
  unsigned long deltaTime = currentTime - lastTime;
  if (lastTime == 0)
    deltaTime = 1; // First iteration
  lastTime = currentTime;

  // Dead band - reset integral jika error kecil
  if (abs(error) <= DEAD_BAND)
  {
    integralError = 0;
  }

  // P (Proportional)
  float P = Kp * error;

  // I (Integral) - hanya accumulate jika error signifikan
  if (abs(error) > DEAD_BAND)
  {
    integralError += error * deltaTime;
  }

  // Limit integral to prevent windup
  integralError = constrain(integralError, -2000, 2000);
  float I = Ki * integralError;

  // D (Derivative)
  float D = Kd * (error - previousError) / deltaTime;
  previousError = error;

  // Total correction
  int correction = (int)(P + I + D);
  return correction;
}

void loop()
{
  byte sensorData = read_sensors();

  int error = calculate_error(sensorData);
  unsigned long currentTime = millis();

  // Cek apakah garis sudah hilang lebih dari 1 detik
  if (currentTime - lastLineDetected > LINE_LOST_TIMEOUT)
  {
    // STOP MOTOR - garis hilang terlalu lama
    analogWrite(LF_PIN, 0);
    analogWrite(LB_PIN, 0);
    analogWrite(RF_PIN, 0);
    analogWrite(RB_PIN, 0);

    Serial.println("LINE LOST - MOTOR STOPPED!");
    delay(200);
    return; // Skip rest of loop
  }

  int correction = pidControl(error, currentTime);

  // PID memberikan full correction
  correction = constrain(correction, -MAX_SPEED, MAX_SPEED);

  int leftSpeed = baseSpeed + correction;
  int rightSpeed = baseSpeed - correction;

  // Constrain dengan allow negative untuk sharp turn
  leftSpeed = constrain(leftSpeed, -MAX_SPEED, MAX_SPEED);
  rightSpeed = constrain(rightSpeed, -MAX_SPEED, MAX_SPEED);

  // Motor control dengan support forward dan backward untuk sharp turn
  if (leftSpeed >= 0)
  {
    analogWrite(LF_PIN, 0);
    analogWrite(LB_PIN, leftSpeed);
  }
  else
  {
    // Mundur untuk sharp turn kiri
    analogWrite(LF_PIN, abs(leftSpeed));
    analogWrite(LB_PIN, 0);
  }

  if (rightSpeed >= 0)
  {
    analogWrite(RF_PIN, 0);
    analogWrite(RB_PIN, rightSpeed);
  }
  else
  {
    // Mundur untuk sharp turn kanan
    analogWrite(RF_PIN, abs(rightSpeed));
    analogWrite(RB_PIN, 0);
  }
}
