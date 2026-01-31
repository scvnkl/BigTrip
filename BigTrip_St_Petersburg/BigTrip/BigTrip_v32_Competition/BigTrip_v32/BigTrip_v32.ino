#include <math.h>
#define NUM_READINGS 10  // Количество значений для усреднения
#include <Wire.h>
#include <Adafruit_VL53L0X.h>
#include <Octoliner.h>
#include <OLED_I2C.h>
#include <VL53L0X.h>
#include <VL6180X.h>
#include <MPU6050_light.h>
//#include <I2Cdev.h>
#include "ServoSmooth.h"

// Дадим индексам смысловые имена
const uint8_t XSHUT_LEFT = 37;
const uint8_t XSHUT_FRONT = 35;
const uint8_t XSHUT_RIGHT = 39;

// Назначим уникальные адреса ToF
const uint8_t TOF_ADDR_LEFT = 0x30;
const uint8_t TOF_ADDR_FRONT = 0x31;
const uint8_t TOF_ADDR_RIGHT = 0x32;

// Объекты датчиков расстояния - ЧЕТКО определяем какой есть какой
VL53L0X tofLeft;
VL53L0X tofFront;
VL53L0X tofRight;

int display_tofLeft;
int display_tofFront;
int display_tofRight;

const int buttonLeft = 34;
const int buttonSelect = 32;
const int buttonRight = 30;

Octoliner octoliner;
OLED myOLED(A15, A14);

extern uint8_t SmallFont[];

int sensorValues[8];
short Way[25];
int WaySize = 0;

ServoSmooth servo;
ServoSmooth servos[2];

MPU6050 mpu(Wire);

int FieldNum = 0;

//------------------------Для работы с моторами----------------------------------------------//
// Определение пинов для моторов
const int motor1Pin1 = 10;      // IN1 для мотора 1
const int motor1Pin2 = 9;       // IN2 для мотора 1
const int motor2Pin1 = 12;      // IN3 для мотора 2
const int motor2Pin2 = 11;      // IN4 для мотора 2
const int motorSpeedPin1 = 8;   // ENA для мотора 1
const int motorSpeedPin2 = 13;  // ENB для мотора

int speedL = 0;  //скорость левого колеса
int speedR = 0;  //скорость правого колеса
// ------------------- Нормализация Octoliner -------------------
// Под твои измерения: белое ~50–70, чёрное ~900–1000
static const float WHITE = 300.0f;   // уровень «белого»
static const float BLACK = 3000.0f;  // уровень «чёрного»
static const float SUMW_MIN = 0.5f;  // если суммарной «черноты» меньше — считаем, что линию видим плохо

// ------------------------------PD параметры-----------------------------
float KP = 0;  // Пропорциональный коэффициент
float KD = 0;  // Дифференциальный коэффициент // Объявление переменных для коэффициентов PD-регулятора
float degree = 0;
float PDspeed = 0;
//--------------------------Для работы с энкодером-------------------------------------------//
// Левый энкодер
const int encoderLPinA = 18;  // Пин для сигнала A (цифровой пин)
const int encoderLPinB = 19;  // Пин для сигнала B (цифровой пин)

// Правый энкодер
const int encoderRPinA = 2;  // Пин для сигнала A (цифровой пин)
const int encoderRPinB = 3;  // Пин для сигнала B (цифровой пин)

int totalCountsPerRevolution = 2128;  // Количество импульсов за один оборот

volatile int encoderLPos = 0;  // Переменная для хранения положения левого энкодера
volatile int encoderRPos = 0;  // Переменная для хранения положения правого энкодера

// Переменные для движения по гироскопу
float angleL = 0;
float angleR = 0;

long avgCounts = 0;

float targetAngle = 0;
float targetAngleENC = 0;

int smallOpen = 150;
int smallClose = 10;  // 140
int bigUp = 30;
int bigDown = 160;

int last_proportional = 0;
int dist = 0;

float currentAngle = 0;
float InitialAngle = 0;
float error = 0;
float errorLast = 0;
float power_diff = 0;

float left = 0;
float right = 0;

long timerDrive;

//----------Гироскоп и акселерометр-------------------------//
// Для интеграции гироскопа
float yawOffset = 0;  // Смещение для обнуления угла
unsigned long timer = 0;

//----------Функции для MPU6050----------//
// ==== Функция для получения угла поворота (Yaw) ====
float getYawAngle() {
  mpu.update();  // Обновляем данные гироскопа
  float yaw = -(mpu.getAngleZ() - yawOffset);
  return yaw;
}
// ==== Функция для сброса текущего угла ====
void resetYaw() {
  mpu.update();
  yawOffset = mpu.getAngleZ();
  Serial.println("Угол сброшен в 0");
}
void printGyro() {
  Serial.println(getYawAngle());
}

void display_printGyro() {
  display_setup();

  while(!isButtonPressed(buttonSelect)) {
    mpu.update();
    float yaw = -(mpu.getAngleZ() - yawOffset);
    return yaw;

    myOLED.print("MPU6050 test", CENTER, 5);
    myOLED.print("Yaw", CENTER, 20);
    //myOLED.printNumI(yaw, CENTER, 35);
    myOLED.update();
    
    delay(50);
    
    myOLED.clrScr();
  }
}

//------------------------------------LOX--------------------------------------------------------//
void ultra_print() {
  Serial.print(tofLeft.readRangeContinuousMillimeters());
  Serial.print("  ");
  Serial.print(tofFront.readRangeContinuousMillimeters());
  Serial.print("  ");
  Serial.println(tofRight.readRangeContinuousMillimeters());
}
//----------------------------------Дисплей--------------------------------------------//
void display_setup() {
  myOLED.begin();
  myOLED.setFont(SmallFont);
  myOLED.clrScr();
}

void display_print(String text) {
  display_setup();
  myOLED.print(text, CENTER, 30);
  myOLED.update();
}

void ultra_display_print() {
  display_setup();

  while (!isButtonPressed(buttonSelect)) {
    myOLED.print("TOF sensors test", CENTER, 5);
    myOLED.print("------------------", CENTER, 15);

    myOLED.print("Left", 5, 25);
    myOLED.print("Front", 5, 35);
    myOLED.print("Right", 5, 45);

    myOLED.update();


    display_tofLeft = round(tofLeft.readRangeContinuousMillimeters());
    myOLED.printNumI(display_tofLeft, 45, 25);

    display_tofFront = round(tofFront.readRangeContinuousMillimeters());
    myOLED.printNumI(display_tofFront, 45, 35);

    display_tofRight = round(tofRight.readRangeContinuousMillimeters());
    myOLED.printNumI(display_tofRight, 45, 45);


    myOLED.update();
    delay(10);
    myOLED.clrScr();
  }
}

void display_print(String text, float duration) {
  display_setup();
  myOLED.print(text, CENTER, 30);
  myOLED.update();
}
//------------------------------------Ждать(мс)--------------------------------------------------//
void wait(int time) {
  unsigned long startTime = millis();

  while ((unsigned long)(millis() - startTime) < (unsigned long)time) {
    // Ожидание с защитой от переполнения millis()
  }
}
//------------------------------------OCTOLINER----------------------------------------------------//
void octoliner_print() {
  octoliner.setSensitivity(205);
  // Every 0.5 seconds...
  delay(50);

  // ...scan all 8 channels and output
  // the values to Serial Monitor
  for (int i = 7; i >= 0; i--) {
    Serial.print(octoliner.analogRead(i));
    Serial.print("	");  // separate with TABs
    delay(50);
  }

  Serial.println();  // line feed at the end
}
void SenSum() {
  Serial.begin(115200);
  octoliner.begin();
  octoliner.setSensitivity(205);
  uint16_t s[8];
  float sensorsSum = 0;

  while (true) {
    sensorsSum = 0;
    octoliner_print();
    for (uint8_t i = 0; i < 8; ++i) {

      s[i] = (uint16_t)octoliner.analogRead(i);
      sensorsSum = sensorsSum + s[i];
    }
    Serial.println(sensorsSum);


    delay(200);
  }
}
//---------------------------------Энкодеры--------------------------------//
// Функция обработки прерывания при изменении сигнала A левого энкодера
void readEncoderL() {
  if (digitalRead(encoderLPinA) == digitalRead(encoderLPinB)) {
    encoderLPos++;  // Положительное направление
  } else {
    encoderLPos--;  // Отрицательное направление
  }
}
// Функция обработки прерывания при изменении сигнала A правого энкодера
void readEncoderR() {
  if (digitalRead(encoderRPinA) == digitalRead(encoderRPinB)) {
    encoderRPos++;  // Положительное направление
  } else {
    encoderRPos--;  // Отрицательное направление
  }
}
void checkEncoder() {
  readEncoderL();
  readEncoderR();
  avgCounts = (abs(encoderLPos) + abs(encoderRPos)) / 2;
  Serial.print(" | AverageCounts "); Serial.print(avgCounts);
  Serial.print(" | L: "); Serial.print(encoderLPos);
  Serial.print(" | R: "); Serial.println(encoderRPos);
}
//------------------------------------Движение по градусам-------------------------//
// Функция для управления моторами
void drive(int leftS, int rightS) {
  int left = leftS;    // Инициализация левой скорости
  int right = rightS;  // Инициализация правой скорости

  left = constrain(left, -255, 255);    // Ограничение левой скорости в заданном диапазоне
  right = constrain(right, -255, 255);  // Ограничение правой скорости в заданном диапазоне

  // Управление направлением для левого мотора
  if (left >= 0) {
    digitalWrite(motor1Pin1, LOW);
    digitalWrite(motor1Pin2, HIGH);
  } else {
    digitalWrite(motor1Pin1, HIGH);
    digitalWrite(motor1Pin2, LOW);
  }

  // Управление направлением для правого мотора
  if (right >= 0) {
    digitalWrite(motor2Pin1, HIGH);
    digitalWrite(motor2Pin2, LOW);
  } else {
    digitalWrite(motor2Pin1, LOW);
    digitalWrite(motor2Pin2, HIGH);
  }

  // Управление скоростью моторов
  analogWrite(motorSpeedPin1, abs(left));
  analogWrite(motorSpeedPin2, abs(right));
}
// Функция для управления моторами по времени
void driveT(int leftS, int rightS, int timerStop) {

  timerDrive = millis();              // запускаем отсчет времени
  
  while (millis() - timerDrive < timerStop) {
  int left = leftS;    // Инициализация левой скорости
    int right = rightS;  // Инициализация правой скорости

    left = constrain(left, -255, 255);    // Ограничение левой скорости в заданном диапазоне
    right = constrain(right, -255, 255);  // Ограничение правой скорости в заданном диапазоне

    // Управление направлением для левого мотора
    if (left >= 0) {
      digitalWrite(motor1Pin1, LOW);
      digitalWrite(motor1Pin2, HIGH);
    } else {
      digitalWrite(motor1Pin1, HIGH);
      digitalWrite(motor1Pin2, LOW);
    }

    // Управление направлением для правого мотора
    if (right >= 0) {
      digitalWrite(motor2Pin1, HIGH);
      digitalWrite(motor2Pin2, LOW);
    } else {
      digitalWrite(motor2Pin1, LOW);
      digitalWrite(motor2Pin2, HIGH);
    }

    // Управление скоростью моторов
    analogWrite(motorSpeedPin1, abs(left));
    analogWrite(motorSpeedPin2, abs(right));
  }
  stopMotors();
}

// Функция для остановки моторов
void stopMotors() {
  drive(0, 0);
}
void driveByAngle(float targetAngle, bool moveForward = true, int speed = 250) {
  delay(300);

  int dir = moveForward ? 1 : -1;

  int leftpwm = dir * (speed + 10);
  int rightpwm = speed * dir;

  leftpwm = constrain(leftpwm, -255, 255);
  rightpwm = constrain(rightpwm, -255, 255);

  drive(leftpwm, rightpwm);

  long initialL = encoderLPos;
  long initialR = encoderRPos;

  while (true) {
    long traveledL = abs(encoderLPos - initialL);
    long traveledR = abs(encoderRPos - initialR);

    if (traveledL >= targetAngle && traveledR >= targetAngle) {
      break;
    }

    delay(10);
  }

  stopMotors();
  delay(10);
}
void driveByAngleStraight(int targetCount, int speed) {
  long initialL = encoderLPos;
  long initialR = encoderRPos;
  currentAngle = getYawAngle();
  error = 0 - currentAngle;
  errorLast = 0;

  float targetAngle = currentAngle;  // Сохраняем начальный угол как целевой

  // Определяем направление по знаку targetCount
  bool moveForward = (targetCount >= 0);
  int actualTargetCount = abs(targetCount);

  while (true) {
    // Вычисляем пройденное расстояние
    long traveledL = abs(encoderLPos - initialL);
    long traveledR = abs(encoderRPos - initialR);
    long avgTraveled = (traveledL + traveledR) / 2;

    // Проверяем условие выхода
    if (avgTraveled >= actualTargetCount) {
      break;
    }

    // Вычисляем ошибку и коррекцию
    error = targetAngle - currentAngle;
    power_diff = 2 * error + 8 * errorLast;

    // Базовая скорость с учетом направления
    int baseSpeed = moveForward ? abs(speed) : -abs(speed);

    // Коррекция всегда применяется одинаково относительно направления
    left = baseSpeed + power_diff;
    right = baseSpeed - power_diff;

    // Ограничиваем скорости
    left = constrain(left, -255, 255);
    right = constrain(right, -255, 255);

    drive(left, right);
    errorLast = error;
    currentAngle = getYawAngle();

    delay(10);
  }
  stopMotors();
  delay(200);
}
//-------------------------------------Повороты----------------------------------//
void turnByAngle(float targetAngle) {
  delay(100);

  float currentAngle = getYawAngle();
  float InitialAngle = getYawAngle();
  float errorAngle = 0;
  float errorAngleLast = 0;
  float targetAngleAbs = abs(targetAngle);

  currentAngle = currentAngle - InitialAngle;

  unsigned long startTime = millis();

  // Ждем достижения угла rоэффициенты брали 1 10 погрешность 1 гр.
  while (true) {
    if (targetAngle >= 0) {
      errorAngle = currentAngle - targetAngle;
      speedL = 0 - (errorAngle * 4 + errorAngleLast * 10);
      speedR = 0 + (errorAngle * 4 + errorAngleLast * 10);
    } else {
      errorAngle = abs(currentAngle) - targetAngleAbs;
      speedL = 0 + (errorAngle * 4 + errorAngleLast * 10);
      speedR = 0 - (errorAngle * 4 + errorAngleLast * 10);
    }

    // Начинаем поворот
    drive(speedL, speedR);

    // Защита от таймаута
    if (millis() - startTime > 1500) {
      break;
    }

    delay(20);
    currentAngle = getYawAngle();
    currentAngle = currentAngle - InitialAngle;
    errorAngleLast = errorAngle;
  }

  stopMotors();
  delay(200);
}
void turnToAngle(float angle) {
  float currentAngle = getYawAngle();
  float errorAngle = currentAngle - angle;
  float errorAngleLast = 0;

  unsigned long startTime = millis();

  while (true) {
    errorAngle = currentAngle - angle;

    speedL = 0 - (errorAngle * 4 + errorAngleLast * 10);
    speedR = 0 + (errorAngle * 4 + errorAngleLast * 10);

    if (millis() - startTime > 1500) {
      break;
    }

    drive(speedL, speedR);
    delay(20);
    currentAngle = getYawAngle();
    errorAngleLast = errorAngle;
  }

  stopMotors();
  delay(200);
}
//--------------------------------------------------ПОИСК-ЛИНИИ-------------------------
void FindWhiteLine() {
  uint16_t s[8];
  octoliner.setSensitivity(205);

  drive(100, -100);

  long initialL = encoderLPos;
  long initialR = encoderRPos;

  for (uint8_t i = 0; i < 8; ++i) {
    s[i] = (uint16_t)octoliner.analogRead(i);
  }

  while (s[6] > 500) {
    long traveledL = abs(encoderLPos - initialL);
    long traveledR = abs(encoderRPos - initialR);

    if (traveledL >= 150 && traveledR >= 150) {  //150
      break;
    }

    for (uint8_t i = 0; i < 8; ++i) {
      s[i] = (uint16_t)octoliner.analogRead(i);
    }

    readEncoderL();
    readEncoderR();
  }

  stopMotors();
  delay(50);

  while (s[1] > 1000) {
    drive(-100, 100);
    for (uint8_t i = 0; i < 8; ++i) {
      s[i] = (uint16_t)octoliner.analogRead(i);
    }
  }

  stopMotors();
  delay(50);

  while (s[5] > 1000) {
    drive(90, -90);
    for (uint8_t i = 0; i < 8; ++i) {
      s[i] = (uint16_t)octoliner.analogRead(i);
    }
  }

  stopMotors();
  delay(50);

  while (s[2] > 1000) {
    drive(-90, 90);
    for (uint8_t i = 0; i < 8; ++i) {
      s[i] = (uint16_t)octoliner.analogRead(i);
    }
  }

  stopMotors();
  delay(50);
}
void FindBlackLine() {
  uint16_t s[8];
  octoliner.setSensitivity(205);
  drive(100, -100);

  long initialL = encoderLPos;
  long initialR = encoderRPos;

  for (uint8_t i = 0; i < 8; ++i) {
    s[i] = (uint16_t)octoliner.analogRead(i);
  }

  while (s[6] < 3000) {
    long traveledL = abs(encoderLPos - initialL);
    long traveledR = abs(encoderRPos - initialR);

    if (traveledL >= 150 && traveledR >= 150) {  //150
      break;
    }

    for (uint8_t i = 0; i < 8; ++i) {
      s[i] = (uint16_t)octoliner.analogRead(i);
    }

    readEncoderL();
    readEncoderR();
  }

  stopMotors();
  delay(50);

  while (s[1] < 2000) {
    drive(-100, 100);
    for (uint8_t i = 0; i < 8; ++i) {
      s[i] = (uint16_t)octoliner.analogRead(i);
    }
  }

  stopMotors();
  delay(50);

  while (s[5] < 2000) {
    drive(90, -90);
    for (uint8_t i = 0; i < 8; ++i) {
      s[i] = (uint16_t)octoliner.analogRead(i);
    }
  }
  stopMotors();
  delay(50);

  while (s[2] < 2000) {
    drive(-90, 90);
    for (uint8_t i = 0; i < 8; ++i) {
      s[i] = (uint16_t)octoliner.analogRead(i);
    }
  }
  stopMotors();
  delay(50);
}
//---------------------------------------------------ВСЁ-ДЛЯ-ЧЁРНОЙ-ЛИНИИ----------------------------------------------------------------------------//
// ------------------- Простой PD-регулятор для линии -------------------
// читает 8 каналов Octoliner, игнорирует канал #0, считает центроид по 1..7,
// формирует PWM вокруг базовых speedL/speedR и вызывает drive(left, right).
void PD(float PDspeed, float kp, float kd) {
  uint16_t s[8];
  octoliner.setSensitivity(205);

  // Считываем ВСЕ датчики (0-7)
  for (uint8_t i = 0; i < 8; ++i) {
    s[i] = (uint16_t)octoliner.analogRead(i);
  }

  float w[8];
  float sumW = 0.0f;
  float posNum = 0.0f;

  // Обрабатываем только датчики 1-7 (пропускаем #0)
  for (int i = 0; i < 8; ++i) {
    float nv = ((float)s[i] - WHITE) / (BLACK - WHITE);
    nv = constrain(nv, 0.0f, 1.0f);
    w[i] = nv;
  }

  // ПРАВИЛЬНЫЕ координаты для 7 датчиков (1-6)
  for (int i = 0; i < 8; ++i) {
    float coord = (float)(i)-3.5f;
    posNum += w[i] * coord;
    sumW += w[i];
  }

  /*
  if (sumW < SUMW_MIN) {
    FindBlackLine();
    return;
  }
  */



  float pos = posNum / sumW;
  int proportional = (int)(-pos * 50);
  int derivative = proportional - last_proportional;
  last_proportional = proportional;

  float power_diff = proportional * kp + derivative * kd;

  int leftPWM = PDspeed + (int)power_diff;
  int rightPWM = PDspeed - (int)power_diff;

  leftPWM = constrain(leftPWM, -255, 255);
  rightPWM = constrain(rightPWM, -255, 255);

  drive(leftPWM, rightPWM);
}
void PD_White(float PDspeed, float kp, float kd) {
  uint16_t s[8];
  octoliner.setSensitivity(205);

  // Считываем ВСЕ датчики (0-7)
  for (uint8_t i = 0; i < 8; ++i) {
    s[i] = (uint16_t)octoliner.analogRead(i);
  }

  float w[8];
  float sumW = 0.0f;
  float posNum = 0.0f;

  // Обрабатываем только датчики 0-6 (пропускаем #7)
  for (int i = 0; i < 8; ++i) {
    float nv = 1.0f - ((float)s[i] - WHITE) / (BLACK - WHITE);
    nv = constrain(nv, 0.0f, 1.0f);
    w[i] = nv;
  }

  // ПРАВИЛЬНЫЕ координаты для 7 датчиков (1-6)
  for (int i = 0; i < 8; ++i) {
    float coord = (float)(i)-3.5f;
    posNum += i[w] * coord;
    sumW += i[w];
  }

  /*if (sumW < SUMW_MIN) {
    FindWhiteLine();
    return;
  }
  */

  float pos = posNum / sumW;
  int proportional = (int)(-pos * 50);
  int derivative = proportional - last_proportional;
  last_proportional = proportional;

  float power_diff = proportional * kp + derivative * kd;

  int leftPWM = PDspeed + (int)power_diff;
  int rightPWM = PDspeed - (int)power_diff;

  leftPWM = constrain(leftPWM, -255, 255);
  rightPWM = constrain(rightPWM, -255, 255);

  /*// ДЛЯ ОТЛАДКИ - выводите значения
  Serial.print("Pos: "); Serial.print(pos);
  Serial.print(" | Prop: "); Serial.print(proportional);
  Serial.print(" | L: "); Serial.print(leftPWM);
  Serial.print(" | R: "); Serial.println(rightPWM);
  */

  drive(leftPWM, rightPWM);
}
void PDEncoder(float PDspeed, float kp, float kd, long targetCounts) {
  // Сбрасываем энкодеры
  encoderLPos = 0;
  encoderRPos = 0;
  last_proportional = 0;

  while (true) {
    // Проверка — достигли ли мы нужного расстояния
    long avgCounts = (abs(encoderLPos) + abs(encoderRPos)) / 2;
    if (avgCounts >= targetCounts) break;

    // ---------- 1. Считываем Octoliner ----------
    uint16_t s[8];
    for (uint8_t i = 0; i < 8; ++i) {
      s[i] = (uint16_t)octoliner.analogRead(i);
    }

    // ---------- 2. Нормализация ТОЛЬКО датчиков 1-7 ----------
    float w[8] = { 0 };  // Инициализируем массив нулями
    float sumW = 0.0f;
    float posNum = 0.0f;

    // Обрабатываем только датчики 1-7 (пропускаем #0)
    for (int i = 0; i < 7; ++i) {
      float nv = ((float)s[i] - WHITE) / (BLACK - WHITE);
      nv = constrain(nv, 0.0f, 1.0f);
      w[i] = nv;
    }

    // ПРАВИЛЬНЫЕ координаты для 7 датчиков (1-6)
    for (int i = 0; i < 7; ++i) {
      float coord = (float)(i)-3.5f;
      posNum += w[i] * coord;
      sumW += w[i];
    }

    if (sumW < SUMW_MIN) {
      FindBlackLine();
      continue;
    }

    // ---------- 4. PD-регулятор ----------
    float pos = posNum / sumW;
    int proportional = (int)(-pos * 50);
    int derivative = proportional - last_proportional;
    last_proportional = proportional;

    float power_diff = proportional * kp + derivative * kd;

    int leftPWM = PDspeed + (int)power_diff;
    int rightPWM = PDspeed - (int)power_diff;

    leftPWM = constrain(leftPWM, -255, 255);
    rightPWM = constrain(rightPWM, -255, 255);

    /* ДЛЯ ОТЛАДКИ
    Serial.print("Counts: "); Serial.print(avgCounts);
    Serial.print(" | Pos: "); Serial.print(pos, 2);
    Serial.print(" | L: "); Serial.print(leftPWM);
    Serial.print(" | R: "); Serial.println(rightPWM);
    */

    drive(leftPWM, rightPWM);

    delay(10);  // небольшая задержка для стабильности
    readEncoderR();
    readEncoderL();
    //Serial.println(avgCounts);
  }

  // ---------- 5. Стоп ----------
  stopMotors();
  Serial.println("PDEncoder completed");
}
void PDX(float PDspeed, float KP, float KD) {
  uint16_t s[8];
  octoliner.setSensitivity(205);
  bool crossroadFound = false;
  int Count = 0;

  while (!crossroadFound) {
    Count = 0;
    for (uint8_t i = 1; i < 8; ++i) {
      s[i] = octoliner.analogRead(i);
      if (s[i] > 3000) Count++;
    }

    if (Count >= 7) {
      stopMotors();
      crossroadFound = true;
      break;
    }

    PD(PDspeed, KP, KD);
  }
  stopMotors();
}
void PDEncoderWhite(float PDspeed, float kp, float kd, long targetCounts) {
  // Сбрасываем энкодеры
  encoderLPos = 0;
  encoderRPos = 0;
  last_proportional = 0;

  while (true) {
    // Проверка — достигли ли мы нужного расстояния
    long avgCounts = (abs(encoderLPos) + abs(encoderRPos)) / 2;
    if (avgCounts >= targetCounts) break;

    // ---------- 1. Считываем Octoliner ----------
    uint16_t s[8];
    for (uint8_t i = 0; i < 8; ++i) {
      s[i] = (uint16_t)octoliner.analogRead(i);
    }

    // ---------- 2. Нормализация ТОЛЬКО датчиков 1-7 ----------
    float w[8] = { 0 };  // Инициализируем массив нулями
    float sumW = 0.0f;
    float posNum = 0.0f;

    // Обрабатываем только датчики 1-7 (пропускаем #0)
    for (int i = 0; i < 7; ++i) {
      float nv = 1.0f - ((float)s[i] - WHITE) / (BLACK - WHITE);
      nv = constrain(nv, 0.0f, 1.0f);
      w[i] = nv;
    }

    // ПРАВИЛЬНЫЕ координаты для 7 датчиков (1-6)
    for (int i = 0; i < 7; ++i) {
      float coord = (float)(i)-3.5f;
      posNum += w[i] * coord;
      sumW += w[i];
    }

    if (sumW < SUMW_MIN) {
      FindWhiteLine();
      continue;
    }

    // ---------- 4. PD-регулятор ----------
    float pos = posNum / sumW;
    int proportional = (int)(-pos * 50);
    int derivative = proportional - last_proportional;
    last_proportional = proportional;

    float power_diff = proportional * kp + derivative * kd;

    int leftPWM = PDspeed + (int)power_diff;
    int rightPWM = PDspeed - (int)power_diff;

    leftPWM = constrain(leftPWM, -255, 255);
    rightPWM = constrain(rightPWM, -255, 255);

    // ДЛЯ ОТЛАДКИ
    Serial.print("Counts: ");
    Serial.print(avgCounts);
    Serial.print(" | Pos: ");
    Serial.print(pos, 2);
    Serial.print(" | L: ");
    Serial.print(leftPWM);
    Serial.print(" | R: ");
    Serial.println(rightPWM);

    drive(leftPWM, rightPWM);

    delay(10);  // небольшая задержка для стабильности
  }

  // ---------- 5. Стоп ----------
  stopMotors();
  Serial.println("PDEncoder completed");
}
void PDToPoint(float PDspeed, float KP, float KD) {
  uint16_t s[8];
  octoliner.setSensitivity(205);
  bool crossroadFound = false;

  while (!crossroadFound) {
    for (uint8_t i = 1; i < 8; ++i) {
      s[i] = octoliner.analogRead(i);
    }

    if (s[4] < 2000 && s[3] < 2000) {
      stopMotors();
      crossroadFound = true;
      break;
    }

    PD(PDspeed, KP, KD);
  }
  stopMotors();
}
// Функция для движения робота прямо до черной линии, когда все датчики увидят значения больше 900
void GoToBl() {
  InitialAngle = getYawAngle();
  currentAngle = getYawAngle();
  delay(100);
  while (true) {
    int BlackCount = 0;

    // Проверяем все датчики Octoliner
    for (int i = 0; i < 8; i++) {
      int sensorValue = octoliner.analogRead(i);

      if (sensorValue > 3500) {
        BlackCount++;
      }
    }

    // Если 7 или более датчиков видят черную линию - останавливаемся
    if (BlackCount >= 4) {
      stopMotors();
      break;  // Выходим из цикла
    }

    error = InitialAngle - currentAngle;
    power_diff = 2 * error + 8 * errorLast;
    left = 250 + power_diff;
    right = 250 - power_diff;

    drive(left, right);
    errorLast = error;
    currentAngle = getYawAngle();
  }
}
void GoToBlBack() {
  InitialAngle = getYawAngle();
  currentAngle = getYawAngle();
  delay(100);
  while (true) {
    int BlackCount = 0;

    // Проверяем все датчики Octoliner
    for (int i = 0; i < 8; i++) {
      int sensorValue = octoliner.analogRead(i);

      if (sensorValue > 3500) {
        BlackCount++;
      }
    }

    // Если 7 или более датчиков видят черную линию - останавливаемся
    if (BlackCount >= 4) {
      stopMotors();
      break;  // Выходим из цикла
    }

    error = InitialAngle - currentAngle;
    power_diff = 2 * error + 8 * errorLast;
    left = -250 + power_diff;
    right = -250 - power_diff;

    drive(left, right);
    errorLast = error;
    currentAngle = getYawAngle();
  }
}
void GoToBlEnc(int encoder) {
  InitialAngle = getYawAngle();
  currentAngle = getYawAngle();
  delay(100);
  while (true) {
    int BlackCount = 0;

    // Проверяем все датчики Octoliner
    for (int i = 0; i < 8; i++) {
      int sensorValue = octoliner.analogRead(i);

      if (sensorValue > 3500) {
        BlackCount++;
      }
    }

    // Если 7 или более датчиков видят черную линию - останавливаемся
    if (BlackCount >= 4) {
      stopMotors();
      break;  // Выходим из цикла
    }

    error = InitialAngle - currentAngle;
    power_diff = 2 * error + 8 * errorLast;
    left = 250 + power_diff;
    right = 250 - power_diff;

    drive(left, right);
    errorLast = error;
    currentAngle = getYawAngle();
  }
}
void GoToBlBackEnc() {
  InitialAngle = getYawAngle();
  currentAngle = getYawAngle();
  delay(100);
  while (true) {
    int BlackCount = 0;

    // Проверяем все датчики Octoliner
    for (int i = 0; i < 8; i++) {
      int sensorValue = octoliner.analogRead(i);

      if (sensorValue > 3500) {
        BlackCount++;
      }
    }

    // Если 7 или более датчиков видят черную линию - останавливаемся
    if (BlackCount >= 4) {
      stopMotors();
      break;  // Выходим из цикла
    }

    error = InitialAngle - currentAngle;
    power_diff = 2 * error + 8 * errorLast;
    left = -250 + power_diff;
    right = -250 - power_diff;

    drive(left, right);
    errorLast = error;
    currentAngle = getYawAngle();
  }
}
//------------------------------------НАСТРОЙКА-ПЕРЕД-НАЧАЛОМ-ДВИЖЕНИЯ--------------------------//
void initialization() {
  Serial.begin(115200);
  Wire.begin();
  display_setup();

  Motor_Init();
}
void Motor_Init() {
  // Установка пинов для моторов как выходные
  pinMode(motor1Pin1, OUTPUT);
  pinMode(motor1Pin2, OUTPUT);
  pinMode(motor2Pin1, OUTPUT);
  pinMode(motor2Pin2, OUTPUT);
  pinMode(motorSpeedPin1, OUTPUT);
  pinMode(motorSpeedPin2, OUTPUT);

  pinMode(encoderLPinA, INPUT_PULLUP);  // Устанавливаем пины с внутренним подтягивающим резистором
  pinMode(encoderLPinB, INPUT_PULLUP);

  pinMode(encoderRPinA, INPUT_PULLUP);  // Устанавливаем пины с внутренним подтягивающим резистором
  pinMode(encoderRPinB, INPUT_PULLUP);

  // Настройка прерываний для отслеживания изменения сигнала A для каждого энкодера
  attachInterrupt(digitalPinToInterrupt(encoderLPinA), readEncoderL, CHANGE);  // Прерывание для левого энкодера
  attachInterrupt(digitalPinToInterrupt(encoderRPinA), readEncoderR, CHANGE);  // Прерывание для правого энкодера

  // Обнуляем энкодеры перед началом работы
  encoderLPos = 0;
  encoderRPos = 0;
}
void Sensor_Init() {
  LOX_Init();
  octoliner.begin();
  calibrateGyro();
  pinMode(buttonLeft, INPUT);
  pinMode(buttonSelect, INPUT);
  pinMode(buttonRight, INPUT);
}
bool LOX_Init() {
  pinMode(XSHUT_LEFT, OUTPUT);
  pinMode(XSHUT_FRONT, OUTPUT);
  pinMode(XSHUT_RIGHT, OUTPUT);

  digitalWrite(XSHUT_LEFT, LOW);
  digitalWrite(XSHUT_FRONT, LOW);
  digitalWrite(XSHUT_RIGHT, LOW);
  delay(10);

  //-------------------------ЛЕВЫЙ--ДАТЧИК----------------------

  Serial.println("Initializing LEFT sensor...");
  digitalWrite(XSHUT_LEFT, HIGH);
  delay(15);

  if (!tofLeft.init(true)) {
    Serial.println("Failed to init LEFT ToF sensor!");
    return false;
  }

  tofLeft.setAddress(TOF_ADDR_LEFT);
  tofLeft.setTimeout(500);

  // УБРАНА ПРОВЕРКА IF - просто вызываем метод
  tofLeft.startContinuous();
  Serial.println("Left sensor started successfully");

  Serial.println("Left sensor OK - Address: 0x" + String(TOF_ADDR_LEFT, HEX));
  Serial.println("All ToF sensors initialized successfully!");

  //-------------------------ПЕРЕДНИЙ--ДАТЧИК----------------------

  Serial.println("Initializing FRONT sensor...");
  digitalWrite(XSHUT_FRONT, HIGH);
  delay(15);

  if (!tofFront.init(true)) {
    Serial.println("Failed to init FRONT ToF sensor!");
    return false;
  }

  tofFront.setAddress(TOF_ADDR_FRONT);
  tofFront.setTimeout(500);

  // УБРАНА ПРОВЕРКА IF - просто вызываем метод
  tofFront.startContinuous();
  Serial.println("Front sensor started successfully");

  Serial.println("Front sensor OK - Address: 0x" + String(TOF_ADDR_FRONT, HEX));
  Serial.println("All ToF sensors initialized successfully!");

  //-------------------------ПРАВЫЙ--ДАТЧИК----------------------

  Serial.println("Initializing RIGHT sensor...");
  digitalWrite(XSHUT_RIGHT, HIGH);
  delay(15);

  if (!tofRight.init(true)) {
    Serial.println("Failed to init RIGHT ToF sensor!");
    return false;
  }

  tofRight.setAddress(TOF_ADDR_RIGHT);
  tofRight.setTimeout(500);

  // УБРАНА ПРОВЕРКА IF - просто вызываем метод
  tofRight.startContinuous();
  Serial.println("Right sensor started successfully");

  Serial.println("Right sensor OK - Address: 0x" + String(TOF_ADDR_RIGHT, HEX));
  Serial.println("All ToF sensors initialized successfully!");

  return true;
}
void calibrateGyro() {
  Serial.begin(115200);
  octoliner.begin();
  Wire.begin();

  Serial.println(F("Инициализация MPU6050..."));
  byte status = mpu.begin();
  if (status != 0) {
    Serial.print(F("Ошибка подключения, код: "));
    Serial.println(status);
    while (1) {
      Serial.println("MPU6050 не найден! Проверьте SDA/SCL.");
      delay(1000);
    }
  }

  Serial.println(F("MPU6050 подключен!"));
  delay(1000);

  Serial.println(F("Калибровка... Не двигайте робота!"));
  mpu.calcOffsets();  // Калибровка акселерометра и гироскопа
  Serial.println(F("Калибровка завершена!"));

  resetYaw();  // Сбрасываем угол в 0 при старте
}
//-----------------------------------------------------РАБОТА-С-ЗАХВАТОМ------------------------//
void manClose() {
  servos[1].setSpeed(4);
  servos[1].attach(45, smallClose);

  delay(800);

  servos[0].attach(43, bigUp);
  delay(800);
}
void manOpen() {
  servos[1].setSpeed(4);
  servos[1].attach(45, smallOpen);

  delay(800);

  servos[0].attach(43, bigDown);
  delay(800);
}
void turnBigUp(){
  servos[0].attach(43, bigUp);
  delay(600);
}
void turnBigDown(){
  servos[0].attach(43, bigDown);
  delay(600);
}
void setStartPosition() {
  servos[1].setSpeed(4);
  servos[1].attach(45, smallOpen);

  delay(300);

  servos[0].setSpeed(10);
  servos[0].attach(43, bigUp);

  delay(500);
}
//------------------------------------------------------ОСНОВНЫЕ-ФУНКЦИИ---------------------------------------------------------//
bool detectObstacle() {
  int ObstacleCount = 0;
  int dist = 0;
  for (int i = 0; i < 20; i++) {
    dist = tofFront.readRangeContinuousMillimeters();
    if (dist <= 700) {
      ObstacleCount += 1;
    }
    delay(50);  // Задержка между измерениями
  }

  Serial.println(ObstacleCount);

  if (ObstacleCount >= 15) {
    return (true);
  } else {
    return (false);
  }
}
void WaitObstacle() {
  dist = tofFront.readRangeContinuousMillimeters();
  while (dist > 100) {
    dist = tofFront.readRangeContinuousMillimeters();
  }
  while (dist < 370) {
    dist = tofFront.readRangeContinuousMillimeters();
  }
}
void LeftDetour() {
  turnByAngle(-90);
  delay(100);
  driveByAngleStraight(900, 200);
  turnByAngle(90);
  delay(100);
  driveByAngleStraight(3400, 200);
  turnByAngle(90);
  GoToBl();
  driveByAngleStraight(100, 150);
  turnByAngle(-90);
}

void LeftDetourClever() {
  PDEncoder(255, 3, 6, 400);
  dist = tofFront.readRangeContinuousMillimeters();
  while (dist > 260) {
    dist = tofFront.readRangeContinuousMillimeters();
  }
  turnByAngle(-90);
  driveByAngleStraight(800, 220);
  turnByAngle(90);
  driveByAngleStraight(1800, 220);
  turnByAngle(90);
  GoToBl();
  driveByAngleStraight(180, 220);
  turnByAngle(-90);
}

void RightDetour() {
  turnByAngle(90);
  delay(100);
  driveByAngleStraight(900, 200);
  turnByAngle(-90);
  delay(100);
  driveByAngleStraight(3400, 200);
  turnByAngle(-90);
  delay(100);
  GoToBl();
  driveByAngleStraight(100, 150);
  turnByAngle(90);
}

void RightDetourClever() {
  PDEncoder(255, 3, 6, 400);
  dist = tofFront.readRangeContinuousMillimeters();
  while (dist > 260) {
    dist = tofFront.readRangeContinuousMillimeters();
  }
  turnByAngle(90);
  driveByAngleStraight(800, 220);
  turnByAngle(-90);
  driveByAngleStraight(1800, 220);
  turnByAngle(-90);
  GoToBl();
  driveByAngleStraight(180, 220);
  turnByAngle(90);
}

void FirstStage() {
  octoliner.setSensitivity(205);
  GoToBl();
  driveByAngleStraight(100, 200);
  delay(200);
  PDEncoder(210, 5, 6, 80);
  delay(100);
  if (detectObstacle()) {
    RightDetour();
  } else {
    PDEncoder(255, 2, 6, 3400);
  }
  delay(200);
  PDEncoder(255, 3, 6, 3600);
  delay(200);
  PDEncoder(130, 5, 6, 180);
  delay(100);
  if (detectObstacle()){
    LeftDetour();
  }else{
    PDEncoder(200, 2, 6, 3400);
  }
  delay(200);
  PDEncoder(255, 3, 6, 10000);
  delay(200);
  PDX(255, 3, 6);
  manClose();
  driveByAngleStraight(800, 200);
}

void FirstStageClever() {
  setStartPosition();
  octoliner.setSensitivity(205);
  GoToBl();
  driveByAngleStraight(100, 150);
  PDEncoder(180, 5, 6, 500);
  if (detectObstacle()) {
    WaitObstacle();
    LeftDetourClever();
  } else {
    PDEncoder(255, 2, 6, 2000);
    delay(1000);
  }
  PDEncoder(255, 3, 6, 3400);
  delay(1000);
  PDEncoder(180, 5, 6, 100);
  delay(1000);
  if (detectObstacle()){
    WaitObstacle();
    RightDetourClever();
  }else{
    PDEncoder(255, 3, 6, 1500);
    delay(1000);
  }
  PDEncoder(255, 3, 6, 10000);
  delay(1000);
  PDX(255, 3, 6);
  manClose();
  driveByAngleStraight(200, 200);
}

void PD_Labirint(float LabSpeed, float LKP, float LKD, int Dist) {
  uint16_t s[8];
  float sum = 0;
  int FrontDist;

  while (sum < 10000) {
    sum = 0;
    for (uint8_t i = 0; i < 8; ++i) {
      s[i] = (uint16_t)octoliner.analogRead(i);
      sum += s[i];
    }

    FrontDist = tofFront.readRangeContinuousMillimeters() - 50;

    if (FrontDist > 60) {
      PD_Wall(LabSpeed, LKP, LKD, Dist);
    } else {
      stopMotors();
      turnByAngle(-90);
      //driveByAngleStraight(-80, 80);
    }
  }
  stopMotors();
  driveByAngleStraight(100, 100);
  //FindBlackLine();
  PDEncoder(100, 3, 6, 800);
}

void PD_Wall(float LabSpeed, float LKP, float LKD, int Dist) {
  float eold = 0;
  float e, u, up, ud;
  float LabLeftPWM = 0;
  float LabRightPWM = 0;

  int RightDist = tofRight.readRangeContinuousMillimeters() - 50;

  e = Dist - RightDist;

  up = e * LKP;
  ud = (e - eold) * LKD;
  u = up + ud;

  LabLeftPWM = LabSpeed - u;
  LabRightPWM = LabSpeed + u;

  LabLeftPWM = constrain(LabLeftPWM, 40, LabSpeed);
  LabRightPWM = constrain(LabRightPWM, 40, LabSpeed);

  drive(LabLeftPWM, LabRightPWM);

  eold = e;
}
void PDEncoder_Wall(float LabSpeed, float LKP, float LKD, int Dist, int targetCounts) {
  encoderLPos = 0;
  encoderRPos = 0;

  while (true) {
    // Проверка — достигли ли мы нужного расстояния
    long avgCounts = (abs(encoderLPos) + abs(encoderRPos)) / 2;
    if (avgCounts >= targetCounts) break;

    float eold = 0;
    float e, u, up, ud;
    float LabLeftPWM = 0;
    float LabRightPWM = 0;

    int RightDist = tofRight.readRangeContinuousMillimeters() - 50;

    e = Dist - RightDist;

    if (e > 200) {
      stopMotors();
      delay(200);
    }

    up = e * LKP;
    ud = (e - eold) * LKD;
    u = up + ud;

    LabLeftPWM = LabSpeed - u;
    LabRightPWM = LabSpeed + u;

    LabLeftPWM = constrain(LabLeftPWM, 27, LabSpeed);
    LabRightPWM = constrain(LabRightPWM, 27, LabSpeed);

    drive(LabLeftPWM, LabRightPWM);

    eold = e;

    checkEncoder();
  }

  stopMotors();
}
void FirstStageBack() {
  octoliner.setSensitivity(205);
  PDEncoder(255, 3, 6, 11500);
  delay(200);
  PDEncoder(100, 5, 6, 600);
  delay(200);
  PDEncoder(255, 3, 6, 3400);
  delay(200);
  PDEncoder(255, 3, 6, 3600);
  delay(200);
  PDEncoder(100, 5, 6, 600);
  delay(200);
  PDEncoder(255, 3, 6, 3000);
  delay(200);
  PDX(255, 3, 6);
  driveByAngleStraight(600, 200);
}

void FirstStageBackClever() {
  octoliner.setSensitivity(205);
  PDEncoder(255, 3, 6, 11400);
  delay(200);
  PDEncoder(100, 5, 6, 600);
  delay(200);
  if (detectObstacle()) {
    WaitObstacle();
    LeftDetourClever();
  } else {
    PDEncoder(255, 2, 6, 3400);
  }
  PDEncoder(255, 3, 6, 3400);
  delay(200);
  PDEncoder(100, 5, 6, 600);
  if (detectObstacle()){
    WaitObstacle();
    RightDetourClever();
  }else{
    PDEncoder(200, 2, 6, 3400);
  }
  delay(200);
  PDX(255, 3, 6);
  driveByAngleStraight(600, 200);
}

void PDEncoderKegli(float PDspeed, float kp, float kd, long targetCounts) {
  // Сбрасываем энкодеры
  encoderLPos = 0;
  encoderRPos = 0;
  last_proportional = 0;

  while (true) {
    // Проверка — достигли ли мы нужного расстояния
    long avgCounts = (abs(encoderLPos) + abs(encoderRPos)) / 2;
    if (avgCounts >= targetCounts) break;

    // ---------- 1. Считываем Octoliner ----------
    uint16_t s[8];
    for (uint8_t i = 0; i < 8; ++i) {
      s[i] = (uint16_t)octoliner.analogRead(i);
    }

    // ---------- 2. Нормализация ТОЛЬКО датчиков 1-7 ----------
    float w[8] = { 0 };  // Инициализируем массив нулями
    float sumW = 0.0f;
    float posNum = 0.0f;

    // Обрабатываем только датчики 1-7 (пропускаем #0)
    for (int i = 0; i < 7; ++i) {
      float nv = ((float)s[i] - WHITE) / (BLACK - WHITE);
      nv = constrain(nv, 0.0f, 1.0f);
      w[i] = nv;
    }

    // КООРДИНАТЫ ДЛЯ ДВИЖЕНИЯ ПО 7-МУ ДАТЧИКУ
    // Смещаем координаты так, чтобы 7-й датчик (индекс 6) был центром
    for (int i = 0; i < 7; ++i) {
      float coord = (float)(i)-6.0f;  // Теперь 7-й датчик (i=6) имеет координату 0
      posNum += w[i] * coord;
      sumW += w[i];
    }

    if (sumW < SUMW_MIN) {
      FindBlackLine();
      continue;
    }

    // ---------- 4. PD-регулятор ----------
    float pos = posNum / sumW;
    int proportional = (int)(-pos * 50);
    int derivative = proportional - last_proportional;
    last_proportional = proportional;

    float power_diff = proportional * kp + derivative * kd;

    int leftPWM = PDspeed + (int)power_diff;
    int rightPWM = PDspeed - (int)power_diff;

    leftPWM = constrain(leftPWM, -255, 255);
    rightPWM = constrain(rightPWM, -255, 255);

    /* ДЛЯ ОТЛАДКИ
    Serial.print("Counts: "); Serial.print(avgCounts);
    Serial.print(" | Pos: "); Serial.print(pos, 2);
    Serial.print(" | L: "); Serial.print(leftPWM);
    Serial.print(" | R: "); Serial.println(rightPWM);
    */

    drive(leftPWM, rightPWM);

    delay(10);  // небольшая задержка для стабильности
    readEncoderR();
    readEncoderL();
  }

  // ---------- 5. Стоп ----------
  stopMotors();
  Serial.println("PDEncoder completed");
}
void Kegli() {
  manClose();
  turnByAngle(-50);
  turnBigDown();
  manOpen();
  GoToBl();
  stopMotors();
  turnBigUp();
  driveByAngleStraight(-350, 100);
  turnByAngle(90);
  turnBigDown();
  GoToBl();
  turnBigUp();
  driveByAngleStraight(-350, 100);
  for (int i = 0; i < 2; i++) {
    turnByAngle(90);
    turnBigDown();
    GoToBl();
    turnBigUp();
    driveByAngleStraight(-350, 100);
  }
  stopMotors();
  GoToBl();
  turnBigDown();
  PDEncoderKegli(255, 5, 10, 14000);
  PDEncoderKegli(255, 5, 10, 7000);
  turnByAngle(90);
  driveByAngleStraight(1500, 100);
  manClose();
  GoToBl();
  driveByAngleStraight(2000, 100);
  turnByAngle(-90);
  driveByAngleStraight(200, 100);
  GoToBlBack();
  driveByAngleStraight(-400, 100);
  GoToBl();
  driveByAngleStraight(150, 100);
  turnByAngle(90);
  FindBlackLine();
}
void Inverse_Enc(float PDspeed, float KP, float KD, int encoder) {
  uint16_t s[8];

  encoderLPos = 0;
  encoderRPos = 0;

  avgCounts = 0;

  octoliner.setSensitivity(205);

  while (avgCounts < encoder) {
    for (uint8_t i = 0; i < 8; ++i) {
      s[i] = (uint16_t)octoliner.analogRead(i);
    }

    while (s[4] > 2000 || s[3] > 2000) {
      PD(PDspeed, KP, KD);
      for (uint8_t i = 0; i < 8; ++i) {
        s[i] = (uint16_t)octoliner.analogRead(i);
      }
      checkEncoder();
      if (avgCounts >= encoder) {
        break;
      }
      //Serial.println(avgCounts);
    }

    if (avgCounts >= encoder) {
      break;
    }

    //доворот направо после которого поиск линии
    stopMotors();
    delay(50);
    drive(200,200); //доезд вперед
    delay(50);
    stopMotors();
    FindWhiteLine();

    for (uint8_t i = 0; i < 8; ++i) {
      s[i] = (uint16_t)octoliner.analogRead(i);
    }

    while (s[4] < 500 || s[3] < 500) {
      PD_White(PDspeed, KP, KD);
      for (uint8_t i = 0; i < 8; ++i) {
        s[i] = (uint16_t)octoliner.analogRead(i);
      }
      checkEncoder();
      if (avgCounts >= encoder) {
        break;
      }
    }

    if (avgCounts >= encoder) {
      break;
    }

    //доворот направо после которого поиск линии
    stopMotors();
    delay(50);
    drive(200,200); //доезд вперед
    delay(50);
    stopMotors();
    FindBlackLine();
  }
  stopMotors();
}

void InversionForwardStage() {
  manOpen();
  Inverse_Enc(250, 5, 10, 10000);
  Inverse_Enc(250, 5, 10, 10000);
  Inverse_Enc(250, 5, 10, 6200);
  PDX(100, 3, 4);
  driveByAngleStraight(800, 100);
  GoToBl();
  driveByAngleStraight(500, 200);
}

void InversionBackwardStage() {
  Inverse_Enc(250, 5, 10, 7000);
  Inverse_Enc(250, 5, 10, 10000);
  Inverse_Enc(250, 5, 10, 10000);
  PDX(100, 3, 4);
  driveByAngleStraight(200, 200);
}

// =====================================================
// ===  OLED МЕНЮ ВЫБОРА ПРОГРАММ  =====================
// =====================================================

typedef void (*ProgramFunction)();

ProgramFunction programs[] = { Full_Ride_mode, Second_polygon_mode, Third_polygon_mode, Fourth_polygon_mode, Fifth_polygon_mode, sixth_polygon_mode, seventh_polygon_mode, ultra_display_print_mode, display_printGyro_mode, claw_open, claw_close, quarantine_mode};
const char* programNames[] = { "First Stage", "PD Labirint Forward", "Inversion Forward", "Kegli", "Inversion Backward", "PD Labirint Backward", "FirstStageBack", "Tof sensots test", "Gyro test", "Claw open", "Claw close", "Quarantine" };
const int programCount = sizeof(programs) / sizeof(programs[0]);

int currentProgram = 0;

// --- Проверка нажатия кнопки ---
bool isButtonPressed(int pin) {
  if (digitalRead(pin) == HIGH) {  // кнопка нажата
    delay(100);                    // антидребезг
    return true;
  }
  return false;
}

// --- Отображение меню ---
void displayMenu() {
  myOLED.clrScr();
  myOLED.setFont(SmallFont);
  myOLED.print("Select Program", CENTER, 5);
  myOLED.print("----------------", CENTER, 15);

  char buf[32];
  sprintf(buf, "%d. %s", currentProgram + 1, programNames[currentProgram]);
  myOLED.print(buf, CENTER, 35);

  myOLED.print("<      OK      >", CENTER, 55);
  myOLED.update();
}


//полный проезд всего
void Full_Ride_mode(){
  //первый полигон (объезд препятствия)
  FirstStageClever();
  //второй полигон (лабиринт)
  PD_Labirint(255, 3, 7, 55);
  //третий полигон (инверсия)
  InversionForwardStage();
  //четвертый полигон (кегельринг)
  Kegli(); 
  //пятый полигон (инверсия назад)
  InversionBackwardStage();
  //шестой полигон (лабиринт назад (пока что без кратчайшего пути))
  PD_Labirint(255, 3, 7, 55);
  //седьмой полигон (объезд препятсвия назад)
  FirstStageBackClever();
}

//проезд всего стартуя с лабиринта
void Second_polygon_mode(){
  //второй полигон (лабиринт)
  PD_Labirint(255, 3, 7, 55);
  //третий полигон (инверсия)
  InversionForwardStage();
  //четвертый полигон (кегельринг)
  Kegli(); 
  //пятый полигон (инверсия назад)
  InversionBackwardStage();
  //шестой полигон (лабиринт назад (пока что без кратчайшего пути))
  PD_Labirint(255, 3, 7, 55);
  //седьмой полигон (объезд препятсвия назад)
  FirstStageBackClever();
}

//проезд всего стартуя с инверсии вперед
void Third_polygon_mode(){
  //третий полигон (инверсия)
  InversionForwardStage();
  //четвертый полигон (кегельринг)
  Kegli(); 
  //пятый полигон (инверсия назад)
  InversionBackwardStage();
  //шестой полигон (лабиринт назад (пока что без кратчайшего пути))
  PD_Labirint(255, 3, 7, 55);
  //седьмой полигон (объезд препятсвия назад)
  FirstStageBackClever();
}

//проезд всего стартуя с кегельринга
void Fourth_polygon_mode(){
  //четвертый полигон (кегельринг)
  Kegli(); 
  //пятый полигон (инверсия назад)
  InversionBackwardStage();
  //шестой полигон (лабиринт назад (пока что без кратчайшего пути))
  PD_Labirint(255, 3, 7, 55);
  //седьмой полигон (объезд препятсвия назад)
  FirstStageBackClever();
}

//проезд всего стартуя с инверсии назад
void Fifth_polygon_mode(){
  //пятый полигон (инверсия назад)
  InversionBackwardStage();
  //шестой полигон (лабиринт назад (пока что без кратчайшего пути))
  PD_Labirint(255, 3, 7, 55);
  //седьмой полигон (объезд препятсвия назад)
  FirstStageBackClever();
}

//проезд всего стартуя с лабиринта назад
void sixth_polygon_mode(){
  //шестой полигон (лабиринт назад (пока что без кратчайшего пути))
  PD_Labirint(255, 3, 7, 55);
  //седьмой полигон (объезд препятсвия назад)
  FirstStageBackClever();
}

//проезд всего стартуя с проезда препятствия назад
void seventh_polygon_mode(){
  //седьмой полигон (объезд препятсвия назад)
  FirstStageBackClever();
}

void ultra_display_print_mode() {
  display_print("Tof test...");
  delay(200);
  ultra_display_print();
  delay(500);
}

void display_printGyro_mode() {
  display_print("Gyro test...");
  delay(200);
  display_printGyro();
  delay(500);
}

void claw_open() {
  display_print("Claw open...");
  delay(200);
  manOpen();
  delay(500);
}

void claw_close() {
  display_print("Claw close...");
  delay(200);
  manClose();
  delay(500);
}

void quarantine_mode() {
  display_print("Quarantine...");
  delay(200);
  manClose();
  delay(2000);
  manOpen();
  delay(500);
}

// --- Основной интерфейс выбора ---
void selectProgram() {
  displayMenu();

  while (true) {
    if (isButtonPressed(buttonLeft)) {
      currentProgram--;
      if (currentProgram < 0) currentProgram = programCount - 1;
      displayMenu();
    }

    if (isButtonPressed(buttonRight)) {
      currentProgram++;
      if (currentProgram >= programCount) currentProgram = 0;
      displayMenu();
    }

    if (isButtonPressed(buttonSelect)) {
      myOLED.clrScr();
      myOLED.print("Starting...", CENTER, 25);
      myOLED.update();
      delay(500);
      myOLED.clrScr();

      programs[currentProgram]();  // запуск выбранной программы

      // после выхода из программы — возврат в меню
      displayMenu();
    }
  }
}

//-------------------ОСНОВНАЯ--ПРОГРАММА----------------------------

void setup(){
  initialization();

  // --- Настройка кнопок ---
  pinMode(buttonLeft, INPUT);
  pinMode(buttonSelect, INPUT);
  pinMode(buttonRight, INPUT);

  // --- Приветствие ---
  myOLED.clrScr();
  myOLED.setFont(SmallFont);
  myOLED.print("Robot Startup", CENTER, 25);
  myOLED.update();
  delay(500);
  myOLED.clrScr();
  myOLED.invert(true);
  myOLED.fillScr();
  delay(500);
  myOLED.invert(false);
  myOLED.clrScr();

  delay(1000);

  driveByAngle(1200);
  driveByAngle(130);
  stopMotors();
  drive(40, 40);
  
  servos[1].setSpeed(4);
  servos[1].attach(45, 20);
  delay(300);

  servos[1].setSpeed(4);
  servos[1].attach(45, 50);
  delay(700);

  servos[1].setSpeed(4);
  servos[1].attach(45, 20);
  delay(300);
  
  driveByAngle(150);
  stopMotors();
  drive(40, 40);
  delay(300);

  servos[1].setSpeed(4);
  servos[1].attach(45, 50);
  delay(200);

  driveByAngle(170);
  stopMotors();
  driveT(40, 40, 500);
  delay(300);

  servos[1].setSpeed(4);
  servos[1].attach(45, 20);
  delay(300);

  driveT(-230, -230, 1000);

  //driveT(-230, -230, 4000);
  //driveT(230, 230, 4000);
  //PDToPoint(200, 3, 6);
  //ChooseProgram();
  //setStartPosition();
  //FirstStageClever();
  //PD_Labirint(255, 3, 7, 55);
  //manOpen();
  //InversionForwardStage();
  //PDX(100, 3, 4);
  //driveByAngleStraight(800, 100);
  //GoToBl();
  //driveByAngleStraight(500, 200);
  //Kegli();
  //manClose();
  //InversionBackwardStage();
  //PD_Labirint(255, 3, 7, 55);
  //FirstStageBackClever();
}

void loop() {
  //selectProgram();
  //checkEncoder();
  //manOpen();
  //delay(1000);
  //manClose();
  //PD_White(200, 3, 6);
  //Serial.println(octoliner.analogRead(7));
  //printGyro();
  //drive(255, 255);
  //PDEncoder(255, 4, 8, 1000);
  //checkEncoder();;
  //ultra_print();
  //octoliner_print();
  //detectObstacle();
}