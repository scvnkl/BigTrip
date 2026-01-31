#include <math.h>
#define NUM_READINGS 10  // Количество значений для усреднения
#include <Wire.h>
#include <Adafruit_VL53L0X.h>
#include <Octoliner.h>
#include <OLED_I2C.h>
#include <VL53L0X.h>

// Датчик VL53L0X
Adafruit_VL53L0X lox = Adafruit_VL53L0X();
VL53L0X obstacleSensor;
Octoliner octoliner;
OLED myOLED(A15, A14);

extern uint8_t SmallFont[];

int sensorValues[8];

//------------------------Для работы с моторами----------------------------------------------//
// Определение пинов для моторов
const int motor1Pin1 = 12;      // IN1 для мотора 1
const int motor1Pin2 = 11;      // IN2 для мотора 1
const int motor2Pin1 = 10;      // IN3 для мотора 2
const int motor2Pin2 = 9;       // IN4 для мотора 2
const int motorSpeedPin1 = 13;  // ENA для мотора 1
const int motorSpeedPin2 = 8;   // ENB для мотора

const int speedL = 153;  //скорость левого колеса
const int speedR = 150;  //скорость правого колеса

float speed = 70;

// Объявление переменной для скорости нашего робота
//float max = 250;

// ------------------- Нормализация Octoliner -------------------
// Под твои измерения: белое ~50–70, чёрное ~900–1000
static const float WHITE = 70.0f;     // уровень «белого»
static const float BLACK = 950.0f;    // уровень «чёрного»
static const float SUMW_MIN = 0.15f;  // если суммарной «черноты» меньше — считаем, что линию видим плохо

//----------------------Физические параметры робота-------------------------------------------//
// Параметры колес
float wheelBase = 173.0;     // Колесная база робота в мм
float wheelDiameter = 68.0;  // Диаметр колеса в мм

// PID параметры
float KP = 1.3;  // Пропорциональный коэффициент
float KD = 12;   // Дифференциальный коэффициент // Объявление переменных для коэффициентов PD-регулятора
float degree = 0;

// Переменные для PID
float previousErrorDist = 0;  // Предыдущая ошибка
float integralDist = 0;       // Интегральная ошибка

//--------------Для движения вдоль стены-----------------------------------------------------//

// Параметры ПД-регулятора
float KPWall = 3;   // Пропорциональный коэффициент
float KDWall = 15;  // Дифференциальный коэффициент

float PDspeed = 0;

// Целевая дистанция от стены в миллиметрах
float targetDistance = 110.0;  // 11 см

// Переменная для хранения последней ошибки (для дифференциальной компоненты)
float lastErrorWall = 0.0;

//--------------------------Для работы с энкодером-------------------------------------------//
// Левый энкодер
const int encoderLPinA = 18;  // Пин для сигнала A (цифровой пин)
const int encoderLPinB = 19;  // Пин для сигнала B (цифровой пин)

// Правый энкодер
const int encoderRPinA = 2;  // Пин для сигнала A (цифровой пин)
const int encoderRPinB = 3;  // Пин для сигнала B (цифровой пин)

int totalCountsPerRevolution = 2128;  // Количество импульсов за один оборот
//int totalCountsPerRevolution = 450;  // Количество импульсов за один оборот

volatile int encoderLPos = 0;  // Переменная для хранения положения левого энкодера
volatile int encoderRPos = 0;  // Переменная для хранения положения правого энкодера

// Флаг для предотвращения повторного вызова функции поворота
bool turnInProgress = false;

// Для вычисления расстояния
float angleL = 0;
float angleR = 0;

float targetAngle = 0;
float targetAngleENC = 0;

float dist = 0;     //растояние для ожидания препятствия
float distold = 0;  // расстояние для ожидания препятствия
int flag = 0;

//-------Для езды по черной линии---------------------------//
//float lastError;
//float _lastPosition;
//float leftSpeed, rightSpeed;
int last_proportional = 0;


//----------------------------------Все функции--------------------------------------------//
void display_setup() {
  myOLED.begin();
  myOLED.setFont(SmallFont);
  myOLED.clrScr();
}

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

// Альтернативная упрощенная версия без ПИД
void driveByAngle(float targetAngle, bool moveForward = true, int speed = 250) {
  delay(300);
  
  int dir = moveForward ? 1 : -1;
  drive(speed * dir, speed * dir);
  
  long initialL = encoderLPos;
  long initialR = encoderRPos;
  long targetCounts = (abs(targetAngle) / 360.0) * totalCountsPerRevolution;
  
  while (true) {
    long traveledL = abs(encoderLPos - initialL);
    long traveledR = abs(encoderRPos - initialR);
    
    float angleL = (float(traveledL) / totalCountsPerRevolution) * 360;
    float angleR = (float(traveledR) / totalCountsPerRevolution) * 360;
    
    if (angleL >= targetAngle && angleR >= targetAngle) {
      break;
    }
    
    delay(10);
  }
  
  stopMotors();
  delay(300);
}

// Функция для движения робота прямо до черной линии, когда все датчики (кроме 4-го) увидят значения больше 900
void GoToBl() {
  delay(100);
  while (true) {
    int BlackCount = 0;
    
    // Проверяем все датчики Octoliner
    for (int i = 0; i < 8; i++) {
      int sensorValue = octoliner.analogRead(i);
      
      if (sensorValue > 3000) {
        BlackCount++;
      }
    }

    // Если 7 или более датчиков видят черную линию - останавливаемся
    if (BlackCount >= 8) {
      stopMotors();
      break; // Выходим из цикла
    }
    
    // Если линия не обнаружена - продолжаем движение
    drive(250, 250); // Движение прямо
    //delay(50); // Задержка для стабильности
  }
}

// Функция для поворота по часовой стрелке
void turnClockwise() {
  analogWrite(motorSpeedPin1, speedL - 50);  // Скорость мотора 1
  analogWrite(motorSpeedPin2, speedR - 50);  // Скорость мотора 2
  digitalWrite(motor1Pin1, LOW);             // Мотор 1 вперед
  digitalWrite(motor1Pin2, HIGH);
  digitalWrite(motor2Pin1, LOW);  // Мотор 2 назад
  digitalWrite(motor2Pin2, HIGH);
}

// Функция для поворота против часовой стрелки
void turnCounterClockwise() {
  analogWrite(motorSpeedPin1, speedL - 50);  // Скорость мотора 1
  analogWrite(motorSpeedPin2, speedR - 50);  // Скорость мотора 2
  digitalWrite(motor1Pin1, HIGH);            // Мотор 1 назад
  digitalWrite(motor1Pin2, LOW);
  digitalWrite(motor2Pin1, HIGH);  // Мотор 2 вперед
  digitalWrite(motor2Pin2, LOW);
}

// Функция для разворота робота на заданный угол (в градусах)
// Если угол отрицательный, поворачиваем против часовой стрелки
void turnByAngle(float targetAngle) {

  bool isClockwise = targetAngle > 0;  // Проверяем, должен ли робот поворачиваться по часовой стрелке

  // Рассчитываем сколько импульсов нужно для поворота на заданный угол
  float radius = wheelBase / 2.0;                                                 // Радиус поворота робота
  float arcLength = 3.14159 * radius * (targetAngle / 180.0);                     // Длина дуги для поворота на targetAngle
  float distancePerPulse = (wheelDiameter * 3.14159) / totalCountsPerRevolution;  // Расстояние, которое проезжает робот за один импульс
  int targetImpulse = arcLength / distancePerPulse;                               // Количество импульсов, которое необходимо для поворота

  // Сбрасываем значения энкодеров
  encoderLPos = 0;
  encoderRPos = 0;

  delay(500);
  // Даем роботу время на старт
  drive(250, 250);  // Начинаем движение вперед
  // Даем роботу несколько секунд для стабилизации
  delay(10);

  // Начинаем поворот
  if (isClockwise) {
    turnClockwise();  // Поворот по часовой стрелке
  } else {
    turnCounterClockwise();  // Поворот против часовой стрелки
  }

  // Ожидаем, пока угол поворота не будет достигнут
  if (isClockwise) {
    // Поворот по часовой стрелке, проверяем, пока импульсы не достигнут целевого значения
    while (encoderLPos < targetImpulse && encoderRPos < targetImpulse) {
      delay(10);  // Задержка для стабилизации
    }
  } else {
    // Поворот против часовой стрелки, проверяем, пока импульсы не уменьшатся до целевого отрицательного значения
    while (encoderLPos >= targetImpulse && encoderRPos >= targetImpulse) {
      delay(10);  // Задержка для стабилизации
    }
  }

  // Останавливаем робота
  stopMotors();
  Serial.println("Turn complete");
  // Сбрасываем значения энкодеров
  encoderLPos = 0;
  encoderRPos = 0;
  // Даем роботу несколько секунд для стабилизации
  delay(500);
}

// ------------------- Вспомогательная: ограничение 0..255 -------------------
static inline int clamp255(int x) {
  if (x < 0) return 0;
  if (x > 255) return 255;
  return x;
}

// ------------------- Простой PD-регулятор для линии -------------------
// читает 8 каналов Octoliner, игнорирует канал #0, считает центроид по 1..7,
// формирует PWM вокруг базовых speedL/speedR и вызывает drive(left, right).
void PD(float PDspeed, float kp, float kd) {
  uint16_t s[8];

  octoliner.setSensitivity(205);

  // 1) Считываем 8 каналов
  for (uint8_t i = 0; i < 8; ++i) {
    s[i] = (uint16_t)octoliner.analogRead(i);
  }

  // 2) Нормализуем в "черноту" 0..1
  float w[8];
  float sumW = 0.0f;
  for (int i = 0; i < 8; ++i) {
    float nv = ((float)s[i] - WHITE) / (BLACK - WHITE);
    if (nv < 0.0f) nv = 0.0f;
    if (nv > 1.0f) nv = 1.0f;
    w[i] = nv;
  }

  // 3) Датчик #0 неисправен — игнорируем
  //w[0] = 0.0f;

  // 4) Центроид по датчикам 1..7; координаты: -3..+3 (i-4)
  float posNum = 0.0f;
  for (int i = 1; i < 8; ++i) {
    float coord = (float)(i - 4);  // -3,-2,-1,0,1,2,3
    posNum += w[i] * coord;
    sumW += w[i];
  }

  /*/ 5) Если линию плохо видим — едем прямо базовыми скоростями
  if (sumW < SUMW_MIN) {
    drive(clamp255(speed), clamp255(speed));
    return;
  }*/

  // 6) Ошибка и PD
  float pos = posNum / sumW;              // позиция [-3..+3], 0 — центр
  int proportional = (int)(-pos * 1000);  // масштаб ×1000 для удобных kp/kd
  int derivative = proportional - last_proportional;
  last_proportional = proportional;

  float power_diff = proportional * kp + derivative * kd;

  // 7) Выходы: вокруг базовых speedL/speedR
  int leftPWM = clamp255(PDspeed + (int)power_diff);
  int rightPWM = clamp255(PDspeed - (int)power_diff);

  drive(leftPWM, rightPWM);
}

void PD_White(float PDspeed, float kp, float kd) {
  uint16_t s[8];

  octoliner.setSensitivity(205);

  // 1) Считываем 8 каналов
  for (uint8_t i = 0; i < 8; ++i) {
    s[i] = (uint16_t)octoliner.analogRead(i);
  }

  // 2) Нормализуем в "белизну" (обратная логика)
  float w[8];
  float sumW = 0.0f;
  for (int i = 0; i < 8; ++i) {
    // теперь "1" означает белое, "0" — чёрное
    float nv = 1.0f - ((float)s[i] - WHITE) / (BLACK - WHITE);
    if (nv < 0.0f) nv = 0.0f;
    if (nv > 1.0f) nv = 1.0f;
    w[i] = nv;
  }

  // 3) Датчик #0 неисправен — игнорируем
 // w[0] = 0.0f;

  // 4) Центроид по датчикам 1..7; координаты: -3..+3 (i-4)
  float posNum = 0.0f;
  for (int i = 1; i < 8; ++i) {
    float coord = (float)(i - 4);  // -3,-2,-1,0,1,2,3
    posNum += w[i] * coord;
    sumW += w[i];
  }

  /*/ 5) Если линию плохо видим — едем прямо базовыми скоростями
  if (sumW < SUMW_MIN) {
    drive(clamp255(speed), clamp255(speed));
    return;
  }*/

  // 6) Ошибка и PD
  float pos = posNum / sumW;              // позиция [-3..+3], 0 — центр
  int proportional = (int)(-pos * 1000);  // масштаб ×1000 для удобных kp/kd
  int derivative = proportional - last_proportional;
  last_proportional = proportional;

  float power_diff = proportional * kp + derivative * kd;

  // 7) Выходы: вокруг базовых speedL/speedR
  int leftPWM = clamp255(PDspeed + (int)power_diff);
  int rightPWM = clamp255(PDspeed - (int)power_diff);

  drive(leftPWM, rightPWM);
}

void display_print(String text, float duration) {
  display_setup();
  Serial.println(text);
  display_setup();
  myOLED.print(text, CENTER, 30);
  myOLED.update();
  delay(duration);
  myOLED.clrScr();
}

void InverseLine_Forward(float PDspeed, float KP, float KD) {
  uint16_t s[8];
  bool NotCrossroad = true;
  int blackCount = 0;
  display_setup();

  octoliner.setSensitivity(205);

  while (NotCrossroad) {
    for (uint8_t i = 0; i < 8; ++i) {
      s[i] = (uint16_t)octoliner.analogRead(i);
    }

    while (s[0] + s[7] > 3000) {
      PD_White(PDspeed, KP, KD);
      for (uint8_t i = 0; i < 8; ++i) {
        s[i] = (uint16_t)octoliner.analogRead(i);
      }
    }

    stopMotors();
    delay(200);
    driveByAngle(10);

    for (uint8_t i = 0; i < 8; ++i) {
      s[i] = (uint16_t)octoliner.analogRead(i);
    }

    while (s[0] + s[7] < 1500) {
      PD(PDspeed, KP, KD);

      int blackCount = 0;
      for (uint8_t i = 0; i < 8; ++i) {
        s[i] = (uint16_t)octoliner.analogRead(i);
        if (s[i] > 800) blackCount++;  // датчик "на чёрном"
      }

      if (blackCount >= 8) {
        stopMotors();
        NotCrossroad = false;
      }
    }

    stopMotors();
    delay(200);
    driveByAngle(10);
  }
}

// Функция для работы PD-регулятора состановкой на перекрёстке
void PDX(float PDspeed, float KP, float KD) {
  uint16_t s[8];
  bool NotCrossroad = true;

  while (true) {
    // 1) Считываем датчики
    int blackCount = 0;
    for (uint8_t i = 0; i < 8; ++i) {
      s[i] = (uint16_t)octoliner.analogRead(i);
      if (s[i] > 850) blackCount++;  // датчик "на чёрном"
    }

    // 2) Проверка на перекрёсток (>=5 датчиков чёрных подряд)
    if (blackCount >= 7) {
      stopMotors();
      Serial.println("CROSSROAD FOUND!");
      display_setup();
      myOLED.print("crossroad found!", CENTER, 30);
      myOLED.update();
      delay(200);
      myOLED.clrScr();
      NotCrossroad = false;
    }

    // 3) Едем PD
    PD(PDspeed, KP, KD);
    delay(5);  // чтоб не грузить проц
  }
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

    // ---------- 2. Нормализация ----------
    float w[8];
    float sumW = 0.0f;
    for (int i = 0; i < 8; ++i) {
      float nv = ((float)s[i] - WHITE) / (BLACK - WHITE);
      if (nv < 0.0f) nv = 0.0f;
      if (nv > 1.0f) nv = 1.0f;
      w[i] = nv;
    }

    // ---------- 3. Центроид ----------
    w[0] = 0.0f;  // если 0-й датчик глючит
    float posNum = 0.0f;
    for (int i = 1; i < 8; ++i) {
      float coord = (float)(i - 4);  // -3..+3
      posNum += w[i] * coord;
      sumW += w[i];
    }

    if (sumW < SUMW_MIN) {
      drive(clamp255(PDspeed), clamp255(PDspeed));  // если линия потеряна
      continue;
    }

    // ---------- 4. PD-регулятор ----------
    float pos = posNum / sumW;
    int proportional = (int)(-pos * 1000);
    int derivative = proportional - last_proportional;
    last_proportional = proportional;

    float power_diff = proportional * kp + derivative * kd;

    int leftPWM = clamp255(PDspeed + (int)power_diff);
    int rightPWM = clamp255(PDspeed - (int)power_diff);

    drive(leftPWM, rightPWM);
  }

  // ---------- 5. Стоп ----------
  stopMotors();
}
// Функция для чтения значений с линейки и вывод на экран
void readAllSensors() {
  for (int i = 0; i < 8; i++) {
    sensorValues[i] = octoliner.analogRead(i);  // Считывание данных с каждого датчика
  }
  // Отправка значений в Serial Monitor
  Serial.println("Sensor Readings:");
  for (int i = 0; i < 8; i++) {
    Serial.print("Sensor ");
    Serial.print(i + 1);  // Выводим номер датчика
    Serial.print(": ");
    Serial.println(sensorValues[i]);  // Выводим значение с датчика
  }

  // Задержка между чтением данных
  delay(500);  // Пауза 0.5 секунды
}
// Функция для остановки моторов
void stopMotors() {
  drive(0, 0);
}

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

void initialization() {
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

  obstacleSensor.init();
  obstacleSensor.setTimeout(500);
  obstacleSensor.startContinuous();
}

//------------------Octoliner--------------------------------

void octoliner_print() {
  octoliner.setSensitivity(205);
  // Every 0.5 seconds...
  delay(200);

  // ...scan all 8 channels and output
  // the values to Serial Monitor
  for (int i = 7; i >= 0; i--) {
    Serial.print(octoliner.analogRead(i));
    Serial.print("	");  // separate with TABs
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

bool detectObstacle() {
  const int OBSTACLE_DISTANCE = 70; // 70 см
  const int DECREASE_THRESHOLD = 3; // 3 см уменьшение
  const unsigned long TIMEOUT = 3000; // 3 секунды
  
  int initialDist = obstacleSensor.readRangeContinuousMillimeters() / 10;
  
  if (initialDist > OBSTACLE_DISTANCE + 30){
    return false;
  }
  // Немедленное обнаружение
  if (initialDist < 40 && initialDist > 10) {
    return true;
  }
  
  if (initialDist < OBSTACLE_DISTANCE){
    int currentDist = obstacleSensor.readRangeContinuousMillimeters() / 10;
    while (!(initialDist - currentDist > 2)){
      currentDist = obstacleSensor.readRangeContinuousMillimeters() / 10;
      delay(50);
    }
    return true;
  }
}

void firstStage() {
  octoliner.setSensitivity(205);
  /*
  GoToBl();
  stopMotors();
  delay(2000);
  PDEncoder(40, 3, 30, 8500);
  stopMotors();
  */
  delay(200);
  if (detectObstacle()){
    turnByAngle(-90);
    driveByAngle(1440);
    turnByAngle(90);
    GoToBl();
  }
  else{
    PDEncoder(200, 1, 10, 2600);
  }
  delay(2000);
  PDEncoder(100, 1.3, 13, 3000);
  if (detectObstacle()){
    turnByAngle(90);
    driveByAngle(1440);
    turnByAngle(-90);
    GoToBl();
  }
  else{
    PDEncoder(200, 1, 10, 1000);
  }
  PDEncoder(250, 1.3, 13, 3000);
  delay(200);
  PDX(100, 1.4, 14);
}

void Kegli(){
  //открыть захват
  GoToBl();
  driveByAngle(100);
  turnByAngle(-50);
  for (int i = 0; i <= 4; i++){
    GoToBl();
    driveByAngle(150, false);
    turnByAngle(30);
  }
  driveByAngle(300);
  turnByAngle(20);
  for (int i = 0; i <= 4; i++){
    GoToBl();
    driveByAngle(300, false);
    turnByAngle(30);
  }
}

//-------------------ОСНОВНАЯ--ПРОГРАММА----------------------------

void setup() {
  initialization();
  Serial.begin(115200);
  octoliner.begin();
  display_setup();
  
  firstStage();
}

void loop() {
  //
}