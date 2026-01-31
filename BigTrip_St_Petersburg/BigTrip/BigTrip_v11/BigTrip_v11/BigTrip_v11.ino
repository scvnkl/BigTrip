#include <math.h>
#define NUM_READINGS 10  // Количество значений для усреднения
#include <Wire.h>
#include <Adafruit_VL53L0X.h>
#include <Octoliner.h>
#include <OLED_I2C.h>
#include <MPU6050_light.h>
#include <I2Cdev.h>

// Датчик VL53L0X
Adafruit_VL53L0X lox = Adafruit_VL53L0X();
Octoliner octoliner;
OLED myOLED(A15, A14);
MPU6050 mpu(Wire);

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

float speed = 0;


// ------------------- Нормализация Octoliner -------------------
// Под твои измерения: белое ~50–70, чёрное ~900–1000
static const float WHITE = 60.0;     // уровень «белого»
static const float BLACK = 950.0;    // уровень «чёрного»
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
int last_proportional = 0;


//----------Гироскоп и акселерометр-------------------------//
// Для интеграции гироскопа
float yaw = 0;  
unsigned long lastTime = 0;

// Для фильтрации
#define GYRO_SENS 131.0   // Чувствительность гироскопа (для диапазона ±250°/с)
#define DT (0.01)         // шаг по времени (10 мс)

//----------------------------------Все функции--------------------------------------------//


//----------Функции для MPU6050----------//
void updateYaw() {
  // Время
  unsigned long now = millis();
  float dt = (now - lastTime) / 1000.0;
  lastTime = now;

  // Читаем гироскоп
  //mpu.update();
  //float gyroZ = mpu.getGyroZ();  // скорость вокруг оси Z (°/с)

  // Интегрируем угол
  //yaw += gyroZ * dt;
}

// ------------------- Сброс угла -------------------
void resetYaw() {
  yaw = 0;
  lastTime = millis();
}
//----------Конец функций для MPU605----------//



//----------Функции для дисплея OLED 0.96"----------//
void display_setup() {
  myOLED.begin();
  myOLED.setFont(SmallFont);
  myOLED.clrScr();
}
//----------Конец функций для дисплея----------//



//----------Функции для моторов----------//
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

// Функция для проезда заданного угла (градусы)
void driveByAngle(float targetAngle, float speed) {
  delay(10);  // Даем роботу время на старт

  if (targetAngle > 0) {
    while(true);
  }

  stopMotors();  // Останавливаем моторы, когда достигнут угол
  delay(500);  // Даем роботу несколько секунд для стабилизации
}


// Функция поворота
void RotateByAngle(float angle, int direction, int speed) {
  mpu.update();
  float startYaw = mpu.getAngleZ();
  float targetYaw = startYaw + angle * direction;

  // Нормализация в пределах -180..180
  if (targetYaw > 180) targetYaw -= 360;
  if (targetYaw < -180) targetYaw += 360;

  while (true) {
    mpu.update();
    yaw = mpu.getAngleZ();

    float diff = targetYaw - yaw;

    // Приводим разницу к диапазону -180..180
    if (diff > 180) diff -= 360;
    if (diff < -180) diff += 360;

    // Если достигли угла (точность 2°)
    if (abs(diff) < 2) break;

    // Крутим
    if (direction == 1) {
      drive(speed, -speed);  // по часовой
    } else {
      drive(-speed, speed);  // против часовой
    }
  }

  // Остановка моторов
  stopMotors();
}

bool checkMPU6050(uint8_t address) {
  Wire.beginTransmission(address);
  return (Wire.endTransmission() == 0); // 0 = устройство отвечает
}

void MpuCalibrate() {
  Wire.begin();

  if (!checkMPU6050(0x68)) {
    Serial.println("MPU6050 not found!");
    display_print("MPU6050 not found!", 100);
    while (1); // стоп
  }

  byte status = mpu.begin();
  Serial.print("MPU6050 status: ");
  Serial.println(status);

  Serial.println("Калибровка гироскопа...");
  display_print("Giro calibrate", 100);
  delay(1000);
  mpu.calcOffsets();  // калибровка
  Serial.println("Калибровка завершена!");
  display_print("Giro calibrate end!", 100);
}


// Функция для движения робота прямо до черной линии, когда все датчики (кроме 4-го) увидят значения больше 900
void GoToBl() {
  // Пока не все датчики не увидели черную линию, двигаемся вперед
  while (true) {
    bool allSensorsDetected = true;

    // Чтение значений с датчиков
    for (int i = 0; i < 8; i++) {
      if (i == 3) continue;  // Пропускаем 4-й датчик (индекс 3)

      sensorValues[i] = octoliner.analogRead(i);


      // Проверка, если хотя бы один датчик не видит черную линию
      if (sensorValues[i] < 900) {
        allSensorsDetected = false;
        break;  // Прерываем цикл, так как хотя бы один датчик не увидел линию
      }
    }

    // Если все датчики увидели черную линию, останавливаем движение
    if (allSensorsDetected) {
      stopMotors();
      Serial.println("All sensors detected the black line. Stopping.");
      break;
    }

    // Если не все датчики увидели черную линию, продолжаем двигаться вперед
    drive(250, 250);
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

// ------------------- Общая функция ПД-регулятора -------------------
// mode = 0 → чёрная линия (чернота)
// mode = 1 → белая линия (обратная логика)
void PDController(float PDspeed, float kp, float kd, int mode) {
  uint16_t s[8];
  octoliner.setSensitivity(205);
  
  // Считываем
  for (uint8_t i = 0; i < 8; ++i) s[i] = (uint16_t)octoliner.analogRead(i);

  float w[8];
  float sumW = 0.0f;
  float posNum = 0.0f;

  for (int i = 0; i < 8; ++i) {
    float nv;
    if (mode == 0) {
      // Черная линия: 1=чёрное, 0=белое
      nv = ((float)s[i] - WHITE) / (BLACK - WHITE);
    } else {
      // Белая линия: 1=белое, 0=чёрное
      nv = 1.0f - ((float)s[i] - WHITE) / (BLACK - WHITE);
    }
    nv = constrain(nv, 0.0f, 1.0f);
    w[i] = nv;
  }

  // Центроид: координаты -3.5..+3.5
  for (int i = 0; i < 8; ++i) {
    float coord = (float)i - 3.5f;
    posNum += w[i] * coord;
    sumW += w[i];
  }

  if (sumW < SUMW_MIN) {
    drive(clamp255(PDspeed), clamp255(PDspeed)); // линия потеряна
    return;
  }

  float pos = posNum / sumW;
  int proportional = (int)(-pos * 50);
  int derivative = proportional - last_proportional;
  last_proportional = proportional;

  float power_diff = proportional * kp + derivative * kd;

  int leftPWM = (PDspeed + (int)power_diff);
  int rightPWM = (PDspeed - (int)power_diff);

  leftPWM = constrain(leftPWM, -255, 255);
  rightPWM = constrain(rightPWM, -255, 255);

  drive(leftPWM, rightPWM);
}

// Упрощённые вызовы
void PD(float PDspeed, float kp, float kd) {
  PDController(PDspeed, kp, kd, 0); // чёрная линия
}

void PD_White(float PDspeed, float kp, float kd) {
  PDController(PDspeed, kp, kd, 1); // белая линия
}

void display_print(String text, float duration) {
  display_setup();
  Serial.println(text);
  //display_setup();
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

    while (s[0] + s[7] > 1500) {
      PD_White(PDspeed, KP, KD);
      for (uint8_t i = 0; i < 8; ++i) {
        s[i] = (uint16_t)octoliner.analogRead(i);
      }
    }

    stopMotors();
    //drive(-50, -50);
    delay(20);
    driveByAngle(10, 100);

    for (uint8_t i = 0; i < 8; ++i) {
      s[i] = (uint16_t)octoliner.analogRead(i);
    }

    while (s[0] + s[7] < 1500) {
      PD(PDspeed, KP, KD);

      int blackCount = 0;
      for (uint8_t i = 0; i < 8; ++i) {
        s[i] = (uint16_t)octoliner.analogRead(i);
        if (s[i] > 600) blackCount++;  // датчик "на чёрном"
      }

      if (blackCount >= 8) {
        stopMotors();
        //display_print("crossroad found!", 200);
        NotCrossroad = false;
      }
    }

    stopMotors();
    //drive(-50, -50);
      delay(20);
      driveByAngle(10, 100);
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
    if (blackCount >= 8) {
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
  drive(0, 0);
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
    // 3) Центроид по датчикам 0..7; координаты: -3.5..+3.5
    float posNum = 0.0f;
    for (int i = 0; i < 8; ++i) {
      float coord = (float)i - 3.5f;  // 0→-3.5, 7→+3.5
      posNum += w[i] * coord;
      sumW += w[i];
    }

    if (sumW < SUMW_MIN) {
      drive(clamp255(PDspeed), clamp255(-PDspeed));  // если линия потеряна
      continue;
    }

    // ---------- 4. PD-регулятор ----------
    float pos = posNum / sumW;
    int proportional = (int)(-pos * 1000);
    int derivative = proportional - last_proportional;
    last_proportional = proportional;

    float power_diff = proportional * kp + derivative * kd;

    int leftPWM = (PDspeed + (int)power_diff);
    int rightPWM = (PDspeed - (int)power_diff);

    leftPWM = constrain(leftPWM, -255, 255);
    rightPWM = constrain(rightPWM, -255, 255);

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

void initializationMotor() {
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

//------------------Octoliner--------------------------------

void octoliner_autocalibrate() {
  byte optimal;
  Serial.begin(115200);
  octoliner.begin();

  delay(1000);

  octoliner.optimizeSensitivityOnBlack();
  optimal = octoliner.getSensitivity();
  Serial.print(optimal);
}

void octoliner_print() {
  octoliner.setSensitivity(174);
  // Every 0.5 seconds...
  delay(200);

  // ...scan all 8 channels and output
  // the values to Serial Monitor
  for (int i = 7; i > 0; i--) {
    Serial.print(octoliner.analogRead(i));
    Serial.print("	");  // separate with TABs
  }

  Serial.println();  // line feed at the end
}

void SenSum() {
  octoliner.setSensitivity(205);
  Serial.begin(115200);
  octoliner.begin();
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

void firstStage() {
  octoliner.setSensitivity(205);
  PDEncoder(30, 1.15, 20, 8500);
  delay(2000);
  PDEncoder(100, 1.3, 13, 2000);
  delay(2000);

  PDEncoder(250, 1.3, 13, 3000);
  delay(200);
  PDX(100, 1.4, 14);
}


//-------------------ОСНОВНАЯ--ПРОГРАММА----------------------------

void setup() {
  initializationMotor();
  Serial.begin(115200);
  //octoliner.setSensitivity(205);
  // Инициализация Octoliner (важно для чтения датчиков)
  octoliner.begin();
  //display_setup();
  //MpuCalibrate();

  //display_print("start", 1000);
  //InverseLine_Forward(120, 2, 8);
  firstStage();
  //drive(100, 100);
  //RotateByAngle(90, 1, 150);
  //PDX(100, 2, 8);
  //display_print("stop", 1000);
  //InverseLine_Forward(70, 1.15, 13);
}

void loop() {
  //octoliner_print();
  //SenSum();
  
}