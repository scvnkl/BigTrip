#include <math.h>
#define NUM_READINGS 10  // Количество значений для усреднения
#include <Wire.h>
#include <Adafruit_VL53L0X.h>
#include <Octoliner.h>
#include <OLED_I2C.h>

// Датчик VL53L0X
Adafruit_VL53L0X lox = Adafruit_VL53L0X();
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


// ====== ПАРАМЕТРЫ ДЛЯ Устойчивой детекции и инверсии ======
const float SUMW_MIN_LOCAL = 0.18f;   // если суммарной "черноты"/"белизны" ниже — считаем, что линия слабо видна
const float HYST = 0.05f;             // гистерезис для переключения режимов
const int CROSS_THRESHOLD = 7;        // сколько датчиков должны показывать "чёрное" чтобы считать перекрестком (0..8)
const int CROSS_CONFIRM = 2;          // количество подряд кадров для подтверждения перекрёстка
const int SAMPLE_DELAY_MS = 6;        // задержка между циклами чтения, чтобы не грузить MCU


//----------------------------------Все функции--------------------------------------------//
// ====== Вспомогательные: чтение и нормализация ======
void readRawSensors(uint16_t s[8]) {
  for (uint8_t i = 0; i < 8; ++i) {
    s[i] = (uint16_t)octoliner.analogRead(i);
  }
}

// нормализует в "черноту" 0..1 по WHITE/BLACK, возвращает sumW
float normalizeBlackness(uint16_t s[8], float w_out[8]) {
  float sumW = 0.0f;
  for (int i = 1; i < 8; ++i) {  // начинаем с i=1
    float nv = ((float)s[i] - WHITE) / (BLACK - WHITE);
    if (nv < 0.0f) nv = 0.0f;
    if (nv > 1.0f) nv = 1.0f;
    w_out[i] = nv;
    sumW += nv;
  }
  w_out[0] = 0.0f; // гарантированно не используем
  return sumW;
}

// нормализует в "белизну" 0..1 (инвертированный)
float normalizeWhiteness(uint16_t s[8], float w_out[8]) {
  float sumW = 0.0f;
  for (int i = 1; i < 8; ++i) {  // начинаем с i=1
    float nv = 1.0f - ((float)s[i] - WHITE) / (BLACK - WHITE);
    if (nv < 0.0f) nv = 0.0f;
    if (nv > 1.0f) nv = 1.0f;
    w_out[i] = nv;
    sumW += nv;
  }
  w_out[0] = 0.0f;
  return sumW;
}

// считает количество датчиков у которых raw > threshold
int countBlack(uint16_t s[8], int threshold) {
  int cnt = 0;
  for (int i = 1; i < 8; ++i) {  // начинаем с i=1
    if (s[i] > threshold) cnt++;
  }
  return cnt;
}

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

// Функция для проезда заданного угла (градусы)
void driveByAngle(float targetAngle) {

  delay(500);
  // Даем роботу время на старт
  drive(250, 250);  // Начинаем движение вперед
  // Даем роботу несколько секунд для стабилизации
  delay(10);

  // Задаем начальные значения
  float currentAngleL = angleL;
  float currentAngleR = angleR;

  // Продолжаем движение, пока не достигнем заданного угла
  while (currentAngleL < targetAngle && currentAngleR < targetAngle) {
    currentAngleL = (float(encoderLPos) / totalCountsPerRevolution) * 360;
    currentAngleR = (float(encoderRPos) / totalCountsPerRevolution) * 360;

    // Добавим небольшую задержку для предотвращения перегрузки процессора
    delay(10);
  }

  // Останавливаем моторы, когда достигнут угол
  stopMotors();
  // Даем роботу несколько секунд для стабилизации
  delay(500);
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

// ------------------- Простой PD-регулятор для линии -------------------
// читает 8 каналов Octoliner, игнорирует канал #0, считает центроид по 1..7,
// формирует PWM вокруг базовых speedL/speedR и вызывает drive(left, right).
// === PD для ЧЁРНОЙ линии на БЕЛОМ фоне ===
void PD(int speed, float Kp, float Kd) {
  uint16_t s[8];
  float w[8];
  readRawSensors(s);
  float sumW = normalizeBlackness(s, w);

  // считаем центроид по рабочим датчикам (1..7)
  float sum = 0;
  float weighted = 0;
  for (int i = 1; i < 8; i++) {
    weighted += (i - 1) * w[i];  // i-1, чтобы 1-й датчик стал "0", 7-й → "6"
    sum += w[i];
  }

  float position;
  if (sum != 0) {
    position = weighted / sum;
  } else {
    // если линия потеряна — берём последнее значение
    position = (last_proportional >= 0) ? 6.0 : 0.0;
  }

  // PD-регулятор
  float proportional = position - 3.0;  // теперь диапазон 0..6, центр = 3
  float derivative = proportional - last_proportional;
  last_proportional = proportional;

  float powerDiff = proportional * Kp + derivative * Kd;

  int leftPower = clamp255(speed + powerDiff);
  int rightPower = clamp255(speed - powerDiff);
  drive(leftPower, rightPower);
}


// === PD для БЕЛОЙ линии на ЧЁРНОМ фоне ===
void PD_White(int speed, float Kp, float Kd) {
  uint16_t s[8];
  float w[8];
  readRawSensors(s);
  float sumW = normalizeWhiteness(s, w);

  // считаем центроид по рабочим датчикам (1..7)
  float sum = 0;
  float weighted = 0;
  for (int i = 1; i < 8; i++) {
    weighted += (i - 1) * w[i];  // сдвиг как и выше
    sum += w[i];
  }

  float position;
  if (sum != 0) {
    position = weighted / sum;
  } else {
    position = (last_proportional >= 0) ? 6.0 : 0.0;
  }

  float proportional = position - 3.0;
  float derivative = proportional - last_proportional;
  last_proportional = proportional;

  float powerDiff = proportional * Kp + derivative * Kd;

  int leftPower = clamp255(speed + powerDiff);
  int rightPower = clamp255(speed - powerDiff);
  drive(leftPower, rightPower);
}


void display_print(String text, float duration){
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
  float wBlack[8];
  float wWhite[8];

  bool modeIsBlackLine = true; // true — линия чёрная на белом фоне, false — белая на чёрном фоне
  int crossConfirm = 0;

  display_setup();
  display_print("in Inverse", 200);

  // В setup() лучше сделать один раз, но можно и здесь
  octoliner.setSensitivity(205);

  // Определим стартовый режим
  readRawSensors(s);
  float sumBlack = normalizeBlackness(s, wBlack);
  float sumWhite = normalizeWhiteness(s, wWhite);
  if (sumWhite > sumBlack * 1.5f) modeIsBlackLine = false;
  else modeIsBlackLine = true;

  while (true) {
    // Читаем датчики
    readRawSensors(s);
    sumBlack = normalizeBlackness(s, wBlack);
    sumWhite = normalizeWhiteness(s, wWhite);

    // Считаем сколько датчиков реально видят чёрное
    int blackCntRaw = countBlack(s, 850);

    // --- Переключение режимов ---
    if (modeIsBlackLine) {
      // переход в "белая линия"
      if (sumWhite > sumBlack * 1.5f && blackCntRaw < 3 && sumWhite > SUMW_MIN_LOCAL) {
        modeIsBlackLine = false;
        last_proportional = 0;
        display_print("-> WHITE line", 120);
        delay(80);
      }
    } else {
      // возврат в "чёрная линия"
      if (sumBlack > sumWhite * 1.2f && sumBlack > SUMW_MIN_LOCAL) {
        modeIsBlackLine = true;
        last_proportional = 0;
        display_print("-> BLACK line", 120);
        delay(80);
      }
    }

    // --- Движение по PD ---
    if (modeIsBlackLine) {
      if (sumBlack < SUMW_MIN_LOCAL) {
        // линия плохо видна — едем прямо
        drive(clamp255((int)PDspeed), clamp255((int)PDspeed));
      } else {
        PD(PDspeed, KP, KD);
      }
    } else {
      if (sumWhite < SUMW_MIN_LOCAL) {
        drive(clamp255((int)PDspeed), clamp255((int)PDspeed));
      } else {
        PD_White(PDspeed, KP, KD);
      }
    }

    // --- Проверка перекрёстка ---
    if (blackCntRaw >= 6) {   // >=6 из 7 рабочих датчиков
      crossConfirm++;
    } else {
      crossConfirm = 0;
    }

    if (crossConfirm >= 3) {  // три кадра подряд
      stopMotors();
      display_print("crossroad!", 300);
      delay(50);
      break;
    }

    delay(10); // пауза между циклами
  }
}


void InverseLine_Forward1() {
  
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
  uint16_t s[8];
  float sensorsSum = 0;

  while (true) {
    sensorsSum = 0;
    octoliner_print();
    for (uint8_t i = 1; i < 8; ++i) {

      s[i] = (uint16_t)octoliner.analogRead(i);
      sensorsSum = sensorsSum + s[i];
    }
    Serial.println(sensorsSum);


    delay(200);
  }
}

void firstStage() {
  octoliner.setSensitivity(205);
  PDEncoder(70, 1.15, 13, 8500);
  delay(2000);
  PDEncoder(100, 1.3, 13, 3000);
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
  display_setup();
  
  display_print("start", 1000);
  InverseLine_Forward(90, 28, 15);
  display_print("stop", 1000);
  //InverseLine_Forward(70, 1.15, 13);
  // Тест из твоего примера: 3 секунды вперёд — стоп
  // drive(100, 100);
  //delay(1000);
  // drive(0, 0);
  //SenSum();
  //PDX(KP, KD);
  //PDX(KP, KD);

  //firstStage();
  //
  /*display_setup();
  myOLED.print("start", CENTER, 30);
  myOLED.update();
  delay(200);
  myOLED.clrScr();

  ;

  display_setup();
  myOLED.print("stop", CENTER, 30);
  myOLED.update();
  delay(200);
  myOLED.clrScr();*/
}

void loop() {
  //octoliner_print();
  //SenSum();
  //PD_White(50, KP, KD);
}