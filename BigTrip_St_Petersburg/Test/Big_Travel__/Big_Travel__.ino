#include <math.h>
#define NUM_READINGS 10  // Количество значений для усреднения
#include <Wire.h>
#include <Adafruit_VL53L0X.h>

// Датчик VL53L0X
Adafruit_VL53L0X lox = Adafruit_VL53L0X();
//------------------------Для работы с моторами----------------------------------------------//
// Определение пинов для моторов
const int motor1Pin1 = 12;  // IN1 для мотора 1
const int motor1Pin2 = 11;   // IN2 для мотора 1
const int motor2Pin1 = 10;   // IN3 для мотора 2
const int motor2Pin2 = 9;   // IN4 для мотора 2
const int motorSpeedPin1 = 13;  // ENA для мотора 1
const int motorSpeedPin2 = 8;  // ENB для мотора

const int speedL = 153; //скорость левого колеса
const int speedR = 150; //скорость правого колеса 

float speed = 0;

// Объявление переменной для скорости нашего робота
float max = 250;

//----------------------Физические параметры робота-------------------------------------------//
// Параметры колес
float wheelBase = 170.0;  // Колесная база робота в мм
float wheelDiameter = 66.0;  // Диаметр колеса в мм

//--------------------------Датчик расстояния------------------------------------------------//
// Определение пинов для датчиков Sharp 2Y0A21
const int sensorPinF = A8;  // Пин для подключения датчика Sharp 2Y0A21 передний
const int sensorPinL = A9;  // Пин для подключения датчика Sharp 2Y0A21 левый
const int sensorPinR = A10; // Пин для подключения датчика Sharp 2Y0A21 правый

// PID параметры
float KP = 0.3;  // Пропорциональный коэффициент
float KD = 1;  // Дифференциальный коэффициент // Объявление переменных для коэффициентов PD-регулятора
float degree = 0;

#define FIRST_FILTRE 550         // Первый фильтр значений
#define SECOND_FILTRE 110        // Второй фильтр значений

// Переменные для PID
float previousErrorDist = 0;  // Предыдущая ошибка
float integralDist = 0;  // Интегральная ошибка


//--------------Для движения вдоль стены-----------------------------------------------------//

// Параметры ПД-регулятора
float KPWall = 3;  // Пропорциональный коэффициент
float KDWall = 15;  // Дифференциальный коэффициент

// Целевая дистанция от стены в миллиметрах
float targetDistance = 110.0;  // 11 см

// Переменная для хранения последней ошибки (для дифференциальной компоненты)
float lastErrorWall = 0.0;

//--------------------------Для работы с энкодером-------------------------------------------//
// Левый энкодер
const int encoderLPinA = 18;  // Пин для сигнала A (цифровой пин)
const int encoderLPinB = 19;  // Пин для сигнала B (цифровой пин)

// Правый энкодер
const int encoderRPinA = 2;   // Пин для сигнала A (цифровой пин)
const int encoderRPinB = 3;   // Пин для сигнала B (цифровой пин)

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

float dist = 0; //растояние для ожидания препятствия
float distold = 0; // расстояние для ожидания препятствия
int flag = 0;
//--------------------------Для работы с датчиком линии-------------------------------------------//

// Массив пинов для датчиков линии
const int sensors[] = {A0, A1, A2, A3, A4, A5, A6, A7};
int sensorValues[8];  // Массив для хранения значений с датчиков

//-------Для езды по черной линии---------------------------//
float lastError;
float _lastPosition;
float leftSpeed, rightSpeed;
int last_proportional;

int calibratedMinimum[8];
int calibratedMaximum[8];
int sensorMin[8];
int sensorMax[8];

// Пороговое значение для определения черной линии
const int threshold = 900;  // Порог для черной линии

//----------------------------------Все функции--------------------------------------------//

// Функция для остановки моторов
void stopMotors() {
  drive(-1,-1);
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

      sensorValues[i] = analogRead(sensors[i]);
      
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
  analogWrite(motorSpeedPin1, speedL-50);  // Скорость мотора 1
  analogWrite(motorSpeedPin2, speedR-50);  // Скорость мотора 2
  digitalWrite(motor1Pin1, LOW);  // Мотор 1 вперед
  digitalWrite(motor1Pin2, HIGH);
  digitalWrite(motor2Pin1, LOW);   // Мотор 2 назад
  digitalWrite(motor2Pin2, HIGH);
}

// Функция для поворота против часовой стрелки
void turnCounterClockwise() {
  analogWrite(motorSpeedPin1, speedL-50);  // Скорость мотора 1
  analogWrite(motorSpeedPin2, speedR-50);  // Скорость мотора 2
  digitalWrite(motor1Pin1, HIGH);  // Мотор 1 назад
  digitalWrite(motor1Pin2, LOW);
  digitalWrite(motor2Pin1, HIGH);   // Мотор 2 вперед
  digitalWrite(motor2Pin2, LOW);
}

// Функция для разворота робота на заданный угол (в градусах)
// Если угол отрицательный, поворачиваем против часовой стрелки
void turnByAngle(float targetAngle) {

  bool isClockwise = targetAngle > 0; // Проверяем, должен ли робот поворачиваться по часовой стрелке

  // Рассчитываем сколько импульсов нужно для поворота на заданный угол
  float radius = wheelBase / 2.0;  // Радиус поворота робота
  float arcLength = 3.14159 * radius * (targetAngle / 180.0);  // Длина дуги для поворота на targetAngle
  float distancePerPulse = (wheelDiameter * 3.14159) / totalCountsPerRevolution;  // Расстояние, которое проезжает робот за один импульс
  int targetImpulse = arcLength / distancePerPulse;  // Количество импульсов, которое необходимо для поворота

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

// Функция для чтения значений с датчика Sharp 2Y0A21

float readSharpDistance(int analogPin) {
  // Считывание значения с аналогового пина
  int sensorValue = analogRead(analogPin);

  // Перевод значения из аналогового диапазона (0-1023) в напряжение (0-5V)
  float voltage = sensorValue * (5.0 / 1023.0);
  
  // Приблизительная калибровка для расстояния (расстояние в см)
  float distance = 27.86 * pow(voltage, -1.15);  // Модифицируйте формулу по вашему усмотрению

  return distance;  // Вернуть значение расстояния
}

//******************ТУТ ВСË ДЛЯ ЕЗДЫ ПО ЧËРНОЙ ЛИНИИ****************************************

// Функция для калибровки линии
void LINE_CALIBRATION() {
  delay(500);
  Serial.println("Start Calibration");
  
  // Инициализация минимальных значений датчиков
  for (int i = 0; i < 8; i++) {
    sensorMin[i] = 4096;
  }

  uint64_t startCalibrationbTime = millis();
  drive(150, -150);
  
  while (millis() < (startCalibrationbTime + 2800)) {
    // Считываем показания с датчиков
    for (int i = 0; i < 8; i++) {
      sensorValues[i] = analogRead(sensors[i]);  // Чтение данных с каждого датчика
      if (sensorValues[i] > sensorMax[i]) {
        sensorMax[i] = sensorValues[i];
      }
      if (sensorValues[i] < sensorMin[i]) {
        sensorMin[i] = sensorValues[i];
      }
    } 
  }
  delay(200);
  drive(0, 0);  // Остановка робота после калибровки

  // Вывод результатов калибровки
  Serial.println("Результаты калибровки:");
  Serial.println("Датчик\tМин\tМакс");
  for (int i = 0; i < 8; i++) {
    Serial.print(i);
    Serial.print("\t");
    Serial.print(sensorMin[i]);
    Serial.print("\t");
    Serial.println(sensorMax[i]);
  }
  Serial.println("Калибровка завершена");
}

// Функция для работы PD-регулятора 
void PD(int speed, float KP, float KD) {
  max = speed;
  unsigned int position = bot_position();
  Serial.println(position);
  delay(10);

  int proportional = ((int)position - 3500);
  int derivative = proportional - last_proportional;
  last_proportional = proportional;

  float power_difference = proportional * KP + derivative * KD;
  leftSpeed = max + power_difference;
  rightSpeed = max - power_difference;

  if (leftSpeed > 255)
    leftSpeed = 255;

  if (rightSpeed > 255)
    rightSpeed = 255;

  drive(rightSpeed, leftSpeed);
}

// Функция для работы PD-регулятора состановкой на перекрёстке
void PDX(int speed, float KP, float KD) {
   // Пока не все датчики не увидели черную линию, двигаемся вперед
  max = speed;
  while (true) {
    bool allSensorsDetected = true;

    // Чтение значений с датчиков
    for (int i = 0; i < 8; i++) {
      if (i == 3) continue;  // Пропускаем 4-й датчик (индекс 3)

      sensorValues[i] = analogRead(sensors[i]);
      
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

    unsigned int position = bot_position();

    int proportional = ((int)position - 3500);
    int derivative = proportional - last_proportional;
    last_proportional = proportional;

    float power_difference = proportional * KP + derivative * KD;
    leftSpeed = max + power_difference;
    rightSpeed = max - power_difference;

    if (leftSpeed > 255)
      leftSpeed = 255;

    if (rightSpeed > 255)
      rightSpeed = 255;

    drive(rightSpeed, leftSpeed);
  }
  stopMotors();
}

void PDEncoder(int speed, float KP, float KD, float targetAngle){
  // Задаем начальные значения
  float currentAngleL = angleL;
  float currentAngleR = angleR;
  
  // Продолжаем движение, пока не достигнем заданного угла
  while (currentAngleL < targetAngle && currentAngleR < targetAngle) {
    currentAngleL = (float(encoderLPos) / totalCountsPerRevolution) * 360;
    currentAngleR = (float(encoderRPos) / totalCountsPerRevolution) * 360;
    
    // Добавим небольшую задержку для предотвращения перегрузки процессора
    max = speed;
    unsigned int position = bot_position();
    Serial.println(position);
    delay(10);

    int proportional = ((int)position - 3500);
    int derivative = proportional - last_proportional;
    last_proportional = proportional;

    float power_difference = proportional * KP + derivative * KD;
    leftSpeed = max + power_difference;
    rightSpeed = max - power_difference;

    if (leftSpeed > 255)
      leftSpeed = 255;

    if (rightSpeed > 255)
      rightSpeed = 255;

    drive(rightSpeed, leftSpeed);
  }
  stopMotors();
}

// Функция для определения положения робота на линии
float bot_position() {
  bool onLine = false;
  uint32_t avg = 0; 
  uint16_t sum = 0; 

  // Чтение значений с датчиков и нормализация значений
  for (int i = 0; i < 8; i++) {
    sensorValues[i] = analogRead(sensors[i]);
    sensorValues[i] = map(sensorValues[i], sensorMin[i], sensorMax[i], i, 1000);
    sensorValues[i] = constrain(sensorValues[i], 0, 1000);
  }

  // Обработка данных с датчиков
  for (uint8_t i = 0; i < 8; i++) {
    uint16_t value = sensorValues[i];

    // Проверка на нахождение линии
    if (value > FIRST_FILTRE) {
      onLine = true;
    }

    // Считаем avg только для отфильтрованных значений
    if (value > SECOND_FILTRE) {
      avg += (uint32_t)value * (i * 1000);
      sum += value;
    }
  }

  // Если мы не на линии
  if (!onLine) {
    // Определение направления движения на основе предыдущей позиции
    if (_lastPosition < (8 - 1) * 1000 / 2) {
      return 0;
    } else {
      return (8 - 1) * 1000;
    }
  }

  _lastPosition = avg / sum;
  return _lastPosition;
}

// Функция для управления моторами
void drive(int leftS, int rightS) {
  int left = leftS; // Инициализация левой скорости
  int right = rightS; // Инициализация правой скорости

  left = constrain(left, -255, 255);   // Ограничение левой скорости в заданном диапазоне
  right = constrain(right, -255, 255); // Ограничение правой скорости в заданном диапазоне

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

// Функция для чтения значений с линейки и вывод на экран
void readAllSensors() {
  for (int i = 0; i < 8; i++) {
    sensorValues[i] = analogRead(sensors[i]);  // Считывание данных с каждого датчика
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

// Функция для получения расстояния с датчика VL53L0X
float getDistance() {
  VL53L0X_RangingMeasurementData_t measure;
  lox.rangingTest(&measure, false);  // false: получаем результат, не выводя логи в сериальный монитор

  if (measure.RangeStatus != 4) {  // Если статус нормальный (4 - ошибка измерения)
    Serial.print(F("Расстояние: "));
    Serial.print(measure.RangeMilliMeter); // Результат в миллиметрах
    Serial.println(F(" мм"));
  } else {
    Serial.println(F("Ошибка измерения"));
  }

  delay(100);  // Задержка перед следующим измерением
  return measure.RangeMilliMeter;
}

// Функция для движения вдоль стены с ПД-регулятором
void moveAlongWall(float KPWall, float KDWall, float targetDistance) {
  // Получаем текущую дистанцию от стены
  float currentDistance = getDistance();

  // Если данные с датчика получены корректно
  if (currentDistance != -1) {
    // Ошибка между целевой и текущей дистанцией
    float error = targetDistance - currentDistance;

    // Разница ошибок для дифференциальной компоненты
    float derivative = error - lastError;

    // Сохраняем текущую ошибку для следующего цикла
    lastError = error;

    // ПД-регулятор: вычисляем корректировку для моторов
    float powerDifference = KPWall * error + KDWall * derivative;

    // Управляем скоростью моторов в зависимости от полученной корректировки
    int leftSpeed = constrain(150 - powerDifference, 0, 255);  // Ограничиваем максимальную скорость
    int rightSpeed = constrain(150 + powerDifference, 0, 255);

  
    // Применяем скорость моторов
    drive(leftSpeed, rightSpeed);
   // Serial.print("Ошибка: ");
   // Serial.println(error); // Результат в миллиметрах
   // Serial.println("Скорости: ");
   // Serial.print(leftSpeed); // Результат в миллиметрах
   // Serial.print(rightSpeed); // Результат в миллиметрах
    // Задержка перед следующим циклом
    delay(10);
  } else {
    Serial.println("Ошибка измерения расстояния.");
  }
}

void initializationSensor(){
  Serial.begin(9600);  // Инициализация серийного порта

  // Инициализация I2C
  Wire.begin();

  // Инициализация датчика
  if (!lox.begin()) {
    Serial.println("Не удалось найти VL53L0X");
    while (1);
  }

  Serial.println("VL53L0X готов");
}

void initializationMotor(){
  // Установка пинов для моторов как выходные
  pinMode(motor1Pin1, OUTPUT);
  pinMode(motor1Pin2, OUTPUT);
  pinMode(motor2Pin1, OUTPUT);
  pinMode(motor2Pin2, OUTPUT);
  pinMode(motorSpeedPin1, OUTPUT);
  pinMode(motorSpeedPin2, OUTPUT);

  // Установка пинов для датчиков как входные
  for (int i = 0; i < 8; i++) {
    pinMode(sensors[i], INPUT);
  }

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

void LeftTurn(){
  turnByAngle(-87);
  driveByAngle(700);
  turnByAngle(87);
  driveByAngle(1020);
  turnByAngle(87);
  GoToBl();
  driveByAngle(100);
  turnByAngle(-87);
}

void RightTurn(){
  turnByAngle(87);
  driveByAngle(700);
  turnByAngle(-87);
  driveByAngle(1020);
  turnByAngle(-87);
  GoToBl();
  driveByAngle(100);
  turnByAngle(87);
}

void align(float KP, float KD){
  unsigned int position = bot_position();
  Serial.println(position);
  delay(10);

  int proportional = ((int)position - 3500);
  int derivative = proportional - last_proportional;
  last_proportional = proportional;

  while ((proportional < -10)|(proportional > 10)){
    unsigned int position = bot_position();
    proportional = ((int)position - 3500);
    derivative = proportional - last_proportional;

    Serial.print("p = ");
    Serial.println(proportional);

    float power_difference = proportional * KP + derivative * KD;

    if (abs(power_difference) > 250){
      power_difference = 250 * power_difference / abs(power_difference);
    }

    if (abs(power_difference) < 30){
      power_difference = 30 * power_difference / abs(power_difference);
    }

    leftSpeed = power_difference;
    rightSpeed = (-1) * power_difference;

    drive(rightSpeed, leftSpeed);

    last_proportional = proportional;
  }
  stopMotors();
}

void WaitObstacle(){
  dist = readSharpDistance(sensorPinF);
  distold = dist;

  while (flag == 0){
    dist = readSharpDistance(sensorPinF);

    if (distold - dist == 2){
      flag = 1;
    };
  };
}

void FirstStage(){
  PDEncoder(250, 0.3, 1, 1800);
  delay(3000);
  
  if (readSharpDistance(sensorPinF) < 60){
    WaitObstacle();
    LeftTurn();
    delay(30);
  }
  else {
    PDEncoder(250, 0.3, 1, 1800);
    delay(30000);
  }

  PDEncoder(250, 0.3, 1, 2000);
  delay(3000);

  if (readSharpDistance(sensorPinF) < 60){
    WaitObstacle();
    RightTurn();
    delay(3000);
  }
  else {
    PDEncoder(250, 0.3, 1, 1500);
    delay(3000);
  }

  PDEncoder(250, 0.3, 1, 2040);
  delay(3000);
  PDX(250, 0.3, 1);
  delay(3000);

  driveByAngle(360);
}

/*void Labirint(){
  while (true) {
    bool allSensorsDetected = true;

    // Чтение значений с датчиков
    for (int i = 0; i < 8; i++) {
      if (i == 3) continue;  // Пропускаем 4-й датчик (индекс 3)

      sensorValues[i] = analogRead(sensors[i]);
      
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
    if (readSharpDistance(sensorPinF) > 10){
      moveAlongWall(3, 15, 50);
    }
    else{
      turnByAngle(-87);
      
    }
  }

  driveByAngle(360);
}
*/

//-------------------ОСНОВНАЯ--ПРОГРАММА----------------------------

void setup() {
  initializationSensor();
  initializationMotor();
  LINE_CALIBRATION();
  align(0.3, 1);
  delay(3000);
  FirstStage();
}

void loop() {
  //
}


