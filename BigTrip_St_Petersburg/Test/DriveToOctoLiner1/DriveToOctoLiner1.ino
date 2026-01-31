// библиотека для работы с модулями I²C
#include <Wire.h>
// библиотека для работы cо сборкой датчиков линии
#include <Octoliner.h>

// создаём объект для работы с датчиками линии
Octoliner octoliner(42);

//==========================StartProgram============================//

//моторы (драйвер моторов L298N):
#define ena 13  // EN1  Motor_A
#define in1 12   // IN1
#define in2 11   // IN2
#define in3 10   // IN3
#define in4 9   // IN4
#define enb 8   // EN2  Motor_B
// Датчики линии:
#define L3 0                                           // левый  самый крайний датчик
#define L2 1                                            // левый  крайний датчик
#define L1 2                                            // левый  cредний датчик
#define R1 5                                            // правый cредний датчик
#define R2 6                                           // правый крайний датчик
#define R3 7                                            // правый самый крайний датчик
int k1 = 2;                                             // коэффициент усиления средних датчиков
int k2 = 6;                                             // коэффициент усиления крайних датчиков
int k3 = 9;                                             // коэффициент усиления самых крайних датчиков

// П
float up;        // пропорциональная составляющая
float kp = 0.3;  // коэффициент пропорциональной составляющей

// И
float ui;              // интегральная составляющая
float ki = 0.01;          // коэффициент интегральной составляющей
int iSum = 0;          // сам интеграл (сумма)
float k_down_i = 0.5;  // коэффициент, уменьшающий интегральную составляющую на каждой итерации

// Д
float ud;                    // дифференциальная составляющая
float kd = 1;              // коэффициент дифференциальной составляющей
int oldErr;                  // значение ошибки, полученной на предыдущей итерации
unsigned long time = 0;      // время получения текущей ошибки
unsigned long pastTime = 0;  // время получения предыдущей ошибки

int maxSpeed = 110;  // максимальная скорость
int err;
int pause = 20;  // время задержки

void setup() {
  for (int i = 3; i <= 13; i++) {
    pinMode(i, OUTPUT);
  }
  // открываем Serial-порт
  Serial.begin(115200);
  // начало работы с модулями I²C
  Wire.begin();
  // начало работы с датчиками линии
  octoliner.begin();
  // выставляем чувствительность фотоприёмников в диапазоне от 0 до 255
  octoliner.setSensitivity(255);
  
  digitalWrite(in1, LOW);
  digitalWrite(in2, HIGH);
  digitalWrite(in3, LOW);
  digitalWrite(in4, HIGH);
}
void loop() {
  err = k1 * ((octoliner.analogRead(L1)) - (octoliner.analogRead(R1))) +  // Приводим показания всех датчиков
        k2 * ((octoliner.analogRead(L2)) - (octoliner.analogRead(R2))) +  // к одинаковому диапазону, вычитаем
        k3 * ((octoliner.analogRead(L3)) - (octoliner.analogRead(R3)));   // из показаний правых показания
  // П                                                                       левых
  up = kp * err;

  // И
  iSum = iSum * k_down_i + err;
  ui = ki * iSum;

  // Д
  time = millis();                               // текущее время
  ud = kd * (err - oldErr) / (time - pastTime);  // de/dt
  oldErr = err;
  pastTime = time;
  float u = up + ui + ud;
  int speeda = map(u, -600, 400, -maxSpeed, maxSpeed); //ПРОВЕРКА ПОСЛЕ КАЖДОЙ КОРРЕКТИРОВКИ КОЭФФИЦИЕНТОВ
  // движение:
  if (speeda < 0)
  {
  analogWrite(ena, maxSpeed + speeda);
  analogWrite(enb, maxSpeed);
  Serial.print("b: max a:");
  Serial.print(maxSpeed + speeda);
  }
  else 
  {
    analogWrite(ena, maxSpeed);
    analogWrite(enb, maxSpeed - speeda);
    Serial.print("a: max b: ");
    Serial.print(maxSpeed - speeda);
  }
  Serial.print("\t");
  //-------------------------------------------------------------------------//
  // считываем значение с датчиков линии
  for (int i = 0; i < 8; i++) {
    // выводим значения в Serial-порт
    Serial.print(octoliner.analogRead(i));
    Serial.print("\t");
  }

  Serial.print(u);
  
  
  Serial.print("\t");
  Serial.println();
}