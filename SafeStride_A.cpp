#include <Servo.h>
const uint8_t ENA=3, IN1=12, IN2=11, IN3=7, IN4=8, ENB=6, SERVO_PIN=9, TRIG=10, ECHO=2, BATT=A0;
const int   PWM_RUN = 250;
const float LIMIT_CM = 15.0, V_NOM = 58.62, COAST_NOM = 12.96;
const float DELAY_MEDIAN = 144.0, DELAY_SIGMA = 0.624; // lognormal, mean ~175 ms
const float BATT_V_PER_COUNT = 0.01529; // A0 divider (set 0 if no divider fitted)
Servo sv; int trialNo = 0;

float readCm() {
  digitalWrite(TRIG, LOW); delayMicroseconds(2);
  digitalWrite(TRIG, HIGH); delayMicroseconds(10); digitalWrite(TRIG, LOW);
  unsigned long us = pulseIn(ECHO, HIGH, 30000UL);
  return us == 0 ? -1.0 : us / 58.0;
}
float stoppedDistCm() { // wait for coast to finish, take median of 3 pings
  delay(600);
  float a = readCm(); delay(30); float b = readCm(); delay(30); float c = readCm();
  if (a > b) { float t=a; a=b; b=t; }
  if (b > c) { float t=b; b=c; c=t; }
  if (a > b) { float t=a; a=b; b=t; }
  return b;
}
float gauss() {
  float u1 = random(1, 10000) / 10000.0, u2 = random(0, 10000) / 10000.0;
  return sqrt(-2.0 * log(u1)) * cos(6.2832 * u2);
}
unsigned long injectedDelayMs() { return (unsigned long)(DELAY_MEDIAN * exp(DELAY_SIGMA * gauss())); }
void drive(int p) { digitalWrite(IN1,HIGH); digitalWrite(IN2,LOW); digitalWrite(IN3,HIGH); digitalWrite(IN4,LOW);
  analogWrite(ENA,p); analogWrite(ENB,p); }
void stopCar() { analogWrite(ENA,0); analogWrite(ENB,0);
  digitalWrite(IN1,LOW); digitalWrite(IN2,LOW); digitalWrite(IN3,LOW); digitalWrite(IN4,LOW); }

void setup() {
  pinMode(ENA,OUTPUT); pinMode(ENB,OUTPUT); pinMode(IN1,OUTPUT); pinMode(IN2,OUTPUT);
  pinMode(IN3,OUTPUT); pinMode(IN4,OUTPUT); pinMode(TRIG,OUTPUT); pinMode(ECHO,INPUT);
  sv.attach(SERVO_PIN); sv.write(90); stopCar();
  randomSeed(analogRead(A1)); Serial.begin(9600);
  Serial.println(F("trial,algo,batt_v,stop_reason,stop_dist_cm,bad_echoes,loops,max_loop_ms"));
}
void loop() { if (Serial.available() && Serial.read() == 'g') runTrial(); }
void report(const char* why, int badEchoes, int loops, unsigned long maxLoop) {
  float stopCm = stoppedDistCm();
  float bv = BATT_V_PER_COUNT > 0 ? analogRead(BATT) * BATT_V_PER_COUNT : -1.0;
  Serial.print(trialNo); Serial.print(F(",A,")); Serial.print(bv,2); Serial.print(',');
  Serial.print(why); Serial.print(','); Serial.print(stopCm,1); Serial.print(',');
  Serial.print(badEchoes); Serial.print(','); Serial.print(loops); Serial.print(',');
  Serial.println(maxLoop);
}

// Algorithm A: raw 15 cm rule only. Bad echoes are counted for logging only (not filtered).
void runTrial() {
  trialNo++; delay(2000); drive(PWM_RUN);
  unsigned long tStart = millis(), tPrev = 0, maxLoop = 0;
  int loops = 0, badEchoes = 0; float lastR = -1;
  while (millis() - tStart < 15000UL) {
    float r = readCm(); unsigned long now = millis();
    if (tPrev) { unsigned long dt = now - tPrev; if (dt > maxLoop) maxLoop = dt; loops++; }
    tPrev = now;
    if (r <= 0 || r > 400.0 || (lastR > 0 && fabs(r - lastR) > 50.0)) badEchoes++;
    else lastR = r;
    if (r > 0 && r <= LIMIT_CM) { stopCar(); report("TRIGGER", badEchoes, loops, maxLoop); return; }
    delay(injectedDelayMs());
  }
  stopCar(); report("TIMEOUT", badEchoes, loops, maxLoop);
}
