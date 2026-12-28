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
  Serial.print(trialNo); Serial.print(F(",C,")); Serial.print(bv,2); Serial.print(',');
  Serial.print(why); Serial.print(','); Serial.print(stopCm,1); Serial.print(',');
  Serial.print(badEchoes); Serial.print(','); Serial.print(loops); Serial.print(',');
  Serial.println(maxLoop);
}

// Algorithm C: echo gate + speed estimate + predictive brake + watchdog (coast included).
// Loop-time estimate: worst (max) of last 5 loops
const float MAX_VALID_CM = 400.0, EMA = 0.3, MIN_DT_S = 0.04, WD_MARGIN_CM = 2.54;
const unsigned long WD_STEP_MS = 5;
void runTrial() {
  trialNo++; delay(2000); drive(PWM_RUN);
  float vEst = V_NOM, dRef = -1, dLast = -1, jumpRef = -1;
  unsigned long tRef = 0, tLast = 0, tAcc = 0, tPrev = 0, maxLoop = 0, curLoop = 175;
  unsigned long hist[5] = {0}; int nHist = 0, loops = 0, consecRej = 0, badEchoes = 0;
  unsigned long tStart = millis();
  while (millis() - tStart < 15000UL) {
    float r = readCm(); unsigned long now = millis();
    if (tPrev) {
      curLoop = now - tPrev; loops++; if (curLoop > maxLoop) maxLoop = curLoop;
      if (nHist < 5) hist[nHist++] = curLoop;
      else { for (int i=0;i<4;i++) hist[i]=hist[i+1]; hist[4]=curLoop; }
    }
    tPrev = now;
    float tauMs = 175;
    if (nHist > 0) { tauMs = 0; for (int i=0;i<nHist;i++) if (hist[i] > tauMs) tauMs = hist[i]; }
    bool valid = (r > 0 && r <= MAX_VALID_CM);
    if (!valid) badEchoes++;
    if (valid && jumpRef > 0) { // echo gate (max 2 rejections in a row)
      float pred = jumpRef - vEst * (now - tAcc) / 1000.0;
      float thr  = max(8.0, 3.0 * vEst * curLoop / 1000.0);
      if (fabs(r - pred) > thr && consecRej < 2) { valid = false; consecRej++; badEchoes++; }
    }
    if (valid) {
      consecRej = 0; jumpRef = r; tAcc = now; dLast = r; tLast = now;
      if (dRef < 0) { dRef = r; tRef = now; }
      else { float dts = (now - tRef) / 1000.0;
        if (dts >= MIN_DT_S) { float vm = constrain((dRef - r) / dts, 0, 1.5 * V_NOM);
          vEst = (1 - EMA) * vEst + EMA * vm; dRef = r; tRef = now; } }
      float D = LIMIT_CM + vEst * tauMs / 1000.0 + COAST_NOM * (vEst / V_NOM);
      if (r <= D) { stopCar(); report(r <= LIMIT_CM ? "TRIGGER" : "PREDICTIVE", badEchoes, loops, maxLoop); return; }
    }
    unsigned long wait = injectedDelayMs(), w0 = millis();
    while (millis() - w0 < wait) {
      delay(WD_STEP_MS);
      if (dLast > 0) {
        float waited = (millis() - tLast) / 1000.0;
        if (dLast - vEst * waited - COAST_NOM * (vEst / V_NOM) <= WD_MARGIN_CM) {
          stopCar(); report("WATCHDOG", badEchoes, loops, maxLoop); return; }
      }
    }
  }
  stopCar(); report("TIMEOUT", badEchoes, loops, maxLoop);
}
