// ════════════════════════════════════════════════════════════
//  MICROMOUSE — FIXED v2
//
//  FIX 1 — Turn under-rotation (75–85° instead of 90°)
//    Root cause: encoder exit fired before gyro reached 90°
//    Solution:   Gyro is now THE ONLY exit condition.
//                Encoder is completely removed from turn exit.
//                Added TURN_TRIM to fine-tune (start at 0, adjust by ±2)
//
//  FIX 2 — Startup wall scan before moving
//    Bot now reads sensors 20 times, averages them, shows on OLED,
//    beeps confirmation, then waits 1 second before first move.
//    You can see L/F/R distances before it decides anything.
//
//  Everything else unchanged from your original code.
// ════════════════════════════════════════════════════════════

#include <Wire.h>
#include <VL53L0X.h>
#include <MPU6050.h>
#include <Adafruit_SSD1306.h>
#include <EEPROM.h>
MPU6050 mpu;

struct Walls { int L,F,R; bool wL,wF,wR; };

// ══════════════════════════════════
// PINS
// ══════════════════════════════════
#define PWMA    13
#define PWMB    32
#define AIN1    14
#define AIN2    27
#define BIN1    33
#define BIN2    25
#define ENC_L   34
#define ENC_R   35
#define XSHUT_R 16
#define XSHUT_F 17
#define XSHUT_L 23
#define SDA_PIN 21
#define SCL_PIN 22
#define BTN_UP  19
#define BTN_DN  18
#define BUZZER   5

// ══════════════════════════════════════════════════════════════
// GEOMETRY
// PPM = 75 / (π × 44) = 0.543
// ══════════════════════════════════════════════════════════════
#define WHEEL_DIA   44.0f
#define WHEEL_BASE 109.0f   // ← measure between your wheel contact points

// ══════════════════════════════════════════════════════════════
//  TURN TRIM — use this to fix residual turn error WITHOUT
//  touching threshold logic.
//
//  How to use:
//    1. Command a 90° turn. Measure actual angle.
//    2. If actual = 82°  → set TURN_TRIM = +8
//    3. If actual = 95°  → set TURN_TRIM = -5
//    4. Re-test. Repeat until 90° is accurate.
//    Rule: TURN_TRIM = desired_degrees - actual_degrees
// ══════════════════════════════════════════════════════════════
#define TURN_TRIM  -20.0f    // ← start here since you get ~75-85°, set to +8 first

float PPM = 0.543f;

// ══════════════════════════════════
// EEPROM CONFIG
// ══════════════════════════════════
#define EEPROM_SZ  64
#define MAGIC      0xAD
#define MAGIC_ADDR 40

struct Cfg {
  float Kp, Ki, Kd, ppm;
  int   wallDist, frontStop, moveSpd, turnSpd, cellMm;
};

Cfg cfg = {
  2.0f,    // Kp
  0.0f,    // Ki
  0.6f,    // Kd
  0.543f,  // PPM
  85,      // wallDist mm
  60,      // frontStop mm
  150,     // moveSpd
  120,     // turnSpd
  180      // cellMm (standard maze cell)
};

void saveCfg() { EEPROM.put(0,cfg); EEPROM.write(MAGIC_ADDR,MAGIC); EEPROM.commit(); }
void loadCfg() {
  if(EEPROM.read(MAGIC_ADDR)==MAGIC) EEPROM.get(0,cfg);
  PPM = cfg.ppm;
  // Guard: if old wrong PPM was saved, reset it
  if(PPM > 1.0f || PPM < 0.1f){ PPM = 0.543f; cfg.ppm = 0.543f; }
}

// ══════════════════════════════════
// STATE
// ══════════════════════════════════
enum Mode { MODE_MENU, MODE_RUN, MODE_SENS, MODE_PID, MODE_SET, MODE_GEARTEST };
Mode mode = MODE_MENU;

// ══════════════════════════════════
// ENCODER
// ══════════════════════════════════
volatile long encL=0, encR=0;
void IRAM_ATTR ISR_L(){ encL++; }
void IRAM_ATTR ISR_R(){ encR++; }

// ══════════════════════════════════
// GYRO
// ══════════════════════════════════
float yaw=0, gOffset=0, gRate=0;
unsigned long gT=0;

void gyroCal(){
  long s=0;
  for(int i=0;i<500;i++){ s+=mpu.getRotationZ(); delay(3); }
  gOffset = s/500.0f/131.0f;
}

inline void gyroTick(){
  float g = mpu.getRotationZ()/131.0f - gOffset;
  unsigned long n=millis();
  float dt=(n-gT)*0.001f; gT=n;
  if(fabsf(g)>0.5f) yaw+=g*dt;
  gRate=g;
}

// ══════════════════════════════════
// OBJECTS
// ══════════════════════════════════
VL53L0X sL,sF,sR;
Adafruit_SSD1306 oled(128,64,&Wire,-1);

// ══════════════════════════════════
// PWM
// ══════════════════════════════════
#if ESP_ARDUINO_VERSION_MAJOR >= 3
void setupPWM(){ ledcAttach(PWMA,20000,8); ledcAttach(PWMB,20000,8); }
void wL(int v){ ledcWrite(PWMA,(uint32_t)abs(v)); }
void wR(int v){ ledcWrite(PWMB,(uint32_t)abs(v)); }
#else
void setupPWM(){ ledcSetup(0,20000,8);ledcAttachPin(PWMA,0);ledcSetup(1,20000,8);ledcAttachPin(PWMB,1); }
void wL(int v){ ledcWrite(0,abs(v)); }
void wR(int v){ ledcWrite(1,abs(v)); }
#endif

// ══════════════════════════════════
// MOTOR
// ══════════════════════════════════
inline void mot(int l, int r){
  l=constrain(l,-255,255); r=constrain(r,-255,255);
  digitalWrite(AIN1,l>=0); digitalWrite(AIN2,l<0);
  digitalWrite(BIN1,r>=0); digitalWrite(BIN2,r<0);
  wL(l); wR(r);
}

void brk(int ms=60){
  digitalWrite(AIN1,1);digitalWrite(AIN2,1);
  digitalWrite(BIN1,1);digitalWrite(BIN2,1);
  wL(0); wR(0); delay(ms);
}

// ══════════════════════════════════
// SENSORS
// ══════════════════════════════════
int dL=500,dF=500,dR=500;

bool initSensors(){
  digitalWrite(XSHUT_L,0); digitalWrite(XSHUT_F,0); digitalWrite(XSHUT_R,0); delay(15);
  #define SI(pin,obj,addr) \
    digitalWrite(pin,1);delay(15);obj.setTimeout(300); \
    if(!obj.init())return false; \
    obj.setAddress(addr); \
    obj.setSignalRateLimit(0.1); \
    obj.setVcselPulsePeriod(VL53L0X::VcselPeriodPreRange,18); \
    obj.setVcselPulsePeriod(VL53L0X::VcselPeriodFinalRange,14); \
    obj.startContinuous(20);
  SI(XSHUT_L,sL,0x30) SI(XSHUT_F,sF,0x31) SI(XSHUT_R,sR,0x32)
  return true;
}

inline void sense(){
  int a=sL.readRangeContinuousMillimeters();
  int b=sF.readRangeContinuousMillimeters();
  int c=sR.readRangeContinuousMillimeters();
  dL=(sL.timeoutOccurred()||a>500)?500:a;
  dF=(sF.timeoutOccurred()||b>500)?500:b;
  dR=(sR.timeoutOccurred()||c>500)?500:c;
}

inline Walls walls(){
  return {dL,dF,dR, dL<cfg.wallDist, dF<cfg.wallDist, dR<cfg.wallDist};
}

// ══════════════════════════════════
// BUZZER
// ══════════════════════════════════
void beep(int n=1,int ms=70){
  for(int i=0;i<n;i++){digitalWrite(BUZZER,1);delay(ms);digitalWrite(BUZZER,0);if(n>1)delay(50);}
}

// ══════════════════════════════════════════════════════════════
//  STARTUP WALL SCAN
//  ── Called once when RUN MODE begins ──
//
//  Reads each sensor 20 times and averages them.
//  Shows L / F / R on OLED with wall indicators.
//  Beeps 2 times to confirm scan complete.
//  Waits 1 second so you can read the screen.
//  Then navigation begins.
//
//  This gives the sensors time to warm up and stabilise,
//  and lets you verify the bot sees walls correctly before
//  it makes its first move decision.
// ══════════════════════════════════════════════════════════════
void startupScan(){
  oled.clearDisplay();
  oled.fillRect(0,0,128,11,WHITE);
  oled.setTextColor(BLACK); oled.setCursor(10,2); oled.print("SCANNING WALLS...");
  oled.setTextColor(WHITE);
  oled.display();

  // Warm up — discard first few readings (VL53L0X needs a moment)
  for(int i=0;i<5;i++){ sense(); delay(25); }

  // Average 20 readings per sensor
  long sumL=0, sumF=0, sumR=0;
  int  cntL=0,  cntF=0,  cntR=0;
  for(int i=0;i<20;i++){
    sense();
    if(dL<500){ sumL+=dL; cntL++; }
    if(dF<500){ sumF+=dF; cntF++; }
    if(dR<500){ sumR+=dR; cntR++; }
    delay(30);
  }
  dL = (cntL>0) ? (sumL/cntL) : 500;
  dF = (cntF>0) ? (sumF/cntF) : 500;
  dR = (cntR>0) ? (sumR/cntR) : 500;

  bool wL = dL < cfg.wallDist;
  bool wF = dF < cfg.wallDist;
  bool wR = dR < cfg.wallDist;

  // Show averaged results on OLED
  oled.clearDisplay();
  oled.fillRect(0,0,128,11,WHITE);
  oled.setTextColor(BLACK); oled.setCursor(18,2); oled.print("WALL SCAN DONE");
  oled.setTextColor(WHITE);

  // L sensor
  oled.setCursor(0,16);
  oled.print("L:"); oled.print(dL); oled.print("mm");
  if(wL){ oled.fillRect(80,14,42,12,WHITE); oled.setTextColor(BLACK); oled.setCursor(82,16); oled.print("[WALL]"); oled.setTextColor(WHITE); }
  else  { oled.setCursor(82,16); oled.print("open"); }

  // F sensor
  oled.setCursor(0,30);
  oled.print("F:"); oled.print(dF); oled.print("mm");
  if(wF){ oled.fillRect(80,28,42,12,WHITE); oled.setTextColor(BLACK); oled.setCursor(82,30); oled.print("[WALL]"); oled.setTextColor(WHITE); }
  else  { oled.setCursor(82,30); oled.print("open"); }

  // R sensor
  oled.setCursor(0,44);
  oled.print("R:"); oled.print(dR); oled.print("mm");
  if(wR){ oled.fillRect(80,42,42,12,WHITE); oled.setTextColor(BLACK); oled.setCursor(82,44); oled.print("[WALL]"); oled.setTextColor(WHITE); }
  else  { oled.setCursor(82,44); oled.print("open"); }

  // Show what the bot will do first
  oled.setCursor(0,57);
  if     (!wL) oled.print("1st move: TURN LEFT");
  else if(!wF) oled.print("1st move: GO FORWARD");
  else if(!wR) oled.print("1st move: TURN RIGHT");
  else         oled.print("1st move: U-TURN");

  oled.display();

  // 2 beeps = scan confirmed
  beep(2, 80);

  // Wait 1 second so you can read the screen before it moves
  delay(1000);
}

// ══════════════════════════════════════════════════════════════
//  GEAR RATIO TEST
// ══════════════════════════════════════════════════════════════
void runGearTest(){
  oled.clearDisplay();
  oled.setCursor(0,0);  oled.print("GEAR RATIO TEST");
  oled.setCursor(0,12); oled.print("Bot must be LIFTED");
  oled.setCursor(0,24); oled.print("Wheels free to spin");
  oled.setCursor(0,40); oled.print("Starting in 3s...");
  oled.display(); delay(3000);

  encL=0; encR=0;
  mot(180,180);
  unsigned long start=millis();
  while(millis()-start < 3000){ gyroTick(); }
  brk(100);

  long avgEnc = (encL+encR)/2;
  float rotations = avgEnc / 75.0f;
  float distanceMm = rotations * (3.14159f * WHEEL_DIA);
  float newPPM = (distanceMm > 0) ? (avgEnc / distanceMm) : 0.543f;
  float gearRatio = avgEnc / (3000.0f * 3.0f / 60.0f * 12.0f);

  oled.clearDisplay();
  oled.setCursor(0,0);  oled.print("TEST RESULT:");
  oled.setCursor(0,12); oled.print("EL:"); oled.print(encL);
  oled.print(" ER:"); oled.print(encR);
  oled.setCursor(0,24); oled.print("Gear ~"); oled.print(gearRatio,1); oled.print(":1");
  oled.setCursor(0,36); oled.print("PPM="); oled.print(newPPM,3);
  oled.setCursor(0,50); oled.print("HOLD-UP=Save&Use");
  oled.display();

  unsigned long wt=millis();
  while(millis()-wt < 8000){
    int b=readBtn(BTN_UP);
    if(b==2){
      cfg.ppm=newPPM; PPM=newPPM; saveCfg(); beep(3,80);
      oled.clearDisplay();
      oled.setCursor(0,10); oled.print("SAVED!");
      oled.setCursor(0,25); oled.print("PPM="); oled.print(newPPM,3);
      oled.display(); delay(1500); break;
    }
  }
  mode=MODE_MENU;
}

// ══════════════════════════════════════════════════════════════
//  TURN — Gyro ONLY exit (encoder removed from exit condition)
//
//  WHY: With PPM=0.543, the encoder arc target for 90° is only
//  ~46 pulses. At speed 120, the bot reaches 46 pulses before
//  the gyro accumulates 90°, so it stops short at ~75-82°.
//
//  FIX: Encoder no longer exits the turn loop.
//  The gyro is the only exit — it will always wait for the full
//  angle. TURN_TRIM adds extra degrees to compensate for motor
//  coast after brk().
//
//  HOW TO TUNE TURN_TRIM:
//    Test → measure actual angle → set TURN_TRIM = 90 - actual
//    e.g. actual=83° → TURN_TRIM = 7
//    e.g. actual=94° → TURN_TRIM = -4
// ══════════════════════════════════════════════════════════════
void turnDeg(float deg){
  if(fabsf(deg)>=179.0f){
    turnDeg(deg>0?90.0f:-90.0f); delay(50);
    turnDeg(deg>0?90.0f:-90.0f); return;
  }

  yaw=0; gT=millis();
  encL=0; encR=0;

  int   dir  = (deg>0)?1:-1;
  float absD = fabsf(deg) + TURN_TRIM;   // ← trim applied here

  // Safety timeout: if gyro fails, stop after 3 seconds
  unsigned long tStart = millis();

  while(true){
    gyroTick();

    float done = fabsf(yaw);
    float left = absD - done;

    // Ramp down speed in last 25° for smoother stop
    int spd = cfg.turnSpd;
    if(left < 25.0f) spd = max(55, (int)(cfg.turnSpd * left / 25.0f));

    mot(-dir*spd, dir*spd);

    // ── EXIT: gyro only ──
    if(done >= absD) break;

    // ── SAFETY: timeout so bot doesn't spin forever if gyro freezes ──
    if(millis() - tStart > 3000){ beep(3,50); break; }

    delayMicroseconds(1500);
  }
  brk(80);
}

// ══════════════════════════════════════════════════════════════
//  MOVE ONE CELL
// ══════════════════════════════════════════════════════════════
void moveCell(){
  sense();
  if(dF < cfg.frontStop) return;

  encL=0; encR=0;
  float intg=0, prev=0;
  long  tgt = (long)(cfg.cellMm * PPM);
  unsigned long t0=millis();

  while(true){
    gyroTick();
    sense();

    long avg=(encL+encR)>>1;
    long rem=tgt-avg;

    if(dF < cfg.frontStop){ beep(1,25); break; }
    if(avg >= tgt)          break;
    if(millis()-t0 > 2500){ beep(2,40); break; }

    int spd=cfg.moveSpd;
    if(avg < 80)       spd=map(avg, 0,  80, 65, cfg.moveSpd);
    else if(rem < 100) spd=map(rem, 0, 100, 65, cfg.moveSpd);

    float err=(float)(encL-encR);
    if(dL<cfg.wallDist && dR<cfg.wallDist){
      err += (float)(dL-dR)*0.20f;
    } else if(dL<cfg.wallDist){
      err += (float)(dL-90)*0.12f;
    } else if(dR<cfg.wallDist){
      err -= (float)(dR-90)*0.12f;
    }

    intg += err;
    intg  = constrain(intg,-300.0f,300.0f);
    float corr = cfg.Kp*err + cfg.Ki*intg + cfg.Kd*(err-prev);
    corr = constrain(corr,-55.0f,55.0f);
    prev = err;

    mot(spd-(int)corr, spd+(int)corr);
    delayMicroseconds(3500);
  }

  brk(50);

  // Micro-align after stop
  sense();
  if(dL<cfg.wallDist && dR<cfg.wallDist){
    float diff=(float)(dL-dR);
    if(fabsf(diff)>10.0f){
      float cDeg=constrain(diff*0.04f,-7.0f,7.0f);
      yaw=0; gT=millis();
      int dir=(cDeg>0)?1:-1;
      while(fabsf(yaw)<fabsf(cDeg)-0.5f){
        gyroTick(); mot(-dir*55,dir*55);
        delayMicroseconds(2000);
      }
      brk(30);
    }
  }
}

// ══════════════════════════════════════════════════════════════
//  NAVIGATE — Left Hand Rule
//  startupScan() is called once before the first navigate() call
// ══════════════════════════════════════════════════════════════
bool navRunning=false;
bool firstMove=true;   // ← flag: scan has not happened yet

void navigate(){
  // First move only: scan walls and pause before deciding
  if(firstMove){
    startupScan();
    firstMove = false;
  }

  sense();
  Walls w=walls();
  if     (!w.wL){ turnDeg( 90); moveCell(); }
  else if(!w.wF){               moveCell(); }
  else if(!w.wR){ turnDeg(-90); moveCell(); }
  else          { turnDeg(180);             }
}

// ══════════════════════════════════════════════════════════════
//  BTN
// ══════════════════════════════════════════════════════════════
#define BTN_SHORT 50
#define BTN_LONG  550
int readBtn(int pin){
  if(digitalRead(pin)!=LOW) return 0;
  unsigned long t=millis();
  while(digitalRead(pin)==LOW && millis()-t<BTN_LONG+100) delay(5);
  unsigned long h=millis()-t;
  if(h<BTN_SHORT) return 0;
  return (h<BTN_LONG)?1:2;
}

// ══════════════════════════════════════════════════════════════
//  OLED SCREENS
// ══════════════════════════════════════════════════════════════
void hdr(const char* t){
  oled.fillRect(0,0,128,11,WHITE);
  oled.setTextColor(BLACK); oled.setCursor(2,2); oled.print(t);
  oled.setTextColor(WHITE);
}

int mIdx=0,eIdx=0; bool eMod=false;
const char* mItems[]={"RUN MICROMOUSE","SENSOR VALUES","PID ADJUST","SETTINGS","GEAR RATIO TEST"};
#define MCOUNT 5

void drawMenu(){
  oled.clearDisplay(); hdr(" MICROMOUSE");
  int s=max(0,min(mIdx-1,MCOUNT-3));
  for(int i=0;i<3&&(s+i)<MCOUNT;i++){
    int idx=s+i, y=14+i*17;
    bool sel=(idx==mIdx);
    if(sel){oled.fillRect(0,y-1,122,15,WHITE);oled.setTextColor(BLACK);}
    oled.setCursor(4,y+2); oled.print(mItems[idx]);
    oled.setTextColor(WHITE);
  }
  int bh=max(6,64/MCOUNT);
  int by=(64-bh)*mIdx/(MCOUNT-1);
  oled.drawRect(123,0,5,64,WHITE); oled.fillRect(124,by,3,bh,WHITE);
  oled.setCursor(0,57); oled.print("UP/DN  HOLD-UP=OK");
  oled.display();
}

void drawSens(){
  oled.clearDisplay(); hdr(" SENSORS");
  oled.setCursor(0,13); oled.print("L: "); oled.print(dL); oled.print("mm");
  oled.setCursor(0,24); oled.print("F: "); oled.print(dF); oled.print("mm");
  oled.setCursor(0,35); oled.print("R: "); oled.print(dR); oled.print("mm");
  oled.setCursor(0,46); oled.print("Yaw:"); oled.print((int)yaw);
  oled.print(" G:"); oled.print((int)gRate);
  oled.setCursor(0,57); oled.print("EL:"); oled.print(encL%9999);
  oled.print(" ER:"); oled.print(encR%9999);
  static bool dot=false; static unsigned long lt=0;
  if(millis()-lt>400){dot=!dot;lt=millis();}
  if(dot) oled.fillCircle(124,6,2,WHITE);
  oled.display();
}

void drawPID(){
  oled.clearDisplay(); hdr(" PID");
  float* pv[]={&cfg.Kp,&cfg.Ki,&cfg.Kd};
  const char* pl[]={"Kp","Ki","Kd"};
  for(int i=0;i<3;i++){
    int y=14+i*17; bool sel=(i==eIdx);
    if(sel){oled.fillRect(0,y-1,122,15,WHITE);oled.setTextColor(BLACK);}
    oled.setCursor(4,y+2);
    if(eMod&&sel) oled.print("*");
    oled.print(pl[i]); oled.print(":"); oled.print(*pv[i],2);
    if(eMod&&sel) oled.print("<>");
    oled.setTextColor(WHITE);
  }
  oled.setCursor(0,57);
  oled.print(eMod?"UP/DN:+.1  SEL:Save":"SEL:Edit BACK:Menu");
  oled.display();
}

void drawSet(){
  oled.clearDisplay(); hdr(" SETTINGS");
  const char* sl[]={"Wall mm","FStop mm","MovSpd","TrnSpd","Cell mm"};
  int* sv[]={&cfg.wallDist,&cfg.frontStop,&cfg.moveSpd,&cfg.turnSpd,&cfg.cellMm};
  int  mn[]={30,20,60,50,100};
  int  mx[]={200,150,240,200,200};
  int  ss[]={5,5,5,5,5};
  int start=(eIdx>0)?eIdx-1:0; if(start+3>5)start=2;
  for(int i=0;i<3&&(start+i)<5;i++){
    int idx=start+i, y=14+i*17; bool sel=(idx==eIdx);
    if(sel){oled.fillRect(0,y-1,122,15,WHITE);oled.setTextColor(BLACK);}
    oled.setCursor(4,y+2);
    if(eMod&&sel) oled.print("*");
    oled.print(sl[idx]); oled.print(":"); oled.print(*sv[idx]);
    oled.setTextColor(WHITE);
  }
  int bh=max(6,64/5); int by=(64-bh)*eIdx/4;
  oled.drawRect(123,0,5,64,WHITE); oled.fillRect(124,by,3,bh,WHITE);
  oled.setCursor(0,57);
  oled.print(eMod?"UP/DN:+/-  SEL:Save":"SEL:Edit BACK:Menu");
  oled.display();
}

// ══════════════════════════════════════════════════════════════
//  INPUT HANDLER
// ══════════════════════════════════════════════════════════════
void handleMenu(){
  int up=readBtn(BTN_UP), dn=readBtn(BTN_DN);
  if(!up&&!dn) return;
  beep(1,20);

  switch(mode){
    case MODE_MENU:
      if(up==1) mIdx=(mIdx-1+MCOUNT)%MCOUNT;
      if(dn==1) mIdx=(mIdx+1)%MCOUNT;
      if(up==2){
        if(mIdx==0){
          navRunning=true;
          firstMove=true;   // ← reset scan flag every time RUN starts
          mode=MODE_RUN;
          beep(2,100);
        }
        else if(mIdx==1)  mode=MODE_SENS;
        else if(mIdx==2){ eIdx=0;eMod=false;mode=MODE_PID; }
        else if(mIdx==3){ eIdx=0;eMod=false;mode=MODE_SET; }
        else if(mIdx==4)  mode=MODE_GEARTEST;
      }
      break;

    case MODE_RUN:
      if(dn==2){ navRunning=false; brk(); beep(2,100); mode=MODE_MENU; }
      break;

    case MODE_SENS:
      if(dn==2) mode=MODE_MENU;
      break;

    case MODE_PID:{
      float* pv[]={&cfg.Kp,&cfg.Ki,&cfg.Kd};
      if(!eMod){
        if(up==1) eIdx=(eIdx-1+3)%3;
        if(dn==1) eIdx=(eIdx+1)%3;
        if(up==2) eMod=true;
        if(dn==2) mode=MODE_MENU;
      } else {
        if(up==1) *pv[eIdx]=constrain(*pv[eIdx]+0.1f,0.0f,10.0f);
        if(dn==1) *pv[eIdx]=constrain(*pv[eIdx]-0.1f,0.0f,10.0f);
        if(up==2){ eMod=false; saveCfg(); beep(2,80); }
        if(dn==2) eMod=false;
      }
      break;
    }

    case MODE_SET:{
      int* sv[]={&cfg.wallDist,&cfg.frontStop,&cfg.moveSpd,&cfg.turnSpd,&cfg.cellMm};
      int  ss[]={5,5,5,5,5};
      int  mn[]={30,20,60,50,100};
      int  mx[]={200,150,240,200,200};
      if(!eMod){
        if(up==1) eIdx=(eIdx-1+5)%5;
        if(dn==1) eIdx=(eIdx+1)%5;
        if(up==2) eMod=true;
        if(dn==2) mode=MODE_MENU;
      } else {
        if(up==1) *sv[eIdx]=constrain(*sv[eIdx]+ss[eIdx],mn[eIdx],mx[eIdx]);
        if(dn==1) *sv[eIdx]=constrain(*sv[eIdx]-ss[eIdx],mn[eIdx],mx[eIdx]);
        if(up==2){ eMod=false; saveCfg(); beep(2,80); }
        if(dn==2) eMod=false;
      }
      break;
    }
    default: break;
  }
}

// ══════════════════════════════════════════════════════════════
//  SETUP
// ══════════════════════════════════════════════════════════════
void setup(){
  Serial.begin(115200);
  Wire.begin(SDA_PIN,SCL_PIN);
  Wire.setClock(400000);
  EEPROM.begin(EEPROM_SZ);
  loadCfg();

  for(int p:{AIN1,AIN2,BIN1,BIN2,XSHUT_L,XSHUT_F,XSHUT_R,BUZZER}) pinMode(p,OUTPUT);
  digitalWrite(BUZZER,0);
  for(int p:{BTN_UP,BTN_DN}) pinMode(p,INPUT_PULLUP);
  for(int p:{ENC_L,ENC_R})   pinMode(p,INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_L),ISR_L,RISING);
  attachInterrupt(digitalPinToInterrupt(ENC_R),ISR_R,RISING);
  setupPWM();

  oled.begin(SSD1306_SWITCHCAPVCC,0x3C);
  oled.setTextSize(1); oled.setTextColor(WHITE);
  oled.clearDisplay();
  oled.setCursor(15,5);  oled.print("MICROMOUSE");
  oled.setCursor(5,18);  oled.print("Calibrating gyro...");
  oled.setCursor(5,30);  oled.print("Keep STILL! (~1.5s)");
  oled.setCursor(5,44);  oled.print("PPM="); oled.print(cfg.ppm,3);
  oled.display();
  beep(1,100);

  if(!initSensors()){
    oled.clearDisplay(); oled.setCursor(0,0); oled.print("SENSOR FAIL!");
    oled.display(); beep(3,300); while(1);
  }

  mpu.initialize();
  gyroCal();   // 500 samples × 3ms = ~1.5 seconds
  gT=millis();

  // Serial debug — verify calibration values
  Serial.println("=== MICROMOUSE READY ===");
  Serial.print("PPM=");       Serial.println(PPM,4);
  Serial.print("TURN_TRIM="); Serial.println(TURN_TRIM);
  Serial.print("cellMm=");    Serial.println(cfg.cellMm);
  Serial.print("Cell enc target="); Serial.println((long)(cfg.cellMm*PPM));
  Serial.print("90deg target (gyro)="); Serial.println(90.0f+TURN_TRIM);

  beep(3,70);
  oled.clearDisplay();
  oled.setCursor(15,8);  oled.print("MICROMOUSE");
  oled.setCursor(5,20);  oled.print("Ready!");
  oled.setCursor(5,32);  oled.print("PPM:"); oled.print(cfg.ppm,3);
  oled.print(" Trim:"); oled.print(TURN_TRIM,0);
  oled.setCursor(5,44);  oled.print("Spd:"); oled.print(cfg.moveSpd);
  oled.print(" Wall:"); oled.print(cfg.wallDist);
  oled.display();
  delay(2000);
}

// ══════════════════════════════════════════════════════════════
//  LOOP
// ══════════════════════════════════════════════════════════════
unsigned long senseT=0, dispT=0;

void loop(){
  unsigned long now=millis();

  if(mode==MODE_RUN && navRunning){
    navigate();
    if(readBtn(BTN_DN)==2){
      navRunning=false; brk();
      beep(2,100); mode=MODE_MENU;
    }
    return;
  }

  if(mode==MODE_GEARTEST){
    runGearTest();
    return;
  }

  gyroTick();
  if(now-senseT>=35){ sense(); senseT=now; }
  handleMenu();
  if(now-dispT>=100){
    switch(mode){
      case MODE_MENU: drawMenu(); break;
      case MODE_SENS: drawSens(); break;
      case MODE_PID:  drawPID();  break;
      case MODE_SET:  drawSet();  break;
      default: break;
    }
    dispT=now;
  }
}
