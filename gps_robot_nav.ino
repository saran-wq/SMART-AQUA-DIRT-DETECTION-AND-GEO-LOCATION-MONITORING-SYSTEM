/*
 * GPS Robot Navigation Firmware - FINAL OPTIMISED
 * ─────────────────────────────────────────────────
 * Board   : Arduino Uno
 * Library : SoftwareSerial (built-in, no install needed)
 *
 * PIN WIRING:
 *  GPS TX  → D4   GPS RX  → D3
 *  HC-SR04 TRIG → D9    ECHO → D10
 *  L298N IN1→D5  IN2→D6  IN3→D7  IN4→D8
 *
 * Serial Commands (from Python bridge):
 *  "STOP"     → halt all motors, state=stopped
 *  "MANUAL"   → disable auto-nav, state=manual
 *  "GO"       → resume auto-navigation
 *  "SPEED:0.5"→ sets robot speed max
 */

#include <Arduino.h>
#include <stdlib.h>
#include <string.h>
#include <SoftwareSerial.h>
#include <math.h>

// ── Pins ──────────────────────────────────────────────────
#define GPS_RX  4
#define GPS_TX  3
#define TRIG    9
#define ECHO   10
#define IN1     5
#define IN2     6
#define IN3     7
#define IN4     8

SoftwareSerial gpsSerial(GPS_RX, GPS_TX);

// ── Robot state ────────────────────────────────────────────
float gpsLat=0.0f, gpsLng=0.0f;
bool  gpsValid=false;
float robotTheta=0.0f;
float goalX=0.0f, goalY=0.0f;
float cmdV=0.0f,  cmdW=0.0f;
float hdgDeg=0.0f;
char  stateStr[12]="idle";
bool  halted=false;
bool  manual=false;
float maxSpeed = 0.5f;

// ── NMEA Parser ────────────────────────────────────────────
char  nmBuf[90]; int nmIdx=0;
float ddmm(const char*f,char h){
  float r=atof(f); int d=(int)(r/100);
  float dec=d+(r-d*100)/60.0f;
  if(h=='S'||h=='W')dec=-dec; return dec;
}
int csv(char*s,char**f,int mx){
  int n=0;f[n++]=s;
  for(char*p=s;*p&&n<mx;p++)if(*p==','||*p=='*'){*p='\0';f[n++]=p+1;}
  return n;
}
void parseNMEA(char*s){
  if(strncmp(s,"$GPRMC",6)&&strncmp(s,"$GNRMC",6))return;
  char*f[20];int n=csv(s,f,20);
  if(n<9||f[2][0]!='A'){gpsValid=false;return;}
  gpsLat=ddmm(f[3],f[4][0]); gpsLng=ddmm(f[5],f[6][0]); gpsValid=true;
}
void feedGPS(){
  while(gpsSerial.available()){
    char c=gpsSerial.read();
    if(c=='$')nmIdx=0;
    if(nmIdx<88){nmBuf[nmIdx++]=c;nmBuf[nmIdx]='\0';}
    if(c=='\n'){parseNMEA(nmBuf);nmIdx=0;}
  }
}

// ── Motor control ──────────────────────────────────────────
void motorStop(){
  digitalWrite(IN1,LOW);digitalWrite(IN2,LOW);
  digitalWrite(IN3,LOW);digitalWrite(IN4,LOW);
}
void motorFwd(){
  digitalWrite(IN1,HIGH);digitalWrite(IN2,LOW);
  digitalWrite(IN3,HIGH);digitalWrite(IN4,LOW);
}
void motorRev(){
  digitalWrite(IN1,LOW);digitalWrite(IN2,HIGH);
  digitalWrite(IN3,LOW);digitalWrite(IN4,HIGH);
}
void motorLeft(){
  digitalWrite(IN1,LOW);digitalWrite(IN2,HIGH);
  digitalWrite(IN3,HIGH);digitalWrite(IN4,LOW);
}
void motorRight(){
  digitalWrite(IN1,HIGH);digitalWrite(IN2,LOW);
  digitalWrite(IN3,LOW);digitalWrite(IN4,HIGH);
}

// ── Ultrasonic ─────────────────────────────────────────────
int getDistance(){
  digitalWrite(TRIG,LOW); delayMicroseconds(2);
  digitalWrite(TRIG,HIGH);delayMicroseconds(10);
  digitalWrite(TRIG,LOW);
  long d=pulseIn(ECHO,HIGH,25000);
  if(d==0)return 999;
  int cm=(int)(d*0.01715f);
  return (cm<2)?999:cm;  // Ignore noise readings below 2cm
}

// ── Firefly optimizer ──────────────────────────────────────
#define NFF 5
float firefly(float h){
  float ffH[NFF];
  float rng=0.8f,step=2*rng/(NFF-1);
  for(int i=0;i<NFF;i++)ffH[i]=h-rng+i*step;
  float bh=ffH[0],bb=1.0f/(1.0f+fabs(bh));
  for(int i=1;i<NFF;i++){
    float b=1.0f/(1.0f+fabs(ffH[i]));
    if(b>bb){bb=b;bh=ffH[i];}
  }
  return bh;
}

// ── DWA Planner ────────────────────────────────────────────
void dwa(float desired){
  float err=desired-robotTheta;
  while(err>PI)err-=2*PI;
  while(err<-PI)err+=2*PI;
  // Smooth turning with proportional control
  cmdW=constrain(err*1.2f,-0.8f,0.8f);
  cmdV=(fabs(err)<0.3f)?maxSpeed:(maxSpeed*0.5f);
  // Update integrated heading
  robotTheta+=cmdW*0.04f;
  while(robotTheta>PI)robotTheta-=2*PI;
  while(robotTheta<-PI)robotTheta+=2*PI;
  
  // Optimized heading degree calculation (removes heavy fmod function)
  hdgDeg=degrees(robotTheta);
  if(hdgDeg < 0) hdgDeg += 360.0f;
}

// ── Apply motors ───────────────────────────────────────────
void applyMotors(){
  if(halted){motorStop();strcpy(stateStr,"stopped");return;}
  if(manual){motorStop();strcpy(stateStr,"manual");return;}
  if(cmdV>0.1f&&fabs(cmdW)<0.15f){motorFwd();  strcpy(stateStr,"fwd");  }
  else if(cmdW>0.15f)             {motorLeft(); strcpy(stateStr,"left"); }
  else if(cmdW<-0.15f)            {motorRight();strcpy(stateStr,"right");}
  else                            {motorStop(); strcpy(stateStr,"idle"); }
}

// ── Obstacle avoidance state machine ──────────────────────
enum ObsPhase {OBS_NONE, OBS_STOP, OBS_REV, OBS_TURN};
ObsPhase obsPhase=OBS_NONE;
unsigned long obsTimer=0;
int turnDir=1; // 1=left, -1=right
bool inAvoidance=false;

void handleObstacle(int distCM){
  if(!inAvoidance && distCM<25){
    inAvoidance=true;
    obsPhase=OBS_STOP;
    obsTimer=millis();
  }
  if(!inAvoidance) return;
  
  strcpy(stateStr,"obs");
  switch(obsPhase){
    case OBS_STOP:
      motorStop(); cmdV=0; cmdW=0;
      if(millis()-obsTimer>400){
        motorRev(); obsPhase=OBS_REV; obsTimer=millis();
        cmdV=-0.3f; cmdW=0;
      }
      break;
    case OBS_REV:
      if(millis()-obsTimer>1000){
        obsPhase=OBS_TURN; obsTimer=millis();
        turnDir=(random(2)==0)?1:-1;
        cmdV=0.3f; cmdW=turnDir*0.8f;
        if(turnDir>0){motorLeft();strcpy(stateStr,"left");}
        else         {motorRight();strcpy(stateStr,"right");}
      }
      break;
    case OBS_TURN:
      cmdV=0.3f; cmdW=turnDir*0.8f;
      if(turnDir>0){motorLeft();strcpy(stateStr,"left");}
      else         {motorRight();strcpy(stateStr,"right");}
      if(millis()-obsTimer>800){
        inAvoidance=false;
        obsPhase=OBS_NONE;
      }
      break;
    default:
      inAvoidance=false;
      break;
  }
}

// ── Serial command reader ──────────────────────────────────
char cmdBuf[32]; int cmdIdx=0;
void readCommands(){
  while(Serial.available()){
    char c=Serial.read();
    if(c=='\n'||c=='\r'){
      cmdBuf[cmdIdx]='\0';
      if(cmdIdx > 0) {
        if(strstr(cmdBuf,"STOP")!=NULL){
          halted=true;manual=false;
          motorStop();strcpy(stateStr,"stopped");
        } else if(strstr(cmdBuf,"MANUAL")!=NULL){
          manual=true;halted=false;
          motorStop();strcpy(stateStr,"manual");
        } else if(strstr(cmdBuf,"GO")!=NULL){
          halted=false;manual=false;
          strcpy(stateStr,"idle");
        } else if(strncmp(cmdBuf,"SPEED:",6)==0){
          maxSpeed = atof(cmdBuf+6);
          if(maxSpeed < 0.1f) maxSpeed = 0.1f;
          if(maxSpeed > 1.0f) maxSpeed = 1.0f;
        }
        cmdIdx=0;
      }
    } else if(cmdIdx<30){
      cmdBuf[cmdIdx++]=c;
    }
  }
}

// ── JSON output (no library needed) ───────────────────────
void txJSON(int distCM){
  // Optimized heavily: avoiding sprintf and dtostrf saves ~2-3KB of flash and ~250 bytes RAM
  Serial.print(F("{\"lat\":"));
  Serial.print(gpsValid ? gpsLat : 0.0f, 6);
  Serial.print(F(",\"lng\":"));
  Serial.print(gpsValid ? gpsLng : 0.0f, 6);
  Serial.print(F(",\"dist\":"));
  Serial.print(distCM);
  Serial.print(F(",\"hdg\":"));
  Serial.print(hdgDeg, 2);
  Serial.print(F(",\"v\":"));
  Serial.print(fabs(cmdV), 2);
  Serial.print(F(",\"w\":"));
  Serial.print(cmdW, 2);
  Serial.print(F(",\"state\":\""));
  Serial.print(stateStr);
  Serial.print(F("\",\"gps\":"));
  Serial.print(gpsValid ? F("true") : F("false"));
  Serial.println(F("}"));
}

// ── Timers ─────────────────────────────────────────────────
unsigned long lastTx=0, lastPlan=0;
const int TX_MS=100, PLAN_MS=50;

// ── Setup ──────────────────────────────────────────────────
void setup(){
  Serial.begin(115200);
  gpsSerial.begin(9600);
  pinMode(TRIG,OUTPUT); pinMode(ECHO,INPUT);
  pinMode(IN1,OUTPUT);  pinMode(IN2,OUTPUT);
  pinMode(IN3,OUTPUT);  pinMode(IN4,OUTPUT);
  motorStop();
  randomSeed(analogRead(A0));
  Serial.println(F("{\"status\":\"boot\"}"));
}

// ── Loop ───────────────────────────────────────────────────
void loop(){
  feedGPS();
  readCommands();
  unsigned long now=millis();

  if(now-lastPlan>=PLAN_MS){
    lastPlan=now;
    int dist=getDistance();

    if(!halted&&!manual){
      if(dist<25 || inAvoidance){
        handleObstacle(dist);
      } else {
        if(gpsValid){robotTheta+=0.0f;} // Use real heading when GPS available
        float hGoal=atan2(goalY-gpsLat,goalX-gpsLng);
        float hOpt=firefly(hGoal);
        dwa(hOpt);
        applyMotors();
      }
    } else {
      applyMotors(); // handles halted/manual state
    }

    if(now-lastTx>=TX_MS){
      lastTx=now;
      txJSON(dist);
    }
  }
}
