/* KineXeno - Homing / commissioning V0.1.3
 * Arduino Mega 2560, TB6600 common-anode, active-low PUL.
 * Switches: NC to GND, INPUT_PULLUP (HIGH = open / limit / broken wire).
 * LED: D10 green, D11 yellow, D12 red, active HIGH (verified LED test).
 * No automatic motion at boot. No encoder, no drive-power/E-stop feedback.
 * Use only with an accessible physical E-stop, clear workspace and supported
 * gravity-loaded axes. Firmware is not a safety-rated limit controller.
 * Serial 115200, Newline. ANY incoming byte DURING motion aborts it.
 * Start each unreferenced axis physically near q=0 with switch released.
 * HOMEALL only after validating each axis and complete path independently.
 * RECOVER is manually confirmed and never trusts HIGH as proof of a pressed switch.
 * Any drive power loss or emergency stop invalidates position; operator must RESET.
 * LEDs indicate software state only; no measured position or E-stop feedback.
 */
#include <Arduino.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

const byte DIR_PIN[4] = {26,28,30,32};
const byte PUL_PIN[4] = {27,29,31,33};
const byte LIMIT_PIN[4] = {41,42,43,44};
const byte LED_G=10, LED_Y=11, LED_R=12;
const long PPR[4] = {24000,24000,9600,4800};
const int HOME_DEG[4] = {135,-45,90,-90};
const int MIN_DEG[4] = {-135,-45,-90,-90};
const int MAX_DEG[4] = {135,90,90,90};
const int MARGIN_DEG=5, SEARCH_MARGIN_DEG=3;
const unsigned int FAST_US=3000, SLOW_US=6000, J1_FAST_US=2000; // half pulse period
const int RELEASE_DEG=10, J2_RELEASE_DEG=15;
const unsigned int J2_RELEASE_US=8000, J2_SETTLE_MS=500;
bool j1Fast=true;
const unsigned int STABLE_MS=25;
long pos[4]={0,0,0,0}; // signed commanded output pulses; valid only if homed
bool homed[4]={false,false,false,false};
int8_t positiveLevel[4]={HIGH,LOW,LOW,LOW}; // confirmed on hardware
bool fault=false, busy=false;

long pulses(byte j, float deg) { return lround(deg*PPR[j]/360.0); }
int releaseDegrees(byte j) { return j==1 ? J2_RELEASE_DEG : RELEASE_DEG; }
float pulsesToDeg(byte j, long p) { return p*360.0/PPR[j]; }
bool active(byte j) { return digitalRead(LIMIT_PIN[j])==HIGH; }
bool allClear() { for(byte j=0;j<4;j++) if(active(j)) return false; return true; }
bool otherClear(byte axis) { for(byte j=0;j<4;j++) if(j!=axis && active(j)) return false; return true; }
bool allHomed() {
  for(byte j=0;j<4;j++)
    if(!homed[j]) return false;
  return true;
}
void invalidate() { for(byte j=0;j<4;j++) homed[j]=false; }
void lights() {
  digitalWrite(LED_R, fault ? HIGH:LOW);
  digitalWrite(LED_G, !fault && !busy && allHomed() ? HIGH:LOW);
  digitalWrite(LED_Y, !fault && (busy || (!allHomed() && (millis()/500)%2==0)) ? HIGH:LOW);
}
void fail(const __FlashStringHelper *reason) {
  for(byte j=0;j<4;j++) digitalWrite(PUL_PIN[j],HIGH);
  fault=true; busy=false; invalidate(); lights();
  while(Serial.available()) Serial.read();
  Serial.print(F("FAULT: ")); Serial.println(reason);
  Serial.println(F("Check hardware, restore safe pose, RESET, then re-home."));
}
bool noAbort() {
  if(Serial.available()) { fail(F("Serial stop / input during motion")); return false; }
  return true;
}
bool guard(byte j, bool allowOwnHigh) {
  if(!noAbort()) return false;
  if(!otherClear(j) || (!allowOwnHigh && active(j))) {
    fail(F("Unexpected limit or open circuit")); return false;
  }
  return true;
}
bool stable(byte j, bool expected) {
  unsigned long t=millis();
  while(millis()-t<STABLE_MS) {
    if(!guard(j,true)) return false;
    if(active(j)!=expected) { fail(F("Unstable switch / contact bounce")); return false; }
    delay(1);
  }
  return true;
}
void setDirection(byte j, byte level) { digitalWrite(DIR_PIN[j],level); delay(10); }
byte levelFor(byte j, int sign) { return sign>0 ? positiveLevel[j] : !positiveLevel[j]; }
void stepPulse(byte j, unsigned int halfPeriod) {
  digitalWrite(PUL_PIN[j],LOW); delayMicroseconds(halfPeriod);
  digitalWrite(PUL_PIN[j],HIGH); delayMicroseconds(halfPeriod);
}
// J1-only modest speed ramp for coarse approach and known return travel.
// Remain at original speed for the final 10 nominal degrees of seek budget.
unsigned int motionHalf(byte j, unsigned int requested, long done, long total, bool seeking) {
  if(j!=0 || requested!=J1_FAST_US) return requested;
  const long ramp=pulses(j,3), endZone=seeking ? pulses(j,10) : 0;
  long remain=total-done-1-endZone;
  long n=done<remain ? done : remain;
  if(n<=0) return FAST_US;
  if(n>=ramp) return J1_FAST_US;
  return FAST_US-(unsigned int)((long)(FAST_US-J1_FAST_US)*n/ramp);
}
unsigned int homeFast(byte j) { return j==0 && j1Fast ? J1_FAST_US : FAST_US; }
// Seek an expected switch edge, stopping on the first observed state change.
// Never continue stepping through an active switch while seeking toward it.
bool seekEdge(byte j, byte level, bool targetHigh, long cap, unsigned int halfPeriod, long &count) {
  count=0;
  if(!guard(j,true)) return false;
  if(active(j)==targetHigh) { fail(F("Unexpected initial switch state")); return false; }
  // J2 retreat: hold torque during settling, keep checking abort and other limits.
  if(j==1 && !targetHigh) {
    unsigned long t=millis();
    while(millis()-t<J2_SETTLE_MS) {
      if(!guard(j,true)) return false;
      delay(1);
    }
    halfPeriod=J2_RELEASE_US;
  }
  setDirection(j,level);
  while(true) {
    if(!guard(j,true)) return false;
    if(active(j)==targetHigh) return stable(j,targetHigh);
    if(count>=cap) { Serial.print(F("EDGE search commanded deg=")); Serial.println(pulsesToDeg(j,count),3); fail(targetHigh ? F("Switch not reached within search budget") : F("Switch did not release")); return false; }
    stepPulse(j,motionHalf(j,halfPeriod,count,cap,true)); count++;
  }
}
// Move a fixed number of pulses with every switch released throughout.
bool clearMove(byte j, byte level, long count, unsigned int halfPeriod) {
  if(!guard(j,false)) return false;
  setDirection(j,level);
  for(long k=0;k<count;k++) {
    if(!guard(j,false)) return false;
    stepPulse(j,motionHalf(j,halfPeriod,k,count,false));
  }
  return guard(j,false);
}
void status() {
  Serial.print(F("STATE: "));
  Serial.println(fault ? F("FAULT") : (busy ? F("RUN") : (allHomed()?F("READY"):F("NOT HOMED"))));
  for(byte j=0;j<4;j++) {
    Serial.print(F("J")); Serial.print(j+1);
    Serial.print(F(" SW=")); Serial.print(active(j)?1:0);
    Serial.print(F(" DIR+="));
    if(positiveLevel[j]<0) Serial.print(F("?")); else Serial.print(positiveLevel[j]==HIGH?'H':'L');
    Serial.print(F(" q="));
    if(homed[j]) Serial.print(pulsesToDeg(j,pos[j]),3); else Serial.print(F("UNKNOWN"));
    Serial.println();
  }
}
bool startMotion() {
  if(fault) { Serial.println(F("Fault latched. Inspect, then RESET.")); return false; }
  if(!allClear()) { fail(F("Limit active at start; recover safely with power off")); return false; }
  busy=true; lights(); return true;
}
void finishMotion() { busy=false; lights(); status(); }
void directionTest(byte j, byte level) {
  if(homed[j]) { Serial.println(F("Already homed. RESET before unreferenced test.")); return; }
  if(!startMotion()) return;
  Serial.print(F("Physical direction test J")); Serial.print(j+1); Serial.print(F(" DIR=")); Serial.println(level==HIGH?'H':'L');
  if(clearMove(j,level,pulses(j,2),FAST_US)) finishMotion();
}
void homeAxis(byte j) {
  if(positiveLevel[j]<0) { Serial.println(F("Set DIR+ using TEST and DIR first.")); return; }
  if(homed[j]) { Serial.println(F("Already homed. RESET for new session.")); return; }
  if(!startMotion()) return;
  const int sign=HOME_DEG[j]>0?1:-1;
  const byte toward=levelFor(j,sign), away=levelFor(j,-sign);
  const long releaseCap=pulses(j,releaseDegrees(j)), extra=pulses(j,2);
  long first=0, release1=0, second=0, release2=0;
  Serial.print(F("HOME J")); Serial.print(j+1); Serial.print(F(" -> nominal switch deg ")); Serial.println(HOME_DEG[j]);
  if(!seekEdge(j,toward,true,pulses(j,abs(HOME_DEG[j])+SEARCH_MARGIN_DEG),homeFast(j),first)) return;
  Serial.print(F("FIRST_CONTACT pulses=")); Serial.print(first);
  Serial.print(F(" nominal delta deg=")); Serial.println(pulsesToDeg(j,sign*first),3);
  if(!seekEdge(j,away,false,releaseCap,SLOW_US,release1)) return;
  Serial.print(F("BACKOFF1 commanded deg=")); Serial.println(pulsesToDeg(j,release1),3);
  if(!clearMove(j,away,extra,SLOW_US)) return;
  if(!seekEdge(j,toward,true,releaseCap+extra+2,SLOW_US,second)) return;
  long net=sign*(first-release1-extra+second);
  Serial.print(F("SECOND_CONTACT net pulses from start=")); Serial.print(net);
  Serial.print(F(" nominal delta deg=")); Serial.println(pulsesToDeg(j,net),3);
  pos[j]=pulses(j,HOME_DEG[j]);
  Serial.print(F("REFERENCE q=")); Serial.println(pulsesToDeg(j,pos[j]),3);
  // Only the just-triggered switch may be open during the bounded retreat.
  if(!seekEdge(j,away,false,releaseCap,SLOW_US,release2)) return;
  Serial.print(F("BACKOFF2 commanded deg=")); Serial.println(pulsesToDeg(j,release2),3);
  pos[j]-=sign*release2;
  if(pos[j]*sign<0) { fail(F("Unexpected release travel")); return; }
  long remain=labs(pos[j]);
  if(!clearMove(j,away,remain,homeFast(j))) return;
  pos[j]=0; homed[j]=true;
  Serial.println(F("HOME COMPLETE; commanded q=0. Verify physical alignment."));
  finishMotion();
}
// Operator must visually confirm physical switch actuation, correct away direction,
// clear travel and gravity support. HIGH alone cannot distinguish broken wiring.
void recoverAxis(byte j) {
  if(!fault || !active(j) || !otherClear(j) || positiveLevel[j]<0) {
    Serial.println(F("RECOVER rejected: requires FAULT, exactly selected limit active, known DIR.")); return;
  }
  invalidate();
  const int sign=HOME_DEG[j]>0?1:-1;
  const byte away=levelFor(j,-sign);
  long released=0;
  fault=false; busy=true; lights();
  Serial.print(F("RECOVER: slow away from selected limit; max commanded deg=")); Serial.println(releaseDegrees(j));
  if(!seekEdge(j,away,false,pulses(j,releaseDegrees(j)),SLOW_US,released)) return;
  if(!guard(j,false)) return;
  Serial.print(F("RECOVER release commanded deg=")); Serial.println(pulsesToDeg(j,released),3);
  fault=true; busy=false; lights();
  Serial.println(F("Limit released. Inspect, RESET, then HOME again. All positions unknown."));
  status();
}
void homeAll() {
  if(fault || !allClear()) { Serial.println(F("HOMEALL requires no fault and all switches clear.")); return; }
  for(byte j=0;j<4;j++) if(homed[j] || positiveLevel[j]<0) {
    Serial.println(F("HOMEALL requires fresh RESET and verified directions.")); return;
  }
  for(byte j=0;j<4;j++) {
    homeAxis(j);
    if(fault || !homed[j] || !allClear()) return;
  }
  Serial.println(F("HOMEALL COMPLETE: commanded q=[0,0,0,0]. Verify physical pose."));
}
bool inside(byte j,long target) { return target>=pulses(j,MIN_DEG[j]+MARGIN_DEG) && target<=pulses(j,MAX_DEG[j]-MARGIN_DEG); }
bool moveTo(byte j,long target) {
  if(!inside(j,target)) { fail(F("Command outside commissioning soft limits")); return false; }
  long delta=target-pos[j];
  if(delta==0) return guard(j,false);
  if(!clearMove(j,levelFor(j,delta>0?1:-1),labs(delta),FAST_US)) return false;
  pos[j]=target; return true;
}
void gotoAxis(byte j,float targetDeg) {
  if(!allHomed()) { Serial.println(F("Home all four axes first.")); return; }
  if(targetDeg<MIN_DEG[j]+MARGIN_DEG || targetDeg>MAX_DEG[j]-MARGIN_DEG) {
    Serial.println(F("Rejected: outside commissioning soft limits.")); return;
  }
  if(!startMotion()) return;
  if(moveTo(j,pulses(j,targetDeg))) finishMotion();
}
void sweepAxis(byte j) {
  if(!allHomed()) { Serial.println(F("Home all four axes first.")); return; }
  for(byte k=0;k<4;k++) if(pos[k]!=0) { Serial.println(F("Sweep requires all commanded joints at zero.")); return; }
  if(!startMotion()) return;
  Serial.println(F("SWEEP: zero -> min+5 -> max-5 -> zero"));
  if(!moveTo(j,pulses(j,MIN_DEG[j]+MARGIN_DEG))) return;
  Serial.println(F("LOW endpoint reached (commanded)"));
  if(!moveTo(j,pulses(j,MAX_DEG[j]-MARGIN_DEG))) return;
  Serial.println(F("HIGH endpoint reached (commanded)"));
  if(!moveTo(j,0)) return;
  Serial.println(F("SWEEP COMPLETE")); finishMotion();
}
void help() {
  Serial.println(F("STATUS/SW | RESET | STOP | HELP"));
  Serial.println(F("TEST 1 H / TEST 1 L (2 deg, raw DIR level)"));
  Serial.println(F("DIR 1 H / DIR 1 L (level for positive MuJoCo rotation)"));
  Serial.println(F("HOME 1 ... HOME 4 (one axis, starts near vertical zero)"));
  Serial.println(F("HOMEALL (only after individual validation, fresh RESET, all near zero)"));
  Serial.println(F("RECOVER 2 CONFIRM (only when physical switch pressed, clear away path)"));
  Serial.println(F("J1SLOW | J1FAST (coarse homing and return only)"));
  Serial.println(F("GOTO 1 15 | GOTO 1 0 | SWEEP 1 ... SWEEP 4"));
  Serial.println(F("Any serial byte during motion = abort. No automatic startup motion."));
}
void setup() {
  for(byte j=0;j<4;j++) {
    digitalWrite(DIR_PIN[j],HIGH); digitalWrite(PUL_PIN[j],HIGH);
    pinMode(DIR_PIN[j],OUTPUT); pinMode(PUL_PIN[j],OUTPUT);
    pinMode(LIMIT_PIN[j],INPUT_PULLUP);
  }
  digitalWrite(LED_G,LOW); digitalWrite(LED_Y,LOW); digitalWrite(LED_R,LOW);
  pinMode(LED_G,OUTPUT); pinMode(LED_Y,OUTPUT); pinMode(LED_R,OUTPUT);
  Serial.begin(115200); Serial.setTimeout(100);
  delay(25); fault=!allClear(); lights();
  Serial.println(F("KineXeno Homing V0.1.3")); help(); status();
}
void loop() {
  if(!fault && !allClear()) fail(F("Limit active while idle"));
  lights();
  if(!Serial.available()) return;
  String cmd=Serial.readStringUntil('\n'); cmd.trim(); cmd.toUpperCase();
  if(!cmd.length()) return;
  if(cmd=="STATUS" || cmd=="SW") { status(); return; }
  if(cmd=="HELP") { help(); return; }
  if(cmd=="STOP") { fail(F("Operator stop")); return; }
  if(cmd=="J1SLOW" || cmd=="J1FAST") { j1Fast=cmd=="J1FAST"; Serial.println(j1Fast?F("J1 home fast=2000 us half period"):F("J1 home original=3000 us half period")); return; }
  if(cmd=="HOMEALL") { homeAll(); return; }
  if(cmd=="RESET") {
    invalidate(); fault=!allClear(); busy=false; lights(); status(); return;
  }
  // Exact command parsing. Extra tokens are rejected.
  char buf[48];
  if(cmd.length()>=sizeof(buf)) { Serial.println(F("Command too long")); return; }
  cmd.toCharArray(buf,sizeof(buf));
  char *op=strtok(buf," "); char *axis=strtok(NULL," "); char *arg=strtok(NULL," "); char *extraArg=strtok(NULL," ");
  if(!op || !axis || strlen(axis)!=1 || axis[0]<'1' || axis[0]>'4' || extraArg) { Serial.println(F("Invalid command. HELP")); return; }
  byte j=axis[0]-'1';
  if(!strcmp(op,"DIR") || !strcmp(op,"TEST")) {
    if(!arg || (strcmp(arg,"H") && strcmp(arg,"L"))) { Serial.println(F("Use H or L")); return; }
    byte level=arg[0]=='H'?HIGH:LOW;
    if(!strcmp(op,"TEST")) { directionTest(j,level); return; }
    if(homed[j] || fault) { Serial.println(F("RESET before changing direction definition.")); return; }
    positiveLevel[j]=level; status(); return;
  }
  if(!strcmp(op,"RECOVER") && arg && !strcmp(arg,"CONFIRM")) { recoverAxis(j); return; }
  if(!strcmp(op,"HOME") && !arg) { homeAxis(j); return; }
  if(!strcmp(op,"SWEEP") && !arg) { sweepAxis(j); return; }
  if(!strcmp(op,"GOTO") && arg) {
    char *end; double val=strtod(arg,&end);
    if(end==arg || *end || !isfinite(val)) { Serial.println(F("Invalid angle")); return; }
    gotoAxis(j,val); return;
  }
  Serial.println(F("Unknown command. HELP"));
}
