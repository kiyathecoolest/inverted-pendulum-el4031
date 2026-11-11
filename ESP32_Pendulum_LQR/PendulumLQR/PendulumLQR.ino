#include <Arduino.h>
#include <stdio.h>
#include "Config.h"
#include "Control.h"
#include "Hardware.h"
// STOP -> zero (real) -> arm LQR. No automatic start on reset.
enum Mode {STOPPED,LQR,MANUAL};
Mode mode=STOPPED;
State plant,estimate;
bool observer=true, calibrated=false, ioReady=false;
const char* reason="BOOT";
uint32_t tickAt=0,logAt=0,heartbeatAt=0,manualAt=0,drops=0;
uint64_t timeUs=0;
float manualInput=0,applied=0,requested=0,pos=0,angle=0;
void stopSystem(const char* why){HW::stop();mode=STOPPED;applied=requested=0;reason=why;}
void resetSimulation(){
 plant=State();plant.x[2]=0.00872664626f; // 0.5 deg, near upright
 estimate=plant;pos=plant.x[0];angle=plant.x[2];calibrated=true;
}
void commands(){
 for(int n=0;n<16&&Serial.available();n++){
  char c=(char)Serial.read();
  if(c=='h')heartbeatAt=micros();
  if(c=='s')stopSystem("USER_STOP");
  if(c=='z'&&mode==STOPPED&&ioReady&&!HW::emergency()){
#if REAL_HARDWARE
   HW::zero();pos=angle=0;estimate=State();calibrated=true;
#else
   resetSimulation();
#endif
   reason="ZEROED";
  }
  if(c=='r'&&mode==STOPPED){
#if !REAL_HARDWARE
   resetSimulation();reason="SIM_RESET";
#endif
  }
  if(c=='o'&&mode==STOPPED){observer=true;reason="OBSERVER";}
  if(c=='f'&&mode==STOPPED){
#if !REAL_HARDWARE
   observer=false;reason="SIM_FULL_STATE";
#endif
  }
  if(c=='a'&&mode==STOPPED&&ioReady&&calibrated&&!HW::emergency()){
   if(fabsf(pos)<Config::X_LIMIT&&fabsf(angle)<=Config::ARM_ANGLE){
    estimate=State();estimate.x[0]=pos;estimate.x[2]=angle;
    heartbeatAt=micros();mode=LQR;reason="RUN";
   }else reason="ARM_REJECTED";
  }
  if((c=='+'||c=='-')&&mode==STOPPED&&ioReady&&calibrated&&!HW::emergency()){
   if(fabsf(pos)<Config::X_LIMIT){manualInput=(c=='+'?1.f:-1.f)*Config::MANUAL_U;
    manualAt=heartbeatAt=micros();mode=MANUAL;reason="PULSE";}
  }
 }
}
void logging(uint32_t dt){
 char row[250];
 int n=snprintf(row,sizeof(row),"%.3f,%s,%s,%s,%s,%.6f,%.6f,%.6f,%.6f,%.4f,%.4f,%lu,%lu\n",
  timeUs/1000000.,REAL_HARDWARE?"REAL":"SIM",mode==LQR?"LQR":(mode==MANUAL?"MANUAL":"STOP"),
  observer?"OBS":"TRUE",reason,(double)pos,(double)estimate.x[1],(double)angle,(double)estimate.x[3],
  (double)requested,(double)applied,(unsigned long)dt,(unsigned long)drops);
 if(n>0&&n<(int)sizeof(row)&&Serial.availableForWrite()>=n)Serial.write((const uint8_t*)row,n);else ++drops;
}
void setup(){
 ioReady=HW::begin();Serial.begin(115200);
#if !REAL_HARDWARE
 resetSimulation();
#endif
 if(!ioReady)stopSystem("IO_INIT_FAIL");
 Serial.println("# a=arm s=stop z=zero r=SIMreset o=observer f=SIMfullstate +/-=pulse h=heartbeat");
 Serial.println("time_s,source,mode,state_source,reason,x_m,v_est_mps,theta_rad,omega_est_radps,u_requested,u_applied,dt_us,dropped_logs");
 tickAt=logAt=heartbeatAt=micros();
}
void loop(){
 commands();uint32_t now=micros();
 if(ioReady&&HW::emergency())stopSystem("ESTOP");
#if REAL_HARDWARE
 if(mode!=STOPPED&&(uint32_t)(now-heartbeatAt)>Config::HEARTBEAT_US)stopSystem("HEARTBEAT_TIMEOUT");
#endif
 if(mode==MANUAL&&(uint32_t)(now-manualAt)>=Config::MANUAL_US)stopSystem("PULSE_END");
 uint32_t dt=now-tickAt;if(dt<Model::SAMPLE_US)return;tickAt=now;timeUs+=dt;
 if(mode!=STOPPED && dt>Model::SAMPLE_US+Model::SAMPLE_US/2)stopSystem("TIMING_OVERRUN");
#if REAL_HARDWARE
 if(ioReady&&!HW::read(pos,angle))stopSystem("SENSOR_FAULT");
#else
 pos=plant.x[0];angle=plant.x[2];
#endif
 if(!isfinite(pos)||!isfinite(angle)||!finiteState(estimate))stopSystem("NONFINITE");
 if(calibrated&&fabsf(pos)>=Config::X_LIMIT)stopSystem("POSITION_LIMIT");
 if(mode==LQR&&fabsf(angle)>=Config::ANGLE_LIMIT)stopSystem("ANGLE_LIMIT");
 if(mode==STOPPED){estimate=State();estimate.x[0]=pos;estimate.x[2]=angle;}
 if(mode==LQR){
#if !REAL_HARDWARE
  if(!observer)estimate=plant;
#endif
  requested=controlLQR(estimate);
  if(!isfinite(requested))stopSystem("BAD_CONTROL");
  else {applied=HW::write(clipped(requested));if(!isfinite(applied))stopSystem("PWM_FAULT");}
 }else if(mode==MANUAL){requested=manualInput;applied=HW::write(requested);if(!isfinite(applied))stopSystem("PWM_FAULT");}
 if((uint32_t)(now-logAt)>=Config::LOG_US){logAt=now;logging(dt);}
 if(mode==LQR&&observer)estimate=observeNext(estimate,pos,angle,applied);
#if !REAL_HARDWARE
 // Simulator paused at STOP so initial pendulum does not fall before arm.
 if(mode!=STOPPED)simulate(plant,applied);
#endif
}
