#pragma once
#include <Arduino.h>
#include "Config.h"
#include "Control.h"
namespace HW {
#if REAL_HARDWARE
// Arduino-ESP32 3.x API. GPIO input external harus kompatibel 3.3 V.
portMUX_TYPE mux=portMUX_INITIALIZER_UNLOCKED;
volatile int32_t cartCount=0, angleCount=0;
volatile uint32_t invalidTransitions=0;
volatile uint8_t cartPrev=0, anglePrev=0;
int32_t cartZero=0,angleZero=0;
bool attached=false, pinsReady=false;
inline int8_t transition(uint8_t old,uint8_t now){
 const int8_t table[16]={0,-1,1,0,1,0,0,-1,-1,0,0,1,0,1,-1,0};
 return table[(old<<2)|now];
}
void cartISR(){
 portENTER_CRITICAL_ISR(&mux);
 uint8_t n=(digitalRead(Config::CART_A)<<1)|digitalRead(Config::CART_B);
 if((n^cartPrev)==3)++invalidTransitions;
 cartCount+=transition(cartPrev,n);cartPrev=n;
 portEXIT_CRITICAL_ISR(&mux);
}
void angleISR(){
 portENTER_CRITICAL_ISR(&mux);
 uint8_t n=(digitalRead(Config::ANGLE_A)<<1)|digitalRead(Config::ANGLE_B);
 if((n^anglePrev)==3)++invalidTransitions;
 angleCount+=transition(anglePrev,n);anglePrev=n;
 portEXIT_CRITICAL_ISR(&mux);
}
inline bool emergency(){return digitalRead(Config::ESTOP)!=LOW;}
inline void stop(){
 if(!pinsReady)return;
 digitalWrite(Config::ENABLE,Config::ENABLE_ACTIVE_HIGH?LOW:HIGH);
 if(attached)ledcWrite(Config::PWM,0);
}
inline bool begin(){
 const int pins[]={Config::CART_A,Config::CART_B,Config::ANGLE_A,Config::ANGLE_B,Config::PWM,Config::DIR,Config::ENABLE,Config::ESTOP};
 for(int i=0;i<8;i++){if(pins[i]<0)return false;for(int j=0;j<i;j++)if(pins[i]==pins[j])return false;}
 pinsReady=true;
 pinMode(Config::ENABLE,OUTPUT);digitalWrite(Config::ENABLE,Config::ENABLE_ACTIVE_HIGH?LOW:HIGH);
 pinMode(Config::DIR,OUTPUT);digitalWrite(Config::DIR,LOW);
 pinMode(Config::PWM,OUTPUT);digitalWrite(Config::PWM,LOW);
 pinMode(Config::ESTOP,INPUT_PULLUP); // NC ke GND: terputus/ditekan => HIGH => stop
 attached=ledcAttach(Config::PWM,Config::PWM_HZ,Config::PWM_BITS);
 if(!attached)return false;
 pinMode(Config::CART_A,INPUT);pinMode(Config::CART_B,INPUT);
 pinMode(Config::ANGLE_A,INPUT);pinMode(Config::ANGLE_B,INPUT);
 cartPrev=(digitalRead(Config::CART_A)<<1)|digitalRead(Config::CART_B);
 anglePrev=(digitalRead(Config::ANGLE_A)<<1)|digitalRead(Config::ANGLE_B);
 attachInterrupt(Config::CART_A,cartISR,CHANGE);attachInterrupt(Config::CART_B,cartISR,CHANGE);
 attachInterrupt(Config::ANGLE_A,angleISR,CHANGE);attachInterrupt(Config::ANGLE_B,angleISR,CHANGE);
 stop();return true;
}
inline void zero(){
 portENTER_CRITICAL(&mux);cartZero=cartCount;angleZero=angleCount;invalidTransitions=0;portEXIT_CRITICAL(&mux);
}
inline bool read(float& pos,float& angle){
 portENTER_CRITICAL(&mux);int32_t c=cartCount,a=angleCount;uint32_t bad=invalidTransitions;portEXIT_CRITICAL(&mux);
 pos=(c-cartZero)*Config::METERS_PER_COUNT;angle=(a-angleZero)*Config::RADIANS_PER_COUNT;
 return bad==0 && isfinite(pos)&&isfinite(angle);
}
inline float write(float u){
 if(emergency() || !isfinite(u)){stop();return 0;}
 u=clipped(u);const uint32_t maximum=(1u<<Config::PWM_BITS)-1;
 uint32_t duty=(uint32_t)lroundf(fabsf(u)*maximum);
 // Disable while switching direction; driver-specific dead time must be checked.
 stop();digitalWrite(Config::DIR,((u>=0)==Config::POSITIVE_DIR_HIGH)?HIGH:LOW);
 if(!ledcWrite(Config::PWM,duty))return NAN;
 digitalWrite(Config::ENABLE,Config::ENABLE_ACTIVE_HIGH?HIGH:LOW);
 return (u>=0?1.f:-1.f)*duty/maximum;
}
#else
inline bool begin(){return true;}
inline bool emergency(){return false;}
inline void stop(){}
inline void zero(){}
inline bool read(float&,float&){return false;}
inline float write(float u){return clipped(u);}
#endif
}
