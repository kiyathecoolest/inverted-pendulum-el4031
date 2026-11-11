#pragma once
#include <math.h>
#include "ModelGains.h"
struct State {float x[4]={0,0,0,0};};
inline float clipped(float u){return fmaxf(-1.0f,fminf(1.0f,u));}
inline bool finiteState(const State& s){for(float v:s.x)if(!isfinite(v))return false;return true;}
inline float controlLQR(const State& s){float u=0;for(int i=0;i<4;i++)u-=Model::K[i]*s.x[i];return u;}
inline State observeNext(const State& h,float pos,float angle,float applied){
 State n;
 for(int i=0;i<4;i++){
  n.x[i]=Model::BD[i]*applied+Model::OBS[i][0]*(pos-h.x[0])+Model::OBS[i][1]*(angle-h.x[2]);
  for(int j=0;j<4;j++)n.x[i]+=Model::AD[i][j]*h.x[j];
 }
 return n;
}
inline State derivative(const State& s,float u){
 State d;d.x[0]=s.x[1];d.x[1]=(Model::KV*u-s.x[1])/Model::TAU;
 d.x[2]=s.x[3];d.x[3]=Model::W2*sinf(s.x[2])-Model::COUPLING*d.x[1]*cosf(s.x[2])-Model::DAMPING*s.x[3];return d;
}
inline State shifted(const State& s,const State& d,float t){State n;for(int i=0;i<4;i++)n.x[i]=s.x[i]+t*d.x[i];return n;}
inline void simulate(State& s,float u){
 // RK4, 10 substeps per tick, zero-order hold pada input.
 const float h=Model::TS/10;
 for(int n=0;n<10;n++){
  State a=derivative(s,u),b=derivative(shifted(s,a,h/2),u);
  State c=derivative(shifted(s,b,h/2),u),d=derivative(shifted(s,c,h),u);
  for(int i=0;i<4;i++)s.x[i]+=h*(a.x[i]+2*b.x[i]+2*c.x[i]+d.x[i])/6;
 }
}
