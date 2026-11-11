from pathlib import Path
import numpy as np
from scipy.linalg import solve_discrete_are
from scipy.signal import cont2discrete, place_poles
from scipy.integrate import solve_ivp
import json
root=Path(__file__).resolve().parents[1]
T=.01; Kv=.03787; tau=.05; L=.32; b=.05; g=9.81
k=3/(2*L); w2=3*g/(2*L)
A=np.array([[0,1,0,0],[0,-1/tau,0,0],[0,0,0,1],[0,k/tau,w2,-b]])
B=np.array([[0],[Kv/tau],[0],[-k*Kv/tau]])
C=np.array([[1,0,0,0],[0,0,1,0]])
Ad,Bd,_,_,_=cont2discrete((A,B,C,np.zeros((2,1))),T)
Q=np.diag([1/(.275/2)**2,0,1/np.deg2rad(5)**2,0]); R=np.array([[1.]])
P=solve_discrete_are(Ad,Bd,Q,R)
K=np.linalg.solve(R+Bd.T@P@Bd,Bd.T@P@Ad)
# Discrete predictor observer. Nominal poles chosen for initial development only.
Lo=place_poles(Ad.T,C.T,np.exp(np.array([-12.,-14.,-16.,-18.])*T)).gain_matrix.T

def matrix(name,a):
 a=np.asarray(a)
 if a.ndim==1:return 'constexpr float '+name+'['+str(a.size)+'] = {'+', '.join(f'{v:.10e}f' for v in a)+'};\n'
 return f'constexpr float {name}[{a.shape[0]}][{a.shape[1]}] = {{'+',\n'.join('{'+', '.join(f'{v:.10e}f' for v in row)+'}' for row in a)+'};\n'
header='#pragma once\n// Generated from GitHub model_inverted_pendulum_lab.m; Ts=0.01 s.\nnamespace Model {\nconstexpr float TS=0.01f;\nconstexpr unsigned SAMPLE_US=10000;\nconstexpr float KV=0.03787f, TAU=0.05f, W2='+str(w2)+'f, COUPLING='+str(k)+'f, DAMPING=0.05f;\n'
for name,a in [('AD',Ad),('BD',Bd[:,0]),('K',K[0]),('OBS',Lo)]:header+=matrix(name,a)
header+='}\n';(root/'PendulumLQR/ModelGains.h').write_text(header)

def f(t,s,u):
 acc=(Kv*u-s[1])/tau
 return [s[1],acc,s[3],w2*np.sin(s[2])-k*acc*np.cos(s[2])-b*s[3]]
results=[]
for observer in (False,True):
 for angle in [.5,1,1.5,2,3]:
  s=np.array([0.,0.,np.deg2rad(angle),0.]);hat=s.copy(); mx=0.; ma=0.;sat=0;trip=False
  for step in range(1000):
   u=float(np.clip(-(K@(hat if observer else s))[0],-1,1));sat+=abs(u)>.999
   hn=Ad@hat+Bd[:,0]*u+Lo@(C@s-C@hat)
   s=solve_ivp(lambda t,x:f(t,x,u),(0,T),s,rtol=1e-8,atol=1e-10).y[:,-1];hat=hn
   mx=max(mx,abs(s[0]));ma=max(ma,abs(s[2]))
   if abs(s[0])>=.10 or abs(s[2])>=np.deg2rad(10):trip=True;break
  results.append(dict(observer=observer,initial_deg=angle,trip=trip,duration_s=(step+1)*T,max_x_m=mx,max_angle_deg=np.rad2deg(ma),final_angle_deg=np.rad2deg(s[2]),saturated_ticks=sat))
report={'Ts_s':T,'K':K.tolist(),'closed_loop_poles':np.linalg.eigvals(Ad-Bd@K).tolist(),'observer_poles':np.linalg.eigvals(Ad-Lo@C).tolist(),'tests':results}
# Complex poles rendered explicitly for JSON.
(root/'validation.json').write_text(json.dumps(report,indent=2,default=lambda z:{'real':z.real,'imag':z.imag}))
print('K=',K)
print('max pole magnitude=',max(abs(np.linalg.eigvals(Ad-Bd@K))))
for x in results:print(x)
assert max(abs(np.linalg.eigvals(Ad-Bd@K)))<1
assert max(abs(np.linalg.eigvals(Ad-Lo@C)))<1
assert not results[0]['trip'] and not results[5]['trip']
