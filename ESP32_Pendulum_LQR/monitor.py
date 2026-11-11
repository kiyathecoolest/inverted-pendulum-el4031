"""Serial CSV logger + heartbeat. pip install pyserial"""
import argparse, queue, threading, time
import serial
p=argparse.ArgumentParser();p.add_argument('port',help='contoh COM5 atau /dev/ttyUSB0');p.add_argument('--output',default='pendulum_log.csv');args=p.parse_args()
q=queue.Queue()
def keyboard():
 while True:
  try:q.put(input().strip())
  except EOFError:return
threading.Thread(target=keyboard,daemon=True).start()
print('Tidak auto-arm. a arm; s stop; z zero; r reset SIM; o observer; f full-state SIM; +/- pulse; q quit.')
with serial.Serial(args.port,115200,timeout=.02,write_timeout=.2) as ser,open(args.output,'w',newline='') as out:
 heartbeat=0.;header=False;buffer=bytearray()
 try:
  while True:
   now=time.monotonic()
   if now-heartbeat>=.1:ser.write(b'h');heartbeat=now
   while not q.empty():
    command=q.get()
    if command=='q':raise KeyboardInterrupt
    if command in ('a','s','z','r','o','f','+','-'):ser.write(command.encode())
    else:print('Perintah tidak dikenal')
   buffer.extend(ser.read(ser.in_waiting or 1))
   while b'\n' in buffer:
    line,_,remaining=buffer.partition(b'\n');buffer=bytearray(remaining)
    text=line.decode(errors='replace').strip();print(text)
    if text.startswith('time_s,'):
     if not header:out.write(text+'\n');header=True
    elif header and (',SIM,' in text or ',REAL,' in text):out.write(text+'\n');out.flush()
   if len(buffer)>8192:buffer.clear()
 except KeyboardInterrupt:pass
 finally:
  try:ser.write(b's');ser.flush()
  except serial.SerialException:pass
