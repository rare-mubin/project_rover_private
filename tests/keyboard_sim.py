#!/usr/bin/env python3
"""Offline simulation of jetson_keyboard_drive.py with fake ESP32 and UNO boards.
No hardware needed (pyserial must be installed). Prints the commands the script
sends to the ESP32 (time in s, command).

    python3 tests/keyboard_sim.py approach   # obstacle closing in at the front: slow, then stop at 40 cm
    python3 tests/keyboard_sim.py spikes     # false 15 cm readings + dropped echoes: must keep driving
    python3 tests/keyboard_sim.py dropout    # obstacle at 55 cm, every 3rd echo missing: steady slow speed
    python3 tests/keyboard_sim.py leave      # obstacle goes away: speed rises gently
    python3 tests/keyboard_sim.py side       # wall closes in at the side: gentle side stop, then w refused
    python3 tests/keyboard_sim.py cam        # camera keys: prints the look commands sent to the UNO
"""
import sys, os, pty, time, threading, importlib.util, io
REAL_OUT=sys.stdout
HERE=os.path.dirname(os.path.abspath(__file__))
spec=importlib.util.spec_from_file_location("kd",os.path.join(HERE,"..","jetson","jetson_keyboard_drive.py"))
kd=importlib.util.module_from_spec(spec); spec.loader.exec_module(kd)
real_sleep=time.sleep
T0=[None]; N=[0]
MODE=sys.argv[1]
class Drive:
    def __init__(s): s.sent=[]; s.hello=["Commands: f b l r cw ccw [pct]"]
    def reset_input_buffer(s): pass
    def write(s,b): s.sent.append((round(time.time()-(T0[0] or time.time()),2), b.decode().strip()))
    def readline(s):
        if s.hello: return (s.hello.pop(0)+"\n").encode()
        real_sleep(0.05); return b""
    def close(s): pass
class Sens:
    sent=[]
    def __init__(s): s.hello=True
    def reset_input_buffer(s): pass
    def write(s,b): Sens.sent.append(b.decode().strip())
    def readline(s):
        if s.hello: s.hello=False; return b"U,1,200,-1,-1,-1\n"
        real_sleep(0.14); N[0]+=1
        t=time.time()-(T0[0] or time.time())
        if MODE=="cam":
            return b"U,1,150.0,-1,-1,-1\n"
        if MODE=="leave":
            d = 55.0 if t < 2.0 else -1
            return f"U,1,{d:.1f},-1,-1,-1\n".encode()
        if MODE=="dropout":
            d = -1 if N[0] % 3 == 0 else max(55.0, 150 - 40*t)
            return f"U,1,{d:.1f},-1,-1,-1\n".encode()
        if MODE=="side":
            left = 60.0 if t < 1.5 else 20.0
            return f"U,1,150.0,-1,-1,{left:.1f}\n".encode()
        if MODE=="spikes":
            d = 15.0 if N[0]%9==0 else (-1 if N[0]%7==0 else 150.0)   # single bad readings
        else:
            d=max(5,150-30*max(0,t-0.5))
        return f"U,1,{d:.1f},-1,-1,-1\n".encode()
    def close(s): pass
drv,sen=Drive(),Sens()
ports={"/dev/ttyACM0":drv,"/dev/ttyACM1":sen}
kd.glob.glob=lambda pat: sorted(ports) if "ACM" in pat else ["/dev/ttyUSB0"]
kd.serial.Serial=lambda port,b,timeout=0.2: ports[port]
kd.time.sleep=lambda s: None
m,sl=pty.openpty()
sys.stdin=os.fdopen(sl,'r'); sys.stdout=io.StringIO(); sys.argv=['x']
threading.Thread(target=kd.main,daemon=True).start()
real_sleep(0.5); T0[0]=time.time(); drv.sent.clear()
if MODE=="cam":
    for key in [b"\x1b[A", b"\x1b[A\x1b[A", b"\x1b[D", b"l", b"lll", b"\x1b[Z", b"\x1b[B", b"c"]:
        os.write(m,key); real_sleep(0.15)
    os.write(m,b'x'); real_sleep(0.5)
else:
    os.write(m,b'w'); real_sleep(4); os.write(m,b'w'); real_sleep(0.5); os.write(m,b'x'); real_sleep(0.5)
scr=sys.stdout.getvalue()
sys.stdout=REAL_OUT
print("screen:", [l.strip() for l in scr.replace("\r","\n").splitlines() if "SIDE" in l or "BLOCK" in l][-2:])
if MODE=="cam": print("UNO got:", Sens.sent)
prev=None
for t,c in drv.sent:
    if c!=prev: print(t,c)
    prev=c
