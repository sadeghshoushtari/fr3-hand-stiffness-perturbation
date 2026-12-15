# Fake IMU quaternions (upper arm hanging, elbow 90 deg) and lag summaries (4 and -6 samples) for run_pipeline_check.sh.
import socket,struct,time,math
s=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
c=math.sqrt(0.5)
t=time.time()
while time.time()-t<8:
    s.sendto(struct.pack('<13f',1,0,0,0,*[0]*9),('127.0.0.1',51003))
    s.sendto(struct.pack('<13f',c,0,0,c,*[0]*9),('127.0.0.1',51042))
    s.sendto(struct.pack('<6f',4,0,0,-6,0,0),('127.0.0.1',51100))
    time.sleep(0.01)
