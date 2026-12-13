import socket, struct, time, sys
dur=float(sys.argv[1]); rate=float(sys.argv[2]) if len(sys.argv)>2 else 1000
tx=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
rx=socket.socket(socket.AF_INET,socket.SOCK_DGRAM); rx.bind(('127.0.0.1',9002)); rx.setblocking(False)
t=0.0; dt=1/rate; n=0; m=0; last=None; t0=time.monotonic()
while time.monotonic()-t0<dur:
    t+=dt
    pkt=struct.pack('<18d', t, 0,0,0, 0,0,-9.81, 1,0,0,0, 0,0,0, -79.51825,40.4635,0.029, 101325)
    tx.sendto(pkt,('127.0.0.1',9003)); n+=1
    try:
        while True:
            d=rx.recv(1024); m+=1; last=struct.unpack_from('<4f',d)
    except BlockingIOError: pass
    nxt=t0+t
    s=nxt-time.monotonic()
    if s>0: time.sleep(s)
print(f'fdm_sent={n} motor_pkts={m} last={last}')
