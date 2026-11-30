"""Runs with Windows Python, started by remote_bridge.py: lines on stdin -> UDP to the robot,
UDP replies -> lines on stdout. WSL (NAT) cannot reach devices on the Windows hotspot;
Windows can. Replies come back on the same socket, so no firewall rule is needed."""
import socket
import sys
import threading

host, port = sys.argv[1], int(sys.argv[2])
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.connect((host, port))


def replies():
    while True:
        try:
            data = sock.recv(8192)
        except OSError:  # port unreachable: receiver not running yet
            continue
        sys.stdout.buffer.write(data + b'\n')
        sys.stdout.buffer.flush()


threading.Thread(target=replies, daemon=True).start()
for line in sys.stdin.buffer:
    try:
        sock.send(line.strip())
    except OSError:
        pass
