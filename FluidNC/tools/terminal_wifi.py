"""Minimal WiFi terminal for FluidNC (telnet, port 23).

Usage:
    python tools/terminal_wifi.py [host]      (default host: 192.168.137.76)

Type commands and press Enter.  "salir" or Ctrl+C exits.
Ctrl+X (sent as "^X") resets FluidNC; "!" is feed hold and "~" resumes.
"""
import socket
import sys
import threading

host = sys.argv[1] if len(sys.argv) > 1 else "192.168.137.76"

try:
    sock = socket.create_connection((host, 23), timeout=10)
except OSError as e:
    print(f"No se pudo conectar a {host}:23 ({e}).")
    print("Revisa que el hotspot este encendido y la IP de la placa en Configuracion > Zona con cobertura inalambrica.")
    sys.exit(1)
sock.settimeout(None)
print(f"Conectado a {host}:23. Escribe comandos ('salir' para terminar).")


def reader():
    while True:
        try:
            data = sock.recv(4096)
        except OSError:
            break
        if not data:
            print("\n[conexion cerrada por la placa]")
            break
        sys.stdout.write(data.decode("utf-8", "replace").replace("\r", ""))
        sys.stdout.flush()


threading.Thread(target=reader, daemon=True).start()

try:
    for line in sys.stdin:
        line = line.rstrip("\r\n")
        if line.strip().lower() == "salir":
            break
        if line.strip() == "^X":
            sock.sendall(b"\x18")
        elif line.strip() in ("?", "!", "~"):
            sock.sendall(line.strip().encode())  # realtime commands, no newline needed
        else:
            sock.sendall(line.encode() + b"\n")
except KeyboardInterrupt:
    pass
finally:
    sock.close()
