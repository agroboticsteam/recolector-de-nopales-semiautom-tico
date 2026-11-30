"""
Comunicación Raspberry Pi -> ESP32 de motores por USB serial.

Uso:
    from motor import ESP32Motores
    m = ESP32Motores("/dev/ttyUSB0")
    m.mover(60, 60)      # orugas: -PWM_MAX a PWM_MAX (el ESP32 limita)
    m.faros(255, 0)      # delantero encendido, trasero apagado
    m.riel_vel(200)      # riel a 200 pasos/s (+ adelante, - atrás, 0 = frenar)
    m.riel(2000)         # riel a una posición absoluta, en pasos
    m.cero()             # la posición actual del riel pasa a ser 0
    m.parar()
    m.cerrar()

Requiere pyserial:  sudo apt install python3-serial
"""
import threading
import time

import serial


class ESP32Motores:
    def __init__(self, puerto="/dev/ttyUSB0", baudios=115200):
        self.ser = serial.Serial(puerto, baudios, timeout=0.1)
        time.sleep(2)          # el ESP32 se reinicia al abrir el puerto
        self.ser.reset_input_buffer()
        self._izq = 0          # PWM pedido a cada oruga
        self._der = 0
        self._rv = 0           # velocidad pedida al riel (pasos/s)
        self.bat = (None, None)  # voltaje de cada batería (motores, control)
        self._activo = True
        self._lock = threading.Lock()
        threading.Thread(target=self._latido, daemon=True).start()
        threading.Thread(target=self._leer, daemon=True).start()

    def _enviar(self, texto):
        with self._lock:
            self.ser.write((texto + "\n").encode())

    def _latido(self):
        # Reenvía cada 200 ms el último comando de orugas y de velocidad del riel.
        # Si este programa se cae, el ESP32 deja de recibirlos y frena
        # (watchdog de 400 ms). Cada 2 s pide el voltaje de las baterías.
        n = 0
        while self._activo:
            self._enviar(f"M {self._izq} {self._der}")
            self._enviar(f"V {self._rv}")
            time.sleep(0.1)
            n += 1
            if n % 10 == 0:
                self._enviar("B")
            time.sleep(0.1)

    def _leer(self):
        # Guarda el voltaje de las baterías y descarta el resto ("OK", etc.)
        while self._activo:
            linea = self.ser.readline().decode(errors="ignore").strip()
            if linea.startswith("B "):
                try:
                    _, a, b = linea.split()
                    self.bat = (float(a), float(b))
                except ValueError:
                    pass

    # PWM de cada oruga, de -255 a 255 (lo envía el latido)
    def mover(self, izq, der):
        self._izq, self._der = int(izq), int(der)

    # Velocidad del riel en pasos/s (+ adelante, - atrás, 0 = frenar)
    def riel_vel(self, pasos_por_s):
        self._rv = int(pasos_por_s)
        self._enviar(f"V {self._rv}")      # sin esperar al siguiente latido

    # Lleva el riel a una posición absoluta, en pasos
    def riel(self, posicion):
        self._rv = 0
        self._enviar(f"R {int(posicion)}")

    # La posición actual del riel pasa a ser 0
    def cero(self):
        self._rv = 0
        self._enviar("Z")

    # Brillo de los faros, de 0 a 255
    def faros(self, delantero, trasero):
        self._enviar(f"L {int(delantero)} {int(trasero)}")

    # Detiene orugas y riel de inmediato
    def parar(self):
        self._izq = self._der = 0
        self._rv = 0
        self._enviar("S")

    def cerrar(self):
        self.parar()
        self._activo = False
        time.sleep(0.3)
        self.ser.close()


# Prueba rápida: faro delantero, avance y reversa
if __name__ == "__main__":
    m = ESP32Motores()
    try:
        m.faros(255, 0)
        m.mover(60, 60)       # avanzar
        time.sleep(2)
        m.mover(0, 0)
        time.sleep(0.5)
        m.mover(-60, -60)     # reversa (el ESP32 hace la pausa solo)
        time.sleep(2)
    finally:
        m.cerrar()
