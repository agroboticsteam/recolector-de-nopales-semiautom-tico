#!/usr/bin/env python3
"""
Servidor del recolector de nopales (Raspberry Pi 4).
- Sirve la interfaz web (static/index.html) y el video MJPEG de las 3 cámaras.
- Recibe el estado del mando desde el dispositivo del operador (/api/entrada) y lo
  traduce a comandos para el ESP32 de motores (serial) y el brazo RoArm-M2-S (serial, JSON).
- El único enlace inalámbrico es dispositivo del operador <-> Raspberry Pi.

Instalar:  sudo apt install python3-serial python3-flask python3-opencv
Ejecutar:  python3 servidor.py   ->  en el navegador: http://192.168.50.1:8000
"""
import json, os, re, threading, time
import cv2, serial
from flask import Flask, Response, jsonify, request, send_from_directory
from motor import ESP32Motores

# ---------- Configuración ----------
ARRANQUE = time.time()            # hora de inicio del servidor
USAR_BRAZO = True                 # False = funcionar sin el brazo conectado
# Puertos seriales por identificador fijo, para que no se intercambien al reiniciar
PUERTO_MOTORES = "/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0"
PUERTO_BRAZO   = "/dev/serial/by-id/usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_2ecce67eeb72ef11a5a77e4f8fcc3fa0-if00-port0"
CAMARAS = {"arm": "/dev/cam_decxin", "front": "/dev/cam_generica1", "rear": "/dev/cam_generica2"}   # alias fijos por puerto USB (regla udev)
# Giro de imagen por cámara: None = normal, 1 = espejo horizontal, 0 = voltear vertical, -1 = girar 180°
VOLTEAR = {"arm": 1, "front": 1, "rear": 1}
VEL_BASE, VEL_HOMBRO, VEL_CODO, VEL_PINZA = 1.2, 0.8, 0.8, 8.0   # velocidad de cada articulación con el stick a fondo, rad/s
ACC_PINZA = 0                     # aceleración de la pinza (0 = máxima)
SIGNO = {"base": -1, "hombro": 1, "codo": -1, "pinza": 1}         # sentido de cada eje respecto al stick
# Límites de cada articulación y posición inicial, en radianes
LIMITES = {"base": (-3.14, 3.14), "hombro": (-1.57, 1.57), "codo": (0.0, 3.14), "mano": (1.50, 3.14)}
HOME = {"base": 0.0, "hombro": 0.0, "codo": 1.570796, "mano": 3.14}
RIEL_VEL = 4000                   # pasos/s pedidos al riel (el ESP32 los limita a VEL_MAX_RIEL)
ESCALA_PWM = 255                  # PWM máximo pedido a las orugas (el ESP32 limita con PWM_MAX)
TIEMPO_SIN_DATOS = 0.5            # s sin mensajes del operador: detener el robot
APAGAR_LUCES_S = 10               # s sin conexión: apagar faros y LED del brazo

app = Flask(__name__, static_folder="static")
motores = ESP32Motores(PUERTO_MOTORES)
lock = threading.Lock()
entrada, ultimo_msg, eventos = {}, 0.0, []
estado = {"bat1": None, "bat2": None, "nopales": 0, "faros": [False, False], "led": False, "arranque": ARRANQUE}
estado["estop"] = True
estado["corte"] = None
estop_srv = True                  # el paro arranca activo y solo se libera con Start

# ---------- Brazo (serial, una línea JSON por comando) ----------
class Brazo:
    def __init__(self, puerto):
        self.ser = serial.Serial(baudrate=115200, dsrdtr=None, timeout=0.1)
        self.ser.setRTS(False); self.ser.setDTR(False)   # evita reiniciar el ESP32 del brazo al abrir
        self.ser.port = puerto; self.ser.open()
        self.lock = threading.Lock()
        self.fb, self.fb_t = None, 0.0
        threading.Thread(target=self._vaciar, daemon=True).start()
    def _vaciar(self):
        # Guarda la última respuesta de posición (T:1051) y descarta lo demás
        while True:
            try: linea = self.ser.readline().decode(errors="ignore").strip()
            except serial.SerialException: time.sleep(0.5); continue
            if '"T":1051' in linea:
                try: self.fb, self.fb_t = json.loads(linea), time.time()
                except ValueError: pass
    def posicion(self, espera=1.0):
        t0 = time.time(); self.enviar({"T": 105})
        while time.time() - t0 < espera:
            if self.fb_t >= t0: return self.fb
            time.sleep(0.02)
        return None
    def enviar(self, cmd):
        with self.lock:
            try: self.ser.write((json.dumps(cmd) + "\n").encode())
            except serial.SerialException as e: print("[AVISO] brazo:", e)
# Sustituto cuando el brazo no está conectado: imprime los comandos
class BrazoSimulado:
    def enviar(self, cmd): print("[brazo simulado]", json.dumps(cmd))
    def posicion(self, espera=1.0): return None

try:
    if not USAR_BRAZO: raise serial.SerialException("desactivado en la configuración")
    brazo = Brazo(PUERTO_BRAZO)
except (serial.SerialException, OSError) as e:
    print(f"[AVISO] Sin brazo ({e}). Sigo sin él; los comandos se imprimen aquí.")
    brazo = BrazoSimulado()
brazo_ultimo = brazo_una_vez = brazo.enviar
SUBIDA_MM = 35                    # mm que sube el brazo para dejar la cuchilla arriba de la unión
auto_brazo, ang_sync = False, None

# Espera a que el brazo deje de moverse y devuelve su posición final
def esperar_quieto(tmax=4.0):
    time.sleep(0.5)
    fin, ant = time.time() + tmax, None
    while time.time() < fin:
        time.sleep(0.3)
        q = brazo.posicion(0.6)
        if q and ant and abs(q["z"] - ant["z"]) < 0.5: return q    # ya no se mueve
        ant = q or ant
    return ant

# Sube la pinza SUBIDA_MM en vertical y corrige lo que el brazo cede por su peso
def subir_corte():
    global auto_brazo, ang_sync
    try:
        p = brazo.posicion()
        if not p:
            print("[corte] el brazo no respondió"); estado["corte"] = None; return
        meta = p["z"] + SUBIDA_MM
        cx, cz, q = p["x"], meta, p
        for intento in range(4):
            brazo.enviar({"T": 104, "x": cx, "y": p["y"], "z": cz, "t": p["t"], "spd": 3.0})
            q = esperar_quieto() or q
            falta = meta - q["z"]
            if abs(falta) < 2 or cz - meta > 45: break
            cz += falta; cx += p["x"] - q["x"]       # compensa lo que el brazo cede por su peso
        ang_sync = {"base": q["b"], "hombro": q["s"], "codo": q["e"], "mano": q["t"]}
        estado["corte"] = "listo" if abs(meta - q["z"]) < 4 else None
        print(f"[corte] z {p['z']:.0f} -> {q['z']:.0f} mm (meta {meta:.0f})")
    finally:
        auto_brazo = False

# ---------- Nivel de baterías ----------
# Voltaje en reposo -> porcentaje de carga para LiFePO4 de 12.8 V
CURVA_LIFEPO4 = [(10.0, 0), (12.5, 10), (12.8, 20), (13.0, 40), (13.1, 50),
                 (13.2, 60), (13.3, 80), (13.4, 90), (13.6, 100)]

# Interpolación lineal entre los puntos de la curva
def interpola(v, curva):
    if v <= curva[0][0]: return 0
    for (v0, p0), (v1, p1) in zip(curva, curva[1:]):
        if v <= v1:
            return round(p0 + (v - v0) / (v1 - v0) * (p1 - p0))
    return 100

def leer_bateria(n):
    """Devuelve 0-100 o None. n = 1 (motores) o 2 (control)."""
    v = motores.bat[n - 1]
    if v is None: return None
    return interpola(v, CURVA_LIFEPO4)

# ---------- Mezcla de orugas ----------
# Convierte avance (v) y giro (w) en PWM para cada oruga
def mezclar(d):
    v, w, m = d.get("v", 0), d.get("w", 0), d.get("modo", "stop")
    if m == "straight": izq = der = v
    elif m == "rotate": izq, der = w, -w            # giro en sitio
    elif m == "arc":    der, izq = v - w, v + w     # relación de velocidades
    else:               izq = der = 0
    mx = max(abs(izq), abs(der), 1)                 # normaliza sin perder la proporción
    return int(izq / mx * ESCALA_PWM), int(der / mx * ESCALA_PWM)

# ---------- Lazo de control (20 Hz) ----------
# Aplica la última entrada del mando a orugas, riel y brazo, y vigila la conexión
def lazo():
    global auto_brazo, ang_sync, estop_srv
    ang, riel, t0, detenido, base_ant = dict(HOME), 0.0, time.time(), True, None
    while True:
        time.sleep(0.05); ahora = time.time(); dt = ahora - t0; t0 = ahora
        with lock:
            e, vivo_t = dict(entrada), ultimo_msg
            evs = eventos[:]; eventos.clear()
        auto = auto_brazo
        if ang_sync: ang.update(ang_sync); ang_sync = None      # posición real tras la subida automática
        estado["bat1"], estado["bat2"] = leer_bateria(1), leer_bateria(2)
        sin_datos = ahora - vivo_t > TIEMPO_SIN_DATOS
        if ahora - vivo_t > 2 and vivo_t > 0: estop_srv = True; estado["estop"] = True    # 2 s sin conexión: paro de emergencia
        if sin_datos or e.get("estop"):
            if not detenido: motores.parar(); detenido = True
            if ahora - vivo_t > APAGAR_LUCES_S and (any(estado["faros"]) or estado["led"]):
                estado["faros"] = [False, False]; estado["led"] = False
                motores.faros(0, 0); brazo_una_vez({"T": 114, "led": 0})
            continue
        detenido = False
        # Eventos de un solo disparo (botones)
        for ev in evs:
            if ev["e"] == "led":
                estado["led"] = not estado["led"]
                brazo_una_vez({"T": 114, "led": 255 if estado["led"] else 0})
            elif ev["e"] == "reset":
                ang.update(HOME); brazo_una_vez({"T": 100})
            elif ev["e"] == "faros":
                v = ev["vista"]; idx = [0] if v == "front" else [1] if v == "rear" else [0, 1]
                nuevo = not all(estado["faros"][i] for i in idx)    # si todas encendidas -> apagar
                for i in idx: estado["faros"][i] = nuevo
                motores.faros(*(255 if f else 0 for f in estado["faros"]))
            elif ev["e"] == "subir" and not auto_brazo:
                auto_brazo = True; estado["corte"] = "subiendo"
                threading.Thread(target=subir_corte, daemon=True).start()
            elif ev["e"] == "nopal":
                estado["nopales"] = max(0, min(10, estado["nopales"] + ev["d"]))
        if not e.get("deadman"):                              # sin gatillos: nada se mueve
            motores.mover(0, 0)
            motores.riel_vel(0); continue
        if e.get("modo") == "transporte":
            motores.mover(*mezclar(e.get("drive", {})))
            motores.riel_vel(0)
        else:
            motores.mover(0, 0)
            a = e.get("arm", {})
            if auto: a = {}                                   # durante la subida automática se ignoran los sticks
            elif a.get("base") or a.get("hombro") or a.get("codo"): estado["corte"] = None
            ang["base"]   += SIGNO["base"]   * a.get("base", 0)   * VEL_BASE   * dt
            ang["hombro"] += SIGNO["hombro"] * a.get("hombro", 0) * VEL_HOMBRO * dt
            ang["codo"]   += SIGNO["codo"]   * a.get("codo", 0)   * VEL_CODO   * dt
            ang["mano"]   += SIGNO["pinza"]  * a.get("pinza", 0)  * VEL_PINZA  * dt
            for k, (lo, hi) in LIMITES.items(): ang[k] = max(lo, min(hi, ang[k]))
            # T:102 mueve todas las articulaciones; T:101 solo la pinza (articulación 4)
            if a.get("base") or a.get("hombro") or a.get("codo"):
                # la base se manda con signo invertido porque el brazo la mide en sentido contrario
                brazo_ultimo({"T": 102, "base": round(ang["base"], 4) * -1, "shoulder": round(ang["hombro"], 4),
                              "elbow": round(ang["codo"], 4), "hand": round(ang["mano"], 4), "spd": 0, "acc": 30})
            elif a.get("pinza"):
                brazo_ultimo({"T": 101, "joint": 4, "rad": round(ang["mano"], 4), "spd": 0, "acc": ACC_PINZA})
            motores.riel_vel(e.get("riel", 0) * RIEL_VEL)
threading.Thread(target=lazo, daemon=True).start()

# ---------- Cámaras ----------
ANCHO, ALTO, FPS_CAM, CALIDAD_JPEG = 320, 240, 15, 60   # captura y calidad del JPEG enviado

# Convierte un alias (/dev/cam_...) en el número de /dev/videoN que usa OpenCV
def indice_video(ruta):
    if isinstance(ruta, int): return ruta
    real = os.path.realpath(ruta)
    m = re.search(r"video(\d+)$", real)
    return int(m.group(1)) if m else ruta

LINEA_UNION = 0.85                # altura de la línea guía de corte, como fracción de la imagen

# Dibuja sobre la cámara del brazo la línea donde debe quedar la unión del nopal
def guia_corte(f):
    h, w = f.shape[:2]
    yu = int(LINEA_UNION * h)
    c = estado.get("corte")
    color = (0, 200, 0) if c == "listo" else (0, 190, 255)
    texto = "ZONA SEGURA: CORTA" if c == "listo" else "SUBIENDO..." if c == "subiendo" else "UNION AQUI"
    cv2.line(f, (0, yu), (w, yu), color, 2)
    cv2.putText(f, texto, (8, yu - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)

# Captura una cámara en su propio hilo solo mientras alguien la está viendo
class Camara:
    def __init__(self, idx, volteo=None):
        self.idx, self.volteo = idx, volteo
        self.frame, self.num, self.n = None, 0, 0
        self.hilo, self.lock = None, threading.Lock()
        self.dibujo = None

    def _abrir(self):
        cap = cv2.VideoCapture(indice_video(self.idx), cv2.CAP_V4L2)
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))   # formato comprimido: menos ancho de banda USB
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, ANCHO)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, ALTO)
        cap.set(cv2.CAP_PROP_FPS, FPS_CAM)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        return cap

    def _correr(self):
        cap, fallos, libre_desde = None, 0, None
        while True:
            with self.lock:
                if self.n == 0:
                    libre_desde = libre_desde or time.time()
                    if time.time() - libre_desde > 3:     # 3 s sin nadie viendo: liberar
                        self.hilo = None                  # se decide dentro del lock: sin carreras
                        break
                else:
                    libre_desde = None
                hay = self.n > 0
            if not hay: time.sleep(0.1); continue
            if cap is None:
                cap = self._abrir()
                if not cap.isOpened():
                    print(f"[AVISO] No abre la cámara {self.idx}")
                    cap.release(); cap = None; time.sleep(1); continue
            ok, f = cap.read()
            if not ok:
                fallos += 1
                if fallos > 10: cap.release(); cap = None; fallos = 0   # demasiados fallos: reabrir la cámara
                time.sleep(0.05); continue
            fallos = 0
            if self.volteo is not None: f = cv2.flip(f, self.volteo)
            if self.dibujo: self.dibujo(f)
            self.frame = cv2.imencode(".jpg", f, [cv2.IMWRITE_JPEG_QUALITY, CALIDAD_JPEG])[1].tobytes()
            self.num += 1
        if cap: cap.release()

    # Genera el flujo MJPEG para un cliente
    def stream(self):
        with self.lock:
            self.n += 1
            if self.hilo is None:
                self.hilo = threading.Thread(target=self._correr, daemon=True); self.hilo.start()
        ultimo = -1
        try:
            while True:
                if self.num != ultimo and self.frame:
                    ultimo = self.num
                    yield b"--f\r\nContent-Type: image/jpeg\r\n\r\n" + self.frame + b"\r\n"
                else:
                    time.sleep(0.02)
        finally:
            with self.lock: self.n -= 1
camaras = {k: Camara(i, VOLTEAR.get(k)) for k, i in CAMARAS.items()}
camaras["arm"].dibujo = guia_corte

# ---------- Rutas web ----------
@app.route("/video/<nombre>")
def video(nombre):
    return Response(camaras[nombre].stream(), mimetype="multipart/x-mixed-replace; boundary=f")

# Recibe el estado del mando 20 veces por segundo y responde con el estado del robot
@app.route("/api/entrada", methods=["POST"])
def api_entrada():
    global entrada, ultimo_msg, estop_srv
    d = request.get_json(force=True)
    with lock:
        if d.get("estop"): estop_srv = True                                                   # B
        elif any(ev.get("e") == "liberar" for ev in d.get("eventos", [])): estop_srv = False   # Start
        d["estop"] = estop_srv
        estado["estop"] = estop_srv
        entrada, ultimo_msg = d, time.time()
        eventos.extend(d.get("eventos", []))
    return jsonify(estado)

# Ajusta el contador de nopales desde otro programa: {"delta": 1} o {"delta": -1}
@app.route("/api/nopales", methods=["POST"])
def api_nopales():
    delta = request.get_json(force=True).get("delta", 1)
    estado["nopales"] = max(0, min(10, estado["nopales"] + delta))
    return jsonify(estado)

@app.route("/")
def inicio(): return send_from_directory("static", "index.html")

if __name__ == "__main__":
    app.run(host="0.0.0.0", port=8000, threaded=True)
