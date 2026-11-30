<p align="center">
  <img src="docs/agrobotics_logo.png" alt="AGROBOTICS" width="420">
</p>

# Recolector semiautomático de nopales

Robot de orugas que un operador maneja a distancia, con un mando, para cortar y recolectar nopales. La interfaz es una página web que se abre en cualquier dispositivo electrónico (celular, tableta, laptop o computadora) conectado a la red Wi-Fi que genera el propio robot. No requiere instalar ninguna aplicación.

Proyecto Integrador de Ingeniería Mecatrónica, Facultad de Ingeniería. Equipo **AGROBOTICS**.

## Características

- **Dos modos de operación:** *Transporte* (mover el chasis) y *Recolección* (brazo, pinza y riel).
- **Video en vivo** de tres cámaras: delantera, trasera y del brazo, con selección automática según el movimiento.
- **Ayuda visual para el corte:** una línea de referencia sobre la imagen del brazo y una subida automática que deja la cuchilla en zona segura, por encima de la unión del cladodio.
- **Indicadores** de carga de las dos baterías y contador de nopales que el operador ajusta desde el mando.
- **Varias capas de seguridad:** hombre muerto, paro de emergencia, detección de pérdida de conexión y vigilancia en el ESP32.

## Arquitectura

<p align="center">
  <img src="docs/diagrama_comunicacion.png" alt="Diagrama de comunicación" width="700">
</p>

| Componente | Función |
|---|---|
| Dispositivo electrónico | Abre la página, lee el mando por Bluetooth y muestra el video |
| Raspberry Pi 4 | Genera la red Wi-Fi, ejecuta el servidor y transmite las cámaras |
| ESP32 de motores | Controla orugas (4 × BTS7960), riel (TB6600) y faros; lee baterías y finales de carrera |
| Brazo RoArm-M2-S | Brazo de 4 grados de libertad con su propio controlador |

La página manda el estado del mando al servidor 20 veces por segundo (HTTP con JSON). El servidor lo traduce a comandos para el ESP32 y el brazo, ambos por USB.

## Estructura del repositorio

```
recolector/
├── servidor.py            Servidor Flask: lazo de control, cámaras y API
├── motor.py               Comunicación serial con el ESP32 de motores
├── static/
│   └── index.html         Interfaz web
├── esp32/
│   └── control_motores_v2/
│       └── control_motores_v2.ino   Firmware del ESP32
├── sistema/
│   ├── recolector.service           Arranque automático (systemd)
│   └── 99-usb-cameras.rules         Nombres fijos de las cámaras (udev)
└── docs/                  Diagramas y logo
```

## Hardware

| Elemento | Modelo |
|---|---|
| Computadora principal | Raspberry Pi 4 |
| Microcontrolador | ESP32 Dev Module |
| Drivers de orugas | 4 × BTS7960 (dos por lado, en paralelo a la misma señal) |
| Motor y driver del riel | NEMA 23 con TB6600 |
| Brazo | Waveshare RoArm-M2-S |
| Cámaras | 3 cámaras USB, conectadas a un hub USB con fuente propia (JESWO A507) |
| Baterías | 2 × LiFePO₄ de 12.8 V (30 Ah para motores, 10 Ah para control) |

### Pines del ESP32

| Señal | GPIO |
|---|---|
| Oruga izquierda RPWM / LPWM / EN | 25 / 26 / 21 |
| Oruga derecha RPWM / LPWM / EN | 32 / 33 / 19 |
| Riel PUL / DIR | 22 / 23 |
| Faro delantero / trasero | 16 / 17 |
| Finales de carrera del riel (inicio / final) | 34 / 35 |
| Baterías (divisor de voltaje) | 36 / 39 |

## Instalación

### 1. Raspberry Pi

Instala las dependencias:

```bash
sudo apt update
sudo apt install python3-flask python3-serial python3-opencv
```

Copia el repositorio en la Raspberry Pi:

```bash
git clone https://github.com/agroboticsteam/recolector-de-nopales-semiautom-tico.git ~/recolector
```

### 2. Red Wi-Fi del robot

La Raspberry Pi genera su propia red. Cambia el nombre de la red, la contraseña y la interfaz (`wlan0` para el Wi-Fi interno, `wlan1` para un adaptador USB con antena):

```bash
sudo nmcli con add type wifi ifname wlan0 con-name Hotspot autoconnect yes ssid NOMBRE_DE_LA_RED \
  802-11-wireless.mode ap 802-11-wireless.band a 802-11-wireless.channel 36 \
  ipv4.method shared ipv4.addresses 192.168.50.1/24 \
  wifi-sec.key-mgmt wpa-psk wifi-sec.psk "CONTRASEÑA"
sudo nmcli con up Hotspot
```

### 3. Nombres fijos para las cámaras

Para que las cámaras no se intercambien al reiniciar, se les da un nombre según el puerto USB donde están conectadas. Averigua el puerto de cada una con:

```bash
for d in /dev/video*; do echo "$d: $(udevadm info -q path -n $d)"; done
```

Y crea `/etc/udev/rules.d/99-usb-cameras.rules` con una línea por cámara, cambiando el puerto (`KERNELS`) por el tuyo:

```
SUBSYSTEM=="video4linux", KERNELS=="1-1.2.1.4", ATTR{index}=="0", SYMLINK+="cam_generica1"
```

Aplica las reglas con `sudo udevadm control --reload && sudo udevadm trigger` y ajusta `CAMARAS` en `servidor.py`. Si cambias una cámara de puerto, hay que actualizar su regla.

### 4. ESP32

1. Abre `esp32/control_motores_v2/control_motores_v2.ino` en el Arduino IDE.
2. Instala la biblioteca **AccelStepper** (Mike McCauley) desde *Programa → Incluir biblioteca → Administrar bibliotecas*.
3. Selecciona la tarjeta **ESP32 Dev Module** y carga el programa. Si la carga falla, baja *Upload Speed* a 115200.

## Uso

Inicia el servidor:

```bash
cd ~/recolector
python3 servidor.py
```

Conecta el dispositivo electrónico a la red del robot, abre `http://192.168.50.1:8000` en el navegador y conecta el mando por Bluetooth al dispositivo. Al iniciar, el robot está en paro de emergencia: presiona **Start** para liberarlo.

### Arranque automático

Para que el servidor arranque solo al encender la Raspberry Pi, copia el servicio incluido (cambia el usuario y las rutas si no son `TunaPi`):

```bash
sudo cp sistema/recolector.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now recolector
```

Para ver sus mensajes: `sudo journalctl -u recolector -f`. Antes de correr el servidor a mano, detén el servicio con `sudo systemctl stop recolector`; si hay dos servidores abiertos, se pelean por las cámaras y los puertos seriales.

## Controles

El robot solo se mueve mientras se mantienen presionados **los dos gatillos (LT y RT)**.

| Botón | Función |
|---|---|
| LT + RT | Habilitan el movimiento (hombre muerto) |
| B | Paro de emergencia |
| Start | Libera el paro de emergencia |
| Y | Cambia entre Transporte y Recolección |

**Modo Transporte**

| Control | Función |
|---|---|
| Palanca izquierda, vertical | Avanzar o retroceder |
| Palanca derecha, horizontal | Girar |
| A | Encender o apagar los faros de la cámara visible |

**Modo Recolección**

| Control | Función |
|---|---|
| Palanca derecha, horizontal | Girar la base del brazo |
| Palanca izquierda, vertical | Hombro |
| Palanca izquierda, horizontal | Codo |
| LB / RB | Abrir y cerrar la pinza |
| Cruceta izquierda / derecha | Mover el brazo a lo largo del riel |
| Cruceta arriba / abajo | Corregir el contador de nopales (+1 / −1) |
| X | Regresar el brazo a su posición inicial |
| Select | Subir a la zona segura de corte |
| A | Encender o apagar la luz del brazo |

## Comandos seriales del ESP32

| Comando | Función |
|---|---|
| `M izq der` | Potencia de cada oruga (−255 a 255) |
| `V vel` | Velocidad del riel en pasos por segundo |
| `Z` | Define la posición actual del riel como cero |
| `P` | Consulta la posición del riel |
| `L del tras` | Brillo de los faros (0 a 255) |
| `S` | Detiene orugas y riel |
| `B` | Voltaje de las dos baterías |
| `F` | Estado de los finales de carrera |

`M` y `V` funcionan como señal de vida: si el ESP32 deja de recibirlos durante 400 ms, detiene los motores.

## Seguridad

1. **Hombre muerto:** sin los dos gatillos presionados, nada se mueve.
2. **Paro de emergencia:** queda guardado en el servidor y solo se libera con Start. El sistema arranca con el paro activo.
3. **Pérdida de conexión:** a los 0.5 s sin mensajes el robot se detiene; a los 2 s se activa el paro de emergencia.
4. **Vigilancia del ESP32:** si la Raspberry Pi deja de mandar órdenes, el ESP32 detiene los motores por su cuenta.
5. **Finales de carrera:** bloquean el riel solo hacia el extremo alcanzado; el ESP32 lo aplica por su cuenta.

El paro es por software y no sustituye un paro de emergencia físico.

## Solución de problemas

| Problema | Qué revisar |
|---|---|
| La página no carga | Que el dispositivo esté en la red del robot y el servidor corriendo |
| No se ve una cámara | `ls -l /dev/cam_*`; si falta el alias, revisa la regla udev de ese puerto |
| "Conecta el mando" | Presiona cualquier botón del mando para que el navegador lo detecte |
| No se carga el sketch | Detén el servidor si el ESP32 está en la Raspberry Pi; baja la velocidad de carga |
| Una cámara se ve negra o con `Corrupt JPEG data` | Que no haya dos servidores abiertos (`pgrep -af servidor.py`); prueba cada cámara por separado; baja `FPS_CAM` o la resolución |
| Los puertos del ESP32 y del brazo se intercambian | Usa las rutas de `/dev/serial/by-id/` en `servidor.py` |
| Los motores de un lado giran en sentidos opuestos | Intercambia M+ y M− en el driver del motor que gira al revés |

## Equipo

**AGROBOTICS** · Facultad de Ingeniería

- Metzy Nahomi Mata García
- Regina Martínez Soubierbielle
- Fernanda Espinosa Vázquez
- Sebastián Alejandro Hurtado Trejo
- Maximiliano Oviedo Santillán

Proyecto Integrador IMT, semestre 2026–2027/I. Universidad Autónoma de San Luis Potosí.
