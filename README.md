# ESP32 Luz Automática

Un ESP32 mide la luz ambiente con un LDR, ajusta el brillo de un LED por PWM y se comunica por MQTT (EMQX). Un panel web alojado en GitHub Pages muestra los lux en tiempo real y permite controlar todo. Un sensor ToF permite encender/apagar y ajustar el brillo con la mano.

## Características

- Lectura de luz en **lux** (con calibración desde la página).
- El LED se enciende y apaga según un **umbral de oscuridad** ajustable, con **histéresis** ajustable.
- El brillo PWM depende de la luz actual: cuanto más oscuro, más brillo.
- **Sensor ToF (VL53L0X):**
  - Pasar la mano rápidamente: enciende/apaga el LED (pasa a modo manual).
  - Mantener la mano más de 0,5 s: el brillo sube y baja de forma cíclica hasta que retiras la mano. El valor queda guardado para ese nivel de luz y se conserva tras reiniciar.
- Panel web: lux actuales, estado del LED, botón de on/off, modo automático, umbral, histéresis, calibración y reinicio de la curva aprendida.

## Conexiones

| Componente | Conexión |
|---|---|
| LED | GPIO 13 → LED → resistencia de 220 Ω → GND |
| LDR | 3,3 V → LDR → GPIO 34 → resistencia de 10 kΩ → GND |
| VL53L0X | SDA → GPIO 21, SCL → GPIO 22, VIN → 3,3 V, GND → GND |

> **Nota:** si la luz del LED llega al LDR, se crea un bucle de realimentación. Apunta el LDR lejos del LED o protégelo con un pequeño tubo o cartón.

## Estructura del proyecto

```
esp32_light/
├── platformio.ini
├── .gitignore
├── include/
│   ├── secrets.h            # tus credenciales (NO se sube a git)
│   └── secrets.h.example    # plantilla
├── src/
│   └── main.cpp             # firmware
└── index.html               # panel web (GitHub Pages)
```

## Instalación del firmware (PlatformIO)

1. Copia `include/secrets.h.example` a `include/secrets.h` y completa:
   ```c
   #define WIFI_SSID   "tu_wifi"
   #define WIFI_PASS   "tu_clave"
   #define MQTT_HOST   "xxxxxxxx.emqxsl.com"
   #define MQTT_PORT   8883
   #define MQTT_USER   "esp32"
   #define MQTT_PASSWD "tu_password"
   ```
2. Compila y sube:
   ```bash
   pio run -t upload
   pio device monitor
   ```

`platformio.ini` usa la plataforma **pioarduino** (core Arduino 3.x), necesaria para la función `ledcAttach`. Las librerías se descargan solas.

## Configuración de EMQX

- Crea un usuario y limita sus permisos (Autorización) al tema `esp32light/#`.
- El ESP32 se conecta por **TLS en el puerto 8883**.
- La página web se conecta por **WebSocket seguro en el puerto 8084** (`wss://HOST:8084/mqtt`).

## Panel web (GitHub Pages)

1. Sube el repositorio a GitHub.
2. Ve a **Settings → Pages**, elige la rama `main` y la carpeta `/ (root)`.
3. Abre `https://<usuario>.github.io/<repositorio>/`.
4. Ingresa host, usuario y contraseña de EMQX. Se guardan solo en tu navegador (localStorage), no en el repositorio.

## Calibración de lux

1. Mide la luz real con una app de luxómetro del celular o con un luxómetro.
2. Escribe ese valor en el campo **Calibrar** del panel y pulsa el botón.
3. El valor se guarda en la memoria del ESP32.

## Protocolo MQTT

**Estado** (el ESP32 publica cada 500 ms en `esp32light/state`):

```json
{"lux": 42.5, "on": true, "auto": true, "bri": 80, "thr": 50, "hyst": 20, "dist": 9999}
```

**Comandos** (se publican en `esp32light/cmd`):

| Comando | Efecto |
|---|---|
| `{"power": true}` / `{"power": false}` | Enciende o apaga el LED (modo manual) |
| `{"auto": true}` | Vuelve al modo automático |
| `{"thr": 50}` | Umbral de oscuridad en lux |
| `{"hyst": 20}` | Banda de histéresis en % del umbral |
| `{"cal": 120}` | Calibra con la luz real (lux) |
| `{"resetCurve": 1}` | Restablece la curva de brillo aprendida |

## Cómo funciona la histéresis

- El LED se **enciende** cuando los lux bajan de `umbral × (1 − hist/200)`.
- El LED se **apaga** cuando los lux superan `umbral × (1 + hist/200)`.

Esto evita parpadeos cuando la luz está cerca del umbral.

## Seguridad

- No subas `include/secrets.h` al repositorio (ya está en `.gitignore`).
- Usa en EMQX un usuario con permisos limitados, porque las credenciales de la página web son visibles desde el navegador.
- El firmware usa `setInsecure()`, que no valida el certificado del servidor. Para producción, carga el certificado CA de EMQX.
