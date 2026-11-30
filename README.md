# Brazo Robótico 3-DOF + Garra (ROS 2 & ESP32)

![ROS 2](https://img.shields.io/badge/ROS_2-Humble_%7C_Jazzy-22314E?logo=ros&logoColor=white)
![PlatformIO](https://img.shields.io/badge/PlatformIO-ESP32-FF7F00?logo=platformio&logoColor=white)
![Python](https://img.shields.io/badge/Python-3.10+-3776AB?logo=python&logoColor=white)
![Build Status](https://img.shields.io/badge/build-passing-brightgreen)
![License](https://img.shields.io/badge/License-Apache_2.0-blue.svg)

Sistema de control para un brazo robótico de **3 grados de libertad (base, hombro, codo) y garra**, operado desde **ROS 2** y comunicado por puerto serial con una **ESP32** que genera las señales PWM para los servomotores.

---

## Vista del Robot y Video Demostrativo

<!-- Reemplaza la ruta o URL con una foto o GIF real del brazo robótico -->
![Foto o GIF del Brazo Robótico](docs/robot_preview.gif)

* **Video demostrativo:** [Ver demostración del brazo en funcionamiento](#) *(Reemplazar con el enlace al video de la demo)*

---

## Arquitectura del Proyecto

```text
ras_arm_project/
├── arduino/                        # Proyecto PlatformIO para la ESP32
│   ├── platformio.ini              # Configuración de placa (esp32dev) y librería ESP32Servo
│   └── src/main.cpp                # Firmware: parser serial ASCII y control PWM de servos
└── src/
    └── arm_control/                # Paquete ROS 2 (ament_python)
        ├── arm_control/
        │   ├── interactive_node.py     # Menú interactivo por consola (publica comandos)
        │   └── serial_bridge_node.py   # Puente ROS 2 -> Serial hacia la ESP32
        ├── launch/
        │   └── arm.launch.py           # Archivo launch de referencia
        ├── package.xml
        └── setup.py
```

### Tópicos de ROS 2 y Protocolo Serial

| Tópico ROS 2 | Tipo de Mensaje | Trama Serial (`115200` baud) | Descripción |
| :--- | :--- | :--- | :--- |
| `/joint_cmd` | `std_msgs/msg/Float32MultiArray` | `J <base> <hombro> <codo>\n` | Ángulos lógicos de las 3 articulaciones (`0°` a `180°`). |
| `/gripper_cmd` | `std_msgs/msg/String` | `G open\n` / `G close\n` | Abre (`90°`) o cierra (`0°`) la garra. |

---

## Requisitos de Hardware y Diagrama de Conexiones

### Componentes Necesarios

* **Microcontrolador:** ESP32 DevKit V1 (`esp32dev`).
* **Actuadores:** 4 servomotores estándar de `0°` a `180°` (`50 Hz`, pulso de `500–2400 µs`):
  * 3x servos para articulaciones (**Base**, **Hombro**, **Codo**).
  * 1x servo para el efector final (**Garra**).
* **Alimentación de potencia:** Fuente externa de **5V – 6V DC** (mínimo **2A – 3A** recomendados).
* **Comunicación:** Cable USB de datos entre el computador (host ROS 2) y la ESP32.

### Tabla de Pines (Pinout)

| Articulación / Línea | Pin en la ESP32 | Posición Inicial (Reposo) | Rango / Valores |
| :--- | :--- | :---: | :--- |
| **Base** (Señal PWM) | `GPIO 14` | `0°` | `0°` – `180°` |
| **Hombro** (Señal PWM) | `GPIO 12` | `0°` | `0°` – `180°` |
| **Codo** (Señal PWM) | `GPIO 13` | `90°` | `0°` – `180°` *(compensado por `ELBOW_COUPLING`)* |
| **Garra** (Señal PWM) | `GPIO 27` | `0°` (`close`) | `0°` (cerrada) / `90°` (abierta) |
| **Alimentación Servos (`VCC`)** | — | — | Positivo (`+5V/+6V`) de la fuente externa |
| **Tierra Común (`GND`)** | `GND` | — | **Unir `GND` de la ESP32 con `GND` de la fuente externa** |

### Diagrama de Cableado

```text
+-----------------------+              +----------------------------+
|   Fuente Externa      |              |         ESP32 DevKit       |
|     5V - 6V DC        |              |                            |
|                       |              |                   GPIO 14  |---> [PWM] Servo Base
|                   (+) |----+-------->| (No conectar a 3V3)        |
|                       |    |         |                   GPIO 12  |---> [PWM] Servo Hombro
|                   (-) |--+ |         |                            |
+-----------------------+  | |         |                   GPIO 13  |---> [PWM] Servo Codo
                           | |         |                            |
                           | |         |                   GPIO 27  |---> [PWM] Servo Garra
                           | |         |                            |
                           +-|-------->| GND (Tierra Común)         |
                           | |         +----------------------------+
                           | |                       ^
                           | +---> [VCC] (x4 Servos) | USB (115200 baud)
                           +-----> [GND] (x4 Servos) v
                                       +----------------------------+
                                       |     PC con ROS 2           |
                                       |     (/dev/ttyUSB0)         |
                                       +----------------------------+
```

> **Importante:** Si alimentas los servos con una fuente externa, es **obligatorio** puentear el `GND` de la fuente externa con un pin `GND` de la ESP32. Sin tierra común, los servos no tendrán referencia para leer la señal PWM y no se moverán.

---

## Requisitos de Software

* **Sistema Operativo:** Linux (Ubuntu 22.04 / 24.04 nativo, o cualquier distribución mediante **Distrobox / Docker**).
* **ROS 2:** Humble Hawksbill o Jazzy Jalisco (`rclpy`, `std_msgs`, `ros2launch`).
* **Herramienta de compilación ROS 2:** `colcon` (`python3-colcon-common-extensions`).
* **Comunicación Serial en Python:** `pyserial` (`python3-serial`).
* **Firmware ESP32:** [PlatformIO Core](https://docs.platformio.org/en/latest/core/installation/index.html) (`pio`) o la extensión PlatformIO IDE en VS Code.
  * *Librería gestionada automáticamente por PlatformIO:* `madhephaestus/ESP32Servo`.

---

## Instrucciones de Instalación Paso a Paso

### 1. Clonar el repositorio

```bash
git clone <URL_DEL_REPOSITORIO> ras_arm_project
cd ras_arm_project
```

### 2. Configurar permisos del puerto serial en Linux

Para acceder a `/dev/ttyUSB0` sin usar `sudo`, añade tu usuario al grupo correspondiente a tu distribución y reinicia tu sesión:

```bash
# En Ubuntu / Debian:
sudo usermod -aG dialout $USER

# En Arch Linux:
sudo usermod -aG uucp $USER
```

### 3. Instalar dependencias de ROS 2 y PlatformIO

#### Opción A: En Ubuntu 22.04 (Humble) / 24.04 (Jazzy)

```bash
sudo apt update
sudo apt install -y python3-serial python3-colcon-common-extensions python3-pipx
pipx install platformio
pipx ensurepath
```

#### Opción B: En Arch Linux u otras distribuciones (vía Distrobox)

```bash
# En el sistema anfitrión: instalar PlatformIO para flashear la ESP32
sudo pacman -S python-pipx
pipx install platformio

# Crear contenedor Distrobox con ROS 2 Jazzy conservando los grupos de acceso serial (uucp)
distrobox create \
  --name ros2-jazzy \
  --image docker.io/library/ros:jazzy \
  --additional-flags "--group-add keep-groups"

# Entrar al contenedor e instalar pyserial y colcon
distrobox enter ros2-jazzy
sudo apt update
sudo apt install -y python3-serial python3-colcon-common-extensions
```

---

## Cómo Compilar y Subir el Firmware a la ESP32

1. Conecta la ESP32 por USB al computador y verifica el puerto asignado:
   ```bash
   ls /dev/ttyUSB* /dev/ttyACM*
   ```

2. Desde la raíz del repositorio, compila el proyecto de PlatformIO ubicado en `arduino/`:
   ```bash
   pio run -d arduino
   ```

3. Flashea el firmware en la ESP32 (asegúrate de que `serial_bridge_node` no esté ocupando el puerto):
   ```bash
   pio run -d arduino -t upload
   ```

4. *(Opcional)* Abre el monitor serial para comprobar que la placa responde `READY` y acepta comandos manuales (`J 0 0 90`, `G open`, `G close`):
   ```bash
   pio device monitor -d arduino -b 115200
   ```

---

## Cómo Compilar y Ejecutar los Nodos de ROS 2

### 1. Compilar el workspace

Desde la raíz del repositorio (`ras_arm_project/`):

```bash
# Cargar el entorno de ROS 2 (usa .zsh en lugar de .bash si tu terminal es Zsh)
source /opt/ros/jazzy/setup.bash

# Compilar el paquete arm_control
colcon build --packages-select arm_control

# Cargar el workspace compilado
source install/setup.bash
```

### 2. Ejecutar los nodos

Debido a que `interactive_node` lee la entrada del usuario por teclado (`stdin`), se recomienda ejecutar cada nodo en su propia terminal:

#### Terminal 1 — Puente Serial (`serial_bridge_node`)

Conecta ROS 2 con la ESP32 (por defecto usa `/dev/ttyUSB0` a `115200` baudios):

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run arm_control serial_bridge_node --ros-args -p port:=/dev/ttyUSB0
```

#### Terminal 2 — Controlador Interactivo (`interactive_node`)

Abre el menú interactivo en consola para controlar cada articulación y la garra:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run arm_control interactive_node
```

Verás el siguiente menú interactivo:

```text
=== Control del Brazo Robótico ===
  articulaciones: [0 0 90]   garra: cerrada
  [1] mover base
  [2] mover hombro
  [3] mover codo
  [4] posición inicial (reposo)
  [5] abrir garra
  [6] cerrar garra
  [q] salir
>
```

### 3. Publicar comandos directamente por tópicos (Alternativa sin menú)

Con `serial_bridge_node` en ejecución, también puedes enviar comandos desde cualquier otro nodo o desde la terminal:

```bash
# Mover base a 45°, hombro a 30° y codo a 90°
ros2 topic pub --once /joint_cmd std_msgs/msg/Float32MultiArray "{data: [45.0, 30.0, 90.0]}"

# Abrir la garra
ros2 topic pub --once /gripper_cmd std_msgs/msg/String "{data: 'open'}"

# Cerrar la garra
ros2 topic pub --once /gripper_cmd std_msgs/msg/String "{data: 'close'}"
```
