# OdomSerialPublisher (ROS 2 Humble)

Este repositorio contiene el desarrollo del nodo de odometría `OdomSerialPublisher` para ROS 2 Humble, creado como parte de un Trabajo de Fin de Grado (TFG) sobre navegación de vehículos autónomos.

## Descripción
El script `odom.py` es un nodo desarrollado íntegramente en Python encargado de procesar los datos de bajo nivel provenientes del hardware del robot y calcular su odometría. 

Implementa un modelo cinemático de Ackermann para un vehículo autónomo. Lee la velocidad lineal y el ángulo de dirección desde un microcontrolador (Teensy 3.2) a través del puerto serie, calcula la integración temporal para obtener la posición $(x, y)$ y la orientación $(\theta)$, y publica el mensaje estándar de navegación.

## Hardware Soportado
* **Microcontrolador:** Teensy 3.2 (o compatible basado en Arduino).
* **Comunicación:** Puerto Serie (`/dev/ttyUSB1` por defecto) a 115200 baudios.
* **Trama esperada:** `VelocidadLineal,Direccion\n` (Ej: `1.25,0.15\n`).

## Tópicos de ROS 2
* **Publica:** `/odom` (`nav_msgs/Odometry`) - Contiene la posición (con conversión de ángulos de Euler a cuaterniones) y la velocidad (Twist) del robot.

## Dependencias
Para ejecutar este nodo, asegúrate de tener instaladas las siguientes librerías de Python en tu entorno de ROS 2:
```bash
pip install pyserial numpy
