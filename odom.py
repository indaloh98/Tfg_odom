#!/usr/bin/python3

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Pose, PoseWithCovariance, Twist, TwistWithCovariance
from std_msgs.msg import Header
import serial
import numpy as np
import math  

def quaternion_from_euler(roll, pitch, yaw):
    """
    Convierte ángulos de Euler (roll, pitch, yaw) en cuaterniones.
    """
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    
    q = [0] * 4
    q[0] = cy * cp * cr + sy * sp * sr  # w
    q[1] = cy * cp * sr - sy * sp * cr  # x
    q[2] = sy * cp * sr + cy * sp * cr  # y
    q[3] = sy * cp * cr - cy * sp * sr  # z

    return q

class OdomSerialPublisher(Node):
    def __init__(self):
        super().__init__('odom_serial_publisher')

        # Inicializa el puerto serie
        self.port = '/dev/ttyUSB1'
        self.baudrate = 19200

        try:
            self.serial_port = serial.Serial(self.port, self.baudrate, timeout=1)
            self.serial_port.close()
            self.serial_port.open()
            self.get_logger().info(f'Conectado al puerto serie {self.port}')
        except serial.SerialException as e:
            self.get_logger().error(f'Error al abrir el puerto serie: {str(e)}')
            return

        # Parámetros del modelo cinemático
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.L = 0.2085  # Distancia entre ejes en metros
        self.dt = 0.05  # Intervalo de tiempo en segundos

        # Publicador de odometría
        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.timer = self.create_timer(self.dt, self.update_odometry)

    def update_odometry(self):
        try:
            # Leer datos desde el puerto serie
            sArduino = self.serial_port.readline().decode('utf-8').strip()
            data = np.fromstring(sArduino, sep=',')
            
            #if len(data) != 2:
             #   self.get_logger().warn("Datos inválidos recibidos")
              #  return

            v = data[0]  # Velocidad lineal (m/s)
            delta = -data[1]  # Ángulo de dirección (radianes)

            # Modelo de movimiento Ackermann
            x_punto = v * math.cos(self.theta)
            y_punto = v * math.sin(self.theta)
            theta_punto = (v / self.L) * math.tan(delta)

            # Integración numérica (método de Euler)
            self.x += x_punto * self.dt
            self.y += y_punto * self.dt
            self.theta += theta_punto * self.dt

            # Convertir theta a cuaternión
            quaternion = quaternion_from_euler(0, 0, self.theta)

            # Construcción del mensaje de odometría
            msg = Odometry()

            # Encabezado
            msg.header = Header()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'odom'
            msg.child_frame_id = 'laser'

            # Posición
            msg.pose.pose.position.x = self.x
            msg.pose.pose.position.y = self.y
            msg.pose.pose.position.z = 0.0

            # Orientación (cuaternión)
            msg.pose.pose.orientation.w = quaternion[0]
            msg.pose.pose.orientation.x = quaternion[1]
            msg.pose.pose.orientation.y = quaternion[2]
            msg.pose.pose.orientation.z = quaternion[3]

            # Covarianza de la pose
            #msg.pose.covariance = [0.1] * 36  # Covarianza arbitraria

            # Velocidad lineal y angular
            msg.twist.twist.linear.x = v
            msg.twist.twist.linear.y = 0.0
            msg.twist.twist.linear.z = 0.0

            msg.twist.twist.angular.x = 0.0
            msg.twist.twist.angular.y = 0.0
            msg.twist.twist.angular.z = theta_punto

            # Covarianza de la velocidad
            #msg.twist.covariance = [0.1] * 36  # Covarianza arbitraria

            # Publicar el mensaje
            self.odom_pub.publish(msg)
            self.get_logger().info(f'Publicado Odom: x={self.x:.2f}, y={self.y:.2f}, theta={self.theta:.2f}')

        except Exception as e:
            self.get_logger().error(f'Error al leer datos del puerto serie: {str(e)}')

def main(args=None):
    rclpy.init(args=args)
    node = OdomSerialPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

