
"""Detector de obstáculos rojos mediante segmentación HSV."""

import math
import cv2
import numpy as np
import rclpy

from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Float32


class DetectorObstaculo(Node):

    def __init__(self):
        super().__init__("detector_obstaculo")

        # Parámetros configurables
        self.declare_parameter("topico_camara", "/camera/image_raw")

        self.declare_parameter("rojo1_min", [0, 100, 50])
        self.declare_parameter("rojo1_max", [10, 255, 255])

        self.declare_parameter("rojo2_min", [170, 100, 50])
        self.declare_parameter("rojo2_max", [179, 255, 255])

        self.declare_parameter("area_minima", 20.0)


        self.declare_parameter("altura_camara", 0.30)
        self.declare_parameter("inclinacion_camara", 0.4363)
        self.declare_parameter("fov_horizontal", 1.5708)
        self.declare_parameter("avance_camara", 0.09)

        self.puente = CvBridge()

        # Publicadores
        self.pub_detectado = self.create_publisher(
            Bool, "/percepcion/obstaculo_detectado", 10
        )

        self.pub_area = self.create_publisher(
            Float32, "/percepcion/obstaculo_area", 10
        )

        self.pub_posicion = self.create_publisher(
            Float32, "/percepcion/obstaculo_posicion", 10
        )

        self.pub_base = self.create_publisher(
            Float32, "/percepcion/obstaculo_base", 10
        )

        self.pub_debug = self.create_publisher(
            Image, "/percepcion/obstaculo_debug", 10
        )

        self.pub_mascara = self.create_publisher(
            Image, "/percepcion/mascara_obstaculo", 10
        )


        self.pub_distancia = self.create_publisher(
            Float32, "/percepcion/obstaculo_distancia", 10
        )

        self.pub_lateral = self.create_publisher(
            Float32, "/percepcion/obstaculo_lateral", 10
        )

        self.pub_geometria = self.create_publisher(
            Bool, "/percepcion/obstaculo_geometria_valida", 10
        )

        # Suscripción a la cámara frontal
        self.create_subscription(
            Image,
            self.get_parameter("topico_camara").value,
            self.procesar_imagen,
            10
        )

        self.get_logger().info(
            "Detector de obstaculos V2.1 iniciado"
        )


    def proyectar_suelo(self, u, v, ancho, alto):

        altura = self.get_parameter(
            "altura_camara"
        ).value

        pitch = self.get_parameter(
            "inclinacion_camara"
        ).value

        fov = self.get_parameter(
            "fov_horizontal"
        ).value

        avance = self.get_parameter(
            "avance_camara"
        ).value

        fx = ancho / (2.0 * math.tan(fov / 2.0))
        fy = fx

        xn = (u - ancho / 2.0) / fx
        yn = (v - alto / 2.0) / fy

        denominador = (
            math.sin(pitch)
            + yn * math.cos(pitch)
        )

        if denominador <= 0.02:
            return 0.0, 0.0, False

        escala = altura / denominador

        distancia = avance + escala * (
            math.cos(pitch)
            - yn * math.sin(pitch)
        )

        lateral = escala * xn

        valida = (
            math.isfinite(distancia)
            and math.isfinite(lateral)
            and 0.0 < distancia <= 4.0
        )

        return (
            float(distancia),
            float(lateral),
            bool(valida)
        )

    def procesar_imagen(self, msg):

        # 1. Conversión de imagen
        imagen = self.puente.imgmsg_to_cv2(
            msg, desired_encoding="bgr8"
        )

        alto, ancho = imagen.shape[:2]
        debug = imagen.copy()

        # 2. Conversión al espacio HSV
        hsv = cv2.cvtColor(imagen, cv2.COLOR_BGR2HSV)

        rojo1_min = np.array(
            self.get_parameter("rojo1_min").value,
            dtype=np.uint8
        )

        rojo1_max = np.array(
            self.get_parameter("rojo1_max").value,
            dtype=np.uint8
        )

        rojo2_min = np.array(
            self.get_parameter("rojo2_min").value,
            dtype=np.uint8
        )

        rojo2_max = np.array(
            self.get_parameter("rojo2_max").value,
            dtype=np.uint8
        )

        # 3. Segmentación del color rojo
        mascara1 = cv2.inRange(
            hsv, rojo1_min, rojo1_max
        )

        mascara2 = cv2.inRange(
            hsv, rojo2_min, rojo2_max
        )

        mascara = cv2.bitwise_or(mascara1, mascara2)

        # 4. Operaciones morfológicas
        kernel = np.ones((3, 3), np.uint8)

        mascara = cv2.morphologyEx(
            mascara, cv2.MORPH_OPEN, kernel
        )

        mascara = cv2.morphologyEx(
            mascara, cv2.MORPH_CLOSE, kernel
        )

        # 5. Detección de contornos
        contornos, _ = cv2.findContours(
            mascara,
            cv2.RETR_EXTERNAL,
            cv2.CHAIN_APPROX_SIMPLE
        )

        area_minima = self.get_parameter(
            "area_minima"
        ).value

        candidatos = [
            c for c in contornos
            if cv2.contourArea(c) >= area_minima
        ]

        detectado = bool(candidatos)

        area = 0.0
        posicion = 0.0
        base = 0.0

        distancia = 0.0
        lateral = 0.0
        geometria_valida = False


        # 6. Caracterización del obstáculo
        if detectado:

            contorno = max(
                candidatos, key=cv2.contourArea
            )

            area = float(cv2.contourArea(contorno))

            x, y, w, h = cv2.boundingRect(contorno)

            cx = x + w // 2
            cy = y + h // 2

            # Posición horizontal normalizada
            posicion = float(
                (cx - ancho / 2.0) / (ancho / 2.0)
            )

            # Posición vertical de la base
            base = float((y + h - 1) / alto)


            # Estimacion estable de la base
            # mediante pixeles de la mascara

            mascara_objeto = np.zeros_like(mascara)

            cv2.drawContours(
                mascara_objeto,
                [contorno],
                -1,
                255,
                thickness=cv2.FILLED
            )

            mascara_objeto = cv2.bitwise_and(
                mascara_objeto, mascara
            )

            v_base = y + h - 1

            grosor = max(
                3, int(h * 0.08)
            )

            fila_inicio = max(
                y, v_base - grosor + 1
            )

            franja = mascara_objeto[
                fila_inicio:v_base + 1,
                x:x + w
            ]

            filas, columnas = np.nonzero(franja)

            if columnas.size > 0:
                u_base = float(
                    x + np.median(columnas)
                )
            else:
                u_base = float(cx)

            distancia, lateral, geometria_valida = (
                self.proyectar_suelo(
                    u_base, v_base, ancho, alto
                )
            )

            # Rechazar obstaculos recortados por la imagen
            if (
                x <= 1
                or x + w >= ancho - 1
                or y + h >= alto - 1
            ):
                geometria_valida = False

            if geometria_valida:

                cv2.circle(
                    debug,
                    (int(u_base), v_base),
                    4,
                    (255, 255, 0),
                    -1
                )

                cv2.putText(
                    debug,
                    f"X: {distancia:.3f} m",
                    (10, 80),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.45,
                    (255, 255, 0),
                    1
                )

                cv2.putText(
                    debug,
                    f"Y: {lateral:.3f} m",
                    (10, 100),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.45,
                    (255, 255, 0),
                    1
                )

            # Dibujar rectángulo y centro
            cv2.rectangle(
                debug,
                (x, y),
                (x + w - 1, y + h - 1),
                (0, 255, 0),
                2
            )

            cv2.circle(
                debug, (cx, cy), 3,
                (0, 255, 255), -1
            )

            cv2.putText(
                debug,
                "OBSTACULO DETECTADO",
                (10, 20),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.45,
                (0, 255, 0),
                1
            )

            cv2.putText(
                debug,
                f"Area: {area:.1f} px2",
                (10, 40),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.45,
                (0, 255, 0),
                1
            )

            cv2.putText(
                debug,
                f"Base: {base:.2f}",
                (10, 60),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.45,
                (0, 255, 0),
                1
            )

        else:

            cv2.putText(
                debug,
                "SIN OBSTACULO",
                (10, 20),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.45,
                (255, 255, 255),
                1
            )


        self.pub_distancia.publish(
            Float32(data=float(distancia))
        )

        self.pub_lateral.publish(
            Float32(data=float(lateral))
        )

        self.pub_geometria.publish(
            Bool(data=bool(geometria_valida))
        )

        # 7. Publicación de resultados
        self.pub_detectado.publish(
            Bool(data=detectado)
        )

        self.pub_area.publish(
            Float32(data=area)
        )

        self.pub_posicion.publish(
            Float32(data=posicion)
        )

        self.pub_base.publish(
            Float32(data=base)
        )

        salida = self.puente.cv2_to_imgmsg(
            debug, encoding="bgr8"
        )

        salida.header = msg.header
        self.pub_debug.publish(salida)

        salida_mascara = self.puente.cv2_to_imgmsg(
            mascara, encoding="mono8"
        )

        salida_mascara.header = msg.header
        self.pub_mascara.publish(salida_mascara)


def main():
    rclpy.init()
    nodo = DetectorObstaculo()

    try:
        rclpy.spin(nodo)

    except KeyboardInterrupt:
        pass

    finally:
        nodo.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
