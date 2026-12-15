"""Estimacion experimental de movimiento mediante vision monocular."""

import math
import cv2
import numpy as np
import rclpy

from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float32, Bool


class OdometriaVisual(Node):

    def __init__(self):
        super().__init__("odometria_visual")

        self.puente = CvBridge()

        self.gris_anterior = None
        self.puntos_anteriores = None

        self.avance_total = 0.0

        self.contador_frames = 0
        self.intervalo_frames = 10


        self.pub_avance = self.create_publisher(
            Float32, "/percepcion/avance_visual", 10
        )

        self.pub_valida = self.create_publisher(
            Bool, "/percepcion/movimiento_visual_valido", 10
        )

        self.pub_debug = self.create_publisher(
            Image, "/percepcion/flujo_optico_debug", 10
        )

        self.create_subscription(
            Image,
            "/camera/image_raw",
            self.procesar,
            10
        )

        self.get_logger().info(
            "Odometria visual V2 - Keyframes iniciada"
        )

    def proyectar(self, puntos, ancho, alto):

        puntos = puntos.reshape(-1, 2)

        fx = ancho / 2.0

        xn = (puntos[:, 0] - ancho / 2.0) / fx
        yn = (puntos[:, 1] - alto / 2.0) / fx

        pitch = 0.4363

        denominador = (
            math.sin(pitch)
            + yn * math.cos(pitch)
        )

        escala = 0.30 / np.maximum(
            denominador, 0.001
        )

        x = 0.09 + escala * (
            math.cos(pitch)
            - yn * math.sin(pitch)
        )

        y = escala * xn

        validos = (
            (denominador > 0.02)
            & (x > 0.20)
            & (x < 2.50)
        )

        return np.column_stack((x, y)), validos

    def detectar_puntos(self, imagen, gris):

        alto, ancho = gris.shape

        mascara = np.zeros_like(gris)

        mascara[int(alto * 0.35):, :] = 255

        hsv = cv2.cvtColor(
            imagen, cv2.COLOR_BGR2HSV
        )

        rojo1 = cv2.inRange(
            hsv, (0, 100, 50), (10, 255, 255)
        )

        rojo2 = cv2.inRange(
            hsv, (170, 100, 50), (179, 255, 255)
        )

        rojo = cv2.bitwise_or(rojo1, rojo2)

        rojo = cv2.dilate(
            rojo, np.ones((11, 11), np.uint8)
        )

        mascara[rojo > 0] = 0

        # Conservar referencias proximas a lineas blancas
        blanco = cv2.inRange(
            hsv, (0, 0, 150), (179, 60, 255)
        )

        blanco = cv2.dilate(
            blanco, np.ones((5, 5), np.uint8)
        )

        mascara = cv2.bitwise_and(mascara, blanco)

        return cv2.goodFeaturesToTrack(
            gris,
            maxCorners=150,
            qualityLevel=0.005,
            minDistance=5,
            mask=mascara,
            blockSize=5
        )

    def procesar(self, msg):

        imagen = self.puente.imgmsg_to_cv2(
            msg, desired_encoding="bgr8"
        )

        gris = cv2.cvtColor(
            imagen, cv2.COLOR_BGR2GRAY
        )

        alto, ancho = gris.shape


        self.contador_frames += 1

        if self.contador_frames < self.intervalo_frames:
            return

        self.contador_frames = 0

        debug = imagen.copy()

        valido = False
        avance = 0.0
        cantidad = 0

        if (
            self.gris_anterior is not None
            and self.puntos_anteriores is not None
            and len(self.puntos_anteriores) >= 8
        ):

            nuevos, estado, error = (
                cv2.calcOpticalFlowPyrLK(
                    self.gris_anterior,
                    gris,
                    self.puntos_anteriores,
                    None,
                    winSize=(21, 21),
                    maxLevel=3
                )
            )

            if nuevos is not None and estado is not None:

                regreso, estado_regreso, _ = (
                    cv2.calcOpticalFlowPyrLK(
                        gris,
                        self.gris_anterior,
                        nuevos,
                        None,
                        winSize=(21, 21),
                        maxLevel=3
                    )
                )

                if regreso is not None:

                    consistencia = np.linalg.norm(
                        self.puntos_anteriores.reshape(-1, 2)
                        - regreso.reshape(-1, 2),
                        axis=1
                    )

                    seleccion = (
                        (estado.ravel() == 1)
                        & (estado_regreso.ravel() == 1)
                        & (consistencia < 1.0)
                    )

                    anteriores = (
                        self.puntos_anteriores[seleccion]
                    )

                    actuales = nuevos[seleccion]

                    suelo1, validos1 = self.proyectar(
                        anteriores, ancho, alto
                    )

                    suelo2, validos2 = self.proyectar(
                        actuales, ancho, alto
                    )

                    seleccion_suelo = validos1 & validos2

                    suelo1 = suelo1[seleccion_suelo]
                    suelo2 = suelo2[seleccion_suelo]

                    cantidad = len(suelo1)

                    if cantidad >= 8:

                        matriz, inliers = (
                            cv2.estimateAffinePartial2D(
                                suelo1,
                                suelo2,
                                method=cv2.RANSAC,
                                ransacReprojThreshold=0.025
                            )
                        )

                        if matriz is not None and inliers is not None:

                            rotacion = matriz[:, :2]
                            traslacion = matriz[:, 2]

                            escala = np.linalg.norm(
                                rotacion[:, 0]
                            )

                            proporcion = float(
                                np.mean(inliers)
                            )

                            if (
                                0.97 <= escala <= 1.03
                                and proporcion >= 0.70
                            ):

                                rotacion = rotacion / escala

                                movimiento = (
                                    -rotacion.T @ traslacion
                                )

                                avance = float(movimiento[0])

                                if abs(avance) <= 0.12:

                                    self.avance_total += avance
                                    valido = True

                    for p1, p2 in zip(
                        anteriores, actuales
                    ):

                        a = tuple(
                            p1.ravel().astype(int)
                        )

                        b = tuple(
                            p2.ravel().astype(int)
                        )

                        cv2.line(
                            debug, a, b, (0, 255, 255), 1
                        )

                        cv2.circle(
                            debug, b, 2, (0, 255, 0), -1
                        )

        self.gris_anterior = gris.copy()

        self.puntos_anteriores = self.detectar_puntos(
            imagen, gris
        )

        self.pub_avance.publish(
            Float32(data=float(self.avance_total))
        )

        self.pub_valida.publish(
            Bool(data=bool(valido))
        )

        textos = [
            f"Puntos: {cantidad}",
            f"Avance: {self.avance_total:.3f} m",
            f"Valido: {valido}"
        ]

        for i, texto in enumerate(textos):

            cv2.putText(
                debug,
                texto,
                (10, 20 + i * 20),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.45,
                (0, 255, 0),
                1
            )

        salida = self.puente.cv2_to_imgmsg(
            debug, encoding="bgr8"
        )

        salida.header = msg.header

        self.pub_debug.publish(salida)


def main():

    rclpy.init()
    nodo = OdometriaVisual()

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

