
"""Detector de los límites y centro de la pista mediante visión artificial."""

import cv2
import numpy as np
import rclpy

from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float32, Bool


class DetectorPista(Node):

    def __init__(self):
        super().__init__("detector_pista")

        # Parámetros configurables
        self.declare_parameter("topico_camara", "/camera/image_raw")
        self.declare_parameter("umbral_blanco", 150)
        self.declare_parameter("roi_inicio", 0.55)
        self.declare_parameter("roi_fin", 0.80)
        self.declare_parameter("area_minima", 15.0)

        self.puente = CvBridge()

        # Publicadores
        self.pub_error = self.create_publisher(
            Float32, "/percepcion/error_lateral", 10
        )

        self.pub_ancho = self.create_publisher(
            Float32, "/percepcion/ancho_pista", 10
        )

        self.pub_detectada = self.create_publisher(
            Bool, "/percepcion/pista_detectada", 10
        )

        self.pub_imagen = self.create_publisher(
            Image, "/percepcion/pista_debug", 10
        )

        self.pub_mascara = self.create_publisher(
            Image, "/percepcion/mascara_pista", 10
        )


        # Publicadores de geometria de pista
        self.pub_desplazamiento = self.create_publisher(
            Float32, "/percepcion/desplazamiento_lateral", 10
        )

        self.pub_orientacion = self.create_publisher(
            Float32, "/percepcion/error_orientacion", 10
        )

        self.pub_geometria = self.create_publisher(
            Bool, "/percepcion/geometria_valida", 10
        )

        self.pub_ipm = self.create_publisher(
            Image, "/percepcion/pista_ipm", 10
        )

        # Parametros geometricos de la camara
        self.declare_parameter("altura_camara", 0.30)
        self.declare_parameter("inclinacion_camara", 25.0)
        self.declare_parameter("fov_horizontal", 90.0)
        self.declare_parameter("avance_camara", 0.09)
        self.declare_parameter("ancho_real_pista", 0.60)

        # Suscripción a la cámara frontal
        self.create_subscription(
            Image,
            self.get_parameter("topico_camara").value,
            self.procesar_imagen,
            10
        )

        self.get_logger().info("Detector de pista iniciado")


    def estimar_geometria(self, imagen, header):

        alto, ancho = imagen.shape[:2]

        altura = self.get_parameter("altura_camara").value

        theta = np.deg2rad(
            self.get_parameter("inclinacion_camara").value
        )

        fov = np.deg2rad(
            self.get_parameter("fov_horizontal").value
        )

        avance = self.get_parameter("avance_camara").value
        ancho_real = self.get_parameter("ancho_real_pista").value

        focal = (ancho / 2.0) / np.tan(fov / 2.0)

        cx = (ancho - 1) / 2.0
        cy = (alto - 1) / 2.0

        # Segmentar lineas blancas
        gris = cv2.cvtColor(imagen, cv2.COLOR_BGR2GRAY)

        _, mascara = cv2.threshold(
            gris,
            self.get_parameter("umbral_blanco").value,
            255,
            cv2.THRESH_BINARY
        )

        # Proyeccion inversa al plano del suelo
        v, u = np.where(mascara > 0)

        horizontal = (u - cx) / focal
        vertical = (v - cy) / focal

        denominador = (
            np.sin(theta)
            + vertical * np.cos(theta)
        )

        valido = denominador > 0.05

        horizontal = horizontal[valido]
        vertical = vertical[valido]
        denominador = denominador[valido]

        # X: distancia hacia delante del vehiculo
        # Y: distancia hacia la izquierda del vehiculo
        x = avance + altura * (
            np.cos(theta)
            - vertical * np.sin(theta)
        ) / denominador

        y = -altura * horizontal / denominador

        # Conservar puntos cercanos sobre la pista
        valido = (
            (x >= 0.25)
            & (x <= 0.95)
            & (np.abs(y) <= 0.90)
        )

        x = x[valido]
        y = y[valido]

        # Crear imagen cenital sintetica
        escala = 220.0
        ipm = np.zeros((280, 440, 3), dtype=np.uint8)

        px = np.rint(220 - y * escala).astype(int)
        py = np.rint(260 - x * escala).astype(int)

        valido = (
            (px >= 0) & (px < 440)
            & (py >= 0) & (py < 280)
        )

        ipm[py[valido], px[valido]] = (255, 255, 255)

        cv2.line(
            ipm, (220, 30), (220, 260),
            (255, 100, 0), 1
        )

        # Ajuste de rectas mediante RANSAC
        puntos = np.column_stack((x, y))
        rng = np.random.default_rng(42)

        def ajustar_recta(datos):

            if len(datos) < 25:
                return None, None

            mejor = None
            cantidad = 0

            for _ in range(60):

                indices = rng.choice(
                    len(datos), 2, replace=False
                )

                p1, p2 = datos[indices]

                dx = p2[0] - p1[0]

                if abs(dx) < 0.10:
                    continue

                a = (p2[1] - p1[1]) / dx
                b = p1[1] - a * p1[0]

                if abs(a) > 1.5:
                    continue

                distancia = np.abs(
                    datos[:, 1] - a * datos[:, 0] - b
                ) / np.sqrt(1 + a*a)

                seleccion = distancia < 0.022
                total = np.count_nonzero(seleccion)

                if total > cantidad:
                    cantidad = total
                    mejor = seleccion

            if mejor is None or cantidad < 25:
                return None, None

            elegidos = datos[mejor]

            if np.ptp(elegidos[:, 0]) < 0.15:
                return None, None

            a, b = np.polyfit(
                elegidos[:, 0],
                elegidos[:, 1],
                1
            )

            return (float(a), float(b)), mejor

        recta1, seleccion = ajustar_recta(puntos)

        geometria_valida = False

        if recta1 is not None:

            restantes = puntos[~seleccion]

            recta2, _ = ajustar_recta(restantes)

            if recta2 is not None:

                a1, b1 = recta1
                a2, b2 = recta2

                a = (a1 + a2) / 2.0
                b = (b1 + b2) / 2.0

                ancho_estimado = abs(
                    (a1 - a2) * 0.50 + b1 - b2
                ) / np.sqrt(1.0 + a*a)

                geometria_valida = (
                    abs(a1 - a2) < 0.35
                    and abs(ancho_estimado - ancho_real) < 0.15
                )

                if geometria_valida:

                    desplazamiento = b / np.sqrt(1.0 + a*a)

                    orientacion = -np.arctan(a)

                    self.pub_desplazamiento.publish(
                        Float32(data=float(desplazamiento))
                    )

                    self.pub_orientacion.publish(
                        Float32(data=float(orientacion))
                    )

                    for pendiente, intercepto, color in [
                        (a1, b1, (0, 255, 0)),
                        (a2, b2, (0, 255, 0)),
                        (a, b, (0, 255, 255))
                    ]:

                        inicio = (
                            int(220 - intercepto * escala),
                            260
                        )

                        fin = (
                            int(220 - (pendiente + intercepto) * escala),
                            int(260 - escala)
                        )

                        cv2.line(ipm, inicio, fin, color, 2)

                    cv2.putText(
                        ipm,
                        f"Lateral: {desplazamiento:.3f} m",
                        (8, 18),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.5, (0, 255, 0), 1
                    )

                    cv2.putText(
                        ipm,
                        f"Orientacion: {np.rad2deg(orientacion):.1f} deg",
                        (8, 38),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.5, (0, 255, 0), 1
                    )

                    cv2.putText(
                        ipm,
                        f"Ancho: {ancho_estimado:.3f} m",
                        (8, 58),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.5, (0, 255, 0), 1
                    )

        if not geometria_valida:

            cv2.putText(
                ipm, "GEOMETRIA NO VALIDA",
                (8, 18),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5, (0, 0, 255), 1
            )

        self.pub_geometria.publish(
            Bool(data=bool(geometria_valida))
        )

        salida = self.puente.cv2_to_imgmsg(
            ipm, encoding="bgr8"
        )

        salida.header = header
        self.pub_ipm.publish(salida)

    def procesar_imagen(self, msg):

        # 1. Conversión de imagen
        imagen = self.puente.imgmsg_to_cv2(
            msg, desired_encoding="bgr8"
        )

        alto, ancho = imagen.shape[:2]
        centro_imagen = ancho // 2
        debug = imagen.copy()

        self.estimar_geometria(imagen, msg.header)

        # 2. Región de interés
        y_inicio = int(
            alto * self.get_parameter("roi_inicio").value
        )
        y_fin = int(
            alto * self.get_parameter("roi_fin").value
        )

        roi = imagen[y_inicio:y_fin, :]

        # 3. Preprocesamiento
        gris = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
        gris = cv2.GaussianBlur(gris, (5, 5), 0)

        # 4. Segmentación de líneas blancas
        umbral = self.get_parameter("umbral_blanco").value

        _, mascara = cv2.threshold(
            gris, umbral, 255, cv2.THRESH_BINARY
        )

        kernel = np.ones((3, 3), np.uint8)

        mascara = cv2.morphologyEx(
            mascara, cv2.MORPH_CLOSE, kernel
        )

        # 5. Búsqueda de contornos
        contornos, _ = cv2.findContours(
            mascara,
            cv2.RETR_EXTERNAL,
            cv2.CHAIN_APPROX_SIMPLE
        )

        izquierda = []
        derecha = []

        area_minima = self.get_parameter("area_minima").value

        for contorno in contornos:

            area = cv2.contourArea(contorno)

            if area < area_minima:
                continue

            momentos = cv2.moments(contorno)

            if momentos["m00"] == 0:
                continue

            cx = int(momentos["m10"] / momentos["m00"])
            cy = int(momentos["m01"] / momentos["m00"])

            punto = (cx, cy + y_inicio, area)

            if cx < centro_imagen:
                izquierda.append(punto)
            else:
                derecha.append(punto)

        # Dibujar región de interés
        cv2.rectangle(
            debug,
            (0, y_inicio),
            (ancho - 1, y_fin),
            (255, 255, 0),
            1
        )

        # Centro de referencia de la imagen
        cv2.line(
            debug,
            (centro_imagen, y_inicio),
            (centro_imagen, alto - 1),
            (255, 0, 0),
            2
        )

        detectada = bool(izquierda and derecha)

        # 6. Cálculo del centro y error lateral
        if detectada:

            izq = max(izquierda, key=lambda p: p[2])
            der = max(derecha, key=lambda p: p[2])

            centro_pista = (izq[0] + der[0]) // 2
            y_centro = (izq[1] + der[1]) // 2

            ancho_pista = float(der[0] - izq[0])
            ancho_normalizado = ancho_pista / ancho

            self.pub_ancho.publish(
                Float32(data=ancho_normalizado)
            )

            error = float(centro_imagen - centro_pista)

            # Normalización entre -1 y 1
            error_normalizado = error / (ancho / 2.0)

            # Dibujar resultados
            cv2.circle(debug, izq[:2], 5, (0, 255, 0), -1)
            cv2.circle(debug, der[:2], 5, (0, 255, 0), -1)

            cv2.line(
                debug, izq[:2], der[:2], (0, 255, 255), 2
            )

            cv2.circle(
                debug,
                (centro_pista, y_centro),
                5,
                (0, 0, 255),
                -1
            )

            cv2.putText(
                debug,
                f"Error: {error:.1f} px",
                (10, 20),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                (0, 255, 0),
                1
            )

            cv2.putText(
                debug,
                f"Ancho: {ancho_pista:.1f} px",
                (10, 40),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                (0, 255, 0),
                1
                )

            self.pub_error.publish(
                Float32(data=error_normalizado)
            )

        else:

            cv2.putText(
                debug,
                "PISTA NO DETECTADA",
                (10, 20),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                (0, 0, 255),
                1
            )

        # 7. Publicación de resultados
        self.pub_detectada.publish(Bool(data=detectada))

        salida = self.puente.cv2_to_imgmsg(
            debug, encoding="bgr8"
        )
        salida.header = msg.header
        self.pub_imagen.publish(salida)

        mascara_completa = np.zeros(
            (alto, ancho), dtype=np.uint8
        )

        mascara_completa[y_inicio:y_fin, :] = mascara

        salida_mascara = self.puente.cv2_to_imgmsg(
            mascara_completa, encoding="mono8"
        )
        salida_mascara.header = msg.header
        self.pub_mascara.publish(salida_mascara)


def main():
    rclpy.init()
    nodo = DetectorPista()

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

