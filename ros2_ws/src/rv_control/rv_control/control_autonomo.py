"""Control autonomo basado exclusivamente en percepcion visual."""

import time
import rclpy

from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, Float32


class ControlAutonomo(Node):

    def __init__(self):
        super().__init__("control_autonomo")

        # Parametros de seguimiento
        self.declare_parameter("velocidad_lineal", 0.10)
        self.declare_parameter("kp", 2.0)
        self.declare_parameter("angular_maxima", 0.8)
        self.declare_parameter("frecuencia_control", 20.0)
        self.declare_parameter("area_alerta", 400.0)
        self.declare_parameter("base_alerta", 0.48)
        self.declare_parameter("timeout_visual", 0.5)

        # Parametros de evasion
        self.declare_parameter("ancho_real_pista", 0.60)
        self.declare_parameter("desplazamiento_lateral", 0.17)
        self.declare_parameter("velocidad_evasion", 0.06)
        self.declare_parameter("tolerancia_lateral", 0.04)
        self.declare_parameter("base_seguridad", 0.65)

        # Parametros del rebase
        self.declare_parameter("velocidad_rebase", 0.05)
        self.declare_parameter("separacion_minima", 0.15)
        self.declare_parameter("limite_lateral", 0.20)
        self.declare_parameter("distancia_critica", 0.35)



        # Control geometrico
        self.declare_parameter("kp_lateral", 4.0)
        self.declare_parameter("kp_orientacion", 1.8)
        self.declare_parameter("tolerancia_metros", 0.025)
        self.declare_parameter("tolerancia_angular", 0.10)

        self.desplazamiento = 0.0
        self.orientacion = 0.0
        self.geometria_valida = False

        # Variables de percepcion
        self.error = 0.0
        self.ancho_pista = 0.0
        self.pista_detectada = False
        self.obstaculo_detectado = False
        self.area_obstaculo = 0.0
        self.base_obstaculo = 0.0
        self.posicion_obstaculo = 0.0

        self.obstaculo_geometria_valida = False
        self.obstaculo_distancia = 0.0
        self.obstaculo_lateral = 0.0


        self.tiempos = {}
        self.estado = None
        self.fase = "SEGUIMIENTO"
        self.lado = 1.0
        self.rebase_seguro_desde = None

        self.pub_velocidad = self.create_publisher(
            Twist, "/cmd_vel", 10
        )

        suscripciones = [

            (Bool, "obstaculo_geometria_valida",
             "obstaculo_geometria_valida", "obs_geometria"),

            (Float32, "obstaculo_distancia",
             "obstaculo_distancia", "obs_distancia"),

            (Float32, "obstaculo_lateral",
             "obstaculo_lateral", "obs_lateral"),

            (Float32, "desplazamiento_lateral",
             "desplazamiento", "desplazamiento"),

            (Float32, "error_orientacion",
             "orientacion", "orientacion"),

            (Bool, "geometria_valida",
             "geometria_valida", "geometria"),

            (Float32, "error_lateral", "error", "error"),
            (Float32, "ancho_pista", "ancho_pista", "ancho"),
            (Bool, "pista_detectada", "pista_detectada", "pista"),
            (Bool, "obstaculo_detectado", "obstaculo_detectado", "obstaculo"),
            (Float32, "obstaculo_area", "area_obstaculo", "area"),
            (Float32, "obstaculo_base", "base_obstaculo", "base"),
            (Float32, "obstaculo_posicion", "posicion_obstaculo", "posicion")
        ]

        for tipo, topico, atributo, clave in suscripciones:
            self.create_subscription(
                tipo,
                "/percepcion/" + topico,
                self.crear_callback(atributo, clave),
                10
            )

        frecuencia = self.param("frecuencia_control")

        self.create_timer(
            1.0 / frecuencia, self.controlar
        )

        self.get_logger().info(
            "Control autonomo V4.3 iniciado"
        )

    def param(self, nombre):
        return self.get_parameter(nombre).value

    def crear_callback(self, atributo, clave):

        def callback(msg):
            setattr(self, atributo, msg.data)
            self.tiempos[clave] = time.monotonic()

        return callback

    def cambiar_estado(self, estado):

        if estado != self.estado:
            self.estado = estado
            self.get_logger().info(
                f"ESTADO: {estado}"
            )

    def detener(self):
        self.rebase_seguro_desde = None
        self.pub_velocidad.publish(Twist())

    def mover(self, velocidad, referencia):

        error_control = self.error - referencia

        angular = self.param("kp") * error_control

        limite = self.param("angular_maxima")

        angular = max(
            -limite,
            min(limite, angular)
        )

        velocidad *= max(
            0.4, 1.0 - abs(error_control)
        )

        comando = Twist()
        comando.linear.x = float(velocidad)
        comando.angular.z = float(angular)

        self.pub_velocidad.publish(comando)

    def referencia_lateral(self):

        desplazamiento = self.param(
            "desplazamiento_lateral"
        )

        ancho_real = self.param(
            "ancho_real_pista"
        )

        return (
            self.lado
            * 2.0
            * desplazamiento
            / ancho_real
            * self.ancho_pista
        )



    def mover_geometria(self, velocidad, objetivo):

        error_lateral = self.desplazamiento - objetivo

        # Orientacion deseada limitada a 20 grados
        orientacion_objetivo = 2.5 * error_lateral

        limite_orientacion = 0.3491

        orientacion_objetivo = max(
            -limite_orientacion,
            min(limite_orientacion, orientacion_objetivo)
        )

        # Control de orientacion
        angular = 2.5 * (
            orientacion_objetivo - self.orientacion
        )

        # Limitar velocidad angular durante evasion
        limite = 0.40

        angular = max(
            -limite,
            min(limite, angular)
        )

        comando = Twist()
        comando.linear.x = float(velocidad)
        comando.angular.z = float(angular)

        self.pub_velocidad.publish(comando)

    def controlar(self):

        ahora = time.monotonic()
        timeout = self.param("timeout_visual")

        # Detencion permanente al finalizar la prueba
        if self.fase == "CONFIRMACION_REBASE":
            self.detener()
            return

        if self.fase == "DETENCION_SEGURIDAD":
            self.detener()
            return


        requeridos = [
            "obstaculo", "area", "base", "posicion"
        ]

        if self.fase in ("EVASION", "REBASE"):
            requeridos += [
                "desplazamiento",
                "orientacion",
                "geometria"
            ]
        else:
            requeridos += ["error", "pista", "ancho"]

        if self.fase == "REBASE":
            requeridos += ["obs_geometria"]

            if self.obstaculo_detectado:
                requeridos += [
                    "obs_distancia", "obs_lateral"
                ]

        if any(
            ahora - self.tiempos.get(t, 0.0) > timeout
            for t in requeridos
        ):
            self.cambiar_estado("SIN_DATOS_VISUALES")
            self.detener()
            return

        if self.fase in ("EVASION", "REBASE"):

            if not self.geometria_valida:
                self.cambiar_estado("GEOMETRIA_PERDIDA")
                self.detener()
                return

        else:

            if not self.pista_detectada:
                self.cambiar_estado("PISTA_PERDIDA")
                self.detener()
                return

            if not 0.0 < self.ancho_pista <= 1.0:
                self.cambiar_estado("ANCHO_INVALIDO")
                self.detener()
                return

        # ESTADO 1: Seguimiento normal
        if self.fase == "SEGUIMIENTO":

            self.cambiar_estado("SEGUIMIENTO")

            obstaculo_proximo = (
                self.obstaculo_detectado
                and (
                    self.area_obstaculo >= self.param("area_alerta")
                    or self.base_obstaculo >= self.param("base_alerta")
                )
            )

            if obstaculo_proximo:

                self.detener()

                # Seleccionar lado contrario al obstaculo
                if self.posicion_obstaculo > 0.15:
                    self.lado = -1.0
                else:
                    self.lado = 1.0

                self.fase = "EVASION"

                lado_texto = (
                    "DERECHA" if self.lado > 0
                    else "IZQUIERDA"
                )

                self.get_logger().info(
                    f"Lado seleccionado: {lado_texto}"
                )

                self.cambiar_estado("EVASION")
                return

            self.mover(
                self.param("velocidad_lineal"),
                0.0
            )


        # ESTADO 2: Evasion geometrica
        elif self.fase == "EVASION":

            self.cambiar_estado("EVASION")

            objetivo = (
                self.lado
                * self.param("desplazamiento_lateral")
            )

            diferencia = abs(
                self.desplazamiento - objetivo
            )

            # Seguridad lateral
            if abs(self.desplazamiento) >= 0.20:

                self.fase = "DETENCION_SEGURIDAD"

                self.cambiar_estado("LIMITE_LATERAL")

                self.detener()
                return

            if not self.obstaculo_detectado:

                self.fase = "DETENCION_SEGURIDAD"

                self.cambiar_estado(
                    "OBSTACULO_NO_VISIBLE"
                )

                self.detener()
                return

            # Verificar posicion y orientacion
            posicion_correcta = (
                diferencia
                <= self.param("tolerancia_metros")
            )

            orientacion_correcta = (
                abs(self.orientacion)
                <= self.param("tolerancia_angular")
            )

            if posicion_correcta and orientacion_correcta:

                self.fase = "REBASE"

                self.cambiar_estado(
                    "EVASION_VERIFICACION"
                )

                self.get_logger().info(
                    f"Lateral: {self.desplazamiento:.4f} m | "
                    f"Objetivo: {objetivo:.4f} m | "
                    f"Orientacion: {self.orientacion:.4f} rad"
                )

                self.detener()
                return

            # Seguridad ante proximidad
            if (
                self.obstaculo_detectado
                and self.base_obstaculo
                >= self.param("base_seguridad")
            ):

                self.fase = "DETENCION_SEGURIDAD"

                self.cambiar_estado(
                    "OBSTACULO_DEMASIADO_PROXIMO"
                )

                self.detener()
                return

            self.mover_geometria(
                self.param("velocidad_evasion"),
                objetivo
            )


        # ESTADO 3: Rebase controlado
        elif self.fase == "REBASE":

            objetivo = (
                self.lado
                * self.param("desplazamiento_lateral")
            )

            # Seguridad respecto al limite de pista
            if abs(self.desplazamiento) >= self.param(
                "limite_lateral"
            ):
                self.fase = "DETENCION_SEGURIDAD"
                self.cambiar_estado("LIMITE_LATERAL")
                self.detener()
                return

            # No asumir que perder el obstaculo
            # significa haberlo superado
            if not self.obstaculo_detectado:

                self.fase = "CONFIRMACION_REBASE"

                self.cambiar_estado(
                    "CONFIRMACION_REBASE"
                )

                self.get_logger().info(
                    "Obstaculo fuera del campo visual. "
                    "Rebase pendiente de confirmacion."
                )

                self.detener()
                return

            if not self.obstaculo_geometria_valida:
                self.cambiar_estado(
                    "GEOMETRIA_OBSTACULO_INVALIDA"
                )
                self.detener()
                return

            # El obstaculo debe permanecer al lado
            # contrario de la trayectoria seleccionada
            separacion = (
                -self.lado * self.obstaculo_lateral
            )

            if (
                self.obstaculo_distancia
                <= self.param("distancia_critica")
                and separacion
                < self.param("separacion_minima")
            ):

                self.rebase_seguro_desde = None

                if self.estado != "SEPARACION_INSUFICIENTE":
                    self.get_logger().warning(
                        f"Distancia: {self.obstaculo_distancia:.4f} m | "
                        f"Lateral: {self.obstaculo_lateral:.4f} m | "
                        f"Separacion: {separacion:.4f} m | "
                        f"Lado: {self.lado}"
                    )

                self.cambiar_estado(
                    "SEPARACION_INSUFICIENTE"
                )

                self.detener()
                return

            # Confirmar estabilidad antes de avanzar
            if self.rebase_seguro_desde is None:
                self.rebase_seguro_desde = time.monotonic()

            if time.monotonic() - self.rebase_seguro_desde < 0.5:
                self.pub_velocidad.publish(Twist())
                return

            self.cambiar_estado("REBASE")

            self.mover_geometria(
                self.param("velocidad_rebase"),
                objetivo
            )


def main():
    rclpy.init()
    nodo = ControlAutonomo()

    try:
        rclpy.spin(nodo)

    except KeyboardInterrupt:
        pass

    finally:
        if rclpy.ok():
            nodo.detener()

        nodo.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
