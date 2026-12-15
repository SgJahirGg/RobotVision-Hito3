# Robot-Vision | Hito 3

## Sistema de navegación autónoma mediante visión por computador

**Autor:** Jahir Ortiz  
**Asignatura:** Visión por Computador  
**Proyecto:** Robot-Vision  
**Etapa:** Hito 3 - Análisis, diseño e implementación en simulación  
**Periodo:** 2026

![ROS2](https://img.shields.io/badge/ROS2-Humble-blue)
![Python](https://img.shields.io/badge/Python-3-yellow)
![OpenCV](https://img.shields.io/badge/OpenCV-4.5.4-green)
![Gazebo](https://img.shields.io/badge/Gazebo-Fortress-orange)
![Ubuntu](https://img.shields.io/badge/Ubuntu-22.04-red)
![Estado](https://img.shields.io/badge/Estado-Prototipo_parcial-yellow)

## 1. Descripción del proyecto

Robot-Vision es un proyecto de navegación autónoma orientado al desarrollo de un vehículo diferencial capaz de desplazarse sobre una pista ovalada delimitada por líneas blancas, detectar obstáculos estáticos y ejecutar maniobras de evasión mediante técnicas de visión por computador.

El sistema utiliza exclusivamente una cámara frontal como fuente de información para la navegación.

La implementación se realiza sobre ROS2 Humble, OpenCV y Gazebo Fortress, utilizando el entorno base proporcionado por el docente.

## 2. Objetivo general

Diseñar e implementar un sistema de navegación autónoma mediante visión por computador que permita identificar los límites de una pista, corregir la trayectoria, detectar obstáculos y ejecutar maniobras de rebase.

## 3. Objetivos específicos

- Procesar imágenes en tiempo real mediante OpenCV.
- Detectar los límites blancos de la pista.
- Estimar la posición y orientación relativas del vehículo.
- Implementar un controlador proporcional geométrico.
- Detectar obstáculos mediante segmentación HSV.
- Seleccionar y ejecutar trayectorias de evasión.
- Evaluar el comportamiento del sistema mediante simulación.

## 4. Tecnologías utilizadas

| Tecnología | Versión o descripción |
|---|---|
| Ubuntu | 22.04 LTS |
| WSL | WSL2 |
| ROS2 | Humble |
| Gazebo | Fortress |
| Python | Python 3 |
| OpenCV | 4.5.4 |
| NumPy | Procesamiento numérico |
| cv_bridge | Conversión de imágenes ROS2 |
| YAML | Configuración de parámetros |
| SDF | Modelado del vehículo |
| Git y GitHub | Control de versiones |
| rqt_image_view | Visualización de imágenes |

## 5. Arquitectura del sistema

El sistema se divide en módulos independientes de adquisición, percepción, decisión y actuación.

```mermaid
flowchart TD
    A[Camara frontal] --> B[Detector de pista]
    A --> C[Detector de obstaculos]
    B --> D[Control autonomo]
    C --> D
    D --> E[Comandos cmd_vel]
    E --> F[Vehiculo diferencial]
    F --> A
    F -.-> G[Camara cenital y odometria de referencia]
    G -.-> H[Evaluacion experimental]
```

La cámara cenital y la odometría de referencia se utilizan exclusivamente para evaluar el comportamiento del vehículo. No intervienen en las decisiones de navegación.

## 6. Estructura del proyecto

```text
robot-vision/
├── docker/
├── ros2_ws/
│   └── src/
│       ├── rv_description/
│       │   └── models/
│       │       └── rv_vehiculo/
│       │           └── model.sdf
│       ├── rv_gazebo/
│       ├── rv_perception/
│       │   ├── config/
│       │   │   ├── detector_pista.yaml
│       │   │   └── detector_obstaculo.yaml
│       │   ├── rv_perception/
│       │   │   ├── detector_pista.py
│       │   │   ├── detector_obstaculo.py
│       │   │   ├── odometria_visual.py
│       │   │   └── visor_camara.py
│       │   ├── package.xml
│       │   └── setup.py
│       └── rv_control/
│           ├── config/
│           │   └── control_autonomo.yaml
│           ├── rv_control/
│           │   └── control_autonomo.py
│           ├── package.xml
│           └── setup.py
├── .gitignore
└── README.md
```

Se muestran los principales archivos relacionados con el desarrollo del Hito 3.

## 7. Algoritmos implementados

### 7.1. Detección de pista

El nodo `detector_pista` utiliza las siguientes técnicas:

- Conversión a escala de grises.
- Filtrado gaussiano.
- Umbralización.
- Operaciones morfológicas.
- Transformación de perspectiva inversa (IPM).
- Ajuste robusto mediante RANSAC.
- Estimación del desplazamiento lateral.
- Estimación del error de orientación.

La transformación IPM permite obtener referencias métricas sobre el plano del suelo.

### 7.2. Detección de obstáculos

El nodo `detector_obstaculo` implementa:

- Conversión del espacio BGR a HSV.
- Segmentación del color rojo mediante dos intervalos.
- Apertura y cierre morfológicos.
- Detección de contornos.
- Selección de la región de mayor área.
- Estimación geométrica de distancia y posición lateral.
- Validación de la geometría del obstáculo.

La versión actual invalida las estimaciones geométricas cuando el obstáculo se encuentra recortado por los bordes de la imagen.

### 7.3. Control autónomo

El nodo `control_autonomo` implementa un controlador proporcional geométrico y una máquina de estados.

Los estados principales son:

- SEGUIMIENTO.
- EVASION.
- EVASION_VERIFICACION.
- REBASE.
- CONFIRMACION_REBASE.
- DETENCION_SEGURIDAD.

La reincorporación automática al centro de la pista constituye una etapa pendiente de implementación.

### 7.4. Odometría visual experimental

Se desarrolló un módulo experimental basado en:

- Detección de características Shi-Tomasi.
- Flujo óptico Lucas-Kanade.
- Estimación robusta mediante RANSAC.

Debido a los errores obtenidos durante las pruebas, este módulo no se utiliza como entrada del controlador autónomo.

Se conserva como evidencia de una alternativa técnica evaluada.

## 8. Adaptación de la cámara

La configuración original de la cámara fue modificada para mejorar la cobertura visual de la pista.

| Parámetro | Original | Modificado |
|---|---:|---:|
| Altura | 0.15 m | 0.30 m |
| Inclinación | 30 grados | 25 grados |
| Campo visual horizontal | 60 grados | 90 grados |
| Resolución | 320 x 240 | 320 x 240 |

También se modificaron las dimensiones y posición del soporte de la cámara dentro del modelo SDF.

## 9. Tópicos ROS2

| Tópico | Función |
|---|---|
| `/camera/image_raw` | Imágenes de la cámara frontal |
| `/camara_cenital/image_raw` | Observación externa |
| `/percepcion/error_lateral` | Error visual normalizado |
| `/percepcion/pista_detectada` | Detección de pista |
| `/percepcion/ancho_pista` | Ancho normalizado |
| `/percepcion/desplazamiento_lateral` | Desplazamiento en metros |
| `/percepcion/error_orientacion` | Orientación en radianes |
| `/percepcion/geometria_valida` | Validez geométrica de pista |
| `/percepcion/obstaculo_detectado` | Detección del obstáculo |
| `/percepcion/obstaculo_area` | Área segmentada |
| `/percepcion/obstaculo_posicion` | Posición normalizada |
| `/percepcion/obstaculo_base` | Posición vertical normalizada |
| `/percepcion/obstaculo_distancia` | Distancia longitudinal estimada |
| `/percepcion/obstaculo_lateral` | Posición lateral estimada |
| `/percepcion/obstaculo_geometria_valida` | Validez geométrica del obstáculo |
| `/percepcion/pista_ipm` | Visualización IPM |
| `/percepcion/obstaculo_debug` | Diagnóstico de obstáculos |
| `/cmd_vel` | Comandos de movimiento |
| `/verdad/odometria` | Referencia para evaluación |

## 10. Instalación y compilación

Se recomienda utilizar el entorno base Robot-Vision proporcionado por el docente, con Ubuntu 22.04, ROS2 Humble y Gazebo Fortress previamente instalados.

Para clonar el repositorio:

```bash
git clone https://github.com/SgJahirGg/RobotVision-Hito3.git
cd RobotVision-Hito3
```

El repositorio es privado y requiere autorización.

Para compilar:

```bash
source /opt/ros/humble/setup.bash
cd ros2_ws
colcon build --symlink-install
source install/setup.bash
```

Los comandos siguientes utilizan `/rv` como ruta del proyecto, de acuerdo con el entorno base. Si se utiliza otra ubicación, deben adaptarse las rutas.

### Compatibilidad gráfica con WSL2

Durante la configuración se identificó un problema de compatibilidad con el motor gráfico OGRE2.

Se solucionó mediante renderizado por software:

```bash
export LIBGL_ALWAYS_SOFTWARE=1
export GALLIUM_DRIVER=llvmpipe
```

Esta configuración se utilizó en el equipo de desarrollo y puede no ser necesaria en otros equipos.

### Verificación del entorno

```bash
bash /rv/docker/verificar.sh
```

Resultado obtenido:

```text
RESULTADO: entorno verificado
```

## 11. Ejecución de la simulación

Abrir terminales independientes dentro del entorno RobotVision.

### Terminal 1: Gazebo

```bash
cd /rv/ros2_ws
source install/setup.bash
ros2 launch rv_gazebo simulacion.launch.py
```

Para utilizar la interfaz gráfica:

```bash
ros2 launch rv_gazebo simulacion.launch.py gui:=true
```

### Terminal 2: Cámara frontal

```bash
cd /rv/ros2_ws
source install/setup.bash
ros2 run rqt_image_view rqt_image_view /camera/image_raw
```

### Terminal 3: Cámara cenital

```bash
cd /rv/ros2_ws
source install/setup.bash
ros2 run rqt_image_view rqt_image_view /camara_cenital/image_raw
```

### Terminal 4: Detector de pista

```bash
cd /rv/ros2_ws
source install/setup.bash

ros2 run rv_perception detector_pista \
  --ros-args \
  --params-file /rv/ros2_ws/src/rv_perception/config/detector_pista.yaml
```

### Terminal 5: Detector de obstáculos

```bash
cd /rv/ros2_ws
source install/setup.bash

ros2 run rv_perception detector_obstaculo \
  --ros-args \
  --params-file /rv/ros2_ws/src/rv_perception/config/detector_obstaculo.yaml
```

### Terminal 6: Controlador autónomo

```bash
cd /rv/ros2_ws
source install/setup.bash

ros2 run rv_control control_autonomo \
  --ros-args \
  --params-file /rv/ros2_ws/src/rv_control/config/control_autonomo.yaml
```

### Terminal 7: Diagnóstico

```bash
ros2 topic list
```

```bash
ros2 topic echo /percepcion/desplazamiento_lateral
```

```bash
ros2 topic echo /percepcion/obstaculo_distancia
```

```bash
ros2 topic hz /camera/image_raw
```

Para detener el vehículo, finalizar primero el controlador mediante Ctrl+C y publicar una velocidad nula:

```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"
```

## 12. Parámetros de control

| Parámetro | Valor |
|---|---:|
| Velocidad de seguimiento | 0.10 m/s |
| Velocidad de evasión | 0.08 m/s |
| Velocidad de rebase | 0.05 m/s |
| Velocidad angular máxima | 0.80 rad/s |
| Frecuencia configurada | 20 Hz |
| Ganancia lateral | 4.0 |
| Ganancia de orientación | 1.8 |
| Desplazamiento objetivo | 0.17 m |
| Tolerancia lateral | 0.025 m |
| Tolerancia angular | 0.10 rad |
| Separación lateral mínima estimada | 0.15 m |
| Límite lateral configurado | 0.20 m |
| Distancia crítica | 0.35 m |

Los parámetros se pueden modificar desde los archivos YAML correspondientes.

## 13. Resultados experimentales

| Indicador | Resultado |
|---|---:|
| Frecuencia de recepción de imágenes | 20.37 Hz |
| Ancho nominal de pista | 0.600 m |
| Ancho estimado mediante IPM | 0.599 m |
| Desplazamiento objetivo de evasión | 0.1700 m |
| Desplazamiento alcanzado | 0.1746 m |
| Error puntual respecto al objetivo | 0.0046 m |
| Orientación durante verificación | 0.0122 rad |
| Posición lateral estimada del obstáculo en reposo | -0.1703 m |
| Distancia longitudinal estimada antes del avance | 0.3356 m |
| Rebase completo | No validado |
| Reincorporación automática | Pendiente |

Los resultados corresponden a pruebas individuales realizadas durante el desarrollo.

La frecuencia de recepción de imágenes no representa necesariamente la frecuencia de procesamiento del pipeline completo.

El error de 4.6 mm corresponde a la referencia de evasión en una prueba puntual y no al error medio de seguimiento de un circuito completo.

## 14. Estado de implementación

- [x] Configuración del entorno de simulación.
- [x] Adaptación del modelo de cámara.
- [x] Captura de imágenes.
- [x] Detección de líneas blancas.
- [x] Transformación IPM.
- [x] Ajuste mediante RANSAC.
- [x] Detección de obstáculos mediante HSV.
- [x] Estimación geométrica del obstáculo.
- [x] Seguimiento autónomo inicial.
- [x] Selección del lado de evasión.
- [x] Desplazamiento lateral y alineación.
- [x] Avance parcial durante el rebase.
- [x] Detención preventiva ante geometría inválida.
- [ ] Rebase completo del obstáculo.
- [ ] Confirmación visual del rebase.
- [ ] Reincorporación automática.
- [ ] Recorrido autónomo completo.
- [ ] Validación estadística de rendimiento.
- [ ] Validación bajo iluminación variable.
- [ ] Implementación física.

## 15. Limitaciones

La cámara frontal presenta una zona ciega próxima al vehículo.

Durante la maniobra de rebase, el obstáculo comienza a salir por el borde inferior de la imagen, impidiendo obtener una estimación geométrica fiable.

El controlador ejecuta una detención preventiva para evitar continuar sin información visual suficiente.

Adicionalmente, la odometría visual experimental presentó dificultades para estimar el movimiento longitudinal debido a la escasez de características visuales diferenciables sobre la pista.

Estas limitaciones constituyen oportunidades de mejora para la siguiente etapa del proyecto.

## 16. Trabajo futuro

- Mejorar la estimación del movimiento longitudinal mediante referencias visuales.
- Implementar la confirmación visual del rebase.
- Implementar la reincorporación al centro de la pista.
- Optimizar el seguimiento en curvas.
- Evaluar diferentes condiciones de iluminación.
- Realizar pruebas repetidas y análisis estadístico.
- Desarrollar y validar el prototipo físico.

## 17. Evidencias y documentación

Las capturas de pantalla, resultados experimentales, diagramas técnicos y matriz de trazabilidad se presentan en el documento de análisis y diseño del Hito 3.

**Informe:** RobotVision_Hito3_Ortiz.pdf

**Video demostrativo:** Pendiente de incorporar enlace.

## 18. Control de versiones

El proyecto utiliza Git y GitHub para registrar las modificaciones realizadas sobre el entorno base.

Commit de referencia de la implementación:

`e74624f`

Repositorio:

https://github.com/SgJahirGg/RobotVision-Hito3

## 19. Referencias

- [ROS2 Humble](https://docs.ros.org/en/humble/)
- [OpenCV](https://docs.opencv.org/)
- [Gazebo](https://gazebosim.org/docs/)
- Guía del estudiante del proyecto integrador Robot-Vision.
- Guía del entorno base Robot-Vision.
- Fischler y Bolles, Random Sample Consensus, 1981.
- Shi y Tomasi, Good Features to Track, 1994.
- Lucas y Kanade, An Iterative Image Registration Technique, 1981.

## 20. Declaración de contribución y uso de IA

El desarrollo del proyecto fue realizado individualmente por Jahir Ortiz.

Se utilizó ChatGPT como herramienta de asistencia para el análisis técnico, generación y revisión de código, depuración, evaluación de alternativas y elaboración de documentación.

Las pruebas experimentales fueron ejecutadas por el estudiante en el entorno de simulación.

Los resultados documentados corresponden a las pruebas realizadas, incluyendo las limitaciones y funcionalidades pendientes.

---

Proyecto académico Robot-Vision - Visión por Computador - 2026.

