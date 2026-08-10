import os # Importamos el módulo os para interactuar con el sistema operativo, por ejemplo, para manejar rutas de archivos y directorios.
import shutil # Importamos el módulo shutil para realizar operaciones de alto nivel en archivos y colecciones de archivos, como copiar y eliminar directorios.
import tempfile # Importamos el módulo tempfile para crear archivos y directorios temporales de manera segura y automática.
import time # Importamos el módulo time para medir el tiempo de ejecución y realizar pausas en la ejecución del programa.

import numpy as np # Importamos la biblioteca NumPy para realizar operaciones matemáticas y manipulación de matrices y vectores de manera eficiente.
from scipy.integrate import solve_ivp # Importamos la función solve_ivp de SciPy para resolver sistemas de ecuaciones diferenciales ordinarias (ODEs) de manera numérica.
import matplotlib.pyplot as plt # Importamos el módulo matplotlib.pyplot para crear gráficos.

from controllers.fuzzy_controller import FuzzyPID # Importamos la clase FuzzyPID desde el módulo controllers.fuzzy_controller para implementar un controlador PID difuso.

# ============================================================

# Hacemos un intento de importar pybullet y pybullet_data, que son necesarios para la simulación del robot.
# Si no se pueden importar, se asigna None a las variables p y pybullet_data para evitar errores en el resto del código.
try:
    import pybullet as p
    import pybullet_data
except ImportError:  # Si ocurre un error al importar pybullet o pybullet_data, se ejecuta este bloque.
    p = None
    pybullet_data = None

# ============================================================
# PID TRAJECTORY TRACKING OF A TWO-DEGREE-OF-FREEDOM
# ROBOTIC MANIPULATOR
#
# Vertical planar 2R robot
# Circular Cartesian reference
# Joint-space PID controller
# ============================================================

# ============================================================
# Nominal physical parameters
# ============================================================

params = {
    "m1": 1.00, # Masa del primer eslabón del robot (brazo superior) en kilogramos.
    "m2": 0.80, # Masa del segundo eslabón del robot (brazo inferior) en kilogramos.

    "l1": 1.00, # Longitud del primer eslabón del robot (brazo superior) en metros.
    "l2": 0.80, # Longitud del segundo eslabón del robot (brazo inferior) en metros.

    "lc1": 0.50, # Distancia desde la articulación del primer eslabón hasta su centro de masa en metros.
    "lc2": 0.40, # Distancia desde la articulación del segundo eslabón hasta su centro de masa en metros.

    "I1": 0.083, # Momento de inercia del primer eslabón del robot (brazo superior) en kg*m^2.
    "I2": 0.043, # Momento de inercia del segundo eslabón del robot (brazo inferior) en kg*m^2.

    "b1": 0.05, # Coeficiente de fricción del primer joint.
    "b2": 0.05, # Coeficiente de fricción del segundo joint.

    "g": 9.81 # Aceleración debida a la gravedad en m/s^2.
}

# ============================================================
# PID gains
# ============================================================

KpBase = np.diag([600.0, 200.0]) # Kp es la matriz de ganancias proporcionales del controlador PID, que determina la respuesta del sistema a los errores de posición.
KdBase = np.diag([150.0, 130.0]) # Kd es la matriz de ganancias derivativas del controlador PID, que determina la respuesta del sistema a los errores de velocidad.
KiBase = np.diag([200.0, 350.0]) # Ki es la matriz de ganancias integrales del controlador PID, que determina la respuesta del sistema a los errores de posición acumulados.

# Ganancias adaptativas (inicialmente iguales a las nominales)

Kp = KpBase.copy() # Reiniciamos las ganancias proporcionales para Kp del controlador PID a sus valores base
Ki = KiBase.copy() # Reiniciamos las ganancias integrales para Ki del controlador PID a sus valores base
Kd = KdBase.copy() # Reiniciamos las ganancias derivativas para Kd del controlador PID a sus valores base

# Tiempo entre actualizaciones del controlador difuso (s)
fuzzyUpdateTime = 0.01

# Ultima actualización del controlador difuso (s)
lastFuzzyUpdate = -np.inf

# Límites para la integral del error, para evitar el "windup" del integrador.
integral_limit = np.array([2.0, 2.0])

# Interruptor que decide si el bloque difuso ajusta las ganancias proporcionales Kp, integrales Ki y derivativas Kd (True)
# o si se usan las ganancias base fijas, es decir, un PID clásico (False).
useFuzzyGains = True

# Interruptor que decide si se suma el feedforward de gravedad G(qd) al torque.
# En el codigo original.py NO tenia este termino, por lo que para replicar exactamente esa ley de control lo dejamos en False en esa corrida.
useGravityFF = True

# ============================================================
# Circular Cartesian reference
# ============================================================

# Funcion que define la trayectoria circular en el espacio cartesiano para el efector final del robot.
def circular_reference(t, p):
    """
    Circular trajectory in Cartesian space.
    The center and radius must satisfy the 2R reachable workspace.
    """

    l1 = p["l1"] # Longitud del primer eslabón del robot (brazo superior).
    l2 = p["l2"] # Longitud del segundo eslabón del robot (brazo inferior).

    xc = 1.00 # Centro de la trayectoria circular en x (m)
    yc = 0.40 # Centro de la trayectoria circular en y (m)
    R = 0.25 # Radio de la trayectoria circular (m)
    w = 2.0 * np.pi * 0.20   # Velocidad angular de la trayectoria circular (rad/s) 0.20 Hz, lo que equivale a un periodo de 5 segundos.

    # Esta es la ruta que se le pide seguir al efector final del robot.
    # El brazo no se mueve "libremente": intenta dibujar este círculo en el plano.
    xd = xc + R * np.cos(w * t) # Posición deseada en x del efector final del robot a lo largo de la trayectoria circular calculada con la función coseno.
    yd = yc + R * np.sin(w * t) # Posición deseada en y del efector final del robot a lo largo de la trayectoria circular calculada con la función seno.

    dxd = -R * w * np.sin(w * t) # Velocidad deseada en x del efector final del robot a lo largo de la trayectoria circular calculada con la función seno.
    dyd =  R * w * np.cos(w * t) # Velocidad deseada en y del efector final del robot a lo largo de la trayectoria circular calculada con la función coseno.

    return xd, yd, dxd, dyd # Devolvemos la posición deseada (xd, yd) y la velocidad deseada (dxd, dyd) del efector final del robot a lo largo de la trayectoria circular en el plano cartesiano.



def triangular_reference(t, p):
    """
    Trayectoria triangular en el espacio cartesiano.

    El efector final recorre continuamente los tres lados de un triángulo.
    La trayectoria se repite de forma periódica cada T segundos.
    """
    periodo = 6.0  # Periodo de la trayectoria triangular (s)
    tsiclo = t % periodo  # Tiempo dentro del ciclo. Cuando se complete el periodo, tau vuelve a 0 y se repite la trayectoria.
    tlado = periodo / 3  # Tiempo que tarda en recorrer cada lado del triángulo (s)


    P1 = np.array([0.80, 0.30]) # Vertice inicial del triángulo en el plano cartesiano.
    P2 = np.array([1.20, 0.30]) # Vertice intermedio del triángulo en el plano cartesiano.
    P3 = np.array([1.00, 0.70]) # Vertice final del triángulo en el plano cartesiano.

    # Variable de interpolación entre 0 y 1.
    # 0 corresponde al vértice inicial y 1 al vértice final del lado del triángulo que se está recorriendo.
    if tsiclo < tlado: 
        
        # Esto significa que el efector final del robot está recorriendo el primer lado del triángulo, desde P1 hasta P2.
        facInterpolacion = tsiclo/tlado
        # Calcula la posición deseada del efector final del robot a lo largo del primer lado del triángulo usando 
        # interpolación lineal entre P1 y P2.
        posicion = P1 + facInterpolacion*(P2-P1)

        # Velocidad constante a lo largo del primer lado del triángulo.
        velocidad = (P2 - P1) / tlado

    elif tsiclo < 2*tlado:
        # Esto significa que el efector final del robot está recorriendo el segundo lado del triángulo, desde P2 hasta P3.
        facInterpolacion = (tsiclo-tlado)/(tlado)
        # Calcula la posición deseada del efector final del robot a lo largo del segundo lado del triángulo usando 
        # interpolación lineal entre P2 y P3.
        posicion = P2 + facInterpolacion*(P3-P2)

        # Velocidad constante a lo largo del segundo lado del triángulo.
        velocidad = (P3 - P2) / tlado
    
    else:
        # Esto significa que el efector final del robot está recorriendo el tercer lado del triángulo, desde P3 hasta P1.
        facInterpolacion = (tsiclo-2*tlado)/(tlado)
        # Calcula la posición deseada del efector final del robot a lo largo del tercer lado del triángulo usando 
        # interpolación lineal entre P3 y P1.
        posicion = (P3 + facInterpolacion*(P1-P3))
        # Velocidad constante a lo largo del tercer lado del triángulo.
        velocidad = (P1 - P3) / tlado
    
    # Extraemos las coordenadas cartesianas x e y de la posición deseada del efector final del robot.
    xd= posicion[0]
    yd= posicion[1]

    # Extraemos las velocidades cartesianas dxd y dyd de la velocidad deseada del efector final del robot.
    dxd= velocidad[0]
    dyd= velocidad[1]

    # Devolvemos la posición deseada (xd, yd) y la velocidad deseada (dxd, dyd) del efector final del robot a 
    # lo largo de la trayectoria triangular en el plano cartesiano.
    return xd, yd, dxd, dyd 


def cuadratic_reference(t, p):
    """
    Trayectoria cuadrática en el espacio cartesiano.
    El efector final recorre continuamente los cuatro lados de un cuadrado.
    La trayectoria se repite de forma periódica cada periodo segundos.
    """

    periodo = 8.0  # Periodo de la trayectoria cuadrática (s)
    tsiclo = t % periodo  # Tiempo dentro del ciclo. Cuando se complete el periodo, tau vuelve a 0 y se repite la trayectoria.
    tlado = periodo / 4  # Tiempo que tarda en recorrer cada lado del cuadrado (s)

    P1 = np.array([0.80, 0.30]) # Vertice inicial del cuadrado en el plano cartesiano.
    P2 = np.array([1.20, 0.30]) # Vertice intermedio del cuadrado en el plano cartesiano.
    P3 = np.array([1.20, 0.70]) # Vertice intermedio del cuadrado en el plano cartesiano.
    P4 = np.array([0.80, 0.70]) # Vertice final del cuadrado en el plano cartesiano.

    if tsiclo < tlado:
        # Esto significa que el efector final del robot está recorriendo el primer lado del cuadrado, desde P1 hasta P2.
        facInterpolacion = tsiclo/tlado # Primero calculamos el factor de interpolación entre 0 y 1, que indica qué tan lejos está el efector final del robot a lo largo del primer lado del cuadrado.
        posicion = P1 + facInterpolacion*(P2-P1) # Calcula la posición deseada del efector final del robot a lo largo del primer lado del cuadrado usando interpolación lineal entre P1 y P2.
        velocidad = (P2 - P1) / tlado # Velocidad constante a lo largo del primer lado del cuadrado.
    elif tsiclo < 2*tlado:
        # Esto significa que el efector final del robot está recorriendo el segundo lado del cuadrado, desde P2 hasta P3.
        facInterpolacion = (tsiclo-tlado)/(tlado) # Calculamos el factor de interpolación entre 0 y 1, que indica qué tan lejos está el efector final del robot a lo largo del segundo lado del cuadrado.
        posicion = P2 + facInterpolacion*(P3-P2) # Calcula la posición deseada del efector final del robot a lo largo del segundo lado del cuadrado usando interpolación lineal entre P2 y P3.
        velocidad = (P3 - P2) / tlado # Velocidad constante a lo largo del segundo lado del cuadrado.
    elif tsiclo < 3*tlado:
        # Esto significa que el efector final del robot está recorriendo el tercer lado del cuadrado, desde P3 hasta P4.
        facInterpolacion = (tsiclo-2*tlado)/(tlado) # Calculamos el factor de interpolación entre 0 y 1, que indica qué tan lejos está el efector final del robot a lo largo del tercer lado del cuadrado.
        posicion = P3 + facInterpolacion*(P4-P3) # Calcula la posición deseada del efector final del robot a lo largo del tercer lado del cuadrado usando interpolación lineal entre P3 y P4.
        velocidad = (P4 - P3) / tlado # Velocidad constante a lo largo del tercer lado del cuadrado.
    else:
        # Esto significa que el efector final del robot está recorriendo el cuarto lado del cuadrado, desde P4 hasta P1.
        facInterpolacion = (tsiclo-3*tlado)/(tlado) # Calculamos el factor de interpolación entre 0 y 1, que indica qué tan lejos está el efector final del robot a lo largo del cuarto lado del cuadrado.
        posicion = P4 + facInterpolacion*(P1-P4) # Calcula la posición deseada del efector final del robot a lo largo del cuarto lado del cuadrado usando interpolación lineal entre P4 y P1.
        velocidad = (P1 - P4) / tlado # Velocidad constante a lo largo del cuarto lado del cuadrado.
    
    xd= posicion[0] # Extraemos la coordenada x de la posición deseada del efector final del robot.
    yd= posicion[1] # Extraemos la coordenada y de la posición deseada del efector final del robot.

    dxd= velocidad[0] # Extraemos la velocidad en x de la velocidad deseada del efector final del robot.
    dyd= velocidad[1] # Extraemos la velocidad en y de la velocidad deseada del efector final del robot.



    return xd, yd, dxd, dyd # Devolvemos la posición deseada (xd, yd) y la velocidad deseada (dxd, dyd) del efector final del robot a lo largo de la trayectoria cuadrática en el plano cartesiano.


def infinite_reference(t, p):
    """
    Trayectoria infinita (simbolo ∞) en el espacio cartesiano.
    Se genera con una lemniscata de Gerono, que dibuja un "8" acostado.
    El centro y las amplitudes deben respetar el espacio de trabajo alcanzable del robot 2R.
    """

    xc = 1.00  # Centro de la trayectoria en x (m)
    yc = 0.50  # Centro de la trayectoria en y (m)
    A = 0.20   # Semi-amplitud en x: mitad del ancho total de la figura (m)
    B = 0.20   # Semi-amplitud en y: mitad del alto total de cada lóbulo (m)
    w = 2.0 * np.pi * 0.10   # Velocidad angular (rad/s), 0.10 Hz -> periodo de 10 s

    # Lemniscata de Gerono:
    #   x(t) = xc + A*cos(wt)
    #   y(t) = yc + B*sin(wt)*cos(wt) = yc + (B/2)*sin(2wt)
    xd = xc + A * np.cos(w * t)
    yd = yc + B * np.sin(w * t) * np.cos(w * t)

    # Derivando respecto al tiempo:
    dxd = -A * w * np.sin(w * t)
    dyd = B * w * np.cos(2.0 * w * t)

    return xd, yd, dxd, dyd


# ============================================================
# Inverse kinematics for 2R robot
# ============================================================


# Funcion para calcular los ángulos articulares q1 y q2 a partir de la posición deseada (x, y) del efector final del robot.
def inverse_kinematics_2r(x, y, p, elbow="down"):
    l1 = p["l1"] # Longitud del primer eslabón del robot (brazo superior).
    l2 = p["l2"] # Longitud del segundo eslabón del robot (brazo inferior).

    D = (x**2 + y**2 - l1**2 - l2**2) / (2.0 * l1 * l2) # Aquí se calcula el coseno del ángulo de la segunda articulación.
    D = np.clip(D, -1.0, 1.0) # Limitamos D para evitar errores numéricos que puedan llevar a valores fuera del rango [-1, 1].

    if elbow == "down": # Si se desea la configuración "codo abajo", se toma la raíz negativa de la ecuación cuadrática.
        q2 = np.arctan2(-np.sqrt(1.0 - D**2), D) # Ecuación cuadrática para q2: q2 = atan2(-sqrt(1-D^2), D) o q2 = atan2(-sqrt(1-D^2), D)
    else: # Si se desea la configuración "codo arriba", se toma la raíz positiva.
        q2 = np.arctan2(np.sqrt(1.0 - D**2), D) # Ecuación cuadrática para q2: q2 = atan2(sqrt(1-D^2), D) o q2 = atan2(-sqrt(1-D^2), D)

    q1 = np.arctan2(y, x) - np.arctan2(l2 * np.sin(q2), l1 + l2 * np.cos(q2)) # Ecuación para q1: q1 = atan2(y, x) - atan2(l2*sin(q2), l1 + l2*cos(q2))

    return np.array([q1, q2]) # Devolvemos los ángulos articulares q1 y q2 que corresponden a la posición deseada (x, y) del efector final del robot.


# ============================================================
# Forward kinematics
# ============================================================

# Funcion para calcular la posición (x, y) del efector final del robot a partir de los ángulos articulares q1 y q2.
def forward_kinematics_2r(q, p):
    q1, q2 = q # Extraemos los ángulos articulares q1 y q2 del vector de entrada q.

    l1 = p["l1"] # Longitud del primer eslabón del robot (brazo superior).
    l2 = p["l2"] # Longitud del segundo eslabón del robot (brazo inferior).

    x = l1 * np.cos(q1) + l2 * np.cos(q1 + q2) # Calculamos la posición x del efector final del robot usando la cinemática directa.
    y = l1 * np.sin(q1) + l2 * np.sin(q1 + q2) # Calculamos la posición y del efector final del robot usando la cinemática directa.

    return np.array([x, y]) # Devolvemos la posición (x, y) del efector final del robot en el plano cartesiano, calculada a partir de los ángulos articulares q1 y q2.


# ============================================================
# Jacobian
# ============================================================

# Funcion Jacobiana para el robot 2R, que relaciona las velocidades articulares con las velocidades del efector final en el espacio cartesiano.
def jacobian_2r(q, p):
    q1, q2 = q # Extraemos los ángulos articulares q1 y q2 del vector de entrada q.

    l1 = p["l1"] # Longitud del primer eslabón del robot (brazo superior).
    l2 = p["l2"] # Longitud del segundo eslabón del robot (brazo inferior).

    # La matriz Jacobiana relaciona las velocidades articulares con las velocidades del efector final en el espacio cartesiano.
    # La primera fila corresponde a la derivada de la posición x con respecto a q1 y q2, 
    # y la segunda fila corresponde a la derivada de la posición y con respecto a q1 y q2.
    # Ademas, la matriz Jacobiana es útil para calcular la velocidad del efector final a partir de las velocidades articulares y viceversa.
    J = np.array([
        [
            -l1 * np.sin(q1) - l2 * np.sin(q1 + q2), # Derivada de x con respecto a q1 y q2: dx/dq1 = -l1*sin(q1) - l2*sin(q1 + q2), dx/dq2 = -l2*sin(q1 + q2) 
            -l2 * np.sin(q1 + q2) # Derivada de x con respecto a q2: dx/dq2 = -l2*sin(q1 + q2)
        ],
        [
            l1 * np.cos(q1) + l2 * np.cos(q1 + q2), # Derivada de y con respecto a q1 y q2: dy/dq1 = l1*cos(q1) + l2*cos(q1 + q2), dy/dq2 = l2*cos(q1 + q2)
            l2 * np.cos(q1 + q2) # Derivada de y con respecto a q2: dy/dq2 = l2*cos(q1 + q2)
        ]
    ])

    return J # Devolvemos la matriz Jacobiana J que relaciona las velocidades articulares con las velocidades del efector final en el espacio cartesiano.


# ============================================================
# Joint reference from circular trajectory
# ============================================================

# Funcion que calcula los ángulos articulares deseados qd y las velocidades articulares deseadas dqd a partir de la posición deseada 
# (xd, yd) y la velocidad deseada (dxd, dyd) del efector final del robot en el espacio cartesiano a lo largo de la trayectoria 
# circular definida por la función circular_reference(t, p).
def joint_reference(t, p):
    # Obtenemos la posición deseada (xd, yd) y la velocidad deseada (dxd, dyd) del efector final del robot en el 
    # espacio cartesiano a partir de la trayectoria circular definida por la función circular_reference(t, p).
    
    # xd, yd, dxd, dyd = circular_reference(t, p)
    xd, yd, dxd, dyd = cuadratic_reference(t, p) 

    # xd, yd, dxd, dyd = triangular_reference(t, p)
    # xd, yd, dxd, dyd = infinite_reference(t, p)

    # Convertimos la posición deseada del extremo del robot en ángulos articulares usando la cinemática inversa.
    qd = inverse_kinematics_2r(xd, yd, p, elbow="down") # donde "elbow" indica la configuración del codo (hacia abajo o hacia arriba) para la cinemática inversa.

    # Calculamos la matriz Jacobiana J en los ángulos articulares deseados qd para relacionar las velocidades articulares 
    # con las velocidades del efector final en el espacio cartesiano.
    J = jacobian_2r(qd, p)

    # A partir de la velocidad deseada del efector final en el espacio cartesiano (dxd, dyd), obtenemos la velocidad 
    # deseada de las juntas (dqd) usando la pseudoinversa de la matriz Jacobiana J. Esto le dice al controlador qué tan 
    # rápido debe girar cada articulación para seguir la trayectoria circular deseada.
    v_cart = np.array([dxd, dyd]) 

    # A partir de la velocidad cartesiana obtenemos la velocidad deseada de las juntas.
    # Esto le dice al controlador qué tan rápido debe girar cada articulación.
    dqd = np.linalg.pinv(J) @ v_cart

    # Devolvemos los ángulos articulares deseados qd, las velocidades articulares deseadas dqd y la posición 
    # deseada del efector final en el espacio cartesiano (xd, yd) a lo largo de la trayectoria circular 
    # definida por la función circular_reference(t, p).
    return qd, dqd, np.array([xd, yd]) 


# ============================================================
# Dynamic model matrices
# ============================================================

# Función que calcula la matriz de inercia M(q) del robot 2R a partir de los ángulos articulares q y los parámetros físicos p.
def inertia_matrix(q, p):
    q1, q2 = q # Extraemos los ángulos articulares q1 y q2 del vector de entrada q.

    m1 = p["m1"] # Masa del primer eslabón del robot (brazo superior).
    m2 = p["m2"] # Masa del segundo eslabón del robot (brazo inferior).
    l1 = p["l1"] # Longitud del primer eslabón del robot (brazo superior).
    lc1 = p["lc1"] # Distancia desde la articulación hasta el centro de masa del primer eslabón del robot (brazo superior).
    lc2 = p["lc2"] # Distancia desde la articulación hasta el centro de masa del segundo eslabón del robot (brazo inferior).
    I1 = p["I1"] # Inercia rotacional del primer eslabón del robot (brazo superior) alrededor de su centro de masa.
    I2 = p["I2"] # Inercia rotacional del segundo eslabón del robot (brazo inferior) alrededor de su centro de masa.

    # Calculamos los elementos de la matriz de inercia M(q) del robot 2R usando las ecuaciones derivadas de la dinámica del robot.
    M11 = (
        I1 + I2 # Inercia rotacional del primer y segundo eslabón del robot alrededor de su centro de masa.
        + m1 * lc1**2 # Energía cinética del primer eslabón del robot debido a su masa y distancia al centro de masa.
        + m2 * (l1**2 + lc2**2 + 2.0 * l1 * lc2 * np.cos(q2)) # Energía cinética del segundo eslabón del robot debido a su masa, distancia al centro de masa y la influencia del primer eslabón.
    )

    M12 = I2 + m2 * (lc2**2 + l1 * lc2 * np.cos(q2)) # Energía cinética del segundo eslabón del robot debido a su masa, distancia al centro de masa y la influencia del primer eslabón.
    M21 = M12 # La matriz de inercia es simétrica, por lo que M21 = M12.
    M22 = I2 + m2 * lc2**2 # Aquí calculamos la energía cinética del segundo eslabón del robot debido a su masa y distancia al centro de masa y lo almacenamos para luego utilizarlo en la dinámica del robot.

    
    M = np.array([ # Devolvemos la matriz de inercia M(q) del robot 2R, que es una matriz 2x2 que relaciona las aceleraciones articulares con los torques aplicados a las articulaciones.
        [M11, M12], # Fila 1 de la matriz de inercia M(q) del robot 2R, que contiene los elementos M11 y M12.
        [M21, M22] # Fila 2 de la matriz de inercia M(q) del robot 2R, que contiene los elementos M21 y M22.
    ])

    return M # Devolvemos la matriz de inercia M(q) del robot 2R, que es una matriz 2x2 que relaciona las aceleraciones articulares con los torques aplicados a las articulaciones.


# Función que calcula la matriz de Coriolis C(q, dq) del robot 2R a partir de los ángulos articulares q, las velocidades articulares dq y los parámetros físicos p.
def coriolis_matrix(q, dq, p):
    q1, q2 = q # Extraemos los ángulos articulares q1 y q2 del vector de entrada q.
    dq1, dq2 = dq # Extraemos las velocidades articulares dq1 y dq2 del vector de entrada dq.

    m2 = p["m2"] # Masa del segundo eslabón del robot (brazo inferior).
    l1 = p["l1"] # Longitud del primer eslabón del robot (brazo superior).
    lc2 = p["lc2"] # Distancia desde la articulación hasta el centro de masa del segundo eslabón del robot (brazo inferior).

    # Calculamos el término h que representa la influencia de la velocidad angular de la segunda articulación sobre la primera articulación debido a la 
    # dinámica del robot con la formula de Coriolis la cual es: C = -m2 * l1 * lc2 * sin(q2) 
    h = -m2 * l1 * lc2 * np.sin(q2) 

    C11 = h * dq2 # La influencia de la velocidad angular de la segunda articulación sobre la primera articulación debido a la dinámica del robot.
    C12 = h * (dq1 + dq2) # La influencia de la velocidad angular de la primera y segunda articulación sobre la primera articulación debido a la dinámica del robot.
    C21 = -h * dq1 # La influencia de la velocidad angular de la primera articulación sobre la segunda articulación debido a la dinámica del robot.
    C22 = 0.0 # La influencia de la velocidad angular de la segunda articulación sobre la segunda articulación debido a la dinámica del robot es cero.

    C = np.array([ # Creamos la matriz de Coriolis C(q, dq) del robot 2R, que es una matriz 2x2 que relaciona las velocidades articulares con los torques aplicados a las articulaciones debido a la dinámica del robot.
        [C11, C12],
        [C21, C22]
    ])

    return C # Devolvemos la matriz de Coriolis C(q, dq) del robot 2R, que es una matriz 2x2 que relaciona las velocidades articulares con los torques aplicados a las articulaciones debido a la dinámica del robot.


# Función que calcula el vector de gravedad G(q) del robot 2R a partir de los ángulos articulares q y los parámetros físicos p.
def gravity_vector(q, p):
    q1, q2 = q # Extraemos los ángulos articulares q1 y q2 del vector de entrada q.

    # Extraemos los parámetros físicos del robot desde el diccionario p.
    m1 = p["m1"] # Masa del primer eslabón del robot (brazo superior).
    m2 = p["m2"] # Masa del segundo eslabón del robot (brazo inferior).
    l1 = p["l1"] # Longitud del primer eslabón del robot (brazo superior).
    lc1 = p["lc1"] # Distancia desde la articulación hasta el centro de masa del primer eslabón del robot (brazo superior).
    lc2 = p["lc2"] # Distancia desde la articulación hasta el centro de masa del segundo eslabón del robot (brazo inferior).
    g = p["g"] # Aceleración debida a la gravedad (m/s^2).

    # Calculamos los términos de la matriz de gravedad G(q) del robot 2R usando las ecuaciones derivadas de la dinámica del robot.
    G1 = (
        (m1 * lc1 + m2 * l1) * g * np.cos(q1) + m2 * lc2 * g * np.cos(q1 + q2) # Calculamos el torque necesario para compensar la gravedad en la primera articulación del robot 2R, considerando la influencia de ambos eslabones y sus masas.
    )

    G2 = m2 * lc2 * g * np.cos(q1 + q2) # Calculamos el torque necesario para compensar la gravedad en la segunda articulación del robot 2R, considerando la influencia del segundo eslabón y su masa.

    G = np.array([G1, G2]) # Creamos un vector G que contiene los torques necesarios para compensar la gravedad en ambas articulaciones del robot 2R.

    return G # Devolvemos el vector de gravedad G(q) del robot 2R, que es un vector de 2 elementos que representa los torques necesarios para compensar la gravedad en ambas articulaciones del robot.


# Función que calcula el vector de fricción F(q, dq) del robot 2R a partir de los ángulos articulares q, las velocidades articulares dq y los parámetros físicos p.
def friction_vector(dq, p):
    dq1, dq2 = dq # Extraemos las velocidades articulares dq1 y dq2 del vector de entrada dq.

    b1 = p["b1"] # Coeficiente de fricción viscosa de la primera articulación del robot 2R.
    b2 = p["b2"] # Coeficiente de fricción viscosa de la segunda articulación del robot 2R.

    # Calculamos el vector de fricción F(q, dq) del robot 2R usando las ecuaciones derivadas de la dinámica del robot.
    F = np.array([
        b1 * dq1,
        b2 * dq2
    ])

    return F # Devolvemos el vector de fricción F(q, dq) del robot 2R, que es un vector de 2 elementos que representa los torques necesarios para compensar la fricción viscosa en ambas articulaciones del robot.


# ============================================================
# PID controller
# ============================================================
fuzzyPID = FuzzyPID() # Instanciamos el controlador difuso PID, que ajustará las ganancias Kp, Ki y Kd en tiempo real según el error de posición y velocidad del robot.
print("Fuzzy PID controller initialized.")


# Esta funcion implementa un controlador PID con ganancias adaptativas usando un controlador difuso para ajustar Kp, Ki y Kd en tiempo real según el error de posición y velocidad del robot.
def pid_controller(t, q, dq, integral_error, p):

    global Kp, Ki, Kd # Las ganancias del controlador PID, que pueden ser adaptativas si se usa el controlador difuso.
    global lastFuzzyUpdate # El tiempo de la última actualización del controlador difuso, que se usa para limitar la frecuencia de actualización de las ganancias.
    global useFuzzyGains # Interruptor que decide si el bloque difuso ajusta Kp, Ki, Kd (True) o si se usan las ganancias base fijas, es decir, un PID clásico (False).
    global useGravityFF # Interruptor que decide si se suma el feedforward de gravedad G(qd) al torque.

    qd, dqd, pd = joint_reference(t, p) # Obtenemos los ángulos articulares deseados qd, las velocidades articulares deseadas dqd y la posición deseada del efector final pd a partir de la trayectoria circular definida por la función joint_reference(t, p).

    # Error de posición: diferencia entre lo deseado y lo que realmente tiene el robot.
    e = qd - q
    # Error de velocidad: mide si las juntas van más rápido o más lento de lo esperado.
    de = dqd - dq

    # Actualización de las ganancias del PID usando el controlador difuso, si está activado.
    if useFuzzyGains and (t - lastFuzzyUpdate) >= fuzzyUpdateTime:

        lastFuzzyUpdate = t # Actualizamos el tiempo de la última actualización del controlador difuso.
        eNorm1 = np.clip(e[0]/0.20,-1,1) # Normalizamos el error de posición de la primera articulación para que esté en el rango [-1, 1] y lo pasamos al controlador difuso.
        deNorm1 = np.clip(de[0]/0.50,-1,1) # Normalizamos el error de velocidad de la primera articulación para que esté en el rango [-1, 1] y lo pasamos al controlador difuso.

        eNorm2 = np.clip(e[1]/0.20, -1, 1) # Normalizamos el error de posición de la segunda articulación para que esté en el rango [-1, 1] y lo pasamos al controlador difuso.
        deNorm2 = np.clip(de[1]/0.50, -1, 1) # Normalizamos el error de velocidad de la segunda articulación para que esté en el rango [-1, 1] y lo pasamos al controlador difuso.


        # Actualizamos las ganancias del PID para la primera articulación usando el controlador difuso, que ajusta Kp, Ki y Kd en función del error de posición y velocidad normalizados.
        kp1, ki1, kd1 = fuzzyPID.updateGains(KpBase[0,0], KiBase[0,0], KdBase[0,0], eNorm1, deNorm1)
        # Actualizamos las ganancias del PID para la segunda articulación usando el controlador difuso, que ajusta Kp, Ki y Kd en función del error de posición y velocidad normalizados. 
        kp2, ki2, kd2 = fuzzyPID.updateGains(KpBase[1,1], KiBase[1,1], KdBase[1,1], eNorm2, deNorm2)

        # Nos encargamos de que las ganancias del PID no se salgan de un rango razonable, para evitar que el controlador se vuelva inestable o demasiado lento.
        kp1 = np.clip(kp1, 0.5*KpBase[0,0], 1.5*KpBase[0,0]) # Limitamos la ganancia proporcional de la primera articulación a un rango entre 0.5 y 1.5 veces su valor base.
        ki1 = np.clip(ki1, 0.5*KiBase[0,0], 2.0*KiBase[0,0]) # Limitamos la ganancia integral de la primera articulación a un rango entre 0.5 y 2.0 veces su valor base.
        kd1 = np.clip(kd1, 0.5*KdBase[0,0], 2.0*KdBase[0,0]) # Limitamos la ganancia derivativa de la primera articulación a un rango entre 0.5 y 2.0 veces su valor base.

        # Hacemos lo mismo para la segunda articulación, limitando las ganancias del PID a un rango razonable para evitar que el controlador se vuelva inestable o demasiado lento.
        kp2 = np.clip(kp2, 0.5*KpBase[1,1], 1.5*KpBase[1,1]) # Limitamos la ganancia proporcional de la segunda articulación a un rango entre 0.5 y 1.5 veces su valor base.
        ki2 = np.clip(ki2, 0.5*KiBase[1,1], 2.0*KiBase[1,1]) # Limitamos la ganancia integral de la segunda articulación a un rango entre 0.5 y 2.0 veces su valor base.
        kd2 = np.clip(kd2, 0.5*KdBase[1,1], 2.0*KdBase[1,1]) # Limitamos la ganancia derivativa de la segunda articulación a un rango entre 0.5 y 2.0 veces su valor base.

        # Actualizamos las matrices de ganancias del PID con los valores ajustados por el controlador difuso, que se usarán en la ley de control PID para calcular los torques a aplicar a las articulaciones del robot.    
        Kp = np.diag([kp1, kp2]) # Creamos la matriz de ganancias proporcionales Kp del PID, que es una matriz diagonal con los valores ajustados por el controlador difuso para cada articulación del robot.
        Ki = np.diag([ki1, ki2]) # Creamos la matriz de ganancias integrales Ki del PID, que es una matriz diagonal con los valores ajustados por el controlador difuso para cada articulación del robot.
        Kd = np.diag([kd1, kd2]) # Creamos la matriz de ganancias derivativas Kd del PID, que es una matriz diagonal con los valores ajustados por el controlador difuso para cada articulación del robot.

    # Parte integral: acumula error para reducir residuo permanente.
    # Acumulamos el error de posición e multiplicamos por el tiempo de muestreo Ts para aproximar la integral del error a lo largo del tiempo, 
    # que se usará en la ley de control PID para calcular los torques a aplicar a las articulaciones del robot.
    integral_error += e * Ts 

    # Limitamos la integral del error para evitar que se acumule demasiado y cause saturación o inestabilidad en el controlador PID.

    integral_error = np.clip(integral_error, -integral_limit, integral_limit)

    # Ley PID: calcula el torque que se aplicará a cada articulación.
    # El feedforward de gravedad es una mejora que original.py no tenia;
    # se puede desactivar (useGravityFF=False) para replicar esa ley de control.
    tau = Kp @ e + Kd @ de + Ki @ integral_error

    # Si está activado, sumamos el feedforward de gravedad G(qd) al torque calculado por la ley PID, para compensar la influencia de la gravedad en las articulaciones del robot y mejorar el seguimiento de la trayectoria deseada.
    if useGravityFF:
        # Calculamos el vector de gravedad G(qd) del robot 2R a partir de los ángulos articulares deseados qd y los parámetros físicos p, 
        # que representa los torques necesarios para compensar la gravedad en ambas articulaciones del robot.
        G_ff = gravity_vector(qd, p) 
        # Sumamos el feedforward de gravedad G(qd) al torque calculado por la ley PID, para compensar la influencia de la 
        # gravedad en las articulaciones del robot y mejorar el seguimiento de la trayectoria deseada.
        tau = tau + G_ff 

    # Devolvemos el torque calculado por la ley PID, la integral del error actualizada, los ángulos articulares deseados qd, las velocidades articulares 
    # deseadas dqd y la posición deseada del efector final pd a lo largo de la trayectoria circular definida por la función joint_reference(t, p).
    return tau, integral_error, qd, dqd, pd 


# ============================================================
# State-space dynamic model with PID controller
# ============================================================

tauHistory = [] # Lista global que almacena los torques calculados por el controlador PID a lo largo de la simulación, para poder graficarlos y analizarlos después.

# Esta función implementa el modelo dinámico del robot 2R en el espacio de estados, que incluye la ley de control PID para calcular los torques a aplicar a las articulaciones del robot en función del error de posición y velocidad.
def robot_dynamics_pid(t, x, p):
    """
    State vector:
        x = [q1, q2, dq1, dq2, int_e1, int_e2]
    """
    global tauHistory # Lista global que almacena los torques calculados por el controlador PID a lo largo de la simulación, para poder graficarlos y analizarlos después.

    q = x[0:2] # Extraemos los ángulos articulares q1 y q2 del vector de estado x, que representa la posición actual de las articulaciones del robot 2R.
    dq = x[2:4] # Extraemos las velocidades articulares dq1 y dq2 del vector de estado x, que representa la velocidad actual de las articulaciones del robot 2R.
    integral_error = x[4:6] # Extraemos la integral del error de posición int_e1 y int_e2 del vector de estado x, que representa la acumulación del error de posición a lo largo del tiempo para cada articulación del robot 2R.

    # Calculamos el torque que se aplicará a cada articulación del robot 2R usando la ley de control PID, que toma en cuenta el error de posición, el error de velocidad y la integral del error de posición acumulada a lo largo del tiempo.
    tau, integral_error_new, qd, dqd, pd = pid_controller(
        t, q, dq, integral_error, p
    )

    tauHistory.append(tau.copy()) # Aquí guardamos el torque calculado por la ley de control PID en la lista global tauHistory, para poder graficarlo y analizarlo después.

    # Con esos torques, el modelo dinámico calcula cómo acelera el robot.
    M = inertia_matrix(q, p) # Calculamos la matriz de inercia M(q) del robot 2R a partir de los ángulos articulares q y los parámetros físicos p, que relaciona las aceleraciones articulares con los torques aplicados a las articulaciones.
    C = coriolis_matrix(q, dq, p) # Calculamos la matriz de Coriolis C(q, dq) del robot 2R a partir de los ángulos articulares q, las velocidades articulares dq y los parámetros físicos p.
    G = gravity_vector(q, p) # Calculamos el vector de gravedad G(q) del robot 2R a partir de los ángulos articulares q y los parámetros físicos p.
    F = friction_vector(dq, p) # Calculamos el vector de fricción F(dq) del robot 2R a partir de las velocidades articulares dq y los parámetros físicos p.

    # Calculamos las aceleraciones articulares ddq del robot 2R resolviendo el sistema de ecuaciones dinámicas M(q) * ddq + C(q, dq) * dq + G(q) + F(dq) = tau, 
    # que relaciona los torques aplicados a las articulaciones con las aceleraciones articulares resultantes.
    ddq = np.linalg.solve(M, tau - C @ dq - G - F) 

    dx = np.zeros(6) # Creamos un vector de estado dx que representa la derivada del vector de estado x, que contiene las velocidades articulares y la integral del error de posición acumulada a lo largo del tiempo para cada articulación del robot 2R.
    dx[0:2] = dq # La derivada de los ángulos articulares q1 y q2 es igual a las velocidades articulares dq1 y dq2, que representan cómo cambian los ángulos articulares a lo largo del tiempo.
    dx[2:4] = ddq # La derivada de las velocidades articulares dq1 y dq2 es igual a las aceleraciones articulares ddq1 y ddq2, que representan cómo cambian las velocidades articulares a lo largo del tiempo.

    # Continuous approximation of integral state
    e = qd - q # Calculamos el error de posición e como la diferencia entre los ángulos articulares deseados qd y los ángulos articulares actuales q, que representa cuánto se ha desviado el robot 2R de la trayectoria deseada a lo largo del tiempo.
    dx[4:6] = e # La derivada de la integral del error de posición es igual al error de posición e.

    return dx # Devolvemos el vector de estado dx que representa la derivada del vector de estado x, que contiene las velocidades articulares y la integral del error de posición acumulada a lo largo del tiempo para cada articulación del robot 2R.


# ============================================================
# Simulation parameters
# ============================================================

Ts = 0.001 # Tiempo de muestreo (s) para la simulación, que determina la frecuencia con la que se actualizan los estados del robot 2R y se calculan los torques aplicados a las articulaciones.
Tf = 8 # Tiempo final (s) de la simulación, que determina la duración total de la simulación del robot 2R siguiendo la trayectoria deseada.
t_eval = np.arange(0.0, Tf + Ts, Ts) # Vector de tiempos en los que se evaluará la simulación, que va desde 0 hasta Tf con un paso de Ts, y se usará para almacenar los resultados de la simulación en cada instante de tiempo.


# ============================================================
# run_simulation: ejecuta una simulación completa con un
# controlador dado (PID clásico o PID + Difuso) y devuelve
# todas las señales necesarias para comparar.
# ============================================================

def run_simulation(use_fuzzy, label, use_gravity_ff=None):

    # Variables globales que almacenan las ganancias del controlador PID, el tiempo de la última actualización del 
    # controlador difuso, la lista de torques calculados por el controlador PID a lo largo de la simulación, y los 
    # interruptores que deciden si se usan ganancias adaptativas y si se suma el feedforward de gravedad al torque calculado por la ley de control PID.
    global Kp, Ki, Kd, lastFuzzyUpdate, tauHistory, useFuzzyGains, useGravityFF 

    # Por defecto, el feedforward de gravedad va ligado a si usamos difuso o no:
    # PID clasico (original.py) = sin feedforward; PID+Difuso = con feedforward.
    # Se puede forzar explicitamente pasando use_gravity_ff=True/False.
    if use_gravity_ff is None:
        use_gravity_ff = use_fuzzy # Aquí se decide si se usa el feedforward de gravedad según si se está usando el controlador difuso o no.

    # Reiniciamos el estado adaptativo para que ambas simulaciones
    # arranquen exactamente en las mismas condiciones.
    useFuzzyGains = use_fuzzy # Aquí se decide si se usan ganancias adaptativas según si se está usando el controlador difuso o no.
    useGravityFF = use_gravity_ff # Aquí se decide si se suma el feedforward de gravedad al torque calculado por la ley de control PID según si se está usando el controlador difuso o no.
    Kp = KpBase.copy() # Reiniciamos las ganancias proporcionales para Kp del controlador PID a sus valores base, que son fijos y no adaptativos, para que ambas simulaciones arranquen exactamente en las mismas condiciones.
    Ki = KiBase.copy() # Reiniciamos las ganancias integrales para Ki del controlador PID a sus valores base, que son fijos y no adaptativos, para que ambas simulaciones arranquen exactamente en las mismas condiciones.
    Kd = KdBase.copy() # Reiniciamos las ganancias derivativas para Kd del controlador PID a sus valores base, que son fijos y no adaptativos, para que ambas simulaciones arranquen exactamente en las mismas condiciones.
    lastFuzzyUpdate = -np.inf # Reiniciamos el tiempo de la última actualización del controlador difuso a -infinito, para que la primera actualización ocurra inmediatamente al inicio de la simulación.
    tauHistory = [] # Reiniciamos la lista de torques calculados por el controlador PID a lo largo de la simulación, para que ambas simulaciones arranquen exactamente en las mismas condiciones.

    # Condición inicial cercana a la referencia inicial.
    # Obtenemos los ángulos articulares deseados qd0, las velocidades articulares deseadas dqd0 y la posición deseada del efector 
    # final pd0 a partir de la trayectoria circular definida por la función joint_reference(t, p) en el tiempo t=0.0, que representa 
    # el estado inicial del robot 2R siguiendo la trayectoria deseada.
    qd0, dqd0, pd0 = joint_reference(0.0, params) 

    # Creamos el vector de estado inicial x0 que contiene los ángulos articulares deseados qd0, las velocidades articulares deseadas dqd0 y la 
    # integral del error de posición inicializada en cero, que representa el estado inicial del robot 2R siguiendo la trayectoria deseada.
    x0 = np.array([
        qd0[0], # Extraemos el ángulo articular deseado qd0[0] de la primera articulación del robot 2R y lo almacenamos en el vector de estado inicial x0.
        qd0[1], # Extraemos el ángulo articular deseado qd0[1] de la segunda articulación del robot 2R y lo almacenamos en el vector de estado inicial x0.
        0.0, # Inicializamos la integral del error de velocidad de la primera articulación del robot 2R en cero y lo almacenamos en el vector de estado inicial x0.
        0.0, # Inicializamos la integral del error de velocidad de la segunda articulación del robot 2R en cero y lo almacenamos en el vector de estado inicial x0.
        0.0, # Inicializamos la integral del error de torque de la primera articulación del robot 2R en cero y lo almacenamos en el vector de estado inicial x0.
        0.0  # Inicializamos la integral del error de torque de la segunda articulación del robot 2R en cero y lo almacenamos en el vector de estado inicial x0.
    ])
    
    # Simulamos el sistema dinámico del robot 2R con el controlador PID usando la función solve_ivp de SciPy, que resuelve el sistema de ecuaciones diferenciales 
    # ordinarias (ODE) definido por la función robot_dynamics_pid(t, x, p) en el intervalo de tiempo [0, Tf] con el vector de estado inicial x0 y los parámetros físicos p.
    solution = solve_ivp(
        fun=lambda t, x: robot_dynamics_pid(t, x, params), # Definimos la función que representa el sistema dinámico del robot 2R con el controlador PID, que toma como entrada el tiempo t, el vector de estado x y los parámetros físicos p, y devuelve la derivada del vector de estado dx.
        t_span=(0.0, Tf), # Definimos el intervalo de tiempo de la simulación desde 0 hasta Tf, que representa la duración total de la simulación del robot 2R siguiendo la trayectoria deseada.
        y0=x0, # Definimos el vector de estado inicial de la simulación.
        t_eval=t_eval, # Definimos los puntos de evaluación del tiempo de la simulación.
        method="RK45", # Definimos el método de integración numérica. en este caso, el método Runge-Kutta de orden 5(4) (RK45), que es un método explícito de paso variable y control de error para resolver ODEs.
        rtol=1e-8, # Definimos la tolerancia relativa para el control de error.
        atol=1e-10 # Definimos la tolerancia absoluta para el control de error.
    )

    t_sol = solution.t # Obtenemos el vector de tiempos en los que se evaluó la simulación, que representa los instantes de tiempo en los que se almacenaron los resultados de la simulación del robot 2R siguiendo la trayectoria deseada.

    q_sol = np.vstack((solution.y[0, :], solution.y[1, :])).T # Obtenemos la matriz de ángulos articulares q_sol del robot 2R a partir de los resultados de la simulación, que contiene los ángulos articulares q1 y q2 en cada instante de tiempo evaluado.
    dq_sol = np.vstack((solution.y[2, :], solution.y[3, :])).T # Obtenemos la matriz de velocidades articulares dq_sol del robot 2R a partir de los resultados de la simulación, que contiene las velocidades articulares dq1 y dq2 en cada instante de tiempo evaluado.

    N = len(t_sol) # Obtenemos el número de puntos de tiempo en los que se evaluó la simulación, que representa la cantidad de instantes de tiempo en los que se almacenaron los resultados de la simulación del robot 2R siguiendo la trayectoria deseada.
    print(f"Simulation completed for {label}. Total points: {N}") 

    qd_arr = np.zeros((N, 2)) # Obtenemos la matriz de ángulos articulares deseados qd_arr del robot 2R, que contiene los ángulos articulares q1 y q2 deseados en cada instante de tiempo evaluado.
    dqd_arr = np.zeros((N, 2)) # Obtenemos la matriz de velocidades articulares deseadas dqd_arr del robot 2R, que contiene las velocidades articulares dq1 y dq2 deseadas en cada instante de tiempo evaluado.
    p_ref_arr = np.zeros((N, 2)) # Obtenemos la matriz de posiciones cartesianas deseadas p_ref_arr del robot 2R, que contiene las coordenadas x e y deseadas en cada instante de tiempo evaluado.
    p_real_arr = np.zeros((N, 2)) # Obtenemos la matriz de posiciones cartesianas reales p_real_arr del robot 2R, que contiene las coordenadas x e y reales en cada instante de tiempo evaluado.
    tau_arr = np.zeros((N, 2)) # Obtenemos la matriz de momentos articulares tau_arr del robot 2R, que contiene los momentos articulares tau1 y tau2 en cada instante de tiempo evaluado.
    error_q_arr = np.zeros((N, 2)) # Obtenemos la matriz de errores en los ángulos articulares error_q_arr del robot 2R, que contiene los errores en q1 y q2 en cada instante de tiempo evaluado.
    error_xy_arr = np.zeros((N, 2)) # Obtenemos la matriz de errores en las posiciones cartesianas error_xy_arr del robot 2R, que contiene los errores en x e y en cada instante de tiempo evaluado.

    integral_error_dummy = np.zeros(2) # Obtenemos el vector de errores integrales dummy para el controlador PID.

    # Nota: como useFuzzyGains ya quedó fijo arriba, este recorrido
    # solo recalcula qd/dqd/p_ref/p_real/tau para graficar; no vuelve
    # a cambiar el modo de ganancias.

    # Recorremos todos los puntos de tiempo en los que se evaluó la simulación para calcular las señales de referencia, las posiciones reales, los torques aplicados y los errores en cada instante de tiempo.
    for k in range(N):
        # Obtenemos los ángulos articulares deseados qd_arr[k, :], las velocidades articulares deseadas dqd_arr[k, :] y la posición deseada del efector final p_ref_arr[k, :] a partir de la trayectoria 
        # circular definida por la función joint_reference(t_sol[k], params) en el instante de tiempo t_sol[k].
        qd_arr[k, :], dqd_arr[k, :], p_ref_arr[k, :] = joint_reference(t_sol[k], params)
        # Obtenemos la posición real del efector final p_real_arr[k, :] a partir de los ángulos articulares q_sol[k, :] usando la función forward_kinematics_2r(q_sol[k, :], params), que calcula las 
        # coordenadas cartesianas x e y del efector final del robot 2R en función de los ángulos articulares.
        p_real_arr[k, :] = forward_kinematics_2r(q_sol[k, :], params)

        # Calculamos el error en los ángulos articulares error_q_arr[k, :] como la diferencia entre los ángulos articulares deseados qd_arr[k, :] y los ángulos articulares 
        # reales q_sol[k, :], que representa cuánto se ha desviado el robot 2R de la trayectoria deseada en términos de sus articulaciones.
        error_q_arr[k, :] = qd_arr[k, :] - q_sol[k, :] 
        # Calculamos el error en las posiciones cartesianas error_xy_arr[k, :] como la diferencia entre las posiciones cartesianas deseadas p_ref_arr[k, :] y las posiciones cartesianas
        # reales p_real_arr[k, :], que representa cuánto se ha desviado el robot 2R de la trayectoria deseada en términos de su efector final.
        error_xy_arr[k, :] = p_ref_arr[k, :] - p_real_arr[k, :]

        # Calculamos el torque que se aplicará a cada articulación del robot 2R usando la ley de control PID, que toma en cuenta el error de posición, el error de velocidad y la integral del error de posición acumulada a lo largo del tiempo.
        tau_arr[k, :], _, _, _, _ = pid_controller(
            t_sol[k],
            q_sol[k, :],
            dq_sol[k, :],
            integral_error_dummy,
            params
        )

    # Calculamos el error cuadrático medio (RMSE) para los ángulos articulares q1 y q2, las posiciones cartesianas x e y, y el error cartesiano total, así como los valores máximos de los torques 
    # tau1 y tau2 aplicados a las articulaciones del robot 2R durante la simulación.
    rmse = {
        "q1": np.sqrt(np.mean(error_q_arr[:, 0] ** 2)), # Calculamos el error cuadrático medio (RMSE) para el ángulo articular q1 como la raíz cuadrada de la media de los errores al cuadrado en q1 a lo largo de toda la simulación.
        "q2": np.sqrt(np.mean(error_q_arr[:, 1] ** 2)), # Calculamos el error cuadrático medio (RMSE) para el ángulo articular q2 como la raíz cuadrada de la media de los errores al cuadrado en q2 a lo largo de toda la simulación.
        "x": np.sqrt(np.mean(error_xy_arr[:, 0] ** 2)), # Calculamos el error cuadrático medio (RMSE) para la posición cartesianas x como la raíz cuadrada de la media de los errores al cuadrado en x a lo largo de toda la simulación.
        "y": np.sqrt(np.mean(error_xy_arr[:, 1] ** 2)), # Calculamos el error cuadrático medio (RMSE) para la posición cartesianas y como la raíz cuadrada de la media de los errores al cuadrado en y a lo largo de toda la simulación.
        "xy": np.sqrt(np.mean(np.sum(error_xy_arr ** 2, axis=1))), # Calculamos el error cuadrático medio (RMSE) para la posición cartesiana total como la raíz cuadrada de la media de la suma de los errores al cuadrado en x e y a lo largo de toda la simulación.
        "tau1_max": np.max(np.abs(tau_arr[:, 0])), # Calculamos el valor máximo del torque aplicado a la articulación 1 como el máximo de los valores absolutos del torque en la articulación 1 a lo largo de toda la simulación.
        "tau2_max": np.max(np.abs(tau_arr[:, 1])), # Calculamos el valor máximo del torque aplicado a la articulación 2 como el máximo de los valores absolutos del torque en la articulación 2 a lo largo de toda la simulación.
    }

    print("============================================================")
    print(f"2R ROBOT TRAJECTORY TRACKING - {label}") # Imprimimos un encabezado que indica que se está evaluando el seguimiento de trayectoria del robot 2R con el controlador especificado por la etiqueta label.
    print("============================================================")
    print(f"Sampling time              = {Ts:.6f} s") # Imprimimos el tiempo de muestreo.
    print(f"Final time                 = {Tf:.6f} s") # Imprimimos el tiempo final.
    print(f"RMSE q1                    = {rmse['q1']:.6f} rad") # Imprimimos el error cuadrático medio (RMSE) para el ángulo articular q1.
    print(f"RMSE q2                    = {rmse['q2']:.6f} rad") # Imprimimos el error cuadrático medio (RMSE) para el ángulo articular q2.
    print(f"RMSE x                     = {rmse['x']:.6f} m") # Imprimimos el error cuadrático medio (RMSE) para la posición cartesianas x.
    print(f"RMSE y                     = {rmse['y']:.6f} m") # Imprimimos el error cuadrático medio (RMSE) para la posición cartesianas y.
    print(f"RMSE Cartesian             = {rmse['xy']:.6f} m") # Imprimimos el error cuadrático medio (RMSE) para la posición cartesiana total.
    print(f"Max |tau1|                 = {rmse['tau1_max']:.6f} N m") # Imprimimos el valor máximo del torque aplicado a la articulación 1.
    print(f"Max |tau2|                 = {rmse['tau2_max']:.6f} N m") # Imprimimos el valor máximo del torque aplicado a la articulación 2.
    print("============================================================")

    # Devolvemos un diccionario con todas las señales y métricas calculadas durante la simulación, que se usarán para comparar el desempeño del controlador PID clásico y el controlador PID + Difuso.
    return {
        "label": label, # Devolvemos la etiqueta del controlador usado en la simulación.
        "t": t_sol, # Devolvemos el vector de tiempos en los que se evaluó la simulación.
        "q": q_sol, # Devolvemos la matriz de ángulos articulares q_sol del robot 2R.
        "dq": dq_sol, # Devolvemos la matriz de velocidades articulares dq_sol del robot 2R.
        "qd": qd_arr, # Devolvemos la matriz de ángulos articulares deseados qd_arr del robot 2R.
        "p_ref": p_ref_arr, # Devolvemos la matriz de posiciones cartesianas deseadas p_ref_arr del robot 2R.
        "p_real": p_real_arr, # Devolvemos la matriz de posiciones cartesianas reales p_real_arr del robot 2R.
        "tau": tau_arr, # Devolvemos la matriz de momentos articulares tau_arr del robot 2R.
        "error_q": error_q_arr, # Devolvemos la matriz de errores en los ángulos articulares error_q_arr del robot 2R.
        "error_xy": error_xy_arr, # Devolvemos la matriz de errores en las posiciones cartesianas error_xy_arr del robot 2R.
        "rmse": rmse, # Devolvemos el diccionario de métricas de rendimiento RMSE.
    }


# ============================================================
# Ejecutamos los dos controladores bajo las mismas condiciones
# ============================================================

res_pid = run_simulation(
    use_fuzzy=False,
    use_gravity_ff=False,
    label="Classic PID (original code: fixed gains, no feedforward)"
)
res_fuzzy = run_simulation(
    use_fuzzy=True,
    use_gravity_ff=True,
    label="PID-Fuzzy (adaptive gains + gravity feedforward)"
)

print("============================================================")
print("COMPARISON: PID vs. PID-FUZZY")
print("============================================================")
print(f"{'Metrica':<28}{'PID':>15}{'PID-Fuzzy':>15}")
print(f"{'RMSE q1 [rad]':<28}{res_pid['rmse']['q1']:>15.6f}{res_fuzzy['rmse']['q1']:>15.6f}")
print(f"{'RMSE q2 [rad]':<28}{res_pid['rmse']['q2']:>15.6f}{res_fuzzy['rmse']['q2']:>15.6f}")
print(f"{'RMSE x [m]':<28}{res_pid['rmse']['x']:>15.6f}{res_fuzzy['rmse']['x']:>15.6f}")
print(f"{'RMSE y [m]':<28}{res_pid['rmse']['y']:>15.6f}{res_fuzzy['rmse']['y']:>15.6f}")
print(f"{'RMSE cartesiano [m]':<28}{res_pid['rmse']['xy']:>15.6f}{res_fuzzy['rmse']['xy']:>15.6f}")
print(f"{'Max |tau1| [N m]':<28}{res_pid['rmse']['tau1_max']:>15.6f}{res_fuzzy['rmse']['tau1_max']:>15.6f}")
print(f"{'Max |tau2| [N m]':<28}{res_pid['rmse']['tau2_max']:>15.6f}{res_fuzzy['rmse']['tau2_max']:>15.6f}")
print("============================================================")


# ============================================================
# Plots: referencia, PID y PID+Difuso siempre en la misma gráfica
# ============================================================

# --- Trayectoria cartesiana del efector final ---
plt.figure(figsize=(6, 6))
plt.plot(res_pid["p_ref"][:, 0], res_pid["p_ref"][:, 1], "k--", linewidth=2, label="Reference")
plt.plot(res_pid["p_real"][:, 0], res_pid["p_real"][:, 1], linewidth=1.8, label="PID")
plt.plot(res_fuzzy["p_real"][:, 0], res_fuzzy["p_real"][:, 1], linewidth=1.8, label="PID-Fuzzy")
plt.xlabel("x [m]")
plt.ylabel("y [m]")
plt.title("End-Effector Trajectory Tracking: Reference vs PID vs PID-Fuzzy")
plt.axis("equal")
plt.grid(True)
plt.legend()
plt.tight_layout()
plt.show()


# --- Posición articular q1 ---
plt.figure(figsize=(10, 5))
plt.plot(res_pid["t"], res_pid["qd"][:, 0], "k--", linewidth=2, label=r"$q_{1d}(t)$ reference")
plt.plot(res_pid["t"], res_pid["q"][:, 0], linewidth=1.5, label=r"$q_1(t)$ PID")
plt.plot(res_fuzzy["t"], res_fuzzy["q"][:, 0], linewidth=1.5, label=r"$q_1(t)$ PID-Fuzzy")
plt.xlabel("Time [s]")
plt.ylabel("Joint position [rad]")
plt.title("Joint 1 Position Tracking: Reference vs PID vs PID-Fuzzy")
plt.grid(True)
plt.legend()
plt.tight_layout()
plt.show()


# --- Posición articular q2 ---
plt.figure(figsize=(10, 5))
plt.plot(res_pid["t"], res_pid["qd"][:, 1], "k--", linewidth=2, label=r"$q_{2d}(t)$ reference")
plt.plot(res_pid["t"], res_pid["q"][:, 1], linewidth=1.5, label=r"$q_2(t)$ PID")
plt.plot(res_fuzzy["t"], res_fuzzy["q"][:, 1], linewidth=1.5, label=r"$q_2(t)$ PID-Fuzzy")
plt.xlabel("Time [s]")
plt.ylabel("Joint position [rad]")
plt.title("Joint 2 Position Tracking: Reference vs PID vs PID-Fuzzy")
plt.grid(True)
plt.legend()
plt.tight_layout()
plt.show()


# --- Error articular (q1 y q2) ---
plt.figure(figsize=(10, 5))
plt.plot(res_pid["t"], res_pid["error_q"][:, 0], linewidth=1.5, label=r"$e_{q1}(t)$ PID")
plt.plot(res_fuzzy["t"], res_fuzzy["error_q"][:, 0], linewidth=1.5, label=r"$e_{q1}(t)$ PID-Fuzzy")
plt.plot(res_pid["t"], res_pid["error_q"][:, 1], linewidth=1.5, label=r"$e_{q2}(t)$ PID")
plt.plot(res_fuzzy["t"], res_fuzzy["error_q"][:, 1], linewidth=1.5, label=r"$e_{q2}(t)$ PID-Fuzzy")
plt.xlabel("Time [s]")
plt.ylabel("Joint error [rad]")
plt.title("Joint Tracking Error: PID vs PID-Fuzzy")
plt.grid(True)
plt.legend()
plt.tight_layout()
plt.show()


# --- Error cartesiano (x, y) ---
plt.figure(figsize=(10, 5))
plt.plot(res_pid["t"], res_pid["error_xy"][:, 0], linewidth=1.5, label=r"$e_x(t)$ PID")
plt.plot(res_fuzzy["t"], res_fuzzy["error_xy"][:, 0], linewidth=1.5, label=r"$e_x(t)$ PID-Fuzzy")
plt.plot(res_pid["t"], res_pid["error_xy"][:, 1], linewidth=1.5, label=r"$e_y(t)$ PID")
plt.plot(res_fuzzy["t"], res_fuzzy["error_xy"][:, 1], linewidth=1.5, label=r"$e_y(t)$ PID-Fuzzy")
plt.xlabel("Time [s]")
plt.ylabel("Cartesian error [m]")
plt.title("Cartesian Tracking Error: PID vs PID-Fuzzy")
plt.grid(True)
plt.legend()
plt.tight_layout()
plt.show()


# --- Torques de control ---
plt.figure(figsize=(10, 5))
plt.plot(res_pid["t"], res_pid["tau"][:, 0], linewidth=1.5, label=r"$\tau_1(t)$ PID")
plt.plot(res_fuzzy["t"], res_fuzzy["tau"][:, 0], linewidth=1.5, label=r"$\tau_1(t)$ PID-Fuzzy")
plt.plot(res_pid["t"], res_pid["tau"][:, 1], linewidth=1.5, label=r"$\tau_2(t)$ PID")
plt.plot(res_fuzzy["t"], res_fuzzy["tau"][:, 1], linewidth=1.5, label=r"$\tau_2(t)$ PID-Fuzzy")
plt.xlabel("Time [s]")
plt.ylabel("Torque [N m]")
plt.title("Control Torques: PID vs PID-Fuzzy")
plt.grid(True)
plt.legend()
plt.tight_layout()
plt.show()

# Variables usadas por la sección de PyBullet (usa la corrida con difuso).
t = res_fuzzy["t"]
q = res_fuzzy["q"]

# ============================================================
# PyBullet visualization with TwoJointRobot_w_fixedJoints
# ============================================================

def create_two_joint_robot_visual():
    if p is None or pybullet_data is None:
        raise ImportError(
            "PyBullet no está instalado. Ejecuta: pip install pybullet"
        )

    # Esta parte solo construye la escena 3D para ver el robot en PyBullet.
    data_path = pybullet_data.getDataPath()
    p.setAdditionalSearchPath(data_path)
    p.resetSimulation()
    p.setGravity(0.0, 0.0, 0.0)
    p.setRealTimeSimulation(0)
    p.configureDebugVisualizer(p.COV_ENABLE_GUI, 0)

    ground_collision = p.createCollisionShape(
        shapeType=p.GEOM_BOX,
        halfExtents=[5.0, 5.0, 0.01],
    )
    ground_visual = p.createVisualShape(
        shapeType=p.GEOM_BOX,
        halfExtents=[5.0, 5.0, 0.01],
        rgbaColor=[0.85, 0.85, 0.85, 1.0],
    )
    p.createMultiBody(
        baseMass=0.0,
        baseCollisionShapeIndex=ground_collision,
        baseVisualShapeIndex=ground_visual,
        basePosition=[0.0, 0.0, -0.01],
    )

    project_dir = os.path.dirname(os.path.abspath(__file__))
    robot_urdf = os.path.join(
        project_dir,
        "assets",
        "two_joint_robot",
        "TwoJointRobot_w_fixedJoints.urdf",
    )

    if not os.path.exists(robot_urdf):
        raise FileNotFoundError(
            "No se encontró TwoJointRobot_w_fixedJoints.urdf en assets/two_joint_robot."
        )

    runtime_assets_root = os.path.join(tempfile.gettempdir(), "two_joint_robot_runtime")
    os.makedirs(runtime_assets_root, exist_ok=True)
    runtime_robot_urdf = os.path.join(
        runtime_assets_root,
        "TwoJointRobot_w_fixedJoints.urdf",
    )
    shutil.copyfile(robot_urdf, runtime_robot_urdf)

    robot_id = p.loadURDF(
        runtime_robot_urdf,
        basePosition=[0.0, 0.0, 0.078],
        baseOrientation=p.getQuaternionFromEuler([0.0, -np.pi / 2.0, 0.0]),
        useFixedBase=True,
        flags=p.URDF_USE_INERTIA_FROM_FILE,
    )

    p.resetDebugVisualizerCamera(
        cameraDistance=2.3,
        cameraYaw=40,
        cameraPitch=-20,
        cameraTargetPosition=[0.0, 0.0, 0.078],
    )

    return robot_id


def animate_with_two_joint_robot(t, q):
    if p is None:
        print("PyBullet no está instalado; se omite la animación con TwoJointRobot.")
        return

    if p.isConnected():
        p.disconnect()

    p.connect(p.GUI)
    p.setTimeStep(Ts)
    p.setPhysicsEngineParameter(fixedTimeStep=Ts, numSubSteps=1)

    robot_id = create_two_joint_robot_visual()

    # En el modelo de Bullet, las juntas móviles están en los índices 0 y 3.
    revolute_joint_indices = [
        joint_idx
        for joint_idx in range(p.getNumJoints(robot_id))
        if p.getJointInfo(robot_id, joint_idx)[2] == p.JOINT_REVOLUTE
    ]

    if len(revolute_joint_indices) < 2:
        raise RuntimeError("No se encontraron dos juntas revolutas en TwoJointRobot.")

    joint_1_idx, joint_2_idx = revolute_joint_indices[:2]

    q1_limits = (-3.0, 3.0)
    q2_limits = (-3.0, 3.0)

    # Inicializamos todas las juntas en cero para arrancar desde una postura neutra.
    for joint_idx in range(p.getNumJoints(robot_id)):
        p.resetJointState(robot_id, joint_idx, 0.0)

    for k in range(len(t)):
        # Limitamos los ángulos para mantener el robot dentro de un rango razonable.
        q1_cmd = float(np.clip(q[k, 0], q1_limits[0], q1_limits[1]))
        q2_cmd = float(np.clip(q[k, 1], q2_limits[0], q2_limits[1]))
        p.resetJointState(robot_id, joint_1_idx, q1_cmd)
        p.resetJointState(robot_id, joint_2_idx, q2_cmd)
        p.stepSimulation()
        time.sleep(Ts)

    p.disconnect()


animate_with_two_joint_robot(t, q)
