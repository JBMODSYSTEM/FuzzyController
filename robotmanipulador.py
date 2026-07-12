import os
import shutil
import tempfile
import time
# from controllers import fuzzyPID

import numpy as np
from scipy.integrate import solve_ivp
import matplotlib.pyplot as plt

from controllers.fuzzy_controller import FuzzyPID

try:
    import pybullet as p
    import pybullet_data
except ImportError:  # pragma: no cover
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
    "m1": 1.00,
    "m2": 0.80,

    "l1": 1.00,
    "l2": 0.80,

    "lc1": 0.50,
    "lc2": 0.40,

    "I1": 0.083,
    "I2": 0.043,


    "b1": 0.05,
    "b2": 0.05,

    "g": 9.81
}

# ============================================================
# PID gains
# ============================================================

KpBase = np.diag([120.0, 80.0])
KdBase = np.diag([25.0, 18.0])
KiBase = np.diag([20.0, 12.0])

# Ganancias adaptativas (inicialmente iguales a las nominales)

Kp = KpBase.copy()
Ki = KiBase.copy()
Kd = KdBase.copy()

# Tiempo entre actualizaciones del controlador difuso (s)
fuzzyUpdateTime = 0.01

# Ultima actualización del controlador difuso (s)
lastFuzzyUpdate = -np.inf

integral_limit = np.array([2.0, 2.0])

# Interruptor que decide si el bloque difuso ajusta Kp, Ki, Kd (True)
# o si se usan las ganancias base fijas, es decir, un PID clásico (False).
useFuzzyGains = True

# Interruptor que decide si se suma el feedforward de gravedad G(qd) al torque.
# El original.py que entregaste al docente NO tenia este termino, por lo que
# para replicar exactamente esa ley de control lo dejamos en False en esa corrida.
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
        facInterpolacion = tsiclo/tlado
        posicion = P1 + facInterpolacion*(P2-P1)
        velocidad = (P2 - P1) / tlado
    elif tsiclo < 2*tlado:
        # Esto significa que el efector final del robot está recorriendo el segundo lado del cuadrado, desde P2 hasta P3.
        facInterpolacion = (tsiclo-tlado)/(tlado)
        posicion = P2 + facInterpolacion*(P3-P2)
        velocidad = (P3 - P2) / tlado
    elif tsiclo < 3*tlado:
        # Esto significa que el efector final del robot está recorriendo el tercer lado del cuadrado, desde P3 hasta P4.
        facInterpolacion = (tsiclo-2*tlado)/(tlado)
        posicion = P3 + facInterpolacion*(P4-P3)
        velocidad = (P4 - P3) / tlado
    else:
        # Esto significa que el efector final del robot está recorriendo el cuarto lado del cuadrado, desde P4 hasta P1.
        facInterpolacion = (tsiclo-3*tlado)/(tlado)
        posicion = P4 + facInterpolacion*(P1-P4)
        velocidad = (P1 - P4) / tlado
    
    xd= posicion[0]
    yd= posicion[1]

    dxd= velocidad[0]
    dyd= velocidad[1]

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

    xd, yd, dxd, dyd = triangular_reference(t, p)
    # xd, yd, dxd, dyd = cuadratic_reference(t, p) 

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
    C21 = -h * dq1
    C22 = 0.0

    C = np.array([
        [C11, C12],
        [C21, C22]
    ])

    return C


def gravity_vector(q, p):
    q1, q2 = q

    m1 = p["m1"]
    m2 = p["m2"]
    l1 = p["l1"]
    lc1 = p["lc1"]
    lc2 = p["lc2"]
    g = p["g"]

    G1 = (
        (m1 * lc1 + m2 * l1) * g * np.cos(q1)
        + m2 * lc2 * g * np.cos(q1 + q2)
    )

    G2 = m2 * lc2 * g * np.cos(q1 + q2)

    G = np.array([G1, G2])

    return G


def friction_vector(dq, p):
    dq1, dq2 = dq

    b1 = p["b1"]
    b2 = p["b2"]

    F = np.array([
        b1 * dq1,
        b2 * dq2
    ])

    return F


# ============================================================
# PID controller
# ============================================================
fuzzyPID = FuzzyPID()
print("Fuzzy PID controller initialized.")

def pid_controller(t, q, dq, integral_error, p):

    global Kp, Ki, Kd
    global lastFuzzyUpdate
    global useFuzzyGains
    global useGravityFF

    qd, dqd, pd = joint_reference(t, p)

    # Error de posición: diferencia entre lo deseado y lo que realmente tiene el robot.
    e = qd - q
    # Error de velocidad: mide si las juntas van más rápido o más lento de lo esperado.
    de = dqd - dq

    if useFuzzyGains and (t - lastFuzzyUpdate) >= fuzzyUpdateTime:

        lastFuzzyUpdate = t
        eNorm1 = np.clip(e[0]/0.20,-1,1)
        deNorm1 = np.clip(de[0]/0.50,-1,1)

        eNorm2 = np.clip(e[1]/0.20, -1, 1)
        deNorm2 = np.clip(de[1]/0.50, -1, 1)


        kp1, ki1, kd1 = fuzzyPID.updateGains(KpBase[0,0], KiBase[0,0], KdBase[0,0], eNorm1, deNorm1)
        kp2, ki2, kd2 = fuzzyPID.updateGains(KpBase[1,1], KiBase[1,1], KdBase[1,1], eNorm2, deNorm2)

        # Limiramos las ganancias adaptativas para que no se vuelvan negativas ni demasiado grandes.

        kp1 = np.clip(kp1, 0.5*KpBase[0,0], 1.5*KpBase[0,0])
        ki1 = np.clip(ki1, 0.5*KiBase[0,0], 2.0*KiBase[0,0])
        kd1 = np.clip(kd1, 0.5*KdBase[0,0], 2.0*KdBase[0,0])

        kp2 = np.clip(kp2, 0.5*KpBase[1,1], 1.5*KpBase[1,1])
        ki2 = np.clip(ki2, 0.5*KiBase[1,1], 2.0*KiBase[1,1])
        kd2 = np.clip(kd2, 0.5*KdBase[1,1], 2.0*KdBase[1,1])
        # Kp = KpBase * (1 + alpha * deltaKp)
    
        Kp = np.diag([kp1, kp2])
        Ki = np.diag([ki1, ki2])
        Kd = np.diag([kd1, kd2])

    # Parte integral: acumula error para reducir residuo permanente.
    integral_error += e * Ts
    integral_error = np.clip(integral_error, -integral_limit, integral_limit)

    # Ley PID: calcula el torque que se aplicará a cada articulación.
    # El feedforward de gravedad es una mejora que original.py no tenia;
    # se puede desactivar (useGravityFF=False) para replicar esa ley de control.
    tau = Kp @ e + Kd @ de + Ki @ integral_error
    if useGravityFF:
        G_ff = gravity_vector(qd, p)
        tau = tau + G_ff

    return tau, integral_error, qd, dqd, pd


# ============================================================
# State-space dynamic model with PID controller
# ============================================================

tauHistory = []

def robot_dynamics_pid(t, x, p):
    """
    State vector:
        x = [q1, q2, dq1, dq2, int_e1, int_e2]
    """
    global tauHistory

    q = x[0:2]
    dq = x[2:4]
    integral_error = x[4:6]

    tau, integral_error_new, qd, dqd, pd = pid_controller(
        t, q, dq, integral_error, p
    )

    tauHistory.append(tau.copy())

    # Con esos torques, el modelo dinámico calcula cómo acelera el robot.
    M = inertia_matrix(q, p)
    C = coriolis_matrix(q, dq, p)
    G = gravity_vector(q, p)
    F = friction_vector(dq, p)

    ddq = np.linalg.solve(M, tau - C @ dq - G - F)

    dx = np.zeros(6)
    dx[0:2] = dq
    dx[2:4] = ddq

    # Continuous approximation of integral state
    e = qd - q
    dx[4:6] = e

    return dx


# ============================================================
# Simulation parameters
# ============================================================

Ts = 0.001
Tf = 10.0
t_eval = np.arange(0.0, Tf + Ts, Ts)


# ============================================================
# run_simulation: ejecuta una simulación completa con un
# controlador dado (PID clásico o PID + Difuso) y devuelve
# todas las señales necesarias para comparar.
# ============================================================

def run_simulation(use_fuzzy, label, use_gravity_ff=None):

    global Kp, Ki, Kd, lastFuzzyUpdate, tauHistory, useFuzzyGains, useGravityFF

    # Por defecto, el feedforward de gravedad va ligado a si usamos difuso o no:
    # PID clasico (original.py) = sin feedforward; PID+Difuso = con feedforward.
    # Se puede forzar explicitamente pasando use_gravity_ff=True/False.
    if use_gravity_ff is None:
        use_gravity_ff = use_fuzzy

    # Reiniciamos el estado adaptativo para que ambas simulaciones
    # arranquen exactamente en las mismas condiciones.
    useFuzzyGains = use_fuzzy
    useGravityFF = use_gravity_ff
    Kp = KpBase.copy()
    Ki = KiBase.copy()
    Kd = KdBase.copy()
    lastFuzzyUpdate = -np.inf
    tauHistory = []

    # Condición inicial cercana a la referencia inicial.
    qd0, dqd0, pd0 = joint_reference(0.0, params)

    x0 = np.array([
        qd0[0],
        qd0[1],
        0.0,
        0.0,
        0.0,
        0.0
    ])

    solution = solve_ivp(
        fun=lambda t, x: robot_dynamics_pid(t, x, params),
        t_span=(0.0, Tf),
        y0=x0,
        t_eval=t_eval,
        method="RK45",
        rtol=1e-8,
        atol=1e-10
    )

    t_sol = solution.t

    q_sol = np.vstack((solution.y[0, :], solution.y[1, :])).T
    dq_sol = np.vstack((solution.y[2, :], solution.y[3, :])).T

    N = len(t_sol)

    qd_arr = np.zeros((N, 2))
    dqd_arr = np.zeros((N, 2))
    p_ref_arr = np.zeros((N, 2))
    p_real_arr = np.zeros((N, 2))
    tau_arr = np.zeros((N, 2))
    error_q_arr = np.zeros((N, 2))
    error_xy_arr = np.zeros((N, 2))

    integral_error_dummy = np.zeros(2)

    # Nota: como useFuzzyGains ya quedó fijo arriba, este recorrido
    # solo recalcula qd/dqd/p_ref/p_real/tau para graficar; no vuelve
    # a cambiar el modo de ganancias.
    for k in range(N):
        qd_arr[k, :], dqd_arr[k, :], p_ref_arr[k, :] = joint_reference(t_sol[k], params)
        p_real_arr[k, :] = forward_kinematics_2r(q_sol[k, :], params)

        error_q_arr[k, :] = qd_arr[k, :] - q_sol[k, :]
        error_xy_arr[k, :] = p_ref_arr[k, :] - p_real_arr[k, :]

        tau_arr[k, :], _, _, _, _ = pid_controller(
            t_sol[k],
            q_sol[k, :],
            dq_sol[k, :],
            integral_error_dummy,
            params
        )

    rmse = {
        "q1": np.sqrt(np.mean(error_q_arr[:, 0] ** 2)),
        "q2": np.sqrt(np.mean(error_q_arr[:, 1] ** 2)),
        "x": np.sqrt(np.mean(error_xy_arr[:, 0] ** 2)),
        "y": np.sqrt(np.mean(error_xy_arr[:, 1] ** 2)),
        "xy": np.sqrt(np.mean(np.sum(error_xy_arr ** 2, axis=1))),
        "tau1_max": np.max(np.abs(tau_arr[:, 0])),
        "tau2_max": np.max(np.abs(tau_arr[:, 1])),
    }

    print("============================================================")
    print(f"2R ROBOT TRAJECTORY TRACKING - {label}")
    print("============================================================")
    print(f"Sampling time              = {Ts:.6f} s")
    print(f"Final time                 = {Tf:.6f} s")
    print(f"RMSE q1                    = {rmse['q1']:.6f} rad")
    print(f"RMSE q2                    = {rmse['q2']:.6f} rad")
    print(f"RMSE x                     = {rmse['x']:.6f} m")
    print(f"RMSE y                     = {rmse['y']:.6f} m")
    print(f"RMSE Cartesian             = {rmse['xy']:.6f} m")
    print(f"Max |tau1|                 = {rmse['tau1_max']:.6f} N m")
    print(f"Max |tau2|                 = {rmse['tau2_max']:.6f} N m")
    print("============================================================")

    return {
        "label": label,
        "t": t_sol,
        "q": q_sol,
        "dq": dq_sol,
        "qd": qd_arr,
        "p_ref": p_ref_arr,
        "p_real": p_real_arr,
        "tau": tau_arr,
        "error_q": error_q_arr,
        "error_xy": error_xy_arr,
        "rmse": rmse,
    }


# ============================================================
# Ejecutamos los dos controladores bajo las mismas condiciones
# ============================================================

res_pid = run_simulation(
    use_fuzzy=False,
    use_gravity_ff=False,
    label="PID clasico (codigo original: ganancias fijas, sin feedforward)"
)
res_fuzzy = run_simulation(
    use_fuzzy=True,
    use_gravity_ff=True,
    label="PID + Difuso (ganancias adaptativas + feedforward de gravedad)"
)

print("============================================================")
print("COMPARACION PID vs PID + DIFUSO")
print("============================================================")
print(f"{'Metrica':<28}{'PID':>15}{'PID+Difuso':>15}")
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
plt.plot(res_pid["p_ref"][:, 0], res_pid["p_ref"][:, 1], "k--", linewidth=2, label="Referencia")
plt.plot(res_pid["p_real"][:, 0], res_pid["p_real"][:, 1], linewidth=1.8, label="PID (original)")
plt.plot(res_fuzzy["p_real"][:, 0], res_fuzzy["p_real"][:, 1], linewidth=1.8, label="PID + Difuso")
plt.xlabel("x [m]")
plt.ylabel("y [m]")
plt.title("End-Effector Trajectory Tracking: Referencia vs PID vs PID+Difuso")
plt.axis("equal")
plt.grid(True)
plt.legend()
plt.tight_layout()
plt.show()


# --- Posición articular q1 ---
plt.figure(figsize=(10, 5))
plt.plot(res_pid["t"], res_pid["qd"][:, 0], "k--", linewidth=2, label=r"$q_{1d}(t)$ referencia")
plt.plot(res_pid["t"], res_pid["q"][:, 0], linewidth=1.5, label=r"$q_1(t)$ PID")
plt.plot(res_fuzzy["t"], res_fuzzy["q"][:, 0], linewidth=1.5, label=r"$q_1(t)$ PID+Difuso")
plt.xlabel("Time [s]")
plt.ylabel("Joint position [rad]")
plt.title("Joint 1 Position Tracking: Referencia vs PID vs PID+Difuso")
plt.grid(True)
plt.legend()
plt.tight_layout()
plt.show()


# --- Posición articular q2 ---
plt.figure(figsize=(10, 5))
plt.plot(res_pid["t"], res_pid["qd"][:, 1], "k--", linewidth=2, label=r"$q_{2d}(t)$ referencia")
plt.plot(res_pid["t"], res_pid["q"][:, 1], linewidth=1.5, label=r"$q_2(t)$ PID")
plt.plot(res_fuzzy["t"], res_fuzzy["q"][:, 1], linewidth=1.5, label=r"$q_2(t)$ PID+Difuso")
plt.xlabel("Time [s]")
plt.ylabel("Joint position [rad]")
plt.title("Joint 2 Position Tracking: Referencia vs PID vs PID+Difuso")
plt.grid(True)
plt.legend()
plt.tight_layout()
plt.show()


# --- Error articular (q1 y q2) ---
plt.figure(figsize=(10, 5))
plt.plot(res_pid["t"], res_pid["error_q"][:, 0], linewidth=1.5, label=r"$e_{q1}(t)$ PID")
plt.plot(res_fuzzy["t"], res_fuzzy["error_q"][:, 0], linewidth=1.5, label=r"$e_{q1}(t)$ PID+Difuso")
plt.plot(res_pid["t"], res_pid["error_q"][:, 1], linewidth=1.5, label=r"$e_{q2}(t)$ PID")
plt.plot(res_fuzzy["t"], res_fuzzy["error_q"][:, 1], linewidth=1.5, label=r"$e_{q2}(t)$ PID+Difuso")
plt.xlabel("Time [s]")
plt.ylabel("Joint error [rad]")
plt.title("Joint Tracking Error: PID vs PID+Difuso")
plt.grid(True)
plt.legend()
plt.tight_layout()
plt.show()


# --- Error cartesiano (x, y) ---
plt.figure(figsize=(10, 5))
plt.plot(res_pid["t"], res_pid["error_xy"][:, 0], linewidth=1.5, label=r"$e_x(t)$ PID")
plt.plot(res_fuzzy["t"], res_fuzzy["error_xy"][:, 0], linewidth=1.5, label=r"$e_x(t)$ PID+Difuso")
plt.plot(res_pid["t"], res_pid["error_xy"][:, 1], linewidth=1.5, label=r"$e_y(t)$ PID")
plt.plot(res_fuzzy["t"], res_fuzzy["error_xy"][:, 1], linewidth=1.5, label=r"$e_y(t)$ PID+Difuso")
plt.xlabel("Time [s]")
plt.ylabel("Cartesian error [m]")
plt.title("Cartesian Tracking Error: PID vs PID+Difuso")
plt.grid(True)
plt.legend()
plt.tight_layout()
plt.show()


# --- Torques de control ---
plt.figure(figsize=(10, 5))
plt.plot(res_pid["t"], res_pid["tau"][:, 0], linewidth=1.5, label=r"$\tau_1(t)$ PID")
plt.plot(res_fuzzy["t"], res_fuzzy["tau"][:, 0], linewidth=1.5, label=r"$\tau_1(t)$ PID+Difuso")
plt.plot(res_pid["t"], res_pid["tau"][:, 1], linewidth=1.5, label=r"$\tau_2(t)$ PID")
plt.plot(res_fuzzy["t"], res_fuzzy["tau"][:, 1], linewidth=1.5, label=r"$\tau_2(t)$ PID+Difuso")
plt.xlabel("Time [s]")
plt.ylabel("Torque [N m]")
plt.title("Control Torques: PID vs PID+Difuso")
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
