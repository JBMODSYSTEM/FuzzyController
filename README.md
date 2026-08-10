# Proyecto del docente Python

Este repositorio presenta una implementación en Python de un manipulador planar de dos grados de libertad (2R) para el estudio del seguimiento de trayectoria, el modelado cinemático y dinámico, y el diseño de controladores de posición. El proyecto combina teoría de robótica, control automático y simulación numérica con el fin de comparar dos estrategias de control bajo condiciones equivalentes.

## Objetivo general

Desarrollar y validar un modelo matemático del robot 2R, implementar dos estrategias de control para el seguimiento de trayectoria y comparar su desempeño mediante indicadores cuantitativos obtenidos en simulación.

## Enfoque metodológico

El trabajo se desarrolló bajo un enfoque cuantitativo y un diseño experimental basado en simulación. La comparación entre controladores se realizó sobre las mismas condiciones iniciales, la misma trayectoria de referencia y los mismos parámetros del modelo dinámico. La validación se centró en variables medibles como el error de seguimiento, el error cartesiano, los torques aplicados y la capacidad del sistema para reproducir la referencia en el tiempo.

La metodología siguió cuatro etapas principales:

1. Modelado cinemático y dinámico del robot 2R.
2. Diseño de controladores PID clásico y PID adaptativo difuso.
3. Integración del modelo y los controladores en Python, con visualización en PyBullet.
4. Evaluación comparativa mediante métricas como RMSE y gráficas de desempeño.

## Qué incorpora este proyecto

El proyecto permite:

- construir el modelo cinemático directo e inverso del manipulador 2R;
- obtener el modelo dinámico mediante el formalismo de Euler-Lagrange;
- implementar un controlador PID clásico con ganancias fijas;
- implementar un controlador PID adaptativo basado en lógica difusa tipo Mamdani;
- incorporar compensación gravitacional mediante un feedforward del vector de gravedad;
- simular el seguimiento de trayectoria y comparar resultados entre ambos controladores;
- visualizar el movimiento del robot en un ambiente de simulación física.

## Estructura del proyecto

- robotmanipulador.py: archivo principal con la simulación, el modelo dinámico, la cinemática, las trayectorias de referencia, los controladores y la generación de resultados.
- controllers/fuzzy_controller.py: implementación del controlador difuso que ajusta las ganancias PID en función del error y de la derivada del error.
- assets/: recursos visuales y modelos utilizados por la simulación, incluyendo archivos URDF.
- Metodologia.md: documento con la base metodológica y explicaciones más formales del desarrollo del proyecto.

## Modelado del robot

### Cinemática directa e inversa

El manipulador se modela como un robot planar de dos eslabones. A partir de la convención de Denavit-Hartenberg se obtiene la cinemática directa que relaciona los ángulos articulares con la posición del efector final:

$$
x = l_1\cos q_1 + l_2\cos(q_1 + q_2)
$$

$$
y = l_1\sin q_1 + l_2\sin(q_1 + q_2)
$$

También se implementa la cinemática inversa para calcular los ángulos articulares necesarios a partir de una posición deseada en el espacio cartesiano.

### Modelo dinámico

El modelo dinámico se obtiene con el formalismo de Euler-Lagrange y se expresa como:

$$
D(q)\ddot{q} + C(q,\dot{q})\dot{q} + G(q) + F(\dot{q}) = \tau
$$

donde:

- $D(q)$ es la matriz de inercia;
- $C(q,\dot{q})$ representa los efectos de Coriolis y centrífugos;
- $G(q)$ es el vector de gravedad;
- $F(\dot{q})$ modela la fricción viscosa;
- $\tau$ es el vector de torques aplicado a las articulaciones.

## Diseño de controladores

### Controlador PID clásico

El controlador clásico utiliza una ley de control del tipo:

$$
\tau = K_p e + K_d \dot{e} + K_i \int e\,dt
$$

donde $e = q_d - q$ es el error articular y $\dot{e} = \dot{q}_d - \dot{q}$ es la derivada del error.

### Controlador PID adaptativo difuso

La segunda estrategia incorpora lógica difusa tipo Mamdani para ajustar en tiempo real las ganancias $K_p$, $K_i$ y $K_d$ de cada articulación. El sistema difuso recibe como entradas el error y la derivada del error, y produce incrementos de ganancia que modifican la respuesta del controlador de forma adaptativa.

Además, se agrega un término de compensación gravitacional:

$$
\tau_{ff} = G(q_d)
$$

que reduce la carga de control en regiones donde la gravedad tiene mayor impacto sobre el movimiento del robot.

## Validación y resultados

La verificación del sistema se realizó mediante simulación. Se compararon dos configuraciones bajo las mismas condiciones:

- PID clásico: ganancias fijas y sin compensación gravitacional.
- PID difuso con compensación gravitacional: ganancias adaptativas y feedforward de gravedad.

Durante la ejecución del programa se calculan métricas que incluyen:

- RMSE de las posiciones articulares $q_1$ y $q_2$;
- RMSE de la posición cartesiana $(x, y)$;
- error cartesiano total;
- torques máximos requeridos por cada articulación.

Los resultados se presentan en consola y también mediante gráficas que muestran la referencia, la respuesta del PID clásico y la respuesta del controlador difuso.

## Requisitos

Se recomienda usar Python 3.10 o superior y tener instaladas las siguientes dependencias:

- numpy
- scipy
- matplotlib
- pybullet
- pybullet_data
- scikit-fuzzy

Se pueden instalar con:

```bash
pip install numpy scipy matplotlib pybullet pybullet-data scikit-fuzzy
```

## Ejecución

Para ejecutar la simulación principal, desde la raíz del proyecto corra:

```bash
python robotmanipulador.py
```

Al finalizar, el programa mostrará:

- una tabla comparativa de errores (RMSE) entre los dos controladores;
- gráficas de seguimiento de trayectoria en el espacio articular y cartesiano;
- gráficas de error y torques;
- una animación visual del robot en PyBullet.

## Flujo de ejecución general

```mermaid
flowchart LR
    A[Trayectoria deseada] --> B[Cinemática inversa]
    B --> C[Referencia articular]
    C --> D[Error de seguimiento]
    D --> E[Controlador PID o PID difuso]
    E --> F[Compensación gravitacional]
    F --> G[Modelo dinámico del robot]
    G --> H[Estado actualizado]
    H --> I[Comparación y visualización]
```

## Notas importantes

- El proyecto está orientado a la validación en simulación y no a una implementación física directa sobre un robot real.
- La documentación formal del desarrollo se encuentra en Metodologia.md.
- El archivo controllers/fuzzy_controller.py contiene la lógica difusa que ajusta las ganancias del controlador en tiempo real.



```mermaid
flowchart LR
	A[Trayectoria cartesiana] --> B[Cinemática inversa]
	B --> C[Referencia articular qd, dqd]

	C --> D[Error por articulación<br/>e = qd - q, de = dqd - dq]
	E[Estado real del robot: q, dq] --> D

	D --> N{useFuzzyGains}
	N -->|True| F[Ajuste difuso independiente<br/>junta 1 y junta 2]
	N -->|False| O[Ganancias fijas<br/>KpBase, KiBase, KdBase]
	F --> G[Ganancias Kp, Ki, Kd<br/>por articulación]
	O --> G

	G --> H[Ley PID<br/>Kp·e + Kd·de + Ki·∫e]
	H --> Q{useGravityFF}
	Q -->|True| I[+ Feedforward de gravedad<br/>G_ff = gravity_vector_qd_]
	Q -->|False| J[Torque total τ<br/>igual a original.py]
	I --> J

	J --> K[Modelo dinámico<br/>M, C, G, fricción]
	K --> E
	K --> L[run_simulation devuelve<br/>t, q, error, τ, RMSE]
	L --> P1[Comparación PID vs PID+Difuso<br/>gráficas y tabla de RMSE]
	K --> M2[Visualización PyBullet]
```

## Flujo de ejecución

```mermaid
sequenceDiagram
	participant U as Usuario
	participant S as robotmanipulador.py
	participant F as FuzzyPID
	participant D as Modelo dinámico
	participant P as PyBullet

	U->>S: Ejecuta la simulación
	S->>S: run_simulation(use_fuzzy=False, use_gravity_ff=False) → PID clasico
	S->>S: Genera referencia cartesiana (xd, yd, dxd, dyd)
	S->>S: Cinemática inversa → qd, dqd
	S->>S: Calcula e1, de1 (junta 1) y e2, de2 (junta 2)
	Note over S: useFuzzyGains=False, useGravityFF=False<br/>igual a original.py
	S->>S: τ = Kp·e + Kd·de + Ki·∫e
	S->>D: Integra la dinámica del robot con τ
	D-->>S: Estado actualizado (q, dq)
	S-->>S: Guarda resultados como res_pid

	S->>S: run_simulation(use_fuzzy=True, use_gravity_ff=True) → PID + Difuso
	Note over S: useFuzzyGains=True, useGravityFF=True
	S->>F: updateGains(junta 1: e1, de1)
	F-->>S: Kp1, Ki1, Kd1
	S->>F: updateGains(junta 2: e2, de2)
	F-->>S: Kp2, Ki2, Kd2
	S->>S: Calcula feedforward de gravedad G(qd)
	S->>S: τ = PID(Kp, Ki, Kd) + G(qd)
	S->>D: Integra la dinámica del robot con τ
	D-->>S: Estado actualizado (q, dq)
	S-->>S: Guarda resultados como res_fuzzy

	S->>U: Imprime tabla comparativa de RMSE
	S->>U: Muestra gráficas con Referencia, PID y PID+Difuso
	S->>P: Envía la configuración articular (corrida difusa)
```

## Diagrama de clases

```mermaid
classDiagram
	class RobotManipulator2R {
		+params : dict
		+useFuzzyGains : bool
		+useGravityFF : bool
		+joint_reference(t, p) tuple
		+inverse_kinematics_2r(x, y, p, elbow) ndarray
		+forward_kinematics_2r(q, p) ndarray
		+jacobian_2r(q, p) ndarray
		+inertia_matrix(q, p) ndarray
		+coriolis_matrix(q, dq, p) ndarray
		+gravity_vector(q, p) ndarray
		+friction_vector(dq, p) ndarray
		+pid_controller(t, q, dq, integral_error, p) tuple
		+robot_dynamics_pid(t, x, p) ndarray
		+run_simulation(use_fuzzy, label) dict
	}

	class FuzzyPID {
		+Antecedent error
		+Antecedent dError
		+Consequent deltaKp
		+Consequent deltaKi
		+Consequent deltaKd
		+createMembershipFunctions()
		+createRules()
		+inference(error, dError) tuple
		+updateGains(KpBase, KiBase, KdBase, error, dError) tuple
	}

	RobotManipulator2R "1" --> "1" FuzzyPID : invoca updateGains()\npor cada articulación
```

## Funciones principales

### `robotmanipulador.py`

- `circular_reference(t, p)`: genera una trayectoria circular en el plano cartesiano.
- `triangular_reference(t, p)`: genera una trayectoria triangular periódica.
- `cuadratic_reference(t, p)`: genera una trayectoria cuadrada periódica.
- `inverse_kinematics_2r(x, y, p, elbow)`: calcula los ángulos articulares a partir de una posición deseada.
- `forward_kinematics_2r(q, p)`: obtiene la posición cartesiana del efector final.
- `jacobian_2r(q, p)`: calcula la matriz Jacobiana del manipulador.
- `joint_reference(t, p)`: convierte la referencia cartesiana a referencia articular.
- `inertia_matrix(q, p)`: construye la matriz de inercia del robot.
- `coriolis_matrix(q, dq, p)`: calcula los efectos de Coriolis y centrífugos.
- `gravity_vector(q, p)`: calcula el vector de gravedad.
- `friction_vector(dq, p)`: modela la fricción viscosa.
- `pid_controller(t, q, dq, integral_error, p)`: calcula el error y la derivada del error de cada articulación por separado; si `useFuzzyGains` es `True`, ajusta las ganancias PID mediante lógica difusa de forma independiente para cada junta (si es `False`, usa las ganancias base fijas, es decir, un PID clásico); si `useGravityFF` es `True` suma el feedforward de gravedad `G(qd)` al torque final (si es `False`, replica exactamente la ley de control de `original.py`).
- `robot_dynamics_pid(t, x, p)`: define el sistema de ecuaciones diferenciales de estado.
- `run_simulation(use_fuzzy, label, use_gravity_ff=None)`: reinicia el estado adaptativo, fija `useFuzzyGains` y `useGravityFF`, corre la simulación completa, calcula las métricas de RMSE y devuelve todas las señales (referencia, trayectoria real, error, torque). Se llama una vez con `use_fuzzy=False, use_gravity_ff=False` (PID clásico, igual a `original.py`) y otra con `use_fuzzy=True, use_gravity_ff=True` (PID + Difuso), bajo las mismas condiciones iniciales, para poder comparar ambos controladores en las mismas gráficas.
- `create_two_joint_robot_visual()`: carga y prepara el robot para visualización en PyBullet.
- `animate_with_two_joint_robot(t, q)`: reproduce la trayectoria simulada en PyBullet.

### `controllers/fuzzy_controller.py`

- `FuzzyPID.__init__()`: inicializa el sistema difuso.
- `FuzzyPID.createMembershipFunctions()`: define las funciones de pertenencia.
- `FuzzyPID.createRules()`: construye la base de reglas difusas.
- `FuzzyPID.inference(error, dError)`: ejecuta la inferencia difusa.
- `FuzzyPID.updateGains(KpBase, KiBase, KdBase, error, dError)`: actualiza las ganancias PID. Se llama una vez por articulación, con el error y la derivada del error propios de cada una.

## Tecnologías y librerías utilizadas

- `numpy`: cálculo numérico y manejo de arreglos.
- `scipy.integrate.solve_ivp`: integración numérica del modelo dinámico.
- `matplotlib`: gráficas de trayectoria, error y torques.
- `pybullet`: visualización y animación 3D del robot.
- `pybullet_data`: recursos auxiliares para la escena física.
- `scikit-fuzzy`: implementación del controlador difuso.

## Estructura del proyecto

```mermaid
flowchart TD
	R[README.md] --> M[robotmanipulador.py]
	R --> C[controllers/fuzzy_controller.py]
	R --> A[assets/]
	A --> P1[franka_panda/]
	A --> P2[two_joint_robot/]
	C --> F[FuzzyPID]
	M --> T[Trayectorias]
	M --> D[Modelo dinámico]
	M --> V[PyBullet y gráficas]
```

- `robotmanipulador.py`: simulación principal del manipulador 2R.
- `controllers/fuzzy_controller.py`: controlador PID difuso.
- `assets/`: modelos URDF y recursos de visualización.
- `README.md`: documentación general del proyecto.

## Requisitos

Se recomienda usar Python 3.10 o superior y tener instaladas las dependencias anteriores. Si el entorno no las incluye, pueden instalarse con pip.

## Ejecución

Ejecuta el script principal para lanzar la simulación:

```bash
python robotmanipulador.py
```

Al terminar, se mostrarán las gráficas de seguimiento y la animación del robot en PyBullet.

## Alcance académico

Este proyecto está orientado al estudio de:

- Cinemática de manipuladores 2R.
- Modelado dinámico de robots.
- Control PID con compensación feedforward.
- Control difuso aplicado al ajuste de ganancias, de forma independiente por articulación.
- Seguimiento de trayectorias en espacio cartesiano.

## Nota

La documentación está pensada para una visión general. El detalle matemático y de implementación se encuentra en los scripts fuente.