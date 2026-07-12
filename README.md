# Proyecto del docente Python

Este repositorio contiene una simulación en Python de un manipulador planar de 2 grados de libertad (2R) con seguimiento de trayectoria en el espacio cartesiano y control PID adaptativo difuso.

El objetivo principal es mostrar, de forma didáctica, cómo un robot puede seguir una trayectoria geométrica predefinida mientras se calculan la cinemática, la dinámica y las señales de control necesarias para mantener el seguimiento.

## Panorama general

El proyecto combina modelado matemático, control automático y visualización 3D para estudiar el comportamiento de un manipulador 2R. La simulación parte de una trayectoria de referencia, la transforma al espacio articular, evalúa el error y ajusta las ganancias PID mediante lógica difusa.

## Qué hace el proyecto

El archivo `robotmanipulador.py` concentra la simulación principal. En él se definen:

- La descripción física del robot 2R.
- Trayectorias de referencia en el plano cartesiano.
- Cinemática directa e inversa.
- Jacobiano del manipulador.
- Modelo dinámico con inercia, Coriolis, gravedad y fricción.
- Control PID para seguimiento de posición articular.
- Ajuste difuso de ganancias PID.
- Visualización de resultados y animación con PyBullet.

El archivo `controllers/fuzzy_controller.py` implementa el sistema difuso que adapta las ganancias del PID en función del error y de la derivada del error.

## Metodologías utilizadas

- Modelado dinámico de manipuladores rígidos.
- Cinemática directa e inversa para un robot planar 2R.
- Seguimiento de trayectoria en espacio cartesiano y articular.
- Control PID clásico con ajuste adaptativo difuso.
- Integración numérica de ecuaciones diferenciales.
- Validación visual con gráficas y animación 3D.

## Casos de uso

- Simular el seguimiento de una trayectoria triangular, circular o cuadrada.
- Analizar el error articular y el error cartesiano durante la ejecución.
- Observar cómo el controlador difuso modifica las ganancias PID.
- Ver el movimiento del robot en PyBullet y comparar la referencia con la respuesta real.

## Mapa general del sistema

```mermaid
flowchart LR
	A[Trayectoria cartesiana] --> B[Cinemática inversa]
	B --> C[Referencia articular]
	C --> D[Control PID]
	E[Estado real del robot] --> D
	D --> F[Torques de control]
	F --> G[Modelo dinámico]
	G --> E
	D --> H[Ajuste difuso de Kp Ki Kd]
	H --> D
	G --> I[Gráficas y métricas]
	G --> J[Visualización PyBullet]
```

## Flujo de ejecución

```mermaid
sequenceDiagram
	participant U as Usuario
	participant S as robotmanipulador.py
	participant F as FuzzyPID
	participant M as Modelo dinámico
	participant P as PyBullet

	U->>S: Ejecuta la simulación
	S->>S: Genera referencia cartesiana
	S->>S: Calcula qd y dqd
	S->>F: Ajusta ganancias PID
	F-->>S: Kp, Ki, Kd actualizadas
	S->>M: Integra la dinámica del robot
	M-->>S: Estado actualizado
	S->>P: Envía la configuración articular
	S->>U: Muestra gráficas y métricas
```

## Diagrama de clases

```mermaid
classDiagram
	class FuzzyPID {
		+error
		+dError
		+deltaKp
		+deltaKi
		+deltaKd
		+__init__()
		+createMembershipFunctions()
		+createRules()
		+inference(error, dError)
		+updateGains(KpBase, KiBase, KdBase, error, dError)
	}

	FuzzyPID --> error
	FuzzyPID --> dError
	FuzzyPID --> deltaKp
	FuzzyPID --> deltaKi
	FuzzyPID --> deltaKd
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
- `pid_controller(t, q, dq, integral_error, p)`: calcula los torques PID con ajuste difuso.
- `robot_dynamics_pid(t, x, p)`: define el sistema de ecuaciones diferenciales de estado.
- `create_two_joint_robot_visual()`: carga y prepara el robot para visualización en PyBullet.
- `animate_with_two_joint_robot(t, q)`: reproduce la trayectoria simulada en PyBullet.

### `controllers/fuzzy_controller.py`

- `FuzzyPID.__init__()`: inicializa el sistema difuso.
- `FuzzyPID.createMembershipFunctions()`: define las funciones de pertenencia.
- `FuzzyPID.createRules()`: construye la base de reglas difusas.
- `FuzzyPID.inference(error, dError)`: ejecuta la inferencia difusa.
- `FuzzyPID.updateGains(KpBase, KiBase, KdBase, error, dError)`: actualiza las ganancias PID.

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
- Control PID.
- Control difuso aplicado al ajuste de ganancias.
- Seguimiento de trayectorias en espacio cartesiano.

## Nota

La documentación está pensada para una visión general. El detalle matemático y de implementación se encuentra en los scripts fuente.
