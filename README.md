# Documentación de `robot.py`

Este archivo describe de forma precisa el funcionamiento del script `robot.py`, que simula numéricamente un manipulador planar de 2 grados de libertad y luego lo visualiza en PyBullet.

## Objetivo del script

`robot.py` tiene dos funciones principales:

1. Resolver la dinámica nominal de un robot planar 2R usando las ecuaciones de movimiento.
2. Mostrar gráficamente la evolución de las articulaciones `q1` y `q2` en una ventana de PyBullet.

El script no implementa control, ni lógica difusa, ni optimización de trayectorias. Solo calcula la respuesta libre del modelo bajo torques de entrada sinusoidales y la reproduce visualmente.

## Tecnologías utilizadas

- Python: lenguaje principal del script.
- NumPy: operaciones numéricas, vectores, matrices y funciones trigonométricas.
- SciPy (`solve_ivp`): integración numérica de ecuaciones diferenciales ordinarias.
- PyBullet: motor de simulación y visualización 3D del robot.
- `pybullet_data`: ruta de datos auxiliar de PyBullet.
- `tempfile`, `os`, `time`: utilidades del sistema para crear el URDF temporal, manejar rutas y sincronizar la animación.

## Estructura general del código

El archivo se divide en estas partes:

1. Importación de librerías.
2. Definición de parámetros físicos nominales.
3. Definición de torques de entrada.
4. Construcción del modelo dinámico.
5. Integración numérica de la dinámica.
6. Construcción del robot visual en PyBullet.
7. Animación de la trayectoria simulada.
8. Punto de entrada principal del programa.

## Parámetros físicos

El diccionario `params` contiene los valores nominales del manipulador:

- `m1`, `m2`: masas de los dos eslabones.
- `l1`, `l2`: longitudes de los eslabones.
- `lc1`, `lc2`: distancias del centro de masa de cada eslabón.
- `I1`, `I2`: momentos de inercia de los eslabones.
- `b1`, `b2`: coeficientes de fricción viscosa.
- `g`: aceleración de la gravedad.

Estos parámetros alimentan todas las ecuaciones dinámicas del robot.

## Torques de entrada

La función `input_torque(t)` genera las señales excitadoras del sistema:

- `tau1 = 1.50 sin(2π 0.50 t)`
- `tau2 = 1.00 sin(2π 0.75 t)`

Estas señales son los esfuerzos aplicados a las dos articulaciones y son los que impulsan el movimiento durante la simulación.

## Modelo dinámico

El modelo usa la ecuación estándar de manipuladores rígidos:

$$
M(q)\,\ddot{q} + C(q,\dot{q})\,\dot{q} + G(q) + F(\dot{q}) = \tau(t)
$$

Donde:

- `M(q)` es la matriz de inercia.
- `C(q, dq)` es la matriz de Coriolis y centrífuga.
- `G(q)` es el vector de gravedad.
- `F(dq)` es el vector de fricción viscosa.
- `\tau(t)` es el vector de torques aplicados.

### Matriz de inercia

La función `inertia_matrix(q, p_)` construye `M(q)` a partir de `q1`, `q2` y los parámetros físicos.

### Matriz de Coriolis y centrífuga

La función `coriolis_matrix(q, dq, p_)` calcula los términos dependientes de la velocidad articular.

### Vector de gravedad

La función `gravity_vector(q, p_)` modela la influencia del campo gravitatorio sobre las articulaciones.

### Vector de fricción viscosa

La función `friction_vector(dq, p_)` representa la disipación proporcional a la velocidad angular de cada articulación.

## Espacio de estados

La función `robot_dynamics(t, x, p_)` define el modelo en forma de estado:

- `x = [q1, q2, dq1, dq2]`

A partir del estado actual:

1. Extrae posiciones y velocidades articulares.
2. Construye `M`, `C`, `G` y `F`.
3. Evalúa los torques `tau(t)`.
4. Resuelve la aceleración articular con:

$$
\ddot{q} = M(q)^{-1}[\tau - C(q,\dot{q})\dot{q} - G(q) - F(\dot{q})]
$$

5. Devuelve el vector de derivadas del estado:

- `dq1`, `dq2`, `ddq1`, `ddq2`

## Integración numérica

La función `simulate_motion()` usa `scipy.integrate.solve_ivp` con método `RK45` para resolver la dinámica desde `t = 0` hasta `t = 5 s`.

### Parámetros de integración

- `Ts = 0.001`: paso de tiempo usado para construir la grilla de evaluación.
- `Tf = 5.0`: tiempo final de simulación.
- `t_eval`: vector temporal uniforme.
- `x0 = [0, 0, 0, 0]`: condición inicial del sistema.

La salida de `solve_ivp` contiene las trayectorias temporales de `q1`, `q2`, `dq1` y `dq2`.

## Visualización en PyBullet

La parte gráfica se implementa en `create_2r_robot_visual()` y `animate_trajectory(solution)`.

### Entorno gráfico

Primero se abre la conexión a PyBullet y se configura la escena:

- Se usa `p.GUI` para mostrar la ventana 3D.
- Se apaga la interfaz gráfica de debug con `p.COV_ENABLE_GUI, 0`.
- Se establece gravedad cero porque el script aquí actúa como visualizador de la trayectoria calculada, no como simulación física completa del robot dentro de Bullet.

### Suelo

En lugar de cargar `plane.urdf`, el script crea un suelo simple como un bloque estático con `createCollisionShape` y `createVisualShape`. Esto evita depender de rutas externas de URDF del plano.

### Modelo del robot

El brazo 2R se construye como un URDF temporal escrito en la carpeta temporal del sistema:

- `base_link`: base visual del robot.
- `link1`: primer eslabón.
- `link2`: segundo eslabón.
- `joint1` y `joint2`: dos juntas revolutas.

El URDF se diseña para que el movimiento sea vertical:

- Las articulaciones rotan alrededor del eje `y`.
- Los eslabones están alineados en el eje vertical del modelo.
- La base está fija al suelo.

### Animación

La función `animate_trajectory(solution)`:

1. Cierra cualquier conexión previa con PyBullet.
2. Abre una nueva ventana gráfica.
3. Llama a `create_2r_robot_visual()`.
4. Lee las trayectorias `q1` y `q2` desde la solución numérica.
5. Recorre cada instante temporal y actualiza los joints con `p.resetJointState()`.
6. Avanza la simulación con `p.stepSimulation()`.
7. Espera `Ts` segundos para que la animación se vea sincronizada.
8. Cierra la conexión al terminar.

## Flujo de ejecución

Cuando se ejecuta `robot.py` directamente:

1. Se llama a `simulate_motion()`.
2. Se obtienen las trayectorias numéricas del robot.
3. Se llama a `animate_trajectory(solution)`.
4. PyBullet reproduce gráficamente el movimiento calculado.

## Comportamiento esperado

El script debe mostrar:

- Un brazo 2R con base fija.
- Movimiento vertical del manipulador.
- Evolución suave de las articulaciones a lo largo del tiempo.
- La misma respuesta nominal que produce el modelo dinámico en Python.

## Dependencias necesarias

Para ejecutar el proyecto se requiere instalar:

```bash
pip install numpy scipy pybullet
```

## Observaciones importantes

- `main.py` contiene el modelo dinámico original y también genera gráficas con Matplotlib.
- `robot.py` reutiliza la misma formulación dinámica, pero añade visualización en PyBullet.
- El URDF del robot se genera de forma temporal cada vez que se ejecuta el script.
- El archivo visual no está pensado para un control en tiempo real del robot, sino para reproducir la trayectoria ya calculada.

## Resumen

`robot.py` implementa un simulador nominal de un robot planar 2R con torques sinusoidales, resuelve sus ecuaciones de movimiento mediante integración numérica y luego anima la trayectoria en PyBullet. Su función principal es mostrar visualmente el comportamiento del manipulador de forma clara y reproducible.
