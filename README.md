# Planificador de Trayectoria Local con controlador DWA
## INTRODUCION
**Autor:** Pedro Carpio

Este proyecto corresponde al **Segundo Parcial de la materia de Vehiculos no Tripulados**.  

El objetivo principal de esta continuacion es la implementacion de un **planificador de pista local** para iniciar su respectiva simulacion y complementarlo con el planificador global tetha* anteriormente simulado.

## Requisitos tecnicos de software

- Python 3.8 o superior
- Sistema operativo Linux (probado en Ubuntu 22.04)
- ROS 2 HUMBLE
- Instalacion del simulador F1THENT

## Requisitos de simulacion

- Clonacion del repositorio

## Preparacion del entorno de trabajo

### 1. Clonar el repositorio

```bash
git clone https://github.com/pcarpio33/proyecto2doparcialParte2.git
cd F1Tenth-Repository
```
(nota: El repositorio debe clonarse en la carpeta a trabajar)

### 2. construir el entorno para ros2 

```bash
colcon build 
source install/setup.bash
```

## SIMULACION

Para realizar la simulacion debemos iniciar el simulador F1thent que viene por defecto en este repositorio. Una vez descargadas sus dependencias y el mapa correspondiente implementado en el simulador, con el que hemos desarrollado el planificador global, procedemos a eecutarlo.
Para ello eecutamos este codigo:

```bash
ros2 launch f1tenth_gym_ros gym_bridge_launch.py
```
<p align="center">
<img width="999"alt="Screenshot from 2025-09-03 23-59-33" src="https://github.com/user-attachments/assets/ad963dec-3dc1-42f9-9534-8e031068e0a7" />
</p>
(nota: En caso de no tener cargado correctamente el mapa que hemos estado trabajando o querer trabajar con otro mapa deberemos modificar el archivo .yaml de las configuraciones del simulador para referenciarnos al mapa correspondiente.)

### Simulacion del controlador

Ahora procedemos a lanzar el controlador para realizar la ruta. Para ello debemos abrir otra terminal en el mismo workspace y lanzar el siguiente comando:

```bash
ros2 run examen_final examterminal
```
<p align="center">
<img width="999" alt="Screenshot from 2025-09-04 00-10-40" src="https://github.com/user-attachments/assets/af6b0e5e-be70-49d9-9f73-7cd8baf93126" />
</p>

## RESULTADOS

En la terminal podemos observar como el robot completa las vueltas correspondientes a la meta gracias al controlador DWA para el planificador local y a la intervencion del planificador global Tetha* con los waypoints obtenidos por el archivo csv generado.
<p align="center">
  <img width="950" height="559" alt="image" src="https://github.com/user-attachments/assets/819d7f13-b8ee-4e3b-b5a6-17ec4ec3c232" />
</p>

video muestra de la ruta:  https://youtu.be/Mz_a11-xn8E

## EXPLICACION

En el repositorio, se encuentra un archivo llamado examterminal.py en el directorio examen_final.
Este codigo contiene la siguiente estructura:

**Planificación global:**

Se usa un archivo .csv (thetastar_1.00m_bspline.csv) con los waypoints de la trayectoria global (obtenida con Theta* u otro planificador global).
Estos waypoints sirven como “línea guía” que el robot debe seguir.

**Planificación local (DWA):**

El Dynamic Window Approach genera y evalúa trayectorias cortas posibles (simulando velocidad y ángulo de dirección).
Se elige la mejor según tres criterios:

- Heading: qué tan bien la trayectoria se alinea con el próximo waypoint.

- Clearance: qué tan lejos están los obstáculos (según LiDAR).

- Velocidad: preferencia por trayectorias más rápidas si son seguras.

**Evasión de obstáculos con LiDAR:**

Si un waypoint está demasiado cerca de una pared/obstáculo, se ajusta dinámicamente con un vector repulsivo generado a partir del escaneo del LiDAR → esto “corre” el objetivo un poco hacia adentro de la pista.

**Velocidad adaptativa:**

- En rectas abiertas: acelera más.

- En curvas cerradas: reduce la velocidad para evitar choques.

- Mínimo siempre mantiene min_speed.

Se controla también por la distancia libre que ve el LiDAR hacia adelante.

**Manejo de vueltas múltiples:**

Cuando el coche llega al último waypoint (meta), se detecta el final de la vuelta.

Se reinicia el recorrido desde el primer waypoint y se cuenta cuántas vueltas se han completado.

## FUNCIONAMIENTO DEL CONTROLADOR DWA

El Dynamic Window Approach es un planificador local de trayectorias en tiempo real que calcula comandos de velocidad y ángulo de giro teniendo en cuenta:

- La dinámica del robot (sus limitaciones físicas)

- El entorno (obstáculos del LiDAR)

- Qué trayectorias son seguras (libres de colisiones).

- El objetivo local (waypoint de la ruta global)

- Qué trayectorias acercan más al robot a su objetivo.

### ¿Cómo funciona DWA?

Generación de velocidades candidatas

El robot no puede elegir cualquier velocidad, solo valores dentro de una ventana dinámica:

- [v_min, v_max] → velocidades lineales alcanzables en el próximo intervalo de tiempo.

- [ω_min, ω_max] → velocidades angulares alcanzables (relacionadas con el ángulo de dirección).
  
<p align="center">
<img width="762" height="480" alt="image" src="https://github.com/user-attachments/assets/dde80998-20b3-44d7-8b28-4f912baea947" />
</p>

### DWA en mi proyecto


**Entrada:**

Waypoints del .csv (ruta global).

Odometría /ego_racecar/odom.

LiDAR /scan.

**Proceso:**

Calcula el objetivo local (waypoint más cercano + lookahead).

Genera candidatos (velocidad, giro).

Simula trayectorias.

Evalúa cada una con heading + clearance + velocidad.

**Salida:**

Publica el mejor (velocidad, ángulo) en /drive.

### Ventajas de DWA

* Genera trayectorias dinámicamente seguras evitando obstáculos en tiempo real.

* Considera limitaciones físicas del robot (velocidad, aceleración, radio de giro).

* Se adapta a entornos dinámicos con obstáculos en movimiento.


### Desventajas de DWA

* Requiere mucho cómputo si se prueban muchas combinaciones de velocidad y giro.

* Tiende a no seguir exactamente la ruta global, ya que prioriza seguridad sobre precisión.

* Puede quedarse atascado en callejones sin salida si no hay estrategia de escape.

* Depende fuertemente de un buen sensor LiDAR y de parámetros bien ajustados.

simulacion completa con 10 vueltas: https://youtu.be/5aBf_OxiCD4
