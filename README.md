# Control Avanzado: control de velocidad de un motor DC

Proyecto en equipo de la asignatura Control Avanzado (Ingeniería Electrónica, Universidad del Quindío, 7.º semestre, 2025). Nota: 4,5 / 5,0.

Controla la velocidad de un motor DC con una referencia de 1000 RPM, con dos estrategias: un PID discreto y un controlador difuso.

## Cómo funciona

- Un **Arduino** mide la velocidad del motor con interrupciones y la mueve por **PWM** con un puente H L298N.
- **MATLAB** recibe los datos por puerto serie e **identifica el modelo en línea** con mínimos cuadrados recursivos (ARX de orden 2).
- Con el modelo identificado calcula un **PID discreto** (método de Tustin, Ts = 0,4 s; ajuste inicial con PID Tuner).
- Como alternativa se implementó un **controlador difuso** (archivo `.fis`).

## Contenido

| Carpeta | Archivos |
| --- | --- |
| `arduino/` | `Sistema_Motor_en_linea.ino` (medición de velocidad y PWM), `Parcial_Control_Ava.ino` |
| `matlab/` | `Proyecto_Ctrl_Ava_Vel.m` (proyecto), `Parcial_Control_Ava2.m`, `Proyect_Ctrl_Ava_Vel.fis` (controlador difuso), `Parcial_Control_Ava.sid` (sesión de identificación) |
| `media/` | Videos de demostración: control PID y control difuso |

## Herramientas

Arduino (C/C++), MATLAB (System Identification, Fuzzy Logic), puente H L298N, motor DC con sensor de velocidad.
