# Modbus TCP Petri Net Monitor 🛰️

Este proyecto es un **Maestro Modbus TCP seguro** que incluye una interfaz gráfica avanzada para el monitoreo de procesos industriales. Utiliza una **Red de Petri** para visualizar el estado de sensores en tiempo real y permite el control interactivo de bobinas (*coils*) directamente desde la gráfica de Matplotlib.

##  Características

* **Visualización en Tiempo Real:** Diagrama dinámico de Red de Petri que muestra el flujo del proceso basado en los sensores **S1** y **S2**.
* **Control Interactivo:** Panel lateral para conmutar Coils(ON/OFF)  mediante clics directos en la interfaz.
* **Comunicación Robusta:** Implementa reintentos de conexión, manejo de excepciones Modbus y una estrategia de *exponential backoff*.
* **Registro Detallado (Logging):** Sistema de logs rotativos que guarda eventos de comunicación y errores en el archivo `modbus_master.log`.
* **Multihilo:** El sondeo de datos Modbus se ejecuta en un hilo separado (`threading`) para mantener la interfaz gráfica fluida y sin bloqueos.

## 🛠️ Requisitos del Sistema

* **Python 3.10+**
* Un servidor Modbus TCP (PLC físico o simulador) en la IP `172.31.1.101` (configurable en el código).

### Instalación de Dependencias

Asegúrate de tener instalado el archivo `requirements.txt` con el siguiente comando:

```bash
pip install -r requirements.txt
