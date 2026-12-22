# VIGÍA 📡🤖
**Sistema Autónomo de Realineación e Inteligencia de Mantenimiento Predictivo para Antenas Direccionales**

## ¿Qué hace?
**VIGÍA** es un sistema de control autónomo de bajo costo diseñado para mantener la Línea de Vista (LoS) en enlaces inalámbricos punto a punto (2.4 GHz) afectados por viento, vibraciones o fatiga estructural en zonas rurales. A diferencia de los barridos ciegos convencionales, VIGÍA distingue entre una desalineación física real y una interferencia electromagnética temporal, realineando la antena únicamente cuando es necesario y reduciendo el desgaste mecánico en ~50%[cite: 1, 3].

## ¿Cómo funciona?
El sistema opera bajo una arquitectura de **Edge Computing** en lazo cerrado, complementada con analítica predictiva en segundo plano:

1. **Detección Inteligente (Fusión de Sensores):** Un **ESP32-WROOM-32U** cruza en tiempo real la tasa de caída del **RSSI** con la vibración e inclinación física medida por un sensor inercial **MPU6050** mediante un **Índice de Confianza ($I_c$)**[cite: 2]. Si la señal cae sin perturbación mecánica, se ignora como interferencia; si hay vibración o inclinación real, se activa la corrección[cite: 2].
2. **Calibración y Muestreo Activo 2D (Edge AI):** 
   - *Instalación inicial:* Realiza una exploración 3×3 y guarda las coordenadas óptimas en la memoria no volátil (NVS) del ESP32[cite: 4].
   - *Autocorrección:* Ante una desalineación, ejecuta un **muestreo activo en cruz** (4 puntos perimetrales alrededor del centro actual) para calcular el gradiente espacial 2D y mover los servomotores **MG996R** (controlados vía I²C por un **PCA9685**) directamente hacia el lóbulo principal de radiación, deteniéndose al alcanzar convergencia (máximo 3 iteraciones)[cite: 2, 3, 4].
3. **Telemetría y Mantenimiento Predictivo:** El ESP32 envía los datos de señal, inclinación física (*roll*/*pitch*), vibración RMS y ciclos acumulados a **InfluxDB** para su visualización en **Grafana**. De forma asíncrona, un script en **Python** analiza las tendencias históricas para detectar deriva estructural (posible aflojamiento de pernos o fatiga en el mástil) y emitir alertas de mantenimiento.

## Stack Tecnológico
* **Hardware:** ESP32-WROOM-32U, MPU6050 (IMU), PCA9685 (Driver PWM I²C), 2× Servomotores MG996R, Antena Yagi-Uda 2.4 GHz (cobre/PVC)
* **Firmware:** C++ (Arduino/ESP-IDF), `Preferences` (NVS), `Adafruit_MPU6050`, `Adafruit_PWMServoDriver`, `InfluxDbClient`
* **Backend & Analítica:** InfluxDB, Grafana, Python (`pandas`, `scikit-learn`, `influxdb-client`).
