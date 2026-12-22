
#include <WiFi.h>
#include <Wire.h>
#include <Preferences.h>
#include <math.h>
#include <Adafruit_PWMServoDriver.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <InfluxDbClient.h>

const char* apSsid = "ESP32_Parabolica_Test";
const char* apPassword = "123456789";

const char* staSsid = "DESKTOPsito";
const char* staPassword = "francofrancofranco";

#define INFLUXDB_URL "http://192.168.137.1:8086"
#define INFLUXDB_TOKEN "r1NO3XsMGS3_5LJaTrBC76TVaCvMIp_bCSHP_fZaScliUVHDROKQ3uROu7nfARkqkp9YhprRUmEfp2U9jWTvxA=="
#define INFLUXDB_ORG "FIEE"
#define INFLUXDB_BUCKET "VIGIA"

InfluxDBClient influx(INFLUXDB_URL, INFLUXDB_ORG, INFLUXDB_BUCKET, INFLUXDB_TOKEN);
Preferences prefs;

#define SDA_PIN 21
#define SCL_PIN 22
#define CANAL_AZIMUT 0
#define CANAL_ELEVACION 1

Adafruit_PWMServoDriver pca(0x40);
Adafruit_MPU6050 mpu;

const int SERVO_MIN_US = 500;    // Ajustar segun el MG996R y la mecanica
const int SERVO_MAX_US = 2400;   // Ajustar segun el MG996R y la mecanica
const int AZ_MIN = 10, AZ_MAX = 170;
const int EL_MIN = 45, EL_MAX = 160;

const unsigned long MONITOREO_MS = 6000;
const float UMBRAL_CAIDA_RSSI_DB = 1.5f;
const float UMBRAL_VIBRACION_RMS = 0.15f;  // Provisional; calibrar experimentalmente
const float UMBRAL_CAMBIO_INCLINACION = 2.0f;
const float UMBRAL_CAIDA_DB_S = 0.20f;
const float ALPHA_RSSI = 1.0f;
const float BETA_VIBRACION = 1.0f;
const float UMBRAL_IC = 1.0f;
const int MAX_ITERACIONES = 3;
const float MEJORA_MINIMA_DB = 0.25f;

int azimutActual = 90;
int elevacionActual = 90;
int ciclosTrabajo = 0;
float rssiReferencia = NAN;
float rollReferencia = NAN;
float pitchReferencia = NAN;
float rssiAnterior = NAN;
unsigned long tiempoRSSIAnterior = 0;
unsigned long ultimoMonitoreo = 0;
unsigned long ultimoIntentoWiFi = 0;
uint8_t caidasConsecutivas = 0;

struct IMUData {
  float roll, pitch, vibracionRMS, ax, ay, az;
};

struct RSSIData {
  float rssi;
  bool valido;
};

int limitarAz(int v) { return constrain(v, AZ_MIN, AZ_MAX); }
int limitarEl(int v) { return constrain(v, EL_MIN, EL_MAX); }

uint16_t usATicks(int us) {
  return (uint16_t)constrain((int)lroundf(us * 4096.0f / 20000.0f), 0, 4095);
}

uint16_t gradosATicks(int grados) {
  grados = constrain(grados, 0, 180);
  int us = map(grados, 0, 180, SERVO_MIN_US, SERVO_MAX_US);
  return usATicks(us);
}

void moverPanTilt(int az, int el, int esperaMs = 700) {
  az = limitarAz(az);
  el = limitarEl(el);
  bool movimiento = (az != azimutActual || el != elevacionActual);

  pca.setPWM(CANAL_AZIMUT, 0, gradosATicks(az));
  pca.setPWM(CANAL_ELEVACION, 0, gradosATicks(el));
  delay(esperaMs);

  azimutActual = az;
  elevacionActual = el;
  if (movimiento) ciclosTrabajo++;
  // Se mantiene PWM para conservar torque; no apagar la salida tras cada movimiento.
}

void mantenerWiFi() {
  if (WiFi.status() == WL_CONNECTED) return;
  if (millis() - ultimoIntentoWiFi < 10000) return;
  ultimoIntentoWiFi = millis();
  Serial.println("[WiFi] Reconectando...");
  WiFi.disconnect();
  WiFi.begin(staSsid, staPassword);
}

RSSIData obtenerRSSIObjetivo() {
  RSSIData out = {NAN, false};
  if (WiFi.status() != WL_CONNECTED) return out;

  int n = WiFi.scanNetworks(false, true);
  if (n < 0) {
    WiFi.scanDelete();
    return out;
  }

  int mejor = -127;
  bool encontrado = false;
  for (int i = 0; i < n; i++) {
    if (WiFi.SSID(i) == apSsid) {
      int valor = WiFi.RSSI(i);
      if (!encontrado || valor > mejor) mejor = valor;
      encontrado = true;
    }
  }
  WiFi.scanDelete();

  if (encontrado) {
    out.rssi = (float)mejor;
    out.valido = true;
  }
  return out;
}

float tomarPromedioRSSI(int muestras, int retardoMs) {
  float suma = 0;
  int validas = 0;
  for (int i = 0; i < muestras; i++) {
    RSSIData r = obtenerRSSIObjetivo();
    if (r.valido) {
      suma += r.rssi;
      validas++;
    }
    delay(retardoMs);
  }
  return validas ? suma / validas : NAN;
}

IMUData leerIMU(int nMuestras = 40, int intervaloMs = 10) {
  IMUData out = {};
  sensors_event_t a, g, temp;
  float gx = 0, gy = 0, gz = 0, sumaCuadrados = 0;
  bool primero = true;

  for (int i = 0; i < nMuestras; i++) {
    mpu.getEvent(&a, &g, &temp);
    float ax = a.acceleration.x;
    float ay = a.acceleration.y;
    float az = a.acceleration.z;

    if (primero) {
      gx = ax; gy = ay; gz = az;
      primero = false;
    } else {
      const float alpha = 0.90f;
      gx = alpha * gx + (1 - alpha) * ax;
      gy = alpha * gy + (1 - alpha) * ay;
      gz = alpha * gz + (1 - alpha) * az;
    }

    float dx = ax - gx, dy = ay - gy, dz = az - gz;
    sumaCuadrados += dx * dx + dy * dy + dz * dz;
    out.ax = ax; out.ay = ay; out.az = az;
    delay(intervaloMs);
  }

  out.vibracionRMS = sqrtf(sumaCuadrados / nMuestras);
  out.roll = atan2f(out.ay, out.az) * 180.0f / PI;
  out.pitch = atan2f(-out.ax, sqrtf(out.ay * out.ay + out.az * out.az)) * 180.0f / PI;
  return out;
}

float calcularIndiceConfianza(float caidaDbS, float vibracionRMS) {
  // Ic combina tasa de caida positiva del RSSI y vibracion dinamica.
  // Es un indice de decision, no una probabilidad.
  return ALPHA_RSSI * fmaxf(0.0f, caidaDbS) + BETA_VIBRACION * vibracionRMS;
}

void guardarEstado(bool calibrado) {
  prefs.begin("antena_config", false);
  prefs.putBool("calibrado", calibrado);
  prefs.putInt("last_az", azimutActual);
  prefs.putInt("last_el", elevacionActual);
  prefs.putInt("ciclos", ciclosTrabajo);
  prefs.end();
}

void registrarTelemetria(const char* evento, float rssi, const IMUData& imu,
                         float caidaDbS, float indice) {
  if (WiFi.status() != WL_CONNECTED) return;

  Point p("telemetria_edge");
  p.addTag("nodo", "Torre_Principal");
  p.addField("evento", String(evento)); // Campo para pivot y compatibilidad
  p.addField("azimut_actual", azimutActual); // Consigna del servo, no heading medido
  p.addField("tilt_actual", elevacionActual); // Consigna del servo
  p.addField("roll_deg", imu.roll);            // Inclinacion fisica estimada
  p.addField("pitch_deg", imu.pitch);
  p.addField("ax_m_s2", imu.ax);
  p.addField("ay_m_s2", imu.ay);
  p.addField("az_m_s2", imu.az);
  p.addField("vibracion_rms", imu.vibracionRMS);
  p.addField("rssi_actual", isfinite(rssi) ? rssi : -127.0f);
  p.addField("caida_rssi_db_s", caidaDbS);
  p.addField("indice_confianza", indice);
  p.addField("ciclos_acumulados", ciclosTrabajo);

  if (!influx.writePoint(p)) {
    Serial.print("[InfluxDB] ");
    Serial.println(influx.getLastErrorMessage());
  }
}

void calibracionInicial3x3() {
  Serial.println("\n[CAL] Exploracion inicial 3x3.");
  const int azPuntos[3] = {80, 90, 100};
  const int elPuntos[3] = {80, 90, 100};
  float mejorRSSI = -127;
  int mejorAz = 90, mejorEl = 90;

  for (int t = 0; t < 3; t++) {
    bool normal = (t % 2 == 0);
    for (int a = 0; a < 3; a++) {
      int idx = normal ? a : 2 - a;
      int az = azPuntos[idx], el = elPuntos[t];
      moverPanTilt(az, el, 700);
      float rssi = tomarPromedioRSSI(3, 100);
      Serial.printf("[CAL] Az=%d El=%d RSSI=%.1f dBm\n", az, el, rssi);
      if (isfinite(rssi) && rssi > mejorRSSI) {
        mejorRSSI = rssi;
        mejorAz = az;
        mejorEl = el;
      }
    }
  }

  if (mejorRSSI <= -127) {
    Serial.println("[CAL] No se encontro SSID objetivo. Revise SSID y enlace RF.");
    return;
  }

  moverPanTilt(mejorAz, mejorEl, 1000);
  rssiReferencia = mejorRSSI;
  IMUData imu = leerIMU();
  rollReferencia = imu.roll;
  pitchReferencia = imu.pitch;
  rssiAnterior = mejorRSSI;
  tiempoRSSIAnterior = millis();
  guardarEstado(true);
  registrarTelemetria("CALIBRACION_INICIAL", mejorRSSI, imu, 0, 0);
  Serial.printf("[CAL] Mejor punto: Az=%d El=%d RSSI=%.1f\n", mejorAz, mejorEl, mejorRSSI);
}

float medirEnPosicion(int az, int el) {
  moverPanTilt(az, el, 650);
  return tomarPromedioRSSI(2, 100);
}

void realinearPorGradiente() {
  Serial.println("\n[EDGE] Muestreo activo en cruz.");
  int centroAz = azimutActual;
  int centroEl = elevacionActual;
  int mejorAz = centroAz, mejorEl = centroEl;
  int paso = 5;
  float mejorRSSI = tomarPromedioRSSI(3, 100);

  if (!isfinite(mejorRSSI)) {
    Serial.println("[EDGE] RSSI no disponible; se cancela.");
    return;
  }

  for (int iter = 1; iter <= MAX_ITERACIONES; iter++) {
    // Los cuatro puntos se calculan siempre desde el mismo centro.
    float arriba = medirEnPosicion(centroAz, centroEl + paso);
    float abajo = medirEnPosicion(centroAz, centroEl - paso);
    float derecha = medirEnPosicion(centroAz + paso, centroEl);
    float izquierda = medirEnPosicion(centroAz - paso, centroEl);
    moverPanTilt(centroAz, centroEl, 500);

    if (!isfinite(arriba) || !isfinite(abajo) ||
        !isfinite(derecha) || !isfinite(izquierda)) {
      Serial.println("[EDGE] Muestras incompletas; se detiene la busqueda.");
      break;
    }

    float gradAz = (derecha - izquierda) / (2.0f * paso);
    float gradEl = (arriba - abajo) / (2.0f * paso);

    int candAz = limitarAz(centroAz + (gradAz > 0.02f ? paso : (gradAz < -0.02f ? -paso : 0)));
    int candEl = limitarEl(centroEl + (gradEl > 0.02f ? paso : (gradEl < -0.02f ? -paso : 0)));
    float candidatoRSSI = medirEnPosicion(candAz, candEl);

    Serial.printf("[EDGE] GradAz=%.3f GradEl=%.3f candidato=(%d,%d) RSSI=%.1f\n",
                  gradAz, gradEl, candAz, candEl, candidatoRSSI);

    if (isfinite(candidatoRSSI) && candidatoRSSI > mejorRSSI + MEJORA_MINIMA_DB) {
      mejorRSSI = candidatoRSSI;
      mejorAz = candAz;
      mejorEl = candEl;
      centroAz = candAz;
      centroEl = candEl;
    } else {
      paso = max(1, paso / 2);
      if (paso == 1 && iter > 1) break;
    }
  }

  moverPanTilt(mejorAz, mejorEl, 1000);
  rssiReferencia = mejorRSSI;
  IMUData imu = leerIMU();
  rollReferencia = imu.roll;
  pitchReferencia = imu.pitch;
  rssiAnterior = mejorRSSI;
  tiempoRSSIAnterior = millis();
  caidasConsecutivas = 0;
  guardarEstado(true);
  registrarTelemetria("REALINEACION_EXITOSA", mejorRSSI, imu, 0, 0);
  Serial.printf("[EDGE] Posicion final Az=%d El=%d RSSI=%.1f dBm\n",
                mejorAz, mejorEl, mejorRSSI);
}

void procesarSerial() {
  if (!Serial.available()) return;
  String cmd = Serial.readStringUntil('\n');
  cmd.trim();
  if (cmd.equalsIgnoreCase("s") || cmd.equalsIgnoreCase("recalibrar")) {
    calibracionInicial3x3();
  } else if (cmd.equalsIgnoreCase("estado")) {
    Serial.printf("Az=%d El=%d RSSIref=%.1f ciclos=%d WiFi=%s\n",
                  azimutActual, elevacionActual, rssiReferencia, ciclosTrabajo,
                  WiFi.isConnected() ? "OK" : "NO");
  }
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Wire.begin(SDA_PIN, SCL_PIN);

  if (!pca.begin()) {
    Serial.println("[ERROR] PCA9685 no detectado.");
    while (true) delay(100);
  }
  pca.setPWMFreq(50);
  delay(20);

  if (!mpu.begin()) {
    Serial.println("[ERROR] MPU6050 no detectado.");
    while (true) delay(100);
  }
  mpu.setAccelerometerRange(MPU6050_RANGE_4_G);
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.begin(staSsid, staPassword);

  Serial.print("[WiFi] Conectando");
  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 20000) {
    delay(500);
    Serial.print(".");
  }
  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("[WiFi] IP: ");
    Serial.println(WiFi.localIP());
    if (influx.validateConnection()) Serial.println("[InfluxDB] Conexion OK.");
    else {
      Serial.print("[InfluxDB] ");
      Serial.println(influx.getLastErrorMessage());
    }
  }

  prefs.begin("antena_config", true);
  bool calibrado = prefs.getBool("calibrado", false);
  azimutActual = prefs.getInt("last_az", 90);
  elevacionActual = prefs.getInt("last_el", 90);
  ciclosTrabajo = prefs.getInt("ciclos", 0);
  prefs.end();

  moverPanTilt(azimutActual, elevacionActual, 1000);

  if (!calibrado) {
    calibracionInicial3x3();
  } else {
    rssiReferencia = tomarPromedioRSSI(3, 150);
    IMUData imu = leerIMU();
    rollReferencia = imu.roll;
    pitchReferencia = imu.pitch;
    rssiAnterior = rssiReferencia;
    tiempoRSSIAnterior = millis();
    Serial.printf("[NVS] Posicion recuperada. RSSIref=%.1f\n", rssiReferencia);
  }

  Serial.println("[VIGIA] Vigilancia activa. Serial: 's'/'recalibrar' o 'estado'.");
}

void loop() {
  mantenerWiFi();
  procesarSerial();

  if (millis() - ultimoMonitoreo < MONITOREO_MS) {
    delay(10);
    return;
  }
  ultimoMonitoreo = millis();

  float rssi = tomarPromedioRSSI(3, 100);
  IMUData imu = leerIMU();

  float caidaDbS = 0;
  unsigned long ahora = millis();
  if (isfinite(rssi) && isfinite(rssiAnterior) && tiempoRSSIAnterior > 0) {
    float dt = (ahora - tiempoRSSIAnterior) / 1000.0f;
    if (dt > 0.1f) caidaDbS = (rssiAnterior - rssi) / dt;
  }

  float ic = calcularIndiceConfianza(caidaDbS, imu.vibracionRMS);
  float deltaRoll = isfinite(rollReferencia) ? fabsf(imu.roll - rollReferencia) : 0;
  float deltaPitch = isfinite(pitchReferencia) ? fabsf(imu.pitch - pitchReferencia) : 0;
  float deltaInclinacion = fmaxf(deltaRoll, deltaPitch);

  Serial.printf("[MON] RSSI=%.1f vibRMS=%.3f roll=%.2f pitch=%.2f dRSSI/dt=%.3f Ic=%.3f\n",
                rssi, imu.vibracionRMS, imu.roll, imu.pitch, caidaDbS, ic);

  registrarTelemetria("MONITOREO", rssi, imu, caidaDbS, ic);

  if (isfinite(rssi) && isfinite(rssiReferencia)) {
    bool caidaSostenida = rssi < (rssiReferencia - UMBRAL_CAIDA_RSSI_DB);
    if (caidaSostenida) {
      if (caidasConsecutivas < 10) caidasConsecutivas++;
    } else {
      caidasConsecutivas = 0;
    }

    bool evidenciaMecanica =
      (imu.vibracionRMS > UMBRAL_VIBRACION_RMS) ||
      (deltaInclinacion > UMBRAL_CAMBIO_INCLINACION);

    bool indiceAlto = (ic > UMBRAL_IC) || (caidaDbS > UMBRAL_CAIDA_DB_S);

    if (caidasConsecutivas >= 2 && evidenciaMecanica && indiceAlto) {
      Serial.println("[ALERTA] Perturbacion mecanica; iniciando realineacion.");
      registrarTelemetria("DESALINEACION_DETECTADA", rssi, imu, caidaDbS, ic);
      realinearPorGradiente();
    } else if (caidasConsecutivas >= 2 && !evidenciaMecanica) {
      Serial.println("[INFO] Caida sin evidencia mecanica: posible interferencia/obstaculo.");
      registrarTelemetria("INTERFERENCIA_IGNORADA", rssi, imu, caidaDbS, ic);
      caidasConsecutivas = 0;
    }
  }

  if (isfinite(rssi)) {
    rssiAnterior = rssi;
    tiempoRSSIAnterior = millis();
  }
}