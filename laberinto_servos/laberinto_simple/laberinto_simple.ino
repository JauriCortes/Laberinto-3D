// Laberinto (versión simple) — ESP32-C3 SuperMini
//
// 1. Lee el stick del control desde el broker MQTT (no publica nada).
// 2. Mueve los dos servos del cardán según lo que lee.
// 3. Cuando el sensor infrarrojo de la meta ve la canica, hace una secuencia de luces en la tira WS2812B.
//
//   broker.emqx.io:1883   tema "esp32c3/joystick_01/data"   {"x":0-4095,"y":0-4095,"sw":0|1}
//
// Librerías: PubSubClient, ArduinoJson, Adafruit NeoPixel.
// Antes de subirlo a la ESP, escribe abajo la red y la clave del Wi-Fi (2,4 GHz). NO hagas commit con la clave.

#include <WiFi.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <Adafruit_NeoPixel.h>
#include <lwip/dns.h>

// ---------- configuración ----------
const char* WIFI_SSID     = "";   // nombre de la red
const char* WIFI_PASSWORD = "";   // clave de la red

const char* BROKER = "broker.emqx.io";
const int   PUERTO = 1883;
const char* TEMA   = "esp32c3/joystick_01/data";

// Pines de la protoboard (en la PCB final: servos 5 y 6, tira 7, sensor 10)
const int PIN_S1     = 0;      // servo S1 (eje X del cardán, lo mueve el Y del stick)
const int PIN_S2     = 1;      // servo S2 (eje Y del cardán, lo mueve el X del stick)
const int PIN_SENSOR = 21;     // sensor IR de la meta: 0 = ve la canica
const int PIN_TIRA   = 7;      // DIN de la tira WS2812B
const int NUM_LEDS   = 30;     // cantidad de LEDs de la tira (ajustar al montarla)
const int BRILLO     = 80;     // 0-255: limita el consumo de la tira

const float LIMITE      = 12;  // inclinación máxima en grados (el cardán choca más allá)
const int   CENTRO_X    = 1882, CENTRO_Y = 1938;   // stick en reposo (control ESP32-S3 a 3V3)
const int   ZONA_MUERTA = 150; // cuentas del ADC alrededor del centro que no mueven nada
const float CENTRO_SERVO[2] = {90, 90};   // ángulo de cada servo con el laberinto plano

// ---------- objetos y estado ----------
WiFiClient red;
PubSubClient mqtt(red);
Adafruit_NeoPixel tira(NUM_LEDS, PIN_TIRA, NEO_GRB + NEO_KHZ800);

float destino[2] = {0, 0};     // grados pedidos a S1 y S2 (0 = plano)
float actual[2]  = {0, 0};     // grados que tiene cada servo ahora (se acerca suave al destino)
uint32_t tUltimoDato = 0, tIntento = 0;

// ---------- servos ----------
// 50 Hz y 14 bits: el pulso de 500-2400 µs se convierte al valor que entiende ledcWrite
uint32_t pulso(float grados) {
  float us = 500 + constrain(grados, 0, 180) * (2400 - 500) / 180.0;
  return us * 16383 / 20000;
}

// Lectura del stick (0-4095) -> -1..1, con zona muerta alrededor del centro
float normalizar(int valor, int centro) {
  int d = valor - centro;
  if (abs(d) < ZONA_MUERTA) return 0;
  float rango = d > 0 ? 4095 - centro - ZONA_MUERTA : centro - ZONA_MUERTA;
  return constrain((d - (d > 0 ? ZONA_MUERTA : -ZONA_MUERTA)) / rango, -1.0f, 1.0f);
}

// Llega un mensaje del broker: se calcula la inclinación pedida
void alRecibir(char* tema, byte* datos, unsigned int largo) {
  JsonDocument doc;
  if (deserializeJson(doc, datos, largo) || doc["x"].isNull() || doc["y"].isNull()) return;
  destino[0] = normalizar(doc["y"].as<int>(), CENTRO_Y) * LIMITE;
  destino[1] = normalizar(doc["x"].as<int>(), CENTRO_X) * LIMITE;
  // límite en círculo: en diagonal los dos ejes no llegan al máximo a la vez (la cajita no se acerca a la base)
  float r = sqrtf(destino[0] * destino[0] + destino[1] * destino[1]);
  if (r > LIMITE) { destino[0] *= LIMITE / r; destino[1] *= LIMITE / r; }
  tUltimoDato = millis();
}

// Cada 20 ms los servos avanzan hacia el destino (máximo 90 °/s, para que no den golpes)
void moverServos() {
  static uint32_t t = 0;
  if (millis() - t < 20) return;
  t = millis();
  if (millis() - tUltimoDato > 1500) destino[0] = destino[1] = 0;   // sin datos del control: laberinto plano
  const int pines[2] = {PIN_S1, PIN_S2};
  for (int i = 0; i < 2; i++) {
    actual[i] += constrain(destino[i] - actual[i], -1.8f, 1.8f);    // 1,8° cada 20 ms = 90 °/s
    ledcWrite(pines[i], pulso(CENTRO_SERVO[i] + actual[i]));
  }
}

// ---------- luces de la meta ----------
// Mientras el sensor ve la canica: arcoíris que corre por la tira. Si no la ve: tira apagada.
void luces() {
  static uint32_t t = 0;
  static uint16_t paso = 0;
  static bool prendida = false;
  bool meta = digitalRead(PIN_SENSOR) == LOW;
  if (!meta) {
    if (prendida) { tira.clear(); tira.show(); prendida = false; }
    return;
  }
  if (millis() - t < 20) return;
  t = millis();
  for (int i = 0; i < NUM_LEDS; i++) tira.setPixelColor(i, tira.ColorHSV(paso * 256 + i * 65536L / NUM_LEDS));
  tira.show();
  paso++;
  prendida = true;
}

// ---------- conexión (sin bloquear: los servos y las luces siguen funcionando mientras reconecta) ----------
void conectar() {
  if (WiFi.status() != WL_CONNECTED || mqtt.connected() || millis() - tIntento < 1000) return;
  tIntento = millis();
  ip_addr_t dns; IP_ADDR4(&dns, 8, 8, 8, 8); dns_setserver(0, &dns);   // el DNS de algunos repetidores falla
  String id = "laberinto-g7-" + String(random(10000, 99999));
  if (mqtt.connect(id.c_str())) { mqtt.subscribe(TEMA); Serial.println("MQTT conectado, escuchando el control"); }
  else Serial.printf("MQTT falló (rc=%d)\n", mqtt.state());
}

void setup() {
  Serial.begin(115200);
  ledcAttach(PIN_S1, 50, 14);
  ledcAttach(PIN_S2, 50, 14);
  pinMode(PIN_SENSOR, INPUT_PULLUP);
  tira.begin();
  tira.setBrightness(BRILLO);
  tira.show();                                       // empieza apagada
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  WiFi.setTxPower(WIFI_POWER_13dBm);                 // en esta placa: 8,5 dBm no conecta, 13 sí
  mqtt.setServer(BROKER, PUERTO);
  mqtt.setCallback(alRecibir);
  mqtt.setKeepAlive(5);
  mqtt.setSocketTimeout(2);
}

void loop() {
  conectar();
  mqtt.loop();
  moverServos();
  luces();
}
