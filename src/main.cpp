#include <Arduino.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "LoRa_E22.h"
#include <WiFi.h>         // Biblioteca de WiFi 
#include <ArduinoJson.h>  // ajuda na montagem do JSON
#include <WiFiClientSecure.h>
#define ENABLE_USER_AUTH
#define ENABLE_DATABASE
#include "wifi_config.h" 
#include <FirebaseClient.h>
#include "ExampleFunctions.h"
#include "Fire_Base.h"

FirebaseApp app;
RealtimeDatabase Database;

UserAuth user_auth(API_KEY, USER_EMAIL, USER_PASSWORD, 3000);
// cria o cliente SSL definido pelo header de utilidades
SSL_CLIENT ssl_client;

// cria o cliente assíncrono com o SSL dentro
using AsyncClient = AsyncClientClass;
AsyncClient aClient(ssl_client);

AsyncResult databaseResult;

// ==== UART E220 ====
#define LORA_UART  Serial1
#define LORA_TX_PIN 16
#define LORA_RX_PIN 17

// ==== SLIP ====
static const uint8_t SLIP_END     = 0xC0;
static const uint8_t SLIP_ESC     = 0xDB;
static const uint8_t SLIP_ESC_END = 0xDC;
static const uint8_t SLIP_ESC_ESC = 0xDD;

#define RX_SLIP_BUF  256   // buffer do quadro codificado
#define RX_RAW_BUF    64   // payload decodificado (16 bytes típicos; 64 é folgado)

LoRa_E22 e22ttl(&LORA_UART);

static void asyncCB(AsyncResult &r) {
  if (r.isError()) {
    Serial.printf("🔥 Firebase erro: %s (code %d)\n",
                  r.error().message().c_str(), r.error().code());
  }
}

// CRC16-CCITT (FALSE) – poly 0x1021, init 0xFFFF, no xorout
static uint16_t crc16_ccitt_false(const uint8_t* data, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; ++i) {
    crc ^= (uint16_t)data[i] << 8;
    for (int b = 0; b < 8; ++b) {
      crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : (crc << 1);
    }
  }
  return crc;
}

// Decodifica SLIP (in -> quadro entre ENDs, sem o END)
static int slip_decode(const uint8_t* in, size_t in_len, uint8_t* out, size_t out_max) {
  size_t o = 0;
  for (size_t i = 0; i < in_len; ++i) {
    uint8_t c = in[i];
    if (c == SLIP_ESC) {
      if (i + 1 >= in_len) return -1; // escape quebrado
      uint8_t n = in[++i];
      if      (n == SLIP_ESC_END) c = SLIP_END;
      else if (n == SLIP_ESC_ESC) c = SLIP_ESC;
      else return -2; // escape inválido
    }
    if (o >= out_max) return -3; // overflow de saída
    out[o++] = c;
  }
  return (int)o;
}

static void print_can_frame(uint32_t id, uint8_t dlc, const uint8_t* data) {
  Serial.printf("ID: 0x%08lX | DLC: %u | Data:", id, dlc);
  for (uint8_t i = 0; i < dlc; ++i) Serial.printf(" %02X", data[i]);
  Serial.println();
}
/*
static void process_payload(const uint8_t* raw, size_t len) {
  if (len < 8) { Serial.println("⚠️ Payload curto"); return; }

  uint16_t rx_crc = ((uint16_t)raw[len-2] << 8) | raw[len-1];
  uint16_t calc   = crc16_ccitt_false(raw, len - 2);
  if (rx_crc != calc) {
    Serial.printf("⚠️ CRC inválido (rx=%04X calc=%04X)\n", rx_crc, calc);
    return;
  }

  uint8_t type = raw[0];
  if (type != 0x01) {
    Serial.printf("⚠️ Tipo desconhecido: 0x%02X\n", type);
    return;
  }

  uint32_t id = ((uint32_t)raw[1] << 24) | ((uint32_t)raw[2] << 16) |
                ((uint32_t)raw[3] << 8)  | (uint32_t)raw[4];

  uint8_t dlc = raw[5];
  if (dlc > 8) { Serial.println("⚠️ DLC > 8"); return; }
  if (len < (size_t)(1 + 4 + 1 + dlc + 2)) { Serial.println("⚠️ Payload truncado"); return; }

  const uint8_t* data = &raw[6];
  print_can_frame(id, dlc, data);

  if (WiFi.status() == WL_CONNECTED && app.ready()) {
    JsonDocument doc;
    doc["temp"] = 25;
    doc["hum"] = 60;

    String uid = app.getUid().c_str();  // UID do usuário logado
    String basePath = "users/" + uid + "/maquinas/tractor1/";
    String sensorPath;

    if (id == 0x18FEF400) {
      doc["valor"] = data[0];
      sensorPath = basePath + "fuel_main";
    } else if (id == 0x18FEF500) {
      doc["valor"] = data[0];
      sensorPath = basePath + "temperature";
    } else if (id == 0x18FEF600) {
      doc["valor"] = data[0];
      sensorPath = basePath + "spray_liters";
    } else if (id == 0x18FEF700) {
      doc["valor"] = data[0];
      sensorPath = basePath + "seed_count";
    }

    if (sensorPath.length() > 0) {
      String jsonStr;
      serializeJson(doc, jsonStr);
      Database.push<String>(aClient, sensorPath, jsonStr, asyncCB);
      Serial.printf("📤 Enviado %s → %s\n", sensorPath.c_str(), jsonStr.c_str());
    }
  }
}
*/
static void process_payload(const uint8_t* raw, size_t len) {
  if (len < 8) { Serial.println("⚠️ Payload curto"); return; }

  uint16_t rx_crc = ((uint16_t)raw[len-2] << 8) | raw[len-1];
  uint16_t calc   = crc16_ccitt_false(raw, len - 2);
  if (rx_crc != calc) {
    Serial.printf("⚠️ CRC inválido (rx=%04X calc=%04X)\n", rx_crc, calc);
    return;
  }

  uint8_t type = raw[0];
  if (type != 0x01) {
    Serial.printf("⚠️ Tipo desconhecido: 0x%02X\n", type);
    return;
  }

  uint32_t id = ((uint32_t)raw[1] << 24) | ((uint32_t)raw[2] << 16) |
                ((uint32_t)raw[3] << 8)  | (uint32_t)raw[4];

  uint8_t dlc = raw[5];
  if (dlc > 8) { Serial.println("⚠️ DLC > 8"); return; }
  if (len < (size_t)(1 + 4 + 1 + dlc + 2)) { Serial.println("⚠️ Payload truncado"); return; }

  const uint8_t* data = &raw[6];
  print_can_frame(id, dlc, data);

  if (WiFi.status() == WL_CONNECTED && app.ready()) {

    // -------------------------------------------------------
    // IMPORTANTE: certifique-se de que NÃO exista outra
    // declaração "JsonDocument doc;" duplicada neste escopo.
    // -------------------------------------------------------

    // (AVISO) StaticJsonDocument gera apenas um warning — pode ficar assim.
    JsonDocument doc;  // ajuste o tamanho se necessário
    doc["temp"] = 25;
    doc["hum"]  = 60;

    String uid = app.getUid().c_str();  // UID do usuário logado
    String basePath = "users/" + uid + "/maquinas/tractor1/";
    String sensorPath;

    if (id == 0x18FEF400) {
      doc["valor"] = data[0];
      sensorPath = basePath + "fuel_main";
    } else if (id == 0x18FEF500) {
      doc["valor"] = data[0];
      sensorPath = basePath + "temperature";
    } else if (id == 0x18FEF600) {
      doc["valor"] = data[0];
      sensorPath = basePath + "spray_liters";
    } else if (id == 0x18FEF700) {
      doc["valor"] = data[0];
      sensorPath = basePath + "seed_count";
    }

    if (sensorPath.length() > 0) {
    
      String body;
      serializeJson(doc, body); // converte JsonDocument para String JSON

      // Construir um object_t a partir do JSON (object_t é suportado pela lib)
      object_t bodyObj(body.c_str());

      // Envia como objeto JSON (bodyObj é object_t), com callback asyncCB
      //Database.push(aClient, sensorPath, bodyObj, asyncCB);

     // Serial.printf("📤 Enviado JSON em %s → %s\n", sensorPath.c_str(), body.c_str());
    }
  }
}



void lora_receive_task(void*) {
  static uint8_t slip_buf[RX_SLIP_BUF];
  static size_t  slip_len = 0;

  uint8_t raw[RX_RAW_BUF];

  for (;;) {
    while (LORA_UART.available()) {
      uint8_t c = (uint8_t)LORA_UART.read();

      if (c == SLIP_END) {
        // Temos um quadro?
        if (slip_len > 0) {
          int n = slip_decode(slip_buf, slip_len, raw, sizeof(raw));
          if (n > 0) {
            process_payload(raw, (size_t)n);
          } else {
            Serial.printf("⚠️ SLIP decode err %d (len=%u)\n", n, (unsigned)slip_len);
          }
          slip_len = 0;
        }
      } else {
        if (slip_len < sizeof(slip_buf)) slip_buf[slip_len++] = c;
        else {
          Serial.println("⚠️ SLIP buffer overflow, descartando quadro");
          slip_len = 0; // descarta quadro atual
        }
      }
    }
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

void setup_lora() {
  LORA_UART.setRxBufferSize(2048);
  LORA_UART.begin(9600, SERIAL_8N1, LORA_RX_PIN, LORA_TX_PIN);
  delay(200);
  e22ttl.begin();
  while (LORA_UART.available()) LORA_UART.read();
}

// Task que monitora a conexão WiFi
void wifi_task(void *pvParameters) {
  for (;;) {
    if (WiFi.status() != WL_CONNECTED) {
      Serial.println("⚠️ WiFi desconectado! Tentando reconectar...");
      WiFi.disconnect();
      WiFi.begin(WIFI_SSID, WIFI_PASS);

      int tentativas = 0;
      while (WiFi.status() != WL_CONNECTED && tentativas < 20) {
        delay(500);
        Serial.print(".");
        tentativas++;
      }

      if (WiFi.status() == WL_CONNECTED) {
        Serial.println("\n✅ WiFi reconectado!");
        Serial.print("📍 Novo IP: ");
        Serial.println(WiFi.localIP());
      } else {
        Serial.println("\n❌ Falha ao reconectar WiFi.");
      }
    }
    vTaskDelay(pdMS_TO_TICKS(10000)); // Verifica a cada 10s
  }
}

void connect_wifi() {
  Serial.print("📡 Conectando ao WiFi: ");
  Serial.println(WIFI_SSID);

  WiFi.begin(WIFI_SSID, WIFI_PASS);

  int tentativas = 0;
  while (WiFi.status() != WL_CONNECTED && tentativas < 20) {
    delay(500);
    Serial.print(".");
    tentativas++;
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("\n✅ WiFi conectado!");
    Serial.print("📍 IP: ");
    Serial.println(WiFi.localIP());
  } else {
    Serial.println("\n❌ Falha ao conectar no WiFi.");
  }
}

void setup_firebase() {
  Serial.println("🔗 Conectando ao Firebase...");

  set_ssl_client_insecure_and_buffer(ssl_client);

  initializeApp(aClient, app, getAuth(user_auth), auth_debug_print, "🔐 authTask");
  app.getApp<RealtimeDatabase>(Database);
  Database.url(DATABASE_URL);
}

void setup() {
  Serial.begin(9600);
  Serial.println("🔧 ESP32 aguardando quadros SLIP...");
  connect_wifi(); 
  setup_firebase();
  setup_lora();

   // Cria task para monitorar WiFi
  xTaskCreatePinnedToCore(wifi_task, "WiFiTask", 4096, NULL, 1, NULL, 1);
  
  // Task do LoRa
  xTaskCreatePinnedToCore(lora_receive_task, "LoRaRX", 4096, NULL, 1, NULL, 1);
}

void loop() {
  app.loop();
  Database.loop();

  if (app.ready()) {
    static bool once = false;
    if (!once) {
      Serial.printf("✅ Firebase pronto! UID: %s\n", app.getUid().c_str());
      once = true;
    }
  }
}
