#include <Arduino.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "LoRa_E22.h"
#include <WiFi.h>
#include <ArduinoJson.h>
#include <WiFiClientSecure.h>
#define ENABLE_SERVICE_AUTH
#define ENABLE_FIRESTORE
#include "wifi_config.h"
#include <FirebaseClient.h>
#include "ExampleFunctions.h"
#include <time.h>
#include <Fire_Base.h>
#include <FirebaseJson.h>
#include <map>

// ===================================================================
// Cache para último valor enviado por tipo de mensagem
// ===================================================================
std::map<uint32_t, int> lastSentValues;
std::map<uint32_t, unsigned long> lastForcedSendTime;  // Tempo do último envio forçado por ID
const unsigned long FORCE_SEND_INTERVAL = 30000;  // 30 segundos em milissegundos

// ===================================================================
// Declarações das Funções (Protótipos)
// ===================================================================

// --- Funções Principais e de Callback ---
String getTimestamp();
void processData(AsyncResult &aResult);
static void asyncCB(AsyncResult &r);

// --- Tarefas (Tasks) do FreeRTOS ---
void sender_task(void *pvParameters);
void lora_receive_task(void*);
void wifi_task(void *pvParameters);

// --- Funções de Configuração e Inicialização ---
void connect_wifi();
void setup_lora();
void setup_firebase();

// --- Funções Utilitárias de Baixo Nível (Estáticas) ---
static uint16_t crc16_ccitt_false(const uint8_t* data, size_t len);
static int slip_decode(const uint8_t* in, size_t in_len, uint8_t* out, size_t out_max);
static void print_can_frame(uint32_t id, uint8_t dlc, const uint8_t* data);
static void process_payload(const uint8_t* raw, size_t len);


ServiceAuth sa_auth(FIREBASE_CLIENT_EMAIL, FIREBASE_PROJECT_ID, PRIVATE_KEY, 3000 /* expire period in seconds (<= 3600) */);
FirebaseApp app;
SSL_CLIENT ssl_client;

using AsyncClient = AsyncClientClass;
AsyncClient aClient(ssl_client);

Firestore::Documents Documents;

AsyncResult firestoreResult;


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

// ==== QUEUE / IPC ====
#define QUEUE_LEN  32

typedef struct {
  uint32_t id;
  uint8_t dlc;
  uint8_t data[8];
  char timestamp[25];  // espaço para "YYYY-MM-DD HH:MM:SS"
} CanMessage;

static QueueHandle_t canQueue = NULL;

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

String getTimestamp() {
  time_t now;
  time(&now);

  struct tm timeinfo;
  gmtime_r(&now, &timeinfo);  // Use GMT/UTC time

  char buffer[25];
  strftime(buffer, sizeof(buffer), "%Y-%m-%dT%H:%M:%SZ", &timeinfo);

  return String(buffer);  // Ex.: "2025-09-17T01:11:02Z" in UTC
}

// --------------------------------------------------
// process_payload (AGORA: apenas valida + enfileira)
// --------------------------------------------------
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

  // Enfileira o CAN message 
  if (canQueue == NULL) {
    Serial.println("⚠️ canQueue não inicializada - descartando mensagem");
    return;
  }

  CanMessage msg;
  msg.id = id;
  msg.dlc = dlc;
  memset(msg.data, 0, sizeof(msg.data));
  memcpy(msg.data, data, dlc);
  strncpy(msg.timestamp, getTimestamp().c_str(), sizeof(msg.timestamp));
  msg.timestamp[sizeof(msg.timestamp)-1] = '\0'; 

  // Envia sem bloquear (0 ticks). Se fila cheia, descarta e loga.
  if (xQueueSend(canQueue, &msg, 0) != pdTRUE) {
    Serial.println("⚠️ Fila cheia — descartando mensagem LoRa");
  } else {
    // opcional: log leve (já fizemos print_can_frame acima)
  }
}

// ============================================================
// CALLBACK FIRESTORE
// ============================================================
void processData(AsyncResult &aResult) {
  if (!aResult.isResult()) return;
  if (aResult.isError()) {
    Serial.printf("🔥 Firestore erro: %s (code %d)\n", aResult.error().message().c_str(), aResult.error().code());
  }
  if (aResult.available()) {
    Serial.printf("✅ Firestore resposta: %s\n", aResult.c_str());
  }
}

void sender_task(void *pvParameters) {
  CanMessage msg;
  for (;;) {
    if (xQueueReceive(canQueue, &msg, portMAX_DELAY) != pdTRUE) continue;

    // ID do usuário e da máquina (fixos para simplificar)
    String user_id = "szBGZxOl3qgOL0MimGtrJAqwa6r1";
    String machine_id = "tractor1";

    // Nome da coleção principal conforme o tipo de mensagem
    String collection;
    if (msg.id == 0x18FEF400) collection = "fuel_main";
    else if (msg.id == 0x18FEF500) collection = "temperature";
    else if (msg.id == 0x18FEF600) collection = "spray_liters";
    else if (msg.id == 0x18FEF700) collection = "seed_count";
    else if (msg.id == 0x18F00400) collection = "speed";
    else continue;

    if (!(WiFi.status() == WL_CONNECTED && app.ready())) continue;

    int value = 0;
    switch (msg.id) {
      case 0x18FEF400: value = msg.data[3]; break;
      case 0x18FEF500: value = msg.data[3]; break;
      case 0x18FEF600: value = (msg.data[3] << 8) | msg.data[4]; break;
      case 0x18FEF700: value = (msg.data[3] << 8) | msg.data[4]; break;
      case 0x18F00400: value = msg.data[3]; break;
    }

    // Obtém o tempo atual
    unsigned long currentTime = millis();
    
    // Verifica se é hora de fazer um envio forçado
    bool forceSend = false;
    auto lastForced = lastForcedSendTime.find(msg.id);
    if (lastForced == lastForcedSendTime.end() || 
        (currentTime - lastForced->second) >= FORCE_SEND_INTERVAL) {
      forceSend = true;
      lastForcedSendTime[msg.id] = currentTime;
      Serial.printf("⏰ Envio forçado por tempo: ID=0x%08lX valor=%d\n", msg.id, value);
    }

    // Verifica se o valor é diferente do último enviado para este tipo de mensagem
    auto lastValue = lastSentValues.find(msg.id);
    if (!forceSend && lastValue != lastSentValues.end() && lastValue->second == value) {
      // Valor é igual ao último enviado e não é envio forçado, descarta a mensagem
      Serial.printf("📝 Mensagem descartada (valor igual ao anterior): ID=0x%08lX valor=%d\n", 
                    msg.id, value);
      continue;
    }

    // Atualiza o último valor enviado para este tipo de mensagem
    lastSentValues[msg.id] = value;

    // Documento com campos unificados (timestamp como tipo timestamp; value como number)
    Document<Values::Value> bodyDoc;
    bodyDoc.add("user_id", Values::Value(Values::StringValue(user_id)));
    bodyDoc.add("machine_id", Values::Value(Values::StringValue(machine_id)));
    // timestamp -> TimestampValue (tipo timestamp no Firestore)
    bodyDoc.add("timestamp", Values::Value(Values::TimestampValue(getTimestamp())));
    // value -> Number (inteiro). Para valores fracionários use DoubleValue.
    bodyDoc.add("value", Values::Value(Values::IntegerValue((int64_t)value)));

    // Cria o parent padrão (não mexe no app nem autenticação)
    Firestore::Parent parent(FIREBASE_PROJECT_ID, "(default)");
    DocumentMask mask;

    // Novo caminho: coleção principal sem níveis extras
    // (Firestore criará docId automaticamente)
    String documentPath = collection;

    // Cria documento (auto ID)
    String resp = Documents.createDocument(aClient, parent, documentPath, mask, bodyDoc);

    Serial.printf("📤 Enviado para Firestore (%s): user=%s machine=%s value=%d resp=%s\n",
                  collection.c_str(), user_id.c_str(), machine_id.c_str(), value, resp.c_str());
  }
}


void lora_receive_task(void*) {
  static uint8_t slip_buf[RX_SLIP_BUF];
  static size_t  slip_len = 0;

  // buffer não fica mais na stack
  static uint8_t raw[RX_RAW_BUF];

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

// ============================================================
// CONFIGURA FIREBASE (setup_firebase)
// ============================================================
void setup_firebase() {
  Serial.println("🔗 Conectando ao Firestore...");

  set_ssl_client_insecure_and_buffer(ssl_client);

  // Define o tempo antes da autenticação (obrigatório com ServiceAuth)
  app.setTime(get_ntp_time());

  initializeApp(aClient, app, getAuth(sa_auth), auth_debug_print, "🔐 authTask");

  while (!app.ready()) {
    app.loop();
    delay(10);
  }

  app.getApp<Firestore::Documents>(Documents);

  Serial.println("✅ Firestore pronto!");
}

void setup() {
  Serial.begin(9600);
  Serial.println("🔧 ESP32 aguardando quadros SLIP...");
  connect_wifi(); 
  setup_firebase();
  setup_lora();
  //configTime(-10800, 0, "a.st1.ntp.br", "b.st1.ntp.br", "pool.ntp.org");
  Serial.println("⏳ Aguardando sincronização NTP...");
  setenv("TZ", "America/Sao_Paulo", 1); // timezone humana
  tzset();
   configTime(-54000, 0, "a.st1.ntp.br", "b.st1.ntp.br", "pool.ntp.org");

  // Aguarda sincronização NTP
  time_t now = 0;
  int retries = 0;
  while (time(&now) < 100000 && retries < 20) {
    delay(500);
    Serial.print(".");
    retries++;
  }
  if (time(&now) < 100000) {
    Serial.println("\n❌ Falha na sincronização NTP!");
  } else {
    Serial.println("\n✅ NTP sincronizado!");
  }

  // cria fila (IPC)
  canQueue = xQueueCreate(QUEUE_LEN, sizeof(CanMessage));
  if (!canQueue) {
    Serial.println("❌ Falha ao criar canQueue");
  }

  // Cria task para monitorar WiFi
  xTaskCreatePinnedToCore(wifi_task, "WiFiTask", 4096, NULL, 1, NULL, 1);
  
  // Task do LoRa (stack aumentado para evitar stack overflow)
  xTaskCreatePinnedToCore(lora_receive_task, "LoRaRX", 12288, NULL, 1, NULL, 1);

  // Task de envio (consome a fila e manda para Firebase)
  xTaskCreatePinnedToCore(sender_task, "Sender", 10240, NULL, 1, NULL, 1);
}


void loop() {
  app.loop();
}

