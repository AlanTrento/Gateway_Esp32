#include <Arduino.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "LoRa_E22.h"
#include <ArduinoJson.h>

// Definição dos pinos UART
#define LORA_UART Serial1
#define LORA_TX_PIN 16//old17
#define LORA_RX_PIN 17//16

// Delimitadores
static const char* START_TAG = "<START>";
static const char* END_TAG   = "<END>";
#define RX_BUF_SIZE 512

LoRa_E22 e22ttl(&LORA_UART); // se estiver usando a lib, ok – só para .begin()

void setup_lora() {
  LORA_UART.begin(9600, SERIAL_8N1, LORA_RX_PIN, LORA_TX_PIN);
  delay(300);
  e22ttl.begin(); // inicializa o módulo (modo transparente já basta)
  while (LORA_UART.available()) LORA_UART.read(); // limpa lixo
}

void process_frame(const char* json, size_t len) {
  // json já é somente o conteúdo entre <START> ... <END>
  StaticJsonDocument<256> doc;
  DeserializationError err = deserializeJson(doc, json, len);
  if (err) {
    Serial.print("JSON falhou: "); Serial.println(err.c_str());
    Serial.print("RAW: "); Serial.write(json, len); Serial.println();
    return;
  }

  const char* id = doc["id"] | "?";
  int dlc       = doc["dlc"] | -1;
  JsonArray data = doc["data"].as<JsonArray>();

  Serial.printf("ID: %s | DLC: %d | Data:", id, dlc);
  for (JsonVariant v : data) {
    const char* s = v.as<const char*>();
    Serial.printf(" %s", s ? s : "??");
  }
  Serial.println();
}

void lora_receive_task(void*) {
  static char   buf[RX_BUF_SIZE];
  static size_t used = 0;

  for (;;) {
    while (LORA_UART.available()) {
      char c = (char)LORA_UART.read();

      // acumula no buffer (com proteção a overflow)
      if (used < RX_BUF_SIZE - 1) buf[used++] = c;
      else { used = 0; } // overflow: zera e recomeça (simples e seguro)

      // procure por <START> e <END>
      // 1) acha END primeiro?
      char* startp = nullptr;
      char* endp   = nullptr;

      // procura do começo do buffer até o usado
      buf[used] = 0; // facilita usar strstr
      startp = strstr(buf, START_TAG);
      if (startp) {
        endp = strstr(startp + strlen(START_TAG), END_TAG);
      }

      if (startp && endp) {
        // extrai payload entre tags
        char* payload = startp + strlen(START_TAG);
        size_t plen = (size_t)(endp - payload);

        process_frame(payload, plen);

        // remove do buffer tudo até depois de <END>
        size_t tail = used - (size_t)((endp - buf) + strlen(END_TAG));
        memmove(buf, endp + strlen(END_TAG), tail);
        used = tail;
        buf[used] = 0;
      }
    }
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

void setup() {
  Serial.begin(9600);
  Serial.println("ESP32 aguardando frames <START>...<END>...");
  setup_lora();

  xTaskCreatePinnedToCore(lora_receive_task, "LoRaRX", 4096, NULL, 1, NULL, 1);
}

void loop() {}


/*// Instância do módulo LoRa com referência correta ao Serial1 ...
LoRa_E22 e22ttl(&LORA_UART);

void setup_lora() {
    // Inicializa a UART para comunicação com o módulo LoRa
    LORA_UART.begin(9600, SERIAL_8N1, LORA_RX_PIN, LORA_TX_PIN);
    delay(500); // Pequeno delay para estabilização

    // Inicializa o módulo E22
    bool success = e22ttl.begin();
    if (success) {
        Serial.println(" E220 inicializado com sucesso!");
    } else {
        Serial.println(" Falha ao inicializar o E220.");
        Serial.println("Verifique conexões, taxa de transmissão ou configurações do módulo.");
    }

    // Limpa buffer UART após inicialização
    while (LORA_UART.available()) {
        LORA_UART.read();
    }
}
/* codigo antigo
void lora_receive_task(void *parameter) {
    for (;;) {
        if (e22ttl.available() > 1) {
            ResponseContainer rc = e22ttl.receiveMessageUntil('\n');

            if (rc.status.code != E22_SUCCESS) {
                Serial.print(" Erro na recepção: ");
                Serial.println(rc.status.getResponseDescription());
            } else {
                Serial.println(" Mensagem recebida:");
                Serial.println(rc.data);

                JsonDocument doc;  // Substitui StaticJsonDocument<256>
                DeserializationError error = deserializeJson(doc, rc.data);

                if (!error) {
                    const char* id = doc["id"];
                    int dlc = doc["dlc"];
                    JsonArray data = doc["data"];

                    Serial.printf("ID: %s\n", id);
                    Serial.printf("DLC: %d\n", dlc);
                    Serial.print("Data: ");
                    for (int i = 0; i < data.size(); i++) {
                        Serial.printf("%02X ", data[i].as<int>());
                    }
                    Serial.println();
                } else {
                    Serial.print("Erro ao parsear JSON: ");
                    Serial.println(error.c_str());
                }
            }
        }

        vTaskDelay(pdMS_TO_TICKS(100));
    }
}
*/
/* novo
void lora_receive_task(void *parameter) {
    static String buffer = "";

    for (;;) {
        while (LORA_UART.available()) {
            char c = LORA_UART.read();
            buffer += c;

            // Detecta fim de mensagem
            if (buffer.endsWith("<END>")) {
                int startIndex = buffer.indexOf("<START>");
                if (startIndex != -1) {
                    String jsonStr = buffer.substring(startIndex + 7, buffer.length() - 5);
                    Serial.println("Mensagem completa recebida:");
                    Serial.println(jsonStr);

                    // Parse JSON
                    JsonDocument doc;
                    DeserializationError error = deserializeJson(doc, jsonStr);
                    if (!error) {
                        const char* id = doc["id"];
                        int dlc = doc["dlc"];
                        JsonArray data = doc["data"];

                        Serial.printf("ID: %s\n", id);
                        Serial.printf("DLC: %d\n", dlc);
                        Serial.print("Data: ");
                        for (int i = 0; i < data.size(); i++) {
                            Serial.printf("%02X ", data[i].as<int>());
                        }
                        Serial.println();
                    } else {
                        Serial.print("Erro ao parsear JSON: ");
                        Serial.println(error.c_str());
                    }
                }
                buffer = ""; // limpa para próxima mensagem
            }
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}


void lora_receive_task(void *parameter) {
    for (;;) {
        while (LORA_UART.available()) {
            char c = LORA_UART.read();
            Serial.write(c); // imprime direto, sem parse
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

void setup() {
    Serial.begin(9600);
    Serial.println("🔧 ESP32 iniciado. Aguardando mensagens...");

    setup_lora();

    BaseType_t task_created = xTaskCreate(
        lora_receive_task,
        "LoRa Receive Task",
        4096,
        NULL,
        1,
        NULL
    );

    if (task_created != pdPASS) {
        Serial.println(" Falha ao criar a tarefa LoRa Receive Task.");
    }
}

void loop() {}*/
