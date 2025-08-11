#include <Arduino.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "LoRa_E22.h"
#include <ArduinoJson.h>

// Definição dos pinos UART
#define LORA_UART Serial1
#define LORA_TX_PIN 17
#define LORA_RX_PIN 16

// Instância do módulo LoRa com referência correta ao Serial1 ...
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

void loop() {}
