#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_log.h"
#include "ir_tx.h"

static const char *TAG = "APP";

typedef enum {
    IR_CMD_ON = 1,
    IR_CMD_OFF = 2,
} ir_cmd_t;

static QueueHandle_t s_ir_q = NULL;

static void ir_control_task(void *arg)
{
    (void)arg;

    // Inicializa IR dentro da task
    ESP_ERROR_CHECK(ir_tx_init_default(18)); // GPIO do emissor (mude aqui)
    // Se quiser testar outra portadora:
    // ESP_ERROR_CHECK(ir_tx_set_carrier(38000, 33));
    // ESP_ERROR_CHECK(ir_tx_set_gap_us(40000));

    ESP_LOGI(TAG, "ir_control_task pronta. Aguardando comandos...");

    ir_cmd_t cmd;
    while (1) {
        if (xQueueReceive(s_ir_q, &cmd, portMAX_DELAY) == pdTRUE) {

            if (cmd == IR_CMD_ON) {
                ESP_LOGW(TAG, "TASK: LIGAR");
                esp_err_t err = ir_tx_send_on();
                if (err != ESP_OK) ESP_LOGE(TAG, "ir_tx_send_on: %s", esp_err_to_name(err));

            } else if (cmd == IR_CMD_OFF) {
                ESP_LOGW(TAG, "TASK: DESLIGAR");
                esp_err_t err = ir_tx_send_off();
                if (err != ESP_OK) ESP_LOGE(TAG, "ir_tx_send_off: %s", esp_err_to_name(err));

            } else {
                ESP_LOGW(TAG, "Comando desconhecido: %d", (int)cmd);
            }
        }
    }
}

void app_main(void)
{
    s_ir_q = xQueueCreate(8, sizeof(ir_cmd_t));
    if (!s_ir_q) {
        ESP_LOGE(TAG, "Falha ao criar fila IR");
        return;
    }

    xTaskCreate(ir_control_task, "ir_control_task", 4096, NULL, 8, NULL);

    // Demonstração: manda ON/OFF a cada 8s
    while (1) {
        ir_cmd_t cmd_on = IR_CMD_ON;
        ESP_LOGI(TAG, "MAIN: enviando ON");
        xQueueSend(s_ir_q, &cmd_on, portMAX_DELAY);
        vTaskDelay(pdMS_TO_TICKS(8000));

        ir_cmd_t cmd_off = IR_CMD_OFF;
        ESP_LOGI(TAG, "MAIN: enviando OFF");
        xQueueSend(s_ir_q, &cmd_off, portMAX_DELAY);
        vTaskDelay(pdMS_TO_TICKS(8000));
    }
}
