#pragma once

#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

// Inicializa o transmissor IR com defaults internos:
// - resolution: 1 MHz (1 tick = 1 us)
// - carrier: 38 kHz
// - duty: 33%
// - gap: 40 ms
esp_err_t ir_tx_init_default(int gpio);

// Envia o frame "ligar"
esp_err_t ir_tx_send_on(void);

// Envia o frame "desligar"
esp_err_t ir_tx_send_off(void);

// (Opcional) Ajusta carrier/duty após init (se quiser testar 36k/40k)
esp_err_t ir_tx_set_carrier(uint32_t carrier_hz, uint8_t duty_percent);

// (Opcional) Ajusta gap entre frames (em microsegundos)
esp_err_t ir_tx_set_gap_us(uint32_t gap_us);

#ifdef __cplusplus
}
#endif
