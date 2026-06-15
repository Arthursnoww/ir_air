#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_rom_sys.h"       // esp_rom_delay_us
#include "driver/rmt_tx.h"
#include "driver/rmt_encoder.h"
#include "ir_tx.h"



static const char *TAG = "IR_TX";

// ===================== DEFAULTS INTERNOS =====================
#define IR_TX_DEFAULT_RESOLUTION_HZ   1000000   // 1 tick = 1 us
#define IR_TX_DEFAULT_CARRIER_HZ      38000
#define IR_TX_DEFAULT_DUTY_PERCENT    33
#define IR_TX_DEFAULT_GAP_US          40000

// ===================== FRAMES (RX DEMODULADO) =====================
// duration0 -> MARK (carrier ON)
// duration1 -> SPACE (carrier OFF)

#define ON_NUM_SYMBOLS   100
#define OFF_NUM_SYMBOLS  100

// ---------- DESLIGAR (100 símbolos) ----------
static const rmt_symbol_word_t RX_OFF_SIG[OFF_NUM_SYMBOLS] = {
  { .level0=0, .duration0=4367, .level1=1, .duration1=4419 },
  { .level0=0, .duration0=508,  .level1=1, .duration1=1671 },
  { .level0=0, .duration0=488,  .level1=1, .duration1=612  },
  { .level0=0, .duration0=481,  .level1=1, .duration1=1694 },
  { .level0=0, .duration0=483,  .level1=1, .duration1=1694 },
  { .level0=0, .duration0=485,  .level1=1, .duration1=591  },
  { .level0=0, .duration0=478,  .level1=1, .duration1=597  },
  { .level0=0, .duration0=483,  .level1=1, .duration1=1667 },
  { .level0=0, .duration0=476,  .level1=1, .duration1=626  },
  { .level0=0, .duration0=476,  .level1=1, .duration1=600  },
  { .level0=0, .duration0=448,  .level1=1, .duration1=1728 },
  { .level0=0, .duration0=481,  .level1=1, .duration1=595  },
  { .level0=0, .duration0=454,  .level1=1, .duration1=622  },
  { .level0=0, .duration0=482,  .level1=1, .duration1=1673 },
  { .level0=0, .duration0=509,  .level1=1, .duration1=1691 },
  { .level0=0, .duration0=482,  .level1=1, .duration1=593  },
  { .level0=0, .duration0=479,  .level1=1, .duration1=1697 },
  { .level0=0, .duration0=479,  .level1=1, .duration1=598  },
  { .level0=0, .duration0=485,  .level1=1, .duration1=1691 },
  { .level0=0, .duration0=484,  .level1=1, .duration1=1667 },
  { .level0=0, .duration0=509,  .level1=1, .duration1=1670 },
  { .level0=0, .duration0=479,  .level1=1, .duration1=1693 },
  { .level0=0, .duration0=478,  .level1=1, .duration1=627  },
  { .level0=0, .duration0=486,  .level1=1, .duration1=1662 },
  { .level0=0, .duration0=511,  .level1=1, .duration1=1693 },
  { .level0=0, .duration0=482,  .level1=1, .duration1=1671 },
  { .level0=0, .duration0=478,  .level1=1, .duration1=621  },
  { .level0=0, .duration0=483,  .level1=1, .duration1=592  },
  { .level0=0, .duration0=483,  .level1=1, .duration1=593  },
  { .level0=0, .duration0=482,  .level1=1, .duration1=593  },
  { .level0=0, .duration0=453,  .level1=1, .duration1=1723 },
  { .level0=0, .duration0=453,  .level1=1, .duration1=624  },
  { .level0=0, .duration0=480,  .level1=1, .duration1=595  },
  { .level0=0, .duration0=447,  .level1=1, .duration1=1729 },
  { .level0=0, .duration0=455,  .level1=1, .duration1=1723 },
  { .level0=0, .duration0=455,  .level1=1, .duration1=1694 },
  { .level0=0, .duration0=509,  .level1=1, .duration1=595  },
  { .level0=0, .duration0=482,  .level1=1, .duration1=593  },
  { .level0=0, .duration0=451,  .level1=1, .duration1=625  },
  { .level0=0, .duration0=481,  .level1=1, .duration1=594  },
  { .level0=0, .duration0=482,  .level1=1, .duration1=593  },
  { .level0=0, .duration0=479,  .level1=1, .duration1=596  },
  { .level0=0, .duration0=459,  .level1=1, .duration1=617  },
  { .level0=0, .duration0=454,  .level1=1, .duration1=621  },
  { .level0=0, .duration0=484,  .level1=1, .duration1=1692 },
  { .level0=0, .duration0=485,  .level1=1, .duration1=1666 },
  { .level0=0, .duration0=505,  .level1=1, .duration1=1671 },
  { .level0=0, .duration0=506,  .level1=1, .duration1=1671 },
  { .level0=0, .duration0=506,  .level1=1, .duration1=1674 },
  { .level0=0, .duration0=480,  .level1=1, .duration1=5260 },
  { .level0=0, .duration0=4391, .level1=1, .duration1=4419 },
  { .level0=0, .duration0=477,  .level1=1, .duration1=1704 },
  { .level0=0, .duration0=504,  .level1=1, .duration1=594  },
  { .level0=0, .duration0=453,  .level1=1, .duration1=1697 },
  { .level0=0, .duration0=510,  .level1=1, .duration1=1671 },
  { .level0=0, .duration0=505,  .level1=1, .duration1=593  },
  { .level0=0, .duration0=454,  .level1=1, .duration1=622  },
  { .level0=0, .duration0=454,  .level1=1, .duration1=1722 },
  { .level0=0, .duration0=455,  .level1=1, .duration1=620  },
  { .level0=0, .duration0=484,  .level1=1, .duration1=591  },
  { .level0=0, .duration0=451,  .level1=1, .duration1=1704 },
  { .level0=0, .duration0=502,  .level1=1, .duration1=594  },
  { .level0=0, .duration0=454,  .level1=1, .duration1=623  },
  { .level0=0, .duration0=481,  .level1=1, .duration1=1668 },
  { .level0=0, .duration0=510,  .level1=1, .duration1=1669 },
  { .level0=0, .duration0=507,  .level1=1, .duration1=593  },
  { .level0=0, .duration0=481,  .level1=1, .duration1=1670 },
  { .level0=0, .duration0=479,  .level1=1, .duration1=622  },
  { .level0=0, .duration0=452,  .level1=1, .duration1=1700 },
  { .level0=0, .duration0=478,  .level1=1, .duration1=1698 },
  { .level0=0, .duration0=506,  .level1=1, .duration1=1671 },
  { .level0=0, .duration0=505,  .level1=1, .duration1=1672 },
  { .level0=0, .duration0=480,  .level1=1, .duration1=622  },
  { .level0=0, .duration0=480,  .level1=1, .duration1=1669 },
  { .level0=0, .duration0=480,  .level1=1, .duration1=1701 },
  { .level0=0, .duration0=476,  .level1=1, .duration1=1701 },
  { .level0=0, .duration0=478,  .level1=1, .duration1=620  },
  { .level0=0, .duration0=453,  .level1=1, .duration1=622  },
  { .level0=0, .duration0=480,  .level1=1, .duration1=595  },
  { .level0=0, .duration0=452,  .level1=1, .duration1=623  },
  { .level0=0, .duration0=452,  .level1=1, .duration1=1702 },
  { .level0=0, .duration0=503,  .level1=1, .duration1=596  },
  { .level0=0, .duration0=479,  .level1=1, .duration1=596  },
  { .level0=0, .duration0=453,  .level1=1, .duration1=1697 },
  { .level0=0, .duration0=507,  .level1=1, .duration1=1671 },
  { .level0=0, .duration0=478,  .level1=1, .duration1=1698 },
  { .level0=0, .duration0=506,  .level1=1, .duration1=595  },
  { .level0=0, .duration0=455,  .level1=1, .duration1=621  },
  { .level0=0, .duration0=455,  .level1=1, .duration1=620  },
  { .level0=0, .duration0=484,  .level1=1, .duration1=591  },
  { .level0=0, .duration0=453,  .level1=1, .duration1=623  },
  { .level0=0, .duration0=483,  .level1=1, .duration1=592  },
  { .level0=0, .duration0=481,  .level1=1, .duration1=594  },
  { .level0=0, .duration0=482,  .level1=1, .duration1=594  },
  { .level0=0, .duration0=452,  .level1=1, .duration1=1699 },
  { .level0=0, .duration0=509,  .level1=1, .duration1=1667 },
  { .level0=0, .duration0=506,  .level1=1, .duration1=1670 },
  { .level0=0, .duration0=509,  .level1=1, .duration1=1669 },
  { .level0=0, .duration0=479,  .level1=1, .duration1=1696 },
  { .level0=0, .duration0=478,  .level1=1, .duration1=0    },
};

// ---------- LIGAR (100 símbolos) ----------
static const rmt_symbol_word_t RX_ON_SIG[ON_NUM_SYMBOLS] = {
  { .level0=0, .duration0=4372, .level1=1, .duration1=4414 },
  { .level0=0, .duration0=518,  .level1=1, .duration1=1685 },
  { .level0=0, .duration0=491,  .level1=1, .duration1=584  },
  { .level0=0, .duration0=493,  .level1=1, .duration1=1683 },
  { .level0=0, .duration0=493,  .level1=1, .duration1=1685 },
  { .level0=0, .duration0=491,  .level1=1, .duration1=584  },
  { .level0=0, .duration0=491,  .level1=1, .duration1=583  },
  { .level0=0, .duration0=493,  .level1=1, .duration1=1685 },
  { .level0=0, .duration0=491,  .level1=1, .duration1=583  },
  { .level0=0, .duration0=492,  .level1=1, .duration1=583  },
  { .level0=0, .duration0=492,  .level1=1, .duration1=1685 },
  { .level0=0, .duration0=491,  .level1=1, .duration1=584  },
  { .level0=0, .duration0=493,  .level1=1, .duration1=582  },
  { .level0=0, .duration0=492,  .level1=1, .duration1=1686 },
  { .level0=0, .duration0=491,  .level1=1, .duration1=1686 },
  { .level0=0, .duration0=492,  .level1=1, .duration1=583  },
  { .level0=0, .duration0=492,  .level1=1, .duration1=1684 },
  { .level0=0, .duration0=492,  .level1=1, .duration1=584  },
  { .level0=0, .duration0=492,  .level1=1, .duration1=583  },
  { .level0=0, .duration0=492,  .level1=1, .duration1=1685 },
  { .level0=0, .duration0=492,  .level1=1, .duration1=1685 },
  { .level0=0, .duration0=490,  .level1=1, .duration1=1686 },
  { .level0=0, .duration0=493,  .level1=1, .duration1=1683 },
  { .level0=0, .duration0=491,  .level1=1, .duration1=1686 },
  { .level0=0, .duration0=492,  .level1=1, .duration1=1684 },
  { .level0=0, .duration0=492,  .level1=1, .duration1=1685 },
  { .level0=0, .duration0=492,  .level1=1, .duration1=1685 },
  { .level0=0, .duration0=493,  .level1=1, .duration1=583  },
  { .level0=0, .duration0=492,  .level1=1, .duration1=583  },
  { .level0=0, .duration0=492,  .level1=1, .duration1=583  },
  { .level0=0, .duration0=493,  .level1=1, .duration1=583  },
  { .level0=0, .duration0=493,  .level1=1, .duration1=583  },
  { .level0=0, .duration0=491,  .level1=1, .duration1=583  },
  { .level0=0, .duration0=493,  .level1=1, .duration1=1684 },
  { .level0=0, .duration0=492,  .level1=1, .duration1=584  },
  { .level0=0, .duration0=492,  .level1=1, .duration1=1684 },
  { .level0=0, .duration0=494,  .level1=1, .duration1=581  },
  { .level0=0, .duration0=492,  .level1=1, .duration1=585  },
  { .level0=0, .duration0=491,  .level1=1, .duration1=584  },
  { .level0=0, .duration0=491,  .level1=1, .duration1=584  },
  { .level0=0, .duration0=493,  .level1=1, .duration1=583  },
  { .level0=0, .duration0=491,  .level1=1, .duration1=584  },
  { .level0=0, .duration0=490,  .level1=1, .duration1=1686 },
  { .level0=0, .duration0=492,  .level1=1, .duration1=583  },
  { .level0=0, .duration0=491,  .level1=1, .duration1=1685 },
  { .level0=0, .duration0=493,  .level1=1, .duration1=1684 },
  { .level0=0, .duration0=492,  .level1=1, .duration1=1686 },
  { .level0=0, .duration0=491,  .level1=1, .duration1=1685 },
  { .level0=0, .duration0=494,  .level1=1, .duration1=1685 },
  { .level0=0, .duration0=492,  .level1=1, .duration1=5223 },
  { .level0=0, .duration0=4401, .level1=1, .duration1=4413 },
  { .level0=0, .duration0=516,  .level1=1, .duration1=1686 },
  { .level0=0, .duration0=491,  .level1=1, .duration1=584  },
  { .level0=0, .duration0=491,  .level1=1, .duration1=1686 },
  { .level0=0, .duration0=490,  .level1=1, .duration1=1686 },
  { .level0=0, .duration0=491,  .level1=1, .duration1=585  },
  { .level0=0, .duration0=491,  .level1=1, .duration1=585  },
  { .level0=0, .duration0=490,  .level1=1, .duration1=1685 },
  { .level0=0, .duration0=493,  .level1=1, .duration1=583  },
  { .level0=0, .duration0=492,  .level1=1, .duration1=583  },
  { .level0=0, .duration0=491,  .level1=1, .duration1=1686 },
  { .level0=0, .duration0=491,  .level1=1, .duration1=584  },
  { .level0=0, .duration0=491,  .level1=1, .duration1=584  },
  { .level0=0, .duration0=491,  .level1=1, .duration1=1686 },
  { .level0=0, .duration0=491,  .level1=1, .duration1=1686 },
  { .level0=0, .duration0=490,  .level1=1, .duration1=585  },
  { .level0=0, .duration0=492,  .level1=1, .duration1=1685 },
  { .level0=0, .duration0=492,  .level1=1, .duration1=583  },
  { .level0=0, .duration0=491,  .level1=1, .duration1=585  },
  { .level0=0, .duration0=491,  .level1=1, .duration1=1685 },
  { .level0=0, .duration0=490,  .level1=1, .duration1=1687 },
  { .level0=0, .duration0=491,  .level1=1, .duration1=1685 },
  { .level0=0, .duration0=492,  .level1=1, .duration1=1685 },
  { .level0=0, .duration0=490,  .level1=1, .duration1=1688 },
  { .level0=0, .duration0=490,  .level1=1, .duration1=1686 },
  { .level0=0, .duration0=492,  .level1=1, .duration1=1685 },
  { .level0=0, .duration0=492,  .level1=1, .duration1=1685 },
  { .level0=0, .duration0=492,  .level1=1, .duration1=583  },
  { .level0=0, .duration0=491,  .level1=1, .duration1=584  },
  { .level0=0, .duration0=491,  .level1=1, .duration1=585  },
  { .level0=0, .duration0=491,  .level1=1, .duration1=584  },
  { .level0=0, .duration0=492,  .level1=1, .duration1=583  },
  { .level0=0, .duration0=490,  .level1=1, .duration1=586  },
  { .level0=0, .duration0=492,  .level1=1, .duration1=1685 },
  { .level0=0, .duration0=491,  .level1=1, .duration1=583  },
  { .level0=0, .duration0=493,  .level1=1, .duration1=1685 },
  { .level0=0, .duration0=492,  .level1=1, .duration1=582  },
  { .level0=0, .duration0=492,  .level1=1, .duration1=584  },
  { .level0=0, .duration0=492,  .level1=1, .duration1=584  },
  { .level0=0, .duration0=490,  .level1=1, .duration1=586  },
  { .level0=0, .duration0=490,  .level1=1, .duration1=583  },
  { .level0=0, .duration0=492,  .level1=1, .duration1=584  },
  { .level0=0, .duration0=492,  .level1=1, .duration1=1685 },
  { .level0=0, .duration0=490,  .level1=1, .duration1=585  },
  { .level0=0, .duration0=491,  .level1=1, .duration1=1685 },
  { .level0=0, .duration0=491,  .level1=1, .duration1=1686 },
  { .level0=0, .duration0=490,  .level1=1, .duration1=1688 },
  { .level0=0, .duration0=490,  .level1=1, .duration1=1686 },
  { .level0=0, .duration0=491,  .level1=1, .duration1=1686 },
  { .level0=0, .duration0=492,  .level1=1, .duration1=0    },
};

// ===================== STATE =====================
static rmt_channel_handle_t s_tx_chan = NULL;
static rmt_encoder_handle_t s_copy_encoder = NULL;

static bool s_inited = false;

static uint32_t s_resolution_hz = IR_TX_DEFAULT_RESOLUTION_HZ;
static uint32_t s_carrier_hz    = IR_TX_DEFAULT_CARRIER_HZ;
static uint8_t  s_duty_percent  = IR_TX_DEFAULT_DUTY_PERCENT;
static uint32_t s_gap_us        = IR_TX_DEFAULT_GAP_US;

// Frames convertidos (TX: carrier ON/OFF)
static rmt_symbol_word_t s_tx_on[ON_NUM_SYMBOLS];
static rmt_symbol_word_t s_tx_off[OFF_NUM_SYMBOLS];

static void build_tx_from_rx(const rmt_symbol_word_t *rx, size_t n, rmt_symbol_word_t *tx_out)
{
    for (size_t i = 0; i < n; i++) {
        uint16_t mark  = rx[i].duration0;
        uint16_t space = rx[i].duration1;
        if (space == 0) space = 1;

        // MARK: carrier ON (nível 1), SPACE: carrier OFF (nível 0)
        tx_out[i].level0 = 1;
        tx_out[i].duration0 = mark;
        tx_out[i].level1 = 0;
        tx_out[i].duration1 = space;
    }
}

static esp_err_t apply_carrier(void)
{
    if (!s_tx_chan) return ESP_ERR_INVALID_STATE;

    rmt_carrier_config_t carrier_cfg = {
        .frequency_hz = s_carrier_hz,
        .duty_cycle = (float)s_duty_percent / 100.0f,
        .flags.polarity_active_low = false,
        .flags.always_on = false,
    };
    return rmt_apply_carrier(s_tx_chan, &carrier_cfg);
}

esp_err_t ir_tx_init_default(int gpio)
{
    if (s_inited) {
        ESP_LOGW(TAG, "Já inicializado. Ignorando ir_tx_init_default()");
        return ESP_OK;
    }

    // Pré-converte os frames (economiza stack e evita conversão repetida)
    build_tx_from_rx(RX_ON_SIG,  ON_NUM_SYMBOLS,  s_tx_on);
    build_tx_from_rx(RX_OFF_SIG, OFF_NUM_SYMBOLS, s_tx_off);

    rmt_tx_channel_config_t tx_chan_cfg = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .gpio_num = gpio,
        .mem_block_symbols = 256,             // >= 100
        .resolution_hz = s_resolution_hz,
        .trans_queue_depth = 4,
        .flags.invert_out = false,
        .flags.with_dma = false,
    };

    esp_err_t err = rmt_new_tx_channel(&tx_chan_cfg, &s_tx_chan);
    if (err != ESP_OK) return err;

    err = apply_carrier();
    if (err != ESP_OK) return err;

    rmt_copy_encoder_config_t copy_cfg = {};
    err = rmt_new_copy_encoder(&copy_cfg, &s_copy_encoder);
    if (err != ESP_OK) return err;

    err = rmt_enable(s_tx_chan);
    if (err != ESP_OK) return err;

    s_inited = true;

    ESP_LOGI(TAG, "Init OK: gpio=%d carrier=%luHz duty=%u%% res=%luHz gap=%luus",
             gpio, (unsigned long)s_carrier_hz, (unsigned)s_duty_percent,
             (unsigned long)s_resolution_hz, (unsigned long)s_gap_us);

    return ESP_OK;
}

esp_err_t ir_tx_set_carrier(uint32_t carrier_hz, uint8_t duty_percent)
{
    if (carrier_hz < 10000 || carrier_hz > 60000) return ESP_ERR_INVALID_ARG;
    if (duty_percent < 1 || duty_percent > 99) return ESP_ERR_INVALID_ARG;

    s_carrier_hz = carrier_hz;
    s_duty_percent = duty_percent;

    if (!s_inited) return ESP_OK; // será aplicado no init
    return apply_carrier();
}

esp_err_t ir_tx_set_gap_us(uint32_t gap_us)
{
    if (gap_us < 1000) return ESP_ERR_INVALID_ARG;
    s_gap_us = gap_us;
    return ESP_OK;
}

static esp_err_t send_symbols(const rmt_symbol_word_t *syms, size_t n)
{
    if (!s_inited || !s_tx_chan || !s_copy_encoder) return ESP_ERR_INVALID_STATE;

    rmt_transmit_config_t tx_cfg = {
        .loop_count = 0,
        .flags.eot_level = 0, // nível ao final
    };

    esp_err_t err = rmt_transmit(s_tx_chan, s_copy_encoder,
                                 syms, n * sizeof(rmt_symbol_word_t),
                                 &tx_cfg);
    if (err != ESP_OK) return err;

    err = rmt_tx_wait_all_done(s_tx_chan, portMAX_DELAY);
    if (err != ESP_OK) return err;

    // gap entre comandos
    esp_rom_delay_us(s_gap_us);
    return ESP_OK;
}

esp_err_t ir_tx_send_on(void)
{
    ESP_LOGI(TAG, "TX: ON (%d símbolos)", ON_NUM_SYMBOLS);
    return send_symbols(s_tx_on, ON_NUM_SYMBOLS);
}

esp_err_t ir_tx_send_off(void)
{
    ESP_LOGI(TAG, "TX: OFF (%d símbolos)", OFF_NUM_SYMBOLS);
    return send_symbols(s_tx_off, OFF_NUM_SYMBOLS);
}
